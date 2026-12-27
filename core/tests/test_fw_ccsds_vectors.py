"""Firmware wire format against the Python reference (needs gcc; skipped without it).

1. ``firmware/lib/zv_ccsds`` encodes byte-identically to :mod:`zvezda.ccsds.packet`.
2. The node application core (nanopb + supervisor), run as a host process, produces packets the
   ground decoder accepts, and accepts telecommands encoded by the ground code.
"""
from __future__ import annotations

import ctypes
import random
import shutil
import subprocess
from pathlib import Path

import pytest

from zvezda.ccsds import packet
from zvezda.ccsds.apids import envelope_to_packet, packet_to_envelope
from zvezda.messages import Envelope, Housekeeping, LoadCommand, Mode, SourceKind

FW = Path(__file__).resolve().parents[2] / "firmware"
LIB = FW / "lib"
GCC = shutil.which("gcc")
pytestmark = pytest.mark.skipif(GCC is None, reason="gcc not available")


@pytest.fixture(scope="module")
def ccsds(tmp_path_factory: pytest.TempPathFactory) -> ctypes.CDLL:
    so = tmp_path_factory.mktemp("fw") / "libzvccsds.so"
    subprocess.run([GCC, "-std=c99", "-Wall", "-Werror", "-shared", "-fPIC", "-O1",
                    f"-I{LIB / 'zv_ccsds' / 'include'}", str(LIB / "zv_ccsds" / "src" / "zv_ccsds.c"),
                    "-o", str(so)], check=True)
    lib = ctypes.CDLL(str(so))
    lib.zv_ccsds_encode.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.c_uint16, ctypes.c_uint16,
                                    ctypes.c_uint64, ctypes.c_char_p, ctypes.c_size_t, ctypes.c_int]
    lib.zv_ccsds_encode.restype = ctypes.c_int
    lib.zv_crc16.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
    lib.zv_crc16.restype = ctypes.c_uint16
    return lib


def c_encode(lib: ctypes.CDLL, apid: int, seq: int, t_us: int, payload: bytes, ptype: int) -> bytes:
    out = ctypes.create_string_buffer(len(payload) + 16)
    n = lib.zv_ccsds_encode(out, len(out), apid, seq, t_us, payload, len(payload), ptype)
    assert n > 0, n
    return out.raw[:n]


def test_random_packets_identical(ccsds: ctypes.CDLL) -> None:
    rng = random.Random(1234)
    sizes = [0, 1, 2, packet.MAX_PAYLOAD_LEN] + [rng.randrange(0, 2000) for _ in range(500)]
    for size in sizes:
        args = (rng.randrange(0x800), rng.randrange(0x4000), rng.getrandbits(64), rng.randbytes(size),
                rng.choice([packet.TM, packet.TC]))
        assert c_encode(ccsds, *args) == packet.encode(*args)


def test_crc_identical(ccsds: ctypes.CDLL) -> None:
    rng = random.Random(5)
    for _ in range(200):
        data = rng.randbytes(rng.randrange(0, 300))
        assert ccsds.zv_crc16(data, len(data)) == packet.crc16(data)


# ------------------------------------------------------------------ node application
@pytest.fixture(scope="module")
def node_cli(tmp_path_factory: pytest.TempPathFactory) -> Path:
    exe = tmp_path_factory.mktemp("fwnode") / "zv_node_cli"
    sources = [FW / "host" / "zv_node_cli.c", *sorted((LIB / "zv_supervisor" / "src").glob("*.c")),
               LIB / "zv_ccsds" / "src" / "zv_ccsds.c", *sorted((LIB / "zv_node" / "src").glob("*.c")),
               *sorted((LIB / "zv_proto" / "src").rglob("*.c")), *sorted((LIB / "nanopb").glob("*.c"))]
    includes = ["zv_ccsds/include", "zv_node/include", "zv_proto/src", "nanopb", "zv_supervisor/include"]
    subprocess.run([GCC, "-std=c11", "-O1", *[f"-I{LIB / i}" for i in includes],
                    *map(str, sources), "-lm", "-o", str(exe)], check=True)
    return exe


def tc(payload: object, seq: int, t_us: int) -> str:
    env = Envelope("ground.tc", SourceKind.GROUND, seq, t_us, payload)
    return envelope_to_packet(env, packet.TC).hex()


def run(exe: Path, script: list[str]) -> tuple[list[tuple[str, Envelope]], list[float]]:
    res = subprocess.run([str(exe)], input="\n".join(script) + "\n", capture_output=True, text=True,
                         check=True, timeout=30)
    published, heater = [], []
    for line in res.stdout.splitlines():
        parts = line.split()
        if parts[0] == "pub":
            published.append((parts[1], packet_to_envelope(bytes.fromhex(parts[3]))))
        else:
            heater.append(float(parts[1]))
    return published, heater


def test_node_telemetry_and_telecommands(node_cli: Path) -> None:
    t = 1_000_000
    script = [f"start {t} 1", f"tc {tc(Housekeeping({'ground_heartbeat': 1.0}), 1, t)} {t}"]
    script += [f"probe {i} {85.0 if i == 8 else 22.5} {t}" for i in range(10)]  # panel_pz is hot
    script += [f"power 0 5.0 0.4 {t}", f"tick {t}", f"arm 1 {t}",
               f"tc {tc(LoadCommand('heater_1', 2.0), 7, t)} {t}", f"heater {t}",
               f"tc {tc(Housekeeping({'time_sync_req': 1.7e15}), 8, t)} {t + 500}",
               f"probe 8 93.0 {t + 1_000_000}", f"heater {t + 1_000_000}"]
    published, heater = run(node_cli, script)
    assert heater == [2.0, 0.0]

    by_type: dict[str, list[Envelope]] = {}
    for _, env in published:
        assert env.kind is SourceKind.HW
        by_type.setdefault(env.type, []).append(env)

    thermal = by_type["thermal"][0]
    assert thermal.source_id == "hw.probe.structure"
    assert (thermal.payload.node, thermal.payload.temp_c) == ("structure", 22.5)
    assert thermal.t_sample_device_us == t
    power = by_type["power"][0]
    assert power.source_id == "hw.power.bus_5v" and power.payload.channel == "bus_5v"
    assert power.payload.power_w == pytest.approx(2.0)

    modes = [e.payload for e in by_type["mode"]]
    assert (modes[0].from_mode, modes[0].to_mode) == (Mode.BOOT, Mode.NOMINAL)
    assert modes[-1].to_mode is Mode.SAFE
    assert all(e.source_id == "onboard.supervisor" for e in by_type["mode"] + by_type["load_cmd"])
    loads = [(e.payload.group, e.payload.power_w) for e in by_type["load_cmd"]]
    assert ("heater_1", 2.0) in loads
    assert ("heater_1", 0.0) in loads[loads.index(("heater_1", 2.0)):]  # shed again

    red = next(e.payload for e in by_type["event"] if e.payload.code == "FDIR_LIMIT_RED")
    assert red.channel == "thermal.panel_pz" and red.level == "L2"
    assert red.data["channel"] == "thermal.panel_pz" and red.data["value"] == 93.0
    assert red.data["limit"] == 90.0 and red.data["action"] == "shed"

    reports = [e.payload for topic, e in published if topic == "tc_ack"]
    assert [(r.tc_id, r.stage) for r in reports] == [(7, "ACCEPTED"), (7, "COMPLETED")]

    sync = next(e.payload for topic, e in published if topic == "sync")
    assert sync.params == {"t_ground_us": 1.7e15, "t_dev_rx_us": t + 500, "t_dev_tx_us": t + 500}

    hk = next(e for e in by_type["housekeeping"] if "uptime_s" in e.payload.params)
    assert hk.source_id == "hw.node1"
    assert {"mode", "arm_switch", "wifi_rssi", "heap", "uptime_s", "heater_w",
            "probe_crc_fail"} <= set(hk.payload.params)
    # power-up: BOOT caps first (heater_1 and payload off), then the start-up (nominal) loads
    assert loads[:2] == [("heater_1", 0.0), ("payload", 0.0)]
    assert loads[2:6] == [("bus_3v3", pytest.approx(0.8)), ("bus_5v", 2.0), ("heater_1", 0.0), ("payload", 1.5)]


def test_node_ignores_corrupt_telecommand(node_cli: Path) -> None:
    t = 1_000_000
    good = bytearray.fromhex(tc(LoadCommand("heater_1", 2.0), 3, t))
    good[20] ^= 0x01
    published, heater = run(node_cli, [f"start {t} 1", f"arm 1 {t}", f"probe 8 22.0 {t}",
                                       f"tc {good.hex()} {t}", f"heater {t}"])
    assert heater == [0.0]
    assert not [1 for topic, _ in published if topic == "tc_ack"]
