"""Regression tests for Phase 5 Wave 5B (Domain 2 reconciliation, hardening, and pyproject ruff)."""
from __future__ import annotations

import importlib.util
import struct
import sys
import tomllib
import types
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from fastapi.testclient import TestClient

from zvezda.api import app as app_mod
from zvezda.ccsds import TC, PacketError, apid_for, decode, encode, envelope_to_packet
from zvezda.fdir import Supervisor
from zvezda.fdir.config import FDIR_CONFIG_DIR, LoadPolicy, SpacecraftLimits, load_yaml
from zvezda.fpga import (
    FpgaStreamDecoder,
    FpgaStreamIngest,
    codes,
    decode_fpga_packet,
)
from zvezda.fpga.decoder import encode_lidar_sectors, power_flag_warnings
from zvezda.hw import GroundClock, MqttIngest, SerialIngest
from zvezda.hw.ground import LAB_YAML, GroundTcService, HilGround, SupervisorMirror
from zvezda.hw.runner import HIL_CONFIG_FILES, HilPipeline
from zvezda.messages import (
    Envelope,
    Event,
    Housekeeping,
    Mode,
    SourceKind,
    TcReport,
    ThermalReading,
    TwinPrediction,
)
from zvezda.record import Recorder, config_hash
from zvezda.sim.replay import ground_from_header, replay_check
from zvezda.tc import TcService

ROOT = Path(__file__).resolve().parents[2]
SPACECRAFT_YAML = ROOT / "config" / "thermal" / "spacecraft.yaml"
SUPERVISOR_YAML = FDIR_CONFIG_DIR / "supervisor.yaml"
MODES_YAML = FDIR_CONFIG_DIR / "modes.yaml"


def _load_tool(filename: str, mod_name: str):
    path = ROOT / "tools" / filename
    spec = importlib.util.spec_from_file_location(mod_name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    spec.loader.exec_module(mod)
    return mod


def _tm(apid: int, payload: bytes, *, seq: int = 1, t_us: int = 100) -> bytes:
    return encode(apid, seq, t_us, payload, packet_type=0)


# --------------------------------------------------------------------------- D2-C2
def test_battery_critical_reconciled_across_configs() -> None:
    sc = SpacecraftLimits.from_yaml(SPACECRAFT_YAML)
    lab = SpacecraftLimits.from_yaml(LAB_YAML)
    rules = load_yaml(SUPERVISOR_YAML)
    assert rules["thermal"]["critical_c"] == {}
    assert sc.limit_c["battery"] == 45.0
    assert sc.critical_c["battery"] == 55.0
    assert lab.limit_c["battery"] == 60.0
    assert "battery" not in lab.critical_c

    sup_sc = Supervisor.from_config(SPACECRAFT_YAML)
    sup_lab = Supervisor.from_config(LAB_YAML)
    assert sup_sc._critical_limit("battery", 45.0) == 55.0
    assert sup_lab._critical_limit("battery", 60.0) == 75.0


def test_critical_c_precedence_and_validation(tmp_path: Path) -> None:
    # Node-level critical_c wins over rules["thermal"]["critical_c"] across loader and generators.
    thermal = yaml.safe_load(LAB_YAML.read_text(encoding="utf-8"))
    for node in thermal["nodes"]:
        if node["id"] == "battery":
            node["critical_c"] = 72.0
    t_path = tmp_path / "thermal.yaml"
    t_path.write_text(yaml.safe_dump(thermal), encoding="utf-8")

    rules = yaml.safe_load(SUPERVISOR_YAML.read_text(encoding="utf-8"))
    rules["thermal"]["critical_c"] = {"battery": 65.0}
    r_path = tmp_path / "rules.yaml"
    r_path.write_text(yaml.safe_dump(rules), encoding="utf-8")

    limits = SpacecraftLimits.from_yaml(t_path)
    sup = Supervisor(limits, rules, LoadPolicy.from_yaml(MODES_YAML))
    assert sup._critical_limit("battery", 60.0) == 72.0

    gen_fw = _load_tool("gen_fw_config.py", "test_gen_fw_config_mod")
    gen_fpga = _load_tool("gen_fpga_config.py", "test_gen_fpga_config_mod")
    gen_td = _load_tool("gen_telemetry_dict.py", "test_gen_telemetry_dict_mod")

    fw_h = gen_fw.build(t_path, r_path, MODES_YAML)
    fpga_vh = gen_fpga.build_sup_cfg_vh(t_path, r_path, MODES_YAML)
    td_md = gen_td.build(spacecraft_path=SPACECRAFT_YAML, lab_rig_path=t_path, rules_path=r_path)
    assert "72.0" in fw_h
    assert f"16'sd{round(72.0 * 128)}" in fpga_vh
    assert "| `battery` | `thermal.battery`" in td_md and "72.0 (override)" in td_md

    # Invalid critical_c <= red_c must raise ValueError everywhere.
    bad_rules = yaml.safe_load(yaml.safe_dump(rules))
    bad_rules["thermal"]["critical_c"] = {"battery": 55.0}
    bad_rules_path = tmp_path / "bad_rules.yaml"
    bad_rules_path.write_text(yaml.safe_dump(bad_rules), encoding="utf-8")

    bad_thermal = yaml.safe_load(LAB_YAML.read_text(encoding="utf-8"))
    for node in bad_thermal["nodes"]:
        if node["id"] == "battery":
            node["critical_c"] = 60.0
    bad_t_path = tmp_path / "bad_thermal.yaml"
    bad_t_path.write_text(yaml.safe_dump(bad_thermal), encoding="utf-8")

    with pytest.raises(ValueError, match="critical_c"):
        SpacecraftLimits.from_yaml(bad_t_path)
    with pytest.raises(ValueError, match="critical_c"):
        Supervisor(SpacecraftLimits.from_yaml(LAB_YAML), bad_rules, LoadPolicy.from_yaml(MODES_YAML))
    with pytest.raises(ValueError, match="critical_c"):
        gen_fw.build(LAB_YAML, bad_rules_path, MODES_YAML)
    with pytest.raises(ValueError, match="critical_c"):
        gen_fpga.build_sup_cfg_vh(LAB_YAML, bad_rules_path, MODES_YAML)
    with pytest.raises(ValueError, match="critical_c"):
        gen_td.build(spacecraft_path=SPACECRAFT_YAML, lab_rig_path=LAB_YAML, rules_path=bad_rules_path)

    # Invalid yellow_c >= red_c (yellow_margin_c <= 0) must raise ValueError everywhere.
    bad_yellow = yaml.safe_load(yaml.safe_dump(rules))
    bad_yellow["thermal"]["yellow_margin_c"] = 0.0
    bad_yellow_path = tmp_path / "bad_yellow.yaml"
    bad_yellow_path.write_text(yaml.safe_dump(bad_yellow), encoding="utf-8")

    with pytest.raises(ValueError, match="yellow_c"):
        Supervisor(SpacecraftLimits.from_yaml(LAB_YAML), bad_yellow, LoadPolicy.from_yaml(MODES_YAML))
    with pytest.raises(ValueError, match="yellow_c"):
        gen_fw.build(LAB_YAML, bad_yellow_path, MODES_YAML)
    with pytest.raises(ValueError, match="yellow_c"):
        gen_fpga.build_sup_cfg_vh(LAB_YAML, bad_yellow_path, MODES_YAML)
    with pytest.raises(ValueError, match="yellow_c"):
        gen_td.build(spacecraft_path=SPACECRAFT_YAML, lab_rig_path=LAB_YAML, rules_path=bad_yellow_path)


def test_gen_telemetry_dict_parse_apids_handles_annassign(tmp_path: Path) -> None:
    gen_td = _load_tool("gen_telemetry_dict.py", "test_gen_telemetry_dict_ann")
    apids_file = tmp_path / "apids.py"
    apids_file.write_text(
        'APID_BY_TYPE: dict[str, int] = {"thermal": 0x010}\nNODE_APID_STEP: int = 0x100\n',
        encoding="utf-8",
    )
    apid_by_type, step = gen_td.parse_apids(apids_file)
    assert apid_by_type == {"thermal": 0x010}
    assert step == 0x100


def test_supervisor_hot_nodes_includes_critical_and_rejects_fixed_change() -> None:
    sup = Supervisor.from_config(LAB_YAML)
    sup.tick(0)
    sup.process(Envelope("hw.probe.battery", SourceKind.HW, 0, 1_000_000, ThermalReading("battery", 25.0)))
    st = sup._src["battery"]["hw.probe.battery"]
    st.red = False
    st.critical = True
    st.last_c = 25.0
    assert "battery" in sup.hot_nodes()

    ok, envs = sup.command_load("bus_5v", 1.0, 1_000_000, authorised=True)
    assert not ok
    assert envs[0].payload.data["action"] == "rejected"
    assert sup.commanded["bus_5v"] == 2.0
    ok_same, _ = sup.command_load("bus_5v", 2.0, 1_000_000, authorised=True)
    assert ok_same


# --------------------------------------------------------------------------- D2-M3
def test_fpga_hk_mode_offset_and_validation() -> None:
    for wire_mode in range(5):
        payload = struct.pack(">BBBBHHHHI", wire_mode, 0, 0, 0, 0, 0, 0, 0, 10)
        env = decode_fpga_packet(_tm(codes.APID_TM_HK, payload))
        assert isinstance(env, Envelope) and isinstance(env.payload, Housekeeping)
        assert env.payload.params["mode"] == float(wire_mode + codes.MODE_PROTO_OFFSET)
    bad = struct.pack(">BBBBHHHHI", 5, 0, 0, 0, 0, 0, 0, 0, 10)
    with pytest.raises(PacketError, match="unknown HK mode"):
        decode_fpga_packet(_tm(codes.APID_TM_HK, bad))


def test_fpga_power_flags_and_lidar_encoder() -> None:
    assert power_flag_warnings(0) == ("invalid",)
    assert power_flag_warnings(codes.POWER_FLAG_VALID | codes.POWER_FLAG_OVERCURRENT) == ("OVERCURRENT",)
    assert power_flag_warnings(codes.POWER_FLAG_FAULTED) == ("invalid", "FAULTED")

    invalid_pkt = _tm(codes.APID_TM_POWER, struct.pack(">BBH", 2, codes.POWER_FLAG_FAULTED, 1500))
    env = decode_fpga_packet(invalid_pkt)
    assert isinstance(env, Envelope) and isinstance(env.payload, Event)
    assert env.payload.code == "PLAUS_INVALID" and env.payload.level == "L0"
    assert env.payload.channel == "power.heater_1"

    dec = FpgaStreamDecoder()
    for i in range(300):
        dec.feed(_tm(codes.APID_TM_POWER, struct.pack(">BBH", 2, codes.POWER_FLAG_FAULTED, 100), seq=i))
    assert len(dec.power_warnings) == 256
    assert len(dec.thermal_warnings) == 0

    lidar_bytes = encode_lidar_sectors(120, 450, 0xFFFF, 0b011, seq=9, t_us=5000)
    pkt = decode(lidar_bytes)
    assert (pkt.packet_type, pkt.apid, pkt.seq, pkt.t_us) == (TC, codes.APID_TC_LIDAR_SECTORS, 9, 5000)
    assert pkt.payload == struct.pack(">HHHB", 120, 450, 0xFFFF, 0b011)
    with pytest.raises(ValueError, match="valid_mask"):
        encode_lidar_sectors(100, 100, 100, 0x08)


# --------------------------------------------------------------------------- D2-M4
def test_tc_id_validation_and_survival_before_arm_switch() -> None:
    sup = Supervisor.from_config()
    sup.tick(0)
    tc = TcService(sup)
    for bad_id in (True, False, 0, -1, "1", 1.5, []):
        _, envs = tc.submit("SET_LOAD", {"tc_id": bad_id}, 100_000, step="execute")
        assert isinstance(envs[0].payload, TcReport) and envs[0].payload.stage == "REJECTED"
        out = tc.execute(bad_id, 100_000)  # type: ignore[arg-type]
        assert isinstance(out[0].payload, TcReport) and out[0].payload.stage == "REJECTED"

    mirror = SupervisorMirror(lambda _tc_id, _payload: True)
    mirror.link_ok = True
    mirror.mode = Mode.SURVIVAL
    mirror.arm_switch = False
    gtc = GroundTcService(mirror, emulated=True)
    _, envs = gtc.submit("FAULT_INJECT", {"fault": "arm_switch", "target": "", "magnitude": 1.0}, 0, "arm")
    assert envs[-1].payload.stage == "REJECTED"
    assert "SURVIVAL" in envs[-1].payload.detail

    vr = load_yaml(ROOT / "config" / "hw" / "virtual_rig.yaml")
    assert vr["probes"]["crc_fail_persist"] == 3


# --------------------------------------------------------------------------- D2-M5
def test_api_bounds_vcd_checks_and_docker_compose(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    compose = yaml.safe_load((ROOT / "docker-compose.yml").read_text(encoding="utf-8"))
    assert "127.0.0.1:8000:8000" in compose["services"]["core"]["ports"]

    monkeypatch.setattr(app_mod, "REPO_ROOT", tmp_path)
    rec = tmp_path / "recordings"
    rec.mkdir()
    (rec / "notes.txt").write_text("not a vcd", encoding="utf-8")
    big = rec / "big.vcd"
    with open(big, "wb") as fh:
        fh.truncate(16 * 1024 * 1024 + 1)

    app = app_mod.create_app(autostart="nominal", record=False, run_background=False)
    with TestClient(app) as client:
        assert client.get("/api/fpga/vcd", params={"path": "recordings/notes.txt"}).status_code == 400
        assert client.get("/api/fpga/vcd", params={"path": "recordings/big.vcd"}).status_code == 413
        assert client.post("/api/sim/control", json={"action": "resume", "speed": 0}).status_code == 422
        assert client.post("/api/sim/control", json={"action": "resume", "speed": 1e7}).status_code == 422
        assert client.post("/api/sim/control", json={"action": "resume", "speed": 500}).status_code == 200
        assert client.post("/api/loads", json={"group": "payload", "power_w": 101}).status_code == 422
        assert client.post("/api/loads", json={"group": "payload", "power_w": -1}).status_code == 422
        assert (
            client.post("/api/faults", json={"fault": "sensor_stuck", "duration_s": 90000}).status_code == 422
        )


# --------------------------------------------------------------------------- D2-M7 & M9
def test_hw_ingest_and_fpga_ingest_hardening(monkeypatch: pytest.MonkeyPatch) -> None:
    ing = MqttIngest(clock=GroundClock())
    tc_env = Envelope("hw.probe.fpga", SourceKind.HW, 0, 10, ThermalReading("fpga", 20.0))
    ing.handle_message("node1", "tm", envelope_to_packet(tc_env, packet_type=TC))
    assert ing.poll() == []
    assert ing.stats("node1").rejected == 1

    msg = SimpleNamespace(topic="other/node1/tm", retain=False, payload=envelope_to_packet(tc_env))
    ing._on_message(None, None, msg)
    assert ing.poll() == []

    # SerialIngest default baud=115200, write lock, and closes self-opened stream on stop().
    opened: list[dict[str, object]] = []

    class FakeSerial:
        def __init__(self, port, baud, timeout=0.05):
            self.port = port
            self.baud = baud
            self.closed = False
            self.written = bytearray()
            opened.append({"port": port, "baud": baud, "obj": self})

        def read(self, _n):
            return b""

        def write(self, data):
            self.written += data

        def close(self):
            self.closed = True

    monkeypatch.setitem(sys.modules, "serial", types.SimpleNamespace(Serial=FakeSerial))
    ser = SerialIngest("fpga1", port="/dev/null")
    assert opened[0]["baud"] == 115200
    assert hasattr(ser, "_write_lock")
    ser.stop()
    assert opened[0]["obj"].closed is True  # type: ignore[union-attr]

    # FpgaStreamIngest bounds probe_chunks, probe_samples, and counts dropped_queue.
    fi = FpgaStreamIngest(queue_max=2, max_probe_samples=8, max_probe_chunks=2)
    for i in range(4):
        fi.feed(_tm(codes.APID_TM_POWER, struct.pack(">BBH", 0, codes.POWER_FLAG_VALID, 500), seq=i))
    assert fi.stats()["queued_envelopes"] == 2
    assert fi.stats()["dropped_queue"] == 2
    for i in range(3):
        fi.feed(_tm(codes.APID_TM_PROBE, struct.pack(">HH2I", 0, 2, 1, 2), seq=10 + i))
    fi.feed(_tm(codes.APID_TM_PROBE, struct.pack(">HH2I", 50_000, 2, 3, 4), seq=20))
    assert fi.stats()["probe_chunks"] == 2
    assert len(fi.probe_samples()) <= 8
    assert fi.stats()["dropped_probe_samples"] == 2


# --------------------------------------------------------------------------- D2-M8
def test_replay_schema_warning_hil_dispatch_and_hil_config_hash(tmp_path: Path) -> None:
    pipe = HilPipeline(
        GroundClock(),
        lambda _tc_id, _payload: True,
        anomaly_preset=None,
        record_path=None,
        run_id="r1",
        source="virtual",
    )
    assert pipe.config_hash == config_hash([p for p in HIL_CONFIG_FILES if Path(p).is_file()])
    assert pipe.config_hash != config_hash([LAB_YAML])

    assert isinstance(ground_from_header({"source": "hw"}), HilGround)
    assert isinstance(ground_from_header({"source": "virtual"}), HilGround)

    mcap_path = tmp_path / "hw.mcap"
    with Recorder(mcap_path, {"source": "hw", "anomaly_preset": "{}"}) as rec:
        rec.write(Envelope("hw.probe.fpga", SourceKind.HW, 0, 1_000_000, ThermalReading("fpga", 25.0)))
    res = replay_check(mcap_path)
    assert res.warnings == []

    # Rewrite with a mismatched schema_hash by monkeypatching schema_hash during replay_check.
    import zvezda.sim.replay as replay_mod

    orig = replay_mod.schema_hash
    replay_mod.schema_hash = lambda: "0" * 64
    try:
        res_warn = replay_check(mcap_path)
    finally:
        replay_mod.schema_hash = orig
    assert len(res_warn.warnings) == 1
    assert "schema_hash mismatch" in res_warn.warnings[0]


# --------------------------------------------------------------------------- D2-Minor & D4-MAJ-01
def test_apid_forbids_fpga_range_collision() -> None:
    therm = Envelope("n1", SourceKind.HW, 0, 0, ThermalReading("fpga", 20.0))
    with pytest.raises(PacketError):
        apid_for(therm, {"n1": 0x200})
    assert apid_for(therm, {"n1": 0x300}) == 0x310

    tp = Envelope("n1", SourceKind.GROUND, 0, 0, TwinPrediction("fpga", 20.0, 19.0, 21.0, 0.0))
    with pytest.raises(PacketError):
        apid_for(tp, {"n1": 0x100})


def test_pyproject_build_and_ruff_config() -> None:
    data = tomllib.loads((ROOT / "core" / "pyproject.toml").read_text(encoding="utf-8"))
    assert "build-system" in data
    assert data["tool"]["setuptools"]["packages"]["find"]["include"] == ["zvezda*"]
    assert data["tool"]["ruff"]["target-version"] == "py312"
    assert data["tool"]["ruff"]["src"] == ["core"]
    assert data["tool"]["ruff"]["lint"]["select"] == ["E4", "E7", "E9", "F", "I"]
    assert data["tool"]["ruff"]["lint"]["isort"]["known-first-party"] == ["zvezda"]
