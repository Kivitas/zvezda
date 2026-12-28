"""MVP requirement verification tests (ZV-SYS-002, ZV-TH-001, ZV-TH-002, ZV-AUT-001, ZV-SEC-001)."""
from __future__ import annotations

import math
import re
import shutil
import socket
import subprocess
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np
import paho.mqtt.client as mqtt
import pytest

from zvezda.anomaly import SHORT_WARMUP_PRESET
from zvezda.autopsy import UNKNOWN
from zvezda.calib import (
    ZV_TH_001_LIMIT_C,
    calibrate,
    design_excitation,
    load_run,
    write_calibration,
    write_merged,
)
from zvezda.ccsds import envelope_to_packet, packet_to_envelope
from zvezda.hw.ground import LAB_YAML
from zvezda.messages import (
    SCHEMA_VERSION,
    Envelope,
    Event,
    Housekeeping,
    LoadCommand,
    Mode,
    ModeChange,
    Severity,
    SourceKind,
    TcReport,
    ThermalReading,
    TwinPrediction,
)
from zvezda.pipeline import Pipeline
from zvezda.record import Recorder, Replayer
from zvezda.sim import load_scenario
from zvezda.sim.plant import REPO_ROOT, SPACECRAFT_YAML, Plant
from zvezda.tvac.bench import VirtualBench
from zvezda.twin import PowerModel, ThermalNetwork, TwinStage
from zvezda.virtual_rig.model import RigModel

MOSQUITTO = shutil.which("mosquitto") or shutil.which("mosquitto", path="/usr/sbin")
MOSQUITTO_PASSWD = shutil.which("mosquitto_passwd") or shutil.which("mosquitto_passwd", path="/usr/bin")
MOSQUITTO_CONF = REPO_ROOT / "deploy" / "mosquitto" / "mosquitto.conf"
MOSQUITTO_ACL = REPO_ROOT / "deploy" / "mosquitto" / "acl"
HEX_SHA_RE = re.compile(r"^[0-9a-f]{7,64}$")


def _value_type_tag(val: Any) -> str:
    if isinstance(val, bool):
        return "bool"
    if isinstance(val, (int, float)):
        return "number"
    if isinstance(val, dict):
        return "dict"
    if isinstance(val, list):
        return "list"
    return type(val).__name__


def _envelope_schema(env: Envelope) -> tuple[dict[str, str], int, str, dict[str, str]]:
    d = env.to_dict()
    env_types = {k: _value_type_tag(v) for k, v in d.items()}
    payload_types = {k: _value_type_tag(v) for k, v in d["payload"].items()}
    return env_types, int(d["schema_version"]), str(d["type"]), payload_types


def test_ZV_SYS_002_sim_hw_replay_identical_message_formats(tmp_path: Path) -> None:
    """ZV-SYS-002: SIM, HW (CCSDS+protobuf wire codec) and replay emit identical message formats and types.

    Note: ``SourceKind.FPGA`` wire verification is covered in Stage 4 (Phase 2).
    """
    plant = Plant(seed=3, spacecraft=SPACECRAFT_YAML)
    sim_envs: list[Envelope] = []
    for k in range(20):
        sim_envs.extend(e for e in plant.step(k * 100_000) if e.source_id != "sim.truth")
    sim_envs.extend([
        Envelope("onboard.supervisor", SourceKind.SIM, 1, 2_000_000, LoadCommand("payload", 1.5)),
        Envelope("onboard.supervisor", SourceKind.SIM, 2, 2_000_000,
                 Event("FDIR_WARN", Severity.LOW, "thermal", "thermal.fpga", "warn", "L1", {"stat": 1.0})),
        Envelope("onboard.supervisor", SourceKind.SIM, 3, 2_000_000,
                 ModeChange(Mode.BOOT, Mode.NOMINAL, "self-test ok")),
        Envelope("sim.node", SourceKind.SIM, 4, 2_000_000, Housekeeping({"uptime_s": 2.0})),
        Envelope("onboard.tc", SourceKind.SIM, 5, 2_000_000, TcReport(1, "COMPLETED", "ok")),
    ])

    rig = RigModel(seed=3)
    hw_raw: list[Envelope] = []
    for _ in range(20):
        hw_raw.extend(env for ch, env in rig.step() if ch == "tm")
    hw_raw.extend([
        Envelope("onboard.supervisor", SourceKind.HW, 8, 2_000_000,
                 Event("FDIR_WARN", Severity.LOW, "thermal", "thermal.fpga", "warn", "L1", {"stat": 1.0})),
        Envelope("onboard.tc", SourceKind.HW, 9, 2_000_000, TcReport(1, "COMPLETED", "ok")),
    ])
    # Round-trip every HW envelope through the exact CCSDS Space Packet + protobuf wire format.
    hw_envs = [packet_to_envelope(envelope_to_packet(e)) for e in hw_raw]

    mcap_path = tmp_path / "sys002.mcap"
    with Recorder(mcap_path, {"seed": 3, "scenario": "sys002"}) as rec:
        for e in sim_envs + hw_envs:
            rec.write(e)
    with Replayer(mcap_path) as rep:
        replayed_envs = list(rep)

    assert len(replayed_envs) == len(sim_envs) + len(hw_envs)

    def by_type(envs: list[Envelope]) -> dict[str, tuple[dict[str, str], int, str, dict[str, str]]]:
        out: dict[str, tuple[dict[str, str], int, str, dict[str, str]]] = {}
        for e in envs:
            sig = _envelope_schema(e)
            if e.type in out:
                assert sig == out[e.type], f"inconsistent format/types for {e.type}: {sig} != {out[e.type]}"
            out[e.type] = sig
        return out

    sim_map = by_type(sim_envs)
    hw_map = by_type(hw_envs)
    common_types = set(sim_map) & set(hw_map)
    assert {"thermal", "power", "load_cmd", "event", "mode", "housekeeping", "tc_report"} <= common_types
    for t in common_types:
        assert sim_map[t] == hw_map[t], f"SIM vs HW format/type mismatch for {t}"
        assert sim_map[t][1] == SCHEMA_VERSION

    # Replayer yields in log-time (t_aligned_us) order, preserving write order on ties.
    expected = sorted(sim_envs + hw_envs, key=lambda e: e.t_aligned_us)
    for orig, rep_env in zip(expected, replayed_envs):
        assert rep_env.kind == orig.kind
        assert rep_env.replayed is True
        assert _envelope_schema(rep_env) == _envelope_schema(orig)
        if orig.type == "thermal" and math.isnan(orig.payload.temp_c):
            assert math.isnan(rep_env.payload.temp_c)
        else:
            assert rep_env.payload == orig.payload

    assert sum(1 for e in replayed_envs if e.kind is SourceKind.SIM and e.replayed) == len(sim_envs)
    assert sum(1 for e in replayed_envs if e.kind is SourceKind.HW and e.replayed) == len(hw_envs)


def test_ZV_TH_001_lab_twin_tracks_calibrated_virtual_rig_within_1p5c(tmp_path: Path) -> None:
    """ZV-TH-001: In lab mode, calibrated TwinStage tracks a held-out virtual rig seed within +-1.5 C p95.

    Validated against the virtual rig model pending Stage 2 physical hardware bring-up.
    """
    net, power = ThermalNetwork.from_yaml(LAB_YAML), PowerModel.from_yaml(LAB_YAML)
    prof = design_excitation(net, power, {
        "n_steps": 6,
        "cooldown_s": 300.0,
        "secondary": {"payload": [0.0, 1.5]},
    })
    rec = tmp_path / "lab_calib.mcap"
    bench = VirtualBench(seed=11, ground=False, record_path=rec)
    done = bench.run_tcs(prof.telecommands, prof.duration_s)
    bench.close()
    assert all("COMPLETED" in stages for _, stages in done)

    run = load_run(rec, net, power)
    cal = calibrate(LAB_YAML, [run])
    overlay = write_calibration(cal, tmp_path, "zv_th_001", base_path=LAB_YAML)
    merged = write_merged(LAB_YAML, overlay, tmp_path / "lab_merged.yaml")

    # Evaluate on a held-out seed (29 != calibration fit seed 11) in lab mode to steady state.
    rig = RigModel(seed=29)
    rig.crc_prob = 0.0
    twin = TwinStage.from_yaml(
        merged,
        step_s=1.0,
        decimation=1,
        ensemble=0,
        primary_source="hw.probe.{node}",
        load_sources=("onboard.supervisor",),
        init_from_measurement=True,
    )
    assert twin.net.environment is not None and twin.net.environment.kind == "lab"

    errors: dict[str, list[float]] = {n: [] for n in twin.net.node_ids}
    total_steps = 18000  # 1800 s at 100 ms steps: thermal steady state on the bench rig
    for step_idx in range(total_steps):
        if step_idx % 10 == 0:
            t_dev = rig.clock.read(rig.t_us)
            rig.handle_tc(Envelope("ground.tc", SourceKind.GROUND, step_idx, t_dev,
                                   Housekeeping({"ground_heartbeat": 1.0})))
        outs = rig.step()
        for ch, env in outs:
            if ch != "tm":
                continue
            emitted = twin.process(env)
            if step_idx >= total_steps - 3000:  # final 300 s = steady-state window
                for out_env in emitted:
                    if out_env.type == "residual" and out_env.payload.channel.startswith("thermal."):
                        node = out_env.payload.channel.split(".", 1)[1]
                        if node in errors:
                            errors[node].append(abs(out_env.payload.value))

    p95_err_by_node = {n: float(np.percentile(vals, 95)) for n, vals in errors.items() if vals}
    assert set(p95_err_by_node) == set(twin.net.node_ids)
    assert max(p95_err_by_node.values()) <= ZV_TH_001_LIMIT_C, p95_err_by_node


def test_ZV_TH_002_temperature_predictions_include_90pct_band() -> None:
    """ZV-TH-002: TwinPrediction now-casts and net.forecast() include ordered, widening 90 % bands."""
    for cfg_path in (SPACECRAFT_YAML, REPO_ROOT / "config" / "thermal" / "lab_rig.yaml"):
        net = ThermalNetwork.from_yaml(cfg_path)
        power = PowerModel.from_yaml(cfg_path)
        twin = TwinStage(net, power, step_s=1.0, decimation=1, ensemble=16, seed=7)
        t_us = 0
        preds: list[TwinPrediction] = []
        for s in range(1, 31):
            t_us = s * 1_000_000
            outs = twin.process(Envelope("sim.probe.fpga", SourceKind.SIM, s, t_us,
                                         ThermalReading("fpga", 22.0)))
            preds.extend(e.payload for e in outs if isinstance(e.payload, TwinPrediction))

        assert len(preds) >= len(net.nodes)
        seen_nodes = {p.node for p in preds}
        assert seen_nodes == set(net.node_ids)
        for p in preds:
            assert all(math.isfinite(v) for v in (p.temp_c, p.band_lo_c, p.band_hi_c))
            assert p.band_lo_c <= p.temp_c <= p.band_hi_c
            assert p.band_hi_c > p.band_lo_c

        state = net.initial_state(22.0)
        node_power = power.node_heat_w(power.nominal_loads())
        widths: dict[str, list[float]] = {n: [] for n in net.node_ids}
        for horizon_s in (300.0, 900.0, 3600.0):
            fc = net.forecast(state, horizon_s, node_power, net.environment, t_s=0.0, ensemble=64, seed=42)
            assert set(fc.keys()) == set(net.node_ids)
            for node, (mean, lo90, hi90) in fc.items():
                assert all(math.isfinite(v) for v in (mean, lo90, hi90)), (cfg_path.name, horizon_s, node)
                assert lo90 <= mean <= hi90, (cfg_path.name, horizon_s, node, mean, lo90, hi90)
                assert hi90 > lo90, (cfg_path.name, horizon_s, node, mean, lo90, hi90)
                widths[node].append(hi90 - lo90)
        # Median band width across nodes grows monotonically with horizon (5 min <= 15 min <= 60 min).
        med_widths = [float(np.median([widths[n][i] for n in net.node_ids])) for i in range(3)]
        assert med_widths[0] <= med_widths[1] <= med_widths[2], (cfg_path.name, med_widths)


def test_ZV_AUT_001_autopsy_report_cites_telemetry_config_hash_git_sha(tmp_path: Path) -> None:
    """ZV-AUT-001: Autopsy reports cite telemetry links, valid config hash, git SHA, UNKNOWN, and sum(p)=1."""
    sc = load_scenario("parasitic_load")
    rec_path = tmp_path / "aut_check.mcap"
    pipe = Pipeline(seed=1, scenario=sc, anomaly_preset=SHORT_WARMUP_PRESET, record_path=rec_path)
    pipe.run_until(pipe.preroll_us + 450_000_000)
    pipe.finish()

    assert pipe.ground.autopsy.reports, "expected at least one autopsy report"
    iid = next(iter(pipe.ground.autopsy.reports))
    hidden = pipe.ground.autopsy.get(iid, reveal=False)
    shown = pipe.ground.autopsy.get(iid, reveal=True)
    assert hidden is not None and shown is not None

    rep = hidden["report"]
    md = hidden["markdown"]
    prov = rep["provenance"]
    assert prov["config_hash"] == pipe.config_hash and HEX_SHA_RE.match(prov["config_hash"])
    assert prov["git_sha"] == pipe.git_sha and HEX_SHA_RE.match(prov["git_sha"])
    assert prov["recording"] == "aut_check.mcap"
    assert len(prov["library_hash"]) == 64 and HEX_SHA_RE.match(prov["library_hash"])

    assert len(rep["measured"]) >= 1
    for fact in rep["measured"]:
        assert fact["channel"], f"measured fact missing channel: {fact}"
        link = fact["link"]
        assert link["channel"] and link["t_from_us"] <= link["t_to_us"]

    hyps = rep["hypotheses"]
    assert hyps
    assert any(h["fault"] == UNKNOWN for h in hyps), "UNKNOWN hypothesis must be present"
    assert sum(h["prob"] for h in hyps) == pytest.approx(1.0, abs=1e-4)
    for h in hyps:
        assert 0.0 <= h["prob"] <= 1.0
        assert isinstance(h["evidence_for"], list) and isinstance(h["evidence_against"], list)

    assert "ground_truth" not in rep and "GROUND TRUTH" not in md
    assert "ground_truth" in shown["report"] and "GROUND TRUTH" in shown["markdown"]
    for token in (pipe.config_hash[:7], pipe.git_sha[:7], "aut_check.mcap",
                  "MEASURED", "TIMELINE", "CORRELATION", "HYPOTHESES", "STATUS"):
        assert token in md, f"missing {token!r} in autopsy markdown"


def _parse_mosquitto_conf(path: Path) -> dict[str, list[str]]:
    cfg: dict[str, list[str]] = {}
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        key, _, val = line.partition(" ")
        cfg.setdefault(key.strip(), []).append(val.strip())
    return cfg


def _parse_mosquitto_acl(path: Path) -> tuple[list[tuple[str, str]], dict[str, list[tuple[str, str]]]]:
    patterns: list[tuple[str, str]] = []
    users: dict[str, list[tuple[str, str]]] = {}
    cur_user: str | None = None
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        parts = line.split()
        if parts[0] == "pattern" and len(parts) == 3:
            patterns.append((parts[1], parts[2]))
        elif parts[0] == "user" and len(parts) == 2:
            cur_user = parts[1]
            users.setdefault(cur_user, [])
        elif parts[0] == "topic" and len(parts) == 3 and cur_user is not None:
            users[cur_user].append((parts[1], parts[2]))
    return patterns, users


def test_ZV_SEC_001_mosquitto_rejects_anonymous_and_enforces_per_node_acl(tmp_path: Path) -> None:
    """ZV-SEC-001: Mosquitto disables anonymous access and enforces per-node credential & topic ACLs."""
    cfg = _parse_mosquitto_conf(MOSQUITTO_CONF)
    assert cfg.get("allow_anonymous") == ["false"]
    assert cfg.get("password_file"), "password_file must be set"
    assert cfg.get("acl_file"), "acl_file must be set"
    listeners = cfg.get("listener", [])
    assert listeners, "listener must be configured"
    for lst in listeners:
        tokens = ["listener", *lst.split()]
        assert len(tokens) == 3, f"listener must specify port and explicit bind address (3 tokens): {lst!r}"
        bind_addr = tokens[2]
        assert bind_addr not in ("0.0.0.0", "::", "*"), f"listener must not bind wildcard address: {lst!r}"

    patterns, users = _parse_mosquitto_acl(MOSQUITTO_ACL)
    assert ("write", "zvezda/%u/tm") in patterns
    assert ("write", "zvezda/%u/sync") in patterns
    assert ("write", "zvezda/%u/tc_ack") in patterns
    assert ("read", "zvezda/%u/tc") in patterns
    # Ensure no pattern lets arbitrary nodes write telecommands or read another node's telemetry.
    assert not any(access in ("write", "readwrite") and topic.endswith("/tc") for access, topic in patterns)
    assert not any(access in ("read", "readwrite") and topic.endswith("/tm") for access, topic in patterns)

    # Only `ground` may publish to `zvezda/+/tc`.
    tc_writers = [u for u, rules in users.items()
                  if any(acc in ("write", "readwrite") and "+/tc" in top for acc, top in rules)]
    assert tc_writers == ["ground"]
    ground_rules = set(users["ground"])
    assert ("read", "zvezda/+/tm") in ground_rules
    assert ("read", "zvezda/+/sync") in ground_rules
    assert ("read", "zvezda/+/tc_ack") in ground_rules
    assert ("write", "zvezda/+/tc") in ground_rules

    if MOSQUITTO is None or MOSQUITTO_PASSWD is None:
        pytest.skip("mosquitto / mosquitto_passwd not installed (live broker check skipped)")

    # Live broker test using the actual deploy/mosquitto/acl rules and temp password file.
    passwd_file = tmp_path / "passwd"
    for i, (user, pw) in enumerate((("node1", "pw-node1"), ("node2", "pw-node2"), ("ground", "pw-ground"))):
        flags = ["-b", "-c"] if i == 0 else ["-b"]
        subprocess.run([MOSQUITTO_PASSWD, *flags, str(passwd_file), user, pw], check=True)

    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]

    conf_file = tmp_path / "mosquitto.conf"
    conf_file.write_text(
        f"listener {port} 127.0.0.1\n"
        f"protocol mqtt\n"
        f"allow_anonymous false\n"
        f"password_file {passwd_file}\n"
        f"acl_file {MOSQUITTO_ACL}\n"
        f"persistence false\n"
        f"set_tcp_nodelay true\n",
        encoding="utf-8",
    )
    proc = subprocess.Popen([MOSQUITTO, "-c", str(conf_file)],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    clients: list[mqtt.Client] = []
    try:
        broker_ready = False
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            with socket.socket() as probe:
                if probe.connect_ex(("127.0.0.1", port)) == 0:
                    broker_ready = True
                    break
            time.sleep(0.05)
        assert broker_ready, f"mosquitto did not start listening on 127.0.0.1:{port} within 5 s"

        # 1. Anonymous client must be rejected.
        anon_rc: list[int] = []
        anon_done = threading.Event()
        anon = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="anon-test")
        anon.on_connect = lambda _c, _u, _f, rc, _p=None: (anon_rc.append(rc.value), anon_done.set())
        anon.connect("127.0.0.1", port, keepalive=10)
        anon.loop_start()
        clients.append(anon)
        assert anon_done.wait(3.0), "anonymous CONNACK timed out"
        assert anon_rc[0] != 0, f"anonymous client was unexpectedly accepted: rc={anon_rc[0]}"

        # Helper to connect an authenticated client.
        def connect_auth(user: str, pw: str, subs: list[str]) -> tuple[mqtt.Client, list[tuple[str, bytes]]]:
            inbox: list[tuple[str, bytes]] = []
            ready = threading.Event()
            cl = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"test-{user}")
            cl.username_pw_set(user, pw)
            cl.on_connect = lambda c, _u, _f, rc, _p=None: (
                [c.subscribe(t, qos=1) for t in subs] if rc.value == 0 else None,
                ready.set() if rc.value == 0 else None,
            )
            cl.on_message = lambda _c, _u, msg: inbox.append((msg.topic, msg.payload))
            cl.connect("127.0.0.1", port, keepalive=10)
            cl.loop_start()
            clients.append(cl)
            assert ready.wait(3.0), f"{user} failed to connect"
            return cl, inbox

        node1, n1_in = connect_auth("node1", "pw-node1", ["zvezda/node1/tc", "zvezda/node2/tm"])
        _node2, n2_in = connect_auth("node2", "pw-node2", ["zvezda/node2/tc", "zvezda/node1/tm"])
        ground, g_in = connect_auth("ground", "pw-ground", ["zvezda/+/tm"])
        time.sleep(0.2)

        # 2. node1 can publish its own tm; ground receives it, node2 does NOT.
        node1.publish("zvezda/node1/tm", b"from-node1", qos=1).wait_for_publish(2.0)
        # 3. node1 CANNOT spoof node2's tm or publish tc to node1/node2.
        node1.publish("zvezda/node2/tm", b"spoofed-tm", qos=1)
        node1.publish("zvezda/node1/tc", b"spoofed-tc", qos=1)
        # 4. ground CAN publish tc to node1; node1 receives it, node2 does NOT.
        ground.publish("zvezda/node1/tc", b"cmd-from-ground", qos=1).wait_for_publish(2.0)
        time.sleep(0.4)

        assert ("zvezda/node1/tm", b"from-node1") in g_in
        assert ("zvezda/node2/tm", b"spoofed-tm") not in g_in
        assert ("zvezda/node1/tm", b"from-node1") not in n2_in
        assert ("zvezda/node1/tc", b"cmd-from-ground") in n1_in
        assert ("zvezda/node1/tc", b"spoofed-tc") not in n1_in
        assert ("zvezda/node1/tc", b"cmd-from-ground") not in n2_in
    finally:
        for cl in clients:
            cl.loop_stop()
            cl.disconnect()
        proc.terminate()
        proc.wait(timeout=5)
