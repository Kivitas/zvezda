"""HTTP / WS API against CONTRACTS.md and what ui/src/api/client.ts calls."""
import time

import pytest
from fastapi.testclient import TestClient

from zvezda.anomaly import SHORT_WARMUP_PRESET
from zvezda.api.app import create_app

ENVELOPE_KEYS = {"schema_version", "source_id", "kind", "replayed", "seq", "t_sample_device_us", "t_host_rx_us",
                 "t_aligned_us", "sync_uncertainty_us", "type", "payload"}


@pytest.fixture(scope="module")
def client():
    app = create_app(anomaly_preset=SHORT_WARMUP_PRESET, preroll_s=None, record=False, speed=50)
    with TestClient(app) as c:
        yield c


def _wait(pred, timeout=20.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        v = pred()
        if v:
            return v
        time.sleep(0.1)
    raise AssertionError("timed out")


def test_ZV_SYS_001_autostart_nominal_and_websocket_batches(client):
    def live():
        j = client.get("/api/health").json()
        return j if j["t_us"] > 365_000_000 else None

    h = _wait(live)
    assert h["ok"] is True and h["running"] is True and h["mode"] == "NOMINAL" and h["scenario"] == "nominal"
    with client.websocket_connect("/ws/telemetry") as ws:
        seen, n = set(), 0
        while n < 6 or not {"thermal", "prediction", "residual", "power"} <= seen:
            msg = ws.receive_json()
            assert set(msg) == {"batch"}
            for env in msg["batch"]:
                assert set(env) == ENVELOPE_KEYS
                seen.add(env["type"])
                assert env["source_id"] != "sim.ir_array"
                if env["type"] == "prediction":
                    assert env["payload"]["horizon_s"] == 0.0
            n += 1
    by_src = {}
    with client.websocket_connect("/ws/telemetry") as ws:
        for _ in range(4):
            for env in ws.receive_json()["batch"]:
                by_src.setdefault(env["source_id"], []).append(env["seq"])
    seqs = by_src["sim.probe.fpga"]
    assert seqs == list(range(seqs[0], seqs[0] + len(seqs)))          # contiguous per source


def test_model_and_scenarios(client):
    m = client.get("/api/model").json()
    assert {"nodes", "links", "load_groups"} <= set(m)
    n = m["nodes"][0]
    assert {"id", "name", "subsystem", "pos", "size", "limit_c"} <= set(n) and len(n["pos"]) == 3
    assert {g["id"] for g in m["load_groups"]} == {"bus_5v", "bus_3v3", "heater_1", "payload"}
    sc = client.get("/api/scenarios").json()
    assert sc[0]["id"] == "nominal" and {"cfs1", "parasitic_load"} <= {s["id"] for s in sc}
    assert set(sc[0]) == {"id", "name", "description", "duration_s"}


def test_forecast(client):
    f = client.get("/api/forecast?horizon_s=900").json()
    assert set(f["fpga"]) == {"mean", "lo", "hi"} and f["fpga"]["lo"] <= f["fpga"]["mean"] <= f["fpga"]["hi"]
    assert client.get("/api/forecast?horizon_s=-1").status_code == 422


def test_loads_and_telecommands_arm_execute(client):
    r = client.post("/api/loads", json={"group": "payload", "power_w": 1.2})
    assert r.status_code == 200 and r.json()["stage"] == "COMPLETED"
    assert client.post("/api/loads", json={"group": "payload", "power_w": 5.0}).status_code == 409   # hazardous
    assert client.post("/api/loads", json={"group": "nope", "power_w": 1}).status_code == 404
    a = client.post("/api/tc", json={"command": "SET_LOAD", "args": {"group": "payload", "power_w": 2.5},
                                     "step": "arm"}).json()
    assert a["stage"] == "ARMED" and isinstance(a["tc_id"], int)
    e = client.post("/api/tc", json={"command": "SET_LOAD", "args": {"group": "payload", "power_w": 2.5,
                                                                      "tc_id": a["tc_id"]}, "step": "execute"}).json()
    assert e["tc_id"] == a["tc_id"] and e["stage"] == "COMPLETED"
    bad = client.post("/api/tc", json={"command": "SELF_DESTRUCT", "args": {}, "step": "execute"}).json()
    assert bad["stage"] == "REJECTED"
    assert client.post("/api/tc", json={"command": "MODE_RECOVER", "args": {}, "step": "go"}).status_code == 400


def test_sim_control(client):
    assert client.post("/api/sim/control", json={"action": "pause"}).json()["paused"] is True
    t = client.get("/api/health").json()["t_us"]
    time.sleep(0.3)
    assert client.get("/api/health").json()["t_us"] == t
    r = client.post("/api/sim/control", json={"action": "resume", "speed": 500}).json()
    assert r["paused"] is False and r["speed"] == 50.0
    assert client.post("/api/sim/control", json={"action": "explode"}).status_code == 400


def test_fault_injection_incident_and_reveal(client):
    assert client.post("/api/faults", json={"fault": "gremlins", "target": "x", "magnitude": 1}).status_code == 400
    run = client.post("/api/scenarios/parasitic_load/run", json={"seed": 1, "speed": 50}).json()
    assert run["run_id"].endswith("parasitic_load-s1")
    assert client.post("/api/scenarios/nope/run", json={}).status_code == 404
    inc = _wait(lambda: client.get("/api/incidents").json(), timeout=30)
    assert {"incident_id", "title", "severity", "t_us"} <= set(inc[0])
    iid = inc[0]["incident_id"]
    body = client.get(f"/api/incidents/{iid}").json()
    assert set(body) == {"report", "markdown"} and "ground_truth" not in body["report"]
    assert body["report"]["hypotheses"] and body["markdown"].startswith("# ZVEZDA INCIDENT REPORT")
    rev = client.get(f"/api/incidents/{iid}?reveal=1").json()
    assert rev["report"]["ground_truth"]["labels"] == ["parasitic_load"]
    assert client.get("/api/incidents/INC-9999").status_code == 404
    r = client.post("/api/faults", json={"fault": "sensor_stuck", "target": "mcu", "magnitude": 0, "duration_s": 5})
    assert r.status_code == 200 and r.json()["stage"] == "COMPLETED"
    reset = client.post("/api/sim/control", json={"action": "reset"}).json()
    assert reset["scenario"] == "parasitic_load" and reset["t_us"] < 5_000_000
