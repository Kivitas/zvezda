"""Broker + virtual rig + HIL API, end to end (skipped if mosquitto is not installed)."""
import shutil
import socket
import subprocess
import time

import pytest
from fastapi.testclient import TestClient

from zvezda.api.app import create_app
from zvezda.hw.runner import HilConfig

MOSQUITTO = shutil.which("mosquitto") or shutil.which("mosquitto", path="/usr/sbin")
pytestmark = pytest.mark.skipif(MOSQUITTO is None, reason="mosquitto is not installed")
SPEED = 10.0


def wait(pred, timeout=15.0, what=""):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        v = pred()
        if v:
            return v
        time.sleep(0.05)
    raise AssertionError(f"timed out waiting for {what}")


@pytest.fixture(scope="module")
def broker(tmp_path_factory):
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    conf = tmp_path_factory.mktemp("mqtt") / "mosquitto.conf"
    # anonymous access: for this throw-away, loopback-only test broker
    conf.write_text(f"listener {port} 127.0.0.1\nallow_anonymous true\npersistence false\nset_tcp_nodelay true\n")
    proc = subprocess.Popen([MOSQUITTO, "-c", str(conf)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def up():
        with socket.socket() as s:
            return s.connect_ex(("127.0.0.1", port)) == 0

    try:
        wait(up, what="broker")
        yield port
    finally:
        proc.terminate()
        proc.wait(timeout=5)


@pytest.fixture(scope="module")
def client(broker):
    app = create_app(source="virtual", hil=HilConfig(port=broker, spawn=True), speed=SPEED, record=False)
    with TestClient(app) as c:
        runner = app.state.runner
        runner.rig.model.crc_prob = 0.0
        c.runner = runner
        c.seen = []
        emit = runner._emit

        def capture(envs):
            c.seen.extend(envs)
            emit(envs)

        runner._emit = capture
        wait(lambda: health(c)["mode"] == "NOMINAL" and node(c)["synced"], what="node")
        yield c


def health(c):
    return c.get("/api/health").json()


def node(c):
    return health(c)["link"]["nodes"]["node1"]


def test_readings_arrive_aligned_and_the_twin_gives_residuals(client):
    probes = wait(lambda: [e for e in list(client.seen) if e.source_id == "hw.probe.fpga"
                           and e.sync_uncertainty_us < 200_000][5:], what="aligned readings")
    for e in probes:
        assert e.kind.value == "HW" and e.t_sample_device_us and e.sync_uncertainty_us > 0
        assert abs(e.t_host_rx_us - e.t_aligned_us) < 500_000 * SPEED / 5
    wait(lambda: any(e.type == "residual" and e.payload.channel == "thermal.fpga" for e in list(client.seen)),
         what="residual")
    h, n = health(client), node(client)
    assert h["source"] == "virtual" and h["running"] and n["connected"] and n["stats"]["packets"] > 20
    assert n["stats"]["crc_errors"] == 0 and n["stats"]["decode_errors"] == 0
    m = client.get("/api/model").json()
    assert m["nodes"][0]["limit_c"] == 70.0
    assert "fpga" in client.get("/api/forecast?horizon_s=60").json()
    assert client.post("/api/scenarios/nominal/run", json={}).status_code == 409
    assert client.post("/api/sim/control", json={"action": "pause"}).status_code == 400
    with client.websocket_connect("/ws/telemetry") as ws:
        assert ws.receive_json()["batch"]


def test_heater_telecommand_changes_the_rig(client):
    rig = client.runner.rig.model
    assert client.post("/api/loads", json={"group": "heater_1", "power_w": 1.0}).status_code == 409  # arm first
    body = {"command": "HEATER_ENABLE", "args": {"on": True}}
    armed = client.post("/api/tc", json={**body, "step": "arm"}).json()
    assert armed["stage"] == "ARMED"
    done = client.post("/api/tc", json={"command": "HEATER_ENABLE", "args": {"tc_id": armed["tc_id"]}}).json()
    assert done["stage"] == "STARTED"
    wait(lambda: rig.plant.applied["heater_1"] == 1.0, what="heater on")
    wait(lambda: any(e.type == "tc_report" and e.source_id == "onboard.tc" and e.payload.tc_id == armed["tc_id"]
                     and e.payload.stage == "COMPLETED" for e in list(client.seen)), what="node ack")
    wait(lambda: client.runner.pipeline.ground.twin.loads["heater_1"] == 1.0, what="twin load")
    r = client.post("/api/faults", json={"fault": "sensor_stuck", "target": "mcu"})
    assert r.status_code == 200
    wait(lambda: any(f.fault == "sensor_stuck" for f in rig.plant.faults), what="fault on the rig")


def test_ZV_FDIR_002_heartbeat_loss_puts_the_node_in_safe(client):
    ingest = client.runner.ingest
    ingest.heartbeat_enabled = False          # "pulling the host cable"
    try:
        wait(lambda: health(client)["mode"] == "SAFE", what="SAFE")
    finally:
        ingest.heartbeat_enabled = True
    assert client.runner.rig.model.plant.applied["heater_1"] == 0.0
    wait(lambda: any(e.type == "event" and e.payload.code == "FDIR_HOST_LOST" for e in list(client.seen)),
         what="FDIR_HOST_LOST")
    time.sleep(0.2)
    r = client.post("/api/tc", json={"command": "MODE_RECOVER"}).json()
    assert r["stage"] == "STARTED", r
    wait(lambda: health(client)["mode"] == "NOMINAL", what="recovery")
