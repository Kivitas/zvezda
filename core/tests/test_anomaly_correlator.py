from zvezda.anomaly import IncidentCorrelator
from zvezda.messages import Envelope, Event, Housekeeping, Severity, SourceKind

S = 1_000_000


def ev(t_s, code, subsystem, channel, seq, sev=Severity.MEDIUM, first=None, src="ground.anomaly"):
    data = {"stat": 1.0, "threshold": 1.0, "direction": "+", "first_t_us": int((first or t_s) * S)}
    return Envelope(source_id=src, kind=SourceKind.GROUND, seq=seq, t_aligned_us=int(t_s * S),
                    payload=Event(code=code, severity=sev, subsystem=subsystem, channel=channel, message="",
                                  data=data))


def tick(t_s):
    return Envelope(source_id="sim.hk", kind=SourceKind.SIM, seq=1, t_aligned_us=int(t_s * S),
                    payload=Housekeeping(params={}))


def feed(c, envs):
    out = []
    for e in envs:
        out += c.process(e)
    return [(o.payload.code, o.payload.data) for o in out]


def test_group_update_close_and_ids():
    c = IncidentCorrelator(window_s=120)
    out = feed(c, [
        ev(10, "ANOM_CUSUM", "power", "power.bus_5v", 1, first=5),
        ev(40, "ANOM_CUSUM", "thermal", "thermal.regulator", 2, sev=Severity.HIGH),
        ev(45, "FAULT_INJECTED", "power", "power.bus_5v", 1, src="sim.fault"),   # ignored
        ev(50, "ANOM_CUSUM", "sonar", "sonar.range", 3),                        # not connected
        ev(100, "PLAUS_STUCK", "structure", "thermal.structure", 4),            # via thermal
        tick(200),                                                             # INC-0002 closes
        tick(220),                                                             # INC-0001 still open
        tick(221),                                                             # INC-0001 closes
        ev(300, "ANOM_EWMA", "thermal", "thermal.fpga", 5),
    ])
    codes = [c_ for c_, _ in out]
    assert codes == ["INCIDENT_OPEN", "INCIDENT_UPDATE", "INCIDENT_OPEN", "INCIDENT_UPDATE",
                     "INCIDENT_CLOSE", "INCIDENT_CLOSE", "INCIDENT_OPEN"]
    ids = [d["incident_id"] for _, d in out]
    assert ids == ["INC-0001", "INC-0001", "INC-0002", "INC-0001", "INC-0002", "INC-0001", "INC-0003"]
    close1 = out[5][1]
    assert close1["event_ids"] == ["ground.anomaly:1", "ground.anomaly:2", "ground.anomaly:4"]
    assert close1["event_codes"] == ["ANOM_CUSUM", "ANOM_CUSUM", "PLAUS_STUCK"]
    assert close1["channels"] == ["power.bus_5v", "thermal.regulator", "thermal.structure"]
    assert close1["first_channel"] == "power.bus_5v"
    assert close1["first_t_us"] == 10 * S and close1["last_t_us"] == 100 * S
    assert close1["onset_t_us"] == 5 * S
    assert close1["t_close_us"] == 220 * S
    assert len(c.closed) == 2 and c.open_incidents == ["INC-0003"]


def test_severity_is_max_and_flush():
    c = IncidentCorrelator()
    c.process(ev(0, "ANOM_CUSUM", "thermal", "thermal.a", 1, sev=Severity.LOW))
    up = c.process(ev(1, "PLAUS_RANGE", "thermal", "thermal.a", 2, sev=Severity.HIGH))
    assert up[0].payload.severity == Severity.HIGH
    closed = c.flush(5 * S)
    assert [e.payload.code for e in closed] == ["INCIDENT_CLOSE"]
    assert c.open_incidents == []


def test_window_gap_opens_new_incident():
    c = IncidentCorrelator(window_s=60)
    out = feed(c, [ev(0, "ANOM_CUSUM", "power", "power.x", 1), ev(61, "ANOM_CUSUM", "power", "power.x", 2)])
    assert [x[0] for x in out] == ["INCIDENT_OPEN", "INCIDENT_CLOSE", "INCIDENT_OPEN"]
    assert out[-1][1]["incident_id"] == "INC-0002"


def test_custom_graph_and_own_events_ignored():
    c = IncidentCorrelator(edges=[("power", "comms")])
    o1 = c.process(ev(0, "ANOM_CUSUM", "power", "power.x", 1))
    o2 = c.process(ev(1, "ANOM_CUSUM", "thermal", "thermal.x", 2))  # power-thermal not in custom graph
    o3 = c.process(o1[0])  # own INCIDENT_OPEN fed back
    assert o2[0].payload.data["incident_id"] == "INC-0002" and o3 == []


def test_fault_markers_ignored_and_fdir_attaches_by_channel():
    """FAULT_* never join (ground truth); FDIR_* join their incident by channel but never open one."""
    c = IncidentCorrelator(window_s=60, edges=[("power", "thermal")],
                           channel_subsystems={"thermal.battery": "power", "power.bus_5v": "power"})
    out = feed(c, [
        ev(1, "FDIR_HOST_LOST", "fdir", "host.heartbeat", 1, src="onboard.supervisor"),   # nothing open
        ev(2, "ANOM_CUSUM", "sonar", "sonar.range", 2),
        ev(3, "ANOM_CUSUM", "thermal", "thermal.fpga", 3),
        ev(4, "FDIR_LIMIT_RED", "fdir", "thermal.fpga@sim.probe.fpga", 4, sev=Severity.CRITICAL,
           src="onboard.supervisor"),
        ev(5, "FAULT_CLEARED", "fdir", "", 5, src="onboard.tc"),
        ev(6, "FAULT_INJECTED", "power", "power.bus_5v", 6, src="onboard.tc"),
        ev(7, "FDIR_LOAD_SHED", "fdir", "power.bus_5v", 7, src="onboard.supervisor"),    # via subsystem
        ev(50, "FDIR_ISOLATE", "fdir", "host.heartbeat", 8, src="onboard.supervisor"),   # unconnected
    ])
    assert [x for x, _ in out] == ["INCIDENT_OPEN", "INCIDENT_OPEN", "INCIDENT_UPDATE", "INCIDENT_UPDATE"]
    d = out[-1][1]
    assert d["incident_id"] == "INC-0002"
    assert d["event_codes"] == ["ANOM_CUSUM", "FDIR_LIMIT_RED", "FDIR_LOAD_SHED"]
    assert d["last_t_us"] == 3 * S          # attach-only events do not extend the window
    assert out[2][1]["incident_id"] == "INC-0002"
    out = feed(c, [tick(64)])
    closed = {x["incident_id"]: x for _, x in out}
    assert set(closed) == {"INC-0001", "INC-0002"}
