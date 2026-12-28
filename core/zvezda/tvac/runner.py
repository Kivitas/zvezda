"""Run a TVAC-lite profile through the ground telecommand path.

* :func:`run_virtual` -- in-process virtual rig + HIL ground (:class:`~zvezda.tvac.bench.VirtualBench`):
  deterministic, optional calibrated twin, reports twin tracking and residual-detector alarms.
* :func:`run_api` -- a running Mission Control API (``ZVEZDA_SOURCE=hw|virtual``): every heater
  command is ``POST /api/tc`` arm + execute, node state from ``GET /api/health``.
"""
from __future__ import annotations

import json
import math
import time
import urllib.request
from collections import Counter
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from zvezda.calib.metrics import summarize, tracking_metrics

from .controller import NodeStatus, TvacController
from .profile import TvacProfile


@dataclass
class TvacResult:
    """Outcome of one TVAC-lite run."""
    state: str
    commands: list[dict[str, Any]] = field(default_factory=list)   # {t_s, power_w, stages}
    log: list[tuple[float, str, str]] = field(default_factory=list)
    tracking: dict[str, Any] = field(default_factory=dict)
    alarms: dict[str, Any] = field(default_factory=dict)
    heater_applied: list[tuple[float, float]] = field(default_factory=list)
    node_envelopes: list[Any] = field(default_factory=list, repr=False)   # virtual: node telemetry

    def to_dict(self) -> dict[str, Any]:
        return {"state": self.state, "n_commands": len(self.commands), "commands": self.commands,
                "log": [list(x) for x in self.log], "tracking": self.tracking, "alarms": self.alarms}


def run_virtual(profile: TvacProfile, *, seed: int = 1, thermal_config: str | Path | None = None,
                ground: bool = True, thermal_inflation: float | None = None, rig_cfg: Mapping[str, Any] | None = None,
                record_path: str | Path | None = None, events: Mapping[float, Callable[[Any], None]] | None = None,
                tail_s: float = 30.0, warmup_s: float | None = None, settle_s: float = 0.0,
                probe_bias_c: Mapping[str, float] | None = None) -> TvacResult:
    """Play ``profile`` on the in-process virtual rig.

    ``thermal_config``: ground twin config (e.g. a merged calibrated file). ``events``: callbacks
    ``{bench_t_s: fn(bench)}`` to script disturbances (ARM switch off, faults). Alarm counts exclude
    the detector warm-up (``warmup_s``, default the ground's own). ``settle_s``: the rig first runs
    nominal this long and the ground segment starts at the end of it (fresh twin and detectors on a
    settled rig, as after a ground restart); the profile starts ``start_delay_s`` later.
    ``probe_bias_c``: see :class:`~zvezda.tvac.bench.VirtualBench`.
    """
    from .bench import VirtualBench

    bench = VirtualBench(seed=seed, ground=ground, thermal_config=thermal_config,
                         thermal_inflation=thermal_inflation, rig_cfg=rig_cfg, record_path=record_path,
                         record_meta={"tvac_profile": profile.name}, probe_bias_c=probe_bias_c,
                         ground_delay_s=settle_s)
    ctl = TvacController(profile)
    res = TvacResult(state="WAIT")
    pending = sorted((events or {}).items())
    total = settle_s + profile.start_delay_s + profile.duration_s + tail_s

    def hook(b: VirtualBench) -> None:
        while pending and pending[0][0] <= b.t_s + 1e-9:
            pending.pop(0)[1](b)
        if round(b.t_s * 10) % 10 == 0:
            res.heater_applied.append((b.t_s, float(b.rig.plant.applied.get(profile.group, 0.0))))
        st = NodeStatus(mode=b.mode.value, arm_switch=b.arm_switch, link_ok=True, hk_age_s=b.hk_age_s()
                        if b.last_hk_t_us is not None else 0.0)
        if b.t_s < settle_s:
            return
        for tc in ctl.update(b.t_s - settle_s, st):
            stages = b.submit(tc.command, tc.args)
            res.commands.append({"t_s": round(b.t_s, 1), "power_w": tc.args["power_w"], "stages": stages,
                                 "state": ctl.state})

    bench.run_for(total, hook)
    res.state = ctl.state
    res.log = list(ctl.log)
    res.node_envelopes = bench.node_envelopes
    if ground and bench.ground is not None:
        node_ids = list(bench.ground.twin.net.node_ids)
        meas, twin = bench.track.arrays(node_ids)
        per = tracking_metrics(meas, twin, node_ids, 1.0)
        res.tracking = {"per_node": per, "summary": summarize(per)}
        w = bench.ground.warmup_s if warmup_s is None else warmup_s
        alarms = bench.anomaly_events(after_s=w)
        hours = max(1e-9, (bench.t_s - bench.ground_t0_s - w) / 3600.0)
        by_ch = Counter(e.channel for e in alarms)
        res.alarms = {"count": len(alarms), "per_hour": len(alarms) / hours, "hours": hours,
                      "by_channel": dict(by_ch), "warmup_s": w,
                      "thermal_inflation": thermal_inflation}
    bench.close()
    return res


# ===================================================================== HTTP API
class ApiLink:
    """Minimal JSON client for the Mission Control API (``get``/``post`` injectable for tests)."""

    def __init__(self, url: str = "http://127.0.0.1:8000", *, timeout_s: float = 5.0,
                 get: Callable[[str], Any] | None = None, post: Callable[[str, Mapping[str, Any]], Any] | None = None
                 ) -> None:
        self.url = url.rstrip("/")
        self.timeout_s = timeout_s
        self._get = get or self._http_get
        self._post = post or self._http_post

    def _http_get(self, path: str) -> Any:
        with urllib.request.urlopen(self.url + path, timeout=self.timeout_s) as r:
            return json.loads(r.read())

    def _http_post(self, path: str, body: Mapping[str, Any]) -> Any:
        req = urllib.request.Request(self.url + path, data=json.dumps(body).encode(), method="POST",
                                     headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=self.timeout_s) as r:
            return json.loads(r.read())

    def status(self) -> NodeStatus:
        h = self._get("/api/health")
        return NodeStatus(mode=str(h.get("mode", "BOOT")), arm_switch=bool(h.get("arm_switch", False)),
                          link_ok=bool(h.get("running", False)), hk_age_s=0.0)

    def set_load(self, group: str, power_w: float) -> list[str]:
        """``SET_LOAD`` via arm + execute; returns the report stages seen."""
        args = {"group": group, "power_w": float(power_w)}
        a = self._post("/api/tc", {"command": "SET_LOAD", "args": args, "step": "arm"})
        stages = [r["stage"] for r in a.get("reports", [])]
        if a.get("stage") != "ARMED":
            return stages
        e = self._post("/api/tc", {"command": "SET_LOAD", "args": {"tc_id": a["tc_id"]}, "step": "execute"})
        return stages + [r["stage"] for r in e.get("reports", [])]


def run_api(profile: TvacProfile, link: ApiLink, *, poll_s: float = 1.0,
            clock: Callable[[], float] = time.monotonic, sleep: Callable[[float], None] = time.sleep,
            max_s: float | None = None) -> TvacResult:
    """Play ``profile`` against a live API in real time. Always leaves the heater commanded to 0."""
    ctl = TvacController(profile)
    res = TvacResult(state="WAIT")
    t0 = clock()
    limit = profile.start_delay_s + profile.duration_s + 5.0 if max_s is None else max_s
    zero_confirmed = False
    try:
        while ctl.state not in ("ABORTED", "DONE"):
            t = clock() - t0
            if t > limit:
                break
            try:
                st = link.status()
            except OSError:
                st = NodeStatus(mode="UNKNOWN", arm_switch=False, link_ok=False, hk_age_s=math.inf)
            for tc in ctl.update(t, st):
                pw = float(tc.args["power_w"])
                try:
                    stages = link.set_load(tc.args["group"], pw)
                    if pw == 0.0:
                        zero_confirmed = (
                            any(s in ("STARTED", "COMPLETED") for s in stages)
                            and not any(s in ("REJECTED", "FAILED") for s in stages)
                        )
                    else:
                        zero_confirmed = False
                except OSError as exc:
                    stages = [f"ERROR {exc}"]
                    zero_confirmed = False
                res.commands.append({"t_s": round(t, 1), "power_w": tc.args["power_w"], "stages": stages,
                                     "state": ctl.state})
            sleep(poll_s)
    finally:
        if not zero_confirmed:
            try:
                link.set_load(profile.group, 0.0)
            except OSError:
                pass
    res.state = ctl.state
    res.log = list(ctl.log)
    return res


def heater_series(result: TvacResult) -> tuple[np.ndarray, np.ndarray]:
    """(t_s, applied heater W) at 1 Hz from a virtual run."""
    a = np.array(result.heater_applied) if result.heater_applied else np.zeros((0, 2))
    return a[:, 0], a[:, 1]
