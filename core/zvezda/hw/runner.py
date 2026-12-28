"""Live runner for ``ZVEZDA_SOURCE=virtual|hw``: ingest -> ground segment -> WebSocket.

Same surface as :class:`~zvezda.sim.runner.SimRunner`, so the HTTP API treats both alike.
There is no plant and no ground supervisor; time is the ground timeline (:class:`GroundClock`).

Environment variables:

* ``ZVEZDA_MQTT_HOST`` / ``ZVEZDA_MQTT_PORT``       broker (default 127.0.0.1:1883)
* ``ZVEZDA_MQTT_USER`` / ``ZVEZDA_MQTT_PASSWORD``   ground credentials
* ``ZVEZDA_MQTT_CA``                                CA file; set it to use TLS
* ``ZVEZDA_NODE``                                   node id (default node1)
* ``ZVEZDA_VIRTUAL_SPAWN`` = 1                      virtual mode: run the rig in this process
* ``ZVEZDA_VIRTUAL_SEED``                           seed of the spawned rig (default 1)
"""
from __future__ import annotations

import itertools
import math
import os
import threading
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from zvezda.anomaly import SHORT_WARMUP_PRESET
from zvezda.messages import Envelope, Mode, TcReport
from zvezda.record import Recorder, config_hash, git_sha
from zvezda.sim.plant import REPO_ROOT
from zvezda.sim.runner import TICK_S, SimRunner
from zvezda.sim.scenario import Scenario

from . import wire
from .clock import GroundClock
from .ground import LAB_YAML, GroundTcService, HilGround, SupervisorMirror
from .ingest import MqttIngest

SOURCES = ("virtual", "hw")
HIL_CONFIG_FILES = (
    LAB_YAML,
    REPO_ROOT / "config" / "fdir" / "supervisor.yaml",
    REPO_ROOT / "config" / "fdir" / "modes.yaml",
    REPO_ROOT / "config" / "fdir" / "tc.yaml",
    REPO_ROOT / "config" / "autopsy" / "signatures.yaml",
)


@dataclass
class HilConfig:
    """Where the node is."""
    node: str = "node1"
    host: str = "127.0.0.1"
    port: int = 1883
    username: str | None = None
    password: str | None = None
    ca_certs: str | None = None
    spawn: bool = False
    seed: int = 1

    @classmethod
    def from_env(cls, env: Mapping[str, str] | None = None) -> HilConfig:
        e = os.environ if env is None else env
        return cls(node=e.get("ZVEZDA_NODE", "node1"), host=e.get("ZVEZDA_MQTT_HOST", "127.0.0.1"),
                   port=int(e.get("ZVEZDA_MQTT_PORT", "1883")), username=e.get("ZVEZDA_MQTT_USER"),
                   password=e.get("ZVEZDA_MQTT_PASSWORD"), ca_certs=e.get("ZVEZDA_MQTT_CA"),
                   spawn=e.get("ZVEZDA_VIRTUAL_SPAWN") == "1", seed=int(e.get("ZVEZDA_VIRTUAL_SEED", "1")))


class HilPipeline:
    """The ground half of a run. Has the attributes the API reads from a SIM ``Pipeline``."""

    in_preroll = False
    preroll_us = 0

    def __init__(self, clock: GroundClock, send: Any, *, anomaly_preset: Mapping[str, Any] | None,
                 record_path: Path | None, run_id: str, source: str) -> None:
        self.clock = clock
        self.run_id = run_id
        self.config_hash = config_hash([p for p in HIL_CONFIG_FILES if Path(p).is_file()])
        meta = {"config_hash": self.config_hash, "git_sha": git_sha(),
                "recording": record_path.name if record_path else ""}
        self.ground = HilGround(anomaly_preset=anomaly_preset, meta=meta)
        self.mirror = SupervisorMirror(send)
        self.tc = GroundTcService(self.mirror, emulated=source == "virtual")
        self.finished = False
        self.recorder: Recorder | None = None
        if record_path is not None:
            record_path.parent.mkdir(parents=True, exist_ok=True)
            self.recorder = Recorder(record_path, {**meta, "run_id": run_id, "source": source,
                                                   "anomaly_preset": dict(anomaly_preset or {}),
                                                   "created_by": "zvezda.hw"})

    @property
    def t_us(self) -> int:
        return self.clock.now_us()

    @property
    def live_t_s(self) -> float:
        return self.t_us / 1e6

    @property
    def mode(self) -> Mode:
        return self.mirror.mode

    def process(self, env: Envelope) -> list[Envelope]:
        """One input envelope (from the node, or ground TC); returns it plus the ground outputs."""
        self.mirror.observe(env)
        if isinstance(env.payload, TcReport) and env.source_id != wire.TC_SOURCE:
            self.tc.on_node_report(env.payload)
        out = [env, *self.ground.process(env)]
        self._record(out)
        return out

    def _record(self, envs: list[Envelope]) -> None:
        if self.recorder is not None:
            for e in envs:
                self.recorder.write(e)

    def submit_tc(self, command: str, args: Mapping[str, Any] | None, step: str) -> tuple[int, list[Envelope]]:
        tc_id, envs = self.tc.submit(command, dict(args or {}), self.t_us, step)
        return tc_id, [x for e in envs for x in self.process(e)]

    def tick(self) -> list[Envelope]:
        return [x for e in self.tc.tick(self.t_us) for x in self.process(e)]

    def finish(self) -> list[Envelope]:
        if self.finished:
            return []
        self.finished = True
        out = self.ground.flush(self.t_us)
        self._record(out)
        if self.recorder is not None:
            self.recorder.close()
        return out

    def forecast(self, horizon_s: float) -> dict[str, dict[str, float]]:
        fc = self.ground.twin.forecast(float(horizon_s))
        return {n: {"mean": m, "lo": lo, "hi": hi} for n, (m, lo, hi) in fc.items()}


def _finite(value: Any) -> bool:
    if isinstance(value, float):
        return math.isfinite(value)
    if isinstance(value, Mapping):
        return all(_finite(v) for v in value.values())
    if isinstance(value, (list, tuple)):
        return all(_finite(v) for v in value)
    return True


class HilRunner(SimRunner):
    """Runner for a node on MQTT (virtual rig or real hardware).

    ``speed`` applies to the virtual rig only and must equal the rig's ``--speed``.
    """

    def __init__(self, source: str = "virtual", cfg: HilConfig | None = None, *,
                 record_dir: str | Path | None = REPO_ROOT / "recordings" / "tmp",
                 anomaly_preset: Mapping[str, Any] | None = SHORT_WARMUP_PRESET, speed: float = 1.0,
                 history_s: float = 300.0) -> None:
        if source not in SOURCES:
            raise ValueError(f"HIL source must be one of {SOURCES}, got {source!r}")
        super().__init__(record_dir=record_dir, anomaly_preset=anomaly_preset, history_s=history_s)
        self.source = source
        self.cfg = cfg or HilConfig()
        self.speed = float(speed) if source == "virtual" else 1.0
        self.pipeline: HilPipeline | None = None  # type: ignore[assignment]
        self.ingest: MqttIngest | None = None
        self.rig: Any = None
        self._rlock = threading.RLock()
        self._run_no = itertools.count(1)
        self._clears: list[tuple[int, str]] = []

    # ------------------------------------------------------------ lifecycle
    def start(self, scenario_id: str = "", seed: int | None = None, speed: float | None = None,
              open_ended: bool | None = None) -> str:
        """Start (or restart) the ground segment; the link stays up across restarts."""
        with self._rlock:
            if self.pipeline is not None:
                self.pipeline.finish()
            self.run_id = f"run-{next(self._run_no):03d}-{self.source}"
            path = self.record_dir / f"{self.run_id}.mcap" if self.record_dir else None
            if self.ingest is None:
                self._open_link()
            self.pipeline = HilPipeline(self.ingest.clock, self._send, anomaly_preset=self.anomaly_preset,
                                        record_path=path, run_id=self.run_id, source=self.source)
            self._history.clear()
            self._outbox.clear()
            return self.run_id

    def _open_link(self) -> None:
        c = self.cfg
        clock = GroundClock(self.speed)
        self.ingest = MqttIngest((c.node,), c.host, c.port, username=c.username, password=c.password,
                                 tls={"ca_certs": c.ca_certs} if c.ca_certs else None, clock=clock)
        self.ingest.start(wait_s=3.0)
        if self.source == "virtual" and c.spawn:
            from zvezda.virtual_rig import VirtualRig, load_config

            rig_cfg = load_config()
            rig_cfg.update(node=c.node, broker={"host": c.host, "port": c.port, "ca_certs": c.ca_certs})
            self.rig = VirtualRig(rig_cfg, seed=c.seed, speed=self.speed)
            self.rig.start()

    def _send(self, tc_id: int, payload: Any) -> bool:
        assert self.ingest is not None
        env = wire.ground_envelope(wire.TC_SOURCE, tc_id, self.ingest.clock.now_us(), payload)
        return self.ingest.send_tc(self.cfg.node, env)

    def close(self) -> None:
        if self.rig is not None:
            self.rig.stop()
            self.rig = None
        if self.ingest is not None:
            self.ingest.stop()
        with self._rlock:
            if self.pipeline is not None:
                self.pipeline.finish()
        self.ingest = None

    async def stop_background(self) -> None:
        pipeline = self.pipeline
        self.pipeline = None                  # SimRunner must not finish it before the link is down
        await super().stop_background()
        self.pipeline = pipeline
        self.close()

    def reset(self) -> str:
        return self.start()

    def control(self, action: str, speed: float | None = None) -> dict[str, Any]:
        if action != "reset" or speed is not None:
            raise ValueError("a live node cannot be paused or re-timed; only 'reset' (ground segment) is valid")
        self.reset()
        return self.status()

    @staticmethod
    def scenarios() -> list[Scenario]:
        return []

    # ------------------------------------------------------------ operator actions
    def telecommand(self, command: str, args: Mapping[str, Any] | None, step: str = "execute"
                    ) -> tuple[int, list[Envelope]]:
        with self._rlock:
            self._refresh_link()
            tc_id, envs = self._require().submit_tc(command, args, step)
            self._emit(envs)
        return tc_id, envs

    def inject_fault(self, fault: str, target: str, magnitude: float, duration_s: float | None = None
                     ) -> tuple[int, list[Envelope]]:
        """Virtual rig only: arm and execute FAULT_INJECT (the arm switch interlock still applies)."""
        if self.source != "virtual":
            raise RuntimeError("real hardware has no software fault injection")
        args = {"fault": fault, "target": target, "magnitude": float(magnitude)}
        tc_id, envs = self.telecommand("FAULT_INJECT", args, "arm")
        if any(isinstance(e.payload, TcReport) and e.payload.stage == "ARMED" for e in envs):
            tc_id, more = self.telecommand("FAULT_INJECT", {"tc_id": tc_id}, "execute")
            envs += more
            if duration_s:
                self._clears.append((self._require().t_us + round(float(duration_s) * 1e6), fault))
        return tc_id, envs

    # ------------------------------------------------------------ loop
    def _refresh_link(self) -> None:
        if self.pipeline is not None and self.ingest is not None:
            self.pipeline.mirror.link_ok = self.ingest.connected and self.ingest.link(self.cfg.node)["connected"]

    def advance(self, wall_dt_s: float = TICK_S) -> int:
        """Process everything received since the last call; returns the number of inputs."""
        with self._rlock:
            p = self.pipeline
            if p is None or p.finished or self.ingest is None:
                return 0
            inputs = self.ingest.poll()
            for env in inputs:
                self._emit(p.process(env))
            self._refresh_link()
            due = [c for c in self._clears if c[0] <= p.t_us]
            for c in due:
                self._clears.remove(c)
                tc_id, envs = p.submit_tc("FAULT_CLEAR", {"fault": c[1]}, "arm")
                self._emit(envs)
                self._emit(p.submit_tc("FAULT_CLEAR", {"tc_id": tc_id, "fault": c[1]}, "execute")[1])
            self._emit(p.tick())
            return len(inputs)

    def _emit(self, envs: list[Envelope]) -> None:
        # NaN is not valid JSON in the browser: drop failed-CRC samples from the stream (they are recorded)
        super()._emit([e for e in envs if _finite(e.to_dict()["payload"])])

    def flush(self) -> int:
        with self._rlock:
            return super().flush()

    def status(self) -> dict[str, Any]:
        with self._rlock:
            p = self.pipeline
            connected = bool(self.ingest and self.ingest.connected)
            nodes = {self.cfg.node: self.ingest.link(self.cfg.node)} if self.ingest else {}
            return {"ok": True, "source": self.source, "mode": p.mode.value if p else "BOOT",
                    "t_us": p.t_us if p else 0, "running": bool(p and not p.finished and connected),
                    "paused": False, "speed": self.speed, "run_id": self.run_id, "scenario": "",
                    "preroll": False, "live_t_s": round(p.live_t_s, 1) if p else 0.0,
                    "finished": bool(p and p.finished),
                    "arm_switch": bool(p and p.mirror.arm_switch),
                    "link": {"broker_connected": connected,
                             "error": self.ingest.last_error if self.ingest else "", "nodes": nodes},
                    "probe_nonfinite": p.ground.nonfinite if p else 0}
