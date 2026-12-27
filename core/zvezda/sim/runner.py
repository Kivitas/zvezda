"""Live SIM runner: steps a :class:`~zvezda.pipeline.Pipeline` at ``speed`` x real time in asyncio.

* Pre-roll (detector warm-up) runs as fast as possible; only its last ``stream_preroll_s``
  seconds are streamed, so graphs have some history when the run goes live.
* Live: every ~100 ms of wall time the runner advances message time by ``0.1 s * speed``
  (speed 0.1..50) and broadcasts one ``{"batch": [Envelope.to_dict(), ...]}`` to every
  WebSocket client.
* What the UI gets is filtered, what is recorded is not: IR-array readings, truth markers and
  heartbeats are recorded but not streamed (the UI keys thermal series by node, so a second
  source would interleave); twin predictions are already 2 Hz per node (twin decimation 5).
* Operator actions (telecommands, faults, loads) run between steps at the current message time
  through the TC service, so they are recorded and replay like everything else.
"""
from __future__ import annotations

import asyncio
import contextlib
import itertools
import time
from collections import deque
from collections.abc import Mapping
from pathlib import Path
from typing import Any

from zvezda.messages import Envelope, Housekeeping, TcReport, ThermalReading
from zvezda.pipeline import IR_SOURCE, Pipeline
from zvezda.sim.plant import REPO_ROOT, STEP_US
from zvezda.sim.scenario import Scenario, list_scenarios, load_scenario

MAX_SPEED = 50.0
MIN_SPEED = 0.1
TICK_S = 0.1


def for_ui(env: Envelope) -> bool:
    """True if an envelope is streamed to the UI (see module docstring)."""
    p = env.payload
    if isinstance(p, Housekeeping):
        return False
    return not (isinstance(p, ThermalReading) and env.source_id == IR_SOURCE)


class SimRunner:
    """Owns the current run and the WebSocket subscribers.

    Args:
        record_dir: where run recordings go (``<run_id>.mcap``); None = do not record.
        anomaly_preset: residual detector overrides for every run (e.g. SHORT_WARMUP_PRESET).
        preroll_s: override of the pre-roll length (default: detector warm-up + 60 s).
        stream_preroll_s: stream only the last this-many seconds of the pre-roll.
        history_s: telemetry kept for clients that connect later (sent on connect).
    """

    source = "sim"

    def __init__(self, record_dir: str | Path | None = REPO_ROOT / "recordings" / "tmp",
                 anomaly_preset: Mapping[str, Any] | None = None, preroll_s: float | None = None,
                 stream_preroll_s: float = 300.0, history_s: float = 300.0) -> None:
        self.record_dir = Path(record_dir) if record_dir else None
        self.anomaly_preset = dict(anomaly_preset) if anomaly_preset else None
        self.preroll_s = preroll_s
        self.stream_preroll_us = round(stream_preroll_s * 1e6)
        self.history_us = round(history_s * 1e6)
        self.pipeline: Pipeline | None = None
        self.scenario: Scenario | None = None
        self.speed = 1.0
        self.paused = False
        self.run_id = ""
        self._run_args: dict[str, Any] = {}
        self._counter = itertools.count(1)
        self._clients: set[asyncio.Queue[list[dict[str, Any]]]] = set()
        self._history: deque[dict[str, Any]] = deque()
        self._outbox: list[dict[str, Any]] = []
        self._task: asyncio.Task[None] | None = None
        self._sim_debt = 0.0
        self.steps_per_tick_cap = 500

    # ------------------------------------------------------------------ scenarios
    @staticmethod
    def scenarios() -> list[Scenario]:
        return list_scenarios()

    def start(self, scenario_id: str = "nominal", seed: int | None = None, speed: float | None = None,
              open_ended: bool | None = None) -> str:
        """Start a new run (the previous one is finished and its recording closed). Returns the run id."""
        sc = load_scenario(scenario_id)
        if self.pipeline is not None and not self.pipeline.finished:
            self.pipeline.finish()
        seed = sc.seed if seed is None else int(seed)
        if speed is not None:
            self.speed = clamp_speed(speed)
        if open_ended is None:
            open_ended = sc.id == "nominal"
        n = next(self._counter)
        self.run_id = f"run-{n:03d}-{sc.id}-s{seed}"
        path = self.record_dir / f"{self.run_id}.mcap" if self.record_dir else None
        self.pipeline = Pipeline(seed, sc, preroll_s=self.preroll_s, anomaly_preset=self.anomaly_preset,
                                 record_path=path, run_id=self.run_id, open_ended=open_ended)
        self.scenario = sc
        self.paused = False
        self._run_args = {"scenario_id": sc.id, "seed": seed, "open_ended": open_ended}
        self._history.clear()
        self._outbox.clear()
        self._sim_debt = 0.0
        return self.run_id

    def reset(self) -> str:
        """Restart the current scenario from t = 0 (same seed)."""
        args = dict(self._run_args or {"scenario_id": "nominal"})
        return self.start(args.pop("scenario_id"), **args)

    def control(self, action: str, speed: float | None = None) -> dict[str, Any]:
        """``POST /api/sim/control``."""
        if speed is not None:
            self.speed = clamp_speed(speed)
        if action == "pause":
            self.paused = True
        elif action == "resume":
            self.paused = False
        elif action == "reset":
            self.reset()
        else:
            raise ValueError(f"unknown action {action!r}")
        return self.status()

    def status(self) -> dict[str, Any]:
        p = self.pipeline
        return {
            "ok": True, "source": self.source, "mode": p.mode.value if p else "BOOT", "t_us": p.t_us if p else 0,
            "running": bool(p is not None and not p.finished and not self.paused),
            "paused": self.paused, "speed": self.speed, "run_id": self.run_id,
            "scenario": self.scenario.id if self.scenario else "", "preroll": bool(p and p.in_preroll),
            "live_t_s": round(p.live_t_s, 1) if p else 0.0, "finished": bool(p and p.finished),
        }

    # ------------------------------------------------------------------ operator actions
    def _require(self) -> Pipeline:
        if self.pipeline is None or self.pipeline.finished:
            raise RuntimeError("no run in progress")
        return self.pipeline

    def telecommand(self, command: str, args: Mapping[str, Any] | None, step: str = "execute"
                    ) -> tuple[int, list[Envelope]]:
        """Submit a telecommand now; returns (tc_id, envelopes) and queues them for the UI."""
        p = self._require()
        tc_id, envs = p.submit_tc_now(command, args, step)
        self._emit(envs)
        return tc_id, envs

    def inject_fault(self, fault: str, target: str, magnitude: float, duration_s: float | None = None
                     ) -> tuple[int, list[Envelope]]:
        """FAULT_INJECT through the TC service; a duration schedules a FAULT_CLEAR."""
        p = self._require()
        tc_id, envs = self.telecommand("FAULT_INJECT", {"fault": fault, "target": target,
                                                        "magnitude": float(magnitude)})
        if duration_s and any(isinstance(e.payload, TcReport) and e.payload.stage == "COMPLETED" for e in envs):
            p.schedule(p.t_us + round(float(duration_s) * 1e6), "clear", {"fault": fault})
        return tc_id, envs

    def set_load(self, group: str, power_w: float) -> tuple[int, list[Envelope]]:
        """SET_LOAD through the TC service (policy and interlocks apply)."""
        return self.telecommand("SET_LOAD", {"group": group, "power_w": float(power_w)})

    # ------------------------------------------------------------------ streaming
    def subscribe(self) -> asyncio.Queue[list[dict[str, Any]]]:
        """New client queue, pre-filled with recent history."""
        q: asyncio.Queue[list[dict[str, Any]]] = asyncio.Queue(maxsize=400)
        hist = list(self._history)
        for i in range(0, len(hist), 2000):
            q.put_nowait(hist[i:i + 2000])
            if q.full():
                break
        self._clients.add(q)
        return q

    def unsubscribe(self, q: asyncio.Queue[list[dict[str, Any]]]) -> None:
        self._clients.discard(q)

    def _emit(self, envs: list[Envelope]) -> None:
        p = self.pipeline
        if p is None:
            return
        if p.in_preroll and p.t_us < p.preroll_us - self.stream_preroll_us:
            return
        for e in envs:
            if for_ui(e):
                d = e.to_dict()
                self._outbox.append(d)
                self._history.append(d)
        if self._history:
            t_last = self._history[-1]["t_aligned_us"]
            while self._history and self._history[0]["t_aligned_us"] < t_last - self.history_us:
                self._history.popleft()

    def flush(self) -> int:
        """Send the pending batch to every client; returns its size."""
        if not self._outbox:
            return 0
        batch, self._outbox = self._outbox, []
        for q in list(self._clients):
            if q.full():
                with contextlib.suppress(asyncio.QueueEmpty):
                    q.get_nowait()
            q.put_nowait(batch)
        return len(batch)

    # ------------------------------------------------------------------ loop
    def advance(self, wall_dt_s: float) -> int:
        """Step the run for ``wall_dt_s`` of wall time (pre-roll: a bounded burst). Returns steps taken."""
        p = self.pipeline
        if p is None or p.finished or self.paused:
            return 0
        n = 0
        if p.in_preroll:
            while p.in_preroll and n < self.steps_per_tick_cap:
                self._emit(p.step())
                n += 1
            self._sim_debt = 0.0
            return n
        self._sim_debt += wall_dt_s * self.speed * 1e6 / STEP_US
        while self._sim_debt >= 1.0 and not p.finished and n < self.steps_per_tick_cap:
            self._emit(p.step())
            self._sim_debt -= 1.0
            n += 1
        self._sim_debt = min(self._sim_debt, 50.0)   # do not build up an unbounded backlog
        return n

    async def run_forever(self) -> None:
        """Background task: advance + flush about every 100 ms."""
        last = time.monotonic()
        while True:
            now = time.monotonic()
            dt, last = now - last, now
            self.advance(dt)
            self.flush()
            busy = self.pipeline is not None and self.pipeline.in_preroll and not self.paused
            await asyncio.sleep(0 if busy else max(0.0, TICK_S - (time.monotonic() - now)))

    def start_background(self) -> asyncio.Task[None]:
        if self._task is None or self._task.done():
            self._task = asyncio.get_running_loop().create_task(self.run_forever())
        return self._task

    async def stop_background(self) -> None:
        if self._task is not None:
            self._task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await self._task
            self._task = None
        if self.pipeline is not None and not self.pipeline.finished:
            self.pipeline.finish()


def make_runner(source: str = "sim", *, speed: float = 1.0, **kwargs: Any) -> SimRunner:
    """Runner for ``ZVEZDA_SOURCE``: ``sim`` (default), or ``virtual`` / ``hw`` (see :mod:`zvezda.hw.runner`).

    ``preroll_s`` is SIM only; ``hil`` (a :class:`~zvezda.hw.runner.HilConfig`) is HIL only.
    """
    hil = kwargs.pop("hil", None)
    if source == "sim":
        runner = SimRunner(**kwargs)
        runner.speed = speed
        return runner
    from zvezda.hw.runner import HilConfig, HilRunner  # lazy: SIM needs no MQTT

    kwargs.pop("preroll_s", None)
    if kwargs.get("anomaly_preset") is None:
        kwargs.pop("anomaly_preset", None)     # HIL default: short warm-up
    return HilRunner(source, hil or HilConfig.from_env(), speed=speed, **kwargs)


def clamp_speed(speed: float) -> float:
    """Clamp a requested speed to [0.1, 50]."""
    return float(min(MAX_SPEED, max(MIN_SPEED, float(speed))))
