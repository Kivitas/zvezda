"""HTTP / WebSocket API (CONTRACTS.md "HTTP / WS API"), served with ``uvicorn zvezda.api.app:app``.

On startup the runner auto-starts the ``nominal`` scenario (open-ended) so the UI shows data
at once. Environment variables:

* ``ZVEZDA_AUTOSTART``     scenario id to start (default ``nominal``; empty = none)
* ``ZVEZDA_SHORT_WARMUP``  ``1`` = 5 min detector warm-up (SHORT_WARMUP_PRESET) instead of 30 min
* ``ZVEZDA_RECORD``        ``0`` = do not record runs (default: ``recordings/tmp/<run_id>.mcap``)
* ``ZVEZDA_SPEED``         initial speed (default 1)
* ``ZVEZDA_SOURCE``        ``sim`` (default) | ``virtual`` | ``hw`` -- hardware-in-the-loop, see docs/hil.md
                           and :mod:`zvezda.hw.runner` for the MQTT variables. HIL always starts and
                           uses the short detector warm-up unless ``ZVEZDA_SHORT_WARMUP=0``.
"""
from __future__ import annotations

import asyncio
import contextlib
import os
from collections.abc import AsyncIterator, Mapping
from typing import Any

from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel, Field

from zvezda.anomaly import SHORT_WARMUP_PRESET
from zvezda.messages import TcReport
from zvezda.sim.plant import FAULT_NAMES, REPO_ROOT, SPACECRAFT_YAML
from zvezda.sim.runner import make_runner
from zvezda.twin import PowerModel, ThermalNetwork


class RunBody(BaseModel):
    seed: int | None = None
    speed: float | None = None


class ControlBody(BaseModel):
    action: str
    speed: float | None = None


class LoadBody(BaseModel):
    group: str
    power_w: float


class FaultBody(BaseModel):
    fault: str
    target: str = ""
    magnitude: float = 0.0
    duration_s: float | None = None


class TcBody(BaseModel):
    command: str
    args: dict[str, Any] = Field(default_factory=dict)
    step: str = "execute"


def _tc_result(tc_id: int, envs: list[Any]) -> dict[str, Any]:
    reports = [e.payload for e in envs if isinstance(e.payload, TcReport) and e.payload.tc_id == tc_id]
    last = reports[-1] if reports else None
    return {"tc_id": tc_id, "stage": last.stage if last else "", "detail": last.detail if last else "",
            "reports": [{"stage": r.stage, "detail": r.detail} for r in reports]}


def create_app(*, autostart: str | None = "nominal", anomaly_preset: Mapping[str, Any] | None = None,
               preroll_s: float | None = None, record: bool = True, speed: float = 1.0,
               run_background: bool = True, source: str = "sim", hil: Any | None = None) -> FastAPI:
    """Build the FastAPI app around a fresh runner for ``source``.

    ``run_background=False`` leaves stepping to the caller (``app.state.runner.advance``), for tests.
    ``hil`` is a :class:`~zvezda.hw.runner.HilConfig` (default: from the environment).
    """
    live = source != "sim"
    runner = make_runner(source, speed=speed, record_dir=REPO_ROOT / "recordings" / "tmp" if record else None,
                         anomaly_preset=anomaly_preset, preroll_s=preroll_s, hil=hil)
    config = SPACECRAFT_YAML
    if live:
        from zvezda.hw.ground import LAB_YAML as config
        from zvezda.virtual_rig.model import RIG_FAULTS
    fault_names = (*FAULT_NAMES, *RIG_FAULTS, "arm_switch") if live else FAULT_NAMES
    net = ThermalNetwork.from_yaml(config)
    power = PowerModel.from_yaml(config)
    model = net.model_dict(power)

    @contextlib.asynccontextmanager
    async def lifespan(app: FastAPI) -> AsyncIterator[None]:
        if live:
            runner.start()
        elif autostart:
            runner.start(autostart)
        if run_background:
            runner.start_background()
        yield
        await runner.stop_background()

    app = FastAPI(title="ZVEZDA Mission Control API", version="0.1", lifespan=lifespan)
    app.state.runner = runner
    app.add_middleware(CORSMiddleware, allow_origins=["http://localhost:5173", "http://127.0.0.1:5173"],
                       allow_methods=["*"], allow_headers=["*"])

    def need_run() -> None:
        p = runner.pipeline
        if p is None or p.finished:
            raise HTTPException(409, "no run in progress: start a scenario first")

    @app.get("/api/health")
    def health() -> dict[str, Any]:
        return runner.status()

    @app.get("/api/model")
    def get_model() -> dict[str, Any]:
        return model

    @app.get("/api/scenarios")
    def scenarios() -> list[dict[str, Any]]:
        return [s.summary() for s in runner.scenarios()]

    @app.post("/api/scenarios/{scenario_id}/run")
    def run_scenario(scenario_id: str, body: RunBody | None = None) -> dict[str, Any]:
        body = body or RunBody()
        if live:
            raise HTTPException(409, f"scenarios are SIM only (source is {source!r})")
        try:
            run_id = runner.start(scenario_id, seed=body.seed, speed=body.speed)
        except KeyError as exc:
            raise HTTPException(404, f"unknown scenario {scenario_id!r}") from exc
        return {"run_id": run_id, "speed": runner.speed}

    @app.post("/api/sim/control")
    def sim_control(body: ControlBody) -> dict[str, Any]:
        try:
            return runner.control(body.action, body.speed)
        except ValueError as exc:
            raise HTTPException(400, str(exc)) from exc

    @app.post("/api/loads")
    def set_load(body: LoadBody) -> dict[str, Any]:
        need_run()
        if body.group not in power.groups:
            raise HTTPException(404, f"unknown load group {body.group!r}")
        tc_id, envs = runner.set_load(body.group, body.power_w)
        res = _tc_result(tc_id, envs)
        if res["stage"] in ("REJECTED", "FAILED"):
            raise HTTPException(409, f"SET_LOAD {res['stage']}: {res['detail']}")
        return res

    @app.post("/api/faults")
    def inject_fault(body: FaultBody) -> dict[str, Any]:
        need_run()
        if source == "hw":
            raise HTTPException(409, "real hardware has no software fault injection")
        if body.fault not in fault_names:
            raise HTTPException(400, f"unknown fault {body.fault!r}; one of {list(fault_names)}")
        tc_id, envs = runner.inject_fault(body.fault, body.target, body.magnitude, body.duration_s)
        res = _tc_result(tc_id, envs)
        if res["stage"] in ("REJECTED", "FAILED"):
            raise HTTPException(409, f"FAULT_INJECT {res['stage']}: {res['detail']}")
        return res

    @app.post("/api/tc")
    def telecommand(body: TcBody) -> dict[str, Any]:
        need_run()
        if body.step not in ("arm", "execute"):
            raise HTTPException(400, "step must be 'arm' or 'execute'")
        tc_id, envs = runner.telecommand(body.command, body.args, body.step)
        return _tc_result(tc_id, envs)

    @app.get("/api/incidents")
    def incidents() -> list[dict[str, Any]]:
        p = runner.pipeline
        if p is None:
            return []
        s = p.ground.autopsy.summaries
        return [s[k] for k in sorted(s, key=lambda k: (s[k]["t_us"], k))]

    @app.get("/api/incidents/{incident_id}")
    def incident(incident_id: str, reveal: int = Query(0)) -> dict[str, Any]:
        p = runner.pipeline
        body = p.ground.autopsy.get(incident_id, reveal=bool(reveal)) if p else None
        if body is None:
            raise HTTPException(404, f"unknown incident {incident_id!r}")
        return body

    @app.get("/api/forecast")
    def forecast(horizon_s: float = Query(900.0, gt=0, le=86400)) -> dict[str, Any]:
        p = runner.pipeline
        if p is None:
            raise HTTPException(409, "no run")
        return p.forecast(horizon_s)

    @app.websocket("/ws/telemetry")
    async def telemetry(ws: WebSocket) -> None:
        await ws.accept()
        q = runner.subscribe()
        try:
            while True:
                batch = await q.get()
                await ws.send_json({"batch": batch})
        except (WebSocketDisconnect, RuntimeError, asyncio.CancelledError):
            pass
        finally:
            runner.unsubscribe(q)

    return app


def _env_app() -> FastAPI:
    auto = os.environ.get("ZVEZDA_AUTOSTART", "nominal") or None
    source = os.environ.get("ZVEZDA_SOURCE", "sim") or "sim"
    short = os.environ.get("ZVEZDA_SHORT_WARMUP", "0" if source == "sim" else "1") == "1"
    preset = SHORT_WARMUP_PRESET if short else None
    if source != "sim" and not short:
        preset = {"warmup": 1800}          # 30 min; make_runner would read None as "HIL default"
    return create_app(source=source, autostart=auto, anomaly_preset=preset,
                      record=os.environ.get("ZVEZDA_RECORD", "1") != "0",
                      speed=float(os.environ.get("ZVEZDA_SPEED", "1")))


app = _env_app()
