"""HTTP / WebSocket API (CONTRACTS.md "HTTP / WS API"), served with ``uvicorn zvezda.api.app:app``.

On startup the runner auto-starts the ``nominal`` scenario (open-ended) so the UI shows data
at once. Environment variables:

* ``ZVEZDA_AUTOSTART``     scenario id to start (default ``nominal``; empty = none)
* ``ZVEZDA_SHORT_WARMUP``  ``1`` = 5 min detector warm-up (SHORT_WARMUP_PRESET) instead of 2 h (SIM) / 30 min (non-periodic HIL)
* ``ZVEZDA_RECORD``        ``0`` = do not record runs (default: ``recordings/tmp/<run_id>.mcap``)
* ``ZVEZDA_SPEED``         initial speed (default 1)
* ``ZVEZDA_SOURCE``        ``sim`` (default) | ``virtual`` | ``hw`` -- hardware-in-the-loop, see docs/hil.md
                           and :mod:`zvezda.hw.runner` for the MQTT variables. HIL always starts and
                           uses the short detector warm-up unless ``ZVEZDA_SHORT_WARMUP=0``.
"""
from __future__ import annotations

import asyncio
import contextlib
import json
import math
import os
import threading
from collections.abc import AsyncIterator, Mapping
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.encoders import jsonable_encoder
from fastapi.exceptions import RequestValidationError
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse
from pydantic import BaseModel, Field

from zvezda.anomaly import SHORT_WARMUP_PRESET
from zvezda.fpga.vcd import parse_vcd
from zvezda.fusion import FusionStage
from zvezda.messages import TcReport
from zvezda.sim.plant import FAULT_NAMES, REPO_ROOT, SPACECRAFT_YAML
from zvezda.sim.runner import make_runner
from zvezda.sim.scenario import load_scenario
from zvezda.twin import PowerModel, ThermalNetwork


class RunBody(BaseModel):
    seed: int | None = None
    speed: float | None = Field(default=None, allow_inf_nan=False, gt=0, le=1e6)


class ControlBody(BaseModel):
    action: str
    speed: float | None = Field(default=None, allow_inf_nan=False, gt=0, le=1e6)


class LoadBody(BaseModel):
    group: str
    power_w: float = Field(allow_inf_nan=False, ge=0, le=100)


class FaultBody(BaseModel):
    fault: str
    target: str = ""
    magnitude: float = Field(default=0.0, allow_inf_nan=False)
    duration_s: float | None = Field(default=None, allow_inf_nan=False, ge=0, le=86400)


class TcBody(BaseModel):
    command: str
    args: dict[str, Any] = Field(default_factory=dict)
    step: str = "execute"


class FusionFaultBody(BaseModel):
    channel: int = Field(ge=0, le=2)
    stuck_m: float | None = Field(default=None, allow_inf_nan=False, ge=0.0, le=4.0)
    action: str = "inject"


def _sanitize_json(value: Any) -> Any:
    """Replace non-finite floats with strings so JSON error responses stay valid."""
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    if isinstance(value, dict):
        return {k: _sanitize_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_sanitize_json(v) for v in value]
    return value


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
    fusion_stage = FusionStage(seed=42)
    fusion_lock = threading.Lock()
    app.state.runner = runner
    app.state.fusion = fusion_stage
    app.state.fusion_lock = fusion_lock

    @app.exception_handler(RequestValidationError)
    async def validation_exception_handler(_request: Any, exc: RequestValidationError) -> JSONResponse:
        return JSONResponse(status_code=422, content={"detail": jsonable_encoder(_sanitize_json(exc.errors()))})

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
        return [s.summary() for s in runner.scenarios() if s.kind == "thermal"]

    @app.post("/api/scenarios/{scenario_id}/run")
    def run_scenario(scenario_id: str, body: RunBody | None = None) -> dict[str, Any]:
        body = body or RunBody()
        if live:
            raise HTTPException(409, f"scenarios are SIM only (source is {source!r})")
        try:
            sc = load_scenario(scenario_id)
        except KeyError as exc:
            raise HTTPException(404, f"unknown scenario {scenario_id!r}") from exc
        if sc.kind != "thermal":
            raise HTTPException(
                409,
                "Perception-only scenario; run via GET /api/fusion and POST /api/fusion/fault",
            )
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

    @app.get("/api/fpga/vcd")
    def fpga_vcd(path: str | None = Query(None)) -> dict[str, Any]:
        empty: dict[str, Any] = {
            "available": False,
            "timescale": "1ns",
            "tMin": 0,
            "tMax": 0,
            "signals": [],
            "seuMarkers": [],
        }
        allowed_roots = ((REPO_ROOT / "recordings").resolve(), (REPO_ROOT / "fpga").resolve())
        if not path:
            target = (REPO_ROOT / "recordings" / "fpga_seu_masking.vcd").resolve()
        else:
            if "\x00" in path:
                raise HTTPException(400, "invalid VCD path")
            candidate = Path(path)
            target = (candidate if candidate.is_absolute() else (REPO_ROOT / candidate)).resolve()
            if not any(target.is_relative_to(root) for root in allowed_roots):
                raise HTTPException(400, "VCD path must stay within recordings/ or fpga/")
        if target.suffix != ".vcd":
            raise HTTPException(400, "VCD path must have a .vcd extension")
        if not target.is_file():
            return empty
        max_vcd_bytes = 16 * 1024 * 1024
        try:
            size = target.stat().st_size
        except OSError as exc:
            raise HTTPException(400, f"failed to stat VCD: {exc}") from exc
        if size > max_vcd_bytes:
            raise HTTPException(413, f"VCD file exceeds {max_vcd_bytes} byte limit")
        try:
            parsed = parse_vcd(target)
        except (ValueError, OSError) as exc:
            raise HTTPException(400, f"failed to parse VCD: {exc}") from exc
        signals = [
            {
                "id": sig["id"],
                "name": sig["name"],
                "scope": sig["scope"],
                "width": sig["width"],
                "events": [{"t": t, "value": val} for t, val in sig["changes"]],
            }
            for sig in parsed["signals"]
        ]
        try:
            source = target.relative_to(REPO_ROOT.resolve()).as_posix()
        except ValueError:
            source = target.name
        return {
            "available": True,
            "source": source,
            "timescale": parsed["timescale"],
            "tMin": 0,
            "tMax": parsed["end_time"],
            "signals": signals,
            "seuMarkers": parsed["events"],
        }

    @app.get("/api/fpga/utilization")
    def fpga_utilization() -> dict[str, Any]:
        report = (REPO_ROOT / "fpga" / "reports" / "utilization.json").resolve()
        if not report.is_file():
            return {"available": False}
        try:
            data = json.loads(report.read_text(encoding="utf-8"))
        except (ValueError, OSError) as exc:
            raise HTTPException(400, f"failed to read utilization report: {exc}") from exc
        if not isinstance(data, dict):
            return {"available": True, "data": data}

        def _res(used: Any, avail: Any, pct: Any = None) -> dict[str, Any]:
            u = int(used or 0)
            a = int(avail or 0)
            p = float(pct) if pct is not None else (round(u / a * 100.0, 2) if a > 0 else 0.0)
            return {"used": u, "available": a, "pct": p}

        lc_total = data.get("ICESTORM_LC_total", 5280)
        # Prefer placed ICESTORM_LC (the ADR-0005 gate metric); fall back to Yosys SB_LUT4.
        lc_used = data["ICESTORM_LC"] if "ICESTORM_LC" in data else data.get("SB_LUT4", 0)
        lc_pct = data.get("ICESTORM_LC_pct") if "ICESTORM_LC" in data else None
        fmax_raw = data.get("Fmax_mhz", data.get("fmax_mhz"))
        fmax_mhz = float(fmax_raw) if fmax_raw is not None else None
        target_mhz = float(data.get("target_mhz", 12.0))
        timing_met = data.get("timing_met")
        if timing_met is None and fmax_mhz is not None:
            timing_met = fmax_mhz >= target_mhz
        threshold_pct = float(data.get("adr0005_threshold_pct", data.get("threshold_pct", 70.0)))
        resources = {
            "luts": _res(lc_used, lc_total, lc_pct),
            "ffs": _res(data.get("SB_DFF", 0), lc_total),
            "ebr": _res(data.get("SB_RAM40_4K", 0), data.get("SB_RAM40_4K_total", 30)),
            "dsp": _res(data.get("SB_MAC16", 0), data.get("SB_MAC16_total", 8)),
            "spram": _res(data.get("SB_SPRAM256KA", 0), data.get("SB_SPRAM256KA_total", 4)),
        }
        ecp5_fallback = data.get("ecp5_fallback_recommended", data.get("ecp5_fallback"))
        if ecp5_fallback is None:
            ecp5_fallback = (
                any(r["pct"] >= threshold_pct for r in resources.values()) or timing_met is False
            )
        out: dict[str, Any] = {
            "available": True,
            "board": data.get("board"),
            "target": data.get("device", data.get("target")),
            "threshold_pct": threshold_pct,
            "fmax_mhz": fmax_mhz,
            "target_mhz": target_mhz,
            "timing_met": bool(timing_met) if timing_met is not None else None,
            "ecp5_fallback": bool(ecp5_fallback),
            "tmr_preserved_ffs": data.get("tmr_preserved_ffs"),
            "resources": resources,
        }
        if "SB_LUT4" in data:
            out["sb_lut4"] = int(data["SB_LUT4"])
        return out

    @app.get("/api/fusion")
    def get_fusion(step: int = Query(1, ge=0, le=20)) -> dict[str, Any]:
        with fusion_lock:
            for _ in range(step):
                fusion_stage.step()
            return fusion_stage.snapshot().to_dict()

    @app.post("/api/fusion/fault")
    def fusion_fault(body: FusionFaultBody) -> dict[str, Any]:
        if body.action not in ("inject", "clear"):
            raise HTTPException(400, "action must be 'inject' or 'clear'")
        with fusion_lock:
            try:
                if body.action == "inject":
                    emitted = fusion_stage.inject_sonar_fault(body.channel, body.stuck_m)
                    actual_stuck_m = fusion_stage.sonar.stuck_value(body.channel)
                else:
                    emitted = fusion_stage.clear_sonar_fault(body.channel)
                    actual_stuck_m = None
            except ValueError as exc:
                raise HTTPException(400, str(exc)) from exc
            snap_dict = fusion_stage.snapshot().to_dict()
        return {
            "action": body.action,
            "channel": body.channel,
            "stuck_m": actual_stuck_m,
            "emitted_events": [e.to_dict() for e in emitted],
            "snapshot": snap_dict,
        }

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
