"""PUS-lite telecommand service: verification reports, arm/execute and interlocks."""
from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from zvezda.fdir.config import FDIR_CONFIG_DIR, load_yaml
from zvezda.fdir.modes import Emitter
from zvezda.fdir.supervisor import Supervisor
from zvezda.messages import Envelope, Event, Mode, Severity, TcReport

SOURCE_ID = "onboard.tc"

_ARGS: dict[str, dict[str, type]] = {
    "SET_LOAD": {"group": str, "power_w": float},
    "MODE_RECOVER": {},
    "FAULT_INJECT": {"fault": str, "target": str, "magnitude": float},
    "FAULT_CLEAR": {"fault": str},
    "HEATER_ENABLE": {"on": bool},
}


@dataclass(frozen=True)
class Telecommand:
    """A telecommand name and its arguments."""
    name: str
    args: Mapping[str, Any] = field(default_factory=dict)


class TcService:
    """Accepts telecommands and executes them through the onboard supervisor.

    ``hardware_mode`` marks every heater/load/fault command as hardware-targeted:
    then every fault command (FAULT_INJECT / FAULT_CLEAR) and every load increase
    (SET_LOAD, HEATER_ENABLE) needs ``arm_switch_on`` (plan.md section 15), whether
    hazardous or not. Load reductions are always allowed, so a heater can be switched
    off with the switch off (fail-safe). ``arm_switch_on`` mirrors the physical arm
    switch. tc ids count up from 1. Loads are applied through the supervisor
    (``command_load(..., authorised=True)``), so the returned ``LoadCommand``
    envelopes are already policy- and interlock-checked.
    """

    def __init__(self, supervisor: Supervisor, config: str | Path = FDIR_CONFIG_DIR / "tc.yaml",
                 hardware_mode: bool = False) -> None:
        self.supervisor = supervisor
        self.cfg = load_yaml(config)
        self.hardware_mode = hardware_mode
        self.reset()

    def reset(self) -> None:
        self.arm_switch_on = False
        self._emit = Emitter(SOURCE_ID, self.supervisor.kind)
        self._next_id = 1
        self._armed: dict[int, tuple[Telecommand, int]] = {}

    # ------------------------------------------------------------- public API
    def submit(self, command: str, args: Mapping[str, Any] | None, t_us: int,
               step: str = "execute") -> tuple[int, list[Envelope]]:
        """Entry point for the HTTP API. ``step`` is "arm" or "execute".

        ``step="execute"`` runs a non-hazardous command at once; a hazardous one is
        REJECTED unless it was armed. ``step="arm"`` always arms (reports ARMED), for
        hazardous and non-hazardous commands alike, and nothing runs until
        ``step="execute"`` with either ``args={"tc_id": n}`` or the same command and
        arguments, within the arm timeout.
        """
        args = dict(args or {})
        tc_id = args.pop("tc_id", None)
        cmd = Telecommand(command, args)
        if step not in ("arm", "execute"):
            return self._refuse_new(f"unknown step {step!r}", t_us)
        if tc_id is not None and (type(tc_id) is not int or tc_id < 1):
            return self._refuse_new(f"bad tc_id {tc_id!r}", t_us)
        if step == "execute":
            if tc_id is None:
                tc_id = next((i for i, (c, _) in self._armed.items() if c == cmd), None)
            if tc_id is not None:
                armed = self._armed.get(tc_id)
                if armed and (armed[0].name != command or (args and armed[0] != cmd)):
                    return tc_id, [self._report(t_us, tc_id, "REJECTED", "does not match armed command")]
                return tc_id, self.execute(tc_id, t_us)
        why = self._validate(cmd)
        if why:
            return self._refuse_new(why, t_us)
        if step == "arm":
            return self.arm(cmd, t_us)
        if self.is_hazardous(cmd):
            return self._refuse_new(f"{command} is hazardous: arm first", t_us)
        out = self.supervisor.tick(t_us)
        tc_id = self._new_id()
        why = self._interlock(cmd)
        if why:
            return tc_id, out + [self._report(t_us, tc_id, "REJECTED", why)]
        out.append(self._report(t_us, tc_id, "ACCEPTED", command))
        return tc_id, out + self._run(cmd, tc_id, t_us)

    def arm(self, cmd: Telecommand, t_us: int) -> tuple[int, list[Envelope]]:
        """First step of a two-step command."""
        why = self._validate(cmd)
        if why:
            return self._refuse_new(why, t_us)
        out = self.supervisor.tick(t_us)
        tc_id = self._new_id()
        why = self._interlock(cmd)
        if why:
            return tc_id, out + [self._report(t_us, tc_id, "REJECTED", why)]
        self._armed[tc_id] = (cmd, t_us)
        return tc_id, out + [self._report(t_us, tc_id, "ARMED", cmd.name)]

    def execute(self, tc_id: int, t_us: int) -> list[Envelope]:
        """Second step: run an armed command within the arm timeout."""
        if type(tc_id) is not int or tc_id < 1:
            return [self._report(t_us, 0, "REJECTED", f"bad tc_id {tc_id!r}")]
        out = self.supervisor.tick(t_us)
        armed = self._armed.pop(tc_id, None)
        if armed is None:
            return out + [self._report(t_us, tc_id, "REJECTED", "not armed")]
        cmd, t_arm = armed
        if not 0 <= t_us - t_arm <= self.cfg["arm_timeout_s"] * 1e6:
            return out + [self._report(t_us, tc_id, "EXPIRED", "arm timeout")]
        why = self._interlock(cmd)
        if why:
            return out + [self._report(t_us, tc_id, "REJECTED", why)]
        out.append(self._report(t_us, tc_id, "ACCEPTED", cmd.name))
        return out + self._run(cmd, tc_id, t_us)

    def tick(self, t_us: int) -> list[Envelope]:
        """Expire armed commands that were never executed."""
        limit = self.cfg["arm_timeout_s"] * 1e6
        stale = [i for i, (_, t) in self._armed.items() if t_us - t > limit]
        for i in stale:
            del self._armed[i]
        return [self._report(t_us, i, "EXPIRED", "arm timeout") for i in stale]

    def is_hazardous(self, cmd: Telecommand) -> bool:
        if cmd.name == "HEATER_ENABLE":
            return bool(cmd.args["on"])
        if cmd.name == "FAULT_INJECT":
            return self._targets_hardware(cmd)
        if cmd.name == "SET_LOAD":
            nominal = self.supervisor.limits.nominal_w[cmd.args["group"]]
            return cmd.args["power_w"] > nominal * self.cfg["hazard_load_factor"]
        return False

    # --------------------------------------------------------------- internals
    def _targets_hardware(self, cmd: Telecommand) -> bool:
        if self.hardware_mode:
            return True
        prefixes = tuple(self.cfg["hardware_target_prefixes"])
        return cmd.name == "FAULT_INJECT" and cmd.args["target"].startswith(prefixes)

    def _validate(self, cmd: Telecommand) -> str:
        spec = _ARGS.get(cmd.name)
        if spec is None:
            return f"unknown command {cmd.name!r}"
        if set(cmd.args) != set(spec):
            return f"{cmd.name} needs arguments {sorted(spec)}"
        for key, typ in spec.items():
            v = cmd.args[key]
            if typ is float:
                ok = isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
            else:
                ok = isinstance(v, typ)
            if not ok:
                return f"bad argument {key}={v!r}"
        if cmd.name == "SET_LOAD":
            if cmd.args["group"] not in self.supervisor.limits.nominal_w:
                return f"unknown load group {cmd.args['group']!r}"
            if not 0 <= cmd.args["power_w"] <= self.cfg["max_load_w"]:
                return "power_w out of range"
        return ""

    def _load_request(self, cmd: Telecommand) -> tuple[str, float] | None:
        if cmd.name == "SET_LOAD":
            return cmd.args["group"], float(cmd.args["power_w"])
        if cmd.name == "HEATER_ENABLE":
            return self.cfg["heater_group"], float(self.cfg["heater_on_w"]) if cmd.args["on"] else 0.0
        return None

    def _interlock(self, cmd: Telecommand) -> str:
        sup = self.supervisor
        if cmd.name == "MODE_RECOVER":
            if sup.mode in (Mode.BOOT, Mode.NOMINAL):
                return f"nothing to recover from {sup.mode.value}"
            blockers = sup.recover_blockers()
            return f"limit breach active: {', '.join(blockers)}" if blockers else ""
        if sup.mode is Mode.SURVIVAL:
            return "only MODE_RECOVER is accepted in SURVIVAL"
        load = self._load_request(cmd)
        raise_ = False
        if load and load[1] > 0:
            group, power = load
            raise_ = power > sup.commanded[group]
            if group in sup.faulted_groups:
                return f"{group} is switched off after a fault"
            if sup.policy.is_shed(sup.mode, group):
                return f"{group} is shed in {sup.mode.value}"
            why = sup.load_interlock(group, power, authorised=True)
            if why:
                return why
        if not self.arm_switch_on:
            if self.hardware_mode and (cmd.name in ("FAULT_INJECT", "FAULT_CLEAR") or raise_):
                return "physical arm switch is off"
            if self.is_hazardous(cmd) and self._targets_hardware(cmd):
                return "physical arm switch is off"
        return ""

    def _run(self, cmd: Telecommand, tc_id: int, t_us: int) -> list[Envelope]:
        out = [self._report(t_us, tc_id, "STARTED", cmd.name)]
        failure = ""
        load = self._load_request(cmd)
        if load:
            accepted, envs = self.supervisor.command_load(*load, t_us, authorised=True)
            out += envs
            failure = "" if accepted else "load limited by mode policy"
        elif cmd.name == "MODE_RECOVER":
            failure, envs = self.supervisor.recover(t_us)
            out += envs
        else:
            code = "FAULT_INJECTED" if cmd.name == "FAULT_INJECT" else "FAULT_CLEARED"
            data = dict(cmd.args, tc_id=tc_id)
            out.append(self._emit(t_us, Event(code, Severity.INFO, "fdir", "",
                                              f"{cmd.name} {cmd.args['fault']}", "", data)))
        stage = "FAILED" if failure else "COMPLETED"
        return out + [self._report(t_us, tc_id, stage, failure or cmd.name)]

    def _new_id(self) -> int:
        self._next_id += 1
        return self._next_id - 1

    def _refuse_new(self, why: str, t_us: int) -> tuple[int, list[Envelope]]:
        tc_id = self._new_id()
        return tc_id, [self._report(t_us, tc_id, "REJECTED", why)]

    def _report(self, t_us: int, tc_id: int, stage: str, detail: str = "") -> Envelope:
        return self._emit(t_us, TcReport(tc_id, stage, detail))
