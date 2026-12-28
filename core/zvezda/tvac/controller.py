"""TVAC-lite controller: profile -> authorised ``SET_LOAD`` telecommands, with safety holds.

State machine::

    WAIT --start delay, node NOMINAL + armed--> RUN --profile end--> DONE (heater 0)
                           |  ARM off / link lost / housekeeping stale  -> HOLD (heater 0, latched)
                           |  node mode in hold_modes (SAFE, SURVIVAL) -> ABORTED (heater 0, final)
    HOLD --resume() with ARM on, link up, mode nominal--> RUN

The controller never raises the heater outside RUN, and it sends 0 W at once on entering
HOLD / ABORTED / DONE (a reduction is always allowed, also with the ARM switch off). HOLD is
latched: re-arming does not resume heating by itself (same rule as the rig: re-arming never
resumes heating); an operator calls :meth:`resume`.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from zvezda.calib.excitation import TimedTc

from .profile import TvacProfile

STATES = ("WAIT", "RUN", "HOLD", "ABORTED", "DONE")


@dataclass
class NodeStatus:
    """What the ground knows about the node when the controller runs."""
    mode: str = "NOMINAL"
    arm_switch: bool = True
    link_ok: bool = True
    hk_age_s: float = 0.0


@dataclass
class TvacController:
    """Drives one TVAC-lite run (see module docstring). Times are bench seconds since :meth:`update` started."""
    profile: TvacProfile
    state: str = "WAIT"
    last_w: float = 0.0
    log: list[tuple[float, str, str]] = field(default_factory=list)

    def __post_init__(self) -> None:
        self._next_update = self.profile.start_delay_s
        self._t_run0 = self.profile.start_delay_s

    def _cmd(self, t: float, w: float) -> TimedTc:
        self.last_w = w
        return TimedTc(t, "SET_LOAD", {"group": self.profile.group, "power_w": round(w, 4)})

    def _enter(self, t: float, state: str, why: str) -> list[TimedTc]:
        self.state = state
        self.log.append((t, state, why))
        # heater to 0 always (even if we believe it is already 0: the node may hold a stale command)
        return [self._cmd(t, 0.0)]

    def profile_time(self, t_s: float) -> float:
        """Profile time (since the first heater command) at controller time ``t_s``."""
        return t_s - self._t_run0

    def update(self, t_s: float, status: NodeStatus) -> list[TimedTc]:
        """Telecommands to send at controller time ``t_s``."""
        if self.state in ("ABORTED", "DONE"):
            return []
        if status.mode in self.profile.hold_modes:
            return self._enter(t_s, "ABORTED", f"node mode {status.mode}")
        unsafe = (not status.arm_switch and "ARM switch off") or (not status.link_ok and "link lost") or (
            status.hk_age_s > self.profile.stale_hk_s and "housekeeping stale")
        if self.state == "WAIT":
            # start only on a healthy, armed, NOMINAL node; until then send nothing
            if t_s < self.profile.start_delay_s or unsafe or status.mode != "NOMINAL":
                return []
            self.state = "RUN"
            self._t_run0 = t_s
            self._next_update = t_s
            self.log.append((t_s, "RUN", "start"))
        if unsafe and self.state == "RUN":
            return self._enter(t_s, "HOLD", str(unsafe))
        if self.state == "HOLD":
            return []
        tp = self.profile_time(t_s)
        if tp >= self.profile.duration_s:
            return self._enter(t_s, "DONE", "profile complete")
        if t_s + 1e-9 < self._next_update:
            return []
        self._next_update += self.profile.update_s * math.ceil((t_s + 1e-9 - self._next_update)
                                                               / self.profile.update_s + 1e-12)
        w = self.profile.heater_w(tp)
        if abs(w - self.last_w) >= self.profile.deadband_w or (w == 0.0 and self.last_w > 0.0):
            return [self._cmd(t_s, w)]
        return []

    def resume(self, t_s: float, status: NodeStatus) -> bool:
        """Operator: leave HOLD if the node is safe to heat again (profile time keeps running)."""
        if (
            self.state != "HOLD"
            or not status.arm_switch
            or not status.link_ok
            or status.mode != "NOMINAL"
            or status.hk_age_s > self.profile.stale_hk_s
            or math.isnan(status.hk_age_s)
        ):
            return False
        self.state = "RUN"
        self.log.append((t_s, "RUN", "resumed by operator"))
        self._next_update = t_s
        return True
