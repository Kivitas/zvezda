"""Guarded mode state machine (plan.md 4.1, docs/modes.md)."""
from __future__ import annotations

from zvezda.messages import Envelope, Mode, ModeChange, Payload, SourceKind

LEGAL_TRANSITIONS: dict[Mode, frozenset[Mode]] = {
    Mode.BOOT: frozenset({Mode.NOMINAL, Mode.SURVIVAL}),
    Mode.NOMINAL: frozenset({Mode.DEGRADED, Mode.SAFE}),
    Mode.DEGRADED: frozenset({Mode.NOMINAL, Mode.SAFE}),
    Mode.SAFE: frozenset({Mode.NOMINAL, Mode.SURVIVAL}),
    Mode.SURVIVAL: frozenset({Mode.NOMINAL}),
}


class IllegalTransition(ValueError):
    """The requested mode change is not allowed."""


class Emitter:
    """Builds envelopes of one source with a contiguous sequence number."""

    def __init__(self, source_id: str, kind: SourceKind) -> None:
        self.source_id = source_id
        self.kind = kind
        self.seq = 0

    def __call__(self, t_us: int, payload: Payload) -> Envelope:
        env = Envelope(self.source_id, self.kind, self.seq, t_us, payload)
        self.seq += 1
        return env


class ModeMachine:
    """Holds the current mode and enforces the transition guards.

    Returning to NOMINAL from SAFE or SURVIVAL always requires ``by_ground=True``
    (the ``MODE_RECOVER`` telecommand) and ``breach_active=False``. Returning from
    DEGRADED to NOMINAL also requires ``by_ground=True`` unless an L1 subsystem
    recovery explicitly uses :meth:`recover_degraded` (or
    ``allow_auto_degraded_recover=True``) after N verified good samples, matching
    ``docs/plan.md`` §4.3 FMECA ("Re-enable after N good samples").
    """

    def __init__(self, emitter: Emitter | None = None) -> None:
        self._emit = emitter or Emitter("onboard.supervisor", SourceKind.SIM)
        self.mode = Mode.BOOT

    def rejection(
        self,
        to: Mode,
        *,
        by_ground: bool = False,
        breach_active: bool = False,
        allow_auto_degraded_recover: bool = False,
    ) -> str:
        """Why a transition would be refused; "" if it is allowed."""
        if to not in LEGAL_TRANSITIONS[self.mode]:
            return f"illegal transition {self.mode.value} -> {to.value}"
        if to is Mode.NOMINAL and self.mode is not Mode.BOOT:
            auto_ok = allow_auto_degraded_recover and self.mode is Mode.DEGRADED
            if not by_ground and not auto_ok:
                return "return to NOMINAL needs a ground telecommand"
            if breach_active:
                return "limit breach still active"
        return ""

    def transition(
        self,
        to: Mode,
        reason: str,
        t_us: int,
        *,
        by_ground: bool = False,
        breach_active: bool = False,
        allow_auto_degraded_recover: bool = False,
    ) -> Envelope:
        """Change mode and return the ModeChange envelope, or raise :class:`IllegalTransition`."""
        why = self.rejection(
            to,
            by_ground=by_ground,
            breach_active=breach_active,
            allow_auto_degraded_recover=allow_auto_degraded_recover,
        )
        if why:
            raise IllegalTransition(why)
        change = ModeChange(self.mode, to, reason)
        self.mode = to
        return self._emit(t_us, change)

    def recover_degraded(self, reason: str, t_us: int, *, breach_active: bool = False) -> Envelope:
        """Autonomously transition ``DEGRADED -> NOMINAL`` after L1 re-enable.

        Per ``docs/plan.md`` §4.3 FMECA ("Re-enable after N good samples"), L1 may
        recover from ``DEGRADED`` without spoofing a ground telecommand; ``SAFE``
        and ``SURVIVAL`` remain strictly gated behind ``by_ground=True``.
        """
        if self.mode is not Mode.DEGRADED:
            raise IllegalTransition(
                f"recover_degraded only allowed from DEGRADED, current mode is {self.mode.value}"
            )
        return self.transition(
            Mode.NOMINAL,
            reason,
            t_us,
            by_ground=False,
            breach_active=breach_active,
            allow_auto_degraded_recover=True,
        )

    def reset(self) -> None:
        self.mode = Mode.BOOT
