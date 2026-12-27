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

    Returning to NOMINAL from DEGRADED, SAFE or SURVIVAL needs ``by_ground=True``
    (the ``MODE_RECOVER`` telecommand) and ``breach_active=False``.
    """

    def __init__(self, emitter: Emitter | None = None) -> None:
        self._emit = emitter or Emitter("onboard.supervisor", SourceKind.SIM)
        self.mode = Mode.BOOT

    def rejection(self, to: Mode, *, by_ground: bool = False, breach_active: bool = False) -> str:
        """Why a transition would be refused; "" if it is allowed."""
        if to not in LEGAL_TRANSITIONS[self.mode]:
            return f"illegal transition {self.mode.value} -> {to.value}"
        if to is Mode.NOMINAL and self.mode is not Mode.BOOT:
            if not by_ground:
                return "return to NOMINAL needs a ground telecommand"
            if breach_active:
                return "limit breach still active"
        return ""

    def transition(self, to: Mode, reason: str, t_us: int, *, by_ground: bool = False,
                   breach_active: bool = False) -> Envelope:
        """Change mode and return the ModeChange envelope, or raise :class:`IllegalTransition`."""
        why = self.rejection(to, by_ground=by_ground, breach_active=breach_active)
        if why:
            raise IllegalTransition(why)
        change = ModeChange(self.mode, to, reason)
        self.mode = to
        return self._emit(t_us, change)

    def reset(self) -> None:
        self.mode = Mode.BOOT
