"""IEEE 1364 VCD emission (from ``logic_probe`` samples) and compact JSON parsing."""
from __future__ import annotations

import re
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

_SCOPE_TOKEN = re.compile(r"\$[a-zA-Z_][a-zA-Z0-9_]*")
_EVENT_MISMATCH = re.compile(r"mismatch", re.IGNORECASE)
_EVENT_FAULT = re.compile(r"(?:fault_inject|fi_tmr|fi_active)", re.IGNORECASE)
_RANGE_SUFFIX = re.compile(r"\[\d+(?::\d+)?\]$")
_VCD_CHARS = [chr(c) for c in range(33, 127)]  # printable ASCII '!'..'~'


@dataclass(frozen=True)
class ProbeSignal:
    """Bit-field description for one signal packed inside a 32-bit ``logic_probe`` sample."""

    name: str
    lsb: int
    width: int = 1
    scope: str = "top.u_probe"


# Default packed bit layout for the 32-bit logic_probe word.
# Triggerable events (tmr_mismatch=0x0010, dup_mismatch=0x0020, fi_active=0x0040)
# reside in bits [6:4] to match ``logic_probe.v``'s 16-bit ``trigger_mask`` comparator.
DEFAULT_PROBE_SIGNALS: tuple[ProbeSignal, ...] = (
    ProbeSignal("mode", 0, 3),
    ProbeSignal("heater_gate", 3, 1),
    ProbeSignal("tmr_mismatch", 4, 1),
    ProbeSignal("dup_mismatch", 5, 1),
    ProbeSignal("fi_active", 6, 1),
    ProbeSignal("inject_mode", 7, 1),
    ProbeSignal("tmr_state_a", 8, 8),
    ProbeSignal("tmr_state_b", 16, 8),
    ProbeSignal("tmr_state_c", 24, 8),
)


def _normalize_signals(signals: Sequence[ProbeSignal | Mapping[str, Any]]) -> list[ProbeSignal]:
    out: list[ProbeSignal] = []
    for sig in signals:
        if isinstance(sig, ProbeSignal):
            ps = sig
        else:
            ps = ProbeSignal(
                name=str(sig["name"]),
                lsb=int(sig["lsb"]),
                width=int(sig.get("width", 1)),
                scope=str(sig.get("scope", "top.u_probe")),
            )
        if ps.lsb < 0 or ps.width < 1:
            raise ValueError(f"invalid bit field for signal {ps.name!r}: lsb={ps.lsb}, width={ps.width}")
        out.append(ps)
    return out


def _vcd_id(index: int) -> str:
    base = len(_VCD_CHARS)
    chars: list[str] = []
    n = index
    while True:
        chars.append(_VCD_CHARS[n % base])
        n = n // base - 1
        if n < 0:
            break
    return "".join(reversed(chars))


def _format_value(val: int, width: int, vid: str) -> str:
    if width == 1:
        return f"{val & 1}{vid}"
    return f"b{val & ((1 << width) - 1):0{width}b} {vid}"


def _emit_scope_transition(lines: list[str], cur: list[str], target: list[str]) -> None:
    common = 0
    while common < len(cur) and common < len(target) and cur[common] == target[common]:
        common += 1
    for _ in range(len(cur) - common):
        lines.append("$upscope $end")
    for part in target[common:]:
        lines.append(f"$scope module {part} $end")
    cur[:] = target


def probe_samples_to_vcd(
    samples: Sequence[int],
    signals: Sequence[ProbeSignal | Mapping[str, Any]] = DEFAULT_PROBE_SIGNALS,
    timescale: str = "1us",
    period: int = 1,
) -> str:
    """Emit valid IEEE 1364 VCD text from 32-bit ``logic_probe`` samples.

    Args:
        samples: Sequence of packed integer sample words.
        signals: Bit-field specification (defaults to :data:`DEFAULT_PROBE_SIGNALS`).
        timescale: VCD timescale token, e.g. ``"1us"`` or ``"1ns"``.
        period: Timestamp step per sample in ``timescale`` units (must be >= 1).
    """
    if period < 1:
        raise ValueError(f"period must be >= 1, got {period}")
    specs = _normalize_signals(signals)
    id_map = [(spec, _vcd_id(idx), (1 << spec.width) - 1) for idx, spec in enumerate(specs)]

    lines = [
        "$version ZVEZDA logic_probe $end",
        f"$timescale {timescale} $end",
    ]
    cur_scope: list[str] = []
    # Preserve insertion order of scopes without losing nested hierarchy
    for spec, vid, _mask in sorted(id_map, key=lambda item: item[0].scope):
        parts = [p for p in spec.scope.split(".") if p] if spec.scope else []
        _emit_scope_transition(lines, cur_scope, parts)
        lines.append(f"$var wire {spec.width} {vid} {spec.name} $end")
    _emit_scope_transition(lines, cur_scope, [])
    lines.append("$enddefinitions $end")

    if not samples:
        lines.append("#0")
        return "\n".join(lines) + "\n"

    prev: list[int] = [((int(samples[0]) >> spec.lsb) & mask) for spec, _vid, mask in id_map]
    lines.append("#0")
    lines.append("$dumpvars")
    for (spec, vid, _mask), val in zip(id_map, prev, strict=True):
        lines.append(_format_value(val, spec.width, vid))
    lines.append("$end")

    last_emitted_t = 0
    for i in range(1, len(samples)):
        raw = int(samples[i])
        t = i * period
        changed: list[str] = []
        for j, (spec, vid, mask) in enumerate(id_map):
            val = (raw >> spec.lsb) & mask
            if val != prev[j]:
                prev[j] = val
                changed.append(_format_value(val, spec.width, vid))
        if changed:
            lines.append(f"#{t}")
            lines.extend(changed)
            last_emitted_t = t

    end_t = (len(samples) - 1) * period
    if end_t > last_emitted_t:
        lines.append(f"#{end_t}")

    return "\n".join(lines) + "\n"


def _read_vcd_source(text_or_path: str | Path) -> str:
    if isinstance(text_or_path, Path):
        return text_or_path.read_text(encoding="utf-8")
    if "\n" not in text_or_path and len(text_or_path) < 4096:
        candidate = Path(text_or_path)
        try:
            if candidate.is_file():
                return candidate.read_text(encoding="utf-8")
        except OSError:
            pass
    return text_or_path


def _normalize_vector(bits: str, width: int) -> str:
    b = bits.lower()
    if len(b) < width:
        pad = b[0] if b and b[0] in ("x", "z") else "0"
        b = pad * (width - len(b)) + b
    return b


def _is_high(value: str) -> bool:
    return "1" in value


def _event_label(name: str) -> str | None:
    if _EVENT_MISMATCH.search(name):
        return "SEU mismatch"
    if _EVENT_FAULT.search(name):
        return "Fault injected"
    return None


def _downsample_changes(changes: list[list[Any]], max_points: int) -> list[list[Any]]:
    if max_points < 1 or len(changes) <= max_points:
        return changes
    if max_points == 1:
        return [changes[0]]
    last_idx = len(changes) - 1
    indices = {round(i * last_idx / (max_points - 1)) for i in range(max_points)}
    return [changes[i] for i in sorted(indices)]


def _parse_header_directives(header_text: str, max_signals: int) -> tuple[str, list[dict[str, Any]]]:
    timescale = "1ns"
    scope_stack: list[str] = []
    signals: list[dict[str, Any]] = []
    seen_ids: set[str] = set()

    tokens = header_text.split()
    i = 0
    n = len(tokens)
    while i < n:
        tok = tokens[i]
        if tok == "$timescale":
            i += 1
            parts: list[str] = []
            while i < n and tokens[i] != "$end":
                parts.append(tokens[i])
                i += 1
            if parts:
                timescale = "".join(parts)
        elif tok == "$scope":
            # $scope <type> <identifier> $end
            if i + 2 < n:
                scope_stack.append(tokens[i + 2])
            while i < n and tokens[i] != "$end":
                i += 1
        elif tok == "$upscope":
            if scope_stack:
                scope_stack.pop()
            while i < n and tokens[i] != "$end":
                i += 1
        elif tok == "$var":
            # $var <type> <size> <id> <reference> [range] $end
            i += 1
            parts = []
            while i < n and tokens[i] != "$end":
                parts.append(tokens[i])
                i += 1
            if len(parts) >= 4:
                width = int(parts[1])
                vid = parts[2]
                name = _RANGE_SUFFIX.sub("", parts[3])
                if len(signals) < max_signals and vid not in seen_ids:
                    seen_ids.add(vid)
                    signals.append({
                        "id": vid,
                        "name": name,
                        "scope": ".".join(scope_stack),
                        "width": width,
                        "changes": [],
                    })
        elif _SCOPE_TOKEN.fullmatch(tok) and tok != "$end":
            while i < n and tokens[i] != "$end":
                i += 1
        i += 1

    return timescale, signals


def parse_vcd(
    text_or_path: str | Path,
    max_signals: int = 64,
    max_points: int = 4000,
) -> dict[str, Any]:
    """Parse standard IEEE 1364 VCD text or file into a compact JSON-friendly dict.

    Returns ``{"timescale", "end_time", "signals", "events"}``. Automatically annotates
    ``events`` whenever a signal matching ``mismatch`` or ``fault_inject``/``fi_tmr``
    transitions high.
    """
    text = _read_vcd_source(text_or_path)
    marker = "$enddefinitions"
    idx = text.find(marker)
    if idx == -1:
        raise ValueError("invalid VCD: missing $enddefinitions")

    header_end = text.find("$end", idx + len(marker))
    if header_end == -1:
        raise ValueError("invalid VCD: unterminated $enddefinitions")

    header_text = text[:idx]
    body_text = text[header_end + len("$end"):]

    timescale, signals = _parse_header_directives(header_text, max_signals)
    by_id: dict[str, dict[str, Any]] = {s["id"]: s for s in signals}
    last_val: dict[str, str] = {}
    event_labels: dict[str, str] = {}
    for sig in signals:
        label = _event_label(sig["name"])
        if label is not None:
            event_labels[sig["id"]] = label

    events: list[dict[str, Any]] = []
    cur_t = 0
    end_t = 0
    in_comment = False

    def record(vid: str, raw_val: str) -> None:
        sig = by_id.get(vid)
        if sig is None:
            return
        val = raw_val.lower()
        if sig["width"] > 1:
            val = _normalize_vector(val, sig["width"])
        prev = last_val.get(vid)
        if prev == val:
            return
        last_val[vid] = val
        sig["changes"].append([cur_t, val])
        label = event_labels.get(vid)
        if label is not None and prev is not None and (not _is_high(prev)) and _is_high(val):
            events.append({"t": cur_t, "label": label})

    def parse_value_tokens(tokens: list[str]) -> None:
        nonlocal cur_t, end_t
        idx_t = 0
        while idx_t < len(tokens):
            tok = tokens[idx_t]
            if tok == "$end":
                idx_t += 1
                continue
            if tok.startswith("#"):
                try:
                    cur_t = int(tok[1:])
                except ValueError:
                    idx_t += 1
                    continue
                end_t = max(end_t, cur_t)
                idx_t += 1
                continue
            c = tok[0]
            if c in ("b", "B"):
                if idx_t + 1 < len(tokens):
                    record(tokens[idx_t + 1], tok[1:])
                    idx_t += 2
                else:
                    idx_t += 1
            elif c in ("r", "R"):
                idx_t += 2 if idx_t + 1 < len(tokens) else 1
            elif c in "01xXzZ" and len(tok) >= 2:
                record(tok[1:], c)
                idx_t += 1
            else:
                idx_t += 1

    for line in body_text.splitlines():
        s = line.strip()
        if not s:
            continue
        if in_comment:
            if "$end" in s:
                in_comment = False
            continue
        if s.startswith("$comment"):
            if "$end" not in s:
                in_comment = True
            continue
        if s.startswith("$"):
            parts = s.split()
            if len(parts) > 1 and parts[0] in ("$dumpvars", "$dumpoff", "$dumpon", "$dumpall"):
                parse_value_tokens(parts[1:])
            continue
        parse_value_tokens(s.split())

    for sig in signals:
        sig["changes"] = _downsample_changes(sig["changes"], max_points)

    events.sort(key=lambda ev: ev["t"])
    return {
        "timescale": timescale,
        "end_time": end_t,
        "signals": signals,
        "events": events,
    }
