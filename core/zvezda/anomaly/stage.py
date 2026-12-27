"""AnomalyStage: residual change detection + raw-reading plausibility -> Event envelopes.

Pipeline per residual channel (e.g. ``thermal.regulator``)::

    Residual (10 Hz) -> input select -> 1 s bin mean -> Whitener (AR(1)) -> CUSUM + EWMA

Why decimate to 1 Hz: thermal residuals change on a time scale of seconds to
minutes, so 10 Hz samples add almost no information but 10x the number of
statistical "trials"; 1 Hz means also average sensor noise and make the AR(1)
model a better fit. Detection latency cost: <= 1 s.

Default design and family-wise false-alarm rate
-----------------------------------------------
Per channel: CUSUM two-sided, ARL0 = 1e6 s, design shift 1 sigma (k = 0.5,
h = 12.65 by Siegmund), and EWMA lambda = 0.05, ARL0 = 1e6 s (L = 4.75 by
Markov chain). Each detector gives 3600 / 1e6 = 0.0036 false alarms/h, so with
15 channels x 2 detectors the design family-wise rate is ~0.11 false alarms/h
(union bound, about one per 9 h), well under the 1/h target. Delays (Siegmund /
Markov chain, 1 Hz, in units of the whitened 1 s-mean innovation sigma):

==========  ===========  ===========
shift       CUSUM ARL1   EWMA ARL1
==========  ===========  ===========
0.25 sigma  ~7900 s      ~4900 s
0.5 sigma   ~190 s       ~185 s
1 sigma     ~26 s        ~27 s
2 sigma     ~9 s         ~10 s
==========  ===========  ===========

CUSUM is tuned for steps of ~1 sigma; the EWMA adds robustness for smaller
shifts and drifts. Note that AR(1) whitening turns a persistent step ``D`` in the
residual into a transient ``D / sigma_e`` followed by a persistent
``D (1 - phi) / sigma_e``; strongly autocorrelated channels therefore need a
larger raw step to reach "1 sigma". Ramps (the usual thermal fault signature)
whiten into steps.

Parameter-estimation error matters more than the ARL formula: with a 5 min
warm-up, simulated clean white residuals gave ~3x the design FAR (a few % low
``sigma_e``, mean offset ~1/sqrt(N)). Hence the defaults ``warmup = 1800``
(30 min) and ``whitener_sigma_inflation = 1.03``: in 480 channel-hours of
simulated clean 10 Hz AR(1) residuals (phi_10Hz in {0, 0.9, 0.99, 0.999}) the
stage raised **zero** alarms (95 % upper bound 0.094/h for 15 channels).
For short scenarios use :data:`SHORT_WARMUP_PRESET` (warmup 300 s, inflation
1.08): ~0.16 false alarms/h for 15 channels in simulation (iid residuals), still
well under 1/h, at ~8 % longer delays.
These numbers assume Gaussian residuals; real data has heavier tails and model
error, so the measured clean-run FAR (``metrics``) is the number to report,
not the design value.

Input selection (``ResidualChannelConfig.input``): ``"normalized"`` (default)
uses ``value / sigma`` (falls back to ``value`` if ``sigma <= 0``) so a
twin band that widens during transients desensitises the detector;
``"value"`` and ``"whitened"`` use those fields directly. The Whitener always
runs (it re-standardises the 1 s means).

Warm-up: the first ``warmup`` decimated samples (default 1800 = 30 min) fit the
whitener; no residual detection happens during warm-up. A fault already present
at start-up is absorbed into ``mu`` (only plausibility checks can see it).

Plausibility runs on raw ``ThermalReading`` (channel ``thermal.<node>``) and
``PowerReading`` (channel ``power.<channel>``, value ``power_w``) and sequence
gaps per ``source_id`` of those raw envelopes.
"""
from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, fields, replace
from typing import Any

from zvezda.messages import (
    Envelope,
    Event,
    PowerReading,
    Residual,
    Severity,
    SourceKind,
    Stage,
    ThermalReading,
)

from .detectors import Alarm, Cusum, Ewma, design_cusum, design_ewma
from .plausibility import (
    DEFAULT_PLAUSIBILITY,
    PlausAlarm,
    PlausibilityConfig,
    RangeCheck,
    RateCheck,
    SeqGapCheck,
    StuckCheck,
)
from .whitening import Whitener

SOURCE_ID = "ground.anomaly"


@dataclass
class ResidualChannelConfig:
    """Per-residual-channel detector settings (see module docstring for defaults rationale)."""
    enabled: bool = True
    input: str = "normalized"            # "normalized" | "value" | "whitened"
    decimate_s: float = 1.0              # 0 -> no decimation (use sample_period_s for ARL conversion)
    sample_period_s: float = 0.1         # nominal input period when decimate_s == 0
    warmup: int = 1800                   # samples after decimation (30 min at 1 Hz)
    whitener_center: bool = True
    whitener_adapt_alpha: float = 0.0
    whitener_sigma_inflation: float = 1.03
    cusum_enabled: bool = True
    cusum_arl0_s: float = 1.0e6
    cusum_shift_sigma: float = 1.0
    cusum_h: float | None = None         # override designed h
    ewma_enabled: bool = True
    ewma_lambda: float = 0.05
    ewma_arl0_s: float = 1.0e6
    ewma_L: float | None = None          # override designed L
    rearm_frac: float = 0.5
    severity: Severity = Severity.MEDIUM

    def __post_init__(self) -> None:
        if self.input not in ("normalized", "value", "whitened"):
            raise ValueError(f"input must be normalized|value|whitened, got {self.input!r}")
        if self.decimate_s < 0 or self.sample_period_s <= 0:
            raise ValueError("decimate_s must be >= 0 and sample_period_s > 0")
        if not 0.0 < self.rearm_frac < 1.0:
            raise ValueError("rearm_frac must be in (0, 1)")

    @property
    def period_s(self) -> float:
        """Detector sample period in seconds."""
        return self.decimate_s if self.decimate_s > 0 else self.sample_period_s


DEFAULT_RESIDUAL_CONFIG: dict[str, ResidualChannelConfig] = {"*": ResidualChannelConfig()}

#: Use as ``AnomalyStage(residual_config={"*": SHORT_WARMUP_PRESET})`` for scenarios shorter than ~40 min.
SHORT_WARMUP_PRESET: dict[str, Any] = {"warmup": 300, "whitener_sigma_inflation": 1.08}

_PLAUS_SEVERITY = {
    "PLAUS_RANGE": Severity.HIGH,
    "PLAUS_RATE": Severity.MEDIUM,
    "PLAUS_STUCK": Severity.MEDIUM,
    "PLAUS_SEQ_GAP": Severity.LOW,
}


def _coerce(cls: type, v: Any) -> Any:
    if isinstance(v, cls):
        return v
    if isinstance(v, Mapping):
        names = {f.name for f in fields(cls)}
        unknown = set(v) - names
        if unknown:
            raise ValueError(f"unknown {cls.__name__} keys: {sorted(unknown)}")
        d = dict(v)
        if "severity" in d and not isinstance(d["severity"], Severity):
            d["severity"] = Severity(d["severity"])
        return cls(**d)
    raise TypeError(f"expected {cls.__name__} or dict, got {type(v).__name__}")


def _lookup(table: Mapping[str, Any], channel: str, subsystem: str) -> Any:
    if channel in table:
        return table[channel]
    if subsystem in table:
        return table[subsystem]
    return table["*"]


class _ResidualChannel:
    """State for one residual channel."""

    def __init__(self, cfg: ResidualChannelConfig, design_cache: dict[tuple, Any]) -> None:
        self.cfg = cfg
        self.whitener = Whitener(cfg.warmup, center=cfg.whitener_center, adapt_alpha=cfg.whitener_adapt_alpha,
                                 sigma_inflation=cfg.whitener_sigma_inflation)
        period = cfg.period_s
        self.cusum: Cusum | None = None
        self.ewma: Ewma | None = None
        if cfg.cusum_enabled:
            key = ("c", cfg.cusum_arl0_s / period, cfg.cusum_shift_sigma)
            if key not in design_cache:
                design_cache[key] = design_cusum(key[1], key[2])
            k, h = design_cache[key]
            self.cusum = Cusum(k, cfg.cusum_h if cfg.cusum_h is not None else h, cfg.rearm_frac)
        if cfg.ewma_enabled:
            if cfg.ewma_L is not None:
                L = cfg.ewma_L
            else:
                key = ("e", cfg.ewma_arl0_s / period, cfg.ewma_lambda)
                if key not in design_cache:
                    design_cache[key] = design_ewma(key[1], key[2])
                L = design_cache[key]
            self.ewma = Ewma(cfg.ewma_lambda, L, rearm_frac=cfg.rearm_frac)
        self.bin_us = round(cfg.decimate_s * 1e6)
        self._bin_idx: int | None = None
        self._bin_sum = 0.0
        self._bin_raw = 0.0
        self._bin_n = 0

    def _select(self, r: Residual) -> float:
        mode = self.cfg.input
        if mode == "value":
            return r.value
        if mode == "whitened":
            return r.whitened
        return r.value / r.sigma if r.sigma > 0 else r.value

    def push(self, r: Residual, t_us: int) -> list[tuple[str, Alarm, float]]:
        """Add one residual; returns ``(detector, alarm, bin_mean_raw)`` tuples."""
        x = self._select(r)
        if not math.isfinite(x):
            return []
        if self.bin_us <= 0:
            return self._detect(x, r.value, t_us)
        idx = t_us // self.bin_us
        out: list[tuple[str, Alarm, float]] = []
        if self._bin_idx is not None and idx != self._bin_idx and self._bin_n > 0:
            out = self._detect(self._bin_sum / self._bin_n, self._bin_raw / self._bin_n,
                               self._bin_idx * self.bin_us)
            self._bin_sum = self._bin_raw = 0.0
            self._bin_n = 0
        self._bin_idx = idx
        self._bin_sum += x
        self._bin_raw += r.value
        self._bin_n += 1
        return out

    def _detect(self, x: float, raw: float, t_sample_us: int) -> list[tuple[str, Alarm, float]]:
        z = self.whitener.update(x)
        if z is None:
            return []
        out: list[tuple[str, Alarm, float]] = []
        if self.cusum is not None:
            out += [("cusum", a, raw) for a in self.cusum.update(z, t_sample_us)]
        if self.ewma is not None:
            out += [("ewma", a, raw) for a in self.ewma.update(z, t_sample_us)]
        return out


class _PlausChannel:
    def __init__(self, cfg: PlausibilityConfig) -> None:
        self.checks: list[Any] = []
        if cfg.lo is not None or cfg.hi is not None:
            self.checks.append(RangeCheck(cfg.lo, cfg.hi))
        if cfg.max_rate_per_s is not None:
            self.checks.append(RateCheck(cfg.max_rate_per_s))
        if cfg.stuck_window_s is not None:
            self.checks.append(StuckCheck(cfg.stuck_window_s, cfg.stuck_eps, cfg.stuck_min_samples))

    def check(self, t_us: int, v: float) -> list[PlausAlarm]:
        out: list[PlausAlarm] = []
        for c in self.checks:
            out += c.check(t_us, v)
        return out


class AnomalyStage(Stage):
    """Residual change detection (L3) and raw-reading plausibility (L0).

    Args:
        residual_config: ``{channel | subsystem | "*": ResidualChannelConfig | dict}``.
            Entries override :data:`DEFAULT_RESIDUAL_CONFIG`; lookup is exact
            channel, then subsystem, then ``"*"``. Dict entries are merged onto
            the ``"*"`` entry.
        plausibility_config: same scheme over :data:`DEFAULT_PLAUSIBILITY`.
        subsystem_map: ``{channel: subsystem}``; default subsystem is the
            channel prefix before the first ``"."`` (``thermal.regulator`` -> ``thermal``).
        seq_gap: enable sequence-gap checking on raw reading envelopes.
        source_id: source id of emitted events.

    Emitted ``Event.data`` always contains ``stat``, ``threshold``,
    ``direction`` ("+"/"-"), ``first_t_us`` (estimated onset) and
    ``detector``; residual events add ``k``/``h`` or ``lambda``/``L``,
    ``arl0_s`` and ``bin_mean``.
    """

    def __init__(self, residual_config: Mapping[str, Any] | None = None,
                 plausibility_config: Mapping[str, Any] | None = None,
                 subsystem_map: Mapping[str, str] | None = None,
                 seq_gap: bool = True, source_id: str = SOURCE_ID) -> None:
        self.residual_config = self._merge(DEFAULT_RESIDUAL_CONFIG, residual_config, ResidualChannelConfig)
        self.plausibility_config = self._merge(DEFAULT_PLAUSIBILITY, plausibility_config, PlausibilityConfig)
        self.subsystem_map = dict(subsystem_map or {})
        self.seq_gap_enabled = bool(seq_gap)
        self.source_id = source_id
        self._design_cache: dict[tuple, Any] = {}
        self.reset()

    @staticmethod
    def _merge(defaults: Mapping[str, Any], user: Mapping[str, Any] | None, cls: type) -> dict[str, Any]:
        out = {k: replace(v) for k, v in defaults.items()}
        items = sorted((user or {}).items(), key=lambda kv: kv[0] != "*")  # "*" first
        for key, v in items:
            if isinstance(v, Mapping):
                names = {f.name for f in fields(cls)}
                unknown = set(v) - names
                if unknown:
                    raise ValueError(f"unknown {cls.__name__} keys for {key!r}: {sorted(unknown)}")
                base = out.get(key, out["*"])
                v = replace(base, **{kk: (Severity(vv) if kk == "severity" else vv) for kk, vv in v.items()})
            out[key] = _coerce(cls, v)
        return out

    def reset(self) -> None:
        """Drop all per-channel state and restart sequence numbering."""
        self._seq = 0
        self._res: dict[str, _ResidualChannel] = {}
        self._plaus: dict[str, _PlausChannel | None] = {}
        self._seqgap = SeqGapCheck()

    # ------------------------------------------------------------ helpers
    def subsystem_of(self, channel: str) -> str:
        """Subsystem name of a channel."""
        if channel in self.subsystem_map:
            return self.subsystem_map[channel]
        return channel.split(".", 1)[0] if "." in channel else channel

    def config_for(self, channel: str) -> ResidualChannelConfig:
        """Effective residual config for ``channel``."""
        return _lookup(self.residual_config, channel, self.subsystem_of(channel))

    def _event(self, t_us: int, code: str, severity: Severity, subsystem: str, channel: str,
               message: str, level: str, data: dict[str, Any]) -> Envelope:
        self._seq += 1
        return Envelope(source_id=self.source_id, kind=SourceKind.GROUND, seq=self._seq, t_aligned_us=t_us,
                        payload=Event(code=code, severity=severity, subsystem=subsystem, channel=channel,
                                      message=message, level=level, data=data))

    # ------------------------------------------------------------ processing
    def process(self, env: Envelope) -> list[Envelope]:
        """Consume one envelope; return zero or more Event envelopes."""
        p = env.payload
        if isinstance(p, Residual):
            return self._on_residual(env, p)
        if isinstance(p, ThermalReading):
            return self._on_reading(env, f"thermal.{p.node}", p.temp_c)
        if isinstance(p, PowerReading):
            return self._on_reading(env, f"power.{p.channel}", p.power_w)
        return []

    def _on_residual(self, env: Envelope, r: Residual) -> list[Envelope]:
        ch = self._res.get(r.channel)
        if ch is None:
            cfg = self.config_for(r.channel)
            if not cfg.enabled:
                return []
            ch = self._res[r.channel] = _ResidualChannel(cfg, self._design_cache)
        out: list[Envelope] = []
        sub = self.subsystem_of(r.channel)
        for det, a, raw in ch.push(r, env.t_aligned_us):
            code = "ANOM_CUSUM" if det == "cusum" else "ANOM_EWMA"
            arl0 = ch.cfg.cusum_arl0_s if det == "cusum" else ch.cfg.ewma_arl0_s
            data: dict[str, Any] = {"stat": float(a.stat), "threshold": float(a.threshold),
                                    "direction": a.direction, "first_t_us": int(a.first_t_us),
                                    "detector": det, "arl0_s": float(arl0), "bin_mean": float(raw)}
            data.update({kk: float(vv) for kk, vv in a.extra.items()})
            msg = (f"{det.upper()} {a.direction} alarm on {r.channel}: stat {a.stat:.2f} > "
                   f"{a.threshold:.2f} (mean residual {raw:+.3g})")
            out.append(self._event(env.t_aligned_us, code, ch.cfg.severity, sub, r.channel, msg, "L3", data))
        return out

    def _on_reading(self, env: Envelope, channel: str, value: float) -> list[Envelope]:
        out: list[Envelope] = []
        sub = self.subsystem_of(channel)
        alarms: list[PlausAlarm] = []
        if self.seq_gap_enabled:
            alarms += self._seqgap.check(env.source_id, env.seq, env.t_aligned_us)
        if channel not in self._plaus:
            cfg: PlausibilityConfig = _lookup(self.plausibility_config, channel, sub)
            self._plaus[channel] = _PlausChannel(cfg) if cfg.enabled else None
        pc = self._plaus[channel]
        if pc is not None:
            alarms += pc.check(env.t_aligned_us, float(value))
        for a in alarms:
            ev_channel = env.source_id if a.code == "PLAUS_SEQ_GAP" else channel
            data: dict[str, Any] = {"stat": float(a.stat), "threshold": float(a.threshold),
                                    "direction": a.direction, "first_t_us": int(a.first_t_us),
                                    "detector": a.code[6:].lower()}
            data.update(a.extra)
            msg = f"{a.code} on {ev_channel}: stat {a.stat:.4g} vs threshold {a.threshold:.4g}"
            out.append(self._event(env.t_aligned_us, a.code, _PLAUS_SEVERITY[a.code], sub, ev_channel,
                                   msg, "L0", data))
        return out

    # ------------------------------------------------------------ reporting
    def expected_false_alarms_per_hour(self, channels: list[str]) -> float:
        """Design (union-bound) family-wise false alarms/h for residual detectors on ``channels``."""
        rate = 0.0
        for c in channels:
            cfg = self.config_for(c)
            if not cfg.enabled:
                continue
            if cfg.cusum_enabled:
                rate += 3600.0 / cfg.cusum_arl0_s
            if cfg.ewma_enabled:
                rate += 3600.0 / cfg.ewma_arl0_s
        return rate
