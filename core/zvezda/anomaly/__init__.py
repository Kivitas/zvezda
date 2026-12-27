"""ZVEZDA anomaly engine: whitening, change detection, plausibility, incident correlation.

See ``stage.py`` for the default design and its family-wise false-alarm rate.
"""
from .correlator import DEFAULT_GRAPH_EDGES, IncidentCorrelator
from .detectors import (
    Alarm,
    Cusum,
    Ewma,
    cusum_arl,
    cusum_arl1,
    cusum_arl_one_sided,
    design_cusum,
    design_ewma,
    ewma_arl,
)
from .metrics import CurvePoint, FarResult, delay_far_curve, false_alarm_rate, lead_time, poisson_upper
from .plausibility import (
    DEFAULT_PLAUSIBILITY,
    PlausAlarm,
    PlausibilityConfig,
    RangeCheck,
    RateCheck,
    SeqGapCheck,
    StuckCheck,
)
from .stage import DEFAULT_RESIDUAL_CONFIG, SHORT_WARMUP_PRESET, AnomalyStage, ResidualChannelConfig
from .whitening import PeriodicBaseline, Whitener

__all__ = [
    "DEFAULT_GRAPH_EDGES",
    "DEFAULT_PLAUSIBILITY",
    "DEFAULT_RESIDUAL_CONFIG",
    "SHORT_WARMUP_PRESET",
    "Alarm",
    "AnomalyStage",
    "CurvePoint",
    "Cusum",
    "Ewma",
    "FarResult",
    "IncidentCorrelator",
    "PeriodicBaseline",
    "PlausAlarm",
    "PlausibilityConfig",
    "RangeCheck",
    "RateCheck",
    "ResidualChannelConfig",
    "SeqGapCheck",
    "StuckCheck",
    "Whitener",
    "cusum_arl",
    "cusum_arl1",
    "cusum_arl_one_sided",
    "delay_far_curve",
    "design_cusum",
    "design_ewma",
    "ewma_arl",
    "false_alarm_rate",
    "lead_time",
    "poisson_upper",
]
