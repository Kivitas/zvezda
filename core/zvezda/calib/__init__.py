"""Lab-rig thermal calibration (plan.md 6.4; CONTRACTS.md "Calibration and TVAC-lite").

Workflow::

    prof = design_excitation(net, power)                 # timed SET_LOAD telecommands to run on the rig
    run = load_run("recordings/calib_fit.mcap", net, power)   # or extract_run(envelopes, ...)
    res = calibrate("config/thermal/lab_rig.yaml", [run], [holdout_run])
    path = write_calibration(res, "config/calib", "20261227", base_path="config/thermal/lab_rig.yaml")
    cfg = load_calibrated("config/thermal/lab_rig.yaml", path)   # base + overlay, for the twin

CLI: ``python -m zvezda.calib {design,fit,demo}`` (see docs/calibration.md).
"""
from .data import RunData, extract_run, file_sha256, load_run, read_envelopes
from .excitation import ExcitationProfile, TimedTc, design_excitation, local_time_constants
from .fit import CalibrationResult, calibrate, evaluate, write_calibration
from .metrics import ZV_TH_001_LIMIT_C, simulate_network, steady_mask, summarize, tracking_metrics
from .model import LabModel
from .overlay import (
    OverlayError,
    apply_overrides,
    calibrated_network,
    calibrated_twin,
    load_calibrated,
    write_merged,
    write_overlay,
)

__all__ = [
    "ZV_TH_001_LIMIT_C",
    "CalibrationResult",
    "ExcitationProfile",
    "LabModel",
    "OverlayError",
    "RunData",
    "TimedTc",
    "apply_overrides",
    "calibrate",
    "calibrated_network",
    "calibrated_twin",
    "design_excitation",
    "evaluate",
    "extract_run",
    "file_sha256",
    "load_calibrated",
    "load_run",
    "local_time_constants",
    "read_envelopes",
    "simulate_network",
    "steady_mask",
    "summarize",
    "tracking_metrics",
    "write_calibration",
    "write_merged",
    "write_overlay",
]
