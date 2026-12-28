"""ZVEZDA Stage 3 MVP benchmarks: detection metrics (§13) and held-out autopsy evaluation (§8.3)."""
from __future__ import annotations

from .autopsy_eval import AutopsyEvalResult, evaluate_held_out
from .detection import DetectionBenchmarkResult, render_delay_far_svg, run_detection_benchmark

__all__ = [
    "AutopsyEvalResult",
    "DetectionBenchmarkResult",
    "evaluate_held_out",
    "render_delay_far_svg",
    "run_detection_benchmark",
]
