"""Machine Autopsy: incident reports with ranked, calibrated fault hypotheses (plan.md §8).

Public API::

    from zvezda.autopsy import Autopsy, score
    report = Autopsy().build(incident_events, context, meta)
    report.to_markdown(); report.to_dict()
    score(reports, ground_truths) -> {"top1", "top3", "confusion", "calibration", "n", ...}
"""
from .engine import Autopsy, format_ground_truth, ground_truth_labels
from .features import FEATURE_NAMES, IncidentData, extract_features, split_components
from .ranking import Hypothesis, NaiveBayesRanker
from .report import STATUS_OPEN, IncidentReport
from .scoring import score
from .signatures import UNKNOWN, FaultSignature, FeatureSpec, SignatureLibrary, Topology

__all__ = [
    "FEATURE_NAMES",
    "STATUS_OPEN",
    "UNKNOWN",
    "Autopsy",
    "FaultSignature",
    "FeatureSpec",
    "Hypothesis",
    "IncidentData",
    "IncidentReport",
    "NaiveBayesRanker",
    "SignatureLibrary",
    "Topology",
    "extract_features",
    "format_ground_truth",
    "ground_truth_labels",
    "score",
    "split_components",
]
