"""Autopsy accuracy scoring (plan.md §8.3, §13 "Autopsy accuracy").

Ground-truth labels not in the library are mapped to ``UNKNOWN``: ranking
``UNKNOWN`` top-1 for an out-of-library fault counts as correct.
"""
from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from typing import Any

from .engine import ground_truth_labels
from .report import IncidentReport
from .signatures import UNKNOWN, SignatureLibrary


def _ranked(report: IncidentReport | Mapping[str, Any]) -> list[tuple[str, float]]:
    if isinstance(report, IncidentReport):
        return [(h.fault, h.prob) for h in report.hypotheses]
    return [(h["fault"], float(h["prob"])) for h in report["hypotheses"]]


def score(reports: Sequence[IncidentReport | Mapping[str, Any]], ground_truths: Sequence[Any],
          library: SignatureLibrary | None = None, n_bins: int = 10) -> dict[str, Any]:
    """Score reports against ground truth.

    Args:
        reports: :class:`IncidentReport` objects or their ``to_dict()``.
        ground_truths: one per report: label str, ``{"fault": ...}`` dict, or a list of
            those for compound faults.
        library: maps aliases / out-of-library labels (default library if ``None``).
        n_bins: calibration bins over [0, 1].

    Returns:
        ``{"n", "top1", "top3", "confusion", "calibration", "brier", "ece"}`` where

        * top1: fraction whose top-ranked class is one of the true labels;
        * top3: fraction where *every* true label is in the top 3 (strict for compound);
        * confusion: ``{true_label: {predicted_top1: count}}`` (one row per true label,
          so a compound incident adds a count to each of its rows; UNKNOWN included);
        * calibration: per bin ``{"lo","hi","n","mean_pred","hit_rate"}`` over every
          (report, class) pair, hit = class is a true label;
        * brier: mean over reports of sum over classes of (p - hit)^2;
        * ece: expected calibration error of the bins.
    """
    if len(reports) != len(ground_truths):
        raise ValueError("reports and ground_truths differ in length")
    lib = library or SignatureLibrary.load()
    classes = [*lib.faults, UNKNOWN]
    n = len(reports)
    top1 = top3 = 0
    confusion: dict[str, dict[str, int]] = {c: {p: 0 for p in classes} for c in classes}
    bins = [{"lo": i / n_bins, "hi": (i + 1) / n_bins, "n": 0, "sum_p": 0.0, "hits": 0} for i in range(n_bins)]
    brier = 0.0
    for rep, gt in zip(reports, ground_truths):
        truth = sorted({lib.canonical(lb) for lb in ground_truth_labels(gt)})
        ranked = _ranked(rep)
        labels = [lib.canonical(k) for k, _ in ranked]
        pred = labels[0] if labels else UNKNOWN
        top1 += pred in truth
        top3 += all(t in labels[:3] for t in truth)
        for t in truth:
            confusion[t][pred] += 1
        probs = dict(ranked)
        for c in classes:
            raw_p = float(probs.get(c, 0.0))
            p = min(1.0, max(0.0, raw_p)) if math.isfinite(raw_p) else 0.0
            hit = c in truth
            b = bins[min(int(p * n_bins), n_bins - 1)]
            b["n"] += 1
            b["sum_p"] += p
            b["hits"] += hit
            brier += (p - hit) ** 2
    calib = []
    ece = 0.0
    total = sum(b["n"] for b in bins) or 1
    for b in bins:
        mp = b["sum_p"] / b["n"] if b["n"] else None
        hr = b["hits"] / b["n"] if b["n"] else None
        if b["n"]:
            ece += b["n"] / total * abs(mp - hr)
        calib.append({"lo": round(b["lo"], 6), "hi": round(b["hi"], 6), "n": b["n"],
                      "mean_pred": None if mp is None else round(mp, 6),
                      "hit_rate": None if hr is None else round(hr, 6)})
    return {"n": n, "top1": top1 / n if n else 0.0, "top3": top3 / n if n else 0.0,
            "confusion": confusion, "calibration": calib,
            "brier": brier / n if n else 0.0, "ece": round(ece, 6)}
