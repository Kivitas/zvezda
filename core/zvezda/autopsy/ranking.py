"""Naive-Bayes ranking of fault hypotheses over discrete signature features (plan.md §8.2)."""
from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field

from .signatures import MISSING, UNKNOWN, SignatureLibrary

MAX_EVIDENCE = 6   # strongest items kept per list


@dataclass(frozen=True)
class Hypothesis:
    """One ranked explanation with plain-words evidence."""

    fault: str
    name: str
    kind: str
    prob: float
    evidence_for: tuple[str, ...] = ()
    evidence_against: tuple[str, ...] = ()
    component: int = 0          # which incident component this hypothesis best explains
    log_lr: float = 0.0         # log likelihood ratio vs UNKNOWN (tempered), best component

    def to_dict(self) -> dict:
        """JSON-friendly dict."""
        return {"fault": self.fault, "name": self.name, "kind": self.kind, "prob": round(self.prob, 6),
                "evidence_for": list(self.evidence_for), "evidence_against": list(self.evidence_against),
                "component": self.component, "log_lr": round(self.log_lr, 6)}


@dataclass(frozen=True)
class Ranking:
    """Posterior over classes for one feature vector."""

    posterior: dict[str, float]
    log_lr: dict[str, float]                # tempered log LR vs UNKNOWN
    evidence: dict[str, tuple[tuple[str, ...], tuple[str, ...]]] = field(default_factory=dict)


class NaiveBayesRanker:
    """Tempered naive Bayes with Laplace-smoothed signature likelihoods and an UNKNOWN class."""

    def __init__(self, lib: SignatureLibrary) -> None:
        self.lib = lib
        self.priors = lib.class_priors()

    def rank(self, fv: Mapping[str, str]) -> Ranking:
        """Posterior P(class | features) for one feature vector."""
        ll = self.lib.log_likelihoods(fv)
        temp = max(self.lib.model.temperature, 1e-6)
        logpost = {k: math.log(max(self.priors[k], 1e-300)) + ll[k] / temp for k in ll}
        m = max(logpost.values())
        z = sum(math.exp(v - m) for v in logpost.values())
        post = {k: math.exp(v - m) / z for k, v in logpost.items()}
        lr = {k: (ll[k] - ll[UNKNOWN]) / temp for k in ll}
        ev = {k: self.evidence(k, fv) for k in self.lib.faults}
        ev[UNKNOWN] = self._unknown_evidence(lr)
        return Ranking(posterior=post, log_lr=lr, evidence=ev)

    def evidence(self, fault: str, fv: Mapping[str, str]) -> tuple[tuple[str, ...], tuple[str, ...]]:
        """Plain-words (for, against) lists for ``fault`` given observed features."""
        sig = self.lib.faults[fault]
        a, s = self.lib.model.alpha, self.lib.model.strength
        pro: list[tuple[float, str]] = []
        con: list[tuple[float, str]] = []
        for name, spec in self.lib.features.items():
            if name not in sig.expect:
                continue
            v = fv[name]
            if v == MISSING:
                continue
            ratio = sig.likelihood(spec, v, a, s, self.lib.model.key_strength) * len(spec.values)
            if v == "none" and sig.expect[name].get(v, 0.0) > 0 and ratio < 2.0:
                continue                                              # weak "nothing seen" match
            if ratio >= 1.5:
                pro.append((-ratio, spec.phrase(v)))
            elif sig.expect[name].get(v, 0.0) == 0.0 or ratio < 0.5:
                exp = sig.expected_values(name)
                want = " or ".join(spec.phrase(x) for x in exp[:2])
                con.append((ratio, f"expects {want}; observed {spec.phrase(v)}"))
        pro.sort()
        con.sort()
        return tuple(p for _, p in pro[:MAX_EVIDENCE]), tuple(c for _, c in con[:MAX_EVIDENCE])

    @staticmethod
    def _unknown_evidence(lr: Mapping[str, float]) -> tuple[tuple[str, ...], tuple[str, ...]]:
        best = max((v for k, v in lr.items() if k != UNKNOWN), default=0.0)
        if best <= 0:
            return ("no library signature fits better than chance",), ()
        return (), (f"best library signature fits {math.exp(best):.3g}x better than chance",)


def combine(rankings: Sequence[Ranking], weights: Sequence[float] | None = None) -> dict[str, float]:
    """Mixture of component posteriors (equal weights by default); renormalised."""
    if not rankings:
        return {}
    w = list(weights) if weights is not None else [1.0] * len(rankings)
    tot = sum(w)
    if tot <= 0.0:
        raise ValueError("weights must sum to > 0")
    keys = list(rankings[0].posterior)
    out = {k: sum(wi * r.posterior[k] for wi, r in zip(w, rankings)) / tot for k in keys}
    s = sum(out.values())
    if s <= 0.0:
        return {k: 1.0 / len(keys) for k in keys} if keys else {}
    return {k: v / s for k, v in out.items()}
