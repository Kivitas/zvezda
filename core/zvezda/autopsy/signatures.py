"""Fault signature library for the Machine Autopsy (plan.md §8.2).

The library is plain data in ``config/autopsy/signatures.yaml``: the discrete
feature domain, the topology used by feature extraction, model hyper-parameters
and one :class:`FaultSignature` per fault class.
"""
from __future__ import annotations

import hashlib
import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

UNKNOWN = "UNKNOWN"
MISSING = "na"   # observed value meaning "not applicable / no data": feature skipped

DEFAULT_LIBRARY_PATH = Path(__file__).resolve().parents[3] / "config" / "autopsy" / "signatures.yaml"


@dataclass(frozen=True)
class FeatureSpec:
    """One discrete feature: its name, ordered values and a phrase per value."""

    name: str
    description: str
    values: tuple[str, ...]
    phrases: dict[str, str]

    def phrase(self, value: str) -> str:
        """Plain-words description of ``value``."""
        return self.phrases.get(value, f"{self.name}={value}")


@dataclass(frozen=True)
class Topology:
    """Node roles, conductive neighbours and load-group membership."""

    roles: dict[str, str]
    subsystems: dict[str, str]
    neighbours: dict[str, frozenset[str]]
    load_groups: dict[str, tuple[str, ...]]
    electrically_coupled: frozenset[str]

    @staticmethod
    def from_dict(d: Mapping[str, Any]) -> Topology:
        """Build from the ``topology:`` mapping of the signature YAML."""
        nodes = d.get("nodes", {}) or {}
        roles = {str(k): str((v or {}).get("role", "load")) for k, v in nodes.items()}
        subs = {str(k): str((v or {}).get("subsystem", k)) for k, v in nodes.items()}
        nb: dict[str, set[str]] = {k: set() for k in roles}
        for link in d.get("links", []) or []:
            a, b = (link["a"], link["b"]) if isinstance(link, Mapping) else (link[0], link[1])
            nb.setdefault(str(a), set()).add(str(b))
            nb.setdefault(str(b), set()).add(str(a))
        groups: dict[str, tuple[str, ...]] = {}
        for g, members in (d.get("load_groups", {}) or {}).items():
            if isinstance(members, Mapping):
                members = members.get("nodes", members)
            groups[str(g)] = tuple(sorted(str(m) for m in members))
        return Topology(roles=roles, subsystems=subs,
                        neighbours={k: frozenset(v) for k, v in nb.items()},
                        load_groups=groups,
                        electrically_coupled=frozenset(str(x) for x in d.get("electrically_coupled", []) or []))

    @staticmethod
    def from_thermal_yaml(path: str | Path, base: Topology | None = None) -> Topology:
        """Build from a twin config (``config/thermal/*.yaml``), keeping roles/labels of ``base``.

        Roles are inferred from node ids when ``base`` does not know a node.
        """
        d = yaml.safe_load(Path(path).read_text())
        roles: dict[str, str] = {}
        subs: dict[str, str] = {}
        for n in d.get("nodes", []):
            nid = str(n["id"])
            if base is not None and nid in base.roles:
                roles[nid], subs[nid] = base.roles[nid], base.subsystems[nid]
                continue
            if nid in ("regulator", "battery", "structure"):
                roles[nid] = nid
            elif nid.startswith(("panel", "radiator")):
                roles[nid] = "exterior"
            else:
                roles[nid] = "load"
            subs[nid] = str(n.get("name", nid))
        nb: dict[str, set[str]] = {k: set() for k in roles}
        for link in d.get("links", []):
            nb.setdefault(link["a"], set()).add(link["b"])
            nb.setdefault(link["b"], set()).add(link["a"])
        groups = {g: tuple(sorted((v.get("nodes") or {}).keys()))
                  for g, v in ((d.get("power") or {}).get("groups") or {}).items()}
        pw = d.get("power") or {}
        coupled = {pw[k]["node"] for k in ("regulator", "battery") if isinstance(pw.get(k), Mapping)}
        return Topology(roles=roles, subsystems=subs, neighbours={k: frozenset(v) for k, v in nb.items()},
                        load_groups=groups,
                        electrically_coupled=frozenset(coupled or (base.electrically_coupled if base else ())))

    def role(self, node: str) -> str:
        """Role of ``node`` (``load`` if unknown)."""
        return self.roles.get(node, "load")

    def subsystem(self, node: str) -> str:
        """Human label of the subsystem a node belongs to."""
        return self.subsystems.get(node, node)


@dataclass(frozen=True)
class FaultSignature:
    """Expected discrete feature values for one fault class.

    ``expect`` maps feature name -> {value: normalised weight}. Features absent
    from ``expect`` are "don't care" (flat likelihood).
    """

    fault: str
    name: str
    kind: str
    prior: float
    description: str
    expect: dict[str, dict[str, float]]
    aliases: tuple[str, ...] = ()
    key_features: frozenset[str] = frozenset()

    def likelihood(self, spec: FeatureSpec, value: str, alpha: float, strength: float,
                   key_strength: float | None = None) -> float:
        """Laplace-smoothed P(value | fault) for one feature.

        Key (defining) features use ``key_strength`` pseudo-observations instead of
        ``strength``, so contradicting them costs more.
        """
        n = len(spec.values)
        w = self.expect.get(spec.name)
        if w is None:
            return 1.0 / n
        if key_strength is not None and spec.name in self.key_features:
            strength = key_strength
        return (strength * w.get(value, 0.0) + alpha) / (strength + alpha * n)

    def expected_values(self, feature: str) -> list[str]:
        """Values this signature expects for ``feature``, most likely first."""
        w = self.expect.get(feature, {})
        return [v for v, _ in sorted(w.items(), key=lambda kv: (-kv[1], kv[0])) if w[v] > 0]


@dataclass(frozen=True)
class ModelParams:
    """Naive-Bayes hyper-parameters."""

    alpha: float = 1.0
    strength: float = 10.0
    temperature: float = 1.6
    unknown_prior: float = 0.06
    min_feature_weight: float = 0.0
    key_strength: float = 40.0


@dataclass(frozen=True)
class SignatureLibrary:
    """The whole parsed library."""

    features: dict[str, FeatureSpec]
    faults: dict[str, FaultSignature]
    topology: Topology
    thresholds: dict[str, float]
    model: ModelParams
    sha256: str = ""
    path: str = ""
    aliases: dict[str, str] = field(default_factory=dict)

    @staticmethod
    def load(path: str | Path | None = None) -> SignatureLibrary:
        """Load the library YAML (default ``config/autopsy/signatures.yaml``)."""
        p = Path(path) if path is not None else DEFAULT_LIBRARY_PATH
        raw = p.read_bytes()
        lib = SignatureLibrary.from_dict(yaml.safe_load(raw))
        return SignatureLibrary(features=lib.features, faults=lib.faults, topology=lib.topology,
                                thresholds=lib.thresholds, model=lib.model,
                                sha256=hashlib.sha256(raw).hexdigest(), path=str(p), aliases=lib.aliases)

    @staticmethod
    def from_dict(d: Mapping[str, Any]) -> SignatureLibrary:
        """Build from an already-parsed YAML mapping (validates feature values)."""
        features: dict[str, FeatureSpec] = {}
        for name, fd in d["features"].items():
            vals = {str(k): str(v) for k, v in fd["values"].items()}
            features[name] = FeatureSpec(name=name, description=str(fd.get("description", "")),
                                         values=tuple(vals), phrases=vals)
        m = d.get("model", {}) or {}
        model = ModelParams(**{k: float(v) for k, v in m.items()})
        faults: dict[str, FaultSignature] = {}
        aliases: dict[str, str] = {}
        for key, fd in d["faults"].items():
            expect: dict[str, dict[str, float]] = {}
            for feat, spec in (fd.get("features") or {}).items():
                if feat not in features:
                    raise ValueError(f"fault {key}: unknown feature {feat!r}")
                expect[feat] = _normalise(feat, spec, features[feat], model.min_feature_weight, key)
            keys = frozenset(str(k) for k in fd.get("key_features", []) or [])
            for kf in keys:
                if kf not in expect:
                    raise ValueError(f"fault {key}: key feature {kf!r} has no expected values")
            al = tuple(str(a) for a in fd.get("aliases", []) or [])
            for a in al:
                aliases[a] = key
            faults[key] = FaultSignature(fault=key, name=str(fd.get("name", key)),
                                         kind=str(fd.get("kind", "fault")), prior=float(fd.get("prior", 1.0)),
                                         description=" ".join(str(fd.get("description", "")).split()),
                                         expect=expect, aliases=al, key_features=keys)
        thr = {k: float(v) for k, v in (d.get("thresholds") or {}).items()}
        return SignatureLibrary(features=features, faults=faults,
                                topology=Topology.from_dict(d.get("topology") or {}),
                                thresholds=thr, model=model, aliases=aliases)

    def canonical(self, label: str) -> str:
        """Map a ground-truth / alias label to a library class or ``UNKNOWN``."""
        if label in self.faults:
            return label
        if label in self.aliases:
            return self.aliases[label]
        return UNKNOWN

    def class_priors(self) -> dict[str, float]:
        """Normalised prior over faults + UNKNOWN."""
        tot = sum(f.prior for f in self.faults.values())
        known = 1.0 - self.model.unknown_prior
        out = {k: known * f.prior / tot for k, f in self.faults.items()}
        out[UNKNOWN] = self.model.unknown_prior
        return out

    def log_likelihoods(self, fv: Mapping[str, str]) -> dict[str, float]:
        """Sum of log P(feature value | class) for every class incl. UNKNOWN.

        Features observed as ``na`` (missing / not applicable) are skipped for all classes.
        """
        a, s, ks = self.model.alpha, self.model.strength, self.model.key_strength
        used = [(n, spec) for n, spec in self.features.items() if fv[n] != MISSING]
        out: dict[str, float] = {}
        for k, f in self.faults.items():
            out[k] = sum(math.log(f.likelihood(spec, fv[n], a, s, ks)) for n, spec in used)
        out[UNKNOWN] = sum(-math.log(len(spec.values)) for _, spec in used)
        return out


def _normalise(feat: str, spec: Any, fs: FeatureSpec, floor: float, fault: str) -> dict[str, float]:
    if isinstance(spec, (str, bool)):
        spec = {_yaml_str(spec): 1.0}
    elif isinstance(spec, list):
        spec = {_yaml_str(v): 1.0 for v in spec}
    w = {_yaml_str(k): float(v) for k, v in spec.items()}
    for v in w:
        if v == MISSING:
            raise ValueError(f"fault {fault}: feature {feat} lists {MISSING!r} (missing data is never scored)")
        if v not in fs.values:
            raise ValueError(f"fault {fault}: feature {feat} has no value {v!r} (allowed {fs.values})")
    w = {k: v for k, v in w.items() if v > floor}
    tot = sum(w.values())
    if tot <= 0:
        raise ValueError(f"fault {fault}: feature {feat} has no positive weight")
    return {k: v / tot for k, v in w.items()}


def _yaml_str(v: Any) -> str:
    """YAML 1.1 turns bare yes/no into booleans; map them back."""
    if v is True:
        return "yes"
    if v is False:
        return "no"
    return str(v)
