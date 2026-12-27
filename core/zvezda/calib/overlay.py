"""Calibration overlays: versioned YAML files layered on a base thermal config.

File layout (``config/calib/lab_rig.<label>.yaml``)::

    calibration:            # provenance + fit report (not used by the twin)
      label, created_utc, base, base_sha256, git_sha, recordings: [{path, sha256, role}], ...
      report: {...}
    overrides:              # merged onto the base config by load_calibrated()
      nodes: {<id>: {C_j_per_k: .., surface: {area_m2: ..}}}
      links: [{a, b, G_w_per_k}]            # matched by the unordered pair (a, b)
      radiative: [{a, b, r_w_per_k4}]
      environment: {mounts: {..}, t_room_c: ..}
      uncertainty: {c_rel: .., g_rel: .., env_rel: .., rad_rel: ..}
      probe_bias_c: {<id>: ..}              # informational: the twin compares raw probe readings

Every override must name an existing node / link: a typo raises instead of being ignored.
"""
from __future__ import annotations

import copy
import hashlib
import json
import tempfile
import warnings
from collections.abc import Mapping
from pathlib import Path
from typing import Any

import yaml

from zvezda.twin import PowerModel, ThermalNetwork, TwinStage

from .data import file_sha256

#: Keys of ``overrides`` that are carried in the merged config but not read by the twin.
INFO_KEYS = ("probe_bias_c",)


class OverlayError(ValueError):
    """An overlay that does not fit its base config."""


def _read_yaml(path_or_dict: str | Path | Mapping[str, Any]) -> dict[str, Any]:
    if isinstance(path_or_dict, Mapping):
        return copy.deepcopy(dict(path_or_dict))
    with open(path_or_dict, encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def _deep_merge(dst: dict[str, Any], src: Mapping[str, Any]) -> dict[str, Any]:
    for k, v in src.items():
        if isinstance(v, Mapping) and isinstance(dst.get(k), dict):
            _deep_merge(dst[k], v)
        else:
            dst[k] = copy.deepcopy(v)
    return dst


def apply_overrides(base: Mapping[str, Any], overrides: Mapping[str, Any]) -> dict[str, Any]:
    """Merge ``overrides`` (overlay schema above) onto a parsed base config; returns a new dict."""
    cfg = copy.deepcopy(dict(base))
    ov = dict(overrides or {})
    nodes = {str(nd["id"]): nd for nd in cfg.get("nodes") or []}
    for nid, d in (ov.pop("nodes", None) or {}).items():
        if nid not in nodes:
            raise OverlayError(f"overlay names unknown node {nid!r}")
        _deep_merge(nodes[nid], d)
    for key in ("links", "radiative"):
        items = ov.pop(key, None) or []
        table = {frozenset((str(lk["a"]), str(lk["b"]))): lk for lk in cfg.get(key) or []}
        for lk in items:
            pair = frozenset((str(lk["a"]), str(lk["b"])))
            if pair not in table:
                raise OverlayError(f"overlay names unknown {key} entry {lk['a']}-{lk['b']}")
            target = table[pair]
            vals = {k: v for k, v in lk.items() if k not in ("a", "b")}
            if key == "radiative" and "r_w_per_k4" in vals:
                target.pop("area_m2", None)
                target.pop("eps_eff", None)
            target.update(vals)
    env = ov.pop("environment", None)
    if env:
        mounts = (env.get("mounts") or {})
        node_ids = set(nodes)
        for nid in mounts:
            if nid not in node_ids:
                raise OverlayError(f"overlay mount on unknown node {nid!r}")
        cfg["environment"] = _deep_merge(dict(cfg.get("environment") or {}), env)
    unc = ov.pop("uncertainty", None)
    if unc:
        cfg["uncertainty"] = {**dict(cfg.get("uncertainty") or {}), **dict(unc)}
    twin = ov.pop("twin", None)
    if twin:
        cfg["twin"] = {**dict(cfg.get("twin") or {}), **dict(twin)}
    for k in INFO_KEYS:
        if k in ov:
            cfg.setdefault("calibration_info", {})[k] = ov.pop(k)
    if ov:
        raise OverlayError(f"unknown overlay keys: {sorted(ov)}")
    return cfg


def load_calibrated(base_yaml: str | Path | Mapping[str, Any], calib_yaml: str | Path | Mapping[str, Any] | None,
                    *, strict: bool = False) -> dict[str, Any]:
    """Parsed base config with the calibration overlay merged in (``calib_yaml=None`` = base only).

    If the overlay records ``calibration.base_sha256`` and it differs from the base file, a warning
    is issued (``strict=True`` raises :class:`OverlayError`): the overlay was fitted on another base.
    The merged dict has a ``calibration`` entry (label, overlay hash) for provenance.
    """
    base = _read_yaml(base_yaml)
    if calib_yaml is None:
        return base
    overlay = _read_yaml(calib_yaml)
    meta = dict(overlay.get("calibration") or {})
    want = meta.get("base_sha256")
    if want and not isinstance(base_yaml, Mapping):
        have = file_sha256(base_yaml)
        if have != want:
            msg = f"calibration overlay was fitted on a different base config ({want[:12]} != {have[:12]})"
            if strict:
                raise OverlayError(msg)
            warnings.warn(msg, stacklevel=2)
    cfg = apply_overrides(base, overlay.get("overrides") or {})
    sha = file_sha256(calib_yaml) if not isinstance(calib_yaml, Mapping) else \
        hashlib.sha256(json.dumps(overlay, sort_keys=True, default=str).encode()).hexdigest()
    cfg["calibration"] = {"label": meta.get("label", ""), "overlay_sha256": sha,
                          "overlay": str(calib_yaml) if not isinstance(calib_yaml, Mapping) else ""}
    return cfg


def calibrated_network(base_yaml: str | Path, calib_yaml: str | Path | None) -> ThermalNetwork:
    """ThermalNetwork from base + overlay."""
    return ThermalNetwork.from_dict(load_calibrated(base_yaml, calib_yaml))


def calibrated_twin(base_yaml: str | Path, calib_yaml: str | Path | None, **overrides: Any) -> TwinStage:
    """TwinStage from base + overlay (``twin:`` section defaults, then ``overrides``)."""
    cfg = load_calibrated(base_yaml, calib_yaml)
    kw = dict(cfg.get("twin") or {})
    kw.update(overrides)
    return TwinStage(ThermalNetwork.from_dict(cfg), PowerModel.from_dict(cfg), **kw)


def write_merged(base_yaml: str | Path, calib_yaml: str | Path | None, out: str | Path | None = None) -> Path:
    """Write base + overlay as one plain config file (for code that takes a config path, e.g. HilGround)."""
    cfg = load_calibrated(base_yaml, calib_yaml)
    if out is None:
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", prefix="lab_rig.merged.", delete=False) as fd:
            out = Path(fd.name)
    out = Path(out)
    with open(out, "w", encoding="utf-8") as f:
        f.write("# GENERATED: base thermal config + calibration overlay (zvezda.calib.write_merged)\n")
        yaml.safe_dump(cfg, f, sort_keys=False)
    return out


def write_overlay(path: str | Path, calibration: Mapping[str, Any], overrides: Mapping[str, Any]) -> Path:
    """Write an overlay file (header comment + ``calibration`` + ``overrides``)."""
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    doc = {"calibration": _plain(calibration), "overrides": _plain(overrides)}
    with open(p, "w", encoding="utf-8") as f:
        f.write("# ZVEZDA lab-rig calibration overlay (zvezda.calib). Layer on the base with\n"
                "#   zvezda.calib.load_calibrated(base_yaml, this_file)\n"
                "# Do not edit by hand: re-run the calibration (docs/calibration.md).\n")
        yaml.safe_dump(doc, f, sort_keys=False, width=110)
    return p


def _plain(x: Any) -> Any:
    """numpy scalars/arrays -> plain YAML-safe Python."""
    import numpy as np

    if isinstance(x, Mapping):
        return {str(k): _plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_plain(v) for v in x]
    if isinstance(x, np.ndarray):
        return [_plain(v) for v in x.tolist()]
    if isinstance(x, np.generic):
        return x.item()
    return x
