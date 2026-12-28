#!/usr/bin/env python3
"""Generate the firmware supervisor config header from the FDIR + thermal YAML configs.

Usage (from the repository root)::

    python3 tools/gen_fw_config.py                                   # lab_rig -> committed header
    python3 tools/gen_fw_config.py --thermal config/thermal/spacecraft.yaml --out /tmp/x/zv_config_gen.h
    python3 tools/gen_fw_config.py --check                           # exit 1 if the header is stale

Output: ``firmware/lib/zv_supervisor/include/zv_config_gen.h`` (default). It holds only
``#define``s: node/group/source index macros, a name table, and ``ZV_CFG_INIT``, a C99
designated initializer for ``zv_config_t`` (declared in ``zv_supervisor.h``) that
``src/zv_config.c`` instantiates as ``zv_config_default``.

The header is deterministic (no timestamps): it depends only on the input file bytes,
whose SHA-256 hashes are listed in its first comment. Floats are written with ``repr``
(shortest round-trip form), so the C ``double`` values are bit-identical to the ones
the Python reference (``core/zvezda/fdir``) uses. Derived thresholds (yellow and
critical limits) are computed here with the same Python float arithmetic as
``supervisor.py``.

Load groups are sorted by name, because the Python reference iterates groups in sorted
order (``_apply_policy``, ``heating_groups``); nodes keep their YAML order.
Dependencies: Python standard library and PyYAML only.
"""
from __future__ import annotations

import argparse
import hashlib
import math
import re
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_OUT = ROOT / "firmware" / "lib" / "zv_supervisor" / "include" / "zv_config_gen.h"
DEFAULT_THERMAL = ROOT / "config" / "thermal" / "lab_rig.yaml"
DEFAULT_RULES = ROOT / "config" / "fdir" / "supervisor.yaml"
DEFAULT_MODES = ROOT / "config" / "fdir" / "modes.yaml"

MODES = ("BOOT", "NOMINAL", "DEGRADED", "SAFE", "SURVIVAL")   # order of zv_mode_t
EXT_CODES = {"PLAUS_RANGE": 2, "PLAUS_RATE": 3, "PLAUS_STUCK": 4}   # zv_cause_t values
MAX_NODES, MAX_GROUPS, MAX_SOURCES = 16, 8, 4                   # zv_supervisor.h defaults
DEFAULT_PRIMARY_SOURCE = "hw.probe.{node}"                       # CONTRACTS.md Stage 2


def _rel(path: Path) -> str:
    try:
        return path.resolve().relative_to(ROOT).as_posix()
    except ValueError:
        return path.resolve().as_posix()


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _f(x: float) -> str:
    """C double literal that round-trips to the same IEEE value."""
    x = float(x)
    if not math.isfinite(x):
        raise ValueError(f"non-finite value {x!r} cannot be a config constant")
    s = repr(x)
    return s if any(c in s for c in ".eE") else s + ".0"


def _ident(name: str) -> str:
    out = re.sub(r"[^A-Za-z0-9]", "_", name).upper()
    if not out or out[0].isdigit():
        out = "_" + out
    return out


def _cstr(s: str) -> str:
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def _arr(items: list[str]) -> str:
    return "{" + ", ".join(items) + "}"


def source_names(thermal: dict) -> list[str]:
    """Names (patterns, ``{node}`` = node id) of the thermal source slots of every node."""
    twin = thermal.get("twin") or {}
    names = [str(twin.get("primary_source", DEFAULT_PRIMARY_SOURCE))]
    names += [str(k) for k in (twin.get("source_sigma_c") or {})]
    while len(names) < MAX_SOURCES:
        names.append(f"aux{len(names)}")
    if len(names) > MAX_SOURCES:
        raise ValueError(f"{len(names)} thermal sources > ZV_MAX_SOURCES={MAX_SOURCES}")
    return names


def build(thermal_path: Path, rules_path: Path, modes_path: Path) -> str:
    """Return the header text."""
    thermal = yaml.safe_load(thermal_path.read_text(encoding="utf-8"))
    rules = yaml.safe_load(rules_path.read_text(encoding="utf-8"))
    modes = yaml.safe_load(modes_path.read_text(encoding="utf-8"))

    # --- the part SpacecraftLimits.from_yaml reads
    nodes = [n for n in thermal["nodes"] if "limit_c" in n]
    node_ids = [str(n["id"]) for n in nodes]
    red = {str(n["id"]): float(n["limit_c"]) for n in nodes}
    groups_cfg = thermal["power"]["groups"]
    groups = sorted(str(g) for g in groups_cfg)
    if len(node_ids) > MAX_NODES or len(groups) > MAX_GROUPS:
        raise ValueError(f"{len(node_ids)} nodes / {len(groups)} groups exceed "
                         f"ZV_MAX_NODES={MAX_NODES} / ZV_MAX_GROUPS={MAX_GROUPS}")
    nominal = {g: float(groups_cfg[g]["nominal_w"]) for g in groups}
    heats: dict[str, int] = {}
    for g in groups:
        mask = 0
        for n in groups_cfg[g].get("nodes") or {}:
            if str(n) in node_ids:   # unknown nodes have no limits in the reference either
                mask |= 1 << node_ids.index(str(n))
        heats[g] = mask
    sources = source_names(thermal)

    # --- supervisor.yaml (same keys and defaults as supervisor.py)
    th = rules["thermal"]
    yellow_margin = float(th["yellow_margin_c"])
    crit_margin = float(th["critical_margin_c"])
    yellow = {n: red[n] - yellow_margin for n in node_ids}
    node_crit = {str(n["id"]): float(n["critical_c"]) for n in nodes if "critical_c" in n}
    crit_over = th.get("critical_c") or {}
    critical = {
        n: node_crit[n] if n in node_crit else float(crit_over.get(n, red[n] + crit_margin))
        for n in node_ids
    }
    for n in node_ids:
        if not (yellow[n] < red[n]):
            raise ValueError(f"thermal limit for {n!r}: yellow_c ({yellow[n]}) >= red_c ({red[n]})")
        if not (critical[n] > red[n]):
            raise ValueError(f"thermal limit for {n!r}: critical_c ({critical[n]}) <= red_c ({red[n]})")
    pl = rules.get("plausibility") or {}
    lo, hi = pl.get("range_c", (-100.0, 150.0))
    pw = rules["power"]
    hb = rules["heartbeat"]
    iso = rules.get("isolation") or {}
    cmd = rules.get("commands") or {}
    safe_nodes = set(iso.get("safe_nodes", ()))
    # non-switchable groups (SpacecraftLimits.fixed_groups): protected and never capped
    fixed = {g for g in groups if groups_cfg[g].get("switchable", True) is False}
    protected = set(pw["protected_groups"]) | fixed
    heater = set(cmd.get("heater_groups", ()))
    ext_mask = 0
    for code in iso.get("codes", ()):
        if code in EXT_CODES:
            ext_mask |= 1 << EXT_CODES[code]

    def gmask(names: set[str]) -> int:
        return sum(1 << i for i, g in enumerate(groups) if g in names)

    # --- modes.yaml (LoadPolicy)
    cap_limited, cap_w = [], []
    for m in MODES:
        entry = modes[m]
        caps = entry.get("caps") or {}
        lim, vals = 0, []
        for i, g in enumerate(groups):
            v = caps.get(g, entry.get("default"))
            if v is None or g in fixed:
                vals.append("0.0")
            else:
                lim |= 1 << i
                vals.append(_f(v))
        cap_limited.append(lim)
        cap_w.append(_arr(vals))

    files = [thermal_path, rules_path, modes_path]
    L: list[str] = []
    L.append("/*")
    L.append(" * zv_config_gen.h -- GENERATED by tools/gen_fw_config.py, DO NOT EDIT.")
    L.append(" * Regenerate: python3 tools/gen_fw_config.py --thermal " + _rel(thermal_path))
    L.append(" * Sources (sha256):")
    for p in files:
        L.append(f" *   {_rel(p)}  {_sha256(p)}")
    L.append(" */")
    L.append("#ifndef ZV_CONFIG_GEN_H")
    L.append("#define ZV_CONFIG_GEN_H")
    L.append("")
    L.append(f"#define ZV_CFG_NAME {_cstr(str(thermal.get('name', '')))}")
    L.append(f"#define ZV_CFG_N_NODES   {len(node_ids)}")
    L.append(f"#define ZV_CFG_N_GROUPS  {len(groups)}")
    L.append(f"#define ZV_CFG_N_SOURCES {len(sources)}")
    L.append("")
    L.append("/* node indexes (thermal config order) */")
    for i, n in enumerate(node_ids):
        L.append(f"#define ZV_NODE_{_ident(n)} {i}")
    L.append("/* load group indexes (sorted by name, as the Python reference iterates them) */")
    for i, g in enumerate(groups):
        L.append(f"#define ZV_GROUP_{_ident(g)} {i}")
    L.append("/* thermal source slots per node; names are patterns, {node} = node id */")
    for i, s in enumerate(sources):
        L.append(f"#define ZV_SOURCE_{i} {i}  /* {s} */")
    L.append("")
    L.append("#define ZV_CFG_INIT { \\")
    ent = [
        ("name", "ZV_CFG_NAME"),
        ("n_nodes", str(len(node_ids))),
        ("n_groups", str(len(groups))),
        ("n_sources", str(len(sources))),
        ("node_names", _arr([_cstr(n) for n in node_ids])),
        ("group_names", _arr([_cstr(g) for g in groups])),
        ("source_names", _arr([_cstr(s) for s in sources])),
        ("red_c", _arr([_f(red[n]) for n in node_ids])),
        ("yellow_c", _arr([_f(yellow[n]) for n in node_ids])),
        ("critical_c", _arr([_f(critical[n]) for n in node_ids])),
        ("safe_nodes_mask", f"0x{sum(1 << i for i, n in enumerate(node_ids) if n in safe_nodes):04x}u"),
        ("nominal_w", _arr([_f(nominal[g]) for g in groups])),
        ("group_heats", _arr([f"0x{heats[g]:04x}u" for g in groups])),
        ("protected_mask", f"0x{gmask(protected):02x}u"),
        ("heater_mask", f"0x{gmask(heater):02x}u"),
        ("cap_limited", _arr([f"0x{m:02x}u" for m in cap_limited])),
        ("cap_w", _arr(cap_w)),
        ("hysteresis_c", _f(th["hysteresis_c"])),
        ("persist_s", _f(th.get("persist_s", 0.5))),
        ("range_lo_c", _f(lo)),
        ("range_hi_c", _f(hi)),
        ("max_rate_c_per_s", _f(pl.get("max_rate_c_per_s", 10.0))),
        ("stuck_s", _f(pl.get("stuck_s", 30.0))),
        ("stuck_eps_c", _f(pl.get("stuck_eps_c", 0.0))),
        ("stuck_min_samples", f"{int(pl.get('stuck_min_samples', 10))}u"),
        ("power_margin_w", _f(pw["margin_w"])),
        ("power_persist_s", _f(pw["persist_s"])),
        ("hb_timeout_s", _f(hb["timeout_s"])),
        ("hb_require_from_boot", "1" if hb["require_from_boot"] else "0"),
        ("self_test_auto", "1" if rules["self_test"]["auto"] else "0"),
        ("accept_external_l0", "1" if iso.get("accept_external_l0", True) else "0"),
        ("external_cause_mask", f"0x{ext_mask:02x}u"),
        ("cmd_max_load_w", _f(cmd.get("max_load_w", 10.0))),
        ("cmd_hazard_factor", _f(cmd.get("hazard_load_factor", 1.5))),
        ("fixed_mask", f"0x{gmask(fixed):02x}u"),
    ]
    for i, (k, v) in enumerate(ent):
        L.append(f"  .{k} = {v}{',' if i < len(ent) - 1 else ''} \\")
    L.append("}")
    L.append("")
    L.append("#endif /* ZV_CONFIG_GEN_H */")
    return "\n".join(L) + "\n"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--thermal", type=Path, default=DEFAULT_THERMAL, help="thermal config (lab_rig/spacecraft)")
    ap.add_argument("--rules", type=Path, default=DEFAULT_RULES, help="supervisor.yaml")
    ap.add_argument("--modes", type=Path, default=DEFAULT_MODES, help="modes.yaml")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT, help="output header")
    ap.add_argument("--check", action="store_true", help="do not write; exit 1 if --out is stale")
    a = ap.parse_args(argv)
    text = build(a.thermal, a.rules, a.modes)
    if a.check:
        cur = a.out.read_text(encoding="utf-8") if a.out.exists() else ""
        if cur != text:
            print(f"{_rel(a.out)} is stale: run tools/gen_fw_config.py", file=sys.stderr)
            return 1
        return 0
    a.out.parent.mkdir(parents=True, exist_ok=True)
    if not a.out.exists() or a.out.read_text(encoding="utf-8") != text:
        a.out.write_text(text, encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
