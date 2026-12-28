#!/usr/bin/env python3
"""Generate synchronized FPGA supervisor config and code tables from YAML configs.

Usage (from the repository root)::

    python3 tools/gen_fpga_config.py            # write all 4 generated files
    python3 tools/gen_fpga_config.py --check    # exit 1 if any output is missing or stale

Outputs (defaults):
    - ``fpga/rtl/zv_sup_cfg.vh``     pure Verilog-2005 ``localparam`` config header
    - ``fpga/rtl/zv_codes.vh``       pure Verilog-2005 ``localparam`` code table header
    - ``fpga/golden/codes.py``       pure-integer Python code tables for golden models
    - ``core/zvezda/fpga/codes.py``  identical Python code tables for the ground decoder

All outputs are deterministic (no timestamps). ``zv_sup_cfg.vh`` lists the SHA-256 hashes
of its three YAML inputs, matching ``tools/gen_fw_config.py``. Load groups are sorted
alphabetically and thermal nodes keep their YAML order, matching ``tools/gen_fw_config.py``
and ``core/zvezda/fdir/supervisor.py``.

Both ``.vh`` files intentionally omit include guards because Verilog-2005 ``localparam``
declarations live inside module scope and may be `` `include ``d in multiple modules within
one compilation unit.

Dependencies: Python standard library and PyYAML only.
"""
from __future__ import annotations

import argparse
import hashlib
import math
import re
import sys
from pathlib import Path
from typing import Any

import yaml

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_THERMAL = ROOT / "config" / "thermal" / "lab_rig.yaml"
DEFAULT_RULES = ROOT / "config" / "fdir" / "supervisor.yaml"
DEFAULT_MODES = ROOT / "config" / "fdir" / "modes.yaml"
DEFAULT_SUP_OUT = ROOT / "fpga" / "rtl" / "zv_sup_cfg.vh"
DEFAULT_CODES_VH_OUT = ROOT / "fpga" / "rtl" / "zv_codes.vh"
DEFAULT_GOLDEN_CODES_OUT = ROOT / "fpga" / "golden" / "codes.py"
DEFAULT_CORE_CODES_OUT = ROOT / "core" / "zvezda" / "fpga" / "codes.py"

TEMP_SCALE = 128  # 1/128 degC per LSB (signed 16-bit)
PWR_UNLIMITED_MW = 0xFFFF
MODE_PROTO_OFFSET = 1  # proto/zvezda.proto Mode has MODE_UNSPECIFIED = 0

# --------------------------------------------------------------------------- canonical codes
# Shared contract: fpga/CONTRACTS.md. Keep order aligned with zvezda.fdir.modes.
MODES: tuple[tuple[str, int], ...] = (
    ("BOOT", 0),
    ("NOMINAL", 1),
    ("DEGRADED", 2),
    ("SAFE", 3),
    ("SURVIVAL", 4),
)

TM_APIDS: tuple[tuple[str, int], ...] = (
    ("THERMAL", 0x210),
    ("POWER", 0x211),
    ("EVENT", 0x220),
    ("MODE", 0x221),
    ("HK", 0x230),
    ("TC_ACK", 0x240),
    ("ECHO", 0x260),
    ("CUSUM", 0x261),
    ("PROBE", 0x270),
)

# 0x287 is left unallocated/reserved for potential future Phase 3 extensions.
TC_APIDS: tuple[tuple[str, int], ...] = (
    ("SET_LOAD", 0x280),
    ("HEARTBEAT", 0x281),
    ("MODE_RECOVER", 0x282),
    ("INJECT_SAMPLE", 0x283),
    ("FAULT_INJECT", 0x284),
    ("PROBE_ARM", 0x285),
    ("SET_INJECT_MODE", 0x286),
)

SEVERITIES: tuple[tuple[str, int], ...] = (
    ("INFO", 0),
    ("YELLOW", 1),
    ("RED", 2),
)

TC_ACK_STATUSES: tuple[tuple[str, int], ...] = (
    ("ACCEPTED", 0),
    ("COMPLETED", 1),
    ("REJECTED", 2),
)

# (code_name, u16_value, zvezda_event_code, note)
# Exact event code strings in core/zvezda/fdir/supervisor.py:
#   FDIR_LIMIT_YELLOW, FDIR_LIMIT_RED (used for both red and critical), FDIR_OVERCURRENT,
#   FDIR_LOAD_SHED, FDIR_HOST_LOST, FDIR_ISOLATE (also used when a node goes blind),
#   FDIR_CMD_BLOCKED, PLAUS_RANGE, PLAUS_RATE, PLAUS_STUCK.
# firmware/lib/zv_supervisor/src/zv_supervisor.c adds: FDIR_SELF_TEST, FDIR_RECOVER.
# core/zvezda/anomaly adds: PLAUS_SEQ_GAP, ANOM_CUSUM, ANOM_EWMA.
EVENTS: tuple[tuple[str, int, str, str], ...] = (
    ("NONE", 0x0000, "", "reserved / no event"),
    ("FDIR_LIMIT_YELLOW", 0x0101, "FDIR_LIMIT_YELLOW", "supervisor.py yellow threshold"),
    ("FDIR_LIMIT_RED", 0x0102, "FDIR_LIMIT_RED", "supervisor.py red threshold"),
    ("FDIR_LIMIT_CRITICAL", 0x0103, "FDIR_LIMIT_RED", "supervisor.py critical (SEV_RED/CRITICAL)"),
    ("FDIR_OVERCURRENT", 0x0104, "FDIR_OVERCURRENT", "supervisor.py power overcurrent"),
    ("FDIR_LOAD_SHED", 0x0105, "FDIR_LOAD_SHED", "supervisor.py load shed"),
    ("FDIR_HOST_LOST", 0x0106, "FDIR_HOST_LOST", "supervisor.py host heartbeat timeout"),
    ("FDIR_ISOLATE", 0x0107, "FDIR_ISOLATE", "supervisor.py source/channel isolation"),
    ("FDIR_CMD_BLOCKED", 0x0108, "FDIR_CMD_BLOCKED", "supervisor.py load command blocked/clamped"),
    ("FDIR_SELF_TEST_PASS", 0x0109, "FDIR_SELF_TEST", "BOOT self-test passed (zv_supervisor.c)"),
    ("FDIR_SELF_TEST_FAIL", 0x010A, "FDIR_SELF_TEST", "BOOT self-test failed (zv_supervisor.c)"),
    ("FDIR_SENSOR_BLIND", 0x010B, "FDIR_ISOLATE", "no trusted source left (supervisor.py)"),
    ("FDIR_MODE_SAFE", 0x010C, "FDIR_MODE_SAFE", "FPGA mode transition to SAFE"),
    ("FDIR_MODE_SURVIVAL", 0x010D, "FDIR_MODE_SURVIVAL", "FPGA mode transition to SURVIVAL"),
    ("FDIR_RECOVER", 0x010E, "FDIR_RECOVER", "MODE_RECOVER accepted (zv_supervisor.c)"),
    ("PLAUS_RANGE", 0x0201, "PLAUS_RANGE", "L0 out-of-range reading"),
    ("PLAUS_RATE", 0x0202, "PLAUS_RATE", "L0 excessive dT/dt reading"),
    ("PLAUS_STUCK", 0x0203, "PLAUS_STUCK", "L0 stuck/frozen reading"),
    ("PLAUS_SEQ_GAP", 0x0204, "PLAUS_SEQ_GAP", "L0 missing sample sequence gap"),
    ("ANOM_CUSUM", 0x0301, "ANOM_CUSUM", "CUSUM residual alarm"),
    ("ANOM_EWMA", 0x0302, "ANOM_EWMA", "EWMA residual alarm"),
    ("SEU_TMR_MISMATCH", 0x0401, "SEU_TMR_MISMATCH", "FPGA TMR voter disagreement"),
    ("SEU_DUP_MISMATCH", 0x0402, "SEU_DUP_MISMATCH", "FPGA duplicate-compare disagreement"),
)

# 0x221 MODE payload reason_code (u16; values kept <= 0xFF for convenience).
MODE_REASONS: tuple[tuple[str, int], ...] = (
    ("NONE", 0),
    ("SELF_TEST_OK", 1),
    ("SELF_TEST_FAIL", 2),
    ("LIMIT_RED", 3),
    ("LIMIT_CRITICAL", 4),
    ("OVERCURRENT", 5),
    ("HOST_LOST", 6),
    ("SENSOR_ISOLATED", 7),
    ("SAFE_NODE_BLIND", 8),
    ("RECOVER", 9),
)

# 0x240 TC_ACK payload reason (u8).
TC_REASONS: tuple[tuple[str, int], ...] = (
    ("OK", 0),
    ("UNKNOWN_APID", 1),
    ("BAD_LEN", 2),
    ("BAD_GROUP", 3),
    ("BAD_NODE", 4),
    ("BAD_TARGET", 5),
    ("MODE_FORBIDDEN", 6),
    ("RECOVER_ILLEGAL", 7),
    ("RECOVER_BREACH", 8),
    ("RECOVER_BOOT", 9),
    ("LOAD_FAULTED", 10),
    ("LOAD_HOT", 11),
    ("LOAD_BLIND", 12),
    ("LOAD_MAX", 13),
    ("LOAD_HEATER_UNAUTH", 14),
    ("LOAD_HAZARD_UNAUTH", 15),
    ("LOAD_CAPPED", 16),
    ("DISABLED", 17),
)

# Payload flag bits (u8). THERMAL/ECHO/CUSUM match rtl/plausibility.v, echo_timer.v, cusum_detector.v.
THERMAL_FLAGS: tuple[tuple[str, int], ...] = (
    ("VALID", 0x01),
    ("RANGE_FAIL", 0x02),
    ("RATE_FAIL", 0x04),
    ("STUCK", 0x08),
)

POWER_FLAGS: tuple[tuple[str, int], ...] = (
    ("VALID", 0x01),
    ("OVERCURRENT", 0x02),
    ("FAULTED", 0x04),
    ("SHED", 0x08),
    ("PROTECTED", 0x10),
)

HK_FLAGS: tuple[tuple[str, int], ...] = (
    ("HOST_LOST", 0x01),
    ("INJECT_MODE", 0x02),
    ("HEATER_GATE", 0x04),
    ("SELF_TEST_OK", 0x08),
    ("FAULT_INJ_EN", 0x10),
    ("THERM_LATCH", 0x20),
    ("SENSOR_BLIND", 0x40),
)

ECHO_FLAGS: tuple[tuple[str, int], ...] = (
    ("VALID", 0x01),
    ("NO_ECHO", 0x02),
    ("TOO_LONG", 0x04),
    ("STUCK_HIGH", 0x08),
)

CUSUM_FLAGS: tuple[tuple[str, int], ...] = (
    ("ALARM_POS", 0x01),
    ("ALARM_NEG", 0x02),
)

INJECT_KINDS: tuple[tuple[str, int], ...] = (
    ("THERMAL", 0),
    ("POWER", 1),
    ("RESIDUAL", 2),
)

FAULT_TARGETS: tuple[tuple[str, int], ...] = (
    ("TMR_A", 0),
    ("TMR_B", 1),
    ("TMR_C", 2),
    ("DUP_B", 3),
)


# --------------------------------------------------------------------------- helpers
def _rel(path: Path) -> str:
    try:
        return path.resolve().relative_to(ROOT).as_posix()
    except ValueError:
        return path.resolve().as_posix()


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _ident(name: str) -> str:
    out = re.sub(r"[^A-Za-z0-9]", "_", name).upper()
    if not out or out[0].isdigit():
        out = "_" + out
    return out


def _temp_q7(temp_c: float, label: str) -> int:
    x = float(temp_c)
    if not math.isfinite(x):
        raise ValueError(f"non-finite temperature for {label}: {temp_c!r}")
    v = round(x * TEMP_SCALE)
    if not -32768 <= v <= 32767:
        raise ValueError(f"temperature {x} C ({v}) for {label} exceeds int16 Q7 range")
    return v


def _v_s16(v: int) -> str:
    if v == -32768:
        return "16'sh8000"
    return f"16'sd{v}" if v >= 0 else f"-16'sd{-v}"


def _watts_mw(watts: float, label: str) -> int:
    x = float(watts)
    if not math.isfinite(x):
        raise ValueError(f"non-finite power for {label}: {watts!r}")
    v = round(x * 1000.0)
    if not 0 <= v <= 0xFFFF:
        raise ValueError(f"power {x} W ({v} mW) for {label} exceeds uint16 range")
    return v


def _sec_ms(sec: float, label: str) -> int:
    x = float(sec)
    if not math.isfinite(x):
        raise ValueError(f"non-finite duration for {label}: {sec!r}")
    v = round(x * 1000.0)
    if not 0 <= v <= 0xFFFFFFFF:
        raise ValueError(f"duration {x} s ({v} ms) for {label} exceeds uint32 range")
    return v


def _hex_mask(value: int, width: int) -> str:
    digits = (width + 3) // 4
    return f"{width}'h{value:0{digits}X}"


def _pack_names(names_lsb_first: list[str]) -> str:
    return "{" + ", ".join(reversed(names_lsb_first)) + "}"


# --------------------------------------------------------------------------- builders
def build_sup_cfg_vh(thermal_path: Path, rules_path: Path, modes_path: Path) -> str:
    """Return the Verilog-2005 supervisor configuration header text."""
    thermal: dict[str, Any] = yaml.safe_load(thermal_path.read_text(encoding="utf-8"))
    rules: dict[str, Any] = yaml.safe_load(rules_path.read_text(encoding="utf-8"))
    modes_cfg: dict[str, Any] = yaml.safe_load(modes_path.read_text(encoding="utf-8"))

    nodes = [n for n in thermal["nodes"] if "limit_c" in n]
    node_ids = [str(n["id"]) for n in nodes]
    red_c = {str(n["id"]): float(n["limit_c"]) for n in nodes}

    groups_cfg = thermal["power"]["groups"]
    groups = sorted(str(g) for g in groups_cfg)
    if not nodes or not groups:
        raise ValueError("thermal config must define at least one limited node and one power group")
    if len(node_ids) > 255 or len(groups) > 255:
        raise ValueError("node/group count exceeds u8 index range")

    th = rules["thermal"]
    yellow_margin_c = float(th["yellow_margin_c"])
    crit_margin_c = float(th["critical_margin_c"])
    crit_over = th.get("critical_c") or {}
    yellow_c = {n: red_c[n] - yellow_margin_c for n in node_ids}
    critical_c = {n: float(crit_over.get(n, red_c[n] + crit_margin_c)) for n in node_ids}

    pl = rules.get("plausibility") or {}
    range_lo_c, range_hi_c = pl.get("range_c", (-100.0, 150.0))
    max_rate_c_per_s = float(pl.get("max_rate_c_per_s", 10.0))
    stuck_s = float(pl.get("stuck_s", 30.0))
    stuck_min_samples = int(pl.get("stuck_min_samples", 10))
    stuck_eps_c = float(pl.get("stuck_eps_c", 0.0))
    stuck_n_1hz = max(round(stuck_s), stuck_min_samples)
    if not 0 <= stuck_n_1hz <= 0xFFFF:
        raise ValueError(f"ZV_STUCK_N ({stuck_n_1hz}) exceeds uint16 range")
    if not 0 <= stuck_min_samples <= 0xFFFF:
        raise ValueError(f"stuck_min_samples ({stuck_min_samples}) exceeds uint16 range")

    pw = rules["power"]
    hb = rules["heartbeat"]
    iso = rules.get("isolation") or {}
    cmd = rules.get("commands") or {}

    safe_nodes = {str(n) for n in (iso.get("safe_nodes") or ())}
    fixed_groups = {g for g in groups if groups_cfg[g].get("switchable", True) is False}
    switchable_groups = set(groups) - fixed_groups
    protected_groups = {str(g) for g in pw["protected_groups"]} | fixed_groups
    heater_groups = {str(g) for g in (cmd.get("heater_groups") or ())}

    heats_mask: dict[str, int] = {}
    heater_nodes: set[str] = set()
    for g in groups:
        mask = 0
        for n in groups_cfg[g].get("nodes") or {}:
            ns = str(n)
            if ns in node_ids:
                mask |= 1 << node_ids.index(ns)
                if g in heater_groups:
                    heater_nodes.add(ns)
        heats_mask[g] = mask

    n_nodes = len(node_ids)
    n_groups = len(groups)
    safe_node_mask = sum(1 << i for i, n in enumerate(node_ids) if n in safe_nodes)
    heater_node_mask = sum(1 << i for i, n in enumerate(node_ids) if n in heater_nodes)

    def gmask(names: set[str]) -> int:
        return sum(1 << i for i, g in enumerate(groups) if g in names)

    nominal_mw = {g: _watts_mw(groups_cfg[g]["nominal_w"], f"nominal[{g}]") for g in groups}
    hazard_factor = float(cmd.get("hazard_load_factor", 1.5))
    hazard_factor_q8 = round(hazard_factor * 256.0)
    if not 0 <= hazard_factor_q8 <= 0xFFFF:
        raise ValueError(f"hazard_load_factor ({hazard_factor}) exceeds uint16 Q8 range")
    max_mw = {
        g: _watts_mw(float(groups_cfg[g]["nominal_w"]) * hazard_factor, f"max_unauth[{g}]")
        for g in groups
    }

    cap_limited: dict[str, int] = {}
    cap_mw: dict[str, dict[str, int]] = {}
    cap_notes: dict[tuple[str, str], str] = {}
    for m_name, _ in MODES:
        entry = modes_cfg[m_name]
        caps = entry.get("caps") or {}
        default_cap = entry.get("default")
        lim = 0
        vals: dict[str, int] = {}
        for i, g in enumerate(groups):
            raw = caps.get(g, default_cap)
            if raw is None:
                vals[g] = PWR_UNLIMITED_MW
            elif g in fixed_groups:
                vals[g] = PWR_UNLIMITED_MW
                cap_notes[(m_name, g)] = (
                    f"modes.yaml {raw} W overridden: {g} has switchable: false in thermal YAML"
                )
            else:
                lim |= 1 << i
                vals[g] = _watts_mw(raw, f"cap[{m_name},{g}]")
        cap_limited[m_name] = lim
        cap_mw[m_name] = vals

    # Detect critical_c overrides at or below red_c (e.g. lab_rig battery: 55 C < 60 C).
    crit_warnings = [
        (n, critical_c[n], red_c[n])
        for n in node_ids
        if critical_c[n] <= red_c[n]
    ]

    L: list[str] = []
    L.append("// zv_sup_cfg.vh -- GENERATED by tools/gen_fpga_config.py, DO NOT EDIT.")
    L.append("// Regenerate: python3 tools/gen_fpga_config.py")
    L.append(f"// Config: {thermal.get('name', '')}")
    L.append("// Pure Verilog-2005 localparams: `include inside a module body (no include guard).")
    L.append("// Sources (sha256):")
    for p in (thermal_path, rules_path, modes_path):
        L.append(f"//   {_rel(p)}  {_sha256(p)}")
    if crit_warnings:
        L.append("//")
        L.append("// NOTE (Phase 5 reconciliation):")
        for n, c_val, r_val in crit_warnings:
            c_q7 = _temp_q7(c_val, f"critical[{n}]")
            r_q7 = _temp_q7(r_val, f"red[{n}]")
            L.append(
                f"//   '{n}' critical_c ({c_val:g} C = {c_q7} Q7) <= red limit_c "
                f"({r_val:g} C = {r_q7} Q7) in YAML."
            )
        L.append("//   Values are emitted faithfully from YAML to match tools/gen_fw_config.py")
        L.append("//   and core/zvezda/fdir/supervisor.py.")
    L.append("")
    L.append("/* verilator lint_off UNUSEDPARAM */")

    L.append("// ---------------------------------------------------------------- counts & indices")
    L.append(f"localparam integer ZV_N_NODES    = {n_nodes};")
    L.append(f"localparam integer ZV_N_GROUPS   = {n_groups};")
    L.append(f"localparam integer ZV_TEMP_SCALE = {TEMP_SCALE};  // 1/128 degC per LSB (signed Q7)")
    L.append("")
    L.append("// Thermal node indices (thermal YAML order)")
    for i, n in enumerate(node_ids):
        L.append(f"localparam [7:0] ZV_NODE_IDX_{_ident(n)} = 8'd{i};")
    L.append("")
    L.append("// Load group indices (sorted alphabetically, matching gen_fw_config.py / supervisor.py)")
    for i, g in enumerate(groups):
        L.append(f"localparam [7:0] ZV_GROUP_IDX_{_ident(g)} = 8'd{i};")
    L.append("")

    L.append("// ---------------------------------------------------------------- node/group bitmasks")
    L.append(
        f"localparam [{n_nodes - 1}:0] ZV_SAFE_NODE_MASK   = {_hex_mask(safe_node_mask, n_nodes)};"
        f"  // isolation.safe_nodes: {', '.join(n for n in node_ids if n in safe_nodes) or '(none)'}"
    )
    L.append(
        f"localparam [{n_nodes - 1}:0] ZV_HEATER_NODE_MASK = {_hex_mask(heater_node_mask, n_nodes)};"
        f"  // heated by heater_groups ({', '.join(n for n in node_ids if n in heater_nodes) or '(none)'});"
    )
    L.append(
        "//   NOTE: heater-protected nodes (e.g. panel_pz) are NOT in ZV_SAFE_NODE_MASK: if blind,"
    )
    L.append(
        "//   supervisor.py sheds heater_1 and enters DEGRADED (not SAFE). A red breach on ANY"
    )
    L.append("//   valid node still trips SAFE and gates the heater off (CONTRACTS.md F1).")
    L.append(
        f"localparam [{n_groups - 1}:0] ZV_HEATER_GROUP_MASK     = "
        f"{_hex_mask(gmask(heater_groups), n_groups)};"
        f"  // {', '.join(g for g in groups if g in heater_groups) or '(none)'}"
    )
    L.append(
        f"localparam [{n_groups - 1}:0] ZV_SWITCHABLE_GROUP_MASK = "
        f"{_hex_mask(gmask(switchable_groups), n_groups)};"
        f"  // {', '.join(g for g in groups if g in switchable_groups) or '(none)'}"
    )
    L.append(
        f"localparam [{n_groups - 1}:0] ZV_FIXED_GROUP_MASK      = "
        f"{_hex_mask(gmask(fixed_groups), n_groups)};"
        f"  // switchable: false ({', '.join(g for g in groups if g in fixed_groups) or '(none)'})"
    )
    L.append(
        f"localparam [{n_groups - 1}:0] ZV_PROTECTED_GROUP_MASK  = "
        f"{_hex_mask(gmask(protected_groups), n_groups)};"
        f"  // protected_groups | fixed ({', '.join(g for g in groups if g in protected_groups) or '(none)'})"
    )
    L.append("")
    L.append("// Nodes heated by each load group")
    heats_syms: list[str] = []
    for g in groups:
        sym = f"ZV_GROUP_HEATS_NODE_MASK_{_ident(g)}"
        heats_syms.append(sym)
        heated_names = [node_ids[i] for i in range(n_nodes) if (heats_mask[g] >> i) & 1]
        L.append(
            f"localparam [{n_nodes - 1}:0] {sym} = {_hex_mask(heats_mask[g], n_nodes)};"
            f"  // {', '.join(heated_names) or '(none)'}"
        )
    L.append(
        f"localparam [{n_groups * n_nodes - 1}:0] ZV_GROUP_HEATS_NODE_VEC = {_pack_names(heats_syms)};"
        f"  // group g at [g*{n_nodes} +: {n_nodes}]"
    )
    L.append("")

    L.append(
        "// ---------------------------------------------------------------- thermal limits (int16, 1/128 degC)"
    )
    red_syms: list[str] = []
    yel_syms: list[str] = []
    crt_syms: list[str] = []
    for n in node_ids:
        nid = _ident(n)
        rq = _temp_q7(red_c[n], f"red[{n}]")
        yq = _temp_q7(yellow_c[n], f"yellow[{n}]")
        cq = _temp_q7(critical_c[n], f"critical[{n}]")
        red_syms.append(f"ZV_NODE_{nid}_RED_Q7")
        yel_syms.append(f"ZV_NODE_{nid}_YELLOW_Q7")
        crt_syms.append(f"ZV_NODE_{nid}_CRIT_Q7")
        note = "  // WARNING: <= red" if cq <= rq else ""
        L.append(
            f"localparam signed [15:0] ZV_NODE_{nid}_RED_Q7    = {_v_s16(rq)};  // {red_c[n]:g} C"
        )
        L.append(
            f"localparam signed [15:0] ZV_NODE_{nid}_YELLOW_Q7 = {_v_s16(yq)};  // {yellow_c[n]:g} C"
        )
        L.append(
            f"localparam signed [15:0] ZV_NODE_{nid}_CRIT_Q7   = {_v_s16(cq)};  // {critical_c[n]:g} C{note}"
        )
    L.append("")
    L.append("// Packed thermal vectors (node i at [16*i +: 16], cast $signed(...) when comparing)")
    L.append(
        f"localparam [{16 * n_nodes - 1}:0] ZV_NODE_RED_Q7_VEC    = {_pack_names(red_syms)};"
    )
    L.append(
        f"localparam [{16 * n_nodes - 1}:0] ZV_NODE_YELLOW_Q7_VEC = {_pack_names(yel_syms)};"
    )
    L.append(
        f"localparam [{16 * n_nodes - 1}:0] ZV_NODE_CRIT_Q7_VEC   = {_pack_names(crt_syms)};"
    )
    L.append("")
    hyst_q7 = _temp_q7(th["hysteresis_c"], "hysteresis_c")
    ym_q7 = _temp_q7(yellow_margin_c, "yellow_margin_c")
    cm_q7 = _temp_q7(crit_margin_c, "critical_margin_c")
    lo_q7 = _temp_q7(range_lo_c, "range_lo_c")
    hi_q7 = _temp_q7(range_hi_c, "range_hi_c")
    md_q7 = _temp_q7(max_rate_c_per_s, "max_delta_1hz")
    seps_q7 = _temp_q7(stuck_eps_c, "stuck_eps_c")
    L.append("// Shared thermal and plausibility thresholds (signed 16-bit, 1/128 degC)")
    L.append(
        f"localparam signed [15:0] ZV_THERM_HYST_Q7          = {_v_s16(hyst_q7)};"
        f"  // {float(th['hysteresis_c']):g} C"
    )
    L.append(
        f"localparam signed [15:0] ZV_THERM_YELLOW_MARGIN_Q7 = {_v_s16(ym_q7)};"
        f"  // {yellow_margin_c:g} C"
    )
    L.append(f"localparam signed [15:0] ZV_THERM_CRIT_MARGIN_Q7   = {_v_s16(cm_q7)};  // {crit_margin_c:g} C")
    L.append(
        f"localparam signed [15:0] ZV_PLAUS_RANGE_LO_Q7      = {_v_s16(lo_q7)};"
        f"  // {float(range_lo_c):g} C"
    )
    L.append(
        f"localparam signed [15:0] ZV_PLAUS_RANGE_HI_Q7      = {_v_s16(hi_q7)};"
        f"  // {float(range_hi_c):g} C"
    )
    L.append(
        f"localparam signed [15:0] ZV_PLAUS_MAX_DELTA_1HZ_Q7 = {_v_s16(md_q7)};"
        f"  // {max_rate_c_per_s:g} C/s at 1 Hz (plausibility.v MAX_DELTA is [16:0])"
    )
    L.append(f"localparam signed [15:0] ZV_PLAUS_STUCK_EPS_Q7     = {_v_s16(seps_q7)};  // {stuck_eps_c:g} C")
    L.append("")

    L.append(
        "// ---------------------------------------------------------------- power limits & mode caps"
        " (uint16, mW)"
    )
    cmd_max_mw = _watts_mw(cmd.get("max_load_w", 10.0), "commands.max_load_w")
    pwr_margin_mw = _watts_mw(pw["margin_w"], "power.margin_w")
    L.append(
        f"localparam [15:0] ZV_PWR_UNLIMITED_MW   = 16'd{PWR_UNLIMITED_MW};"
        "  // sentinel when cap_limited bit = 0"
    )
    L.append(
        f"localparam [15:0] ZV_PWR_MARGIN_MW      = 16'd{pwr_margin_mw};  // {float(pw['margin_w']):g} W"
    )
    L.append(
        f"localparam [15:0] ZV_PWR_CMD_MAX_MW     = 16'd{cmd_max_mw};"
        f"  // {float(cmd.get('max_load_w', 10.0)):g} W"
    )
    L.append(
        f"localparam [15:0] ZV_CMD_HAZARD_FACTOR_Q8 = 16'd{hazard_factor_q8};  // {hazard_factor:g} * 256"
    )
    L.append("")
    nom_syms: list[str] = []
    max_syms: list[str] = []
    for g in groups:
        gid = _ident(g)
        nsym = f"ZV_GROUP_NOMINAL_MW_{gid}"
        msym = f"ZV_GROUP_MAX_MW_{gid}"
        nom_syms.append(nsym)
        max_syms.append(msym)
        L.append(
            f"localparam [15:0] {nsym} = 16'd{nominal_mw[g]};  // {float(groups_cfg[g]['nominal_w']):g} W"
        )
        L.append(
            f"localparam [15:0] {msym} = 16'd{max_mw[g]};"
            f"  // unauth hazard threshold = nominal * {hazard_factor:g}"
        )
    L.append(f"localparam [{16 * n_groups - 1}:0] ZV_GROUP_NOMINAL_MW_VEC = {_pack_names(nom_syms)};")
    L.append(f"localparam [{16 * n_groups - 1}:0] ZV_GROUP_MAX_MW_VEC     = {_pack_names(max_syms)};")
    L.append("")
    L.append("// Per-mode load caps (mW); check ZV_MODE_<M>_CAP_LIMITED_MASK bit g before clamping.")
    for m_name, _ in MODES:
        L.append(
            f"localparam [{n_groups - 1}:0] ZV_MODE_{m_name}_CAP_LIMITED_MASK = "
            f"{_hex_mask(cap_limited[m_name], n_groups)};"
        )
        cap_syms: list[str] = []
        for g in groups:
            sym = f"ZV_GROUP_CAP_{m_name}_MW_{_ident(g)}"
            cap_syms.append(sym)
            note = cap_notes.get((m_name, g))
            extra = f"  // {note}" if note else ""
            if not extra and cap_mw[m_name][g] == PWR_UNLIMITED_MW:
                extra = "  // unrestricted"
            L.append(f"localparam [15:0] {sym} = 16'd{cap_mw[m_name][g]};{extra}")
        L.append(
            f"localparam [{16 * n_groups - 1}:0] ZV_GROUP_CAP_{m_name}_MW_VEC = {_pack_names(cap_syms)};"
        )
    L.append("")

    L.append(
        "// ---------------------------------------------------------------- timing & policy (ms / counts)"
    )
    therm_persist_ms = _sec_ms(th.get("persist_s", 0.5), "thermal.persist_s")
    pwr_persist_ms = _sec_ms(pw["persist_s"], "power.persist_s")
    hb_timeout_ms = _sec_ms(hb["timeout_s"], "heartbeat.timeout_s")
    stuck_ms = _sec_ms(stuck_s, "plausibility.stuck_s")
    L.append(
        f"localparam [31:0] ZV_THERM_PERSIST_MS        = 32'd{therm_persist_ms};"
        f"  // {float(th.get('persist_s', 0.5)):g} s"
    )
    L.append(
        f"localparam [31:0] ZV_PWR_PERSIST_MS          = 32'd{pwr_persist_ms};"
        f"  // {float(pw['persist_s']):g} s"
    )
    L.append(
        f"localparam [31:0] ZV_HEARTBEAT_TIMEOUT_MS    = 32'd{hb_timeout_ms};"
        f"  // {float(hb['timeout_s']):g} s"
    )
    L.append(f"localparam [31:0] ZV_PLAUS_STUCK_MS          = 32'd{stuck_ms};  // {stuck_s:g} s")
    L.append(f"localparam [15:0] ZV_PLAUS_STUCK_MIN_SAMPLES = 16'd{stuck_min_samples};")
    L.append(
        f"localparam [15:0] ZV_STUCK_N                 = 16'd{stuck_n_1hz};"
        "  // at 1 Hz: max(round(stuck_s), stuck_min_samples)"
    )
    L.append(f"localparam [0:0]  ZV_HB_REQUIRE_FROM_BOOT    = 1'b{1 if hb['require_from_boot'] else 0};")
    L.append(f"localparam [0:0]  ZV_SELF_TEST_AUTO          = 1'b{1 if rules['self_test']['auto'] else 0};")
    accept_ext = 1 if iso.get("accept_external_l0", True) else 0
    L.append(f"localparam [0:0]  ZV_ACCEPT_EXTERNAL_L0      = 1'b{accept_ext};")
    L.append("/* verilator lint_on UNUSEDPARAM */")
    return "\n".join(L) + "\n"


def build_codes_vh() -> str:
    """Return the Verilog-2005 synchronized code table header text."""
    L: list[str] = []
    L.append("// zv_codes.vh -- GENERATED by tools/gen_fpga_config.py, DO NOT EDIT.")
    L.append("// Regenerate: python3 tools/gen_fpga_config.py")
    L.append("// Pure Verilog-2005 localparams: `include inside a module body (no include guard).")
    L.append("// Synchronized with fpga/golden/codes.py and core/zvezda/fpga/codes.py.")
    L.append("")
    L.append("/* verilator lint_off UNUSEDPARAM */")

    L.append("// Mode codes (u8). NOTE: proto/zvezda.proto Mode adds MODE_UNSPECIFIED=0 (+1 offset).")
    L.append(f"localparam [7:0] ZV_MODE_PROTO_OFFSET = 8'd{MODE_PROTO_OFFSET};")
    for name, val in MODES:
        L.append(f"localparam [7:0] ZV_MODE_{name:<8} = 8'd{val};  // proto Mode = {val + MODE_PROTO_OFFSET}")
    L.append("")

    L.append("// CCSDS APID ranges (u11)")
    L.append("localparam [10:0] ZV_APID_TM_MIN = 11'h200;")
    L.append("localparam [10:0] ZV_APID_TM_MAX = 11'h27F;")
    L.append("localparam [10:0] ZV_APID_TC_MIN = 11'h280;")
    L.append("localparam [10:0] ZV_APID_TC_MAX = 11'h2FF;")
    L.append("")
    L.append("// TM APIDs (FPGA -> host, fpga/CONTRACTS.md)")
    for name, val in TM_APIDS:
        L.append(f"localparam [10:0] ZV_APID_TM_{name:<7} = 11'h{val:03X};")
    L.append("")
    L.append("// TC APIDs (host -> FPGA, fpga/CONTRACTS.md; 0x287 reserved)")
    for name, val in TC_APIDS:
        L.append(f"localparam [10:0] ZV_APID_TC_{name:<15} = 11'h{val:03X};")
    L.append("")

    L.append("// Event severity codes (0x220 EVENT, u8)")
    for name, val in SEVERITIES:
        L.append(f"localparam [7:0] ZV_SEV_{name:<6} = 8'd{val};")
    L.append("")

    L.append("// TC_ACK status codes (0x240 TC_ACK, u8)")
    for name, val in TC_ACK_STATUSES:
        L.append(f"localparam [7:0] ZV_TC_ACK_{name:<9} = 8'd{val};")
    L.append("")

    L.append("// Event codes (0x220 EVENT, u16)")
    for name, val, zv_name, note in EVENTS:
        zinfo = f" -> {zv_name}" if zv_name and zv_name != name else ""
        L.append(f"localparam [15:0] ZV_EV_{name:<19} = 16'h{val:04X};  // {note}{zinfo}")
    L.append("")

    L.append("// Mode transition reason codes (0x221 MODE, u16)")
    for name, val in MODE_REASONS:
        L.append(f"localparam [15:0] ZV_REASON_{name:<15} = 16'd{val};")
    L.append("")

    L.append("// TC_ACK reason codes (0x240 TC_ACK, u8)")
    for name, val in TC_REASONS:
        L.append(f"localparam [7:0] ZV_TC_REASON_{name:<18} = 8'd{val};")
    L.append("")

    def add_flags(title: str, prefix: str, items: tuple[tuple[str, int], ...]) -> None:
        L.append(f"// {title}")
        for name, val in items:
            L.append(f"localparam [7:0] {prefix}_{name:<12} = 8'h{val:02X};")
        L.append("")

    add_flags(
        "THERMAL payload flags (0x210; bits 7:4 reserved=0 in plausibility.v)",
        "ZV_THERMAL_FLAG",
        THERMAL_FLAGS,
    )
    add_flags("POWER payload flags (0x211)", "ZV_POWER_FLAG", POWER_FLAGS)
    add_flags("HK payload flags (0x230)", "ZV_HK_FLAG", HK_FLAGS)
    add_flags("ECHO payload flags (0x260; matches echo_timer.v)", "ZV_ECHO_FLAG", ECHO_FLAGS)
    add_flags("CUSUM payload flags (0x261; matches cusum_detector.v)", "ZV_CUSUM_FLAG", CUSUM_FLAGS)

    L.append("// INJECT_SAMPLE kind (0x283, u8)")
    for name, val in INJECT_KINDS:
        L.append(f"localparam [7:0] ZV_INJECT_KIND_{name:<8} = 8'd{val};")
    L.append("")
    L.append("// FAULT_INJECT target (0x284, u8)")
    for name, val in FAULT_TARGETS:
        L.append(f"localparam [7:0] ZV_FAULT_TARGET_{name:<5} = 8'd{val};")
    L.append("/* verilator lint_on UNUSEDPARAM */")
    return "\n".join(L) + "\n"


def build_codes_py() -> str:
    """Return the pure-integer Python code table module (identical for golden and core)."""
    L: list[str] = []
    L.append('"""Synchronized FPGA wire codes (modes, APIDs, events, reasons, flags).')
    L.append("")
    L.append("GENERATED by tools/gen_fpga_config.py, DO NOT EDIT.")
    L.append("Regenerate: python3 tools/gen_fpga_config.py")
    L.append("Pure Python ints only (no floats, no numpy) per fpga/CONTRACTS.md.")
    L.append("Mirrored identically in fpga/golden/codes.py, core/zvezda/fpga/codes.py,")
    L.append("and fpga/rtl/zv_codes.vh.")
    L.append('"""')
    L.append("from __future__ import annotations")
    L.append("")
    L.append("# Mode codes (u8). NOTE: proto/zvezda.proto Mode has MODE_UNSPECIFIED=0 (+1 offset).")
    L.append(f"MODE_PROTO_OFFSET: int = {MODE_PROTO_OFFSET}")
    for name, val in MODES:
        L.append(f"MODE_{name}: int = {val}")
    L.append("MODE_NAMES: dict[int, str] = {")
    for name, val in MODES:
        L.append(f'    {val}: "{name}",')
    L.append("}")
    L.append("MODE_CODES: dict[str, int] = {name: code for code, name in MODE_NAMES.items()}")
    L.append("")
    L.append("# CCSDS APID ranges (u11)")
    L.append("APID_TM_MIN: int = 0x200")
    L.append("APID_TM_MAX: int = 0x27F")
    L.append("APID_TC_MIN: int = 0x280")
    L.append("APID_TC_MAX: int = 0x2FF")
    L.append("")
    L.append("# TM APIDs (FPGA -> host, fpga/CONTRACTS.md)")
    for name, val in TM_APIDS:
        L.append(f"APID_TM_{name}: int = 0x{val:03X}")
    L.append("TM_APID_NAMES: dict[int, str] = {")
    for name, val in TM_APIDS:
        L.append(f'    0x{val:03X}: "{name}",')
    L.append("}")
    L.append("")
    L.append("# TC APIDs (host -> FPGA, fpga/CONTRACTS.md; 0x287 reserved)")
    for name, val in TC_APIDS:
        L.append(f"APID_TC_{name}: int = 0x{val:03X}")
    L.append("TC_APID_NAMES: dict[int, str] = {")
    for name, val in TC_APIDS:
        L.append(f'    0x{val:03X}: "{name}",')
    L.append("}")
    L.append("")
    L.append("# Event severity codes (0x220 EVENT, u8)")
    for name, val in SEVERITIES:
        L.append(f"SEV_{name}: int = {val}")
    L.append("SEVERITY_NAMES: dict[int, str] = {")
    for name, val in SEVERITIES:
        L.append(f'    {val}: "{name}",')
    L.append("}")
    L.append("")
    L.append("# TC_ACK status codes (0x240 TC_ACK, u8)")
    for name, val in TC_ACK_STATUSES:
        L.append(f"TC_ACK_{name}: int = {val}")
    L.append("TC_ACK_STATUS_NAMES: dict[int, str] = {")
    for name, val in TC_ACK_STATUSES:
        L.append(f'    {val}: "{name}",')
    L.append("}")
    L.append("")
    L.append("# Event codes (0x220 EVENT, u16)")
    for name, val, _, note in EVENTS:
        L.append(f"EV_{name}: int = 0x{val:04X}  # {note}")
    L.append("EVENT_NAMES: dict[int, str] = {")
    for name, val, _, _ in EVENTS:
        L.append(f'    0x{val:04X}: "{name}",')
    L.append("}")
    L.append("EVENT_CODES: dict[str, int] = {name: code for code, name in EVENT_NAMES.items()}")
    L.append("# Exact zvezda.fdir / anomaly Event.code string corresponding to each wire code.")
    L.append("EVENT_ZVEZDA_NAMES: dict[int, str] = {")
    for _, val, zv_name, _ in EVENTS:
        L.append(f'    0x{val:04X}: "{zv_name}",')
    L.append("}")
    L.append("")
    L.append("# Mode transition reason codes (0x221 MODE, u16)")
    for name, val in MODE_REASONS:
        L.append(f"REASON_{name}: int = {val}")
    L.append("REASON_NAMES: dict[int, str] = {")
    for name, val in MODE_REASONS:
        L.append(f'    {val}: "{name}",')
    L.append("}")
    L.append("")
    L.append("# TC_ACK reason codes (0x240 TC_ACK, u8)")
    for name, val in TC_REASONS:
        L.append(f"TC_REASON_{name}: int = {val}")
    L.append("TC_REASON_NAMES: dict[int, str] = {")
    for name, val in TC_REASONS:
        L.append(f'    {val}: "{name}",')
    L.append("}")
    L.append("")

    def add_flags(comment: str, prefix: str, items: tuple[tuple[str, int], ...]) -> None:
        L.append(f"# {comment}")
        for name, val in items:
            L.append(f"{prefix}_{name}: int = 0x{val:02X}")
        L.append("")

    add_flags(
        "THERMAL payload flags (0x210; bits 7:4 reserved=0 in plausibility.v)",
        "THERMAL_FLAG",
        THERMAL_FLAGS,
    )
    add_flags("POWER payload flags (0x211)", "POWER_FLAG", POWER_FLAGS)
    add_flags("HK payload flags (0x230)", "HK_FLAG", HK_FLAGS)
    add_flags("ECHO payload flags (0x260; matches echo_timer.v)", "ECHO_FLAG", ECHO_FLAGS)
    add_flags("CUSUM payload flags (0x261; matches cusum_detector.v)", "CUSUM_FLAG", CUSUM_FLAGS)

    L.append("# INJECT_SAMPLE kind (0x283, u8)")
    for name, val in INJECT_KINDS:
        L.append(f"INJECT_KIND_{name}: int = {val}")
    L.append("")
    L.append("# FAULT_INJECT target (0x284, u8)")
    for name, val in FAULT_TARGETS:
        L.append(f"FAULT_TARGET_{name}: int = {val}")
    return "\n".join(L) + "\n"


def build_all(
    thermal_path: Path = DEFAULT_THERMAL,
    rules_path: Path = DEFAULT_RULES,
    modes_path: Path = DEFAULT_MODES,
    sup_out: Path = DEFAULT_SUP_OUT,
    codes_vh_out: Path = DEFAULT_CODES_VH_OUT,
    golden_codes_out: Path = DEFAULT_GOLDEN_CODES_OUT,
    core_codes_out: Path = DEFAULT_CORE_CODES_OUT,
) -> list[tuple[Path, str]]:
    """Build all output ``(path, content)`` pairs without touching the filesystem."""
    codes_py = build_codes_py()
    return [
        (sup_out, build_sup_cfg_vh(thermal_path, rules_path, modes_path)),
        (codes_vh_out, build_codes_vh()),
        (golden_codes_out, codes_py),
        (core_codes_out, codes_py),
    ]


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    ap.add_argument("--thermal", type=Path, default=DEFAULT_THERMAL, help="thermal config YAML")
    ap.add_argument("--rules", type=Path, default=DEFAULT_RULES, help="supervisor.yaml")
    ap.add_argument("--modes", type=Path, default=DEFAULT_MODES, help="modes.yaml")
    ap.add_argument("--sup-out", type=Path, default=DEFAULT_SUP_OUT, help="output zv_sup_cfg.vh")
    ap.add_argument("--codes-vh-out", type=Path, default=DEFAULT_CODES_VH_OUT, help="output zv_codes.vh")
    ap.add_argument(
        "--golden-codes-out", type=Path, default=DEFAULT_GOLDEN_CODES_OUT, help="output fpga/golden/codes.py"
    )
    ap.add_argument(
        "--core-codes-out",
        type=Path,
        default=DEFAULT_CORE_CODES_OUT,
        help="output core/zvezda/fpga/codes.py",
    )
    ap.add_argument("--check", action="store_true", help="do not write; exit 1 if any output is stale")
    a = ap.parse_args(argv)

    outputs = build_all(
        thermal_path=a.thermal,
        rules_path=a.rules,
        modes_path=a.modes,
        sup_out=a.sup_out,
        codes_vh_out=a.codes_vh_out,
        golden_codes_out=a.golden_codes_out,
        core_codes_out=a.core_codes_out,
    )
    if a.check:
        stale = [p for p, text in outputs if (p.read_text(encoding="utf-8") if p.exists() else "") != text]
        if stale:
            for p in stale:
                print(f"{_rel(p)} is stale: run tools/gen_fpga_config.py", file=sys.stderr)
            return 1
        return 0
    for p, text in outputs:
        p.parent.mkdir(parents=True, exist_ok=True)
        if not p.exists() or p.read_text(encoding="utf-8") != text:
            p.write_text(text, encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
