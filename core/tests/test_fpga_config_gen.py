"""Tests for ``tools/gen_fpga_config.py`` and its generated FPGA headers/code tables."""
from __future__ import annotations

import ast
import hashlib
import importlib.util
import math
import re
import subprocess
import sys
from pathlib import Path

from zvezda.fdir.supervisor import Supervisor
from zvezda.fpga import codes as core_codes
from zvezda.messages import Mode

ROOT = Path(__file__).resolve().parents[2]
GEN = ROOT / "tools" / "gen_fpga_config.py"
SUP_VH = ROOT / "fpga" / "rtl" / "zv_sup_cfg.vh"
CODES_VH = ROOT / "fpga" / "rtl" / "zv_codes.vh"
GOLDEN_CODES_PY = ROOT / "fpga" / "golden" / "codes.py"
CORE_CODES_PY = ROOT / "core" / "zvezda" / "fpga" / "codes.py"
LAB_RIG_YAML = ROOT / "config" / "thermal" / "lab_rig.yaml"
PROTO_FILE = ROOT / "proto" / "zvezda.proto"

_LOCALPARAM_RE = re.compile(
    r"^\s*localparam\s+(?:integer\s+|signed\s+)?(?:\[[^\]]+\]\s+)?(ZV_[A-Z0-9_]+)\s*=\s*([^;]+);",
    re.MULTILINE,
)
_VERILOG_INT_RE = re.compile(r"^(-)?(\d+)'(s?)([dhb])([0-9A-Fa-f_]+)$")


def _load_module(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _parse_vh_int(expr: str) -> int:
    expr = expr.strip()
    if expr.isdigit():
        return int(expr)
    m = _VERILOG_INT_RE.match(expr)
    if not m:
        raise AssertionError(f"unexpected Verilog integer literal: {expr!r}")
    neg, _width, _signed, base, digits = m.groups()
    radix = {"d": 10, "h": 16, "b": 2}[base]
    val = int(digits.replace("_", ""), radix)
    return -val if neg else val


def _parse_vh_params(path: Path) -> dict[str, str]:
    text = path.read_text(encoding="utf-8")
    return {name: val.strip() for name, val in _LOCALPARAM_RE.findall(text)}


def _run_gen(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(GEN), *args],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )


def test_check_flag_passes_on_committed_outputs() -> None:
    res = _run_gen("--check")
    assert res.returncode == 0, res.stderr


def test_check_flag_fails_on_stale_and_missing_files(tmp_path: Path) -> None:
    sup_out = tmp_path / "zv_sup_cfg.vh"
    codes_vh_out = tmp_path / "zv_codes.vh"
    golden_out = tmp_path / "golden_codes.py"
    core_out = tmp_path / "core_codes.py"
    args = (
        "--sup-out",
        str(sup_out),
        "--codes-vh-out",
        str(codes_vh_out),
        "--golden-codes-out",
        str(golden_out),
        "--core-codes-out",
        str(core_out),
    )

    missing = _run_gen(*args, "--check")
    assert missing.returncode == 1
    assert "stale" in missing.stderr

    assert _run_gen(*args).returncode == 0
    assert _run_gen(*args, "--check").returncode == 0

    for target in (sup_out, codes_vh_out, golden_out, core_out):
        original = target.read_text(encoding="utf-8")
        target.write_text(original + "// stale\n", encoding="utf-8")
        stale = _run_gen(*args, "--check")
        assert stale.returncode == 1, f"expected stale failure for {target.name}"
        target.write_text(original, encoding="utf-8")
        assert _run_gen(*args, "--check").returncode == 0


def test_byte_identical_determinism(tmp_path: Path) -> None:
    gen_mod = _load_module(GEN, "gen_fpga_config_mod")
    first = gen_mod.build_all()
    second = gen_mod.build_all()
    assert [(p, t) for p, t in first] == [(p, t) for p, t in second]

    run_a = tmp_path / "a"
    run_b = tmp_path / "b"
    for out_dir in (run_a, run_b):
        res = _run_gen(
            "--sup-out",
            str(out_dir / "zv_sup_cfg.vh"),
            "--codes-vh-out",
            str(out_dir / "zv_codes.vh"),
            "--golden-codes-out",
            str(out_dir / "golden_codes.py"),
            "--core-codes-out",
            str(out_dir / "core_codes.py"),
        )
        assert res.returncode == 0, res.stderr

    for name in ("zv_sup_cfg.vh", "zv_codes.vh", "golden_codes.py", "core_codes.py"):
        assert (run_a / name).read_bytes() == (run_b / name).read_bytes()


def test_core_fpga_package_contains_codes_py() -> None:
    entries = {p.name for p in (ROOT / "core" / "zvezda" / "fpga").iterdir() if p.name != "__pycache__"}
    assert "codes.py" in entries
    assert {"__init__.py", "decoder.py", "ingest.py", "vcd.py"} <= entries


def test_all_three_code_files_match_identically() -> None:
    assert GOLDEN_CODES_PY.read_bytes() == CORE_CODES_PY.read_bytes()

    golden_codes = _load_module(GOLDEN_CODES_PY, "fpga_golden_codes")
    vh = _parse_vh_params(CODES_VH)

    # Every Python scalar constant must exist in zv_codes.vh with ZV_ prefix and exact value.
    py_scalars = {
        name: val
        for name, val in vars(golden_codes).items()
        if name.isupper() and not name.startswith("_") and isinstance(val, int)
    }
    assert py_scalars
    for name, val in py_scalars.items():
        vh_name = f"ZV_{name}"
        assert vh_name in vh, f"missing {vh_name} in zv_codes.vh"
        assert _parse_vh_int(vh[vh_name]) == val, f"mismatch for {vh_name}"
        assert getattr(core_codes, name) == val

    # Conversely, every ZV_ localparam in zv_codes.vh must exist in Python with exact value.
    assert set(vh.keys()) == {f"ZV_{k}" for k in py_scalars}

    # Pure Python ints only (no floats, no numpy) per fpga/CONTRACTS.md.
    for name, val in vars(golden_codes).items():
        if name.isupper() and not name.startswith("_"):
            assert not isinstance(val, float)
    tree = ast.parse(GOLDEN_CODES_PY.read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        assert not isinstance(node, ast.Import), f"unexpected import in golden/codes.py: {ast.dump(node)}"
        if isinstance(node, ast.ImportFrom):
            assert node.module == "__future__", f"unexpected import from {node.module}"


def test_codes_match_contracts_and_proto() -> None:
    golden_codes = _load_module(GOLDEN_CODES_PY, "fpga_golden_codes_contracts")
    dsp = _load_module(ROOT / "fpga" / "golden" / "dsp.py", "fpga_golden_dsp")
    echo = _load_module(ROOT / "fpga" / "golden" / "echo.py", "fpga_golden_echo")

    # Mode codes 0..4 match zvezda.messages.Mode order and proto Mode - 1.
    proto_text = PROTO_FILE.read_text(encoding="utf-8")
    for idx, mode in enumerate(Mode):
        assert golden_codes.MODE_CODES[mode.value] == idx
        assert golden_codes.MODE_NAMES[idx] == mode.value
        assert re.search(rf"MODE_{mode.value}\s*=\s*{idx + golden_codes.MODE_PROTO_OFFSET};", proto_text)

    # Contract TM/TC APIDs (0x210..0x287).
    expected_tm = {
        "THERMAL": 0x210,
        "POWER": 0x211,
        "EVENT": 0x220,
        "MODE": 0x221,
        "HK": 0x230,
        "TC_ACK": 0x240,
        "ECHO": 0x260,
        "CUSUM": 0x261,
        "PROBE": 0x270,
    }
    expected_tc = {
        "SET_LOAD": 0x280,
        "HEARTBEAT": 0x281,
        "MODE_RECOVER": 0x282,
        "INJECT_SAMPLE": 0x283,
        "FAULT_INJECT": 0x284,
        "PROBE_ARM": 0x285,
        "SET_INJECT_MODE": 0x286,
        "LIDAR_SECTORS": 0x287,
    }
    for name, apid in expected_tm.items():
        assert getattr(golden_codes, f"APID_TM_{name}") == apid
        assert golden_codes.TM_APID_NAMES[apid] == name
    for name, apid in expected_tc.items():
        assert getattr(golden_codes, f"APID_TC_{name}") == apid
        assert golden_codes.TC_APID_NAMES[apid] == name

    # Severities and TC_ACK statuses.
    assert (golden_codes.SEV_INFO, golden_codes.SEV_YELLOW, golden_codes.SEV_RED) == (0, 1, 2)
    assert (
        golden_codes.TC_ACK_ACCEPTED,
        golden_codes.TC_ACK_COMPLETED,
        golden_codes.TC_ACK_REJECTED,
    ) == (0, 1, 2)

    # Flag bits match existing golden models / RTL.
    assert (
        golden_codes.THERMAL_FLAG_VALID,
        golden_codes.THERMAL_FLAG_RANGE_FAIL,
        golden_codes.THERMAL_FLAG_RATE_FAIL,
        golden_codes.THERMAL_FLAG_STUCK,
    ) == (dsp.FLAG_VALID, dsp.FLAG_RANGE, dsp.FLAG_RATE, dsp.FLAG_STUCK)
    assert (
        golden_codes.CUSUM_FLAG_ALARM_POS,
        golden_codes.CUSUM_FLAG_ALARM_NEG,
    ) == (dsp.CUSUM_ALARM_POS, dsp.CUSUM_ALARM_NEG)
    assert (
        golden_codes.ECHO_FLAG_VALID,
        golden_codes.ECHO_FLAG_NO_ECHO,
        golden_codes.ECHO_FLAG_TOO_LONG,
        golden_codes.ECHO_FLAG_STUCK_HIGH,
    ) == (echo.ECHO_VALID, echo.ECHO_NO_ECHO, echo.ECHO_TOO_LONG, echo.ECHO_STUCK_HIGH)

    # Every event code string emitted by core/zvezda/fdir/supervisor.py is mapped.
    sup_src = (ROOT / "core" / "zvezda" / "fdir" / "supervisor.py").read_text(encoding="utf-8")
    sup_codes = set(re.findall(r'"((?:FDIR|PLAUS)_[A-Z_]+)"', sup_src))
    assert sup_codes
    assert sup_codes <= set(golden_codes.EVENT_ZVEZDA_NAMES.values())
    assert "SEU_TMR_MISMATCH" in golden_codes.EVENT_CODES
    assert "SEU_DUP_MISMATCH" in golden_codes.EVENT_CODES
    assert "ANOM_CUSUM" in golden_codes.EVENT_CODES


def test_sup_cfg_matches_supervisor_and_lab_rig() -> None:
    sup = Supervisor.from_config(LAB_RIG_YAML)
    raw = _parse_vh_params(SUP_VH)
    text = SUP_VH.read_text(encoding="utf-8")

    # Pure Verilog-2005 (no SystemVerilog keywords) and source hashes present.
    for kw in (r"\btypedef\b", r"\benum\b", r"\blogic\b", r"\balways_ff\b", r"\balways_comb\b"):
        assert not re.search(kw, text), f"found SystemVerilog keyword {kw} in zv_sup_cfg.vh"
    for p in (
        LAB_RIG_YAML,
        ROOT / "config" / "fdir" / "supervisor.yaml",
        ROOT / "config" / "fdir" / "modes.yaml",
    ):
        assert hashlib.sha256(p.read_bytes()).hexdigest() in text

    # No stale Phase 5 reconciliation warning once battery critical_c is reconciled.
    assert "Phase 5 reconciliation" not in text
    assert "battery" in text

    node_ids = list(sup.limits.limit_c.keys())
    groups = sorted(sup.limits.nominal_w.keys())
    assert _parse_vh_int(raw["ZV_N_NODES"]) == len(node_ids)
    assert _parse_vh_int(raw["ZV_N_GROUPS"]) == len(groups)

    th = sup.rules["thermal"]
    for i, node in enumerate(node_ids):
        nid = node.upper()
        assert _parse_vh_int(raw[f"ZV_NODE_IDX_{nid}"]) == i
        red = sup.limits.limit_c[node]
        yellow = red - th["yellow_margin_c"]
        crit = sup.limits.critical_c.get(
            node, th["critical_c"].get(node, red + th["critical_margin_c"])
        )
        assert _parse_vh_int(raw[f"ZV_NODE_{nid}_RED_Q7"]) == round(red * 128)
        assert _parse_vh_int(raw[f"ZV_NODE_{nid}_YELLOW_Q7"]) == round(yellow * 128)
        assert _parse_vh_int(raw[f"ZV_NODE_{nid}_CRIT_Q7"]) == round(crit * 128)

    # Lab rig battery inherits 60 C red + 15 C margin = 75 C critical (9600 Q7).
    assert _parse_vh_int(raw["ZV_NODE_BATTERY_RED_Q7"]) == 7680
    assert _parse_vh_int(raw["ZV_NODE_BATTERY_CRIT_Q7"]) == 9600

    # Masks.
    safe_nodes = set(sup.rules["isolation"]["safe_nodes"])
    expected_safe_mask = sum(1 << i for i, n in enumerate(node_ids) if n in safe_nodes)
    assert _parse_vh_int(raw["ZV_SAFE_NODE_MASK"]) == expected_safe_mask
    assert _parse_vh_int(raw["ZV_HEATER_NODE_MASK"]) == (1 << node_ids.index("panel_pz"))

    heater_groups = set(sup.rules["commands"]["heater_groups"])
    protected_groups = set(sup.rules["power"]["protected_groups"]) | set(sup.limits.fixed_groups)
    switchable_groups = set(groups) - set(sup.limits.fixed_groups)
    assert _parse_vh_int(raw["ZV_HEATER_GROUP_MASK"]) == sum(
        1 << i for i, g in enumerate(groups) if g in heater_groups
    )
    assert _parse_vh_int(raw["ZV_PROTECTED_GROUP_MASK"]) == sum(
        1 << i for i, g in enumerate(groups) if g in protected_groups
    )
    assert _parse_vh_int(raw["ZV_SWITCHABLE_GROUP_MASK"]) == sum(
        1 << i for i, g in enumerate(groups) if g in switchable_groups
    )

    # Per-group nominal power, heating masks, and per-mode caps (incl. F2 heater = 0 mW).
    hazard_factor = float(sup.rules["commands"]["hazard_load_factor"])
    for i, g in enumerate(groups):
        gid = g.upper()
        assert _parse_vh_int(raw[f"ZV_GROUP_IDX_{gid}"]) == i
        assert _parse_vh_int(raw[f"ZV_GROUP_NOMINAL_MW_{gid}"]) == round(sup.limits.nominal_w[g] * 1000)
        assert _parse_vh_int(raw[f"ZV_GROUP_MAX_MW_{gid}"]) == round(
            sup.limits.nominal_w[g] * hazard_factor * 1000
        )
        expected_heats = sum(
            1 << node_ids.index(n) for n in sup.limits.group_nodes[g] if n in node_ids
        )
        assert _parse_vh_int(raw[f"ZV_GROUP_HEATS_NODE_MASK_{gid}"]) == expected_heats
        for mode in Mode:
            cap_w = sup.policy.cap_w(mode, g)
            cap_val = _parse_vh_int(raw[f"ZV_GROUP_CAP_{mode.value}_MW_{gid}"])
            lim_mask = _parse_vh_int(raw[f"ZV_MODE_{mode.value}_CAP_LIMITED_MASK"])
            if math.isfinite(cap_w):
                assert (lim_mask >> i) & 1 == 1
                assert cap_val == round(cap_w * 1000)
            else:
                assert (lim_mask >> i) & 1 == 0
                assert cap_val == _parse_vh_int(raw["ZV_PWR_UNLIMITED_MW"])

    # CONTRACTS.md F2: heater_1 cap in BOOT, SAFE, SURVIVAL is 0 mW.
    for mode_name in ("BOOT", "SAFE", "SURVIVAL"):
        assert _parse_vh_int(raw[f"ZV_GROUP_CAP_{mode_name}_MW_HEATER_1"]) == 0

    # Timing & plausibility thresholds.
    pl = sup.rules["plausibility"]
    assert _parse_vh_int(raw["ZV_THERM_HYST_Q7"]) == round(th["hysteresis_c"] * 128)
    assert _parse_vh_int(raw["ZV_PLAUS_RANGE_LO_Q7"]) == round(pl["range_c"][0] * 128)
    assert _parse_vh_int(raw["ZV_PLAUS_RANGE_HI_Q7"]) == round(pl["range_c"][1] * 128)
    assert _parse_vh_int(raw["ZV_PLAUS_MAX_DELTA_1HZ_Q7"]) == round(pl["max_rate_c_per_s"] * 128)
    assert _parse_vh_int(raw["ZV_PWR_MARGIN_MW"]) == round(sup.rules["power"]["margin_w"] * 1000)
    assert _parse_vh_int(raw["ZV_THERM_PERSIST_MS"]) == round(th["persist_s"] * 1000)
    assert _parse_vh_int(raw["ZV_PWR_PERSIST_MS"]) == round(sup.rules["power"]["persist_s"] * 1000)
    assert _parse_vh_int(raw["ZV_HEARTBEAT_TIMEOUT_MS"]) == round(sup.rules["heartbeat"]["timeout_s"] * 1000)
    assert _parse_vh_int(raw["ZV_STUCK_N"]) == max(round(pl["stuck_s"]), int(pl["stuck_min_samples"]))

    # Packed vector order matches element 0 in LSBs and element N-1 in MSBs.
    expected_red_vec = [f"ZV_NODE_{n.upper()}_RED_Q7" for n in reversed(node_ids)]
    assert raw["ZV_NODE_RED_Q7_VEC"] == "{" + ", ".join(expected_red_vec) + "}"
    expected_nom_vec = [f"ZV_GROUP_NOMINAL_MW_{g.upper()}" for g in reversed(groups)]
    assert raw["ZV_GROUP_NOMINAL_MW_VEC"] == "{" + ", ".join(expected_nom_vec) + "}"
