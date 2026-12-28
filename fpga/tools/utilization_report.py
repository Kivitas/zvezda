"""Parse Yosys JSON + nextpnr-ice40 report/log into utilization JSON and Markdown.

Usage:
    python3 fpga/tools/utilization_report.py \
        --json fpga/build/zvezda.json \
        --report fpga/build/nextpnr_report.json \
        --log fpga/build/nextpnr.log \
        --out-json fpga/reports/utilization.json \
        --out-md fpga/reports/utilization.md
"""
from __future__ import annotations

import argparse
import json
import re
from collections import defaultdict
from pathlib import Path
from typing import Any

ICE40UP5K_TOTAL_LC = 5280
ICE40UP5K_TOTAL_BRAM = 30
ICE40UP5K_TOTAL_DSP = 8
ICE40UP5K_TOTAL_SPRAM = 4
EXPECTED_TMR_FFS = 48  # 3 copies x 16 bits in supervisor.u_tmr_state

_RE_TMR_CELL = re.compile(r"reg_[abc]_q")
_RE_FMAX = re.compile(r"Max frequency for clock\s+'[^']*':\s+([0-9.]+)\s+MHz")
_RE_NEXTPNR_UTIL = re.compile(r"Info:\s+(ICESTORM_LC|ICESTORM_RAM|ICESTORM_DSP|ICESTORM_SPRAM|SB_IO|SB_GB|ICESTORM_PLL):\s+(\d+)/\s*(\d+)\s+(\d+)%")


def _is_dff(cell_type: str) -> bool:
    return cell_type.startswith("SB_DFF")


def _module_bucket(cell_name: str) -> str:
    """Group a flattened Yosys cell name into its architectural submodule."""
    clean = cell_name.lstrip("\\")
    if "u_sup." in clean or "u_tmr_state." in clean:
        if "u_tmr_state." in clean:
            return "supervisor.u_tmr_state"
        return "supervisor"
    for prefix, label in (
        ("u_uart_rx.", "uart_rx"),
        ("u_uart_tx.", "uart_tx"),
        ("u_deframer.", "ccsds_deframer"),
        ("u_framer.", "ccsds_framer"),
        ("u_timebase.", "timestamp_unit"),
        ("u_sync_pulse.", "sync_pulse"),
        ("u_sync_arm.", "sync2_arm"),
        ("u_echo.", "echo_timer"),
        ("u_i2c.", "i2c_master"),
        ("u_plaus.", "plausibility"),
        ("u_fi.", "fault_injector"),
        ("u_cusum_a.", "cusum_a"),
        ("u_cusum_b.", "cusum_b"),
        ("u_dup_cmp.", "dup_compare"),
        ("u_probe.", "logic_probe"),
    ):
        if prefix in clean:
            return label
    if clean.startswith("u_avionics."):
        return "zvezda_avionics_glue"
    return "icebreaker_top"


def parse_yosys_json(path: Path) -> dict[str, Any]:
    data = json.loads(path.read_text(encoding="utf-8"))
    modules = data.get("modules", {})
    top_name = "top" if "top" in modules else next(iter(modules))
    cells = modules[top_name].get("cells", {})

    counts: dict[str, int] = defaultdict(int)
    dff_total = 0
    tmr_ffs_a = 0
    tmr_ffs_b = 0
    tmr_ffs_c = 0
    per_mod: dict[str, dict[str, int]] = defaultdict(
        lambda: {"SB_LUT4": 0, "SB_CARRY": 0, "SB_DFF": 0, "SB_RAM40_4K": 0, "SB_MAC16": 0}
    )

    for cname, cinfo in cells.items():
        ctype = str(cinfo.get("type", ""))
        counts[ctype] += 1
        bucket = _module_bucket(cname)
        if ctype == "SB_LUT4":
            per_mod[bucket]["SB_LUT4"] += 1
        elif ctype == "SB_CARRY":
            per_mod[bucket]["SB_CARRY"] += 1
        elif _is_dff(ctype):
            dff_total += 1
            per_mod[bucket]["SB_DFF"] += 1
            if "u_tmr_state" in cname and _RE_TMR_CELL.search(cname):
                if "reg_a_q" in cname:
                    tmr_ffs_a += 1
                elif "reg_b_q" in cname:
                    tmr_ffs_b += 1
                elif "reg_c_q" in cname:
                    tmr_ffs_c += 1
        elif ctype == "SB_RAM40_4K":
            per_mod[bucket]["SB_RAM40_4K"] += 1
        elif ctype == "SB_MAC16":
            per_mod[bucket]["SB_MAC16"] += 1

    # Fallback check if Yosys renamed registers via attributes/AUTONAME
    tmr_total = tmr_ffs_a + tmr_ffs_b + tmr_ffs_c
    if tmr_total == 0:
        for cname, cinfo in cells.items():
            if _is_dff(str(cinfo.get("type", ""))):
                attrs = cinfo.get("attributes", {})
                src = str(attrs.get("src", ""))
                if "tmr_reg.v" in src and (
                    int(attrs.get("keep", 0) or 0) or int(attrs.get("syn_preserve", 0) or 0)
                ):
                    tmr_total += 1

    cusum_a_ffs = per_mod["cusum_a"]["SB_DFF"] if "cusum_a" in per_mod else 0
    cusum_b_ffs = per_mod["cusum_b"]["SB_DFF"] if "cusum_b" in per_mod else 0

    return {
        "top_module": top_name,
        "sb_lut4": counts.get("SB_LUT4", 0),
        "sb_carry": counts.get("SB_CARRY", 0),
        "sb_dff": dff_total,
        "sb_ram40_4k": counts.get("SB_RAM40_4K", 0),
        "sb_mac16": counts.get("SB_MAC16", 0),
        "sb_spram256ka": counts.get("SB_SPRAM256KA", 0),
        "sb_io": counts.get("SB_IO", 0),
        "tmr_preserved_ffs": tmr_total,
        "tmr_copy_ffs": {"a": tmr_ffs_a, "b": tmr_ffs_b, "c": tmr_ffs_c},
        "cusum_a_ffs": cusum_a_ffs,
        "cusum_b_ffs": cusum_b_ffs,
        "per_module": {k: dict(v) for k, v in sorted(per_mod.items())},
        "raw_cell_counts": dict(sorted(counts.items())),
    }


def parse_nextpnr(report_path: Path | None, log_path: Path | None) -> dict[str, Any]:
    out: dict[str, Any] = {
        "icestorm_lc": 0,
        "icestorm_lc_total": ICE40UP5K_TOTAL_LC,
        "icestorm_ram": 0,
        "icestorm_ram_total": ICE40UP5K_TOTAL_BRAM,
        "icestorm_dsp": 0,
        "icestorm_dsp_total": ICE40UP5K_TOTAL_DSP,
        "icestorm_spram": 0,
        "icestorm_spram_total": ICE40UP5K_TOTAL_SPRAM,
        "fmax_mhz": None,
    }
    if report_path and report_path.is_file():
        rep = json.loads(report_path.read_text(encoding="utf-8"))
        util = rep.get("utilization", {})
        if "ICESTORM_LC" in util:
            out["icestorm_lc"] = int(util["ICESTORM_LC"]["used"])
            out["icestorm_lc_total"] = int(util["ICESTORM_LC"]["available"])
        if "ICESTORM_RAM" in util:
            out["icestorm_ram"] = int(util["ICESTORM_RAM"]["used"])
            out["icestorm_ram_total"] = int(util["ICESTORM_RAM"]["available"])
        if "ICESTORM_DSP" in util:
            out["icestorm_dsp"] = int(util["ICESTORM_DSP"]["used"])
            out["icestorm_dsp_total"] = int(util["ICESTORM_DSP"]["available"])
        if "ICESTORM_SPRAM" in util:
            out["icestorm_spram"] = int(util["ICESTORM_SPRAM"]["used"])
            out["icestorm_spram_total"] = int(util["ICESTORM_SPRAM"]["available"])
        fmax_map = rep.get("fmax", {})
        if fmax_map:
            vals = [float(v["achieved"]) for v in fmax_map.values() if isinstance(v, dict) and "achieved" in v]
            if vals:
                out["fmax_mhz"] = round(min(vals), 2)

    if log_path and log_path.is_file():
        text = log_path.read_text(encoding="utf-8", errors="replace")
        for m in _RE_NEXTPNR_UTIL.finditer(text):
            kind, used, avail, _pct = m.groups()
            key = kind.lower()
            if key in out and out[key] == 0:
                out[key] = int(used)
                out[f"{key}_total"] = int(avail)
        if out["fmax_mhz"] is None:
            fvals = [float(m.group(1)) for m in _RE_FMAX.finditer(text)]
            if fvals:
                out["fmax_mhz"] = round(min(fvals), 2)

    return out


def render_markdown(summary: dict[str, Any]) -> str:
    lc = summary["ICESTORM_LC"]
    lc_tot = summary["ICESTORM_LC_total"]
    lc_pct = summary["ICESTORM_LC_pct"]
    fmax = summary["Fmax_mhz"]
    fmax_str = f"{fmax:.2f} MHz" if fmax is not None else "N/A"
    timing_ok = "PASS" if (fmax is not None and fmax >= summary["target_mhz"]) else "FAIL"
    rec = (
        "YES — exceeds ADR-0005 ~70% threshold; evaluate ECP5 (ULX3S)."
        if summary["ecp5_fallback_recommended"]
        else "NO — within ADR-0005 ~70% iCE40UP5K threshold."
    )
    cusum_a_ffs = summary["cusum_a_ffs"]
    cusum_b_ffs = summary["cusum_b_ffs"]
    cusum_status = (
        "OK — symmetric"
        if summary["cusum_dmr_symmetric"]
        else "WARNING — asymmetric or missing!"
    )
    lines = [
        "# ZVEZDA FPGA Utilization & Timing Report (iCEBreaker / iCE40UP5K-SG48)",
        "",
        "## Summary",
        "",
        "| Metric | Used | Available | Utilization |",
        "|---|---:|---:|---:|",
        f"| `ICESTORM_LC` | {lc} | {lc_tot} | {lc_pct:.1f}% |",
        f"| `SB_LUT4` (Yosys) | {summary['SB_LUT4']} | {lc_tot} | {100.0 * summary['SB_LUT4'] / lc_tot:.1f}% |",
        f"| `SB_DFF*` | {summary['SB_DFF']} | {lc_tot} | {100.0 * summary['SB_DFF'] / lc_tot:.1f}% |",
        f"| `SB_CARRY` | {summary['SB_CARRY']} | — | — |",
        f"| `SB_RAM40_4K` | {summary['SB_RAM40_4K']} | {summary['SB_RAM40_4K_total']} | {100.0 * summary['SB_RAM40_4K'] / summary['SB_RAM40_4K_total']:.1f}% |",
        f"| `SB_MAC16` | {summary['SB_MAC16']} | {summary['SB_MAC16_total']} | {100.0 * summary['SB_MAC16'] / summary['SB_MAC16_total']:.1f}% |",
        f"| `SB_SPRAM256KA` | {summary['SB_SPRAM256KA']} | {summary['SB_SPRAM256KA_total']} | {100.0 * summary['SB_SPRAM256KA'] / summary['SB_SPRAM256KA_total']:.1f}% |",
        "",
        "## Timing & Safety Checks",
        "",
        f"- **Target clock:** {summary['target_mhz']:.2f} MHz",
        f"- **Achieved Fmax:** {fmax_str} (**{timing_ok}**)",
        f"- **TMR preserved FFs (`supervisor.u_tmr_state`):** {summary['tmr_preserved_ffs']} / {EXPECTED_TMR_FFS} "
        f"(copies A={summary['tmr_copy_ffs']['a']}, B={summary['tmr_copy_ffs']['b']}, C={summary['tmr_copy_ffs']['c']})",
        f"- **DMR preserved FFs (`cusum_a` / `cusum_b`):** A={cusum_a_ffs}, B={cusum_b_ffs} ({cusum_status})",
        f"- **ADR-0005 threshold:** {summary['adr0005_threshold_pct']:.1f}% ({int(lc_tot * summary['adr0005_threshold_pct'] / 100.0)} LCs)",
        f"- **ECP5 fallback recommended:** {rec}",
        "",
        "## Per-Module Breakdown (Yosys post-synthesis)",
        "",
        "| Module | `SB_LUT4` | `SB_CARRY` | `SB_DFF*` | `SB_RAM40_4K` | `SB_MAC16` |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for mod, stats in summary["per_module"].items():
        lines.append(
            f"| `{mod}` | {stats['SB_LUT4']} | {stats['SB_CARRY']} | {stats['SB_DFF']} | "
            f"{stats['SB_RAM40_4K']} | {stats['SB_MAC16']} |"
        )
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description="Generate ZVEZDA iCE40 utilization JSON and Markdown report.")
    ap.add_argument("--json", type=Path, required=True, help="Yosys synth_ice40 JSON netlist")
    ap.add_argument("--report", type=Path, default=None, help="nextpnr-ice40 JSON report")
    ap.add_argument("--log", type=Path, default=None, help="nextpnr-ice40 text log")
    ap.add_argument("--out-json", type=Path, required=True, help="Output utilization JSON path")
    ap.add_argument("--out-md", type=Path, required=True, help="Output utilization Markdown path")
    ap.add_argument("--target-mhz", type=float, default=12.0)
    ap.add_argument("--threshold-pct", type=float, default=70.0)
    args = ap.parse_args()

    yosys_info = parse_yosys_json(args.json)
    pnr_info = parse_nextpnr(args.report, args.log)

    lc_used = pnr_info["icestorm_lc"] or yosys_info["sb_lut4"]
    lc_total = pnr_info["icestorm_lc_total"] or ICE40UP5K_TOTAL_LC
    lc_pct = round(100.0 * lc_used / lc_total, 2)
    ram_used = max(yosys_info["sb_ram40_4k"], pnr_info["icestorm_ram"])
    dsp_used = max(yosys_info["sb_mac16"], pnr_info["icestorm_dsp"])
    spram_used = max(yosys_info["sb_spram256ka"], pnr_info["icestorm_spram"])

    cusum_a_ffs = yosys_info["cusum_a_ffs"]
    cusum_b_ffs = yosys_info["cusum_b_ffs"]
    cusum_dmr_symmetric = cusum_a_ffs > 0 and cusum_a_ffs == cusum_b_ffs

    summary: dict[str, Any] = {
        "device": "iCE40UP5K-SG48",
        "board": "iCEBreaker",
        "top_module": yosys_info["top_module"],
        "ICESTORM_LC": lc_used,
        "ICESTORM_LC_total": lc_total,
        "ICESTORM_LC_pct": lc_pct,
        "SB_LUT4": yosys_info["sb_lut4"],
        "SB_CARRY": yosys_info["sb_carry"],
        "SB_DFF": yosys_info["sb_dff"],
        "SB_RAM40_4K": ram_used,
        "SB_RAM40_4K_total": pnr_info["icestorm_ram_total"],
        "SB_MAC16": dsp_used,
        "SB_MAC16_total": pnr_info["icestorm_dsp_total"],
        "SB_SPRAM256KA": spram_used,
        "SB_SPRAM256KA_total": pnr_info["icestorm_spram_total"],
        "SB_IO": yosys_info["sb_io"],
        "Fmax_mhz": pnr_info["fmax_mhz"],
        "target_mhz": args.target_mhz,
        "timing_met": bool(pnr_info["fmax_mhz"] is not None and pnr_info["fmax_mhz"] >= args.target_mhz),
        "tmr_preserved_ffs": yosys_info["tmr_preserved_ffs"],
        "tmr_expected_ffs": EXPECTED_TMR_FFS,
        "tmr_copy_ffs": yosys_info["tmr_copy_ffs"],
        "cusum_a_ffs": cusum_a_ffs,
        "cusum_b_ffs": cusum_b_ffs,
        "cusum_dmr_symmetric": cusum_dmr_symmetric,
        "adr0005_threshold_pct": args.threshold_pct,
        "ecp5_fallback_recommended": lc_pct > args.threshold_pct,
        "per_module": yosys_info["per_module"],
    }

    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_md.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    args.out_md.write_text(render_markdown(summary), encoding="utf-8")

    print(
        f"Utilization: {lc_used}/{lc_total} LCs ({lc_pct:.1f}%), "
        f"{summary['SB_DFF']} FFs, {ram_used}/{pnr_info['icestorm_ram_total']} BRAMs, "
        f"{dsp_used}/{pnr_info['icestorm_dsp_total']} DSPs, "
        f"Fmax={summary['Fmax_mhz']} MHz, "
        f"TMR FFs={summary['tmr_preserved_ffs']}/{EXPECTED_TMR_FFS}, "
        f"CUSUM FFs=A:{cusum_a_ffs}/B:{cusum_b_ffs}, "
        f"ECP5 fallback={summary['ecp5_fallback_recommended']}"
    )
    if not cusum_dmr_symmetric:
        print(
            f"WARNING: CUSUM DMR FF asymmetry or missing lanes detected "
            f"(cusum_a_ffs={cusum_a_ffs}, cusum_b_ffs={cusum_b_ffs})"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
