#!/usr/bin/env python3
"""Generate docs/telemetry-dictionary.md from APIDs, proto, FPGA contracts, and YAML configs.

Usage (from the repository root)::

    python3 tools/gen_telemetry_dict.py          # regenerate docs/telemetry-dictionary.md
    python3 tools/gen_telemetry_dict.py --check  # exit 1 if docs/telemetry-dictionary.md is stale

The output is deterministic (no timestamps): it depends only on the input file bytes,
whose SHA-256 hashes are listed in the generated document.
Dependencies: Python standard library and PyYAML only.
"""
from __future__ import annotations

import argparse
import ast
import hashlib
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_OUT = ROOT / "docs" / "telemetry-dictionary.md"
DEFAULT_APIDS = ROOT / "core" / "zvezda" / "ccsds" / "apids.py"
DEFAULT_PROTO = ROOT / "proto" / "zvezda.proto"
DEFAULT_FPGA_CONTRACTS = ROOT / "fpga" / "CONTRACTS.md"
DEFAULT_SPACECRAFT = ROOT / "config" / "thermal" / "spacecraft.yaml"
DEFAULT_LAB_RIG = ROOT / "config" / "thermal" / "lab_rig.yaml"
DEFAULT_RULES = ROOT / "config" / "fdir" / "supervisor.yaml"

# Static metadata keyed by Envelope payload type (validated against APID_BY_TYPE).
_HOST_APID_META: dict[str, tuple[str, str]] = {
    "thermal": ("TM (Space -> Ground)", "S3 Housekeeping / Sensor"),
    "power": ("TM (Space -> Ground)", "S3 Housekeeping / Sensor"),
    "event": ("TM (Space/Ground)", "S5 Event Report / S12 Plausibility"),
    "mode": ("TM (Space -> Ground)", "S5 Event Report (ModeChange)"),
    "housekeeping": ("TM / TC (Bidirectional)", "S3 Housekeeping / Heartbeat"),
    "tc_report": ("TM (Space -> Ground)", "S1 Telecommand Verification"),
    "load_cmd": ("TC / TM (Bidirectional)", "S19 / Telecommand LoadControl"),
    "prediction": ("Ground (Twin -> Bus/UI)", "Ground Digital Twin"),
    "residual": ("Ground (Twin -> Anomaly)", "Ground Anomaly Pipeline"),
    "incident": ("Ground (Autopsy -> Bus/UI)", "Ground Autopsy Notice"),
}

_PROTO_FIELD_UNITS: dict[tuple[str, str], str] = {
    ("ThermalReading", "temp_c"): "°C",
    ("PowerReading", "voltage_v"): "V",
    ("PowerReading", "current_a"): "A",
    ("PowerReading", "power_w"): "W",
    ("LoadCommand", "power_w"): "W",
    ("TwinPrediction", "temp_c"): "°C",
    ("TwinPrediction", "band_lo_c"): "°C",
    ("TwinPrediction", "band_hi_c"): "°C",
    ("TwinPrediction", "horizon_s"): "s",
    ("Residual", "value"): "°C or W (channel units)",
    ("Residual", "sigma"): "°C or W (channel units)",
    ("Residual", "whitened"): "σ (dimensionless)",
    ("Housekeeping", "params"): "channel-dependent (µs, W, s, dBm)",
    ("Envelope", "t_sample_device_us"): "µs",
    ("Envelope", "t_host_rx_us"): "µs",
    ("Envelope", "t_aligned_us"): "µs",
    ("Envelope", "sync_uncertainty_us"): "µs",
}

_FPGA_APID_UNITS: dict[int, str] = {
    0x210: "temp: 1/128 °C (int16)",
    0x211: "power_mw: 1 mW (uint16)",
    0x220: "value/limit: 1/128 °C or 1 mW (int32)",
    0x221: "mode enum (0..4); reason_code uint16",
    0x230: "heater_duty_q10: Q0.10 (2^-10); uptime_s: 1 s",
    0x240: "status enum (0..2); apid/seq uint16",
    0x260: "echo_us: 1 µs (uint32)",
    0x261: "residual: 1/128 °C (int16); g_pos/g_neg: fixed-point uint32",
    0x270: "samples: raw 32-bit logic-probe words (uint32)",
    0x280: "power_mw: 1 mW (uint16)",
    0x281: "— (empty)",
    0x282: "— (empty)",
    0x283: "value: 1/128 °C (int16) or 1 mW (uint16); t_us: 1 µs (uint32)",
    0x284: "target enum (0..3); bit index uint8",
    0x285: "trigger_mask uint16; pre_samples count",
    0x286: "on: bool uint8 (0/1)",
    0x287: "left_mm/front_mm/right_mm: 1 mm (uint16, 0xFFFF invalid); valid_mask: bits [2:0] {right, front, left}",
}


@dataclass(frozen=True)
class ProtoField:
    """Single field inside a Protobuf message."""

    field_type: str
    name: str
    number: int
    oneof: str = ""


@dataclass(frozen=True)
class FpgaApidRow:
    """Parsed row from fpga/CONTRACTS.md TM/TC APID tables."""

    apid: int
    direction: str
    name: str
    payload: str


def _rel(path: Path) -> str:
    try:
        return path.resolve().relative_to(ROOT).as_posix()
    except ValueError:
        return path.resolve().as_posix()


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _esc(text: str) -> str:
    return text.replace("|", "\\|")


def _fmt_num(x: float) -> str:
    val = float(x)
    return f"{val:.1f}" if val == round(val, 1) else f"{val:g}"


def parse_apids(path: Path) -> tuple[dict[str, int], int]:
    """Parse ``APID_BY_TYPE`` and ``NODE_APID_STEP`` from ``apids.py`` via AST."""
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    apid_by_type: dict[str, int] | None = None
    node_step: int | None = None
    for node in tree.body:
        if isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
            if node.target.id == "APID_BY_TYPE" and node.value is not None:
                apid_by_type = {str(k): int(v) for k, v in ast.literal_eval(node.value).items()}
        elif isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id == "APID_BY_TYPE":
                    apid_by_type = {str(k): int(v) for k, v in ast.literal_eval(node.value).items()}
                elif isinstance(target, ast.Name) and target.id == "NODE_APID_STEP":
                    node_step = int(ast.literal_eval(node.value))
    if apid_by_type is None or node_step is None:
        raise ValueError(f"Could not find APID_BY_TYPE and NODE_APID_STEP in {path}")
    return apid_by_type, node_step


def parse_proto(path: Path) -> tuple[dict[str, list[ProtoField]], dict[str, list[tuple[str, int]]]]:
    """Parse messages and enums from ``proto/zvezda.proto``."""
    messages: dict[str, list[ProtoField]] = {}
    enums: dict[str, list[tuple[str, int]]] = {}

    current_msg: str | None = None
    current_enum: str | None = None
    current_oneof: str = ""

    msg_re = re.compile(r"^message\s+(\w+)\s*\{")
    enum_re = re.compile(r"^enum\s+(\w+)\s*\{")
    oneof_re = re.compile(r"^oneof\s+(\w+)\s*\{")
    field_re = re.compile(r"^(.+?)\s+(\w+)\s*=\s*(\d+)\s*;")
    enum_val_re = re.compile(r"^(\w+)\s*=\s*(\d+)\s*;")

    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.split("//", 1)[0].strip()
        if not line:
            continue
        if current_enum is not None:
            if line == "}":
                current_enum = None
                continue
            m = enum_val_re.match(line)
            if m:
                enums[current_enum].append((m.group(1), int(m.group(2))))
            continue
        if current_msg is not None:
            if line == "}":
                if current_oneof:
                    current_oneof = ""
                else:
                    current_msg = None
                continue
            m_oneof = oneof_re.match(line)
            if m_oneof:
                current_oneof = m_oneof.group(1)
                continue
            m_field = field_re.match(line)
            if m_field:
                messages[current_msg].append(
                    ProtoField(
                        field_type=m_field.group(1).strip(),
                        name=m_field.group(2),
                        number=int(m_field.group(3)),
                        oneof=current_oneof,
                    )
                )
            continue
        m_msg = msg_re.match(line)
        if m_msg:
            current_msg = m_msg.group(1)
            messages[current_msg] = []
            continue
        m_enum = enum_re.match(line)
        if m_enum:
            current_enum = m_enum.group(1)
            enums[current_enum] = []
            continue

    return messages, enums


def _parse_md_table(lines: list[str]) -> list[list[str]]:
    """Parse rows (excluding header and separator) from a contiguous Markdown table."""
    rows: list[list[str]] = []
    for idx, line in enumerate(lines):
        if idx < 2:
            continue
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        rows.append(cells)
    return rows


def _extract_table_after(md_lines: list[str], heading_prefix: str) -> list[list[str]]:
    """Find the first Markdown table following a heading starting with ``heading_prefix``."""
    in_section = False
    table_lines: list[str] = []
    for line in md_lines:
        stripped = line.strip()
        if not in_section:
            if stripped.startswith(heading_prefix):
                in_section = True
            continue
        if stripped.startswith("|"):
            table_lines.append(stripped)
        elif table_lines:
            break
    if not table_lines:
        raise ValueError(f"Markdown table not found under heading {heading_prefix!r}")
    return _parse_md_table(table_lines)


def parse_fpga_contracts(path: Path) -> tuple[list[list[str]], list[FpgaApidRow]]:
    """Parse number formats and TM/TC APID tables from ``fpga/CONTRACTS.md``."""
    lines = path.read_text(encoding="utf-8").splitlines()
    num_formats = _extract_table_after(lines, "## Number formats")
    tm_rows = _extract_table_after(lines, "### FPGA")
    tc_rows = _extract_table_after(lines, "### Host")

    apids: list[FpgaApidRow] = []
    for direction, raw_rows in (("TM", tm_rows), ("TC", tc_rows)):
        for row in raw_rows:
            if len(row) < 3:
                continue
            apid_int = int(row[0], 16)
            apids.append(FpgaApidRow(apid=apid_int, direction=direction, name=row[1], payload=row[2]))
    return num_formats, apids


def _format_proto_fields(msg_name: str, fields: list[ProtoField]) -> tuple[str, str]:
    """Return formatted field summary and units string for a Protobuf message."""
    if not fields:
        return "—", "—"
    field_strs = [f"`{f.field_type} {f.name}` ({f.number})" for f in fields]
    units: list[str] = []
    for f in fields:
        u = _PROTO_FIELD_UNITS.get((msg_name, f.name))
        if u and u not in units:
            units.append(f"`{f.name}`: {u}")
    return "<br>".join(field_strs), "<br>".join(units) if units else "—"


def _render_thermal_tables(
    cfg: dict[str, Any],
    rules: dict[str, Any],
    *,
    title: str,
    rel_path: str,
) -> list[str]:
    """Render thermal node limits and power group tables for one thermal config."""
    th = rules["thermal"]
    pw = rules["power"]
    iso = rules.get("isolation") or {}
    cmd = rules.get("commands") or {}

    yellow_margin = float(th["yellow_margin_c"])
    crit_margin = float(th["critical_margin_c"])
    crit_over = {str(k): float(v) for k, v in (th.get("critical_c") or {}).items()}
    safe_nodes = {str(n) for n in (iso.get("safe_nodes") or ())}
    protected_groups = {str(g) for g in (pw.get("protected_groups") or ())}
    heater_groups = {str(g) for g in (cmd.get("heater_groups") or ())}

    env = cfg.get("environment") or {}
    env_type = str(env.get("type", "unknown"))
    cfg_name = str(cfg.get("name", ""))

    lines: list[str] = [
        f"### {title}",
        "",
        f"Source: `{rel_path}` (`name: {cfg_name}`, `environment.type: {env_type}`).",
        "",
        "#### Thermal Channels",
        "",
        "| Node ID | Channel | Name | Subsystem | Units | Lower Limit | Yellow Limit | Red Limit | Critical Limit | Safe Node |",
        "|---|---|---|---|---|---|---|---|---|---|",
    ]
    inverted_limits: list[tuple[str, float, float]] = []
    for node in cfg.get("nodes", []):
        if "limit_c" not in node:
            continue
        nid = str(node["id"])
        red = float(node["limit_c"])
        lo = node.get("limit_lo_c")
        yellow = red - yellow_margin
        crit = crit_over.get(nid, red + crit_margin)
        if crit < red:
            inverted_limits.append((nid, red, crit))
        crit_note = " (override)" if nid in crit_over else ""
        lines.append(
            f"| `{nid}` | `thermal.{nid}` | {_esc(str(node.get('name', nid)))} | "
            f"`{node.get('subsystem', '')}` | °C | "
            f"{_fmt_num(lo) if lo is not None else '—'} | "
            f"{_fmt_num(yellow)} | {_fmt_num(red)} | {_fmt_num(crit)}{crit_note} | "
            f"{'yes' if nid in safe_nodes else 'no'} |"
        )
    if inverted_limits:
        lines.append("")
        for nid, red, crit in inverted_limits:
            lines.append(
                f"> **Warning:** `{nid}` has **Critical Limit `{_fmt_num(crit)} °C` < "
                f"Red Limit `{_fmt_num(red)} °C`** because `config/fdir/supervisor.yaml:18` "
                f"sets a global override `critical_c: {{{nid}: {_fmt_num(crit)}}}` matching "
                f"`spacecraft.yaml`'s `45.0 °C` red limit (flag for reconciliation in Phase 5)."
            )

    lines += [
        "",
        "#### Power Channels",
        "",
        "| Group ID | Channel | Units | Nominal W | Regulated | Switchable | Protected | Heater Group | Heated Nodes (share) |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    groups_cfg = (cfg.get("power") or {}).get("groups") or {}
    for gid in sorted(groups_cfg):
        g = groups_cfg[gid]
        switchable = g.get("switchable", True) is not False
        protected = (gid in protected_groups) or (not switchable)
        is_heater = gid in heater_groups
        node_shares = ", ".join(f"`{k}` ({_fmt_num(v)})" for k, v in (g.get("nodes") or {}).items())
        lines.append(
            f"| `{gid}` | `power.{gid}` | W (ground) / mW (FPGA) | {_fmt_num(g['nominal_w'])} | "
            f"{'yes' if g.get('regulated') else 'no'} | "
            f"{'yes' if switchable else 'no'} | "
            f"{'yes' if protected else 'no'} | "
            f"{'yes' if is_heater else 'no'} | "
            f"{node_shares or '—'} |"
        )
    lines.append("")
    return lines


def build(
    apids_path: Path = DEFAULT_APIDS,
    proto_path: Path = DEFAULT_PROTO,
    fpga_contracts_path: Path = DEFAULT_FPGA_CONTRACTS,
    spacecraft_path: Path = DEFAULT_SPACECRAFT,
    lab_rig_path: Path = DEFAULT_LAB_RIG,
    rules_path: Path = DEFAULT_RULES,
) -> str:
    """Build the deterministic Markdown telemetry dictionary."""
    apid_by_type, node_step = parse_apids(apids_path)
    messages, enums = parse_proto(proto_path)
    num_formats, fpga_apids = parse_fpga_contracts(fpga_contracts_path)

    spacecraft = yaml.safe_load(spacecraft_path.read_text(encoding="utf-8"))
    lab_rig = yaml.safe_load(lab_rig_path.read_text(encoding="utf-8"))
    rules = yaml.safe_load(rules_path.read_text(encoding="utf-8"))

    # Map Envelope payload field name -> (Protobuf message type, field number).
    envelope_fields = messages.get("Envelope", [])
    payload_by_name = {
        f.name: (f.field_type, f.number)
        for f in envelope_fields
        if f.oneof == "payload"
    }
    missing_proto = set(apid_by_type) - set(payload_by_name)
    if missing_proto:
        raise ValueError(f"APIDs missing from proto Envelope oneof payload: {sorted(missing_proto)}")
    missing_meta = set(apid_by_type) - set(_HOST_APID_META)
    if missing_meta:
        raise ValueError(f"APIDs missing metadata in gen_telemetry_dict.py: {sorted(missing_meta)}")

    source_files = [
        apids_path,
        proto_path,
        fpga_contracts_path,
        spacecraft_path,
        lab_rig_path,
        rules_path,
    ]

    lines: list[str] = [
        "# ZVEZDA Telemetry & Telecommand Dictionary",
        "",
        "Generated by `tools/gen_telemetry_dict.py`. Do not edit by hand.",
        "Regenerate: `python3 tools/gen_telemetry_dict.py` · Check: `python3 tools/gen_telemetry_dict.py --check`",
        "",
        "## Source Inputs (SHA-256)",
        "",
        "| File | SHA-256 |",
        "|---|---|",
    ]
    for src in source_files:
        lines.append(f"| `{_rel(src)}` | `{_sha256(src)}` |")

    lines += [
        "",
        "## 1. Host & Protobuf Space Packet APIDs",
        "",
        "On the wire (`ESP32 <-> host`, `FPGA <-> host`, and internal CCSDS packet framing), every Space Packet follows **CCSDS 133.0-B**:",
        "- **Primary header (6 bytes, big-endian):** version=`0`, packet type (`0`=TM, `1`=TC), secondary-header flag=`1`, 11-bit APID (`0x7FF` = idle), sequence flags=`0b11` (unsegmented), 14-bit sequence count, 16-bit data-length minus 1.",
        "- **Secondary header (8 bytes, big-endian):** on-board time in microseconds (`uint64`, `1 µs` LSB).",
        "- **Payload:** serialized `zvezda.v1.Envelope` (Protobuf, deterministic serialization) for host/ESP32 links; fixed big-endian binary layout for FPGA UART links (§2).",
        "- **Trailer (2 bytes):** CRC-16/CCITT-FALSE (`poly=0x1021`, `init=0xFFFF`, no reflection, no final XOR) over every preceding byte.",
        f"- **Per-node APID step (`NODE_APID_STEP`):** `0x{node_step:03x}` (reserved hook for per-node broker ACLs).",
        "",
        "### Host / Protobuf APID Table",
        "",
        "Parsed from `core/zvezda/ccsds/apids.py` and `proto/zvezda.proto`.",
        "",
        "| APID | Payload Type | Envelope Field | Protobuf Message | Direction / PUS-lite Service | Message Fields | Units |",
        "|---|---|---|---|---|---|---|",
    ]

    for ptype, apid in sorted(apid_by_type.items(), key=lambda kv: kv[1]):
        msg_name, field_num = payload_by_name[ptype]
        direction, service = _HOST_APID_META[ptype]
        fields_str, units_str = _format_proto_fields(msg_name, messages.get(msg_name, []))
        lines.append(
            f"| `0x{apid:03x}` | `{ptype}` | `payload.{ptype}` (`={field_num}`) | "
            f"`{msg_name}` | {_esc(direction)} · {_esc(service)} | "
            f"{_esc(fields_str)} | {_esc(units_str)} |"
        )

    lines += [
        "",
        "### Protobuf Envelope Common Fields & Enums",
        "",
        "Parsed from `proto/zvezda.proto` (`message Envelope` header fields and enums).",
        "",
        "| Field / Enum | Number / Values | Type / Notes | Units |",
        "|---|---|---|---|",
    ]
    for f in envelope_fields:
        if f.oneof:
            continue
        unit = _PROTO_FIELD_UNITS.get(("Envelope", f.name), "—")
        lines.append(f"| `Envelope.{f.name}` | `{f.number}` | `{f.field_type}` | {unit} |")
    for ename, evals in enums.items():
        vals_str = ", ".join(f"`{k}={v}`" for k, v in evals)
        lines.append(f"| `enum {ename}` | {vals_str} | Protobuf enum | — |")

    fpga_apid_range = (
        f"0x{min(r.apid for r in fpga_apids):03X}–0x{max(r.apid for r in fpga_apids):03X}"
        if fpga_apids
        else "none"
    )
    lines += [
        "",
        "**Protocol & APID Interop Warnings:**",
        (
            "- **Mode enum `+1` offset:** Protobuf `enum Mode` reserves `0` for `MODE_UNSPECIFIED` "
            "and encodes `BOOT..SURVIVAL` as `1..5`, whereas FPGA UART frames (`0x221 MODE`, "
            "`0x230 HK`) encode `BOOT..SURVIVAL` as `0..4` (`zvezda.fdir.modes` order). "
            "Bridging code must apply the `+1` / `-1` offset (`proto Mode == fpga_mode + 1`)."
        ),
        (
            f"- **APID collision risk (`NODE_APID_STEP = 0x{node_step:03x}`):** if per-node APID "
            "allocation ever assigns offset `0x200` (node index `2`), host APIDs collide with the "
            "FPGA fixed-layout UART range (`0x200–0x2FF` per `fpga/CONTRACTS.md`) — e.g., "
            "`0x010 (thermal) + 0x200 = 0x210 == FPGA THERMAL` (and `0x211 POWER`, `0x220 EVENT`, "
            "`0x221 MODE`, `0x230 HK`, `0x240 TC_ACK`). Future per-node mappings must skip `0x200–0x2FF`."
        ),
        "",
        f"## 2. FPGA Fixed-Layout UART CCSDS TM/TC APIDs ({fpga_apid_range})",
        "",
        (
            "Parsed from `fpga/CONTRACTS.md` (UART 115200 8N1 default, big-endian network byte order; "
            "contract range `0x200–0x27F` TM, `0x280–0x2FF` TC). "
            "The ground decoder (`core/zvezda/fpga/`) maps FPGA TM frames into `Envelope` messages with `kind=FPGA`. "
            "Per `fpga/CONTRACTS.md` and `fpga/STATUS.md`, bit-exact equivalence between Python golden models, "
            "Verilator/Icarus, and FPGA applies strictly in **deterministic replay-injection mode** "
            "(`SET_INJECT_MODE` + `INJECT_SAMPLE`); live asynchronous sensor inputs are not expected to be bit-exact."
        ),
        "",
        "### FPGA Fixed-Point & Q-Format Number Formats",
        "",
        "| Quantity | Type | LSB / Format | Notes |",
        "|---|---|---|---|",
    ]
    for row in num_formats:
        cells = [_esc(c) for c in row[:4]]
        while len(cells) < 4:
            cells.append("—")
        lines.append(f"| {cells[0]} | `{cells[1]}` | `{cells[2]}` | {cells[3]} |")

    lines += [
        "",
        f"### FPGA TM & TC Packet Table ({fpga_apid_range})",
        "",
        "| APID | Direction | Name | Payload Layout (big-endian) | Units / Q-format / LSB |",
        "|---|---|---|---|---|",
    ]
    for row in fpga_apids:
        if not 0x200 <= row.apid <= 0x2FF:
            raise ValueError(f"Unexpected FPGA APID outside 0x200..0x2FF: 0x{row.apid:03x}")
        if row.apid not in _FPGA_APID_UNITS:
            raise ValueError(
                f"FPGA APID 0x{row.apid:03x} ({row.name}) missing from _FPGA_APID_UNITS"
            )
        units = _FPGA_APID_UNITS[row.apid]
        lines.append(
            f"| `0x{row.apid:03x}` | `{row.direction}` | `{row.name}` | "
            f"{_esc(row.payload)} | {_esc(units)} |"
        )

    lines += [
        "",
        (
            "> **Note:** FPGA `Mode` (`0..4` in `0x221 MODE` and `0x230 HK`) has a **`-1` offset** "
            "relative to Protobuf `enum Mode` (`1..5`); valid FPGA APIDs span `0x200–0x2FF` "
            "(`0x200–0x27F` TM, `0x280–0x2FF` TC) per `fpga/CONTRACTS.md`."
        ),
    ]

    th = rules["thermal"]
    pw = rules["power"]
    pl = rules["plausibility"]
    hb = rules["heartbeat"]
    iso = rules.get("isolation") or {}
    cmd = rules["commands"]
    heater_groups = ", ".join(f"`{g}`" for g in (cmd.get("heater_groups") or []))

    lines += [
        "",
        "## 3. Thermal & Power Channel Dictionary",
        "",
        (
            "Thresholds and channel properties derived from `config/thermal/spacecraft.yaml`, "
            "`config/thermal/lab_rig.yaml`, and `config/fdir/supervisor.yaml`:"
        ),
        f"- **Yellow limit:** `limit_c - yellow_margin_c` (`yellow_margin_c = {_fmt_num(th['yellow_margin_c'])} °C`) -> raises L1 `FDIR_LIMIT_YELLOW` warning.",
        f"- **Red limit:** `limit_c` -> trips L2 `FDIR_LIMIT_RED` + `SAFE` after `persist_s = {_fmt_num(th['persist_s'])} s` (`hysteresis_c = {_fmt_num(th['hysteresis_c'])} °C`).",
        (
            f"- **Critical limit:** per-node `critical_c` override (`{', '.join(f'{k}: {_fmt_num(v)} °C' for k, v in (th.get('critical_c') or {}).items())}`) "
            f"or `limit_c + critical_margin_c` (`critical_margin_c = {_fmt_num(th['critical_margin_c'])} °C`) -> `SURVIVAL`."
        ),
        (
            f"- **Plausibility (L0):** range `[{_fmt_num(pl['range_c'][0])}, {_fmt_num(pl['range_c'][1])}] °C`, "
            f"max rate `{_fmt_num(pl['max_rate_c_per_s'])} °C/s`, "
            f"stuck window `{_fmt_num(pl['stuck_s'])} s` (`>= {int(pl['stuck_min_samples'])}` samples, `eps = {_fmt_num(pl['stuck_eps_c'])} °C`)."
        ),
        f"- **Power overcurrent (L2):** measured > commanded + `{_fmt_num(pw['margin_w'])} W` for `{_fmt_num(pw['persist_s'])} s` -> shed unprotected group + `SAFE`.",
        f"- **Host heartbeat watchdog (L2):** `{hb['param']}` timeout `{_fmt_num(hb['timeout_s'])} s` -> `SAFE`.",
        f"- **Safe nodes (blind -> `SAFE`):** `{', '.join(iso.get('safe_nodes') or [])}`.",
        (
            f"- **Command limits (`commands`):** `commands.max_load_w = {_fmt_num(cmd['max_load_w'])} W` "
            f"(requests above this are always blocked); "
            f"`commands.hazard_load_factor = {_fmt_num(cmd['hazard_load_factor'])}` "
            f"(requests above `nominal_w * {_fmt_num(cmd['hazard_load_factor'])}` or any increase on "
            f"`commands.heater_groups` [{heater_groups}] require ground TC `arm -> execute`)."
        ),
        "",
    ]

    lines += _render_thermal_tables(
        spacecraft,
        rules,
        title="3.1 Spacecraft Orbit Configuration (`orbit` environment)",
        rel_path=_rel(spacecraft_path),
    )
    lines += _render_thermal_tables(
        lab_rig,
        rules,
        title="3.2 Lab Bench Rig Configuration (`lab` environment)",
        rel_path=_rel(lab_rig_path),
    )
    lines += [
        "Note on `lab_rig.yaml` vs `spacecraft.yaml`:",
        "- In `lab_rig.yaml`, `bus_5v` is marked `switchable: false` (the heater board has no switch on the 5 V dummy loads), so FDIR treats it as protected and never caps or sheds it; an overcurrent still triggers `SAFE`.",
        (
            "- **Warning (Phase 5 reconciliation):** in `config/fdir/supervisor.yaml:18`, the global override "
            "`critical_c: {battery: 55.0}` matches `spacecraft.yaml`'s `45 °C` red limit (`45 -> 55 °C`), "
            "but on `lab_rig.yaml` (`limit_c: 60.0` on the battery-emulator resistor) it leaves "
            "**Critical Limit `55.0 °C` < Red Limit `60.0 °C`**. Flagged for reconciliation in Phase 5."
        ),
        "",
    ]

    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--apids", type=Path, default=DEFAULT_APIDS, help="apids.py")
    ap.add_argument("--proto", type=Path, default=DEFAULT_PROTO, help="zvezda.proto")
    ap.add_argument("--fpga-contracts", type=Path, default=DEFAULT_FPGA_CONTRACTS, help="fpga/CONTRACTS.md")
    ap.add_argument("--spacecraft", type=Path, default=DEFAULT_SPACECRAFT, help="spacecraft.yaml")
    ap.add_argument("--lab-rig", type=Path, default=DEFAULT_LAB_RIG, help="lab_rig.yaml")
    ap.add_argument("--rules", type=Path, default=DEFAULT_RULES, help="supervisor.yaml")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT, help="output Markdown path")
    ap.add_argument("--check", action="store_true", help="do not write; exit 1 if --out is stale")
    args = ap.parse_args(argv)

    text = build(
        apids_path=args.apids,
        proto_path=args.proto,
        fpga_contracts_path=args.fpga_contracts,
        spacecraft_path=args.spacecraft,
        lab_rig_path=args.lab_rig,
        rules_path=args.rules,
    )
    if args.check:
        cur = args.out.read_text(encoding="utf-8") if args.out.exists() else ""
        if cur != text:
            print(
                f"{_rel(args.out)} is stale: run python3 tools/gen_telemetry_dict.py",
                file=sys.stderr,
            )
            return 1
        return 0
    args.out.parent.mkdir(parents=True, exist_ok=True)
    if not args.out.exists() or args.out.read_text(encoding="utf-8") != text:
        args.out.write_text(text, encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
