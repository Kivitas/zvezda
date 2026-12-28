"""Tests for the generated telemetry dictionary and tools/gen_telemetry_dict.py."""
from __future__ import annotations

import hashlib
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
GEN_SCRIPT = ROOT / "tools" / "gen_telemetry_dict.py"
DOC_PATH = ROOT / "docs" / "telemetry-dictionary.md"


def test_telemetry_dict_check_exits_zero() -> None:
    """Committed docs/telemetry-dictionary.md matches tools/gen_telemetry_dict.py --check."""
    r = subprocess.run(
        [sys.executable, str(GEN_SCRIPT), "--check"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert r.returncode == 0, r.stdout + r.stderr


def test_telemetry_dict_check_detects_stale_output(tmp_path: Path) -> None:
    """--check exits 1 when the target dictionary file is missing or stale."""
    stale = tmp_path / "telemetry-dictionary.md"
    stale.write_text("# stale\n", encoding="utf-8")
    r = subprocess.run(
        [sys.executable, str(GEN_SCRIPT), "--check", "--out", str(stale)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert r.returncode == 1
    assert "stale" in r.stderr


def test_telemetry_dict_deterministic_generation(tmp_path: Path) -> None:
    """Running the generator twice produces byte-identical output."""
    out1 = tmp_path / "dict1.md"
    out2 = tmp_path / "dict2.md"
    for out in (out1, out2):
        r = subprocess.run(
            [sys.executable, str(GEN_SCRIPT), "--out", str(out)],
            capture_output=True,
            text=True,
            check=False,
        )
        assert r.returncode == 0, r.stderr
    assert out1.read_bytes() == out2.read_bytes()
    assert out1.read_text(encoding="utf-8") == DOC_PATH.read_text(encoding="utf-8")


def test_telemetry_dict_contains_key_sections_apids_units_and_limits() -> None:
    """Verify required sections, APIDs, units, limits, and SHA-256 hashes are present."""
    text = DOC_PATH.read_text(encoding="utf-8")

    # Key sections
    for section in (
        "## Source Inputs (SHA-256)",
        "## 1. Host & Protobuf Space Packet APIDs",
        "## 2. FPGA Fixed-Layout UART CCSDS TM/TC APIDs (0x210–0x287)",
        "### FPGA TM & TC Packet Table (0x210–0x287)",
        "## 3. Thermal & Power Channel Dictionary",
        "### 3.1 Spacecraft Orbit Configuration",
        "### 3.2 Lab Bench Rig Configuration",
    ):
        assert section in text

    # Source SHA-256 hashes
    for rel in (
        "core/zvezda/ccsds/apids.py",
        "proto/zvezda.proto",
        "fpga/CONTRACTS.md",
        "config/thermal/spacecraft.yaml",
        "config/thermal/lab_rig.yaml",
        "config/fdir/supervisor.yaml",
    ):
        digest = hashlib.sha256((ROOT / rel).read_bytes()).hexdigest()
        assert rel in text
        assert digest in text

    # Host / Protobuf Space Packet APIDs & fields
    for token in (
        "`0x010`",
        "`0x011`",
        "`0x020`",
        "`0x021`",
        "`0x030`",
        "`0x040`",
        "`0x050`",
        "`0x100`",
        "`0x101`",
        "`0x102`",
        "`ThermalReading`",
        "`PowerReading`",
        "`LoadCommand`",
        "`TwinPrediction`",
        "`Residual`",
        "`Event`",
        "`ModeChange`",
        "`Housekeeping`",
        "`TcReport`",
        "`IncidentNotice`",
        "`Envelope.t_aligned_us`",
    ):
        assert token in text

    # FPGA TM/TC APIDs 0x210..0x287 & fixed-point units/formats
    for token in (
        "`0x210`",
        "`0x211`",
        "`0x220`",
        "`0x221`",
        "`0x230`",
        "`0x240`",
        "`0x260`",
        "`0x261`",
        "`0x270`",
        "`0x280`",
        "`0x281`",
        "`0x282`",
        "`0x283`",
        "`0x284`",
        "`0x285`",
        "`0x286`",
        "`0x287`",
        "1/128 °C",
        "1 mW",
        "1 µs",
        "Q1.15",
        "`2^-15`",
    ):
        assert token in text

    # Thermal & power limits and switchable/protected flags
    # Spacecraft battery: limit_c=45.0 -> yellow=35.0, red=45.0, critical=55.0 (override)
    assert "| `battery` | `thermal.battery` | Battery pack | `power` | °C | 0.0 | 35.0 | 45.0 | 55.0 (override) | yes |" in text
    # Spacecraft regulator: limit_c=100.0 -> yellow=90.0, red=100.0, critical=115.0
    assert "| `regulator` | `thermal.regulator` | DC/DC regulator | `power` | °C | -40.0 | 90.0 | 100.0 | 115.0 | no |" in text
    # Lab rig bus_5v: switchable=no, protected=yes
    assert "| `bus_5v` | `power.bus_5v` | W (ground) / mW (FPGA) | 2.0 | yes | no | yes | no |" in text
    # Protected bus_3v3 and heater_1
    assert "| `bus_3v3` | `power.bus_3v3` | W (ground) / mW (FPGA) | 0.8 | yes | yes | yes | no |" in text
    assert "| `heater_1` | `power.heater_1` | W (ground) / mW (FPGA) | 0.0 | no | yes | no | yes |" in text

    # Protocol / APID interop warnings and command limits
    for token in (
        "Mode enum `+1` offset",
        "`0..4`",
        "`1..5`",
        "APID collision risk (`NODE_APID_STEP = 0x100`)",
        "`0x010 (thermal) + 0x200 = 0x210 == FPGA THERMAL`",
        "`commands.max_load_w = 10.0 W`",
        "`commands.hazard_load_factor = 1.5`",
        (
            "| `battery` | `thermal.battery` | Battery emulator resistor | "
            "`power` | °C | 0.0 | 50.0 | 60.0 | 75.0 | yes |"
        ),
    ):
        assert token in text
    assert "flag for reconciliation" not in text
    assert "supervisor.yaml:18" not in text


def test_telemetry_dict_fails_loudly_on_unmapped_or_out_of_range_fpga_apid(tmp_path: Path) -> None:
    """Generator must fail loudly for unmapped FPGA APIDs in 0x200..0x2FF or APIDs outside range."""
    contracts_src = (ROOT / "fpga" / "CONTRACTS.md").read_text(encoding="utf-8")

    unmapped = tmp_path / "CONTRACTS_unmapped.md"
    unmapped.write_text(
        contracts_src.replace(
            "| 0x210 | THERMAL |",
            "| 0x250 | UNMAPPED_TEST | empty |\n| 0x210 | THERMAL |",
        ),
        encoding="utf-8",
    )
    r_unmapped = subprocess.run(
        [sys.executable, str(GEN_SCRIPT), "--fpga-contracts", str(unmapped), "--out", str(tmp_path / "o1.md")],
        capture_output=True,
        text=True,
        check=False,
    )
    assert r_unmapped.returncode != 0
    assert "missing from _FPGA_APID_UNITS" in r_unmapped.stderr

    out_of_range = tmp_path / "CONTRACTS_oor.md"
    out_of_range.write_text(
        contracts_src.replace(
            "| 0x210 | THERMAL |",
            "| 0x1FF | OOR_TEST | empty |\n| 0x210 | THERMAL |",
        ),
        encoding="utf-8",
    )
    r_oor = subprocess.run(
        [
            sys.executable,
            str(GEN_SCRIPT),
            "--fpga-contracts",
            str(out_of_range),
            "--out",
            str(tmp_path / "o2.md"),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert r_oor.returncode != 0
    assert "outside 0x200..0x2FF" in r_oor.stderr
