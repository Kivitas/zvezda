"""Lab-rig hardware configs agree with each other and with the heater board design."""
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]


def _y(rel: str) -> dict:
    return yaml.safe_load((ROOT / rel).read_text(encoding="utf-8"))


def test_heater_supply_and_resistance_match_board_and_virtual_rig():
    """Board: 12 V into R1+R2 = 2 x 10 ohm in series; 5 W clamp = about 69 % duty."""
    node, rig = _y("config/hw/node1.yaml"), _y("config/hw/virtual_rig.yaml")
    h = node["heater"]
    assert h["supply_v"] == 12.0 and h["resistance_ohm"] == pytest.approx(20.0, abs=1.0)
    assert rig["power"]["rails_v"][h["group"]] == h["supply_v"]
    assert rig["heater_max_w"] == h["max_w"] == 5.0
    full_w = h["supply_v"] ** 2 / h["resistance_ohm"]
    assert h["max_w"] / full_w == pytest.approx(0.694, abs=0.02)


def test_virtual_rig_thermal_fuse_matches_board():
    assert _y("config/hw/virtual_rig.yaml")["thermal_fuse_c"] == 102.0   # TF1, hardware/heater_board


def test_lab_rig_bus_5v_is_not_switchable():
    assert _y("config/thermal/lab_rig.yaml")["power"]["groups"]["bus_5v"]["switchable"] is False


def test_generated_hw_header_is_up_to_date():
    r = subprocess.run([sys.executable, str(ROOT / "firmware/tools/gen_hw_config.py"), "--check"],
                       capture_output=True, text=True, check=False)
    assert r.returncode == 0, r.stdout + r.stderr
