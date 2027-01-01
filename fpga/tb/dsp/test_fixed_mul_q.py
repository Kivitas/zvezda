"""fixed_mul_q (and round_sat) against golden.dsp.fixed_mul_q."""
import json
import os
import random
import shutil
import subprocess

import cocotb
import pytest
from cocotb.triggers import Timer

from common import RTL_DIR, run_cocotb
from golden.dsp import fixed_mul_q


@cocotb.test()
async def matches_golden(dut):
    width = int(os.environ["W"])
    frac = int(os.environ["F"])
    lo, hi = -(1 << (width - 1)), (1 << (width - 1)) - 1
    if width <= 8:
        pairs = [(a, b) for a in range(lo, hi + 1) for b in range(lo, hi + 1)]
    else:
        rng = random.Random(1)
        edges = [lo, lo + 1, -16384, -3, -1, 0, 1, 3, 16384, hi - 1, hi]
        pairs = [(a, b) for a in edges for b in edges]
        pairs += [(rng.randint(lo, hi), rng.randint(lo, hi)) for _ in range(20000)]
        # exact rounding ties of both signs: a*b = (m + 1/2) * 2^frac
        for _ in range(2000):
            a = rng.choice([1, -1]) * (1 << rng.randint(0, frac - 1))
            odd = 2 * rng.randint(-64, 63) + 1
            b = odd * ((1 << (frac - 1)) // abs(a))
            if lo <= b <= hi:
                assert (a * b) % (1 << frac) == 1 << (frac - 1)
                pairs.append((a, b))
    for a, b in pairs:
        dut.a.value = a
        dut.b.value = b
        await Timer(1, unit="ns")
        got = dut.p.value.to_signed()
        assert got == fixed_mul_q(a, b, frac, width), f"{a} * {b}: {got}"
    dut._log.info("%d pairs", len(pairs))


@pytest.mark.parametrize("sim", ["icarus", "verilator"])
@pytest.mark.parametrize("width,frac", [(16, 15), (6, 4), (6, 0), (6, 5)])
def test_fixed_mul_q(sim, width, frac):
    run_cocotb("test_fixed_mul_q", ["fixed_mul_q.v", "round_sat.v"], "fixed_mul_q",
               {"WIDTH": width, "FRAC": frac}, simulator=sim,
               extra_env={"W": str(width), "F": str(frac)})


@pytest.mark.skipif(shutil.which("yosys") is None, reason="yosys not installed")
def test_fixed_mul_q_maps_to_sb_mac16(tmp_path):
    stat = tmp_path / "stat.json"
    subprocess.run(
        ["yosys", "-q", "-p",
         f"read_verilog {RTL_DIR}/fixed_mul_q.v {RTL_DIR}/round_sat.v; "
         f"synth_ice40 -dsp -top fixed_mul_q; tee -q -o {stat} stat -json"],
        check=True, timeout=60)
    text = stat.read_text()
    cells = json.loads(text[text.index("{"):])["design"]["num_cells_by_type"]
    assert cells.get("SB_MAC16") == 1, cells
