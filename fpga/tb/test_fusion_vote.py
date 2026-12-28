"""cocotb + pytest tests for fpga/rtl/fusion_vote.v against golden.fusion_vote."""
from __future__ import annotations

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge
from common import run_cocotb
from golden.fusion_vote import FusionVote, pack_ranges, unpack_ranges

CLK_PERIOD_NS = 10


async def _drive_step(
    dut,
    model: FusionVote,
    *,
    rst: int = 0,
    in_valid: int = 1,
    sonar_mm: int = 0,
    sonar_valid: int = 0,
    sonar_isolated: int = 0,
    lidar_mm: int = 0,
    lidar_valid: int = 0,
    radar_mm: int = 0,
    radar_valid: int = 0,
) -> tuple[int, int, int, int, int, int]:
    await FallingEdge(dut.clk)
    dut.rst.value = rst
    dut.in_valid.value = in_valid
    dut.sonar_mm.value = sonar_mm
    dut.sonar_valid.value = sonar_valid
    dut.sonar_isolated.value = sonar_isolated
    dut.lidar_mm.value = lidar_mm
    dut.lidar_valid.value = lidar_valid
    dut.radar_mm.value = radar_mm
    dut.radar_valid.value = radar_valid
    await RisingEdge(dut.clk)
    await ReadOnly()

    exp = model.step(
        rst=rst,
        in_valid=in_valid,
        sonar_mm=sonar_mm,
        sonar_valid=sonar_valid,
        sonar_isolated=sonar_isolated,
        lidar_mm=lidar_mm,
        lidar_valid=lidar_valid,
        radar_mm=radar_mm,
        radar_valid=radar_valid,
    )
    got = (
        int(dut.fused_mm.value),
        int(dut.disagree.value),
        int(dut.prox_warn.value),
        int(dut.degraded.value),
        int(dut.blind.value),
        int(dut.out_valid.value),
    )
    assert got == exp, (
        f"fusion_vote mismatch: rst={rst} in_valid={in_valid} "
        f"sonar=({unpack_ranges(sonar_mm, model.n_sectors)}, v={sonar_valid:#x}, iso={sonar_isolated:#x}) "
        f"lidar=({unpack_ranges(lidar_mm, model.n_sectors)}, v={lidar_valid:#x}) "
        f"radar=({unpack_ranges(radar_mm, model.n_sectors)}, v={radar_valid:#x}) -> "
        f"got=(fused={unpack_ranges(got[0], model.n_sectors)}, dis={got[1]:#x}, prox={got[2]:#x}, "
        f"deg={got[3]}, blind={got[4]:#x}, valid={got[5]}), "
        f"exp=(fused={unpack_ranges(exp[0], model.n_sectors)}, dis={exp[1]:#x}, prox={exp[2]:#x}, "
        f"deg={exp[3]}, blind={exp[4]:#x}, valid={exp[5]})"
    )
    return got


@cocotb.test()
async def cocotb_fusion_vote_directed_and_random(dut) -> None:
    n_sectors = int(dut.N_SECTORS.value)
    thresh = int(dut.DISAGREE_THRESH_MM.value)
    prox = int(dut.PROX_WARN_MM.value)
    inv = int(dut.INVALID_MM.value)
    all_mask = (1 << n_sectors) - 1
    model = FusionVote(
        n_sectors=n_sectors,
        disagree_thresh_mm=thresh,
        prox_warn_mm=prox,
        invalid_mm=inv,
    )
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())

    # 1. Reset state: out_valid=0, fused_mm=INVALID_MM, blind=all 1s, flags=0.
    got = await _drive_step(
        dut,
        model,
        rst=1,
        in_valid=1,
        sonar_mm=pack_ranges([100] * n_sectors, n_sectors),
        sonar_valid=all_mask,
    )
    assert got == (pack_ranges([inv] * n_sectors, n_sectors), 0, 0, 0, all_mask, 0)

    # 2. All sensors invalid -> blind=all 1s, fused_mm=INVALID_MM, no warn/disagree/degraded.
    got = await _drive_step(
        dut,
        model,
        in_valid=1,
        sonar_mm=pack_ranges([100] * n_sectors, n_sectors),
        sonar_valid=0,
        sonar_isolated=0,
        lidar_mm=pack_ranges([200] * n_sectors, n_sectors),
        lidar_valid=0,
        radar_mm=pack_ranges([300] * n_sectors, n_sectors),
        radar_valid=0,
    )
    assert got == (pack_ranges([inv] * n_sectors, n_sectors), 0, 0, 0, all_mask, 1)

    if n_sectors == 3 and thresh == 300 and prox == 500:
        # 3. All sensors valid: each sector takes the minimum across sonar, lidar, radar.
        got = await _drive_step(
            dut,
            model,
            sonar_mm=pack_ranges((900, 1200, 1500)),
            sonar_valid=0b111,
            sonar_isolated=0b000,
            lidar_mm=pack_ranges((1000, 800, 1400)),
            lidar_valid=0b111,
            radar_mm=pack_ranges((1100, 1000, 700)),
            radar_valid=0b111,
        )
        assert unpack_ranges(got[0]) == (900, 800, 700)
        assert got[1] == 0b010  # sector 1: |1200 - 800| = 400 > 300
        assert got[2] == 0b000
        assert got[3] == 0
        assert got[4] == 0b000
        assert got[5] == 1

        # 4. in_valid=0 clears out_valid and holds previous data outputs.
        prev_data = got[:5]
        got_hold = await _drive_step(
            dut,
            model,
            in_valid=0,
            sonar_mm=pack_ranges((10, 10, 10)),
            sonar_valid=0b111,
            sonar_isolated=0b111,
            lidar_mm=pack_ranges((5000, 5000, 5000)),
            lidar_valid=0b111,
            radar_mm=pack_ranges((5000, 5000, 5000)),
            radar_valid=0b111,
        )
        assert got_hold == (*prev_data, 0)

        # 5. Sonar isolated excludes bad reading (even < PROX_WARN_MM), clears disagree, raises degraded.
        got = await _drive_step(
            dut,
            model,
            sonar_mm=pack_ranges((100, 120, 2000)),
            sonar_valid=0b111,
            sonar_isolated=0b010,  # front sonar isolated
            lidar_mm=pack_ranges((1000, 1200, 1500)),
            lidar_valid=0b111,
            radar_mm=pack_ranges((1100, 1300, 1600)),
            radar_valid=0b111,
        )
        assert unpack_ranges(got[0]) == (100, 1200, 1500)
        assert got[1] == 0b101  # left and right disagree, front cleared by isolation
        assert got[2] == 0b001  # front bad sonar (120 mm) ignored for prox_warn
        assert got[3] == 1  # degraded asserted
        assert got[4] == 0b000

        # 6. Sonar was the only valid sensor and is isolated -> blind, INVALID_MM, degraded=1.
        got = await _drive_step(
            dut,
            model,
            sonar_mm=pack_ranges((200, 200, 200)),
            sonar_valid=0b001,
            sonar_isolated=0b001,
            lidar_mm=pack_ranges((1000, 1000, 1000)),
            lidar_valid=0b000,
            radar_mm=pack_ranges((1000, 1000, 1000)),
            radar_valid=0b000,
        )
        assert unpack_ranges(got[0]) == (inv, inv, inv)
        assert (got[1], got[2], got[3], got[4]) == (0, 0, 1, 0b111)

        # 7. degraded still asserts when sonar_isolated bit is set even if sonar_valid=0.
        got = await _drive_step(
            dut,
            model,
            sonar_mm=pack_ranges((0, 0, 0)),
            sonar_valid=0b000,
            sonar_isolated=0b100,
            lidar_mm=pack_ranges((800, 800, 800)),
            lidar_valid=0b111,
            radar_mm=pack_ranges((900, 900, 900)),
            radar_valid=0b000,
        )
        assert got[3] == 1
        assert got[4] == 0b000

        # 8. Disagreement boundary: |sonar - lidar| == THRESH (no) vs THRESH + 1 (yes), both signs.
        got = await _drive_step(
            dut,
            model,
            sonar_mm=pack_ranges((1000, 1000 + thresh, 1000)),
            sonar_valid=0b111,
            sonar_isolated=0b000,
            lidar_mm=pack_ranges((1000 + thresh, 1000, 1000 + thresh + 1)),
            lidar_valid=0b111,
            radar_mm=pack_ranges((3000, 3000, 3000)),
            radar_valid=0b111,
        )
        assert got[1] == 0b100  # only right (|1000 - (1000+thresh+1)| = thresh+1) disagrees

        got = await _drive_step(
            dut,
            model,
            sonar_mm=pack_ranges((1000 + thresh + 1, 0, 1000)),
            sonar_valid=0b111,
            sonar_isolated=0b000,
            lidar_mm=pack_ranges((1000, inv, 1000)),
            lidar_valid=0b111,
            radar_mm=pack_ranges((1000, 1000, 5000)),  # radar diff > thresh alone does not disagree
            radar_valid=0b111,
        )
        assert unpack_ranges(got[0]) == (1000, 0, 1000)
        assert got[1] == 0b011  # left (sonar>lidar) and front (0 vs 65535); right stays 0
        assert got[2] == 0b010  # front=0 < PROX_WARN_MM

        # 9. Proximity warning boundary: PROX_WARN_MM - 1 (yes) vs PROX_WARN_MM (no) vs INVALID_MM (no).
        got = await _drive_step(
            dut,
            model,
            sonar_mm=pack_ranges((prox - 1, prox, inv)),
            sonar_valid=0b111,
            sonar_isolated=0b000,
            lidar_mm=pack_ranges((2000, 2000, 2000)),
            lidar_valid=0b000,
            radar_mm=pack_ranges((2000, 2000, 2000)),
            radar_valid=0b000,
        )
        assert unpack_ranges(got[0]) == (prox - 1, prox, inv)
        assert got[2] == 0b001  # active INVALID_MM on right must NOT raise prox_warn
        assert got[4] == 0b000

        # 10. Radar fallback when sonar & lidar are missing or sonar is isolated.
        got = await _drive_step(
            dut,
            model,
            sonar_mm=pack_ranges((50, 50, 50)),
            sonar_valid=0b010,
            sonar_isolated=0b010,
            lidar_mm=pack_ranges((100, 100, 100)),
            lidar_valid=0b000,
            radar_mm=pack_ranges((499, 500, 1234)),
            radar_valid=0b111,
        )
        assert unpack_ranges(got[0]) == (499, 500, 1234)
        assert got[1] == 0b000
        assert got[2] == 0b001
        assert got[3] == 1
        assert got[4] == 0b000

        # 11. Mixed independent sectors in one cycle.
        got = await _drive_step(
            dut,
            model,
            sonar_mm=pack_ranges((10, 50, 2000)),
            sonar_valid=0b110,
            sonar_isolated=0b010,
            lidar_mm=pack_ranges((10, 2000, 1000)),
            lidar_valid=0b100,
            radar_mm=pack_ranges((10, 350, 5000)),
            radar_valid=0b010,
        )
        # left: blind; front: sonar isolated -> radar 350 (prox); right: min(2000,1000)=1000 (disagree)
        assert unpack_ranges(got[0]) == (inv, 350, 1000)
        assert got[1] == 0b100
        assert got[2] == 0b010
        assert got[3] == 1
        assert got[4] == 0b001
    elif n_sectors == 3:
        # Custom-parameter boundary checks (including PROX_WARN_MM == INVALID_MM).
        got = await _drive_step(
            dut,
            model,
            sonar_mm=pack_ranges((1000, 1000 + thresh, 1000)),
            sonar_valid=0b111,
            sonar_isolated=0b000,
            lidar_mm=pack_ranges((1000 + thresh, 1000, 1000 + thresh + 1)),
            lidar_valid=0b111,
            radar_mm=pack_ranges((inv, inv, inv)),
            radar_valid=0b000,
        )
        assert got[1] == 0b100  # only right exceeds custom thresh
        if prox == inv:
            assert got[2] == 0b111

        got = await _drive_step(
            dut,
            model,
            sonar_mm=pack_ranges((inv - 1, inv, 0)),
            sonar_valid=0b111,
            sonar_isolated=0b000,
            lidar_mm=pack_ranges((0, 0, 0)),
            lidar_valid=0b000,
            radar_mm=pack_ranges((0, 0, 0)),
            radar_valid=0b000,
        )
        assert unpack_ranges(got[0]) == (inv - 1, inv, 0)
        if prox == inv:
            assert got[2] == 0b101  # INVALID_MM still suppressed even when PROX_WARN_MM == INVALID_MM
        assert got[4] == 0b000

    # 12. Randomized vectors including boundary values and random rst / in_valid.
    rng = random.Random(20261228 ^ (n_sectors << 4) ^ thresh ^ prox)
    interesting = (
        0,
        1,
        thresh,
        thresh + 1,
        prox - 1 if prox > 0 else 0,
        prox,
        prox + 1 if prox < 0xFFFF else 0xFFFF,
        1000,
        1000 + thresh,
        1000 + thresh + 1,
        0xFFFE,
        inv,
    )

    def _rand_mm() -> int:
        if rng.random() < 0.45:
            return rng.choice(interesting)
        return rng.randrange(0x10000)

    for _ in range(500):
        rst = 1 if rng.random() < 0.03 else 0
        in_valid = 0 if rng.random() < 0.15 else 1
        await _drive_step(
            dut,
            model,
            rst=rst,
            in_valid=in_valid,
            sonar_mm=pack_ranges([_rand_mm() for _ in range(n_sectors)], n_sectors),
            sonar_valid=rng.randrange(1 << n_sectors),
            sonar_isolated=rng.randrange(1 << n_sectors),
            lidar_mm=pack_ranges([_rand_mm() for _ in range(n_sectors)], n_sectors),
            lidar_valid=rng.randrange(1 << n_sectors),
            radar_mm=pack_ranges([_rand_mm() for _ in range(n_sectors)], n_sectors),
            radar_valid=rng.randrange(1 << n_sectors),
        )


def test_fusion_vote_default() -> None:
    run_cocotb(
        module_name="test_fusion_vote",
        sources=["fusion_vote.v"],
        toplevel="fusion_vote",
        testcase="cocotb_fusion_vote_directed_and_random",
    )


def test_fusion_vote_custom_params() -> None:
    run_cocotb(
        module_name="test_fusion_vote",
        sources=["fusion_vote.v"],
        toplevel="fusion_vote",
        parameters={
            "N_SECTORS": 3,
            "DISAGREE_THRESH_MM": 100,
            "PROX_WARN_MM": 0xFFFF,
            "INVALID_MM": 0xFFFF,
        },
        testcase="cocotb_fusion_vote_directed_and_random",
    )


def test_fusion_vote_four_sectors() -> None:
    run_cocotb(
        module_name="test_fusion_vote",
        sources=["fusion_vote.v"],
        toplevel="fusion_vote",
        parameters={"N_SECTORS": 4},
        testcase="cocotb_fusion_vote_directed_and_random",
    )
