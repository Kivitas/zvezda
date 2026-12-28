"""cocotb + pytest tests for SEU protection modules against golden.seu."""
from __future__ import annotations

import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, Timer

from common import run_cocotb
from golden.codes import (
    FAULT_TARGET_DUP_B,
    FAULT_TARGET_TMR_A,
    FAULT_TARGET_TMR_B,
    FAULT_TARGET_TMR_C,
)
from golden.seu import DupCompare, FaultInjector, SAT_COUNT_MAX, TmrReg, tmr_vote

CLK_PERIOD_NS = 10


async def _drive_tmr_step(
    dut,
    model: TmrReg,
    rst: int,
    en: int,
    d: int,
    fi_a: int = 0,
    fi_b: int = 0,
    fi_c: int = 0,
) -> tuple[int, int, int, int, int, int]:
    await FallingEdge(dut.clk)
    dut.rst.value = rst
    dut.en.value = en
    dut.d.value = d
    dut.fi_a.value = fi_a
    dut.fi_b.value = fi_b
    dut.fi_c.value = fi_c
    await RisingEdge(dut.clk)
    await ReadOnly()

    exp = model.step(rst=rst, en=en, d=d, fi_a=fi_a, fi_b=fi_b, fi_c=fi_c)
    got = (
        int(dut.voted.value),
        int(dut.reg_a.value),
        int(dut.reg_b.value),
        int(dut.reg_c.value),
        int(dut.mismatch.value),
        int(dut.mismatch_count.value),
    )
    assert got == exp, (
        f"tmr_reg mismatch for rst={rst} en={en} d={d:#x} "
        f"fi=({fi_a:#x},{fi_b:#x},{fi_c:#x}): got={got}, exp={exp}"
    )
    return got


async def _drive_dup_step(
    dut,
    model: DupCompare,
    rst: int,
    en: int,
    a: int,
    b: int,
) -> tuple[int, int]:
    await FallingEdge(dut.clk)
    dut.rst.value = rst
    dut.en.value = en
    dut.a.value = a
    dut.b.value = b
    await RisingEdge(dut.clk)
    await ReadOnly()

    exp = model.step(rst=rst, en=en, a=a, b=b)
    got = (int(dut.mismatch.value), int(dut.mismatch_count.value))
    assert got == exp, (
        f"dup_compare mismatch for rst={rst} en={en} a={a:#x} b={b:#x}: "
        f"got={got}, exp={exp}"
    )
    return got


async def _check_voter_vec(dut, width: int, a: int, b: int, c: int) -> None:
    dut.a.value = a
    dut.b.value = b
    dut.c.value = c
    await Timer(1, unit="ns")
    exp = tmr_vote(a, b, c, width=width)
    got = (
        int(dut.voted.value),
        int(dut.mismatch.value),
        int(dut.err_mask.value),
    )
    assert got == exp, f"tmr_voter({a:#x}, {b:#x}, {c:#x}): got={got}, exp={exp}"


@cocotb.test()
async def cocotb_tmr_voter(dut) -> None:
    width = int(dut.WIDTH.value)
    mask = (1 << width) - 1
    rng = random.Random(202601)

    # All-equal vectors across edge patterns
    for ref in (0, 1, mask, 0x55 & mask, 0xAA & mask, 0x5A & mask, 0xA5 & mask):
        await _check_voter_vec(dut, width, ref, ref, ref)

    # Exhaustive single-bit flips on A, B, and C
    for ref in (0, mask, 0x3C & mask, 0xA5 & mask):
        for bit in range(width):
            flip = 1 << bit
            await _check_voter_vec(dut, width, ref ^ flip, ref, ref)
            assert int(dut.voted.value) == ref
            assert int(dut.mismatch.value) == 1
            assert int(dut.err_mask.value) == 0b001

            await _check_voter_vec(dut, width, ref, ref ^ flip, ref)
            assert int(dut.voted.value) == ref
            assert int(dut.mismatch.value) == 1
            assert int(dut.err_mask.value) == 0b010

            await _check_voter_vec(dut, width, ref, ref, ref ^ flip)
            assert int(dut.voted.value) == ref
            assert int(dut.mismatch.value) == 1
            assert int(dut.err_mask.value) == 0b100

    # All arbitrary single-copy perturbations (for width=8, full 255 diffs)
    if width <= 8:
        ref = 0x96 & mask
        for diff in range(1, 1 << width):
            await _check_voter_vec(dut, width, ref ^ diff, ref, ref)
            assert int(dut.voted.value) == ref
            assert int(dut.mismatch.value) == 1
            assert int(dut.err_mask.value) == 0b001

            await _check_voter_vec(dut, width, ref, ref ^ diff, ref)
            assert int(dut.voted.value) == ref
            assert int(dut.mismatch.value) == 1
            assert int(dut.err_mask.value) == 0b010

            await _check_voter_vec(dut, width, ref, ref, ref ^ diff)
            assert int(dut.voted.value) == ref
            assert int(dut.mismatch.value) == 1
            assert int(dut.err_mask.value) == 0b100

    # Double flips: same bit (majority follows flipped pair, mismatch=1)
    ref = 0x5A & mask
    for bit in range(width):
        flip = 1 << bit
        await _check_voter_vec(dut, width, ref ^ flip, ref ^ flip, ref)
        assert int(dut.voted.value) == (ref ^ flip)
        assert int(dut.mismatch.value) == 1
        assert int(dut.err_mask.value) == 0b100

    # Double flips: different bits (still recovers ref, mismatch=1, flags both)
    if width >= 2:
        await _check_voter_vec(dut, width, ref ^ 0x01, ref ^ 0x02, ref)
        assert int(dut.voted.value) == ref
        assert int(dut.mismatch.value) == 1
        assert int(dut.err_mask.value) == 0b011

    # Triple flip: all three disagree across different bits
    if width >= 3:
        await _check_voter_vec(dut, width, ref ^ 0x01, ref ^ 0x02, ref ^ 0x04)
        assert int(dut.voted.value) == ref
        assert int(dut.mismatch.value) == 1
        assert int(dut.err_mask.value) == 0b111

    # Random triples
    for _ in range(256):
        await _check_voter_vec(
            dut,
            width,
            rng.randrange(1 << width),
            rng.randrange(1 << width),
            rng.randrange(1 << width),
        )


@cocotb.test()
async def cocotb_tmr_reg_scrub(dut) -> None:
    width = int(dut.WIDTH.value)
    reset_val = int(dut.RESET_VAL.value)
    mask = (1 << width) - 1
    model = TmrReg(width=width, reset_val=reset_val, scrub_en=1)
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())

    # Synchronous reset checks RESET_VAL on all 3 copies
    await _drive_tmr_step(dut, model, rst=1, en=0, d=0)
    await _drive_tmr_step(dut, model, rst=1, en=1, d=mask)
    assert model.voted == (reset_val & mask)
    assert model.mismatch == 0
    assert model.mismatch_count == 0

    # Load a known pattern and hold
    pat = 0x5AA5 & mask
    await _drive_tmr_step(dut, model, rst=0, en=1, d=pat)
    await _drive_tmr_step(dut, model, rst=0, en=0, d=0)

    # All-bit single flips on copies A, B, and C: visible for 1 cycle, voted intact, scrubbed next
    for copy_idx in (0, 1, 2):
        for bit in range(width):
            flip = 1 << bit
            fi = [0, 0, 0]
            fi[copy_idx] = flip
            voted, ra, rb, rc, mm, cnt_before = await _drive_tmr_step(
                dut, model, rst=0, en=0, d=0, fi_a=fi[0], fi_b=fi[1], fi_c=fi[2]
            )
            assert voted == pat
            assert mm == 1
            copies = (ra, rb, rc)
            for j in range(3):
                assert copies[j] == (pat ^ flip if j == copy_idx else pat)

            # Next idle cycle scrubs corrupted copy back to voted and increments count
            voted, ra, rb, rc, mm, cnt_after = await _drive_tmr_step(
                dut, model, rst=0, en=0, d=0
            )
            assert (voted, ra, rb, rc, mm) == (pat, pat, pat, pat, 0)
            assert cnt_after == cnt_before + 1

    # Simultaneous write + single-bit flip on copy B
    pat2 = 0xA55A & mask
    voted, ra, rb, rc, mm, _ = await _drive_tmr_step(
        dut, model, rst=0, en=1, d=pat2, fi_b=0x01
    )
    assert (voted, ra, rb, rc, mm) == (pat2, pat2, pat2 ^ 0x01, pat2, 1)
    voted, ra, rb, rc, mm, _ = await _drive_tmr_step(dut, model, rst=0, en=0, d=0)
    assert (voted, ra, rb, rc, mm) == (pat2, pat2, pat2, pat2, 0)

    # Double flip on same bit (A and B): mismatch asserted, majority follows flipped pair
    voted, ra, rb, rc, mm, cnt_b = await _drive_tmr_step(
        dut, model, rst=0, en=0, d=0, fi_a=0x04, fi_b=0x04
    )
    assert voted == (pat2 ^ 0x04)
    assert mm == 1
    assert (ra, rb, rc) == (pat2 ^ 0x04, pat2 ^ 0x04, pat2)
    voted, ra, rb, rc, mm, cnt_a = await _drive_tmr_step(dut, model, rst=0, en=0, d=0)
    assert (voted, ra, rb, rc, mm) == (pat2 ^ 0x04, pat2 ^ 0x04, pat2 ^ 0x04, pat2 ^ 0x04, 0)
    assert cnt_a == cnt_b + 1

    # Double flip on different bits (A bit0, B bit1): voted stays clean, mismatch asserted
    pat3 = 0x3C3C & mask
    await _drive_tmr_step(dut, model, rst=0, en=1, d=pat3)
    voted, ra, rb, rc, mm, _ = await _drive_tmr_step(
        dut, model, rst=0, en=0, d=0, fi_a=0x01, fi_b=0x02
    )
    assert voted == pat3
    assert mm == 1
    assert (ra, rb, rc) == (pat3 ^ 0x01, pat3 ^ 0x02, pat3)
    voted, ra, rb, rc, mm, _ = await _drive_tmr_step(dut, model, rst=0, en=0, d=0)
    assert (voted, ra, rb, rc, mm) == (pat3, pat3, pat3, pat3, 0)

    # Reset clears mismatch_count and restores RESET_VAL
    await _drive_tmr_step(dut, model, rst=1, en=0, d=0)
    assert int(dut.mismatch_count.value) == 0


@cocotb.test()
async def cocotb_tmr_reg_noscrub_sat(dut) -> None:
    width = int(dut.WIDTH.value)
    mask = (1 << width) - 1
    model = TmrReg(width=width, reset_val=int(dut.RESET_VAL.value), scrub_en=0)
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())

    await _drive_tmr_step(dut, model, rst=1, en=0, d=0)
    pat = 0x42 & mask
    await _drive_tmr_step(dut, model, rst=0, en=1, d=pat)

    # Inject a single-bit flip on copy C; with SCRUB_EN=0 it persists and counts every cycle
    await _drive_tmr_step(dut, model, rst=0, en=0, d=0, fi_c=0x08)
    for expected_cnt in range(1, 6):
        voted, ra, rb, rc, mm, cnt = await _drive_tmr_step(dut, model, rst=0, en=0, d=0)
        assert (voted, ra, rb, rc, mm, cnt) == (pat, pat, pat, pat ^ 0x08, 1, expected_cnt)

    # Write scrubs all three copies even when SCRUB_EN=0
    pat_new = 0x99 & mask
    voted, ra, rb, rc, mm, cnt = await _drive_tmr_step(dut, model, rst=0, en=1, d=pat_new)
    assert (voted, ra, rb, rc, mm, cnt) == (pat_new, pat_new, pat_new, pat_new, 0, 6)

    # Inject again and run to 16-bit counter saturation (0xFFFF)
    await _drive_tmr_step(dut, model, rst=0, en=0, d=0, fi_a=0x01)
    # Current count is 6; advance until just before saturation, then verify exact wrap guard
    remaining_to_sat = SAT_COUNT_MAX - model.mismatch_count
    await FallingEdge(dut.clk)
    dut.rst.value = 0
    dut.en.value = 0
    dut.d.value = 0
    dut.fi_a.value = 0
    dut.fi_b.value = 0
    dut.fi_c.value = 0
    # Advance exactly `skip` rising edges and land at ReadOnly after the last one.
    skip = remaining_to_sat - 2
    await Timer((skip - 1) * CLK_PERIOD_NS, unit="ns")
    await RisingEdge(dut.clk)
    await ReadOnly()
    model.mismatch_count += skip
    assert int(dut.mismatch_count.value) == SAT_COUNT_MAX - 2
    assert int(dut.mismatch.value) == 1
    assert int(dut.voted.value) == pat_new

    # Step across the saturation boundary one cycle at a time
    await _drive_tmr_step(dut, model, rst=0, en=0, d=0)
    assert int(dut.mismatch_count.value) == SAT_COUNT_MAX - 1
    await _drive_tmr_step(dut, model, rst=0, en=0, d=0)
    assert int(dut.mismatch_count.value) == SAT_COUNT_MAX
    for _ in range(5):
        await _drive_tmr_step(dut, model, rst=0, en=0, d=0)
        assert int(dut.mismatch_count.value) == SAT_COUNT_MAX

    # Reset clears saturated counter
    await _drive_tmr_step(dut, model, rst=1, en=0, d=0)
    assert int(dut.mismatch_count.value) == 0


@cocotb.test()
async def cocotb_dup_compare(dut) -> None:
    width = int(dut.WIDTH.value)
    mask = (1 << width) - 1
    model = DupCompare(width=width)
    rng = random.Random(202602)
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())

    await _drive_dup_step(dut, model, rst=1, en=0, a=0, b=0)
    await _drive_dup_step(dut, model, rst=1, en=1, a=1, b=2)

    # Equal samples never raise mismatch
    for val in (0, 1, 0x1234 & mask, 0xABCD & mask, mask):
        await _drive_dup_step(dut, model, rst=0, en=1, a=val, b=val)
    assert model.mismatch_count == 0

    # Idle with disagreeing inputs does not flag or increment
    await _drive_dup_step(dut, model, rst=0, en=0, a=0x0001 & mask, b=0x0002 & mask)
    assert model.mismatch == 0
    assert model.mismatch_count == 0

    # Single-bit flips on every bit
    base = 0xA55A & mask
    for bit in range(width):
        await _drive_dup_step(dut, model, rst=0, en=1, a=base, b=base ^ (1 << bit))
        assert model.mismatch == 1
        # Next idle cycle clears mismatch pulse while holding count
        await _drive_dup_step(dut, model, rst=0, en=0, a=base, b=base ^ (1 << bit))
        assert model.mismatch == 0
    assert model.mismatch_count == width

    # Randomized stream against golden model
    for _ in range(100):
        en = rng.randint(0, 1)
        a = rng.randrange(1 << width)
        b = a if rng.random() < 0.5 else rng.randrange(1 << width)
        await _drive_dup_step(dut, model, rst=0, en=en, a=a, b=b)

    # Saturate mismatch_count at 0xFFFF and confirm it holds
    remaining_to_sat = SAT_COUNT_MAX - model.mismatch_count
    await FallingEdge(dut.clk)
    dut.rst.value = 0
    dut.en.value = 1
    dut.a.value = 0x0000
    dut.b.value = 0x0001
    # Advance exactly `skip` rising edges and land at ReadOnly after the last one.
    skip = remaining_to_sat - 2
    await Timer((skip - 1) * CLK_PERIOD_NS, unit="ns")
    await RisingEdge(dut.clk)
    await ReadOnly()
    model.mismatch = 1
    model.mismatch_count += skip
    assert int(dut.mismatch_count.value) == SAT_COUNT_MAX - 2
    assert int(dut.mismatch.value) == 1

    await _drive_dup_step(dut, model, rst=0, en=1, a=0, b=1)
    assert int(dut.mismatch_count.value) == SAT_COUNT_MAX - 1
    await _drive_dup_step(dut, model, rst=0, en=1, a=0, b=1)
    assert int(dut.mismatch_count.value) == SAT_COUNT_MAX
    for _ in range(5):
        await _drive_dup_step(dut, model, rst=0, en=1, a=0, b=1)
        assert int(dut.mismatch_count.value) == SAT_COUNT_MAX

    # Reset clears mismatch and count
    await _drive_dup_step(dut, model, rst=1, en=0, a=0, b=1)
    assert (int(dut.mismatch.value), int(dut.mismatch_count.value)) == (0, 0)


@cocotb.test()
async def cocotb_fault_injector(dut) -> None:
    en_param = int(os.environ.get("FI_EN_EXPECT", "1"))
    tmr_w = int(dut.TMR_WIDTH.value)
    dup_w = int(dut.DUP_WIDTH.value)
    model = FaultInjector(fault_inject_en=en_param, tmr_width=tmr_w, dup_width=dup_w)

    targets = (
        FAULT_TARGET_TMR_A,
        FAULT_TARGET_TMR_B,
        FAULT_TARGET_TMR_C,
        FAULT_TARGET_DUP_B,
        4,
        5,
        255,
    )
    bits = tuple(range(max(tmr_w, dup_w) + 2)) + (63, 255)

    for inj_valid in (0, 1):
        for target in targets:
            for bit_idx in bits:
                dut.inj_valid.value = inj_valid
                dut.inj_target.value = target
                dut.inj_bit.value = bit_idx
                await Timer(1, unit="ns")
                exp = model.eval(inj_valid, target, bit_idx)
                got = (
                    int(dut.fi_tmr_a.value),
                    int(dut.fi_tmr_b.value),
                    int(dut.fi_tmr_c.value),
                    int(dut.fi_dup_b.value),
                )
                assert got == exp, (
                    f"fault_injector(en={en_param}, v={inj_valid}, tgt={target}, "
                    f"bit={bit_idx}): got={got}, exp={exp}"
                )
                if en_param == 0:
                    assert got == (0, 0, 0, 0)


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
def test_tmr_voter(simulator: str) -> None:
    run_cocotb(
        module_name="test_seu",
        sources=["tmr_voter.v"],
        toplevel="tmr_voter",
        parameters={"WIDTH": 8},
        simulator=simulator,
        testcase="cocotb_tmr_voter",
    )


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
@pytest.mark.parametrize("width,reset_val", [(8, 0x5A), (16, 0xA55A)])
def test_tmr_reg_scrub(simulator: str, width: int, reset_val: int) -> None:
    run_cocotb(
        module_name="test_seu",
        sources=["tmr_voter.v", "tmr_reg.v"],
        toplevel="tmr_reg",
        parameters={"WIDTH": width, "RESET_VAL": reset_val, "SCRUB_EN": 1},
        simulator=simulator,
        testcase="cocotb_tmr_reg_scrub",
    )


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
def test_tmr_reg_noscrub_sat(simulator: str) -> None:
    run_cocotb(
        module_name="test_seu",
        sources=["tmr_voter.v", "tmr_reg.v"],
        toplevel="tmr_reg",
        parameters={"WIDTH": 8, "RESET_VAL": 0x00, "SCRUB_EN": 0},
        simulator=simulator,
        testcase="cocotb_tmr_reg_noscrub_sat",
    )


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
def test_dup_compare(simulator: str) -> None:
    run_cocotb(
        module_name="test_seu",
        sources=["dup_compare.v"],
        toplevel="dup_compare",
        parameters={"WIDTH": 16},
        simulator=simulator,
        testcase="cocotb_dup_compare",
    )


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
@pytest.mark.parametrize("fi_en", [1, 0])
def test_fault_injector(simulator: str, fi_en: int) -> None:
    run_cocotb(
        module_name="test_seu",
        sources=["fault_injector.v"],
        toplevel="fault_injector",
        parameters={"FAULT_INJECT_EN": fi_en, "TMR_WIDTH": 16, "DUP_WIDTH": 12},
        simulator=simulator,
        testcase="cocotb_fault_injector",
        extra_env={"FI_EN_EXPECT": str(fi_en)},
    )
