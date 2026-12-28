"""cocotb verification for ZVEZDA DSP RTL blocks against ``golden.dsp``.

Runs on both Icarus Verilog and Verilator via :func:`common.run_cocotb`.
"""
from __future__ import annotations

import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, Timer

from common import run_cocotb
from golden.dsp import (
    Cusum,
    Ewma,
    Fir,
    FLAG_RANGE,
    FLAG_RATE,
    FLAG_STUCK,
    FLAG_VALID,
    Median3,
    Plausibility,
    fixed_mul_q,
    round_shift_sat,
)

INT16_MIN = -32768
INT16_MAX = 32767


def _u_to_s(val: int, width: int) -> int:
    sign = 1 << (width - 1)
    val &= (1 << width) - 1
    return val - (1 << width) if val & sign else val


def _s_to_u(val: int, width: int) -> int:
    return val & ((1 << width) - 1)


async def _reset_dut(dut, cycles: int = 3) -> None:
    dut.rst.value = 1
    dut.in_valid.value = 0
    dut.in_data.value = 0
    dut.out_ready.value = 1
    for _ in range(cycles):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0


async def _drive_stream(
    dut,
    samples: list[int],
    golden_step,
    *,
    extract_out,
    ready_pattern: list[int] | None = None,
    valid_pattern: list[int] | None = None,
    drain_cycles: int = 40,
    max_cycles: int = 2000,
) -> list:
    """Drive an AXI-stream-like DUT, checking bit-exactness and hold stability."""
    expected: list = []
    received: list = []

    idx = 0
    cycle = 0
    in_holding = False
    held_data = 0
    prev_stall_out = None
    drain_left = drain_cycles

    while True:
        if cycle >= max_cycles:
            raise AssertionError(
                f"timeout after {max_cycles} cycles: sent {idx}/{len(samples)}, "
                f"got {len(received)}, expected {len(expected)}"
            )

        out_ready = ready_pattern[cycle % len(ready_pattern)] if ready_pattern else 1
        want_valid = valid_pattern[cycle % len(valid_pattern)] if valid_pattern else 1

        if in_holding:
            in_valid = 1
            in_data = held_data
        elif idx < len(samples) and want_valid:
            in_valid = 1
            in_data = samples[idx]
        else:
            in_valid = 0
            in_data = 0

        dut.out_ready.value = out_ready
        dut.in_valid.value = in_valid
        dut.in_data.value = _s_to_u(in_data, 16)
        await ReadOnly()

        out_valid = int(dut.out_valid.value)
        in_ready = int(dut.in_ready.value)
        cur_out = extract_out(dut)

        if prev_stall_out is not None:
            assert out_valid == 1, f"cycle {cycle}: out_valid dropped while !out_ready"
            assert cur_out == prev_stall_out, (
                f"cycle {cycle}: out data changed while !out_ready: "
                f"{cur_out} != {prev_stall_out}"
            )

        if out_valid and not out_ready:
            prev_stall_out = cur_out
        else:
            prev_stall_out = None

        if out_valid and out_ready:
            assert expected, f"cycle {cycle}: unexpected output {cur_out}"
            exp = expected.pop(0)
            assert cur_out == exp, f"cycle {cycle}: out={cur_out} != golden={exp}"
            received.append(cur_out)

        if in_valid and in_ready:
            expected.append(golden_step(in_data))
            idx += 1
            in_holding = False
        elif in_valid and not in_ready:
            in_holding = True
            held_data = in_data

        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        cycle += 1

        if idx == len(samples) and not expected and not in_holding:
            if out_ready:
                drain_left -= 1
                if drain_left <= 0:
                    break
        else:
            drain_left = drain_cycles

    assert not expected, f"missing outputs: {expected}"
    return received


# ---------------------------------------------------------------------------
# fixed_mul_q
# ---------------------------------------------------------------------------


@cocotb.test()
async def cocotb_fixed_mul_q(dut) -> None:
    vectors: list[tuple[int, int]] = [
        # Zero
        (0, 0),
        (0, 1),
        (0, -1),
        (0, INT16_MAX),
        (0, INT16_MIN),
        (INT16_MAX, 0),
        (INT16_MIN, 0),
        # +/-1
        (1, 1),
        (1, -1),
        (-1, 1),
        (-1, -1),
        (1, INT16_MAX),
        (-1, INT16_MAX),
        (1, INT16_MIN),
        (-1, INT16_MIN),
        # Extremes & saturation
        (INT16_MIN, INT16_MIN),
        (INT16_MIN, INT16_MAX),
        (INT16_MAX, INT16_MIN),
        (INT16_MAX, INT16_MAX),
        (INT16_MIN, -32767),
        (-32767, INT16_MIN),
        (-32767, -32767),
        # Half-away-from-zero ties (positive and negative)
        (16384, 1),    # +0.5 -> +1
        (16384, -1),   # -0.5 -> -1
        (-16384, 1),   # -0.5 -> -1
        (-16384, -1),  # +0.5 -> +1
        (16383, 1),    # just below +0.5 -> 0
        (-16383, 1),   # just above -0.5 -> 0
        (16385, 1),    # just above +0.5 -> +1
        (-16385, 1),   # just below -0.5 -> -1
        (16384, 3),    # +1.5 -> +2
        (-16384, 3),   # -1.5 -> -2
        (256, 192),    # +1.5 -> +2
        (-256, 192),   # -1.5 -> -2
        (128, 128),    # +0.5 -> +1
        (-128, 128),   # -0.5 -> -1
        (2, 8192),     # +0.5 -> +1
        (-2, 8192),    # -0.5 -> -1
        (16384, INT16_MAX),
        (16384, INT16_MIN),
        (-16384, INT16_MAX),
        (-16384, INT16_MIN),
    ]
    rng = random.Random(0x5A7E5DA1)
    vectors.extend(
        (rng.randint(INT16_MIN, INT16_MAX), rng.randint(INT16_MIN, INT16_MAX))
        for _ in range(500)
    )

    for a, b in vectors:
        dut.a.value = _s_to_u(a, 16)
        dut.b.value = _s_to_u(b, 16)
        await Timer(1, unit="ns")
        got = dut.p.value.to_signed()
        exp = fixed_mul_q(a, b, frac=15, width=16)
        assert got == exp, f"fixed_mul_q({a}, {b}): got={got} exp={exp}"


@pytest.mark.parametrize("sim", ["icarus", "verilator"])
def test_fixed_mul_q(sim: str) -> None:
    run_cocotb("test_dsp", ["fixed_mul_q.v", "round_sat.v"], "fixed_mul_q",
               simulator=sim, testcase="cocotb_fixed_mul_q")


# ---------------------------------------------------------------------------
# round_sat
# ---------------------------------------------------------------------------


@cocotb.test()
async def cocotb_round_sat_default(dut) -> None:
    # IN_W=32, OUT_W=16, SHIFT=15
    half = 1 << 14
    vectors = [
        0, 1, -1,
        half - 1, -(half - 1),
        half, -half,
        half + 1, -(half + 1),
        3 * half, -3 * half,
        (32767 << 15) - 1,
        (32767 << 15),
        (32767 << 15) + half - 1,
        (32767 << 15) + half,
        (32767 << 15) + half + 1,
        (32768 << 15),
        (1 << 31) - 1,
        (-32768 << 15) + 1,
        (-32768 << 15),
        (-32768 << 15) - half + 1,
        (-32768 << 15) - half,
        (-32768 << 15) - half - 1,
        -(1 << 31),
    ]
    rng = random.Random(0x5A7E5DA2)
    vectors.extend(rng.randint(-(1 << 31), (1 << 31) - 1) for _ in range(500))

    for d in vectors:
        dut.d.value = _s_to_u(d, 32)
        await Timer(1, unit="ns")
        got = dut.q.value.to_signed()
        exp = round_shift_sat(d, 15, 16)
        assert got == exp, f"round_sat(d={d}, shift=15): got={got} exp={exp}"


@cocotb.test()
async def cocotb_round_sat_passthrough(dut) -> None:
    # IN_W=16, OUT_W=16, SHIFT=0
    vectors = [0, 1, -1, 16384, -16384, INT16_MAX, INT16_MIN]
    rng = random.Random(0x5A7E5DA3)
    vectors.extend(rng.randint(INT16_MIN, INT16_MAX) for _ in range(200))

    for d in vectors:
        dut.d.value = _s_to_u(d, 16)
        await Timer(1, unit="ns")
        got = dut.q.value.to_signed()
        exp = round_shift_sat(d, 0, 16)
        assert got == exp, f"round_sat(d={d}, shift=0): got={got} exp={exp}"


@cocotb.test()
async def cocotb_round_sat_shift1_narrow(dut) -> None:
    # IN_W=18, OUT_W=8, SHIFT=1
    vectors = [
        0, 1, -1, 2, -2, 3, -3, 4, -4, 5, -5,
        253, 254, 255, 256, 257, 1000, (1 << 17) - 1,
        -255, -256, -257, -258, -1000, -(1 << 17),
    ]
    rng = random.Random(0x5A7E5DA4)
    vectors.extend(rng.randint(-(1 << 17), (1 << 17) - 1) for _ in range(200))

    for d in vectors:
        dut.d.value = _s_to_u(d, 18)
        await Timer(1, unit="ns")
        got = dut.q.value.to_signed()
        exp = round_shift_sat(d, 1, 8)
        assert got == exp, f"round_sat(d={d}, shift=1, out=8): got={got} exp={exp}"


@pytest.mark.parametrize("sim", ["icarus", "verilator"])
@pytest.mark.parametrize(
    "params,testcase",
    [
        ({"IN_W": 32, "OUT_W": 16, "SHIFT": 15}, "cocotb_round_sat_default"),
        ({"IN_W": 16, "OUT_W": 16, "SHIFT": 0}, "cocotb_round_sat_passthrough"),
        ({"IN_W": 18, "OUT_W": 8, "SHIFT": 1}, "cocotb_round_sat_shift1_narrow"),
    ],
)
def test_round_sat(sim: str, params: dict, testcase: str) -> None:
    run_cocotb("test_dsp", ["round_sat.v"], "round_sat",
               parameters=params, simulator=sim, testcase=testcase)


# ---------------------------------------------------------------------------
# median3
# ---------------------------------------------------------------------------


@cocotb.test()
async def cocotb_median3(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    model = Median3()

    def _out(d):
        return d.out_data.value.to_signed()

    # All 6 permutations of (-10, 0, 25) starting from clean reset each time
    perms = [
        (-10, 0, 25), (-10, 25, 0),
        (0, -10, 25), (0, 25, -10),
        (25, -10, 0), (25, 0, -10),
    ]
    for p in perms:
        await _reset_dut(dut)
        model.reset()
        got = await _drive_stream(dut, list(p), model.update, extract_out=_out, drain_cycles=4)
        assert got == [p[0], p[0], sorted(p)[1]]

    # Duplicates and signed extremes
    edge_seqs = [
        [5, 5, 5],
        [5, 5, 9],
        [5, 9, 5],
        [9, 5, 5],
        [-5, -5, 1],
        [INT16_MIN, INT16_MAX, 0],
        [INT16_MIN, INT16_MIN, INT16_MAX],
        [INT16_MAX, INT16_MIN, -32767],
        [INT16_MAX, INT16_MAX, INT16_MIN],
    ]
    for seq in edge_seqs:
        await _reset_dut(dut)
        model.reset()
        await _drive_stream(dut, seq, model.update, extract_out=_out, drain_cycles=4)

    # Random stream with backpressure (out_ready=0 multi-cycle stalls) and valid bubbles
    rng = random.Random(0x5A7E5DA5)
    stream = [INT16_MIN, INT16_MAX, INT16_MIN, 0, INT16_MAX]
    stream.extend(rng.randint(INT16_MIN, INT16_MAX) for _ in range(120))
    await _reset_dut(dut)
    model.reset()
    await _drive_stream(
        dut,
        stream,
        model.update,
        extract_out=_out,
        ready_pattern=[1, 0, 0, 0, 1, 1, 0, 1],
        valid_pattern=[1, 1, 0, 1, 1, 1, 0],
        drain_cycles=10,
    )


@pytest.mark.parametrize("sim", ["icarus", "verilator"])
def test_median3(sim: str) -> None:
    run_cocotb("test_dsp", ["median3.v"], "median3", simulator=sim, testcase="cocotb_median3")


# ---------------------------------------------------------------------------
# fir
# ---------------------------------------------------------------------------


def _fir_packed_int(coeffs: list[int]) -> int:
    v = 0
    for k, c in enumerate(coeffs):
        v |= (c & 0xFFFF) << (16 * k)
    return v


FIR_COEFFS_8 = [16384, -8192, 4096, -2048, 1024, 512, -256, 129]
FIR_COEFFS_5 = [16384, 8192, -4096, 2048, -1024]
FIR_COEFFS_4_SAT = [INT16_MAX, INT16_MAX, INT16_MIN, INT16_MIN]


@cocotb.test()
async def cocotb_fir_8(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    model = Fir(FIR_COEFFS_8)

    def _out(d):
        return d.out_data.value.to_signed()

    # Impulse response matches taps: prime delay line with 0, then send -32768 -> -coeff
    await _reset_dut(dut)
    model.reset()
    impulse = [0, INT16_MIN] + [0] * 8
    got = await _drive_stream(dut, impulse, model.update, extract_out=_out, drain_cycles=20)
    assert got[1:9] == [-c for c in FIR_COEFFS_8], f"impulse mismatch: {got[1:9]}"

    # Also positive impulse (16384 = +0.5 -> rounded half away from zero)
    await _reset_dut(dut)
    model.reset()
    await _drive_stream(dut, [0, 16384] + [0] * 8, model.update, extract_out=_out, drain_cycles=20)

    # Step response
    await _reset_dut(dut)
    model.reset()
    await _drive_stream(dut, [0] + [10000] * 10, model.update, extract_out=_out, drain_cycles=20)

    # Random signed stream with backpressure (out_ready=0) and bubbles
    rng = random.Random(0x5A7E5DA6)
    stream = [rng.randint(INT16_MIN, INT16_MAX) for _ in range(40)]
    await _reset_dut(dut)
    model.reset()
    await _drive_stream(
        dut,
        stream,
        model.update,
        extract_out=_out,
        ready_pattern=[0, 0, 0, 1, 1, 0, 0, 1],
        valid_pattern=[1, 1, 0, 1],
        drain_cycles=20,
        max_cycles=3000,
    )


@cocotb.test()
async def cocotb_fir_5_odd(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    model = Fir(FIR_COEFFS_5)

    def _out(d):
        return d.out_data.value.to_signed()

    await _reset_dut(dut)
    model.reset()
    got = await _drive_stream(dut, [0, INT16_MIN] + [0] * 5, model.update,
                              extract_out=_out, drain_cycles=15)
    assert got[1:6] == [-c for c in FIR_COEFFS_5]

    rng = random.Random(0x5A7E5DA7)
    stream = [rng.randint(INT16_MIN, INT16_MAX) for _ in range(30)]
    await _drive_stream(dut, stream, model.update, extract_out=_out,
                        ready_pattern=[1, 0, 0, 1], drain_cycles=15, max_cycles=2000)


@cocotb.test()
async def cocotb_fir_4_sat(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    model = Fir(FIR_COEFFS_4_SAT)

    def _out(d):
        return d.out_data.value.to_signed()

    # Hits positive saturation (+2^31 from (-32768*-32768)*2) and negative saturation
    stream = [
        0,
        INT16_MAX, INT16_MAX, INT16_MIN, INT16_MIN,
        INT16_MIN, INT16_MIN, INT16_MAX, INT16_MAX,
        INT16_MIN, INT16_MIN, INT16_MIN, INT16_MIN,
        INT16_MAX, INT16_MAX, INT16_MAX, INT16_MAX,
        1, -1, 16384, -16384,
    ]
    await _reset_dut(dut)
    model.reset()
    got = await _drive_stream(dut, stream, model.update, extract_out=_out,
                              ready_pattern=[0, 0, 1, 1, 0, 1], drain_cycles=15, max_cycles=2000)
    assert INT16_MAX in got and INT16_MIN in got, f"expected saturation in {got}"


@pytest.mark.parametrize("sim", ["icarus", "verilator"])
@pytest.mark.parametrize(
    "coeffs,testcase",
    [
        (FIR_COEFFS_8, "cocotb_fir_8"),
        (FIR_COEFFS_5, "cocotb_fir_5_odd"),
        (FIR_COEFFS_4_SAT, "cocotb_fir_4_sat"),
    ],
)
def test_fir(sim: str, coeffs: list[int], testcase: str) -> None:
    params = {"N": len(coeffs), "COEFFS": _fir_packed_int(coeffs)}
    run_cocotb("test_dsp", ["fir.v", "round_sat.v"], "fir",
               parameters=params, simulator=sim, testcase=testcase)


# ---------------------------------------------------------------------------
# ewma
# ---------------------------------------------------------------------------


@cocotb.test()
async def cocotb_ewma_alpha(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    model = Ewma(alpha=3277, shift=0, prime=True)

    def _out(d):
        return d.out_data.value.to_signed()

    await _reset_dut(dut)
    model.reset()
    # Step response, negative values, rounding, saturation-boundary extremes
    stream = [0] + [10000] * 15 + [-10000] * 15 + [INT16_MAX] * 10 + [INT16_MIN] * 10
    await _drive_stream(dut, stream, model.update, extract_out=_out, drain_cycles=15)

    # Random stream with backpressure
    rng = random.Random(0x5A7E5DA8)
    rstream = [rng.randint(INT16_MIN, INT16_MAX) for _ in range(60)]
    await _reset_dut(dut)
    model.reset()
    await _drive_stream(
        dut,
        rstream,
        model.update,
        extract_out=_out,
        ready_pattern=[0, 0, 0, 1, 1, 0, 1],
        valid_pattern=[1, 0, 1, 1],
        drain_cycles=15,
    )


@cocotb.test()
async def cocotb_ewma_shift_unprimed(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    model = Ewma(shift=1, prime=False)

    def _out(d):
        return d.out_data.value.to_signed()

    # Rounding ties: unprimed s=0, x=1 -> s=16384 -> +1; then reset, x=-1 -> s=-16384 -> -1
    await _reset_dut(dut)
    model.reset()
    got = await _drive_stream(dut, [1], model.update, extract_out=_out, drain_cycles=10)
    assert got == [1]

    await _reset_dut(dut)
    model.reset()
    got = await _drive_stream(dut, [-1], model.update, extract_out=_out, drain_cycles=10)
    assert got == [-1]

    # Step response, negative values, extremes, backpressure
    stream = [1000] * 12 + [-1000] * 12 + [INT16_MAX] * 8 + [INT16_MIN] * 8
    rng = random.Random(0x5A7E5DA9)
    stream.extend(rng.randint(INT16_MIN, INT16_MAX) for _ in range(50))
    await _reset_dut(dut)
    model.reset()
    await _drive_stream(
        dut,
        stream,
        model.update,
        extract_out=_out,
        ready_pattern=[1, 0, 0, 0, 1],
        drain_cycles=10,
    )


@cocotb.test()
async def cocotb_ewma_max_alpha(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    model = Ewma(alpha=32767, shift=0, prime=False)

    def _out(d):
        return d.out_data.value.to_signed()

    stream = [
        INT16_MAX, INT16_MAX, INT16_MIN, INT16_MIN,
        INT16_MAX, INT16_MIN, INT16_MAX, 0, -1, 1,
        INT16_MIN, INT16_MAX, INT16_MAX, INT16_MAX,
    ]
    await _reset_dut(dut)
    model.reset()
    got = await _drive_stream(
        dut,
        stream,
        model.update,
        extract_out=_out,
        ready_pattern=[0, 0, 1, 1, 0, 1],
        drain_cycles=15,
    )
    assert INT16_MAX in got and INT16_MIN in got


@pytest.mark.parametrize("sim", ["icarus", "verilator"])
@pytest.mark.parametrize(
    "params,testcase",
    [
        ({"ALPHA": 3277, "SHIFT": 0, "PRIME": 1}, "cocotb_ewma_alpha"),
        ({"ALPHA": 3277, "SHIFT": 1, "PRIME": 0}, "cocotb_ewma_shift_unprimed"),
        ({"ALPHA": 32767, "SHIFT": 0, "PRIME": 0}, "cocotb_ewma_max_alpha"),
    ],
)
def test_ewma(sim: str, params: dict, testcase: str) -> None:
    run_cocotb("test_dsp", ["ewma.v", "round_sat.v"], "ewma",
               parameters=params, simulator=sim, testcase=testcase)


# ---------------------------------------------------------------------------
# plausibility
# ---------------------------------------------------------------------------


@cocotb.test()
async def cocotb_plausibility(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    model = Plausibility(lo=-1000, hi=1000, max_delta=200, stuck_n=4)

    def _out(d):
        return (d.out_data.value.to_signed(), int(d.out_flags.value))

    stream = [
        # Initial out-of-range samples must NOT set ref
        -1001, 1001, INT16_MIN, INT16_MAX,
        # First in-range sample (even near HI) must be valid
        900,
        # Exact HI boundary, delta = 100 <= 200 -> valid
        1000,
        # Range fail high must NOT update ref
        1001,
        # Delta from 1000 is 200 == MAX_DELTA -> valid
        800,
        # Rate fail (delta = 201) -> FLAG_RATE, updates ref to 599
        599,
        # Delta from 599 is 200 -> valid (proves rate-failed sample updated ref)
        399,
        # Exact LO boundary (jump > 200 -> FLAG_RATE)
        -1000,
        # Range fail low must NOT update ref
        -1001,
        # Delta from -1000 is 100 -> valid
        -900,
        # Stuck run of 3 at x=100 (1st is rate fail from -900)
        100, 100, 100,
        # Range-failed samples in the middle of a stuck run MUST NOT reset run or ref
        -1001, 1001, INT16_MIN, INT16_MAX,
        # 4th identical in-range sample MUST trigger FLAG_STUCK
        100,
        # Stays stuck
        100,
        # Range fail still returns FLAG_RANGE, leaves ref=100 and run intact
        1500,
        # Still stuck on 100
        100,
        # Rate fail compared against 100 (NOT 1500): delta = 201 -> FLAG_RATE, clears stuck
        301,
        # Back to normal valid after change
        302,
    ]
    await _reset_dut(dut)
    model.reset()
    got = await _drive_stream(dut, stream, lambda x: (x, model.update(x)),
                              extract_out=_out, drain_cycles=5)

    # Explicit semantic spot checks for the key contract rules
    assert got[0][1] == FLAG_RANGE
    assert got[4][1] == FLAG_VALID
    assert got[5][1] == FLAG_VALID
    assert got[6][1] == FLAG_RANGE
    assert got[7][1] == FLAG_VALID
    assert got[8][1] == FLAG_RATE
    assert got[9][1] == FLAG_VALID
    assert got[20] == (100, FLAG_STUCK), f"range fail broke stuck run: {got[20]}"
    assert got[24] == (301, FLAG_RATE), f"range fail corrupted rate ref: {got[24]}"
    assert got[25] == (302, FLAG_VALID)

    # Random stress vector with backpressure and valid bubbles
    rng = random.Random(0x5A7E5DAA)
    rstream = [rng.choice([100, 100, 100, -1001, 1001, 0, rng.randint(-1500, 1500)])
               for _ in range(150)]
    await _reset_dut(dut)
    model.reset()
    await _drive_stream(
        dut,
        rstream,
        lambda x: (x, model.update(x)),
        extract_out=_out,
        ready_pattern=[1, 0, 0, 0, 1, 1, 0, 1],
        valid_pattern=[1, 1, 0, 1, 1],
        drain_cycles=10,
    )


@pytest.mark.parametrize("sim", ["icarus", "verilator"])
def test_plausibility(sim: str) -> None:
    params = {"LO": -1000, "HI": 1000, "MAX_DELTA": 200, "STUCK_N": 4}
    run_cocotb("test_dsp", ["plausibility.v"], "plausibility",
               parameters=params, simulator=sim, testcase="cocotb_plausibility")


# ---------------------------------------------------------------------------
# cusum_detector
# ---------------------------------------------------------------------------


@cocotb.test()
async def cocotb_cusum_no_reset_gw17(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    model = Cusum(k=32, h=305, reset_on_alarm=False, g_width=17)

    def _out(d):
        return (
            int(d.out_channel.value),
            int(d.out_flags.value),
            d.out_residual.value.to_signed(),
            int(d.out_g_pos.value),
            int(d.out_g_neg.value),
        )

    def _step(x: int):
        flags, res, gp, gn = model.update(x)
        return (5, flags, res, gp, gn)

    g_max = (1 << 17) - 1
    stream = [
        # Threshold boundary: x=132 -> pos=100; 232->300; 37->305 (no alarm); 33->306 (alarm!)
        132, 232, 37, 33,
        # Stays alarmed while RESET_ON_ALARM=0
        32,
        # Saturate g_pos at 2^17 - 1 using INT16_MAX
        INT16_MAX, INT16_MAX, INT16_MAX, INT16_MAX, INT16_MAX, INT16_MAX,
        # Drop g_pos back to 0 and simultaneously drive g_neg over H and into saturation
        INT16_MIN, INT16_MIN, INT16_MIN, INT16_MIN, INT16_MIN, INT16_MIN,
        # Recover back to 0
        32, 32, 32, 32, 32,
    ]
    await _reset_dut(dut)
    model.reset()
    got = await _drive_stream(dut, stream, _step, extract_out=_out, drain_cycles=5)

    assert got[2] == (5, 0x00, 37, 305, 0)
    assert got[3] == (5, 0x01, 33, 306, 0)
    assert got[4] == (5, 0x01, 32, 306, 0)
    assert got[9][3] == g_max and (got[9][1] & 0x01)
    assert got[16][4] == g_max and (got[16][1] & 0x02)

    # Random stress vector with signed extremes and backpressure
    rng = random.Random(0x5A7E5DAB)
    rstream = [rng.choice([INT16_MIN, INT16_MAX, 0, rng.randint(-500, 500)])
               for _ in range(120)]
    await _reset_dut(dut)
    model.reset()
    await _drive_stream(
        dut,
        rstream,
        _step,
        extract_out=_out,
        ready_pattern=[0, 0, 0, 1, 1, 0, 1],
        valid_pattern=[1, 0, 1, 1, 1],
        drain_cycles=10,
    )


@cocotb.test()
async def cocotb_cusum_reset_gw32(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    model = Cusum(k=32, h=305, reset_on_alarm=True, g_width=32)

    def _out(d):
        return (
            int(d.out_channel.value),
            int(d.out_flags.value),
            d.out_residual.value.to_signed(),
            int(d.out_g_pos.value),
            int(d.out_g_neg.value),
        )

    def _step(x: int):
        flags, res, gp, gn = model.update(x)
        return (2, flags, res, gp, gn)

    stream = [
        # Positive alarm: output shows 306, next sample starts from g_pos=0
        338, 100,
        # Negative drift alarm (also verify g_pos=68 is NOT reset by g_neg alarm)
        -338, -50,
        # Signed extremes: INT16_MAX triggers pos alarm and resets; INT16_MIN triggers neg alarm
        INT16_MAX, 33, INT16_MIN, -33,
    ]
    await _reset_dut(dut)
    model.reset()
    got = await _drive_stream(dut, stream, _step, extract_out=_out, drain_cycles=5)

    assert got[0] == (2, 0x01, 338, 306, 0)
    assert got[1] == (2, 0x00, 100, 68, 0)
    assert got[2] == (2, 0x02, -338, 0, 306)
    assert got[3] == (2, 0x00, -50, 0, 18)

    # Random stress vector with backpressure
    rng = random.Random(0x5A7E5DAC)
    rstream = [rng.choice([INT16_MIN, INT16_MAX, rng.randint(-600, 600)]) for _ in range(120)]
    await _reset_dut(dut)
    model.reset()
    await _drive_stream(
        dut,
        rstream,
        _step,
        extract_out=_out,
        ready_pattern=[1, 0, 0, 1, 0, 1],
        valid_pattern=[1, 1, 0, 1],
        drain_cycles=10,
    )


@cocotb.test()
async def cocotb_cusum_reset_sat_gw17(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    model = Cusum(k=0, h=50000, reset_on_alarm=True, g_width=17)

    def _out(d):
        return (
            int(d.out_channel.value),
            int(d.out_flags.value),
            d.out_residual.value.to_signed(),
            int(d.out_g_pos.value),
            int(d.out_g_neg.value),
        )

    def _step(x: int):
        flags, res, gp, gn = model.update(x)
        return (1, flags, res, gp, gn)

    # Single-step signed extremes, then alarm and verify reset to 0
    stream = [INT16_MAX, INT16_MAX, 10, INT16_MIN, INT16_MIN, -10]
    await _reset_dut(dut)
    model.reset()
    got = await _drive_stream(dut, stream, _step, extract_out=_out,
                              ready_pattern=[0, 0, 1, 1], drain_cycles=5)
    assert got[1][1] == 0x01 and got[1][3] == 65534
    assert got[2][1] == 0x00 and got[2][3] == 10
    assert got[4][1] == 0x02 and got[4][4] == 65536
    assert got[5][1] == 0x00 and got[5][4] == 10


@pytest.mark.parametrize("sim", ["icarus", "verilator"])
@pytest.mark.parametrize(
    "params,testcase",
    [
        ({"CHANNEL": 5, "K": 32, "H": 305, "RESET_ON_ALARM": 0, "G_W": 17},
         "cocotb_cusum_no_reset_gw17"),
        ({"CHANNEL": 2, "K": 32, "H": 305, "RESET_ON_ALARM": 1, "G_W": 32},
         "cocotb_cusum_reset_gw32"),
        ({"CHANNEL": 1, "K": 0, "H": 50000, "RESET_ON_ALARM": 1, "G_W": 17},
         "cocotb_cusum_reset_sat_gw17"),
    ],
)
def test_cusum_detector(sim: str, params: dict, testcase: str) -> None:
    run_cocotb("test_dsp", ["cusum_detector.v"], "cusum_detector",
               parameters=params, simulator=sim, testcase=testcase)
