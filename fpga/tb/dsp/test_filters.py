"""median3, fir and ewma against their golden models, with and without backpressure."""
import json
import os
import random

import cocotb
import pytest

from common import run_cocotb
from dsp_stream import INT16_EDGES, rand_int16, reset, start, stream
from golden.dsp import Ewma, Fir, Median3


def _model():
    kind, args = json.loads(os.environ["MODEL"])
    return {"median3": Median3, "fir": Fir, "ewma": Ewma}[kind](**args), kind, args


def _vectors(rng: random.Random, n: int, taps: int) -> list[int]:
    v = [rand_int16(rng) for _ in range(n)]
    for e in (32767, -32768):  # long full-scale runs, then full-scale steps
        v += [e] * (taps + 4)
    v += [32767, -32768] * (taps + 2)
    v += INT16_EDGES
    # slow ramp around zero exercises rounding of small states
    v += list(range(-20, 21)) + [1] * 40 + [-1] * 40
    return v


def _read(dut) -> int:
    return dut.out_data.value.to_signed()


@cocotb.test()
async def matches_golden(dut):
    model, _, args = _model()
    taps = len(args.get("coeffs", [0, 0, 0]))
    await start(dut)
    n = int(os.environ.get("NSAMPLES", "600"))
    for seed, (p_valid, p_ready) in enumerate([(1.0, 1.0), (0.5, 0.3), (1.0, 0.1), (0.2, 1.0)]):
        model.reset()
        await reset(dut)  # also checks that reset clears the history
        samples = _vectors(random.Random(seed), n, taps)
        if seed % 2:
            samples.reverse()  # a different priming sample
        got, _ = await stream(dut, samples, _read, p_valid=p_valid, p_ready=p_ready, seed=seed)
        want = [model.update(x) for x in samples]
        bad = next((i for i, (g, w) in enumerate(zip(got, want)) if g != w), None)
        assert bad is None, f"run {seed}: sample {bad}: {got[bad]} != {want[bad]}"


@cocotb.test()
async def throughput(dut):
    _, kind, args = _model()
    await start(dut)
    n = 50
    _, cycles = await stream(dut, [100] * n, _read)
    per = {"median3": 1,
           "fir": len(args.get("coeffs", [])) + 2,
           "ewma": 3 if args.get("shift") else 4}[kind]
    assert cycles <= n * per + 6, f"{cycles} cycles for {n} samples"


def _run(sim, kind, rtl, params, args):
    run_cocotb("test_filters", [rtl, "round_sat.v"] if kind != "median3" else [rtl], kind, params,
               simulator=sim, extra_env={"MODEL": json.dumps([kind, args])})


SIMS = ["icarus", "verilator"]


@pytest.mark.parametrize("sim", SIMS)
def test_median3(sim):
    _run(sim, "median3", "median3.v", {}, {})


_RNG = random.Random(7)
FIR_SETS = {
    "default_ma8": [4096] * 8,
    "saturating8": [32767] * 8,
    "negative8": [-32768] * 8,           # worst-case accumulator magnitude
    "ties2": [16384, -16384],            # every odd difference is a rounding tie
    "random5": [_RNG.randint(-32768, 32767) for _ in range(5)],
    "random16": [_RNG.randint(-6000, 6000) for _ in range(16)],
}


@pytest.mark.parametrize("sim", SIMS)
@pytest.mark.parametrize("name", list(FIR_SETS))
def test_fir(sim, name):
    coeffs = FIR_SETS[name]
    params = {} if name == "default_ma8" else {"N": len(coeffs), "COEFFS": Fir(coeffs).packed_coeffs()}
    _run(sim, "fir", "fir.v", params, {"coeffs": coeffs})


EWMA_SETS = {
    "default": ({}, {}),
    "alpha_max": ({"ALPHA": 32767}, {"alpha": 32767}),
    "alpha_min": ({"ALPHA": 1}, {"alpha": 1}),
    "half_noprime": ({"ALPHA": 16384, "PRIME": 0}, {"alpha": 16384, "prime": False}),
    "shift1": ({"SHIFT": 1}, {"shift": 1}),
    "shift4_noprime": ({"SHIFT": 4, "PRIME": 0}, {"shift": 4, "prime": False}),
    "shift15": ({"SHIFT": 15}, {"shift": 15}),
}


@pytest.mark.parametrize("sim", SIMS)
@pytest.mark.parametrize("name", list(EWMA_SETS))
def test_ewma(sim, name):
    params, args = EWMA_SETS[name]
    _run(sim, "ewma", "ewma.v", params, args)
