"""plausibility.v against golden.dsp.Plausibility."""
import json
import os
import random

import cocotb
import pytest

from common import run_cocotb
from dsp_stream import rand_int16, reset, start, stream
from golden.dsp import FLAG_RANGE, FLAG_RATE, FLAG_STUCK, FLAG_VALID, Plausibility

DEFAULTS = dict(lo=-12800, hi=19200, max_delta=1280, stuck_n=300)


def _cfg() -> dict:
    return DEFAULTS | json.loads(os.environ["CFG"])


def _read(dut):
    return dut.out_data.value.to_signed(), int(dut.out_flags.value)


def _clip(v: int) -> int:
    return max(-32768, min(32767, v))


def _samples(rng: random.Random, c: dict, n: int) -> list[int]:
    """Random walk with jumps at the limits, excursions out of range and constant runs."""
    lo, hi, d, sn = c["lo"], c["hi"], c["max_delta"], c["stuck_n"]
    out: list[int] = []
    x = 0
    while len(out) < n:
        r = rng.random()
        if r < 0.35:
            x = _clip(x + rng.choice([-1, 1]) * rng.choice([0, 1, d - 1, d, d + 1]))
            out.append(x)
        elif r < 0.50:
            x = _clip(rng.choice([lo, hi]) + rng.randint(-2, 2))
            out.append(x)
        elif r < 0.62:  # glitch or burst that must not move the reference
            out += [_clip(rng.choice([lo - 1, hi + 1, -32768, 32767, lo - 500, hi + 500]))
                    for _ in range(rng.randint(1, 3))]
            out.append(_clip(x + rng.choice([-d - 1, -d, 0, d, d + 1])))
        elif r < 0.70:
            x = rand_int16(rng)
            out.append(x)
        else:  # constant run around the stuck threshold, sometimes with range glitches inside
            run = sn + rng.randint(-2, 3) if sn else rng.randint(1, 20)
            run = max(run, 1)
            x = _clip(max(lo, min(hi, x)))
            for _ in range(run):
                out.append(x)
                if rng.random() < 0.1:
                    out.append(_clip(hi + 1 if rng.random() < 0.5 else lo - 1))
    return out


@cocotb.test()
async def matches_golden(dut):
    c = _cfg()
    model = Plausibility(**c)
    await start(dut)
    seen = 0
    for seed, (p_valid, p_ready) in enumerate([(1.0, 1.0), (0.6, 0.4), (1.0, 0.2)]):
        model.reset()
        await reset(dut)
        samples = _samples(random.Random(seed), c, 1200)
        got, cycles = await stream(dut, samples, _read, p_valid=p_valid, p_ready=p_ready, seed=seed)
        want = [(x, model.update(x)) for x in samples]
        assert got == want, next((i, samples[i], g, w)
                                 for i, (g, w) in enumerate(zip(got, want)) if g != w)
        if p_valid == p_ready == 1.0:
            assert cycles <= len(samples) + 2
        for _, f in want:
            seen |= f
    if c["lo"] > -32768 and c["stuck_n"]:
        # STUCK_N = 1 makes every in-range sample stuck, so nothing is ever valid
        valid = FLAG_VALID if c["stuck_n"] > 1 else 0
        assert seen == valid | FLAG_RANGE | FLAG_RATE | FLAG_STUCK


@cocotb.test()
async def directed(dut):
    """Range-failed samples touch neither the rate reference nor the stuck run."""
    c = _cfg()
    if c != DEFAULTS | {"stuck_n": 4}:
        return
    await start(dut)
    samples = [100, 100, 30000, 100, -30000, 100, 100 + 1281, 100 + 1281 + 1280]
    got, _ = await stream(dut, samples, _read)
    assert [f for _, f in got] == [FLAG_VALID, FLAG_VALID, FLAG_RANGE, FLAG_VALID, FLAG_RANGE,
                                   FLAG_STUCK, FLAG_RATE, FLAG_VALID]


@pytest.mark.parametrize("sim", ["icarus", "verilator"])
@pytest.mark.parametrize("cfg", [
    {},
    {"stuck_n": 4},
    {"stuck_n": 0},
    {"stuck_n": 1, "max_delta": 0},
    {"lo": -32768, "hi": 32767, "max_delta": 65535, "stuck_n": 20},
], ids=["default", "stuck4", "nostuck", "stuck1_delta0", "fullrange"])
def test_plausibility(sim, cfg):
    names = dict(lo="LO", hi="HI", max_delta="MAX_DELTA", stuck_n="STUCK_N")
    params = {names[k]: (f"16'h{v & 0xFFFF:04x}" if k in ("lo", "hi") else v) for k, v in cfg.items()}
    run_cocotb("test_plausibility", ["plausibility.v"], "plausibility", params, simulator=sim,
               extra_env={"CFG": json.dumps(cfg)})
