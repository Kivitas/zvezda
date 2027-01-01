"""cusum_detector.v against golden.dsp.Cusum and against zvezda.anomaly.detectors.Cusum.

Scaling used for the cross-check: the residual stream is standardised innovations z (float)
sent to the RTL as x = round(z * SCALE) with SCALE = 1024 (Q5.10, |z| <= 31.999), and
K = round(k * SCALE), H = round(h * SCALE) with (k, h) from ``design_cusum``. g+/g- are then
SCALE times the float statistics, up to the accumulated quantisation error.
"""
import json
import os
import random

import cocotb
import pytest

from common import run_cocotb
from dsp_stream import rand_int16, reset, start, stream
from golden.dsp import CUSUM_ALARM_NEG, CUSUM_ALARM_POS, Cusum

SCALE = 1024


def _cfg() -> dict:
    cfg = dict(k=32, h=305, reset_on_alarm=False, g_width=32) | json.loads(os.environ["CFG"])
    cfg.pop("ref", None)  # only agrees_with_anomaly_detectors reads it
    return cfg


def _read(dut):
    return (int(dut.out_flags.value), dut.out_residual.value.to_signed(),
            int(dut.out_g_pos.value), int(dut.out_g_neg.value))


def _samples(rng: random.Random, c: dict, n: int) -> list[int]:
    out: list[int] = []
    while len(out) < n:
        r = rng.random()
        length = rng.randint(1, 30)
        if r < 0.4:
            out += [max(-32768, min(32767, rng.randint(-3, 3) * max(c["k"], 1) // 2))
                    for _ in range(length)]
        elif r < 0.6:
            out += [rng.choice([32767, -32768])] * length
        elif r < 0.8:
            base = rng.choice([-1, 1]) * rng.randint(0, min(2 * c["k"] + 50, 32000))
            out += [base + rng.randint(-20, 20) for _ in range(length)]
        else:
            out += [rand_int16(rng) for _ in range(length)]
    return out


@cocotb.test()
async def matches_golden(dut):
    c = _cfg()
    model = Cusum(**c)
    await start(dut)
    assert int(dut.out_channel.value) == 3
    seen, saturated = 0, False
    for seed, (p_valid, p_ready) in enumerate([(1.0, 1.0), (0.6, 0.4), (1.0, 0.2)]):
        model.reset()
        await reset(dut)
        samples = _samples(random.Random(seed), c, 1500)
        got, _ = await stream(dut, samples, _read, p_valid=p_valid, p_ready=p_ready, seed=seed)
        want = [model.update(x) for x in samples]
        assert got == want, next((i, g, w) for i, (g, w) in enumerate(zip(got, want)) if g != w)
        for f, _, gp, gn in want:
            seen |= f
            saturated |= model.g_max in (gp, gn)
    if c["h"] < model.g_max and c["k"] < 32767:
        assert seen == CUSUM_ALARM_POS | CUSUM_ALARM_NEG
    if c["g_width"] == 17:
        assert saturated


@cocotb.test()
async def saturates_at_u32_max(dut):
    """Preload the statistics just below 2^32-1 (unreachable in a short run)."""
    c = _cfg()
    if c["g_width"] != 32 or c["reset_on_alarm"] or c["k"] >= 32767:
        return
    model = Cusum(**c)
    await start(dut)
    top = (1 << 32) - 1
    for attr, sig, sign in (("g_pos", dut.g_pos, 1), ("g_neg", dut.g_neg, -1)):
        await reset(dut)
        model.reset()
        sig.value = top - 40000
        setattr(model, attr, top - 40000)
        samples = [sign * 32767] * 4 + [-sign * 32767] * 2
        got, _ = await stream(dut, samples, _read)
        want = [model.update(x) for x in samples]
        assert got == want
        assert top in (got[1][2], got[1][3]), got


def _debounced(direction_stats, h, rearm):
    """The debounce of detectors.Cusum applied to one statistic: alarm sample indices."""
    armed, out = True, []
    for i, g in enumerate(direction_stats):
        if armed and g > h:
            armed = False
            out.append(i)
        elif not armed and g < rearm:
            armed = True
    return out


@cocotb.test()
async def agrees_with_anomaly_detectors(dut):
    if "ref" not in json.loads(os.environ["CFG"]):
        return
    from zvezda.anomaly.detectors import Cusum as FloatCusum
    from zvezda.anomaly.detectors import design_cusum

    ref = json.loads(os.environ["CFG"])["ref"]
    shift = ref["shift"]
    k, h = design_cusum(ref["arl0"], shift)
    # the DUT was built with these constants (test_cusum_matches_float_detector)
    assert (ref["K"], ref["H"]) == (round(k * SCALE), round(h * SCALE))

    await start(dut)
    rng = random.Random(ref["seed"])
    zs: list[float] = []
    for _ in range(60):  # in control, then a step fault of either sign, then recovery
        zs += [rng.gauss(0, 1) for _ in range(rng.randint(20, 80))]
        mu = rng.choice([-2.0, -1.0, 1.0, 2.0]) * shift
        zs += [rng.gauss(mu, 1) for _ in range(rng.randint(5, 25))]
    xs = [max(-32768, min(32767, round(z * SCALE))) for z in zs]

    float_det = FloatCusum(k, h)
    float_alarms = {"+": [], "-": []}
    for i, z in enumerate(zs):
        for a in float_det.update(z, i):
            float_alarms[a.direction].append(i)

    got, _ = await stream(dut, xs, _read)
    for direction, col, bit in (("+", 2, CUSUM_ALARM_POS), ("-", 3, CUSUM_ALARM_NEG)):
        stats = [g[col] for g in got]
        assert all(bool(g[0] & bit) == (g[col] > ref["H"]) for g in got)
        rtl = _debounced(stats, ref["H"], ref["H"] / 2)
        want = float_alarms[direction]
        assert len(want) >= 10
        assert len(rtl) == len(want), (direction, rtl, want)
        assert all(abs(a - b) <= 1 for a, b in zip(rtl, want)), (direction, rtl, want)
        exact = sum(a == b for a, b in zip(rtl, want))
        dut._log.info("%s: %d alarms, %d on the same sample", direction, len(want), exact)


def _run(sim, cfg):
    names = dict(k="K", h="H", reset_on_alarm="RESET_ON_ALARM", g_width="G_W")
    params = {"CHANNEL": 3} | {names[key]: int(v) for key, v in cfg.items() if key != "ref"}
    run_cocotb("test_cusum", ["cusum_detector.v"], "cusum_detector", params, simulator=sim,
               extra_env={"CFG": json.dumps(cfg)})


@pytest.mark.parametrize("sim", ["icarus", "verilator"])
@pytest.mark.parametrize("cfg", [
    {},
    {"reset_on_alarm": True},
    {"k": 0, "h": 0, "reset_on_alarm": True},
    {"k": 100, "h": 100000, "g_width": 17},
    {"k": 65535, "h": 0},
    {"k": 10, "h": 2**32 - 1},
], ids=["default", "reset", "k0h0", "g17", "kmax", "hmax"])
def test_cusum(sim, cfg):
    _run(sim, cfg)


@pytest.mark.parametrize("sim", ["icarus", "verilator"])
@pytest.mark.parametrize("shift,arl0,seed", [(1.0, 10000.0, 1), (0.5, 1000.0, 2), (2.0, 100000.0, 3)])
def test_cusum_matches_float_detector(sim, shift, arl0, seed):
    from zvezda.anomaly.detectors import design_cusum

    k, h = design_cusum(arl0, shift)
    big_k, big_h = round(k * SCALE), round(h * SCALE)
    _run(sim, {"k": big_k, "h": big_h,
               "ref": {"shift": shift, "arl0": arl0, "seed": seed, "K": big_k, "H": big_h}})
