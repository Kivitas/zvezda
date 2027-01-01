"""echo_timer.v against golden.echo: schedule, capture, flags, glitches, backpressure."""
import json
import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

from common import run_cocotb
from golden.echo import (ECHO_NO_ECHO, ECHO_STUCK_HIGH, ECHO_TOO_LONG, ECHO_VALID,
                         channel_of_slot, measure)

TRIG_US, TIMEOUT_US, SLOT_US = 5, 40, 60


def _cfg():
    return json.loads(os.environ["CFG"])


class Bench:
    """Drives one cycle at a time and records pins, ticks, triggers and results."""

    def __init__(self, dut, n, tick_period):
        self.dut, self.n, self.period = dut, n, tick_period
        self.cycle = 0
        self.phase = 0
        self.raw: list[int] = []
        self.ticks: list[int] = []
        self.trig: list[int] = []
        self.results: list[tuple[int, int, int, int]] = []  # cycle, channel, flags, us
        self.rng = random.Random(99)

    async def start(self):
        d = self.dut
        Clock(d.clk, 10, unit="ns").start()
        d.rst.value = 1
        d.tick_us.value = 0
        d.enable.value = 0
        d.echo.value = 0
        d.out_ready.value = 1
        for _ in range(4):
            await RisingEdge(d.clk)

    async def step(self, echo=0, *, enable=1, ready=1):
        d = self.dut
        await FallingEdge(d.clk)
        tick = self.phase == 0
        self.phase -= 1
        if tick:  # period 0 means a randomly spaced tick
            self.phase = (self.period or self.rng.randint(1, 6)) - 1
            self.ticks.append(self.cycle)
        d.rst.value = 0
        d.tick_us.value = int(tick)
        d.enable.value = enable
        d.echo.value = echo
        d.out_ready.value = ready
        await ReadOnly()
        self.raw.append(echo)
        trig = int(d.trig.value)
        assert bin(trig).count("1") <= 1, f"channels fired together: {trig:b}"
        self.trig.append(trig)
        if int(d.out_valid.value) and ready:
            self.results.append((self.cycle, int(d.out_channel.value), int(d.out_flags.value),
                                 int(d.out_echo_us.value)))
        self.cycle += 1


def _pattern(rng: random.Random, kind: str, length: int, open_at: int, close_at: int) -> list[int]:
    """One pin's level over a slot, in cycles relative to the slot start."""
    w = [0] * length

    def high(a, b):
        for i in range(max(a, 0), min(b, length)):
            w[i] = 1

    if kind == "pulse":
        a = rng.randint(open_at - 2, close_at - 20)
        high(a, a + rng.randint(3, close_at - a + 4))
    elif kind == "late":  # edges around the end of the window
        a = close_at + rng.randint(-14, 4)
        high(a, a + rng.randint(3, 12))
    elif kind == "long":
        high(open_at + rng.randint(3, 40), length)
    elif kind == "stuck":
        high(rng.randint(0, 4), open_at + rng.randint(-2, 60))
    elif kind == "double":
        high(open_at + 5, open_at + 25)
        high(open_at + 40, open_at + 70)
    elif kind == "dropout":  # short low gaps inside a pulse must be filtered out
        a = open_at + rng.randint(3, 20)
        high(a, a + 60)
        for _ in range(3):
            p = a + rng.randint(4, 50)
            w[p:p + rng.randint(1, 2)] = [0] * len(w[p:p + 2][: rng.randint(1, 2)])
            w = (w + [0] * length)[:length]
    # short spikes anywhere (shorter and longer than the filter)
    for _ in range(rng.randint(0, 4) if kind != "clean" else 0):
        p = rng.randint(0, length - 6)
        high(p, p + rng.choice([1, 1, 2, 2, 3, 4]))
    return w


KINDS = ["none", "pulse", "pulse", "pulse", "late", "long", "stuck", "double", "dropout"]


@cocotb.test()
async def matches_golden(dut):
    c = _cfg()
    n, period, filt = c["n"], c["period"], c["filter"]
    rng = random.Random(5)
    b = Bench(dut, n, period)
    await b.start()
    nslots = c["slots"]
    slot = -1
    pins: list[list[int]] = []
    pos = 0
    per = period or 4
    while True:
        # slot boundary: the tick that opens a slot is every SLOT_US-th tick
        if b.phase == 0 and len(b.ticks) % SLOT_US == 0:
            slot += 1
            if slot == nslots + 1:
                break
            length = SLOT_US * 7
            pins = [_pattern(rng, rng.choice(KINDS), length, TRIG_US * per, (TRIG_US + TIMEOUT_US) * per)
                    for _ in range(n)]
            pos = 0
        word = sum(pins[ch][pos] << ch for ch in range(n))
        pos = min(pos + 1, len(pins[0]) - 1)
        await b.step(word)

    want = []
    for s in range(nslots):
        start_c = b.ticks[s * SLOT_US]
        ch = channel_of_slot(s, n)
        flags, us, ev = measure([(v >> ch) & 1 for v in b.raw], b.ticks, start_c, trig_us=TRIG_US,
                                timeout_us=TIMEOUT_US, filter_len=filt)
        want.append((ev + 1, ch, flags, us))
        # trigger: exactly this channel, from the start tick for TRIG_US ticks
        open_c = b.ticks[s * SLOT_US + TRIG_US]
        end_c = b.ticks[(s + 1) * SLOT_US]
        assert b.trig[start_c + 1:open_c + 1] == [1 << ch] * (open_c - start_c), f"slot {s}"
        assert not any(b.trig[open_c + 1:end_c + 1]), f"slot {s}"
    got = [r for r in b.results if r[0] <= b.ticks[nslots * SLOT_US]]
    assert got == want, next(((i, g, w) for i, (g, w) in enumerate(zip(got, want)) if g != w),
                             (len(got), len(want)))
    flags_seen = {w[2] for w in want}
    assert flags_seen == {ECHO_VALID, ECHO_NO_ECHO, ECHO_TOO_LONG, ECHO_STUCK_HIGH}, flags_seen
    assert len({w[3] for w in want if w[2] == ECHO_VALID}) > 8
    dut._log.info("%d slots, flags %s", nslots, sorted(flags_seen))


@cocotb.test()
async def directed_widths_and_glitches(dut):
    c = _cfg()
    if c["period"] != 4:
        return
    n, filt = c["n"], c["filter"]
    b = Bench(dut, n, 4)
    await b.start()
    # (pulse start, length) in cycles from the slot start, then the expected flags, us
    window_start = TRIG_US * 4
    cases = [((window_start + 20, 4 * 10), ECHO_VALID, 10),
             ((window_start + 21, 4 * 10), ECHO_VALID, 10),
             ((window_start + 20, filt - 1), ECHO_NO_ECHO, 0),
             ((window_start + 20, filt), ECHO_VALID, None),
             ((window_start + 20, 4 * 25), ECHO_VALID, 25),
             ((0, 0), ECHO_NO_ECHO, 0)]
    for (a, length), _, _ in cases:
        for i in range(SLOT_US * 4):
            ch = (len(b.ticks) - (1 if b.phase else 0)) // SLOT_US % n
            await b.step((1 << ch) if a <= i < a + length else 0)
    assert [r[1] for r in b.results] == [i % n for i in range(len(cases))]
    for (_, flags, us), got in zip(cases, b.results):
        assert got[2] == flags and (us is None or got[3] == us), (got, flags, us)


@cocotb.test()
async def backpressure_and_enable(dut):
    c = _cfg()
    if c["period"] != 4:
        return
    n = c["n"]
    slot_cycles = SLOT_US * 4
    b = Bench(dut, n, 4)
    await b.start()
    # two slots with out_ready low: the first result is held, the second dropped
    for _ in range(2 * slot_cycles):
        await b.step(ready=0)
    assert int(dut.out_valid.value) == 1
    assert (int(dut.out_channel.value), int(dut.out_flags.value)) == (0, ECHO_NO_ECHO)
    for _ in range(slot_cycles):
        await b.step()
    assert [(r[1], r[2]) for r in b.results] == [(0, ECHO_NO_ECHO), (2 % n, ECHO_NO_ECHO)]
    # enable low in mid-slot: that slot completes, no further trigger
    b.results.clear()
    for _ in range(slot_cycles // 2):
        await b.step()
    for _ in range(3 * slot_cycles):
        await b.step(enable=0)
    assert [(r[1], r[2]) for r in b.results] == [(3 % n, ECHO_NO_ECHO)]
    assert not any(b.trig[-2 * slot_cycles:])
    # re-enabled: the schedule restarts at channel 0
    seen = len(b.trig)
    for _ in range(slot_cycles):
        await b.step()
    assert next(t for t in b.trig[seen:] if t) == 1


def _run(sim, n, period, filt, slots):
    run_cocotb("test_echo_timer_golden", ["echo_timer.v", "sync2.v"], "echo_timer",
               {"N": n, "TRIG_US": TRIG_US, "TIMEOUT_US": TIMEOUT_US, "SLOT_US": SLOT_US,
                "FILTER": filt},
               simulator=sim,
               extra_env={"CFG": json.dumps({"n": n, "period": period, "filter": filt, "slots": slots})})


@pytest.mark.parametrize("sim", ["icarus", "verilator"])
@pytest.mark.parametrize("n,period,filt", [(4, 4, 3), (3, 0, 4), (1, 4, 1)],
                         ids=["n4", "n3_jitter", "n1_nofilter"])
def test_echo_timer(sim, n, period, filt):
    _run(sim, n, period, filt, 150)
