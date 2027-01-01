"""Review C1 regression: replay-injection mode must not leave the heater energised.

In replay-injection mode the supervisor tick (and with it the heartbeat watchdog)
advances only on ``INJECT_SAMPLE``, so a host that dies after
``SET_INJECT_MODE(1)`` + ``HEARTBEAT`` + ``SET_LOAD(heater)`` would freeze the
watchdog. The fixes checked here:

* ``REPLAY_EN=1`` (bench build): the physical heater outputs (``heater_gate_o``,
  ``load_enable_o[2]``) are 0 on every cycle while inject mode is active, even
  though the supervisor's internal decision (``dbg_heater_gate``) is 1; once
  inject mode is left the live watchdog resumes and trips to SAFE.
* ``REPLAY_EN=0`` (iCEBreaker board build): ``SET_INJECT_MODE`` is rejected with
  ``TC_ACK`` status 2 / reason ``DISABLED``, inject mode never activates, and the
  live heartbeat watchdog cuts the heater when the host dies.
"""
from __future__ import annotations

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge

from common import run_cocotb
from golden import uart as golden_uart
from golden.codes import (
    APID_TC_SET_INJECT_MODE,
    APID_TM_TC_ACK,
    MODE_NOMINAL,
    MODE_SAFE,
    TC_ACK_REJECTED,
    TC_REASON_DISABLED,
)
from test_avionics_replay import AVIONICS_PARAMS, RTL_SOURCES, SIM_BAUD, SIM_CLK_HZ, _UartRxDecoder
from zvezda.ccsds import packet
from zvezda.fpga.decoder import encode_heartbeat, encode_set_inject_mode, encode_set_load

BIT = golden_uart.divisor(SIM_CLK_HZ, SIM_BAUD)
MS = SIM_CLK_HZ // 1000
HB_TICKS = 3  # 1 ms supervisor tick -> 3 ms heartbeat timeout keeps the sim short

GROUP_HEATER_1 = 2


class _Monitor:
    """Per-cycle checker: physical heater pin is 0 whenever inject mode is active."""

    def __init__(self, dut) -> None:
        self.dut = dut
        self.rx = _UartRxDecoder()
        self.inject_cycles = 0
        self.inject_internal_on_cycles = 0

    async def run(self) -> None:
        dut = self.dut
        while True:
            await RisingEdge(dut.clk)
            await ReadOnly()
            self.rx.step(int(dut.uart_tx_o.value))
            pin = int(dut.heater_gate_o.value)
            assert pin == (int(dut.load_enable_o.value) >> GROUP_HEATER_1) & 1
            if int(dut.dbg_inject_mode.value):
                self.inject_cycles += 1
                if int(dut.dbg_heater_gate.value):
                    self.inject_internal_on_cycles += 1
                assert pin == 0, "physical heater on while replay-injection mode is active"

    def acks(self) -> list[tuple[int, int, int, int]]:
        out = []
        for pkt in packet.PacketFramer().feed(bytes(self.rx.bytes)):
            if pkt.apid == APID_TM_TC_ACK:
                tc_apid = int.from_bytes(pkt.payload[0:2], "big")
                tc_seq = int.from_bytes(pkt.payload[2:4], "big")
                out.append((tc_apid, tc_seq, pkt.payload[4], pkt.payload[5]))
        return out


async def _send(dut, pkt: bytes) -> None:
    for b in pkt:
        for level in golden_uart.frame_bits(b):
            await FallingEdge(dut.clk)
            dut.uart_rx_i.value = level
            await ClockCycles(dut.clk, BIT)
    await ClockCycles(dut.clk, 3000)  # TC execution + TM drain (TC_ACK, MODE, EVENT, HK)


async def _boot(dut) -> _Monitor:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.rst.value = 1
    dut.uart_rx_i.value = 1
    dut.arm_switch_i.value = 1
    dut.sonar_echo_i.value = 0
    dut.i2c_sda_i.value = 1
    await ClockCycles(dut.clk, 6)
    await FallingEdge(dut.clk)
    dut.rst.value = 0
    mon = _Monitor(dut)
    cocotb.start_soon(mon.run())
    await ClockCycles(dut.clk, 140)
    return mon


@cocotb.test()
async def cocotb_inject_mode_forces_heater_pin_off(dut) -> None:
    """REPLAY_EN=1: SET_INJECT_MODE(1) + HEARTBEAT + SET_LOAD(heater) + host death."""
    mon = await _boot(dut)
    await _send(dut, encode_set_inject_mode(1, seq=0))
    assert int(dut.dbg_inject_mode.value) == 1
    await _send(dut, encode_heartbeat(seq=1))
    await _send(dut, encode_set_load(GROUP_HEATER_1, 1, 3000, seq=2))
    assert int(dut.dbg_mode.value) == MODE_NOMINAL
    assert int(dut.dbg_heater_gate.value) == 1, "supervisor should accept the heater command"
    assert int(dut.heater_gate_o.value) == 0

    # Host dies: the injected tick is frozen, so the supervisor never times out ...
    await ClockCycles(dut.clk, 4 * HB_TICKS * MS)
    assert int(dut.dbg_mode.value) == MODE_NOMINAL
    assert int(dut.dbg_heater_gate.value) == 1
    # ... but the physical heater stayed off on every cycle (checked by _Monitor).
    assert int(dut.heater_gate_o.value) == 0
    assert mon.inject_internal_on_cycles > 4 * HB_TICKS * MS // 2

    # Leaving inject mode returns to the live tick: the watchdog resumes and trips.
    await _send(dut, encode_set_inject_mode(0, seq=3))
    assert int(dut.dbg_inject_mode.value) == 0
    await ClockCycles(dut.clk, (HB_TICKS + 2) * MS)
    assert int(dut.dbg_mode.value) == MODE_SAFE
    assert int(dut.heater_gate_o.value) == 0
    assert int(dut.dbg_heater_gate.value) == 0


@cocotb.test()
async def cocotb_set_inject_mode_rejected_when_replay_disabled(dut) -> None:
    """REPLAY_EN=0: SET_INJECT_MODE rejected (DISABLED); live watchdog cuts the heater."""
    mon = await _boot(dut)
    await _send(dut, encode_set_inject_mode(1, seq=5))
    assert int(dut.dbg_inject_mode.value) == 0
    acks = mon.acks()
    assert (APID_TC_SET_INJECT_MODE, 5, TC_ACK_REJECTED, TC_REASON_DISABLED) in acks, acks

    await _send(dut, encode_heartbeat(seq=6))
    await _send(dut, encode_set_load(GROUP_HEATER_1, 1, 3000, seq=7))
    assert int(dut.dbg_mode.value) == MODE_NOMINAL
    assert int(dut.heater_gate_o.value) == 1, "live heater command should drive the pin"

    # Host dies: the real-time watchdog trips to SAFE and drops the heater.
    await ClockCycles(dut.clk, (HB_TICKS + 2) * MS)
    assert int(dut.dbg_mode.value) == MODE_SAFE
    assert int(dut.heater_gate_o.value) == 0
    assert mon.inject_cycles == 0


_PARAMS = dict(AVIONICS_PARAMS, HB_TIMEOUT_TICKS=HB_TICKS)


def test_replay_safety_inject_mode() -> None:
    run_cocotb(
        "test_replay_safety",
        RTL_SOURCES,
        "zvezda_avionics",
        parameters=dict(_PARAMS, REPLAY_EN=1, FAULT_INJECT_EN=1),
        testcase="cocotb_inject_mode_forces_heater_pin_off",
    )


def test_replay_safety_replay_disabled() -> None:
    run_cocotb(
        "test_replay_safety",
        RTL_SOURCES,
        "zvezda_avionics",
        parameters=dict(_PARAMS, REPLAY_EN=0, FAULT_INJECT_EN=0),
        testcase="cocotb_set_inject_mode_rejected_when_replay_disabled",
    )
