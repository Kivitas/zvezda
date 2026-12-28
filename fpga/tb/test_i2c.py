"""cocotb + pytest tests for rtl/i2c_master.v against golden/i2c.py."""
from __future__ import annotations

import os

import cocotb
import pytest
from cocotb.triggers import FallingEdge, RisingEdge, Timer
from cocotb.clock import Clock

from common import run_cocotb
from golden.i2c import I2cMasterModel, I2cRegisterSlave

CLK_PERIOD_NS = 10


async def _reset(dut, cycles: int = 4) -> None:
    dut.rst.value = 1
    dut.cmd_valid.value = 0
    dut.cmd_addr.value = 0
    dut.cmd_rw.value = 0
    dut.cmd_wdata.value = 0
    dut.cmd_stop.value = 0
    dut.sda_i.value = 1
    for _ in range(cycles):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0


async def _i2c_slave_bus(
    dut,
    slaves: list[I2cRegisterSlave],
    bus_events: list[str],
) -> None:
    """Cycle-accurate open-drain I2C slave monitor/responder on scl_oe/sda_oe/sda_i."""
    sda_slave = 1
    prev_scl = 1
    prev_sda = 1

    # Slave FSM states
    IDLE, ADDR, RX_DATA, RX_ACK, TX_DATA, TX_ACK = range(6)
    st = IDLE
    bit_cnt = 0
    shift = 0
    tx_byte = 0xFF
    active_slave: I2cRegisterSlave | None = None
    addr_ack = False
    data_ack = False

    while True:
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")

        # Open-drain outputs must always drive 0 when enabled
        assert int(dut.scl_o.value) == 0, "scl_o must stay 0 in open-drain mode"
        assert int(dut.sda_o.value) == 0, "sda_o must stay 0 in open-drain mode"

        scl = 0 if int(dut.scl_oe.value) else 1
        sda_m = 0 if int(dut.sda_oe.value) else 1
        sda_bus = sda_m & sda_slave

        # Detect START / Repeated START: SDA falls while SCL is high
        if prev_scl == 1 and scl == 1 and prev_sda == 1 and sda_bus == 0:
            bus_events.append("RESTART" if st != IDLE else "START")
            st = ADDR
            bit_cnt = 0
            shift = 0
            sda_slave = 1
            active_slave = None
            sda_bus = sda_m & sda_slave

        # Detect STOP: SDA rises while SCL is high
        elif prev_scl == 1 and scl == 1 and prev_sda == 0 and sda_bus == 1:
            bus_events.append("STOP")
            for s in slaves:
                s.on_stop()
            st = IDLE
            sda_slave = 1
            active_slave = None
            sda_bus = sda_m & sda_slave

        # SCL rising edge: sample SDA
        elif prev_scl == 0 and scl == 1:
            if st == ADDR:
                shift = ((shift << 1) | sda_bus) & 0xFF
                bit_cnt += 1
                if bit_cnt == 8:
                    addr7 = (shift >> 1) & 0x7F
                    rw = shift & 1
                    addr_ack = False
                    active_slave = None
                    for s in slaves:
                        if s.on_start(addr7, rw):
                            addr_ack = True
                            active_slave = s
                            break
                    bus_events.append(
                        f"ADDR:{addr7:#04x}:{'R' if rw else 'W'}:{'ACK' if addr_ack else 'NACK'}"
                    )
                    st = RX_ACK
            elif st == RX_DATA:
                shift = ((shift << 1) | sda_bus) & 0xFF
                bit_cnt += 1
                if bit_cnt == 8:
                    data_ack = bool(active_slave and active_slave.on_write_byte(shift))
                    bus_events.append(
                        f"WR:{shift:#04x}:{'ACK' if data_ack else 'NACK'}"
                    )
                    st = RX_ACK
            elif st == TX_ACK:
                # Master drives ACK=0 or NACK=1
                master_nack = sda_bus
                bus_events.append(
                    f"RD:{tx_byte:#04x}:{'NACK' if master_nack else 'ACK'}"
                )

        # SCL falling edge: update sda_slave
        elif prev_scl == 1 and scl == 0:
            if st == RX_ACK:
                if bit_cnt == 8:
                    # We just finished 8th bit of ADDR or RX_DATA; drive slave ACK/NACK
                    last_ev = bus_events[-1]
                    ack = addr_ack if last_ev.startswith("ADDR:") else data_ack
                    sda_slave = 0 if ack else 1
                    bit_cnt = 9
                else:
                    # 9th falling edge: release ACK and transition
                    last_ev = bus_events[-1]
                    if last_ev.startswith("ADDR:"):
                        if not addr_ack:
                            sda_slave = 1
                            st = IDLE
                        elif active_slave is not None and active_slave.rw == 1:
                            tx_byte = active_slave.on_read_byte()
                            bit_cnt = 0
                            st = TX_DATA
                            sda_slave = (tx_byte >> 7) & 1
                        else:
                            sda_slave = 1
                            bit_cnt = 0
                            shift = 0
                            st = RX_DATA
                    else:
                        if not data_ack:
                            sda_slave = 1
                            st = IDLE
                        else:
                            sda_slave = 1
                            bit_cnt = 0
                            shift = 0
                            st = RX_DATA
            elif st == TX_DATA:
                bit_cnt += 1
                if bit_cnt < 8:
                    sda_slave = (tx_byte >> (7 - bit_cnt)) & 1
                else:
                    # Release SDA for Master ACK/NACK
                    sda_slave = 1
                    st = TX_ACK
            elif st == TX_ACK:
                if master_nack:
                    sda_slave = 1
                    st = IDLE
                else:
                    tx_byte = active_slave.on_read_byte() if active_slave else 0xFF
                    bit_cnt = 0
                    st = TX_DATA
                    sda_slave = (tx_byte >> 7) & 1

            sda_bus = sda_m & sda_slave

        prev_scl = scl
        prev_sda = sda_bus
        dut.sda_i.value = sda_bus


async def _issue_cmd(dut, addr: int, rw: int, wdata: int, stop: int) -> tuple[int, int]:
    while int(dut.cmd_ready.value) == 0:
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.cmd_valid.value = 1
    dut.cmd_addr.value = addr
    dut.cmd_rw.value = rw
    dut.cmd_wdata.value = wdata
    dut.cmd_stop.value = stop
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.cmd_valid.value = 0

    for _ in range(5000):
        await RisingEdge(dut.clk)
        if int(dut.rsp_valid.value) == 1:
            return int(dut.rsp_rdata.value), int(dut.rsp_ack_err.value)
    raise AssertionError("Timed out waiting for rsp_valid")


@cocotb.test()
async def cocotb_i2c_master(dut) -> None:
    clk_hz = int(os.environ["CLK_HZ"])
    i2c_hz = int(os.environ["I2C_HZ"])
    assert clk_hz > 0 and i2c_hz > 0

    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    await _reset(dut)

    assert int(dut.cmd_ready.value) == 1
    assert int(dut.busy.value) == 0
    assert int(dut.scl_oe.value) == 0
    assert int(dut.sda_oe.value) == 0

    # Two behavioral slaves: INA226 at 0x40 and second sensor at 0x41
    rtl_slaves = [
        I2cRegisterSlave(0x40, {0x00: [0x41, 0x27], 0x02: [0xAB, 0xCD]}, nack_write_regs={0xFE}),
        I2cRegisterSlave(0x41, {0x10: [0x12, 0x34]}),
    ]
    gld_slaves = [
        I2cRegisterSlave(0x40, {0x00: [0x41, 0x27], 0x02: [0xAB, 0xCD]}, nack_write_regs={0xFE}),
        I2cRegisterSlave(0x41, {0x10: [0x12, 0x34]}),
    ]
    gld = I2cMasterModel()
    bus_events: list[str] = []
    cocotb.start_soon(_i2c_slave_bus(dut, rtl_slaves, bus_events))

    commands = [
        # 1. Single-byte pointer write with STOP
        (0x40, 0, 0x02, 1),
        # 2. Multi-byte INA226 register write (reg 0x05 <- 0x1A, 0x2B)
        (0x40, 0, 0x05, 0),
        (0x40, 0, 0x1A, 0),
        (0x40, 0, 0x2B, 1),
        # 3. INA226 16-bit register read with Repeated START + continuation
        (0x40, 0, 0x02, 0),  # write reg ptr
        (0x40, 1, 0x00, 0),  # Sr + read MSB + master ACK
        (0x40, 1, 0x00, 1),  # continue read LSB + master NACK + STOP
        # 4. Read back written register 0x05
        (0x40, 0, 0x05, 0),
        (0x40, 1, 0x00, 0),
        (0x40, 1, 0x00, 1),
        # 5. Switch to second slave 0x41 via Repeated START
        (0x40, 0, 0x00, 0),
        (0x41, 0, 0x10, 0),
        (0x41, 1, 0x00, 1),  # 1-byte read
        # 6. NACK on nonexistent slave address 0x55
        (0x55, 0, 0x00, 1),
        # 7. NACK on protected write register 0xFE
        (0x40, 0, 0xFE, 1),
        # 8. Recovery after NACK: normal 2-byte read from 0x40 reg 0x00
        (0x40, 0, 0x00, 0),
        (0x40, 1, 0x00, 0),
        (0x40, 1, 0x00, 1),
    ]

    for idx, (addr, rw, wdata, stop) in enumerate(commands):
        ev_start = len(bus_events)
        rdata, ack_err = await _issue_cmd(dut, addr, rw, wdata, stop)
        # Wait 1 cycle so STOP (if any) settles on the bus monitor
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")

        g_rdata, g_err, g_events = gld.step(addr, rw, wdata, stop, gld_slaves)
        rtl_ev = bus_events[ev_start:]

        assert ack_err == g_err, f"cmd {idx}: ack_err={ack_err} != {g_err}"
        assert rdata == g_rdata, f"cmd {idx}: rdata={rdata:#04x} != {g_rdata:#04x}"
        assert rtl_ev == g_events, f"cmd {idx}: bus events {rtl_ev} != {g_events}"

        if stop or ack_err:
            assert int(dut.busy.value) == 0, f"cmd {idx}: expected busy=0 after STOP"
            assert int(dut.scl_oe.value) == 0
            assert int(dut.sda_oe.value) == 0
        else:
            assert int(dut.busy.value) == 1, f"cmd {idx}: expected busy=1 while held"
            assert int(dut.cmd_ready.value) == 1

    assert rtl_slaves[0].registers[0x05] == [0x1A, 0x2B]


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
def test_i2c_master(simulator: str) -> None:
    clk_hz, i2c_hz = 1_000_000, 100_000
    run_cocotb(
        module_name="test_i2c",
        sources=["i2c_master.v"],
        toplevel="i2c_master",
        parameters={"CLK_HZ": clk_hz, "I2C_HZ": i2c_hz},
        simulator=simulator,
        testcase="cocotb_i2c_master",
        extra_env={"CLK_HZ": str(clk_hz), "I2C_HZ": str(i2c_hz)},
    )
