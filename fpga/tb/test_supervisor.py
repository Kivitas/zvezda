"""cocotb + pytest tests for fpga/rtl/supervisor.v against golden.supervisor
and decision-level cross-checks against core/zvezda/fdir/supervisor.py.
"""
from __future__ import annotations

import random
from pathlib import Path

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

from common import run_cocotb
from golden.codes import (
    APID_TC_MODE_RECOVER,
    APID_TC_SET_LOAD,
    EV_FDIR_CMD_BLOCKED,
    EV_FDIR_HOST_LOST,
    EV_FDIR_LIMIT_CRITICAL,
    EV_FDIR_LIMIT_RED,
    EV_FDIR_LIMIT_YELLOW,
    EV_FDIR_OVERCURRENT,
    EV_FDIR_RECOVER,
    EV_FDIR_SELF_TEST_FAIL,
    EV_FDIR_SELF_TEST_PASS,
    EV_FDIR_SENSOR_BLIND,
    MODE_BOOT,
    MODE_DEGRADED,
    MODE_NOMINAL,
    MODE_SAFE,
    MODE_SURVIVAL,
    REASON_HOST_LOST,
    REASON_LIMIT_CRITICAL,
    REASON_LIMIT_RED,
    REASON_OVERCURRENT,
    REASON_RECOVER,
    REASON_SAFE_NODE_BLIND,
    REASON_SELF_TEST_FAIL,
    REASON_SELF_TEST_OK,
    REASON_SENSOR_ISOLATED,
    SEV_RED,
    SEV_YELLOW,
    TC_ACK_ACCEPTED,
    TC_ACK_REJECTED,
    TC_REASON_BAD_GROUP,
    TC_REASON_LOAD_BLIND,
    TC_REASON_LOAD_FAULTED,
    TC_REASON_LOAD_HEATER_UNAUTH,
    TC_REASON_LOAD_HOT,
    TC_REASON_LOAD_MAX,
    TC_REASON_MODE_FORBIDDEN,
    TC_REASON_RECOVER_BOOT,
    TC_REASON_RECOVER_BREACH,
    TC_REASON_RECOVER_ILLEGAL,
    THERMAL_FLAG_RANGE_FAIL,
    THERMAL_FLAG_VALID,
)
from golden.supervisor import (
    GROUP_BUS_3V3,
    GROUP_BUS_5V,
    GROUP_HEATER_1,
    GROUP_PAYLOAD,
    NODE_BATTERY,
    NODE_PANEL_PZ,
    SupervisorGolden,
    SupervisorOutputs,
)
from zvezda.fdir.supervisor import Supervisor as PySupervisor
from zvezda.messages import Mode as PyMode, ThermalReading

CLK_PERIOD_NS = 10
RTL_SOURCES = ("tmr_voter.v", "tmr_reg.v", "supervisor.v")


def _q7(deg_c: int | float) -> int:
    """Convert degC to signed 1/128 degC Q7 integer (test helper only)."""
    return int(round(deg_c * 128))


def _s16_to_u16(val: int) -> int:
    return int(val) & 0xFFFF


def _read_outputs(dut) -> SupervisorOutputs:
    return SupervisorOutputs(
        mode=int(dut.mode.value),
        heater_gate=int(dut.heater_gate.value),
        heater_duty_q10=int(dut.heater_duty_q10.value),
        load_enable=int(dut.load_enable.value),
        shed_mask=int(dut.shed_mask.value),
        faulted_groups=int(dut.faulted_groups.value),
        group_power_mw=int(dut.group_power_mw.value),
        host_lost=int(dut.host_lost.value),
        heater_latched=int(dut.heater_latched.value),
        sensor_blind=int(dut.sensor_blind.value),
        self_test_passed=int(dut.self_test_passed.value),
        tmr_mismatch=int(dut.tmr_mismatch.value),
        tmr_mismatch_count=int(dut.tmr_mismatch_count.value),
        tmr_state_a=int(dut.tmr_state_a.value),
        tmr_state_b=int(dut.tmr_state_b.value),
        tmr_state_c=int(dut.tmr_state_c.value),
        ev_valid=int(dut.ev_valid.value),
        ev_code=int(dut.ev_code.value),
        ev_sev=int(dut.ev_sev.value),
        ev_chan=int(dut.ev_chan.value),
        ev_val=int(dut.ev_val.value),
        ev_lim=int(dut.ev_lim.value),
        mc_valid=int(dut.mc_valid.value),
        mc_from=int(dut.mc_from.value),
        mc_to=int(dut.mc_to.value),
        mc_reason=int(dut.mc_reason.value),
        ack_valid=int(dut.ack_valid.value),
        ack_apid=int(dut.ack_apid.value),
        ack_status=int(dut.ack_status.value),
        ack_reason=int(dut.ack_reason.value),
    )


def _drive_defaults(dut, arm_switch: int = 1) -> None:
    dut.rst.value = 0
    dut.tick_ms.value = 0
    dut.th_valid.value = 0
    dut.th_node.value = 0
    dut.th_temp.value = 0
    dut.th_flags.value = 0
    dut.pw_valid.value = 0
    dut.pw_group.value = 0
    dut.pw_power_mw.value = 0
    dut.hb_valid.value = 0
    dut.rec_valid.value = 0
    dut.load_valid.value = 0
    dut.load_group.value = 0
    dut.load_auth.value = 0
    dut.load_power_mw.value = 0
    dut.self_test_done.value = 0
    dut.self_test_ok.value = 0
    dut.arm_switch.value = arm_switch
    dut.fi_tmr_a.value = 0
    dut.fi_tmr_b.value = 0
    dut.fi_tmr_c.value = 0


def _make_model(dut) -> SupervisorGolden:
    return SupervisorGolden(
        therm_persist_ticks=int(dut.THERM_PERSIST_TICKS.value),
        pwr_persist_ticks=int(dut.PWR_PERSIST_TICKS.value),
        hb_timeout_ticks=int(dut.HB_TIMEOUT_TICKS.value),
        auto_self_test=int(dut.AUTO_SELF_TEST.value),
        hb_require_from_boot=int(dut.HB_REQUIRE_FROM_BOOT.value),
        scrub_en=int(dut.SCRUB_EN.value),
    )


async def _step(dut, model: SupervisorGolden, **kw) -> SupervisorOutputs:
    rst = int(kw.get("rst", 0))
    tick_ms = int(kw.get("tick_ms", 0))
    th_valid = int(kw.get("th_valid", 0))
    th_node = int(kw.get("th_node", 0))
    th_temp = int(kw.get("th_temp", 0))
    th_flags = int(kw.get("th_flags", 0))
    pw_valid = int(kw.get("pw_valid", 0))
    pw_group = int(kw.get("pw_group", 0))
    pw_power_mw = int(kw.get("pw_power_mw", 0))
    hb_valid = int(kw.get("hb_valid", 0))
    rec_valid = int(kw.get("rec_valid", 0))
    load_valid = int(kw.get("load_valid", 0))
    load_group = int(kw.get("load_group", 0))
    load_auth = int(kw.get("load_auth", 0))
    load_power_mw = int(kw.get("load_power_mw", 0))
    self_test_done = int(kw.get("self_test_done", 0))
    self_test_ok = int(kw.get("self_test_ok", 0))
    arm_switch = int(kw.get("arm_switch", 1))
    fi_tmr_a = int(kw.get("fi_tmr_a", 0))
    fi_tmr_b = int(kw.get("fi_tmr_b", 0))
    fi_tmr_c = int(kw.get("fi_tmr_c", 0))

    await FallingEdge(dut.clk)
    dut.rst.value = rst
    dut.tick_ms.value = tick_ms
    dut.th_valid.value = th_valid
    dut.th_node.value = th_node
    dut.th_temp.value = _s16_to_u16(th_temp)
    dut.th_flags.value = th_flags
    dut.pw_valid.value = pw_valid
    dut.pw_group.value = pw_group
    dut.pw_power_mw.value = pw_power_mw
    dut.hb_valid.value = hb_valid
    dut.rec_valid.value = rec_valid
    dut.load_valid.value = load_valid
    dut.load_group.value = load_group
    dut.load_auth.value = load_auth
    dut.load_power_mw.value = load_power_mw
    dut.self_test_done.value = self_test_done
    dut.self_test_ok.value = self_test_ok
    dut.arm_switch.value = arm_switch
    dut.fi_tmr_a.value = fi_tmr_a
    dut.fi_tmr_b.value = fi_tmr_b
    dut.fi_tmr_c.value = fi_tmr_c

    await RisingEdge(dut.clk)
    await ReadOnly()

    exp = model.step(
        rst=rst,
        tick_ms=tick_ms,
        th_valid=th_valid,
        th_node=th_node,
        th_temp=th_temp,
        th_flags=th_flags,
        pw_valid=pw_valid,
        pw_group=pw_group,
        pw_power_mw=pw_power_mw,
        hb_valid=hb_valid,
        rec_valid=rec_valid,
        load_valid=load_valid,
        load_group=load_group,
        load_auth=load_auth,
        load_power_mw=load_power_mw,
        self_test_done=self_test_done,
        self_test_ok=self_test_ok,
        arm_switch=arm_switch,
        fi_tmr_a=fi_tmr_a,
        fi_tmr_b=fi_tmr_b,
        fi_tmr_c=fi_tmr_c,
    )
    got = _read_outputs(dut)
    assert got == exp, f"Mismatch:\n  inputs={kw}\n  got={got}\n  exp={exp}"
    return got


def _group_mw(packed: int, group: int) -> int:
    return (packed >> (16 * group)) & 0xFFFF


@cocotb.test()
async def cocotb_boot_and_self_test(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    _drive_defaults(dut)
    m = _make_model(dut)

    # Reset and verify BOOT caps
    out = await _step(dut, m, rst=1)
    assert out.mode == MODE_BOOT
    assert out.heater_gate == 0
    assert out.heater_duty_q10 == 0
    assert out.load_enable == 0b0011
    assert _group_mw(out.group_power_mw, GROUP_BUS_3V3) == 800
    assert _group_mw(out.group_power_mw, GROUP_BUS_5V) == 2000
    assert _group_mw(out.group_power_mw, GROUP_HEATER_1) == 0
    assert _group_mw(out.group_power_mw, GROUP_PAYLOAD) == 0

    # Release reset (AUTO_SELF_TEST=0): stays in BOOT
    out = await _step(dut, m)
    assert out.mode == MODE_BOOT
    assert out.heater_gate == 0

    # MODE_RECOVER rejected in BOOT
    out = await _step(dut, m, rec_valid=1)
    assert out.mode == MODE_BOOT
    assert out.ack_valid == 1
    assert out.ack_apid == APID_TC_MODE_RECOVER
    assert out.ack_status == TC_ACK_REJECTED
    assert out.ack_reason == TC_REASON_RECOVER_BOOT

    # SET_LOAD heater_1 rejected in BOOT even if authorised
    out = await _step(
        dut, m, load_valid=1, load_group=GROUP_HEATER_1, load_auth=1, load_power_mw=5000
    )
    assert out.heater_gate == 0
    assert out.ack_status == TC_ACK_REJECTED
    assert out.ack_reason == TC_REASON_MODE_FORBIDDEN
    assert out.ev_valid == 1 and out.ev_code == EV_FDIR_CMD_BLOCKED

    # Explicit self-test fail -> SURVIVAL
    out = await _step(dut, m, self_test_done=1, self_test_ok=0)
    assert out.mode == MODE_SURVIVAL
    assert out.heater_gate == 0
    assert out.self_test_passed == 0
    assert out.mc_valid == 1
    assert out.mc_from == MODE_BOOT and out.mc_to == MODE_SURVIVAL
    assert out.mc_reason == REASON_SELF_TEST_FAIL
    assert out.ev_valid == 1 and out.ev_code == EV_FDIR_SELF_TEST_FAIL

    # Reset and explicit self-test pass -> NOMINAL (heater still 0!)
    await _step(dut, m, rst=1)
    out = await _step(dut, m, self_test_done=1, self_test_ok=1)
    assert out.mode == MODE_NOMINAL
    assert out.heater_gate == 0
    assert out.self_test_passed == 1
    assert out.mc_valid == 1 and out.mc_reason == REASON_SELF_TEST_OK
    assert out.ev_valid == 1 and out.ev_code == EV_FDIR_SELF_TEST_PASS


@cocotb.test()
async def cocotb_load_and_heater_interlocks(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    _drive_defaults(dut)
    m = _make_model(dut)

    await _step(dut, m, rst=1)
    # AUTO_SELF_TEST=1: first heartbeat transitions BOOT -> NOMINAL
    out = await _step(dut, m, hb_valid=1)
    assert out.mode == MODE_NOMINAL
    assert out.heater_gate == 0

    # Invalid group rejected
    out = await _step(dut, m, load_valid=1, load_group=5, load_auth=1, load_power_mw=500)
    assert out.ack_status == TC_ACK_REJECTED and out.ack_reason == TC_REASON_BAD_GROUP

    # Non-switchable group bus_5v rejects ANY write (both 0 mW and non-zero)
    out = await _step(
        dut, m, load_valid=1, load_group=GROUP_BUS_5V, load_auth=1, load_power_mw=0
    )
    assert out.ack_status == TC_ACK_REJECTED and out.ack_reason == TC_REASON_MODE_FORBIDDEN
    assert out.load_enable & (1 << GROUP_BUS_5V)
    out = await _step(
        dut, m, load_valid=1, load_group=GROUP_BUS_5V, load_auth=1, load_power_mw=1500
    )
    assert out.ack_status == TC_ACK_REJECTED and out.ack_reason == TC_REASON_MODE_FORBIDDEN
    assert _group_mw(out.group_power_mw, GROUP_BUS_5V) == 2000

    # Unauthorised heater increase rejected
    out = await _step(
        dut, m, load_valid=1, load_group=GROUP_HEATER_1, load_auth=0, load_power_mw=3000
    )
    assert out.heater_gate == 0
    assert out.ack_status == TC_ACK_REJECTED
    assert out.ack_reason == TC_REASON_LOAD_HEATER_UNAUTH

    # Authorised heater increase with arm_switch=0 keeps heater_gate=0
    out = await _step(
        dut,
        m,
        load_valid=1,
        load_group=GROUP_HEATER_1,
        load_auth=1,
        load_power_mw=5000,
        arm_switch=0,
    )
    assert out.ack_status == TC_ACK_ACCEPTED
    assert out.heater_gate == 0
    assert out.heater_duty_q10 == 0
    assert _group_mw(out.group_power_mw, GROUP_HEATER_1) == 5000

    # Asserting arm_switch=1 enables heater_gate and duty Q0.10
    out = await _step(dut, m, arm_switch=1)
    assert out.heater_gate == 1
    assert out.heater_duty_q10 == ((5000 * 105) >> 10)
    assert out.load_enable & (1 << GROUP_HEATER_1)

    # Full-scale 10 W clamps duty to 1024
    out = await _step(
        dut, m, load_valid=1, load_group=GROUP_HEATER_1, load_auth=1, load_power_mw=10000
    )
    assert out.heater_gate == 1 and out.heater_duty_q10 == 1024

    # D3-M2: ZV_PWR_CMD_MAX_MW (10000 mW) enforced unconditionally even when load_auth=1
    for bad_mw in (10001, 65535):
        out = await _step(
            dut, m, load_valid=1, load_group=GROUP_HEATER_1, load_auth=1, load_power_mw=bad_mw
        )
        assert out.ack_status == TC_ACK_REJECTED
        assert out.ack_reason == TC_REASON_LOAD_MAX
        assert _group_mw(out.group_power_mw, GROUP_HEATER_1) == 10000
        assert out.heater_gate == 1 and out.heater_duty_q10 == 1024

    # Dropping arm_switch forces heater_gate=0 immediately
    out = await _step(dut, m, arm_switch=0)
    assert out.heater_gate == 0 and out.heater_duty_q10 == 0

    # MODE_RECOVER in NOMINAL is illegal
    out = await _step(dut, m, rec_valid=1, arm_switch=1)
    assert out.ack_status == TC_ACK_REJECTED
    assert out.ack_reason == TC_REASON_RECOVER_ILLEGAL


@cocotb.test()
async def cocotb_thermal_yellow_red_crit_hysteresis(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    _drive_defaults(dut)
    m = _make_model(dut)

    await _step(dut, m, rst=1)
    # Enter NOMINAL and enable heater_1 + payload
    await _step(dut, m, hb_valid=1)
    await _step(dut, m, load_valid=1, load_group=GROUP_PAYLOAD, load_auth=1, load_power_mw=1500)
    out = await _step(
        dut, m, load_valid=1, load_group=GROUP_HEATER_1, load_auth=1, load_power_mw=4000
    )
    assert out.heater_gate == 1

    # Yellow warning on panel_pz (yellow=80 C, red=90 C): no mode change
    out = await _step(
        dut,
        m,
        th_valid=1,
        th_node=NODE_PANEL_PZ,
        th_temp=_q7(82),
        th_flags=THERMAL_FLAG_VALID,
    )
    assert out.mode == MODE_NOMINAL
    assert out.heater_gate == 1
    assert out.ev_valid == 1 and out.ev_code == EV_FDIR_LIMIT_YELLOW and out.ev_sev == SEV_YELLOW

    # Red breach on panel_pz (92 C >= 90 C): persist for THERM_PERSIST_TICKS (4)
    out = await _step(
        dut,
        m,
        th_valid=1,
        th_node=NODE_PANEL_PZ,
        th_temp=_q7(92),
        th_flags=THERMAL_FLAG_VALID,
    )
    assert out.mode == MODE_NOMINAL
    for _ in range(m.therm_persist - 1):
        out = await _step(dut, m, tick_ms=1, hb_valid=1)
        assert out.mode == MODE_NOMINAL
        assert out.heater_gate == 1
    # Final persistence tick trips SAFE + heater cutoff latch
    out = await _step(dut, m, tick_ms=1, hb_valid=1)
    assert out.mode == MODE_SAFE
    assert out.heater_gate == 0
    assert out.heater_latched == 1
    assert out.shed_mask == 0xC
    assert out.mc_valid == 1 and out.mc_reason == REASON_LIMIT_RED
    assert out.ev_valid == 1 and out.ev_code == EV_FDIR_LIMIT_RED and out.ev_sev == SEV_RED

    # MODE_RECOVER refused while still hot (92 C)
    out = await _step(dut, m, rec_valid=1)
    assert out.mode == MODE_SAFE
    assert out.ack_status == TC_ACK_REJECTED and out.ack_reason == TC_REASON_RECOVER_BREACH

    # Cool into hysteresis band (89 C, between 88 C and 90 C): still refused!
    await _step(
        dut, m, th_valid=1, th_node=NODE_PANEL_PZ, th_temp=_q7(89), th_flags=THERMAL_FLAG_VALID
    )
    out = await _step(dut, m, rec_valid=1)
    assert out.mode == MODE_SAFE and out.heater_gate == 0
    assert out.ack_status == TC_ACK_REJECTED and out.ack_reason == TC_REASON_RECOVER_BREACH

    # Cool below red - hyst (87 C < 88 C): MODE_RECOVER accepted, heater remains 0!
    await _step(
        dut, m, th_valid=1, th_node=NODE_PANEL_PZ, th_temp=_q7(87), th_flags=THERMAL_FLAG_VALID
    )
    out = await _step(dut, m, rec_valid=1)
    assert out.mode == MODE_NOMINAL
    assert out.heater_latched == 0
    assert out.heater_gate == 0
    assert _group_mw(out.group_power_mw, GROUP_HEATER_1) == 0
    assert out.ack_status == TC_ACK_ACCEPTED and out.ack_apid == APID_TC_MODE_RECOVER
    assert out.mc_valid == 1 and out.mc_reason == REASON_RECOVER
    assert out.ev_valid == 1 and out.ev_code == EV_FDIR_RECOVER

    # Re-enable heater in NOMINAL, then test battery critical (red=60 C, crit=75 C)
    out = await _step(
        dut, m, load_valid=1, load_group=GROUP_HEATER_1, load_auth=1, load_power_mw=3000
    )
    assert out.heater_gate == 1
    await _step(
        dut, m, th_valid=1, th_node=NODE_BATTERY, th_temp=_q7(77), th_flags=THERMAL_FLAG_VALID
    )
    for _ in range(m.therm_persist):
        out = await _step(dut, m, tick_ms=1, hb_valid=1, arm_switch=1)
    assert out.mode == MODE_SURVIVAL
    assert out.heater_gate == 0
    assert out.ev_valid == 1 and out.ev_code == EV_FDIR_LIMIT_CRITICAL
    assert out.mc_valid == 1 and out.mc_reason == REASON_LIMIT_CRITICAL

    # Hysteresis on battery crit (74 C >= 73 C): still refused!
    await _step(
        dut, m, th_valid=1, th_node=NODE_BATTERY, th_temp=_q7(74), th_flags=THERMAL_FLAG_VALID
    )
    out = await _step(dut, m, rec_valid=1)
    assert out.mode == MODE_SURVIVAL
    assert out.ack_status == TC_ACK_REJECTED and out.ack_reason == TC_REASON_RECOVER_BREACH

    # Below crit - hyst (72 C < 73 C) but still above red - hyst (58 C): still refused!
    await _step(
        dut, m, th_valid=1, th_node=NODE_BATTERY, th_temp=_q7(72), th_flags=THERMAL_FLAG_VALID
    )
    out = await _step(dut, m, rec_valid=1)
    assert out.mode == MODE_SURVIVAL
    assert out.ack_status == TC_ACK_REJECTED and out.ack_reason == TC_REASON_RECOVER_BREACH

    # Cool below red - hyst (57 C < 58 C) -> recover accepted
    await _step(
        dut, m, th_valid=1, th_node=NODE_BATTERY, th_temp=_q7(57), th_flags=THERMAL_FLAG_VALID
    )
    out = await _step(dut, m, rec_valid=1)
    assert out.mode == MODE_NOMINAL and out.heater_gate == 0


@cocotb.test()
async def cocotb_plaus_blind_power_hb_and_seu(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    _drive_defaults(dut)
    m = _make_model(dut)

    await _step(dut, m, rst=1)
    await _step(dut, m, hb_valid=1)

    # th_flags=0x00 (invalid, no plaus-fail bit) ignored completely
    await _step(
        dut, m, th_valid=1, th_node=NODE_BATTERY, th_temp=_q7(120), th_flags=0x00
    )
    for _ in range(m.therm_persist + 1):
        out = await _step(dut, m, tick_ms=1, hb_valid=1)
    assert out.mode == MODE_NOMINAL and out.sensor_blind == 0

    # Plausibility fail on panel_pz -> blind, shed heater_1, DEGRADED
    await _step(
        dut, m, load_valid=1, load_group=GROUP_HEATER_1, load_auth=1, load_power_mw=4000
    )
    out = await _step(
        dut,
        m,
        th_valid=1,
        th_node=NODE_PANEL_PZ,
        th_temp=_q7(180),
        th_flags=THERMAL_FLAG_RANGE_FAIL,
    )
    assert out.mode == MODE_DEGRADED
    assert out.heater_gate == 0
    assert out.sensor_blind == 1
    assert out.shed_mask & (1 << GROUP_HEATER_1)
    assert out.ev_valid == 1 and out.ev_code == EV_FDIR_SENSOR_BLIND
    assert out.mc_valid == 1 and out.mc_reason == REASON_SENSOR_ISOLATED

    # Recover and test blind safe node (battery) -> SAFE
    await _step(dut, m, rec_valid=1)
    out = await _step(
        dut,
        m,
        th_valid=1,
        th_node=NODE_BATTERY,
        th_temp=_q7(-120),
        th_flags=THERMAL_FLAG_RANGE_FAIL,
    )
    assert out.mode == MODE_SAFE
    assert out.heater_gate == 0
    assert out.ev_valid == 1 and out.ev_code == EV_FDIR_SENSOR_BLIND and out.ev_sev == SEV_RED
    assert out.mc_valid == 1 and out.mc_reason == REASON_SAFE_NODE_BLIND

    # Recover and test switchable overcurrent (payload: cmd=1500, limit=2000, draw=2200)
    await _step(dut, m, rec_valid=1)
    await _step(dut, m, load_valid=1, load_group=GROUP_PAYLOAD, load_auth=1, load_power_mw=1500)
    await _step(dut, m, pw_valid=1, pw_group=GROUP_PAYLOAD, pw_power_mw=2200)
    for _ in range(m.pwr_persist - 1):
        out = await _step(dut, m, tick_ms=1, hb_valid=1)
        assert out.mode == MODE_NOMINAL
    out = await _step(dut, m, tick_ms=1, hb_valid=1)
    assert out.mode == MODE_SAFE
    assert out.shed_mask & (1 << GROUP_PAYLOAD)
    assert out.faulted_groups & (1 << GROUP_PAYLOAD)
    assert _group_mw(out.group_power_mw, GROUP_PAYLOAD) == 0
    assert out.ev_valid == 1 and out.ev_code == EV_FDIR_OVERCURRENT
    assert out.mc_valid == 1 and out.mc_reason == REASON_OVERCURRENT

    # Clear overcurrent and recover; test protected group overcurrent (bus_3v3: cmd=800, draw=1500)
    await _step(dut, m, pw_valid=1, pw_group=GROUP_PAYLOAD, pw_power_mw=0)
    await _step(dut, m, rec_valid=1)
    await _step(dut, m, pw_valid=1, pw_group=GROUP_BUS_3V3, pw_power_mw=1500)
    for _ in range(m.pwr_persist):
        out = await _step(dut, m, tick_ms=1, hb_valid=1)
    assert out.mode == MODE_SAFE
    assert not (out.shed_mask & (1 << GROUP_BUS_3V3))
    assert not (out.faulted_groups & (1 << GROUP_BUS_3V3))
    assert out.load_enable & (1 << GROUP_BUS_3V3)
    assert _group_mw(out.group_power_mw, GROUP_BUS_3V3) == 800

    # Clear overcurrent and recover; test heartbeat timeout -> SAFE
    await _step(dut, m, pw_valid=1, pw_group=GROUP_BUS_3V3, pw_power_mw=800)
    await _step(dut, m, rec_valid=1)
    for _ in range(m.hb_timeout - 1):
        out = await _step(dut, m, tick_ms=1)
        assert out.mode == MODE_NOMINAL
    out = await _step(dut, m, tick_ms=1)
    assert out.mode == MODE_SAFE
    assert out.host_lost == 1
    assert out.ev_valid == 1 and out.ev_code == EV_FDIR_HOST_LOST
    assert out.mc_valid == 1 and out.mc_reason == REASON_HOST_LOST

    # Recover, enable heater_1, and inject single-bit SEUs across ALL 16 bits on copies A/B/C!
    await _step(dut, m, rec_valid=1)
    out = await _step(
        dut, m, load_valid=1, load_group=GROUP_HEATER_1, load_auth=1, load_power_mw=5000
    )
    assert out.mode == MODE_NOMINAL and out.heater_gate == 1
    expected_mismatches = 0
    for bit in range(16):
        mask = 1 << bit
        for copy in ("fi_tmr_a", "fi_tmr_b", "fi_tmr_c"):
            out = await _step(dut, m, hb_valid=1, **{copy: mask})
            assert out.mode == MODE_NOMINAL
            assert out.heater_gate == 1
            assert out.tmr_mismatch == 1
            # Scrub heals single copy on next clean cycle
            out = await _step(dut, m, hb_valid=1)
            expected_mismatches += 1
            assert out.tmr_mismatch == 0
            assert out.tmr_mismatch_count == expected_mismatches


@cocotb.test()
async def cocotb_random_fuzz_vs_golden(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    _drive_defaults(dut)
    m = _make_model(dut)
    rng = random.Random(20261228)

    await _step(dut, m, rst=1)
    for _ in range(300):
        fi_copy = rng.choice((None, "fi_tmr_a", "fi_tmr_b", "fi_tmr_c", None, None))
        fi_kw = {}
        if fi_copy is not None:
            fi_kw[fi_copy] = 1 << rng.randrange(16)
        await _step(
            dut,
            m,
            tick_ms=1 if rng.random() < 0.45 else 0,
            th_valid=1 if rng.random() < 0.35 else 0,
            th_node=rng.randrange(12),
            th_temp=_q7(rng.randint(-10, 115)),
            th_flags=rng.choice((THERMAL_FLAG_VALID, THERMAL_FLAG_VALID, THERMAL_FLAG_VALID, 0x00, THERMAL_FLAG_RANGE_FAIL)),
            pw_valid=1 if rng.random() < 0.25 else 0,
            pw_group=rng.randrange(5),
            pw_power_mw=rng.choice((0, 500, 800, 1400, 2200, 3500)),
            hb_valid=1 if rng.random() < 0.20 else 0,
            rec_valid=1 if rng.random() < 0.12 else 0,
            load_valid=1 if rng.random() < 0.20 else 0,
            load_group=rng.randrange(5),
            load_auth=rng.randrange(2),
            load_power_mw=rng.choice((0, 500, 800, 1500, 2500, 5000, 12000)),
            self_test_done=1 if rng.random() < 0.05 else 0,
            self_test_ok=rng.randrange(2),
            arm_switch=1 if rng.random() < 0.85 else 0,
            **fi_kw,
        )


def _py_mode_to_code(mode: PyMode) -> int:
    return {
        PyMode.BOOT: MODE_BOOT,
        PyMode.NOMINAL: MODE_NOMINAL,
        PyMode.DEGRADED: MODE_DEGRADED,
        PyMode.SAFE: MODE_SAFE,
        PyMode.SURVIVAL: MODE_SURVIVAL,
    }[mode]


@cocotb.test()
async def cocotb_crosscheck_core_supervisor(dut) -> None:
    """Decision-level cross-check against core/zvezda/fdir/supervisor.py on lab_rig config."""
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    _drive_defaults(dut)
    m = _make_model(dut)
    lab_rig = Path(__file__).resolve().parents[2] / "config" / "thermal" / "lab_rig.yaml"
    py_sup = PySupervisor.from_config(spacecraft=lab_rig)
    t_us = 0

    def _py_tick(dt_ms: int) -> None:
        nonlocal t_us
        t_us += dt_ms * 1000
        py_sup.tick(t_us)

    await _step(dut, m, rst=1)
    # 1. Start-up: benign thermal sample + heartbeat -> NOMINAL on both
    _py_tick(0)
    py_sup._thermal(t_us, ThermalReading("panel_pz", 22.0), "s1")
    py_sup._heartbeat_us = t_us
    out = await _step(
        dut, m, th_valid=1, th_node=NODE_PANEL_PZ, th_temp=_q7(22), th_flags=THERMAL_FLAG_VALID, hb_valid=1
    )
    assert out.mode == _py_mode_to_code(py_sup.mode) == MODE_NOMINAL

    # 2. Ramp panel_pz within L0 rate limit (10 C/s) up to yellow (82 C): both stay NOMINAL
    for temp_c in (32, 42, 52, 62, 72, 82):
        _py_tick(1000)
        py_sup._thermal(t_us, ThermalReading("panel_pz", float(temp_c)), "s1")
        py_sup._heartbeat_us = t_us
        out = await _step(
            dut,
            m,
            th_valid=1,
            th_node=NODE_PANEL_PZ,
            th_temp=_q7(temp_c),
            th_flags=THERMAL_FLAG_VALID,
            hb_valid=1,
        )
        assert out.mode == _py_mode_to_code(py_sup.mode) == MODE_NOMINAL

    # 3. Red breach on panel_pz (92 C, +10 C in 1000 ms) lasting 500 ms -> both trip SAFE
    _py_tick(1000)
    py_sup._thermal(t_us, ThermalReading("panel_pz", 92.0), "s1")
    py_sup._heartbeat_us = t_us
    await _step(
        dut,
        m,
        th_valid=1,
        th_node=NODE_PANEL_PZ,
        th_temp=_q7(92),
        th_flags=THERMAL_FLAG_VALID,
        hb_valid=1,
    )
    for _ in range(6):
        _py_tick(100)
        py_sup._thermal(t_us, ThermalReading("panel_pz", 92.0), "s1")
        py_sup._heartbeat_us = t_us
        await _step(
            dut,
            m,
            th_valid=1,
            th_node=NODE_PANEL_PZ,
            th_temp=_q7(92),
            th_flags=THERMAL_FLAG_VALID,
            hb_valid=1,
        )
        for _ in range(100):
            out = await _step(dut, m, tick_ms=1, hb_valid=1)
    assert out.mode == _py_mode_to_code(py_sup.mode) == MODE_SAFE

    # 4. Cool below hysteresis (85 C < 88 C, within 10 C/s) -> both accept MODE_RECOVER -> NOMINAL
    _py_tick(1000)
    py_sup._thermal(t_us, ThermalReading("panel_pz", 85.0), "s1")
    py_sup._heartbeat_us = t_us
    await _step(
        dut,
        m,
        th_valid=1,
        th_node=NODE_PANEL_PZ,
        th_temp=_q7(85),
        th_flags=THERMAL_FLAG_VALID,
        hb_valid=1,
    )
    err, _ = py_sup.recover(t_us)
    assert err == ""
    out = await _step(dut, m, rec_valid=1)
    assert out.mode == _py_mode_to_code(py_sup.mode) == MODE_NOMINAL

    # 5. Ramp battery within 10 C/s past red (60 C) to critical (77 C >= 75 C) -> both go SURVIVAL
    for temp_c in (25, 35, 45, 55, 65, 72):
        _py_tick(1000)
        py_sup._thermal(t_us, ThermalReading("battery", float(temp_c)), "s1")
        py_sup._heartbeat_us = t_us
        await _step(
            dut,
            m,
            th_valid=1,
            th_node=NODE_BATTERY,
            th_temp=_q7(temp_c),
            th_flags=THERMAL_FLAG_VALID,
            hb_valid=1,
        )
    _py_tick(500)
    py_sup._thermal(t_us, ThermalReading("battery", 77.0), "s1")
    py_sup._heartbeat_us = t_us
    await _step(
        dut,
        m,
        th_valid=1,
        th_node=NODE_BATTERY,
        th_temp=_q7(77),
        th_flags=THERMAL_FLAG_VALID,
        hb_valid=1,
    )
    for _ in range(6):
        _py_tick(100)
        py_sup._thermal(t_us, ThermalReading("battery", 77.0), "s1")
        py_sup._heartbeat_us = t_us
        await _step(
            dut,
            m,
            th_valid=1,
            th_node=NODE_BATTERY,
            th_temp=_q7(77),
            th_flags=THERMAL_FLAG_VALID,
            hb_valid=1,
        )
        for _ in range(100):
            out = await _step(dut, m, tick_ms=1, hb_valid=1)
    assert out.mode == _py_mode_to_code(py_sup.mode) == MODE_SURVIVAL


# ------------------------------------------------------------------ I1: heater SEU hardening
async def _raw_step(dut, **kw) -> None:
    """Drive one cycle without the golden model (used when SEUs are deposited)."""
    await FallingEdge(dut.clk)
    _drive_defaults(dut, arm_switch=int(kw.pop("arm_switch", 1)))
    for name, val in kw.items():
        getattr(dut, name).value = int(val)
    await RisingEdge(dut.clk)
    await ReadOnly()


@cocotb.test()
async def cocotb_heater_seu_hardening(dut) -> None:
    """Review I1: an SEU in the unprotected heater command or in one copy of the
    auxiliary TMR register ({hb_rem, heater_en}) can never raise heater_gate."""
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    _drive_defaults(dut)
    hb_timeout = int(dut.HB_TIMEOUT_TICKS.value)

    await _raw_step(dut, rst=1)
    await _raw_step(dut, hb_valid=1, tick_ms=1)  # AUTO_SELF_TEST -> NOMINAL
    assert int(dut.mode.value) == MODE_NOMINAL
    assert int(dut.heater_gate.value) == 0
    assert _group_mw(int(dut.group_power_mw.value), GROUP_HEATER_1) == 0

    # 1. SEU in cmd_mw_2_q (heater commanded 0): non-zero command, heater stays off.
    await FallingEdge(dut.clk)
    dut.cmd_mw_2_q.value = 3000
    for _ in range(8):
        await _raw_step(dut, hb_valid=1, tick_ms=1)
        assert _group_mw(int(dut.group_power_mw.value), GROUP_HEATER_1) == 3000
        assert int(dut.heater_gate.value) == 0, "SEU in heater command turned the heater on"
        assert int(dut.heater_duty_q10.value) == 0
        assert (int(dut.load_enable.value) >> GROUP_HEATER_1) & 1 == 0
        assert int(dut.mode.value) == MODE_NOMINAL

    # 1b. A lower, unauthorised heater request is checked as an increase from 0 mW
    #     (the corrupted 3000 mW does not count) and is rejected.
    await _raw_step(dut, load_valid=1, load_group=GROUP_HEATER_1, load_auth=0, load_power_mw=1000)
    assert int(dut.ack_valid.value) == 1
    assert int(dut.ack_status.value) == TC_ACK_REJECTED
    assert int(dut.ack_reason.value) == TC_REASON_LOAD_HEATER_UNAUTH
    assert int(dut.heater_gate.value) == 0

    # 1c. A legitimate authorised SET_LOAD still turns the heater on, and 0 turns it off.
    await _raw_step(dut, load_valid=1, load_group=GROUP_HEATER_1, load_auth=1, load_power_mw=2000)
    assert int(dut.ack_status.value) == TC_ACK_ACCEPTED
    assert int(dut.heater_gate.value) == 1
    await _raw_step(dut, load_valid=1, load_group=GROUP_HEATER_1, load_auth=1, load_power_mw=0)
    assert int(dut.heater_gate.value) == 0
    assert int(dut.heater_en_v.value) == 0

    # 2. SEU setting heater_en in one copy of u_tmr_aux: outvoted, scrubbed, gate stays 0.
    await FallingEdge(dut.clk)
    dut.cmd_mw_2_q.value = 4000          # worst case: command also corrupted
    dut.u_tmr_aux.reg_a_q.value = int(dut.u_tmr_aux.reg_a_q.value) | 1
    await ReadOnly()
    assert int(dut.tmr_mismatch.value) == 1
    assert int(dut.heater_en_v.value) == 0
    for _ in range(4):
        await _raw_step(dut, hb_valid=1)
        assert int(dut.heater_gate.value) == 0
    assert int(dut.u_tmr_aux.reg_a_q.value) & 1 == 0, "aux copy A not scrubbed"
    assert int(dut.tmr_mismatch.value) == 0

    # 3. SEU zeroing hb_rem in one copy: the watchdog still trips after exactly
    #    HB_TIMEOUT_TICKS ticks, never earlier.
    await _raw_step(dut, hb_valid=1)
    await FallingEdge(dut.clk)
    dut.u_tmr_aux.reg_b_q.value = int(dut.u_tmr_aux.reg_b_q.value) & 1
    ticks = 0
    while int(dut.host_lost.value) == 0:
        await _raw_step(dut, tick_ms=1)
        ticks += 1
        assert ticks <= hb_timeout
    assert ticks == hb_timeout, f"watchdog tripped after {ticks} ticks, expected {hb_timeout}"
    assert int(dut.mode.value) == MODE_SAFE
    assert int(dut.heater_gate.value) == 0


# ------------------------------------------------------------------ pytest entrypoints
SIMS = ("icarus", "verilator")


@pytest.mark.parametrize("simulator", SIMS)
def test_supervisor_explicit_boot(simulator: str) -> None:
    run_cocotb(
        "test_supervisor",
        RTL_SOURCES,
        "supervisor",
        parameters={
            "THERM_PERSIST_TICKS": 4,
            "PWR_PERSIST_TICKS": 5,
            "HB_TIMEOUT_TICKS": 6,
            "AUTO_SELF_TEST": 0,
            "HB_REQUIRE_FROM_BOOT": 1,
        },
        simulator=simulator,
        testcase="cocotb_boot_and_self_test",
    )


@pytest.mark.parametrize("simulator", SIMS)
def test_supervisor_suite(simulator: str) -> None:
    run_cocotb(
        "test_supervisor",
        RTL_SOURCES,
        "supervisor",
        parameters={
            "THERM_PERSIST_TICKS": 4,
            "PWR_PERSIST_TICKS": 5,
            "HB_TIMEOUT_TICKS": 6,
            "AUTO_SELF_TEST": 1,
            "HB_REQUIRE_FROM_BOOT": 1,
        },
        simulator=simulator,
        testcase=(
            "cocotb_load_and_heater_interlocks",
            "cocotb_thermal_yellow_red_crit_hysteresis",
            "cocotb_plaus_blind_power_hb_and_seu",
            "cocotb_random_fuzz_vs_golden",
        ),
    )


@pytest.mark.parametrize("simulator", SIMS)
def test_supervisor_default_cfg_crosscheck(simulator: str) -> None:
    """Instantiate with default zv_sup_cfg.vh parameters (500/2000/5000 ms)."""
    run_cocotb(
        "test_supervisor",
        RTL_SOURCES,
        "supervisor",
        parameters={},
        simulator=simulator,
        testcase="cocotb_crosscheck_core_supervisor",
    )


def test_supervisor_heater_seu() -> None:
    """Review I1 regression (Icarus only: deposits into internal registers)."""
    run_cocotb(
        "test_supervisor",
        RTL_SOURCES,
        "supervisor",
        parameters={
            "THERM_PERSIST_TICKS": 4,
            "PWR_PERSIST_TICKS": 5,
            "HB_TIMEOUT_TICKS": 6,
            "AUTO_SELF_TEST": 1,
            "HB_REQUIRE_FROM_BOOT": 1,
        },
        simulator="icarus",
        testcase="cocotb_heater_seu_hardening",
    )
