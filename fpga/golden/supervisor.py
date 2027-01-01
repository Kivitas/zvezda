"""Pure-integer, cycle-exact golden model for ``fpga/rtl/supervisor.v``.

Uses Python ints only (no floats, no numpy) per ``fpga/CONTRACTS.md``.
Constants mirror ``fpga/rtl/zv_sup_cfg.vh`` (config: ``zvezda-bench-rig``) and
``fpga/golden/codes.py``. Reuses ``golden.seu.TmrReg`` so TMR state voting,
single-cycle scrubbing, mismatch detection, and mismatch counting match RTL
bit-for-bit.
"""
from __future__ import annotations

from dataclasses import dataclass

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
    EV_NONE,
    MODE_BOOT,
    MODE_DEGRADED,
    MODE_NOMINAL,
    MODE_SAFE,
    MODE_SURVIVAL,
    REASON_HOST_LOST,
    REASON_LIMIT_CRITICAL,
    REASON_LIMIT_RED,
    REASON_NONE,
    REASON_OVERCURRENT,
    REASON_RECOVER,
    REASON_SAFE_NODE_BLIND,
    REASON_SELF_TEST_FAIL,
    REASON_SELF_TEST_OK,
    REASON_SENSOR_ISOLATED,
    SEV_INFO,
    SEV_RED,
    SEV_YELLOW,
    TC_ACK_ACCEPTED,
    TC_ACK_REJECTED,
    TC_REASON_BAD_GROUP,
    TC_REASON_LOAD_BLIND,
    TC_REASON_LOAD_CAPPED,
    TC_REASON_LOAD_FAULTED,
    TC_REASON_LOAD_HAZARD_UNAUTH,
    TC_REASON_LOAD_HEATER_UNAUTH,
    TC_REASON_LOAD_HOT,
    TC_REASON_LOAD_MAX,
    TC_REASON_MODE_FORBIDDEN,
    TC_REASON_OK,
    TC_REASON_RECOVER_BOOT,
    TC_REASON_RECOVER_BREACH,
    TC_REASON_RECOVER_ILLEGAL,
)
from golden.seu import TmrReg

# ------------------------------------------------------------------ config (zv_sup_cfg.vh)
N_NODES: int = 10
N_GROUPS: int = 4
TEMP_SCALE: int = 128

NODE_STRUCTURE: int = 0
NODE_BATTERY: int = 1
NODE_REGULATOR: int = 2
NODE_MCU: int = 3
NODE_FPGA: int = 4
NODE_RADIO: int = 5
NODE_PAYLOAD: int = 6
NODE_RADIATOR: int = 7
NODE_PANEL_PZ: int = 8
NODE_PANEL_NZ: int = 9

GROUP_BUS_3V3: int = 0
GROUP_BUS_5V: int = 1
GROUP_HEATER_1: int = 2
GROUP_PAYLOAD: int = 3

SAFE_NODE_MASK: int = 0x002       # battery
HEATER_GROUP_MASK: int = 0x4      # heater_1
SWITCHABLE_GROUP_MASK: int = 0xD  # bus_3v3, heater_1, payload
PROTECTED_GROUP_MASK: int = 0x3   # bus_3v3, bus_5v

GROUP_HEATS_NODE_MASK: tuple[int, ...] = (
    0x018,  # bus_3v3: mcu, fpga
    0x030,  # bus_5v: fpga, radio
    0x100,  # heater_1: panel_pz
    0x040,  # payload: payload
)

BLIND_SAFE_MASK: int = SAFE_NODE_MASK
BLIND_HEATER_MASK: int = GROUP_HEATS_NODE_MASK[GROUP_HEATER_1]
BLIND_PAYLOAD_MASK: int = GROUP_HEATS_NODE_MASK[GROUP_PAYLOAD]
BLIND_MFR_MASK: int = GROUP_HEATS_NODE_MASK[GROUP_BUS_3V3] | GROUP_HEATS_NODE_MASK[GROUP_BUS_5V]
BLIND_OTHER_MASK: int = 0x3FF & ~(
    BLIND_SAFE_MASK | BLIND_HEATER_MASK | BLIND_PAYLOAD_MASK | BLIND_MFR_MASK
)

# Signed Q7 (1/128 degC) limits per node.
NODE_RED_Q7: tuple[int, ...] = (
    8960, 7680, 12800, 10880, 10880, 8960, 7680, 8960, 11520, 11520
)
NODE_YELLOW_Q7: tuple[int, ...] = (
    7680, 6400, 11520, 9600, 9600, 7680, 6400, 7680, 10240, 10240
)
NODE_CRIT_Q7: tuple[int, ...] = (
    10880, 9600, 14720, 12800, 12800, 10880, 9600, 10880, 13440, 13440
)
THERM_HYST_Q7: int = 256

PWR_MARGIN_MW: int = 500
PWR_CMD_MAX_MW: int = 10000
GROUP_NOMINAL_MW: tuple[int, ...] = (800, 2000, 0, 1500)
GROUP_MAX_MW: tuple[int, ...] = (1200, 3000, 0, 2250)
INIT_CMD_MW: tuple[int, ...] = (800, 2000, 0, 0)  # BOOT caps

MODE_CAP_LIMITED_MASK: dict[int, int] = {
    MODE_BOOT: 0xC,
    MODE_NOMINAL: 0x0,
    MODE_DEGRADED: 0x0,
    MODE_SAFE: 0xC,
    MODE_SURVIVAL: 0xC,
}

DEFAULT_THERM_PERSIST_MS: int = 500
DEFAULT_PWR_PERSIST_MS: int = 2000
DEFAULT_HB_TIMEOUT_MS: int = 5000
DEFAULT_HB_REQUIRE_FROM_BOOT: int = 1
DEFAULT_SELF_TEST_AUTO: int = 1


def _to_s16(val: int) -> int:
    v = int(val) & 0xFFFF
    return v - 0x10000 if v >= 0x8000 else v


def _sext16_to_u32(val: int) -> int:
    return _to_s16(val) & 0xFFFFFFFF


@dataclass(frozen=True)
class SupervisorOutputs:
    mode: int
    heater_gate: int
    heater_duty_q10: int
    load_enable: int
    shed_mask: int
    faulted_groups: int
    group_power_mw: int
    host_lost: int
    heater_latched: int
    sensor_blind: int
    self_test_passed: int
    tmr_mismatch: int
    tmr_mismatch_count: int
    tmr_state_a: int
    tmr_state_b: int
    tmr_state_c: int
    ev_valid: int
    ev_code: int
    ev_sev: int
    ev_chan: int
    ev_val: int
    ev_lim: int
    mc_valid: int
    mc_from: int
    mc_to: int
    mc_reason: int
    ack_valid: int
    ack_apid: int
    ack_status: int
    ack_reason: int


class SupervisorGolden:
    """Bit-exact, cycle-accurate reference model of ``supervisor.v``."""

    def __init__(
        self,
        therm_persist_ticks: int = 0,
        pwr_persist_ticks: int = 0,
        hb_timeout_ticks: int = 0,
        auto_self_test: int = -1,
        hb_require_from_boot: int = -1,
        scrub_en: int = 1,
    ) -> None:
        self.therm_persist: int = (
            int(therm_persist_ticks) if therm_persist_ticks > 0 else DEFAULT_THERM_PERSIST_MS
        )
        self.pwr_persist: int = (
            int(pwr_persist_ticks) if pwr_persist_ticks > 0 else DEFAULT_PWR_PERSIST_MS
        )
        self.hb_timeout: int = (
            int(hb_timeout_ticks) if hb_timeout_ticks > 0 else DEFAULT_HB_TIMEOUT_MS
        )
        self.auto_self_test: int = (
            (1 if auto_self_test != 0 else 0) if auto_self_test >= 0 else DEFAULT_SELF_TEST_AUTO
        )
        self.hb_req_boot: int = (
            (1 if hb_require_from_boot != 0 else 0)
            if hb_require_from_boot >= 0
            else DEFAULT_HB_REQUIRE_FROM_BOOT
        )
        self.scrub_en: int = 1 if scrub_en != 0 else 0
        self.tmr = TmrReg(width=16, reset_val=MODE_BOOT, scrub_en=self.scrub_en)
        self.reset()

    def reset(self) -> None:
        self.tmr.reset()
        self.node_yellow: list[int] = [0] * N_NODES
        self.node_red_breach: list[int] = [0] * N_NODES
        self.node_red_active: list[int] = [0] * N_NODES
        self.node_crit_breach: list[int] = [0] * N_NODES
        self.node_crit_active: list[int] = [0] * N_NODES
        self.blind_node: list[int] = [0] * N_NODES
        self.red_cnt: list[int] = [0] * N_NODES
        self.crit_cnt: list[int] = [0] * N_NODES
        self.last_red_temp: int = 0
        self.last_crit_temp: int = 0

        self.cmd_mw: list[int] = list(INIT_CMD_MW)
        # Voted heater-enable flag (u_tmr_aux bit 0 in supervisor.v, review I1):
        # set by an accepted heater_1 SET_LOAD, cleared when the heater command is 0.
        self.heater_en: int = 0
        self.pwr_over: list[int] = [0] * N_GROUPS
        self.pwr_tripped: list[int] = [0] * N_GROUPS
        self.faulted_groups: list[int] = [0] * N_GROUPS
        self.pwr_cnt: list[int] = [0] * N_GROUPS
        self.last_over_mw: int = 0

        self.hb_cnt: int = 0
        self.hb_seen: int = 0
        self.self_test_passed: int = 0

        self.ev_valid: int = 0
        self.ev_code: int = EV_NONE
        self.ev_sev: int = SEV_INFO
        self.ev_chan: int = 0
        self.ev_val: int = 0
        self.ev_lim: int = 0

        self.mc_valid: int = 0
        self.mc_from: int = MODE_BOOT
        self.mc_to: int = MODE_BOOT
        self.mc_reason: int = REASON_NONE

        self.ack_valid: int = 0
        self.ack_apid: int = 0
        self.ack_status: int = TC_ACK_ACCEPTED
        self.ack_reason: int = TC_REASON_OK

    @staticmethod
    def _unpack_tmr(val: int) -> dict[str, int]:
        return {
            "mode": val & 0x7,
            "heater_latch": (val >> 3) & 1,
            "red_latched": (val >> 4) & 1,
            "crit_latched": (val >> 5) & 1,
            "shed_mask": (val >> 6) & 0xF,
            "blind_safe": (val >> 10) & 1,
            "blind_heater": (val >> 11) & 1,
            "blind_payload": (val >> 12) & 1,
            "blind_mfr": (val >> 13) & 1,
            "blind_other": (val >> 14) & 1,
            "host_lost": (val >> 15) & 1,
        }

    @staticmethod
    def _pack_tmr(
        mode: int,
        heater_latch: int,
        red_latched: int,
        crit_latched: int,
        shed_mask: int,
        blind_safe: int,
        blind_heater: int,
        blind_payload: int,
        blind_mfr: int,
        blind_other: int,
        host_lost: int,
    ) -> int:
        return (
            ((host_lost & 1) << 15)
            | ((blind_other & 1) << 14)
            | ((blind_mfr & 1) << 13)
            | ((blind_payload & 1) << 12)
            | ((blind_heater & 1) << 11)
            | ((blind_safe & 1) << 10)
            | ((shed_mask & 0xF) << 6)
            | ((crit_latched & 1) << 5)
            | ((red_latched & 1) << 4)
            | ((heater_latch & 1) << 3)
            | (mode & 0x7)
        )

    def outputs(self, rst: int = 0, arm_switch: int = 1) -> SupervisorOutputs:
        t_val = self.tmr.voted
        t = self._unpack_tmr(t_val)
        mode = t["mode"]
        shed_mask = t["shed_mask"]
        heater_latch = t["heater_latch"]
        host_lost = t["host_lost"]
        blind_any = (
            t["blind_safe"]
            | t["blind_heater"]
            | t["blind_payload"]
            | t["blind_mfr"]
            | t["blind_other"]
            | (1 if any(self.blind_node) else 0)
        )
        heater_gate = (
            1
            if (
                (not rst)
                and (mode in (MODE_NOMINAL, MODE_DEGRADED))
                and (not heater_latch)
                and (not ((shed_mask >> GROUP_HEATER_1) & 1))
                and bool(arm_switch)
                and bool(self.heater_en)
            )
            else 0
        )
        if not heater_gate:
            heater_duty_q10 = 0
        else:
            raw_q10 = (self.cmd_mw[GROUP_HEATER_1] * 105) >> 10
            if self.cmd_mw[GROUP_HEATER_1] >= PWR_CMD_MAX_MW or raw_q10 >= 1024:
                heater_duty_q10 = 1024
            else:
                heater_duty_q10 = raw_q10

        en0 = 1 if self.cmd_mw[0] != 0 else 0
        en1 = 1 if ((not ((SWITCHABLE_GROUP_MASK >> 1) & 1)) or self.cmd_mw[1] != 0) else 0
        en2 = heater_gate
        en3 = 1 if (self.cmd_mw[3] != 0 and not ((shed_mask >> 3) & 1)) else 0
        load_enable = en0 | (en1 << 1) | (en2 << 2) | (en3 << 3)
        group_power_mw = (
            (self.cmd_mw[0] & 0xFFFF)
            | ((self.cmd_mw[1] & 0xFFFF) << 16)
            | ((self.cmd_mw[2] & 0xFFFF) << 32)
            | ((self.cmd_mw[3] & 0xFFFF) << 48)
        )
        faulted_mask = 0
        for gi in range(N_GROUPS):
            if self.faulted_groups[gi]:
                faulted_mask |= 1 << gi
        return SupervisorOutputs(
            mode=mode,
            heater_gate=heater_gate,
            heater_duty_q10=heater_duty_q10,
            load_enable=load_enable,
            shed_mask=shed_mask,
            faulted_groups=faulted_mask,
            group_power_mw=group_power_mw,
            host_lost=host_lost,
            heater_latched=heater_latch,
            sensor_blind=blind_any,
            self_test_passed=self.self_test_passed,
            tmr_mismatch=self.tmr.mismatch,
            tmr_mismatch_count=self.tmr.mismatch_count,
            tmr_state_a=self.tmr.reg_a,
            tmr_state_b=self.tmr.reg_b,
            tmr_state_c=self.tmr.reg_c,
            ev_valid=self.ev_valid,
            ev_code=self.ev_code,
            ev_sev=self.ev_sev,
            ev_chan=self.ev_chan,
            ev_val=self.ev_val,
            ev_lim=self.ev_lim,
            mc_valid=self.mc_valid,
            mc_from=self.mc_from,
            mc_to=self.mc_to,
            mc_reason=self.mc_reason,
            ack_valid=self.ack_valid,
            ack_apid=self.ack_apid,
            ack_status=self.ack_status,
            ack_reason=self.ack_reason,
        )

    def step(
        self,
        rst: int = 0,
        tick_ms: int = 0,
        th_valid: int = 0,
        th_node: int = 0,
        th_temp: int = 0,
        th_flags: int = 0,
        pw_valid: int = 0,
        pw_group: int = 0,
        pw_power_mw: int = 0,
        hb_valid: int = 0,
        rec_valid: int = 0,
        load_valid: int = 0,
        load_group: int = 0,
        load_auth: int = 0,
        load_power_mw: int = 0,
        self_test_done: int = 0,
        self_test_ok: int = 0,
        arm_switch: int = 1,
        fi_tmr_a: int = 0,
        fi_tmr_b: int = 0,
        fi_tmr_c: int = 0,
    ) -> SupervisorOutputs:
        if rst:
            self.reset()
            return self.outputs(rst=1, arm_switch=arm_switch)

        th_node_u = int(th_node) & 0xF
        th_temp_s = _to_s16(th_temp)
        th_flags_u = int(th_flags) & 0xFF
        pw_group_u = int(pw_group) & 0x7
        pw_power_u = int(pw_power_mw) & 0xFFFF
        load_group_u = int(load_group) & 0x7
        load_power_u = int(load_power_mw) & 0xFFFF

        t_voted = self.tmr.voted
        t_cur = self._unpack_tmr(t_voted)

        mode_v = t_cur["mode"]
        heater_latch_v = t_cur["heater_latch"]
        red_latched_v = t_cur["red_latched"]
        crit_latched_v = t_cur["crit_latched"]
        shed_mask_v = t_cur["shed_mask"]
        blind_safe_v = t_cur["blind_safe"]
        blind_heater_v = t_cur["blind_heater"]
        blind_payload_v = t_cur["blind_payload"]
        blind_mfr_v = t_cur["blind_mfr"]
        blind_other_v = t_cur["blind_other"]
        host_lost_v = t_cur["host_lost"]

        # Copy mutable next state
        ny = list(self.node_yellow)
        nrb = list(self.node_red_breach)
        nra = list(self.node_red_active)
        ncb = list(self.node_crit_breach)
        nca = list(self.node_crit_active)
        nbn = list(self.blind_node)
        nrc = list(self.red_cnt)
        ncc = list(self.crit_cnt)
        n_last_red = self.last_red_temp
        n_last_crit = self.last_crit_temp

        ncmd = list(self.cmd_mw)
        heater_set = False
        npo = list(self.pwr_over)
        npt = list(self.pwr_tripped)
        nfg = list(self.faulted_groups)
        npc = list(self.pwr_cnt)
        n_last_over = self.last_over_mw

        nhb_cnt = self.hb_cnt
        nhb_seen = self.hb_seen
        nst_pass = self.self_test_passed

        nmode = mode_v
        nheater_latch = heater_latch_v
        nred_latched = red_latched_v
        ncrit_latched = crit_latched_v
        nshed = shed_mask_v
        nbs = blind_safe_v
        nbh = blind_heater_v
        nbp = blind_payload_v
        nbm = blind_mfr_v
        nbo = blind_other_v
        nhl = host_lost_v

        ev_valid = 0
        ev_code = EV_NONE
        ev_sev = SEV_INFO
        ev_chan = 0
        ev_val = 0
        ev_lim = 0

        mc_valid = 0
        mc_from = mode_v
        mc_to = mode_v
        mc_reason = REASON_NONE

        ack_valid = 0
        ack_apid = 0
        ack_status = TC_ACK_ACCEPTED
        ack_reason = TC_REASON_OK

        th_yellow_new = False
        th_blind_new = False
        th_blind_is_safe = False

        # 1. Self-test completion
        st_trigger = (mode_v == MODE_BOOT) and (
            bool(self_test_done)
            or (
                bool(self.auto_self_test)
                and any((th_valid, pw_valid, hb_valid, load_valid, rec_valid, tick_ms))
            )
        )
        st_ok_eff = bool(self_test_ok) if self_test_done else True
        if st_trigger:
            nst_pass = 1 if st_ok_eff else 0
            if not st_ok_eff:
                nmode = MODE_SURVIVAL
                nshed |= MODE_CAP_LIMITED_MASK[MODE_SURVIVAL]
                ncmd[GROUP_HEATER_1] = 0
                ncmd[GROUP_PAYLOAD] = 0
                mc_valid, mc_from, mc_to, mc_reason = (
                    1, MODE_BOOT, MODE_SURVIVAL, REASON_SELF_TEST_FAIL
                )
                ev_valid, ev_code, ev_sev = 1, EV_FDIR_SELF_TEST_FAIL, SEV_RED
            elif crit_latched_v or any(self.node_crit_active):
                nmode = MODE_SURVIVAL
                nshed |= MODE_CAP_LIMITED_MASK[MODE_SURVIVAL]
                ncmd[GROUP_HEATER_1] = 0
                ncmd[GROUP_PAYLOAD] = 0
                mc_valid, mc_from, mc_to, mc_reason = (
                    1, MODE_BOOT, MODE_SURVIVAL, REASON_LIMIT_CRITICAL
                )
                ev_valid, ev_code, ev_sev = 1, EV_FDIR_SELF_TEST_PASS, SEV_INFO
            elif host_lost_v or red_latched_v or any(self.node_red_active) or blind_safe_v:
                nmode = MODE_SAFE
                nshed |= MODE_CAP_LIMITED_MASK[MODE_SAFE]
                ncmd[GROUP_HEATER_1] = 0
                ncmd[GROUP_PAYLOAD] = 0
                reason = (
                    REASON_SAFE_NODE_BLIND
                    if blind_safe_v
                    else (REASON_HOST_LOST if host_lost_v else REASON_LIMIT_RED)
                )
                mc_valid, mc_from, mc_to, mc_reason = 1, MODE_BOOT, MODE_SAFE, reason
                ev_valid, ev_code, ev_sev = 1, EV_FDIR_SELF_TEST_PASS, SEV_INFO
            elif (
                blind_heater_v
                or blind_payload_v
                or blind_mfr_v
                or blind_other_v
                or any(self.blind_node)
            ):
                nmode = MODE_DEGRADED
                mc_valid, mc_from, mc_to, mc_reason = (
                    1, MODE_BOOT, MODE_DEGRADED, REASON_SENSOR_ISOLATED
                )
                ev_valid, ev_code, ev_sev = 1, EV_FDIR_SELF_TEST_PASS, SEV_INFO
            else:
                nmode = MODE_NOMINAL
                mc_valid, mc_from, mc_to, mc_reason = (
                    1, MODE_BOOT, MODE_NOMINAL, REASON_SELF_TEST_OK
                )
                ev_valid, ev_code, ev_sev = 1, EV_FDIR_SELF_TEST_PASS, SEV_INFO

        # 2. Thermal sample evaluation
        th_node_ok = th_node_u < N_NODES
        th_sample_plaus_fail = bool(th_valid) and th_node_ok and ((th_flags_u & 0x0E) != 0)
        th_sample_valid = (
            bool(th_valid)
            and th_node_ok
            and ((th_flags_u & 0x01) != 0)
            and ((th_flags_u & 0x0E) == 0)
        )
        sel_yellow_q7 = NODE_YELLOW_Q7[th_node_u] if th_node_ok else 0

        if th_sample_plaus_fail:
            bit = 1 << th_node_u
            if not self.blind_node[th_node_u]:
                th_blind_new = True
                th_blind_is_safe = bool(SAFE_NODE_MASK & bit)
            nbn[th_node_u] = 1
            nrb[th_node_u] = 0
            ncb[th_node_u] = 0
            nrc[th_node_u] = 0
            ncc[th_node_u] = 0
            if BLIND_SAFE_MASK & bit:
                nbs = 1
            if BLIND_HEATER_MASK & bit:
                nbh = 1
            if BLIND_PAYLOAD_MASK & bit:
                nbp = 1
            if BLIND_MFR_MASK & bit:
                nbm = 1
            if BLIND_OTHER_MASK & bit:
                nbo = 1

            if SAFE_NODE_MASK & bit:
                if nmode in (MODE_NOMINAL, MODE_DEGRADED):
                    mc_valid, mc_from, mc_to, mc_reason = (
                        1, mode_v, MODE_SAFE, REASON_SAFE_NODE_BLIND
                    )
                    nmode = MODE_SAFE
                    nshed |= MODE_CAP_LIMITED_MASK[MODE_SAFE]
                    ncmd[GROUP_HEATER_1] = 0
                    ncmd[GROUP_PAYLOAD] = 0
            else:
                shed_vec = 0
                if GROUP_HEATS_NODE_MASK[GROUP_HEATER_1] & bit:
                    shed_vec |= 1 << GROUP_HEATER_1
                    ncmd[GROUP_HEATER_1] = 0
                if GROUP_HEATS_NODE_MASK[GROUP_PAYLOAD] & bit:
                    shed_vec |= 1 << GROUP_PAYLOAD
                    ncmd[GROUP_PAYLOAD] = 0
                nshed |= shed_vec
                if nmode == MODE_NOMINAL:
                    mc_valid, mc_from, mc_to, mc_reason = (
                        1, mode_v, MODE_DEGRADED, REASON_SENSOR_ISOLATED
                    )
                    nmode = MODE_DEGRADED
        elif th_sample_valid:
            red_q7 = NODE_RED_Q7[th_node_u]
            crit_q7 = NODE_CRIT_Q7[th_node_u]
            if th_temp_s >= red_q7:
                n_last_red = th_temp_s & 0xFFFF
            if th_temp_s >= crit_q7:
                n_last_crit = th_temp_s & 0xFFFF

            if th_temp_s >= sel_yellow_q7 and not self.node_yellow[th_node_u]:
                ny[th_node_u] = 1
                th_yellow_new = True
            elif th_temp_s < sel_yellow_q7 - THERM_HYST_Q7:
                ny[th_node_u] = 0

            if th_temp_s >= red_q7:
                nrb[th_node_u] = 1
            else:
                nrb[th_node_u] = 0
                nrc[th_node_u] = 0
            if th_temp_s < red_q7 - THERM_HYST_Q7:
                nra[th_node_u] = 0

            if th_temp_s >= crit_q7:
                ncb[th_node_u] = 1
            else:
                ncb[th_node_u] = 0
                ncc[th_node_u] = 0
            if th_temp_s < crit_q7 - THERM_HYST_Q7:
                nca[th_node_u] = 0

        # 3. Thermal persistence timers
        red_trip_mask = 0
        crit_trip_mask = 0
        if tick_ms:
            for ni in range(N_NODES):
                if nrb[ni] and not nra[ni]:
                    s = nrc[ni] + 1
                    if s >= self.therm_persist:
                        nra[ni] = 1
                        red_trip_mask |= 1 << ni
                        nrc[ni] = self.therm_persist
                    else:
                        nrc[ni] = s
                if ncb[ni] and not nca[ni]:
                    s = ncc[ni] + 1
                    if s >= self.therm_persist:
                        nca[ni] = 1
                        crit_trip_mask |= 1 << ni
                        ncc[ni] = self.therm_persist
                    else:
                        ncc[ni] = s

        crit_trip_any = crit_trip_mask != 0
        red_trip_any = red_trip_mask != 0
        crit_trip_idx = 0
        red_trip_idx = 0
        for ni in range(N_NODES - 1, -1, -1):
            if (crit_trip_mask >> ni) & 1:
                crit_trip_idx = ni
            if (red_trip_mask >> ni) & 1:
                red_trip_idx = ni

        if red_trip_any:
            nred_latched = 1
            nheater_latch = 1
            nshed |= MODE_CAP_LIMITED_MASK[MODE_SAFE]
            ncmd[GROUP_HEATER_1] = 0
            ncmd[GROUP_PAYLOAD] = 0
            if nmode in (MODE_NOMINAL, MODE_DEGRADED):
                mc_valid, mc_from, mc_to, mc_reason = (
                    1, mode_v, MODE_SAFE, REASON_LIMIT_RED
                )
                nmode = MODE_SAFE

        if crit_trip_any:
            ncrit_latched = 1
            nheater_latch = 1
            nshed |= MODE_CAP_LIMITED_MASK[MODE_SURVIVAL]
            ncmd[GROUP_HEATER_1] = 0
            ncmd[GROUP_PAYLOAD] = 0
            if nmode != MODE_SURVIVAL:
                mc_valid, mc_from, mc_to, mc_reason = (
                    1, mode_v, MODE_SURVIVAL, REASON_LIMIT_CRITICAL
                )
                nmode = MODE_SURVIVAL

        # 4. Power sample evaluation & persistence timers
        pw_sample_valid = bool(pw_valid) and pw_group_u < N_GROUPS
        pw_is_over = False
        if pw_sample_valid:
            pw_is_over = pw_power_u > (self.cmd_mw[pw_group_u] + PWR_MARGIN_MW)
            if pw_is_over:
                n_last_over = pw_power_u
            npo[pw_group_u] = 1 if pw_is_over else 0
            if not pw_is_over:
                npc[pw_group_u] = 0

        pw_trip_mask = 0
        if tick_ms:
            for gi in range(N_GROUPS):
                if npo[gi] and not npt[gi]:
                    s = npc[gi] + 1
                    if s >= self.pwr_persist:
                        npt[gi] = 1
                        pw_trip_mask |= 1 << gi
                        npc[gi] = self.pwr_persist
                    else:
                        npc[gi] = s

        pw_trip_any = pw_trip_mask != 0
        pw_trip_idx = 0
        for gi in range(N_GROUPS - 1, -1, -1):
            if (pw_trip_mask >> gi) & 1:
                pw_trip_idx = gi
                if not ((PROTECTED_GROUP_MASK >> gi) & 1):
                    nfg[gi] = 1
                    nshed |= 1 << gi
                    if gi in (GROUP_HEATER_1, GROUP_PAYLOAD):
                        ncmd[gi] = 0

        if pw_trip_any and nmode in (MODE_NOMINAL, MODE_DEGRADED):
            mc_valid, mc_from, mc_to, mc_reason = (
                1, mode_v, MODE_SAFE, REASON_OVERCURRENT
            )
            nmode = MODE_SAFE
            nshed |= MODE_CAP_LIMITED_MASK[MODE_SAFE]
            ncmd[GROUP_HEATER_1] = 0
            ncmd[GROUP_PAYLOAD] = 0

        # 5. Heartbeat watchdog
        hb_trip = False
        if hb_valid:
            nhb_seen = 1
            nhb_cnt = 0
            nhl = 0
        elif tick_ms and (self.hb_req_boot or self.hb_seen) and not host_lost_v:
            s = self.hb_cnt + 1
            if s >= self.hb_timeout:
                nhb_cnt = self.hb_timeout
                nhl = 1
                hb_trip = True
                if nmode in (MODE_NOMINAL, MODE_DEGRADED):
                    mc_valid, mc_from, mc_to, mc_reason = (
                        1, mode_v, MODE_SAFE, REASON_HOST_LOST
                    )
                    nmode = MODE_SAFE
                    nshed |= MODE_CAP_LIMITED_MASK[MODE_SAFE]
                    ncmd[GROUP_HEATER_1] = 0
                    ncmd[GROUP_PAYLOAD] = 0
            else:
                nhb_cnt = s

        # 6. MODE_RECOVER
        all_hot_mask = 0
        for ni in range(N_NODES):
            if nrb[ni] or nra[ni] or ncb[ni] or nca[ni]:
                all_hot_mask |= 1 << ni
        recover_blocked = (
            (all_hot_mask != 0)
            or any(npo)
            or crit_trip_any
            or red_trip_any
            or pw_trip_any
            or hb_trip
        )
        recover_accepted = False
        if rec_valid:
            ack_valid = 1
            ack_apid = APID_TC_MODE_RECOVER
            if mode_v == MODE_BOOT:
                ack_status, ack_reason = TC_ACK_REJECTED, TC_REASON_RECOVER_BOOT
            elif nmode == MODE_NOMINAL:
                ack_status, ack_reason = TC_ACK_REJECTED, TC_REASON_RECOVER_ILLEGAL
            elif recover_blocked:
                ack_status, ack_reason = TC_ACK_REJECTED, TC_REASON_RECOVER_BREACH
            else:
                recover_accepted = True
                ack_status, ack_reason = TC_ACK_ACCEPTED, TC_REASON_OK
                mc_valid, mc_from, mc_to, mc_reason = 1, nmode, MODE_NOMINAL, REASON_RECOVER
                nmode = MODE_NOMINAL
                nheater_latch = 0
                nred_latched = 0
                ncrit_latched = 0
                nshed = 0
                nbn = [0] * N_NODES
                nbs = nbh = nbp = nbm = nbo = 0
                nfg = [0] * N_GROUPS
                npt = [0] * N_GROUPS
                npc = [0] * N_GROUPS
                nhb_cnt = 0
                nhl = 0

        # 7. SET_LOAD
        ld_reject = False
        ld_rej_reason = TC_REASON_OK
        ld_lim_val = 0
        if load_valid:
            if not rec_valid:
                ack_valid = 1
                ack_apid = APID_TC_SET_LOAD
            if load_group_u >= N_GROUPS:
                ld_reject = True
                ld_rej_reason = TC_REASON_BAD_GROUP
                ld_lim_val = 0
            else:
                ld_cur = ncmd[load_group_u]
                if load_group_u == GROUP_HEATER_1 and not self.heater_en:
                    ld_cur = 0
                ld_is_inc = load_power_u > ld_cur
                ld_heats = GROUP_HEATS_NODE_MASK[load_group_u]
                eff_blind = 0
                for ni in range(N_NODES):
                    if nbn[ni]:
                        eff_blind |= 1 << ni
                if nbs:
                    eff_blind |= BLIND_SAFE_MASK
                if nbh:
                    eff_blind |= BLIND_HEATER_MASK
                if nbp:
                    eff_blind |= BLIND_PAYLOAD_MASK
                if nbm:
                    eff_blind |= BLIND_MFR_MASK
                ld_hot = (ld_heats & all_hot_mask) != 0
                ld_blind = (ld_heats & eff_blind) != 0
                ld_mode_cap0 = ((MODE_CAP_LIMITED_MASK[nmode] >> load_group_u) & 1) != 0

                if not ((SWITCHABLE_GROUP_MASK >> load_group_u) & 1):
                    ld_reject, ld_rej_reason, ld_lim_val = True, TC_REASON_MODE_FORBIDDEN, ld_cur
                elif ld_is_inc and nfg[load_group_u]:
                    ld_reject, ld_rej_reason, ld_lim_val = True, TC_REASON_LOAD_FAULTED, ld_cur
                elif (
                    ld_is_inc
                    and ((HEATER_GROUP_MASK >> load_group_u) & 1)
                    and (nheater_latch or nmode != MODE_NOMINAL)
                ):
                    ld_reject = True
                    ld_rej_reason = (
                        TC_REASON_LOAD_HOT if nheater_latch else TC_REASON_MODE_FORBIDDEN
                    )
                    ld_lim_val = ld_cur
                elif ld_is_inc and ld_hot:
                    ld_reject, ld_rej_reason, ld_lim_val = True, TC_REASON_LOAD_HOT, ld_cur
                elif ld_is_inc and ld_blind:
                    ld_reject, ld_rej_reason, ld_lim_val = True, TC_REASON_LOAD_BLIND, ld_cur
                elif ld_is_inc and load_power_u > PWR_CMD_MAX_MW:
                    ld_reject, ld_rej_reason, ld_lim_val = True, TC_REASON_LOAD_MAX, PWR_CMD_MAX_MW
                elif ld_is_inc and (not load_auth) and ((HEATER_GROUP_MASK >> load_group_u) & 1):
                    ld_reject, ld_rej_reason, ld_lim_val = (
                        True, TC_REASON_LOAD_HEATER_UNAUTH, ld_cur
                    )
                elif ld_is_inc and (not load_auth) and load_power_u > GROUP_MAX_MW[load_group_u]:
                    ld_reject, ld_rej_reason, ld_lim_val = (
                        True, TC_REASON_LOAD_HAZARD_UNAUTH, GROUP_MAX_MW[load_group_u]
                    )
                elif ld_mode_cap0 and load_power_u != 0:
                    ld_reject, ld_rej_reason, ld_lim_val = True, TC_REASON_LOAD_CAPPED, 0
                else:
                    ncmd[load_group_u] = load_power_u
                    if load_group_u == GROUP_HEATER_1:
                        heater_set = True

            if not rec_valid:
                if ld_reject:
                    ack_status, ack_reason = TC_ACK_REJECTED, ld_rej_reason
                else:
                    ack_status, ack_reason = TC_ACK_ACCEPTED, TC_REASON_OK

        # 8. Event priority
        if crit_trip_any:
            ev_valid = 1
            ev_code = EV_FDIR_LIMIT_CRITICAL
            ev_sev = SEV_RED
            ev_chan = crit_trip_idx
            ev_t = (
                th_temp_s
                if (th_sample_valid and th_temp_s >= NODE_CRIT_Q7[th_node_u])
                else self.last_crit_temp
            )
            ev_val = _sext16_to_u32(ev_t)
            ev_lim = _sext16_to_u32(NODE_CRIT_Q7[crit_trip_idx])
        elif red_trip_any:
            ev_valid = 1
            ev_code = EV_FDIR_LIMIT_RED
            ev_sev = SEV_RED
            ev_chan = red_trip_idx
            ev_t = (
                th_temp_s
                if (th_sample_valid and th_temp_s >= NODE_RED_Q7[th_node_u])
                else self.last_red_temp
            )
            ev_val = _sext16_to_u32(ev_t)
            ev_lim = _sext16_to_u32(NODE_RED_Q7[red_trip_idx])
        elif pw_trip_any:
            ev_valid = 1
            ev_code = EV_FDIR_OVERCURRENT
            ev_sev = SEV_RED
            ev_chan = pw_trip_idx
            ev_val = (pw_power_u if (pw_sample_valid and pw_is_over) else self.last_over_mw) & 0xFFFF
            ev_lim = (self.cmd_mw[pw_trip_idx] + PWR_MARGIN_MW) & 0xFFFFFFFF
        elif hb_trip:
            ev_valid = 1
            ev_code = EV_FDIR_HOST_LOST
            ev_sev = SEV_RED
            ev_chan = 0
            ev_val = nhb_cnt
            ev_lim = self.hb_timeout
        elif th_blind_new:
            ev_valid = 1
            ev_code = EV_FDIR_SENSOR_BLIND
            ev_sev = SEV_RED if th_blind_is_safe else SEV_YELLOW
            ev_chan = th_node_u
            ev_val = th_flags_u
            ev_lim = 0
        elif th_yellow_new and not st_trigger:
            ev_valid = 1
            ev_code = EV_FDIR_LIMIT_YELLOW
            ev_sev = SEV_YELLOW
            ev_chan = th_node_u
            ev_val = _sext16_to_u32(th_temp_s)
            ev_lim = _sext16_to_u32(sel_yellow_q7)
        elif recover_accepted:
            ev_valid = 1
            ev_code = EV_FDIR_RECOVER
            ev_sev = SEV_INFO
            ev_chan = 0
            ev_val = mode_v
            ev_lim = MODE_NOMINAL
        elif load_valid and ld_reject and not st_trigger:
            ev_valid = 1
            ev_code = EV_FDIR_CMD_BLOCKED
            ev_sev = SEV_INFO
            ev_chan = load_group_u
            ev_val = load_power_u
            ev_lim = ld_lim_val

        # 9. Commit TMR state and non-TMR registers
        tmr_next = self._pack_tmr(
            mode=nmode,
            heater_latch=nheater_latch,
            red_latched=nred_latched,
            crit_latched=ncrit_latched,
            shed_mask=nshed,
            blind_safe=nbs,
            blind_heater=nbh,
            blind_payload=nbp,
            blind_mfr=nbm,
            blind_other=nbo,
            host_lost=nhl,
        )
        tmr_en = 1 if (tmr_next != t_voted) else 0
        self.tmr.step(
            rst=0,
            en=tmr_en,
            d=tmr_next,
            fi_a=fi_tmr_a,
            fi_b=fi_tmr_b,
            fi_c=fi_tmr_c,
        )

        self.node_yellow = ny
        self.node_red_breach = nrb
        self.node_red_active = nra
        self.node_crit_breach = ncb
        self.node_crit_active = nca
        self.blind_node = nbn
        self.red_cnt = nrc
        self.crit_cnt = ncc
        self.last_red_temp = n_last_red
        self.last_crit_temp = n_last_crit

        self.heater_en = 1 if ((heater_set or self.heater_en) and ncmd[GROUP_HEATER_1] != 0) else 0
        self.cmd_mw = ncmd
        self.pwr_over = npo
        self.pwr_tripped = npt
        self.faulted_groups = nfg
        self.pwr_cnt = npc
        self.last_over_mw = n_last_over

        self.hb_cnt = nhb_cnt
        self.hb_seen = nhb_seen
        self.self_test_passed = nst_pass

        self.ev_valid = ev_valid
        self.ev_code = ev_code
        self.ev_sev = ev_sev
        self.ev_chan = ev_chan
        self.ev_val = ev_val
        self.ev_lim = ev_lim

        self.mc_valid = mc_valid
        self.mc_from = mc_from
        self.mc_to = mc_to
        self.mc_reason = mc_reason

        self.ack_valid = ack_valid
        self.ack_apid = ack_apid
        self.ack_status = ack_status
        self.ack_reason = ack_reason

        return self.outputs(rst=0, arm_switch=arm_switch)
