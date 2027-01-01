"""Pure-integer replay-injection golden model for ``fpga/rtl/zvezda_avionics.v``.

Uses Python ints only (no floats, no numpy) per ``fpga/CONTRACTS.md``.
Produces byte-identical CCSDS TM output to Icarus Verilog 12.0 and Verilator
5.020 in replay-injection mode (TC ``0x286 SET_INJECT_MODE`` = 1).

Replay-injection timing convention:
  - ``SET_INJECT_MODE(1)`` gates off free-running ``tick_ms``, ``echo_timer``,
    ``i2c_master``, and periodic ``HK``; it resets ``inject_time_us = 0`` and
    ``last_tick_t_us = 0``.
  - Each valid ``INJECT_SAMPLE`` updates ``inject_time_us = sample_t_us``.
    Every emitted TM packet header uses ``t_us = inject_time_us`` (zero-extended
    to uint64).
  - ``supervisor.tick_ms`` pulses once per ``INJECT_SAMPLE`` whose unsigned
    ``sample_t_us >= last_tick_t_us`` and
    ``sample_t_us - last_tick_t_us >= sup_tick_div_ms * 1000``, updating
    ``last_tick_t_us = sample_t_us`` (multi-tick jumps emit one pulse).
  - ``HEARTBEAT`` in inject mode emits ``0x230 HK`` deterministically after
    ``0x240 TC_ACK`` (and any mode/event pulses triggered by the heartbeat).
  - ``logic_probe`` samples once after each executed TC in inject mode (except
    ``PROBE_ARM``), and twice on ``FAULT_INJECT`` (target 0..2): once on the
    flipped cycle (``fi_active=1``) and once on the scrubbed cycle
    (``fi_active=0``). Once ``done`` rises, ``0x270 PROBE`` chunks of up to 8
    uint32 words follow immediately after that TC's other TM packets.

Bench-only replay (review C1): ``replay_en`` mirrors the RTL ``REPLAY_EN``
parameter. With ``replay_en=0`` (iCEBreaker board build) ``SET_INJECT_MODE`` is
rejected with ``TC_ACK`` status 2 / ``TC_REASON_DISABLED`` and inject mode never
activates. The model defaults to ``replay_en=1`` because it only models replay.
While inject mode is active the physical heater pin is forced to 0
(:meth:`AvionicsGolden.heater_pin`); TM still reports the supervisor's internal
heater decision.

Canonical packed 32-bit ``logic_probe`` word layout (event bits in ``[15:0]``):
  ``[2:0] mode[2:0]``, ``[3] heater_gate``, ``[4] tmr_mismatch`` (``0x0010``),
  ``[5] dup_mismatch`` (``0x0020``), ``[6] fi_active`` (``0x0040``),
  ``[7] inject_mode``, ``[15:8] tmr_state_a[7:0]``,
  ``[23:16] tmr_state_b[7:0]``, ``[31:24] tmr_state_c[7:0]``.
"""
from __future__ import annotations

import struct

from golden.ccsds import Deframer, Framer
from golden.codes import (
    APID_TC_FAULT_INJECT,
    APID_TC_HEARTBEAT,
    APID_TC_INJECT_SAMPLE,
    APID_TC_MODE_RECOVER,
    APID_TC_PROBE_ARM,
    APID_TC_SET_INJECT_MODE,
    APID_TC_SET_LOAD,
    APID_TM_CUSUM,
    APID_TM_EVENT,
    APID_TM_HK,
    APID_TM_MODE,
    APID_TM_POWER,
    APID_TM_PROBE,
    APID_TM_TC_ACK,
    APID_TM_THERMAL,
    EV_ANOM_CUSUM,
    EV_SEU_DUP_MISMATCH,
    EV_SEU_TMR_MISMATCH,
    FAULT_TARGET_DUP_B,
    FAULT_TARGET_TMR_B,
    FAULT_TARGET_TMR_C,
    HK_FLAG_FAULT_INJ_EN,
    HK_FLAG_HEATER_GATE,
    HK_FLAG_HOST_LOST,
    HK_FLAG_INJECT_MODE,
    HK_FLAG_SELF_TEST_OK,
    HK_FLAG_SENSOR_BLIND,
    HK_FLAG_THERM_LATCH,
    INJECT_KIND_POWER,
    INJECT_KIND_RESIDUAL,
    INJECT_KIND_THERMAL,
    SEV_YELLOW,
    TC_ACK_COMPLETED,
    TC_ACK_REJECTED,
    TC_REASON_BAD_GROUP,
    TC_REASON_BAD_LEN,
    TC_REASON_BAD_NODE,
    TC_REASON_BAD_TARGET,
    TC_REASON_DISABLED,
    TC_REASON_MODE_FORBIDDEN,
    TC_REASON_OK,
    TC_REASON_UNKNOWN_APID,
)
from golden.dsp import Cusum, Plausibility
from golden.probe import LogicProbeModel
from golden.seu import DupCompare, FaultInjector
from golden.supervisor import (
    PROTECTED_GROUP_MASK,
    PWR_MARGIN_MW,
    SupervisorGolden,
    SupervisorOutputs,
)

PROBE_CHUNK_WORDS: int = 8

_TM_ACK = struct.Struct(">HHBB")
_TM_MODE = struct.Struct(">BBH")
_TM_EVENT = struct.Struct(">HBBII")
_TM_THERMAL = struct.Struct(">BBH")
_TM_POWER = struct.Struct(">BBH")
_TM_CUSUM = struct.Struct(">BBHII")
_TM_HK = struct.Struct(">BBBBHHHHI")
_TM_PROBE_HDR = struct.Struct(">HH")


def _to_s16(v: int) -> int:
    u = int(v) & 0xFFFF
    return u - 0x10000 if u >= 0x8000 else u


def _pack_cusum_word(flags: int, res: int, g_pos: int, g_neg: int) -> int:
    return (
        ((flags & 0xFF) << 80)
        | ((res & 0xFFFF) << 64)
        | ((g_pos & 0xFFFFFFFF) << 32)
        | (g_neg & 0xFFFFFFFF)
    )


class AvionicsGolden:
    """Bit-exact replay-injection golden model of ``zvezda_avionics.v``."""

    def __init__(
        self,
        *,
        fault_inject_en: int = 1,
        replay_en: int = 1,
        therm_persist_ticks: int = 500,
        pwr_persist_ticks: int = 2000,
        hb_timeout_ticks: int = 5000,
        auto_self_test: int = 1,
        hb_require_from_boot: int = 1,
        scrub_en: int = 1,
        cusum_k: int = 32,
        cusum_h: int = 305,
        cusum_g_w: int = 32,
        probe_depth: int = 128,
        arm_switch: int = 1,
        sup_tick_div_ms: int = 1,
    ) -> None:
        self.fault_inject_en = 1 if int(fault_inject_en) != 0 else 0
        self.replay_en = 1 if int(replay_en) != 0 else 0
        self.cusum_k = int(cusum_k) & 0xFFFF
        self.cusum_h = int(cusum_h) & 0xFFFFFFFF
        self.cusum_g_w = int(cusum_g_w)
        self.probe_depth = int(probe_depth)
        self.arm_switch = 1 if int(arm_switch) != 0 else 0
        self.sup_tick_div_ms = max(1, int(sup_tick_div_ms))
        self.inj_tick_us = self.sup_tick_div_ms * 1000

        self.framer = Framer(max_payload=64)
        self.deframer = Deframer(max_payload=32)
        self.plaus = Plausibility(lo=-12800, hi=19200, max_delta=1280, stuck_n=300)
        self.cusum_a = Cusum(
            k=self.cusum_k, h=self.cusum_h, reset_on_alarm=False, g_width=self.cusum_g_w
        )
        self.cusum_b = Cusum(
            k=self.cusum_k, h=self.cusum_h, reset_on_alarm=False, g_width=self.cusum_g_w
        )
        self.dup_cmp = DupCompare(width=88)
        self.fi = FaultInjector(
            fault_inject_en=self.fault_inject_en,
            tmr_width=16,
            dup_width=16,
        )
        self.sup = SupervisorGolden(
            therm_persist_ticks=therm_persist_ticks,
            pwr_persist_ticks=pwr_persist_ticks,
            hb_timeout_ticks=hb_timeout_ticks,
            auto_self_test=auto_self_test,
            hb_require_from_boot=hb_require_from_boot,
            scrub_en=scrub_en,
        )
        self.probe = LogicProbeModel(width=32, depth=self.probe_depth)
        self.reset()

    def reset(self) -> None:
        self.framer = Framer(max_payload=64)
        self.deframer = Deframer(max_payload=32)
        self.plaus.reset()
        self.cusum_a.reset()
        self.cusum_b.reset()
        self.dup_cmp.reset()
        self.sup.reset()
        self.probe = LogicProbeModel(width=32, depth=self.probe_depth)

        self.inject_mode: int = 0
        self.inject_time_us: int = 0
        self.last_tick_t_us: int = 0
        self.dup_b_mask: int = 0
        self.rx_crc_errors: int = 0
        self.uptime_s: int = 0
        self.probe_done_d: bool = False
        self.probe_dump_pending: bool = False

    def heater_pin(self) -> int:
        """Physical ``heater_gate_o``: supervisor gate ANDed with ``!inject_mode``."""
        if self.inject_mode:
            return 0
        return self.sup.outputs(arm_switch=self.arm_switch).heater_gate

    def _probe_word(self, sup_out: SupervisorOutputs, fi_active: int) -> int:
        return (
            ((sup_out.tmr_state_c & 0xFF) << 24)
            | ((sup_out.tmr_state_b & 0xFF) << 16)
            | ((sup_out.tmr_state_a & 0xFF) << 8)
            | ((self.inject_mode & 1) << 7)
            | ((fi_active & 1) << 6)
            | ((self.dup_cmp.mismatch & 1) << 5)
            | ((sup_out.tmr_mismatch & 1) << 4)
            | ((sup_out.heater_gate & 1) << 3)
            | (sup_out.mode & 0x7)
        )

    def _hk_flags(self, sup_out: SupervisorOutputs) -> int:
        return (
            (HK_FLAG_HOST_LOST if sup_out.host_lost else 0)
            | (HK_FLAG_INJECT_MODE if self.inject_mode else 0)
            | (HK_FLAG_HEATER_GATE if sup_out.heater_gate else 0)
            | (HK_FLAG_SELF_TEST_OK if sup_out.self_test_passed else 0)
            | (HK_FLAG_FAULT_INJ_EN if self.fault_inject_en else 0)
            | (HK_FLAG_THERM_LATCH if sup_out.heater_latched else 0)
            | (HK_FLAG_SENSOR_BLIND if sup_out.sensor_blind else 0)
        )

    def _sample_probe(self, sup_out: SupervisorOutputs, fi_active: int = 0) -> None:
        if not self.inject_mode:
            return
        self.probe.sample(self._probe_word(sup_out, fi_active))
        if self.probe.done and not self.probe_done_d and self.probe.sample_count > 0:
            self.probe_dump_pending = True
        self.probe_done_d = self.probe.done

    def _emit_pending(
        self,
        *,
        ack: tuple[int, int, int, int] | None = None,
        mode_pkt: tuple[int, int, int] | None = None,
        ev_pkt: tuple[int, int, int, int, int] | None = None,
        seu_pkt: tuple[int, int, int] | None = None,
        anom_pkt: tuple[int, int] | None = None,
        therm_pkt: tuple[int, int, int] | None = None,
        pwr_pkt: tuple[int, int, int] | None = None,
        cusum_pkt: tuple[int, int, int, int, int] | None = None,
        hk_pkt: tuple[int, int, int, int, int, int, int, int, int] | None = None,
    ) -> bytes:
        t_us = self.inject_time_us
        out = bytearray()
        if ack is not None:
            out.extend(self.framer.frame(APID_TM_TC_ACK, t_us, _TM_ACK.pack(*ack)))
        if mode_pkt is not None:
            out.extend(self.framer.frame(APID_TM_MODE, t_us, _TM_MODE.pack(*mode_pkt)))
        if ev_pkt is not None:
            code, sev, chan, val, lim = ev_pkt
            out.extend(
                self.framer.frame(
                    APID_TM_EVENT,
                    t_us,
                    _TM_EVENT.pack(code, sev, chan, val & 0xFFFFFFFF, lim & 0xFFFFFFFF),
                )
            )
        if seu_pkt is not None:
            code, val, lim = seu_pkt
            out.extend(
                self.framer.frame(
                    APID_TM_EVENT,
                    t_us,
                    _TM_EVENT.pack(code, SEV_YELLOW, 0, val & 0xFFFFFFFF, lim & 0xFFFFFFFF),
                )
            )
        if anom_pkt is not None:
            chan, val = anom_pkt
            out.extend(
                self.framer.frame(
                    APID_TM_EVENT,
                    t_us,
                    _TM_EVENT.pack(
                        EV_ANOM_CUSUM, SEV_YELLOW, chan, val & 0xFFFFFFFF, self.cusum_h
                    ),
                )
            )
        if therm_pkt is not None:
            node_id, flags, temp_u16 = therm_pkt
            out.extend(self.framer.frame(APID_TM_THERMAL, t_us, _TM_THERMAL.pack(node_id, flags, temp_u16 & 0xFFFF)))
        if pwr_pkt is not None:
            grp_id, flags, mw = pwr_pkt
            out.extend(self.framer.frame(APID_TM_POWER, t_us, _TM_POWER.pack(grp_id, flags, mw & 0xFFFF)))
        if cusum_pkt is not None:
            ch, flags, res_u16, g_pos, g_neg = cusum_pkt
            out.extend(
                self.framer.frame(
                    APID_TM_CUSUM,
                    t_us,
                    _TM_CUSUM.pack(ch, flags, res_u16 & 0xFFFF, g_pos & 0xFFFFFFFF, g_neg & 0xFFFFFFFF),
                )
            )
        if hk_pkt is not None:
            out.extend(self.framer.frame(APID_TM_HK, t_us, _TM_HK.pack(*hk_pkt)))
        if self.probe_dump_pending:
            self.probe_dump_pending = False
            total = self.probe.sample_count
            base = 0
            while base < total:
                cnt = min(PROBE_CHUNK_WORDS, total - base)
                buf = bytearray(_TM_PROBE_HDR.pack(base, cnt))
                for i in range(cnt):
                    buf.extend(struct.pack(">I", self.probe.read(base + i) & 0xFFFFFFFF))
                out.extend(self.framer.frame(APID_TM_PROBE, t_us, bytes(buf)))
                base += cnt
        return bytes(out)

    def _capture_sup(
        self, sup_out: SupervisorOutputs
    ) -> tuple[tuple[int, int, int] | None, tuple[int, int, int, int, int] | None]:
        mode_pkt = (sup_out.mc_from, sup_out.mc_to, sup_out.mc_reason) if sup_out.mc_valid else None
        ev_pkt = (
            (sup_out.ev_code, sup_out.ev_sev, sup_out.ev_chan, sup_out.ev_val, sup_out.ev_lim)
            if sup_out.ev_valid
            else None
        )
        return mode_pkt, ev_pkt

    def process_tc(self, apid: int, seq: int, payload: bytes) -> bytes:
        """Process one valid CRC-checked TC packet and return raw CCSDS TM bytes."""
        n = len(payload)
        arm = self.arm_switch
        ack: tuple[int, int, int, int] | None = None
        mode_pkt = None
        ev_pkt = None
        seu_pkt = None
        anom_pkt = None
        therm_pkt = None
        pwr_pkt = None
        cusum_pkt = None
        hk_pkt = None

        if apid == APID_TC_SET_INJECT_MODE:
            if n != 1:
                return self._emit_pending(ack=(apid, seq, TC_ACK_REJECTED, TC_REASON_BAD_LEN))
            if not self.replay_en:
                return self._emit_pending(ack=(apid, seq, TC_ACK_REJECTED, TC_REASON_DISABLED))
            on = payload[0] & 1
            self.inject_mode = on
            if on:
                self.inject_time_us = 0
                self.last_tick_t_us = 0
                self.dup_b_mask = 0
            ack = (apid, seq, TC_ACK_COMPLETED, TC_REASON_OK)
            self._sample_probe(self.sup.outputs(arm_switch=arm))
            return self._emit_pending(ack=ack)

        if apid == APID_TC_HEARTBEAT:
            if n != 0:
                return self._emit_pending(ack=(apid, seq, TC_ACK_REJECTED, TC_REASON_BAD_LEN))
            sup_out = self.sup.step(hb_valid=1, arm_switch=arm)
            mode_pkt, ev_pkt = self._capture_sup(sup_out)
            ack = (apid, seq, TC_ACK_COMPLETED, TC_REASON_OK)
            if self.inject_mode:
                hk_pkt = (
                    sup_out.mode,
                    sup_out.load_enable,
                    sup_out.shed_mask,
                    self._hk_flags(sup_out),
                    sup_out.heater_duty_q10,
                    sup_out.tmr_mismatch_count,
                    self.dup_cmp.mismatch_count,
                    self.rx_crc_errors,
                    self.uptime_s,
                )
            self._sample_probe(sup_out)
            return self._emit_pending(ack=ack, mode_pkt=mode_pkt, ev_pkt=ev_pkt, hk_pkt=hk_pkt)

        if apid == APID_TC_MODE_RECOVER:
            if n != 0:
                return self._emit_pending(ack=(apid, seq, TC_ACK_REJECTED, TC_REASON_BAD_LEN))
            sup_out = self.sup.step(rec_valid=1, arm_switch=arm)
            mode_pkt, ev_pkt = self._capture_sup(sup_out)
            if sup_out.ack_valid:
                ack = (apid, seq, sup_out.ack_status, sup_out.ack_reason)
            else:
                ack = (apid, seq, TC_ACK_COMPLETED, TC_REASON_OK)
            self._sample_probe(sup_out)
            return self._emit_pending(ack=ack, mode_pkt=mode_pkt, ev_pkt=ev_pkt)

        if apid == APID_TC_SET_LOAD:
            if n != 4:
                return self._emit_pending(ack=(apid, seq, TC_ACK_REJECTED, TC_REASON_BAD_LEN))
            raw_grp, auth_b, pwr_mw = struct.unpack(">BBH", payload)
            grp = 7 if raw_grp > 7 else raw_grp
            sup_out = self.sup.step(
                load_valid=1,
                load_group=grp,
                load_auth=auth_b & 1,
                load_power_mw=pwr_mw,
                arm_switch=arm,
            )
            mode_pkt, ev_pkt = self._capture_sup(sup_out)
            if sup_out.ack_valid:
                ack = (apid, seq, sup_out.ack_status, sup_out.ack_reason)
            else:
                ack = (apid, seq, TC_ACK_COMPLETED, TC_REASON_OK)
            self._sample_probe(sup_out)
            return self._emit_pending(ack=ack, mode_pkt=mode_pkt, ev_pkt=ev_pkt)

        if apid == APID_TC_PROBE_ARM:
            if n != 4:
                return self._emit_pending(ack=(apid, seq, TC_ACK_REJECTED, TC_REASON_BAD_LEN))
            trig_mask, pre_samples = struct.unpack(">HH", payload)
            self.probe.arm(trig_mask, pre_samples)
            self.probe_done_d = False
            self.probe_dump_pending = False
            return self._emit_pending(ack=(apid, seq, TC_ACK_COMPLETED, TC_REASON_OK))

        if apid == APID_TC_FAULT_INJECT:
            if n != 4:
                return self._emit_pending(ack=(apid, seq, TC_ACK_REJECTED, TC_REASON_BAD_LEN))
            if not self.fault_inject_en or not arm:
                return self._emit_pending(ack=(apid, seq, TC_ACK_REJECTED, TC_REASON_DISABLED))
            target, bit_idx, _reserved = struct.unpack(">BBH", payload)
            if target > 3:
                return self._emit_pending(ack=(apid, seq, TC_ACK_REJECTED, TC_REASON_BAD_TARGET))

            fi_a, fi_b, fi_c, fi_dup = self.fi.eval(1, target, bit_idx)
            ack = (apid, seq, TC_ACK_COMPLETED, TC_REASON_OK)
            if target == FAULT_TARGET_DUP_B:
                self.dup_b_mask |= fi_dup
                sup_out = self.sup.outputs(arm_switch=arm)
                self._sample_probe(sup_out, fi_active=0)
                return self._emit_pending(ack=ack)

            # TC_EXEC: inject TMR bit flip into supervisor register next state
            sup_flip = self.sup.step(
                fi_tmr_a=fi_a,
                fi_tmr_b=fi_b,
                fi_tmr_c=fi_c,
                arm_switch=arm,
            )
            # TC_POST1: flipped state is observable; sample probe with fi_active=1
            flip_seen = sup_flip.tmr_mismatch
            voted_snap = self.sup.tmr.voted
            if target == FAULT_TARGET_TMR_B:
                copy_snap = sup_flip.tmr_state_b
            elif target == FAULT_TARGET_TMR_C:
                copy_snap = sup_flip.tmr_state_c
            else:
                copy_snap = sup_flip.tmr_state_a
            self._sample_probe(sup_flip, fi_active=1)

            # Advance one cycle so SCRUB_EN heals the copy and increments mismatch_count
            sup_scrub = self.sup.step(arm_switch=arm)
            # TC_POST2: record SEU event (if mismatch occurred) and sample healed state
            if flip_seen:
                seu_pkt = (EV_SEU_TMR_MISMATCH, copy_snap, voted_snap)
            self._sample_probe(sup_scrub, fi_active=0)
            return self._emit_pending(ack=ack, seu_pkt=seu_pkt)

        if apid == APID_TC_INJECT_SAMPLE:
            if n != 8:
                return self._emit_pending(ack=(apid, seq, TC_ACK_REJECTED, TC_REASON_BAD_LEN))
            if not self.inject_mode:
                return self._emit_pending(ack=(apid, seq, TC_ACK_REJECTED, TC_REASON_MODE_FORBIDDEN))
            kind, sample_id, val_u16, sample_t_us = struct.unpack(">BBHI", payload)
            t_us = sample_t_us & 0xFFFFFFFF

            def _advance_time() -> int:
                self.inject_time_us = t_us
                if t_us >= self.last_tick_t_us and (
                    t_us - self.last_tick_t_us
                ) >= self.inj_tick_us:
                    self.last_tick_t_us = t_us
                    return 1
                return 0

            if kind == INJECT_KIND_THERMAL:
                if sample_id >= 10:
                    return self._emit_pending(ack=(apid, seq, TC_ACK_REJECTED, TC_REASON_BAD_NODE))
                do_tick = _advance_time()
                val_s16 = _to_s16(val_u16)
                plaus_flags = self.plaus.update(val_s16)
                sup_out = self.sup.step(
                    tick_ms=do_tick,
                    th_valid=1,
                    th_node=sample_id,
                    th_temp=val_s16,
                    th_flags=plaus_flags,
                    arm_switch=arm,
                )
                mode_pkt, ev_pkt = self._capture_sup(sup_out)
                therm_pkt = (sample_id, plaus_flags, val_u16)
                ack = (apid, seq, TC_ACK_COMPLETED, TC_REASON_OK)
                self._sample_probe(sup_out)
                return self._emit_pending(
                    ack=ack, mode_pkt=mode_pkt, ev_pkt=ev_pkt, therm_pkt=therm_pkt
                )

            if kind == INJECT_KIND_POWER:
                if sample_id >= 4:
                    return self._emit_pending(ack=(apid, seq, TC_ACK_REJECTED, TC_REASON_BAD_GROUP))
                do_tick = _advance_time()
                pre_out = self.sup.outputs(arm_switch=arm)
                pw_cmd_sel = (pre_out.group_power_mw >> (16 * sample_id)) & 0xFFFF
                pw_over = 1 if (val_u16 > pw_cmd_sel + PWR_MARGIN_MW) else 0
                pw_prot = (PROTECTED_GROUP_MASK >> sample_id) & 1
                pw_shed = (pre_out.shed_mask >> sample_id) & 1
                pw_faulted = (pre_out.faulted_groups >> sample_id) & 1
                pw_flags = (
                    (pw_prot << 4)
                    | (pw_shed << 3)
                    | (pw_faulted << 2)
                    | (pw_over << 1)
                    | 1
                )
                sup_out = self.sup.step(
                    tick_ms=do_tick,
                    pw_valid=1,
                    pw_group=sample_id,
                    pw_power_mw=val_u16,
                    arm_switch=arm,
                )
                mode_pkt, ev_pkt = self._capture_sup(sup_out)
                pwr_pkt = (sample_id, pw_flags, val_u16)
                ack = (apid, seq, TC_ACK_COMPLETED, TC_REASON_OK)
                self._sample_probe(sup_out)
                return self._emit_pending(
                    ack=ack, mode_pkt=mode_pkt, ev_pkt=ev_pkt, pwr_pkt=pwr_pkt
                )

            if kind == INJECT_KIND_RESIDUAL:
                do_tick = _advance_time()
                val_s16 = _to_s16(val_u16)
                val_b_s16 = _to_s16(val_u16 ^ self.dup_b_mask)
                self.dup_b_mask = 0
                flags_a, res_a, gpos_a, gneg_a = self.cusum_a.update(val_s16)
                flags_b, res_b, gpos_b, gneg_b = self.cusum_b.update(val_b_s16)
                sup_out = self.sup.step(tick_ms=do_tick, arm_switch=arm)
                mode_pkt, ev_pkt = self._capture_sup(sup_out)
                cusum_pkt = (sample_id, flags_a, res_a & 0xFFFF, gpos_a, gneg_a)
                if flags_a & 0x3:
                    anom_pkt = (sample_id, gpos_a if (flags_a & 0x1) else gneg_a)
                # TC_POST1: dup_compare samples both CUSUM outputs
                word_a = _pack_cusum_word(flags_a, res_a, gpos_a, gneg_a)
                word_b = _pack_cusum_word(flags_b, res_b, gpos_b, gneg_b)
                dup_mis, _dup_cnt = self.dup_cmp.step(rst=0, en=1, a=word_a, b=word_b)
                # TC_POST2: emit SEU_DUP if mismatch, sample probe with dup_mismatch live
                if dup_mis:
                    seu_pkt = (
                        EV_SEU_DUP_MISMATCH,
                        _to_s16(res_a) & 0xFFFFFFFF,
                        _to_s16(res_b) & 0xFFFFFFFF,
                    )
                self._sample_probe(sup_out)
                # TC_POST3: dup_compare clears mismatch pulse on en=0
                self.dup_cmp.step(rst=0, en=0, a=0, b=0)
                ack = (apid, seq, TC_ACK_COMPLETED, TC_REASON_OK)
                return self._emit_pending(
                    ack=ack,
                    mode_pkt=mode_pkt,
                    ev_pkt=ev_pkt,
                    seu_pkt=seu_pkt,
                    anom_pkt=anom_pkt,
                    cusum_pkt=cusum_pkt,
                )

            return self._emit_pending(ack=(apid, seq, TC_ACK_REJECTED, TC_REASON_BAD_TARGET))

        return self._emit_pending(ack=(apid, seq, TC_ACK_REJECTED, TC_REASON_UNKNOWN_APID))

    def feed_bytes(self, data: bytes) -> bytes:
        """Feed raw CCSDS TC UART bytes (including any bad-CRC packets) -> TM bytes."""
        prev_crc = self.deframer.crc_errors
        pkts = self.deframer.feed(data)
        delta_crc = self.deframer.crc_errors - prev_crc
        if delta_crc > 0:
            self.rx_crc_errors = min(0xFFFF, self.rx_crc_errors + delta_crc)
        out = bytearray()
        for pkt in pkts:
            out.extend(self.process_tc(pkt.apid, pkt.seq, pkt.payload))
        return bytes(out)
