"""Pure-integer reference models for the ZVEZDA SEU protection modules.

Matches fpga/rtl/tmr_voter.v, tmr_reg.v, dup_compare.v, and fault_injector.v
bit-exactly using Python ints only (no floats, no numpy).
"""
from __future__ import annotations

from golden.codes import (
    FAULT_TARGET_DUP_B,
    FAULT_TARGET_TMR_A,
    FAULT_TARGET_TMR_B,
    FAULT_TARGET_TMR_C,
)

SAT_COUNT_MAX: int = 0xFFFF


def tmr_vote(a: int, b: int, c: int, width: int = 8) -> tuple[int, int, int]:
    """Bitwise 2-of-3 majority vote.

    Returns ``(voted, mismatch, err_mask)`` where ``err_mask`` has bit 0 set if
    ``a != voted``, bit 1 if ``b != voted``, and bit 2 if ``c != voted``.
    """
    if width < 1:
        raise ValueError(f"width must be >= 1, got {width}")
    mask = (1 << width) - 1
    a_m = int(a) & mask
    b_m = int(b) & mask
    c_m = int(c) & mask

    voted = ((a_m & b_m) | (b_m & c_m) | (a_m & c_m)) & mask
    mismatch = 1 if (((a_m ^ b_m) | (b_m ^ c_m)) != 0) else 0
    err_mask = (
        (1 if (a_m ^ voted) != 0 else 0)
        | ((1 if (b_m ^ voted) != 0 else 0) << 1)
        | ((1 if (c_m ^ voted) != 0 else 0) << 2)
    )
    return voted, mismatch, err_mask


class TmrReg:
    """Bit-exact model of ``fpga/rtl/tmr_reg.v``."""

    def __init__(self, width: int = 8, reset_val: int = 0, scrub_en: int = 1) -> None:
        if width < 1:
            raise ValueError(f"width must be >= 1, got {width}")
        self.width: int = int(width)
        self.mask: int = (1 << self.width) - 1
        self.reset_val: int = int(reset_val) & self.mask
        self.scrub_en: int = 1 if int(scrub_en) != 0 else 0
        self.reg_a: int = self.reset_val
        self.reg_b: int = self.reset_val
        self.reg_c: int = self.reset_val
        self.mismatch_count: int = 0

    def reset(self) -> None:
        self.reg_a = self.reset_val
        self.reg_b = self.reset_val
        self.reg_c = self.reset_val
        self.mismatch_count = 0

    @property
    def voted(self) -> int:
        return tmr_vote(self.reg_a, self.reg_b, self.reg_c, self.width)[0]

    @property
    def mismatch(self) -> int:
        return tmr_vote(self.reg_a, self.reg_b, self.reg_c, self.width)[1]

    @property
    def err_mask(self) -> int:
        return tmr_vote(self.reg_a, self.reg_b, self.reg_c, self.width)[2]

    def step(
        self,
        rst: int,
        en: int,
        d: int,
        fi_a: int = 0,
        fi_b: int = 0,
        fi_c: int = 0,
    ) -> tuple[int, int, int, int, int, int]:
        """Advance one rising clock edge and return post-edge outputs.

        Returns ``(voted, reg_a, reg_b, reg_c, mismatch, mismatch_count)``.
        """
        if int(rst) != 0:
            self.reset()
        else:
            prev_voted, prev_mismatch, _ = tmr_vote(
                self.reg_a, self.reg_b, self.reg_c, self.width
            )
            if int(en) != 0:
                d_m = int(d) & self.mask
                next_a = d_m
                next_b = d_m
                next_c = d_m
            elif self.scrub_en:
                next_a = prev_voted
                next_b = prev_voted
                next_c = prev_voted
            else:
                next_a = self.reg_a
                next_b = self.reg_b
                next_c = self.reg_c

            self.reg_a = (next_a ^ (int(fi_a) & self.mask)) & self.mask
            self.reg_b = (next_b ^ (int(fi_b) & self.mask)) & self.mask
            self.reg_c = (next_c ^ (int(fi_c) & self.mask)) & self.mask

            if prev_mismatch and self.mismatch_count < SAT_COUNT_MAX:
                self.mismatch_count += 1

        voted_now, mismatch_now, _ = tmr_vote(
            self.reg_a, self.reg_b, self.reg_c, self.width
        )
        return (
            voted_now,
            self.reg_a,
            self.reg_b,
            self.reg_c,
            mismatch_now,
            self.mismatch_count,
        )


class DupCompare:
    """Bit-exact model of ``fpga/rtl/dup_compare.v``."""

    def __init__(self, width: int = 16) -> None:
        if width < 1:
            raise ValueError(f"width must be >= 1, got {width}")
        self.width: int = int(width)
        self.mask: int = (1 << self.width) - 1
        self.mismatch: int = 0
        self.mismatch_count: int = 0

    def reset(self) -> None:
        self.mismatch = 0
        self.mismatch_count = 0

    def step(self, rst: int, en: int, a: int, b: int) -> tuple[int, int]:
        """Advance one rising clock edge and return ``(mismatch, mismatch_count)``."""
        if int(rst) != 0:
            self.reset()
        elif int(en) != 0:
            diff = 1 if ((int(a) & self.mask) != (int(b) & self.mask)) else 0
            self.mismatch = diff
            if diff and self.mismatch_count < SAT_COUNT_MAX:
                self.mismatch_count += 1
        else:
            self.mismatch = 0
        return self.mismatch, self.mismatch_count


class FaultInjector:
    """Bit-exact model of ``fpga/rtl/fault_injector.v``."""

    def __init__(
        self,
        fault_inject_en: int = 1,
        tmr_width: int = 16,
        dup_width: int = 16,
    ) -> None:
        if tmr_width < 1 or dup_width < 1:
            raise ValueError(
                f"widths must be >= 1, got tmr_width={tmr_width}, dup_width={dup_width}"
            )
        self.fault_inject_en: int = 1 if int(fault_inject_en) != 0 else 0
        self.tmr_width: int = int(tmr_width)
        self.dup_width: int = int(dup_width)

    def eval(self, inj_valid: int, inj_target: int, inj_bit: int) -> tuple[int, int, int, int]:
        """Evaluate combinational masks ``(fi_tmr_a, fi_tmr_b, fi_tmr_c, fi_dup_b)``."""
        if not self.fault_inject_en or int(inj_valid) == 0:
            return 0, 0, 0, 0

        target = int(inj_target) & 0xFF
        bit_idx = int(inj_bit) & 0xFF

        if target == FAULT_TARGET_TMR_A:
            return (1 << bit_idx) if bit_idx < self.tmr_width else 0, 0, 0, 0
        if target == FAULT_TARGET_TMR_B:
            return 0, (1 << bit_idx) if bit_idx < self.tmr_width else 0, 0, 0
        if target == FAULT_TARGET_TMR_C:
            return 0, 0, (1 << bit_idx) if bit_idx < self.tmr_width else 0, 0
        if target == FAULT_TARGET_DUP_B:
            return 0, 0, 0, (1 << bit_idx) if bit_idx < self.dup_width else 0
        return 0, 0, 0, 0
