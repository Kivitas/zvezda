"""Pure-integer reference model of ``rtl/logic_probe.v``."""
from __future__ import annotations


class LogicProbeModel:
    """Bit-exact ring-buffer logic probe matching ``rtl/logic_probe.v``."""

    def __init__(self, width: int = 32, depth: int = 256) -> None:
        if depth <= 0 or (depth & (depth - 1)) != 0:
            raise ValueError("depth must be a positive power of 2")
        self.width = width
        self.depth = depth
        self.mask_w = (1 << width) - 1
        self.depth_m1 = depth - 1

        self.mem: list[int] = [0] * depth
        self.armed = False
        self.triggered = False
        self.done = False
        self.sample_count = 0
        self.wr_ptr = 0
        self.start_ptr = 0
        self.pre_cnt = 0
        self.post_rem = 0
        self.pre_req = 0
        self.trig_mask = 0

    def arm(self, trigger_mask: int, pre_samples: int) -> None:
        self.armed = True
        self.triggered = False
        self.done = False
        self.sample_count = 0
        self.wr_ptr = 0
        self.start_ptr = 0
        self.pre_cnt = 0
        self.post_rem = 0
        self.trig_mask = trigger_mask & 0xFFFF
        pre_u16 = pre_samples & 0xFFFF
        self.pre_req = self.depth_m1 if pre_u16 > self.depth_m1 else pre_u16

    def sample(self, value: int) -> None:
        if (not self.armed) or self.done:
            return
        val = value & self.mask_w
        self.mem[self.wr_ptr] = val
        wr_next = (self.wr_ptr + 1) & self.depth_m1
        self.wr_ptr = wr_next

        post_target = self.depth_m1 - self.pre_req
        if not self.triggered:
            trig_hit = (self.trig_mask == 0) or (((val & 0xFFFF) & self.trig_mask) != 0)
            if trig_hit:
                self.triggered = True
                self.sample_count += 1
                if post_target == 0:
                    self.done = True
                    self.armed = False
                    self.start_ptr = (wr_next - (self.sample_count & self.depth_m1)) & self.depth_m1
                else:
                    self.post_rem = post_target
            elif self.pre_cnt < self.pre_req:
                self.pre_cnt += 1
                self.sample_count += 1
        else:
            self.sample_count += 1
            self.post_rem -= 1
            if self.post_rem == 0:
                self.done = True
                self.armed = False
                self.start_ptr = (wr_next - (self.sample_count & self.depth_m1)) & self.depth_m1

    def read(self, rd_index: int) -> int:
        addr = (self.start_ptr + (rd_index & self.depth_m1)) & self.depth_m1
        return self.mem[addr]

    def readout(self) -> list[int]:
        return [self.read(i) for i in range(self.sample_count)]
