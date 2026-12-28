"""Pure-integer reference model of ``rtl/i2c_master.v``."""
from __future__ import annotations

from collections.abc import Iterable


def quarter_div(clk_hz: int, i2c_hz: int) -> int:
    """Clock cycles per I2C quarter-period (minimum 2)."""
    q = (clk_hz + 4 * i2c_hz - 1) // (4 * i2c_hz)
    return 2 if q < 2 else q


class I2cRegisterSlave:
    """Pure-integer register-based I2C slave model (e.g. INA226-style multi-byte registers)."""

    def __init__(self, addr: int, registers: dict[int, list[int]] | None = None,
                 nack_write_regs: set[int] | None = None) -> None:
        self.addr = addr & 0x7F
        self.registers: dict[int, list[int]] = {
            k & 0xFF: [b & 0xFF for b in v] for k, v in (registers or {}).items()
        }
        self.nack_write_regs = set(nack_write_regs or ())
        self.reg_ptr = 0
        self.byte_idx = 0
        self.active = False
        self.rw = 0

    def on_start(self, addr: int, rw: int) -> bool:
        """Return True to ACK address, False to NACK."""
        if (addr & 0x7F) == self.addr:
            self.active = True
            self.rw = rw & 1
            self.byte_idx = 0
            return True
        self.active = False
        return False

    def on_write_byte(self, val: int) -> bool:
        """Consume a written byte; return True to ACK, False to NACK."""
        if not self.active:
            return False
        val &= 0xFF
        if self.byte_idx == 0:
            self.reg_ptr = val
            self.byte_idx = 1
            if val in self.nack_write_regs:
                return False
            if val not in self.registers:
                self.registers[val] = []
            return True
        idx = self.byte_idx - 1
        buf = self.registers.setdefault(self.reg_ptr, [])
        while len(buf) <= idx:
            buf.append(0)
        buf[idx] = val
        self.byte_idx += 1
        return True

    def on_read_byte(self) -> int:
        """Return the next byte to drive onto SDA."""
        if not self.active:
            return 0xFF
        buf = self.registers.get(self.reg_ptr, [])
        val = buf[self.byte_idx] if self.byte_idx < len(buf) else 0xFF
        self.byte_idx += 1
        return val & 0xFF

    def on_stop(self) -> None:
        self.active = False


class I2cMasterModel:
    """Bit-exact transaction model matching ``rtl/i2c_master.v``."""

    def __init__(self) -> None:
        self.in_txn = False
        self.prev_addr = 0
        self.prev_rw = 0

    def step(
        self,
        cmd_addr: int,
        cmd_rw: int,
        cmd_wdata: int,
        cmd_stop: int,
        slaves: Iterable[I2cRegisterSlave],
    ) -> tuple[int, int, list[str]]:
        """Execute one master command against ``slaves``.

        Returns ``(rsp_rdata, rsp_ack_err, events)`` where ``events`` lists the
        wire-level bus phases executed.
        """
        cmd_addr &= 0x7F
        cmd_rw &= 1
        cmd_wdata &= 0xFF
        cmd_stop &= 1
        slave_list = list(slaves)
        events: list[str] = []

        need_addr = (not self.in_txn) or (cmd_addr != self.prev_addr) or (cmd_rw != self.prev_rw)
        if need_addr:
            ev = "RESTART" if self.in_txn else "START"
            events.append(ev)
            acked = False
            for s in slave_list:
                if s.on_start(cmd_addr, cmd_rw):
                    acked = True
            events.append(f"ADDR:{cmd_addr:#04x}:{'R' if cmd_rw else 'W'}:{'ACK' if acked else 'NACK'}")
            if not acked:
                events.append("STOP")
                for s in slave_list:
                    s.on_stop()
                self.in_txn = False
                return 0, 1, events

        if cmd_rw == 0:
            acked = False
            for s in slave_list:
                if s.active and s.on_write_byte(cmd_wdata):
                    acked = True
            events.append(f"WR:{cmd_wdata:#04x}:{'ACK' if acked else 'NACK'}")
            if not acked:
                events.append("STOP")
                for s in slave_list:
                    s.on_stop()
                self.in_txn = False
                return 0, 1, events
            if cmd_stop:
                events.append("STOP")
                for s in slave_list:
                    s.on_stop()
                self.in_txn = False
            else:
                self.in_txn = True
                self.prev_addr = cmd_addr
                self.prev_rw = cmd_rw
            return 0, 0, events

        # Read byte
        rdata = 0xFF
        for s in slave_list:
            if s.active:
                rdata = s.on_read_byte()
                break
        events.append(f"RD:{rdata:#04x}:{'NACK' if cmd_stop else 'ACK'}")
        if cmd_stop:
            events.append("STOP")
            for s in slave_list:
                s.on_stop()
            self.in_txn = False
        else:
            self.in_txn = True
            self.prev_addr = cmd_addr
            self.prev_rw = cmd_rw
        return rdata, 0, events
