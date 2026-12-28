"""Models of ``rtl/timestamp_unit.v`` and ``rtl/sync_pulse.v``."""


def tick_cycle(n: int, clk_hz: int) -> int:
    """Clock cycle (1 = first edge after reset or load) on which the n-th microsecond tick appears."""
    return (n * clk_hz + 999_999) // 1_000_000


def sync_level(ticks: int, period_us: int, width_us: int) -> int:
    """sync_pulse output after ``ticks`` strobes since reset."""
    return int(ticks >= period_us and ticks % period_us < width_us)
