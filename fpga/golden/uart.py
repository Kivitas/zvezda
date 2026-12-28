"""8N1 UART as ``rtl/uart_tx.v`` / ``rtl/uart_rx.v``."""


def divisor(clk_hz: int, baud: int) -> int:
    """Clock cycles per bit, rounded to nearest."""
    return (clk_hz + baud // 2) // baud


def frame_bits(byte: int) -> list[int]:
    """Line levels of one frame: start, 8 data bits LSB first, stop."""
    return [0] + [(byte >> i) & 1 for i in range(8)] + [1]
