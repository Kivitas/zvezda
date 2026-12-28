"""CRC-16/CCITT-FALSE, byte-serial, as ``rtl/crc16.v``. Same value as ``packet.crc16``."""
INIT = 0xFFFF
POLY = 0x1021


def step(crc: int, byte: int) -> int:
    """Bit-serial definition of one byte update."""
    crc ^= byte << 8
    for _ in range(8):
        crc = ((crc << 1) ^ POLY) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def crc16(data: bytes, crc: int = INIT) -> int:
    for byte in data:
        crc = step(crc, byte)
    return crc
