"""Pure-integer reference model for ``fpga/rtl/fusion_vote.v``.

Matches the RTL bit-exactly using Python ints only (no floats, no numpy) per
``fpga/CONTRACTS.md``.

Sector packing (little-endian by sector index):
  sector ``s`` occupies bits ``[16*s +: 16]`` (default ``N_SECTORS=3``:
  0=left, 1=front, 2=right).

Rule summary (identical to ``fpga/rtl/fusion_vote.v``):
  - ``sonar_ok[s] = sonar_valid[s] & ~sonar_isolated[s]``
  - ``lidar_ok[s] = lidar_valid[s]``
  - ``radar_ok[s] = radar_valid[s]``
  - ``fused_mm[s]``: minimum unsigned 16-bit range (mm) across active,
    non-isolated sensors; ``invalid_mm`` if none are active.
  - ``disagree[s]``: 1 iff ``sonar_ok[s] and lidar_ok[s]`` and
    ``|sonar_mm[s] - lidar_mm[s]| > disagree_thresh_mm``. (Radar acts as
    range/proximity fallback and does not raise ``disagree``; isolating a
    sonar channel clears ``disagree[s]`` and raises ``degraded``.)
  - ``prox_warn[s]``: 1 iff sector is not blind, ``fused_mm[s] != invalid_mm``,
    and ``fused_mm[s] < prox_warn_mm``.
  - ``degraded``: 1 iff any bit in ``sonar_isolated`` is set.
  - ``blind[s]``: 1 iff no active, non-isolated sensor sees sector ``s``.
  - Latency: 1 rising clock edge. On ``rst=1``, ``out_valid=0``,
    ``fused_mm`` filled with ``invalid_mm``, ``disagree=0``, ``prox_warn=0``,
    ``degraded=0``, ``blind=(1<<n_sectors)-1``. When ``in_valid=0``,
    ``out_valid`` clears and registered data outputs hold their previous values.
"""
from __future__ import annotations

DEFAULT_N_SECTORS: int = 3
DEFAULT_DISAGREE_THRESH_MM: int = 300
DEFAULT_PROX_WARN_MM: int = 500
DEFAULT_INVALID_MM: int = 0xFFFF

SECTOR_LEFT: int = 0
SECTOR_FRONT: int = 1
SECTOR_RIGHT: int = 2


def pack_ranges(values: tuple[int, ...] | list[int], n_sectors: int = DEFAULT_N_SECTORS) -> int:
    """Pack ``n_sectors`` unsigned 16-bit mm values into ``[16*s +: 16]`` order."""
    if len(values) != n_sectors:
        raise ValueError(f"expected {n_sectors} sector values, got {len(values)}")
    word = 0
    for s, val in enumerate(values):
        word |= (int(val) & 0xFFFF) << (16 * s)
    return word


def unpack_ranges(word: int, n_sectors: int = DEFAULT_N_SECTORS) -> tuple[int, ...]:
    """Unpack ``n_sectors`` unsigned 16-bit mm values from ``[16*s +: 16]`` order."""
    w = int(word)
    return tuple((w >> (16 * s)) & 0xFFFF for s in range(n_sectors))


class FusionVote:
    """Bit-exact model of ``fpga/rtl/fusion_vote.v``."""

    def __init__(
        self,
        n_sectors: int = DEFAULT_N_SECTORS,
        disagree_thresh_mm: int = DEFAULT_DISAGREE_THRESH_MM,
        prox_warn_mm: int = DEFAULT_PROX_WARN_MM,
        invalid_mm: int = DEFAULT_INVALID_MM,
    ) -> None:
        if n_sectors < 1:
            raise ValueError(f"n_sectors must be >= 1, got {n_sectors}")
        self.n_sectors: int = int(n_sectors)
        self.sector_mask: int = (1 << self.n_sectors) - 1
        self.disagree_thresh_mm: int = int(disagree_thresh_mm) & 0xFFFF
        self.prox_warn_mm: int = int(prox_warn_mm) & 0xFFFF
        self.invalid_mm: int = int(invalid_mm) & 0xFFFF
        self.fused_mm: int = 0
        self.disagree: int = 0
        self.prox_warn: int = 0
        self.degraded: int = 0
        self.blind: int = 0
        self.out_valid: int = 0
        self.reset()

    def reset(self) -> None:
        """Apply synchronous reset state matching RTL."""
        self.fused_mm = pack_ranges([self.invalid_mm] * self.n_sectors, self.n_sectors)
        self.disagree = 0
        self.prox_warn = 0
        self.degraded = 0
        self.blind = self.sector_mask
        self.out_valid = 0

    def eval_comb(
        self,
        sonar_mm: int,
        sonar_valid: int,
        sonar_isolated: int,
        lidar_mm: int,
        lidar_valid: int,
        radar_mm: int,
        radar_valid: int,
    ) -> tuple[int, int, int, int, int]:
        """Evaluate next-state outputs ``(fused_mm, disagree, prox_warn, degraded, blind)``."""
        s_val_mask = int(sonar_valid) & self.sector_mask
        s_iso_mask = int(sonar_isolated) & self.sector_mask
        l_val_mask = int(lidar_valid) & self.sector_mask
        r_val_mask = int(radar_valid) & self.sector_mask

        fused_vals: list[int] = []
        disagree = 0
        prox_warn = 0
        blind = 0
        degraded = 1 if s_iso_mask != 0 else 0

        for s in range(self.n_sectors):
            shift = 16 * s
            s_mm = (int(sonar_mm) >> shift) & 0xFFFF
            l_mm = (int(lidar_mm) >> shift) & 0xFFFF
            r_mm = (int(radar_mm) >> shift) & 0xFFFF

            s_ok = ((s_val_mask >> s) & 1) and not ((s_iso_mask >> s) & 1)
            l_ok = bool((l_val_mask >> s) & 1)
            r_ok = bool((r_val_mask >> s) & 1)

            active: list[int] = []
            if s_ok:
                active.append(s_mm)
            if l_ok:
                active.append(l_mm)
            if r_ok:
                active.append(r_mm)

            if active:
                fused_s = min(active)
                if fused_s != self.invalid_mm and fused_s < self.prox_warn_mm:
                    prox_warn |= 1 << s
            else:
                fused_s = self.invalid_mm
                blind |= 1 << s

            if s_ok and l_ok:
                diff_sl = (s_mm - l_mm) if s_mm >= l_mm else (l_mm - s_mm)
                if diff_sl > self.disagree_thresh_mm:
                    disagree |= 1 << s

            fused_vals.append(fused_s)

        return (
            pack_ranges(fused_vals, self.n_sectors),
            disagree,
            prox_warn,
            degraded,
            blind,
        )

    def step(
        self,
        rst: int,
        in_valid: int,
        sonar_mm: int,
        sonar_valid: int,
        sonar_isolated: int,
        lidar_mm: int,
        lidar_valid: int,
        radar_mm: int,
        radar_valid: int,
    ) -> tuple[int, int, int, int, int, int]:
        """Advance one rising clock edge.

        Returns ``(fused_mm, disagree, prox_warn, degraded, blind, out_valid)``.
        """
        if int(rst) != 0:
            self.reset()
        else:
            valid = 1 if int(in_valid) != 0 else 0
            self.out_valid = valid
            if valid:
                (
                    self.fused_mm,
                    self.disagree,
                    self.prox_warn,
                    self.degraded,
                    self.blind,
                ) = self.eval_comb(
                    sonar_mm=sonar_mm,
                    sonar_valid=sonar_valid,
                    sonar_isolated=sonar_isolated,
                    lidar_mm=lidar_mm,
                    lidar_valid=lidar_valid,
                    radar_mm=radar_mm,
                    radar_valid=radar_valid,
                )
        return (
            self.fused_mm,
            self.disagree,
            self.prox_warn,
            self.degraded,
            self.blind,
            self.out_valid,
        )
