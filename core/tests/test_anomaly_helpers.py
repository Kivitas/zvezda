"""Shared helpers for anomaly tests (not a test module)."""
from __future__ import annotations

import numpy as np

from zvezda.messages import Envelope, PowerReading, Residual, SourceKind, ThermalReading

DT_US = 100_000  # 10 Hz


def ar1(rng: np.random.Generator, n: int, phi: float, sigma: float = 1.0) -> np.ndarray:
    e = rng.normal(0.0, sigma, n)
    x = np.empty(n)
    x[0] = e[0] / np.sqrt(1 - phi * phi)
    for i in range(1, n):
        x[i] = phi * x[i - 1] + e[i]
    return x


def residual_envs(channel: str, values: np.ndarray, sigma: float = 1.0, t0_us: int = 0,
                  source_id: str = "ground.twin") -> list[Envelope]:
    return [Envelope(source_id=source_id, kind=SourceKind.GROUND, seq=i + 1, t_aligned_us=t0_us + i * DT_US,
                     payload=Residual(channel=channel, value=float(v), sigma=sigma, whitened=float(v) / sigma))
            for i, v in enumerate(values)]


def thermal_env(node: str, temp: float, seq: int, t_us: int, source_id: str = "sim.thermal") -> Envelope:
    return Envelope(source_id=source_id, kind=SourceKind.SIM, seq=seq, t_aligned_us=t_us,
                    payload=ThermalReading(node=node, temp_c=temp))


def power_env(channel: str, p: float, seq: int, t_us: int, source_id: str = "sim.power") -> Envelope:
    return Envelope(source_id=source_id, kind=SourceKind.SIM, seq=seq, t_aligned_us=t_us,
                    payload=PowerReading(channel=channel, voltage_v=5.0, current_a=p / 5.0, power_w=p))


def merge(*streams: list[Envelope]) -> list[Envelope]:
    allenv = [e for s in streams for e in s]
    return sorted(allenv, key=lambda e: (e.t_aligned_us, e.source_id, e.seq))
