import { inEclipse } from '../lib/theme';
import { CAPACITY, G_LINKS, GROUP_HEAT } from './model';

export type Temps = Record<string, number>;

/** Radiative loss conductance to a sink, W/K, and solar input in sunlight, W. */
const SINK: Record<string, [number, number]> = {
  radiator: [0.19, 1.0], panel_pz: [0.34, 14], panel_nz: [0.05, 0.5],
  panel_px: [0.08, 0.9], panel_nx: [0.08, 0.9],
};
const T_SINK = -28;

export function initialTemps(): Temps {
  return Object.fromEntries(Object.keys(CAPACITY).map((n) => [n, 15]));
}

/** One explicit Euler step of a small RC network (stable for dt <= 2 s). */
export function step(
  temps: Temps,
  dt: number,
  tS: number,
  loads: Record<string, number>,
  extraHeat: Record<string, number> = {},
  gScale: Record<string, number> = {},
): Temps {
  const q: Record<string, number> = {};
  for (const n in CAPACITY) q[n] = extraHeat[n] ?? 0;
  for (const g in GROUP_HEAT)
    for (const [n, share] of Object.entries(GROUP_HEAT[g])) q[n] += share * (loads[g] ?? 0);
  q.regulator += 0.15 * ((loads.bus_5v ?? 0) + (loads.bus_3v3 ?? 0) + (loads.payload ?? 0));
  q.battery += 0.04;
  for (const [a, b, g] of G_LINKS) {
    const f = g * Math.min(gScale[a] ?? 1, gScale[b] ?? 1) * (temps[b] - temps[a]);
    q[a] += f;
    q[b] -= f;
  }
  const sun = inEclipse(tS) ? 0 : 1;
  for (const [n, [g, solar]] of Object.entries(SINK)) q[n] += sun * solar - g * (temps[n] - T_SINK);
  return Object.fromEntries(Object.keys(temps).map((n) => [n, temps[n] + (dt * q[n]) / CAPACITY[n]]));
}
