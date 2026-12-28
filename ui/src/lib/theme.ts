import type { Severity, Mode } from '../types';

export const SUBSYSTEM: Record<string, string> = {
  power: '#ffb43a',
  avionics: '#4fd6ff',
  comms: '#b794ff',
  payload: '#ff7ac6',
  thermal: '#ff7d52',
  structure: '#9fb4cc',
  fdir: '#46d89b',
  sonar: '#7ee0c8',
};
export const subsystemColor = (s: string) => SUBSYSTEM[s] ?? '#9fb4cc';

export const SEVERITY: Record<Severity, string> = {
  INFO: '#7f92b0',
  LOW: '#4fd6ff',
  MEDIUM: '#ffc53d',
  HIGH: '#ff8a3d',
  CRITICAL: '#ff4d5e',
};

export const MODE_COLOR: Record<Mode, string> = {
  BOOT: '#4fd6ff',
  NOMINAL: '#46d89b',
  DEGRADED: '#ffc53d',
  SAFE: '#ff8a3d',
  SURVIVAL: '#ff4d5e',
};

export const TEMP_MIN = -10;
export const TEMP_MAX = 70;
const STOPS: [number, number, number][] = [
  [44, 62, 190], [30, 160, 225], [50, 205, 150], [240, 210, 70], [255, 120, 50], [230, 40, 60],
];
export const TEMP_GRADIENT = `linear-gradient(90deg, ${STOPS.map((c) => `rgb(${c.join(',')})`).join(', ')})`;

export function tempColor(c: number): string {
  if (!Number.isFinite(c)) return '#33405a';
  const x = Math.min(1, Math.max(0, (c - TEMP_MIN) / (TEMP_MAX - TEMP_MIN))) * (STOPS.length - 1);
  const i = Math.min(STOPS.length - 2, Math.floor(x));
  const f = x - i;
  const [r, g, b] = STOPS[i].map((v, k) => Math.round(v + (STOPS[i + 1][k] - v) * f));
  return `rgb(${r},${g},${b})`;
}

export function fmtT(tUs: number): string {
  const s = Math.max(0, Math.floor(tUs / 1e6));
  const p = (n: number) => String(n).padStart(2, '0');
  return `${p(Math.floor(s / 3600))}:${p(Math.floor(s / 60) % 60)}:${p(s % 60)}`;
}

/** Orbit timing of config/thermal/spacecraft.yaml (not exposed by the API). */
export const ORBIT = { periodS: 5400, eclipseFraction: 0.35 };
export function inEclipse(tS: number): boolean {
  const phase = (tS / ORBIT.periodS) % 1; // 0 = sub-solar point
  return Math.abs(phase - 0.5) < ORBIT.eclipseFraction / 2;
}
