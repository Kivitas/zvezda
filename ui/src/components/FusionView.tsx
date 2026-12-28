import { Component, useCallback, useEffect, useMemo, useRef, useState, type ReactNode } from 'react';
import { fmtT, MODE_COLOR, SUBSYSTEM } from '../lib/theme';
import type {
  FusionFaultRequest,
  FusionFaultResponse,
  FusionGrid,
  FusionSnapshot,
  Mode,
  RadarTarget,
  SceneObstacle,
  SonarReading,
} from '../types';
import { Panel } from './Panel';

export type FusionLayer =
  | 'fused'
  | 'lidar'
  | 'sonar'
  | 'radar'
  | 'confidence'
  | 'disagreement'
  | 'blind_spots';

export const FUSION_LAYERS: readonly { id: FusionLayer; label: string; short: string }[] = [
  { id: 'fused', label: 'Combined', short: 'FUSED' },
  { id: 'lidar', label: 'LiDAR', short: 'LIDAR' },
  { id: 'sonar', label: 'Sonar', short: 'SONAR' },
  { id: 'radar', label: 'Radar', short: 'RADAR' },
  { id: 'confidence', label: 'Confidence', short: 'CONF' },
  { id: 'disagreement', label: 'Disagreement', short: 'DISAGREE' },
  { id: 'blind_spots', label: 'Blind Spots', short: 'BLIND' },
];

const POLL_INTERVAL_MS = 400; // 2.5 Hz polling when playing

function clamp01(v: number): number {
  if (!Number.isFinite(v)) return 0;
  return Math.min(1, Math.max(0, v));
}

function lerp(a: number, b: number, t: number): number {
  return Math.round(a + (b - a) * clamp01(t));
}

function lerpRgb(c1: [number, number, number], c2: [number, number, number], t: number): [number, number, number] {
  return [lerp(c1[0], c2[0], t), lerp(c1[1], c2[1], t), lerp(c1[2], c2[2], t)];
}

/**
 * Map a single occupancy-grid cell value onto an RGB colour string matching
 * the dark mission-control palette and subsystem colours.
 */
export function occupancyCellColor(value: number, layer: FusionLayer): string {
  const v = clamp01(value);
  if (layer === 'confidence') {
    const [r, g, b] =
      v < 0.5
        ? lerpRgb([8, 16, 32], [27, 88, 146], v * 2)
        : lerpRgb([27, 88, 146], [70, 216, 155], (v - 0.5) * 2);
    return `rgb(${r},${g},${b})`;
  }
  if (layer === 'disagreement') {
    if (v < 0.03) return 'rgb(10,18,34)';
    const [r, g, b] =
      v < 0.45
        ? lerpRgb([20, 32, 54], [255, 197, 61], v / 0.45)
        : lerpRgb([255, 197, 61], [255, 77, 94], (v - 0.45) / 0.55);
    return `rgb(${r},${g},${b})`;
  }
  if (layer === 'blind_spots') {
    return v >= 0.5 ? 'rgb(96,30,44)' : 'rgb(11,22,40)';
  }

  // Occupancy probabilities in [0, 1] with prior 0.5.
  const neutral: [number, number, number] = [12, 20, 38];
  const freeTarget: [number, number, number] =
    layer === 'sonar'
      ? [14, 52, 56]
      : layer === 'radar'
        ? [24, 24, 56]
        : [12, 46, 70];

  if (Math.abs(v - 0.5) < 0.04) {
    return `rgb(${neutral[0]},${neutral[1]},${neutral[2]})`;
  }
  if (v < 0.5) {
    const t = (0.5 - v) / 0.5;
    const [r, g, b] = lerpRgb(neutral, freeTarget, t);
    return `rgb(${r},${g},${b})`;
  }

  const t = (v - 0.5) / 0.5;
  if (layer === 'lidar') {
    const [r, g, b] = lerpRgb(neutral, [79, 214, 255], t);
    return `rgb(${r},${g},${b})`;
  }
  if (layer === 'sonar') {
    const [r, g, b] = lerpRgb(neutral, [126, 224, 200], t);
    return `rgb(${r},${g},${b})`;
  }
  if (layer === 'radar') {
    const [r, g, b] = lerpRgb(neutral, [183, 148, 255], t);
    return `rgb(${r},${g},${b})`;
  }

  // Combined ('fused'): cyan -> amber -> red as occupancy certainty rises.
  const [r, g, b] =
    t < 0.55
      ? lerpRgb(neutral, [79, 214, 255], t / 0.55)
      : lerpRgb([255, 197, 61], [255, 77, 94], (t - 0.55) / 0.45);
  return `rgb(${r},${g},${b})`;
}

/** Extract the 2D matrix corresponding to the active FusionLayer. */
export function gridLayerMatrix(grid: FusionGrid, layer: FusionLayer): number[][] {
  switch (layer) {
    case 'fused':
      return grid.fused;
    case 'lidar':
      return grid.sensors.lidar;
    case 'sonar':
      return grid.sensors.sonar;
    case 'radar':
      return grid.sensors.radar;
    case 'confidence':
      return grid.confidence;
    case 'disagreement':
      return grid.disagreement;
    case 'blind_spots':
      return grid.blind_spots;
  }
}

/** Compute max and mean disagreement directly from a FusionGrid. */
export function computeGridDisagreementSummary(grid: FusionGrid): { max: number; mean: number } {
  const mat = grid.disagreement;
  let max = 0;
  let sum = 0;
  let count = 0;
  for (const row of mat) {
    for (const v of row) {
      if (!Number.isFinite(v)) continue;
      if (v > max) max = v;
      sum += v;
      count += 1;
    }
  }
  const reportedMax = Number.isFinite(grid.stats?.max_disagreement) ? grid.stats.max_disagreement : max;
  return {
    max: Math.max(max, reportedMax),
    mean: count > 0 ? sum / count : 0,
  };
}

/** Ironbow-inspired thermal RGB mapping for MLX90640 32x24 preview. */
export function thermalTempToRgb(tempC: number, minC: number, maxC: number): [number, number, number] {
  const span = Math.max(1.0, maxC - minC);
  const t = clamp01((tempC - minC) / span);
  const stops: [number, number, number][] = [
    [10, 18, 56],
    [48, 36, 132],
    [168, 42, 128],
    [238, 108, 42],
    [255, 214, 72],
    [255, 250, 224],
  ];
  const scaled = t * (stops.length - 1);
  const idx = Math.min(stops.length - 2, Math.floor(scaled));
  return lerpRgb(stops[idx], stops[idx + 1], scaled - idx);
}

/**
 * Convert world coordinates (+x forward, +y left) to top-down canvas pixels
 * (+x points UP on screen, +y points LEFT on screen).
 */
export function worldToCanvas(
  xM: number,
  yM: number,
  cx: number,
  cy: number,
  scalePxPerM: number,
): [number, number] {
  return [cx - yM * scalePxPerM, cy - xM * scalePxPerM];
}

/** Convert world azimuth (0 = +x forward, +pi/2 = +y left) to HTML5 canvas arc angle. */
export function worldAngleToCanvasAngle(angleRad: number): number {
  return -Math.PI / 2 - angleRad;
}

/** Compute world and canvas start/end angles for a centered ultrasonic cone. */
export function sonarConeAngles(
  mountAngleRad: number,
  fovRad: number,
): {
  startRad: number;
  endRad: number;
  canvasStart: number;
  canvasEnd: number;
} {
  const half = fovRad * 0.5;
  const startRad = mountAngleRad - half;
  const endRad = mountAngleRad + half;
  return {
    startRad,
    endRad,
    canvasStart: worldAngleToCanvasAngle(startRad),
    canvasEnd: worldAngleToCanvasAngle(endRad),
  };
}

/** Format an HLK-LD2450 radar target position and radial velocity vector. */
export function formatRadarVector(target: RadarTarget): string {
  const signX = target.x_m >= 0 ? '+' : '';
  const signY = target.y_m >= 0 ? '+' : '';
  const signV = target.speed_mps >= 0 ? '+' : '';
  return `T${target.target_id} (${signX}${target.x_m.toFixed(2)}, ${signY}${target.y_m.toFixed(2)})m ${signV}${target.speed_mps.toFixed(2)} m/s`;
}

function isRecord(v: unknown): v is Record<string, unknown> {
  return Boolean(v) && typeof v === 'object' && !Array.isArray(v);
}

function isMatrix2D(v: unknown): v is number[][] {
  return Array.isArray(v) && v.every((row) => Array.isArray(row));
}

function isFiniteNum(v: unknown): v is number {
  return typeof v === 'number' && Number.isFinite(v);
}

/** Clamp CH1 stuck-at injection range in metres to [0.0, 4.0]. */
export function clampStuckRangeM(value: number): number {
  if (!Number.isFinite(value)) return 0.45;
  return Math.min(4.0, Math.max(0.0, Math.round(value * 1000) / 1000));
}

async function fetchJsonWithAbort<T>(
  path: string,
  signal: AbortSignal,
  body?: unknown,
  timeoutMs = 8000,
): Promise<T> {
  const controller = new AbortController();
  const onParentAbort = () => controller.abort();
  if (signal.aborted) {
    controller.abort();
  } else {
    signal.addEventListener('abort', onParentAbort, { once: true });
  }
  const timer = window.setTimeout(() => controller.abort(), timeoutMs);
  try {
    const res = await fetch(path, {
      method: body === undefined ? 'GET' : 'POST',
      headers: body === undefined ? undefined : { 'Content-Type': 'application/json' },
      body: body === undefined ? undefined : JSON.stringify(body),
      signal: controller.signal,
    });
    if (!res.ok) {
      const detail = await res.text().catch(() => '');
      throw new Error(`${path} returned ${res.status} ${detail.slice(0, 200)}`);
    }
    return (await res.json()) as T;
  } finally {
    window.clearTimeout(timer);
    signal.removeEventListener('abort', onParentAbort);
  }
}

/** Runtime validation/normalization for FusionSnapshot.to_dict() responses. */
export function normalizeFusionSnapshot(raw: unknown): FusionSnapshot | null {
  if (!isRecord(raw)) return null;

  if (!isRecord(raw.grid)) return null;
  const g = raw.grid;
  if (
    !isFiniteNum(g.size) ||
    g.size <= 0 ||
    !isFiniteNum(g.extent_m) ||
    g.extent_m <= 0 ||
    !isMatrix2D(g.fused) ||
    !isRecord(g.sensors) ||
    !isMatrix2D(g.sensors.lidar) ||
    !isMatrix2D(g.sensors.sonar) ||
    !isMatrix2D(g.sensors.radar) ||
    !isMatrix2D(g.confidence) ||
    !isMatrix2D(g.disagreement) ||
    !isMatrix2D(g.blind_spots) ||
    !isRecord(g.stats) ||
    !isFiniteNum(g.stats.max_disagreement) ||
    !isFiniteNum(g.stats.mean_confidence) ||
    !isFiniteNum(g.stats.blind_spot_cells) ||
    !isFiniteNum(g.stats.dead_zone_cells) ||
    !isFiniteNum(g.stats.dropout_cells) ||
    !isFiniteNum(g.stats.occupied_cells) ||
    !isFiniteNum(g.stats.free_cells)
  ) {
    return null;
  }

  if (!isRecord(raw.lidar)) return null;
  const lidar = raw.lidar;
  if (
    !isRecord(lidar.sector_mins_mm) ||
    !isFiniteNum(lidar.sector_mins_mm.left) ||
    !isFiniteNum(lidar.sector_mins_mm.front) ||
    !isFiniteNum(lidar.sector_mins_mm.right) ||
    (lidar.sector_valid_mask !== undefined && !isFiniteNum(lidar.sector_valid_mask)) ||
    !Array.isArray(lidar.points) ||
    !Array.isArray(lidar.dropout_angles_rad)
  ) {
    return null;
  }

  if (!isRecord(raw.radar) || !Array.isArray(raw.radar.targets)) {
    return null;
  }

  if (!isRecord(raw.thermal_ir)) return null;
  const ir = raw.thermal_ir;
  if (
    !isFiniteNum(ir.width) ||
    ir.width <= 0 ||
    !isFiniteNum(ir.height) ||
    ir.height <= 0 ||
    !isMatrix2D(ir.temps_c)
  ) {
    return null;
  }

  return {
    t_aligned_us: isFiniteNum(raw.t_aligned_us) ? raw.t_aligned_us : 0,
    mode: (typeof raw.mode === 'string' ? raw.mode : 'NOMINAL') as Mode,
    isolated_channels: Array.isArray(raw.isolated_channels) ? (raw.isolated_channels as string[]) : [],
    grid: raw.grid as unknown as FusionGrid,
    sonar: Array.isArray(raw.sonar) ? (raw.sonar as SonarReading[]) : [],
    sonar_mounts: Array.isArray(raw.sonar_mounts) ? (raw.sonar_mounts as FusionSnapshot['sonar_mounts']) : [],
    lidar: raw.lidar as unknown as FusionSnapshot['lidar'],
    radar: raw.radar as unknown as FusionSnapshot['radar'],
    thermal_ir: raw.thermal_ir as unknown as FusionSnapshot['thermal_ir'],
    scene_obstacles: Array.isArray(raw.scene_obstacles) ? (raw.scene_obstacles as SceneObstacle[]) : [],
    events: Array.isArray(raw.events) ? (raw.events as FusionSnapshot['events']) : [],
    mode_history: Array.isArray(raw.mode_history) ? (raw.mode_history as FusionSnapshot['mode_history']) : [],
    metrics: (isRecord(raw.metrics) ? raw.metrics : {}) as unknown as FusionSnapshot['metrics'],
  };
}

export class FusionErrorBoundary extends Component<
  { children: ReactNode; title?: string; className?: string },
  { error: Error | null }
> {
  state: { error: Error | null } = { error: null };

  static getDerivedStateFromError(error: Error) {
    return { error };
  }

  render() {
    if (this.state.error) {
      return (
        <Panel
          title={this.props.title ?? '2D Occupancy Grid Fusion'}
          className={this.props.className ?? 'area-fusion'}
        >
          <p className="error">View error: {this.state.error.message}</p>
        </Panel>
      );
    }
    return this.props.children;
  }
}

function drawGridCanvas(
  canvas: HTMLCanvasElement,
  width: number,
  height: number,
  snapshot: FusionSnapshot,
  layer: FusionLayer,
  showTruth: boolean,
) {
  const ctx = canvas.getContext('2d');
  if (!ctx || width <= 0 || height <= 0) return;

  const dpr = window.devicePixelRatio || 1;
  const pxW = Math.max(1, Math.round(width * dpr));
  const pxH = Math.max(1, Math.round(height * dpr));
  if (canvas.width !== pxW || canvas.height !== pxH) {
    canvas.width = pxW;
    canvas.height = pxH;
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

  ctx.fillStyle = '#070c16';
  ctx.fillRect(0, 0, width, height);

  const { grid } = snapshot;
  const matrix = gridLayerMatrix(grid, layer);
  const n = grid.size;
  const extent = grid.extent_m;
  if (!Number.isFinite(extent) || !Number.isFinite(n) || extent <= 0 || n <= 0) return;
  const res = grid.resolution_m || (2 * extent) / Math.max(1, n);

  const pad = 22;
  const side = Math.max(80, Math.min(width - pad * 2, height - pad * 2));
  const cx = width * 0.5;
  const cy = height * 0.5;
  const scale = side / (2 * extent);

  // Draw occupancy cells matching backend row=y, col=x bounds.
  const cellPx = res * scale;
  for (let r = 0; r < n; r++) {
    const rowArr = matrix[r];
    if (!rowArr) continue;
    const wyTop = -extent + (r + 1) * res; // higher y = more left
    for (let c = 0; c < n; c++) {
      const val = rowArr[c] ?? 0.5;
      const wxTop = -extent + (c + 1) * res; // higher x = more forward (up)
      const [px, py] = worldToCanvas(wxTop, wyTop, cx, cy, scale);
      ctx.fillStyle = occupancyCellColor(val, layer);
      ctx.fillRect(px, py, cellPx + 0.4, cellPx + 0.4);
    }
  }

  // Grid boundary box
  ctx.strokeStyle = '#25395d';
  ctx.lineWidth = 1;
  ctx.strokeRect(cx - side * 0.5, cy - side * 0.5, side, side);

  // Range rings (0.22 m sonar dead zone, 1.0 m, 2.0 m)
  const deadZoneR = grid.sonar_dead_zone_m || 0.22;
  ctx.save();
  ctx.setLineDash([4, 3]);
  ctx.strokeStyle = 'rgba(255, 197, 61, 0.72)';
  ctx.beginPath();
  ctx.arc(cx, cy, deadZoneR * scale, 0, Math.PI * 2);
  ctx.stroke();

  ctx.strokeStyle = 'rgba(127, 146, 176, 0.28)';
  ctx.setLineDash([2, 4]);
  for (const rm of [1.0, 2.0]) {
    if (rm <= extent + 0.05) {
      ctx.beginPath();
      ctx.arc(cx, cy, rm * scale, 0, Math.PI * 2);
      ctx.stroke();
    }
  }
  ctx.restore();

  // Optional ground-truth obstacle outlines from scene_obstacles
  if (showTruth && snapshot.scene_obstacles.length > 0) {
    ctx.save();
    ctx.strokeStyle = 'rgba(219, 230, 245, 0.52)';
    ctx.lineWidth = 1;
    ctx.setLineDash([3, 2]);
    for (const obs of snapshot.scene_obstacles) {
      const [ox, oy] = obs.pos;
      const [px, py] = worldToCanvas(ox, oy, cx, cy, scale);
      if (obs.shape === 'cylinder') {
        const rad = obs.size[0] * scale;
        ctx.beginPath();
        ctx.arc(px, py, rad, 0, Math.PI * 2);
        ctx.stroke();
      } else {
        ctx.save();
        ctx.translate(px, py);
        // World +yaw rotates CCW from +x toward +y; on canvas +y is left so CCW is -yaw.
        ctx.rotate(-obs.yaw_rad);
        const wPx = obs.size[1] * scale;
        const hPx = obs.size[0] * scale;
        ctx.strokeRect(-wPx * 0.5, -hPx * 0.5, wPx, hPx);
        ctx.restore();
      }
    }
    ctx.restore();
  }

  // Sensor rig origin reticle (+x forward marker)
  ctx.save();
  ctx.strokeStyle = '#dbe6f5';
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(cx - 5, cy + 4);
  ctx.lineTo(cx, cy - 7);
  ctx.lineTo(cx + 5, cy + 4);
  ctx.closePath();
  ctx.stroke();

  // Axis labels
  ctx.fillStyle = '#7f92b0';
  ctx.font = '10px "IBM Plex Mono", ui-monospace, monospace';
  ctx.textAlign = 'center';
  ctx.fillText(`+X FWD (${extent.toFixed(1)}m)`, cx, cy - side * 0.5 - 6);
  ctx.fillText('-X AFT', cx, cy + side * 0.5 + 13);
  ctx.textAlign = 'left';
  ctx.fillText('+Y L', cx - side * 0.5 + 4, cy - 4);
  ctx.textAlign = 'right';
  ctx.fillText('-Y R', cx + side * 0.5 - 4, cy - 4);
  ctx.restore();
}

function drawThermalCanvas(canvas: HTMLCanvasElement, snapshot: FusionSnapshot) {
  const ir = snapshot.thermal_ir;
  const w = ir?.width || 32;
  const h = ir?.height || 24;
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
  }
  const ctx = canvas.getContext('2d');
  if (!ctx) return;
  const img = ctx.createImageData(w, h);
  const temps = ir?.temps_c ?? [];
  const minC = Number.isFinite(ir?.min_c) ? ir.min_c : 20;
  const maxC = Number.isFinite(ir?.max_c) ? ir.max_c : 50;

  for (let row = 0; row < h; row++) {
    const rArr = temps[row];
    for (let col = 0; col < w; col++) {
      const temp = rArr && typeof rArr[col] === 'number' ? rArr[col] : minC;
      const [r, g, b] = thermalTempToRgb(temp, minC, maxC);
      const idx = (row * w + col) * 4;
      img.data[idx] = r;
      img.data[idx + 1] = g;
      img.data[idx + 2] = b;
      img.data[idx + 3] = 255;
    }
  }
  ctx.putImageData(img, 0, 0);
}

export interface FusionViewProps {
  snapshot?: FusionSnapshot | null;
  onSnapshot?: (next: FusionSnapshot) => void;
  /** When false, pauses 2.5 Hz polling and aborts any in-flight poll request. */
  active?: boolean;
}

function FusionViewInner({ snapshot: controlledSnapshot, onSnapshot, active = true }: FusionViewProps) {
  const [internalSnapshot, setInternalSnapshot] = useState<FusionSnapshot | null>(null);
  const [layer, setLayer] = useState<FusionLayer>('fused');
  const [playing, setPlaying] = useState(true);
  const [showTruth, setShowTruth] = useState(true);
  const [stuckInput, setStuckInput] = useState('0.45');
  const [loading, setLoading] = useState(false);
  const [faultBusy, setFaultBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const [canvasSize, setCanvasSize] = useState<{ w: number; h: number }>({ w: 360, h: 360 });

  const isControlled = controlledSnapshot !== undefined;
  const snapshot = isControlled ? controlledSnapshot : internalSnapshot;

  const wrapRef = useRef<HTMLDivElement | null>(null);
  const gridCanvasRef = useRef<HTMLCanvasElement | null>(null);
  const thermalCanvasRef = useRef<HTMLCanvasElement | null>(null);
  const inFlightRef = useRef(false);
  const faultInFlightRef = useRef(false);
  const reqGenRef = useRef(0);
  const pollAbortRef = useRef<AbortController | null>(null);
  const faultAbortRef = useRef<AbortController | null>(null);
  const didInitRef = useRef(false);
  const mountedRef = useRef(true);

  const isControlledRef = useRef(isControlled);
  isControlledRef.current = isControlled;
  const onSnapshotRef = useRef(onSnapshot);
  onSnapshotRef.current = onSnapshot;
  const activeRef = useRef(active);
  activeRef.current = active;

  const commitSnapshot = useCallback((next: FusionSnapshot) => {
    if (!mountedRef.current) return;
    if (!isControlledRef.current) {
      setInternalSnapshot(next);
    }
    onSnapshotRef.current?.(next);
  }, []);

  const pollOnce = useCallback(
    async (step = 1) => {
      if (inFlightRef.current || !mountedRef.current || !activeRef.current) return;
      inFlightRef.current = true;
      const gen = reqGenRef.current;
      const ac = new AbortController();
      pollAbortRef.current = ac;
      setLoading(true);
      try {
        const clamped = Math.max(0, Math.min(20, Math.round(step)));
        const raw = await fetchJsonWithAbort<unknown>(`/api/fusion?step=${clamped}`, ac.signal);
        if (!mountedRef.current || ac.signal.aborted || gen !== reqGenRef.current) {
          return;
        }
        const norm = normalizeFusionSnapshot(raw);
        if (!norm) {
          throw new Error('Invalid /api/fusion payload');
        }
        if (mountedRef.current && gen === reqGenRef.current) {
          setError(null);
          commitSnapshot(norm);
        }
      } catch (err) {
        if (ac.signal.aborted) return;
        if (mountedRef.current && gen === reqGenRef.current) {
          setError(err instanceof Error ? err.message : String(err));
        }
      } finally {
        if (pollAbortRef.current === ac) {
          pollAbortRef.current = null;
        }
        inFlightRef.current = false;
        if (mountedRef.current) {
          setLoading(false);
        }
      }
    },
    [commitSnapshot],
  );

  // Track mount lifecycle and abort pending fetches on unmount.
  useEffect(() => {
    mountedRef.current = true;
    return () => {
      mountedRef.current = false;
      didInitRef.current = false;
      inFlightRef.current = false;
      faultInFlightRef.current = false;
      pollAbortRef.current?.abort();
      pollAbortRef.current = null;
      faultAbortRef.current?.abort();
      faultAbortRef.current = null;
    };
  }, []);

  // Abort any in-flight poll immediately when hidden/inactive.
  useEffect(() => {
    if (!active) {
      pollAbortRef.current?.abort();
      pollAbortRef.current = null;
      inFlightRef.current = false;
      setLoading(false);
    }
  }, [active]);

  // Perform initial fetch exactly once per mount lifecycle when active.
  useEffect(() => {
    if (!active || didInitRef.current) return;
    didInitRef.current = true;
    void pollOnce(1);
  }, [active, pollOnce]);

  // Steady 2.5 Hz polling only when playing and active; completely stopped when paused or hidden.
  useEffect(() => {
    if (!playing || !active) return;
    const id = window.setInterval(() => {
      void pollOnce(1);
    }, POLL_INTERVAL_MS);
    return () => {
      window.clearInterval(id);
    };
  }, [playing, active, pollOnce]);

  useEffect(() => {
    const el = wrapRef.current;
    if (!el || typeof ResizeObserver === 'undefined') return;
    const ro = new ResizeObserver((entries) => {
      const entry = entries[0];
      if (!entry) return;
      const { width, height } = entry.contentRect;
      setCanvasSize((prev) =>
        Math.abs(prev.w - width) < 1 && Math.abs(prev.h - height) < 1 ? prev : { w: width, h: height },
      );
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  useEffect(() => {
    if (!snapshot || !gridCanvasRef.current) return;
    drawGridCanvas(gridCanvasRef.current, canvasSize.w, canvasSize.h, snapshot, layer, showTruth);
  }, [snapshot, layer, showTruth, canvasSize]);

  useEffect(() => {
    if (!snapshot || !thermalCanvasRef.current) return;
    drawThermalCanvas(thermalCanvasRef.current, snapshot);
  }, [snapshot]);

  const handleFault = async (action: 'inject' | 'clear') => {
    if (faultInFlightRef.current || !mountedRef.current) return;
    faultInFlightRef.current = true;
    reqGenRef.current += 1;
    pollAbortRef.current?.abort();
    const ac = new AbortController();
    faultAbortRef.current = ac;
    setFaultBusy(true);
    try {
      let body: FusionFaultRequest;
      if (action === 'inject') {
        const stuckM = clampStuckRangeM(Number.parseFloat(stuckInput));
        setStuckInput(stuckM.toFixed(2));
        body = { channel: 1, action: 'inject', stuck_m: stuckM };
      } else {
        body = { channel: 1, action: 'clear' };
      }
      const res = await fetchJsonWithAbort<FusionFaultResponse>('/api/fusion/fault', ac.signal, body);
      reqGenRef.current += 1;
      if (!mountedRef.current || ac.signal.aborted) return;
      const norm = normalizeFusionSnapshot(res?.snapshot);
      if (!norm) {
        throw new Error('Invalid /api/fusion/fault snapshot payload');
      }
      setError(null);
      commitSnapshot(norm);
    } catch (err) {
      if (ac.signal.aborted) return;
      if (mountedRef.current) {
        setError(err instanceof Error ? err.message : String(err));
      }
    } finally {
      if (faultAbortRef.current === ac) {
        faultAbortRef.current = null;
      }
      faultInFlightRef.current = false;
      if (mountedRef.current) {
        setFaultBusy(false);
      }
    }
  };

  const disagree = useMemo(
    () => (snapshot ? computeGridDisagreementSummary(snapshot.grid) : { max: 0, mean: 0 }),
    [snapshot],
  );

  const mode: Mode = snapshot?.mode ?? 'NOMINAL';
  const modeColor = MODE_COLOR[mode] ?? '#46d89b';
  const ch1FaultInjected = Boolean(snapshot?.sonar.find((s) => s.channel === 1)?.fault_injected);
  const ch1Isolated = Boolean(snapshot?.sonar.find((s) => s.channel === 1)?.isolated);

  return (
    <Panel
      title="2D Occupancy Grid Fusion"
      className="area-fusion"
      aside={
        <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
          <span
            className="badge-mode"
            style={{
              borderColor: modeColor,
              color: modeColor,
              fontSize: 11,
              fontWeight: 600,
            }}
          >
            {mode}
          </span>
          <span className="muted" style={{ fontSize: 11 }}>
            {snapshot ? fmtT(snapshot.t_aligned_us) : '--:--:--'}
          </span>
        </div>
      }
    >
      {/* Layer toggle buttons */}
      <div style={{ display: 'flex', flexWrap: 'wrap', gap: 4, alignItems: 'center' }}>
        <div className="tabs" role="tablist" aria-label="Occupancy grid layers" style={{ flexWrap: 'wrap' }}>
          {FUSION_LAYERS.map((item) => (
            <button
              key={item.id}
              type="button"
              role="tab"
              aria-selected={layer === item.id}
              onClick={() => setLayer(item.id)}
              style={{ fontSize: 12, padding: '2px 7px' }}
            >
              {item.label}
            </button>
          ))}
        </div>
        <label
          style={{
            marginLeft: 'auto',
            display: 'flex',
            alignItems: 'center',
            gap: 4,
            fontSize: 11,
            color: '#7f92b0',
            cursor: 'pointer',
          }}
        >
          <input
            type="checkbox"
            checked={showTruth}
            onChange={(e) => setShowTruth(e.target.checked)}
            style={{ width: 'auto' }}
          />
          Truth outline
        </label>
      </div>

      {/* Live status strip: Mode, Sonar CH0/CH1/CH2 chips, Disagreement readout */}
      <div
        style={{
          display: 'flex',
          flexWrap: 'wrap',
          gap: 8,
          alignItems: 'center',
          padding: '5px 8px',
          background: '#081020',
          border: '1px solid #1b2a44',
          borderRadius: 3,
          fontSize: 11,
        }}
      >
        <div style={{ display: 'flex', gap: 4, alignItems: 'center' }}>
          <span className="muted">US:</span>
          {[0, 1, 2].map((ch) => {
            const s = snapshot?.sonar.find((x) => x.channel === ch);
            const isolated = Boolean(s?.isolated);
            const stuck = Boolean(s?.fault_injected || s?.stuck_fault);
            const chipColor = isolated ? '#ff4d5e' : stuck ? '#ffc53d' : '#46d89b';
            return (
              <span
                key={ch}
                className="chip"
                style={{
                  borderColor: chipColor,
                  color: chipColor,
                  marginRight: 0,
                  padding: '1px 5px',
                }}
                title={s ? `${s.name ?? `ch${ch}`} range=${s.range_m ?? 'none'}m` : `CH${ch}`}
              >
                CH{ch}: {isolated ? 'ISOLATED' : stuck ? 'STUCK' : 'OK'}
              </span>
            );
          })}
        </div>
        <div style={{ display: 'flex', gap: 10, marginLeft: 'auto', flexWrap: 'wrap' }}>
          <span>
            <span className="muted">Max Disagreement </span>
            <b style={{ color: disagree.max >= 0.35 ? '#ffc53d' : '#dbe6f5' }}>
              {disagree.max.toFixed(3)}
            </b>
          </span>
          <span>
            <span className="muted">Mean </span>
            <b>{disagree.mean.toFixed(3)}</b>
          </span>
          <span>
            <span className="muted">Conf </span>
            <b>{(snapshot?.grid.stats.mean_confidence ?? 0).toFixed(2)}</b>
          </span>
          <span>
            <span className="muted">Blind </span>
            <b>{snapshot?.grid.stats.blind_spot_cells ?? 0}</b>
          </span>
        </div>
      </div>

      {/* Controls: Step, Play/Pause, Inject Stuck-At (CH1), Clear Fault */}
      <div style={{ display: 'flex', flexWrap: 'wrap', gap: 6, alignItems: 'center' }}>
        <button
          type="button"
          className="btn"
          onClick={() => void pollOnce(1)}
          disabled={loading}
          style={{ padding: '3px 10px', fontSize: 12 }}
        >
          Step
        </button>
        <button
          type="button"
          className="btn"
          onClick={() => setPlaying((p) => !p)}
          style={{
            padding: '3px 10px',
            fontSize: 12,
            borderColor: playing ? SUBSYSTEM.fdir : '#33507c',
            color: playing ? SUBSYSTEM.fdir : '#dbe6f5',
          }}
        >
          {playing ? 'Pause (2.5 Hz)' : 'Play (2.5 Hz)'}
        </button>
        <label
          style={{
            display: 'flex',
            alignItems: 'center',
            gap: 4,
            fontSize: 11,
            color: '#7f92b0',
          }}
          title="Stuck-at range for CH1 in metres (0.0 .. 4.0)"
        >
          <span>Stuck (m)</span>
          <input
            type="number"
            min={0}
            max={4}
            step={0.05}
            value={stuckInput}
            onChange={(e) => setStuckInput(e.target.value)}
            onBlur={() => setStuckInput(clampStuckRangeM(Number.parseFloat(stuckInput)).toFixed(2))}
            disabled={faultBusy || ch1FaultInjected}
            aria-label="CH1 stuck-at range in metres"
            style={{ width: 62, padding: '2px 5px', fontSize: 12 }}
          />
        </label>
        <button
          type="button"
          className="btn warnbtn"
          onClick={() => void handleFault('inject')}
          disabled={faultBusy || ch1FaultInjected}
          style={{ padding: '3px 10px', fontSize: 12 }}
        >
          Inject Stuck-At (CH1)
        </button>
        <button
          type="button"
          className="btn"
          onClick={() => void handleFault('clear')}
          disabled={faultBusy || (!ch1FaultInjected && !ch1Isolated)}
          style={{ padding: '3px 10px', fontSize: 12 }}
        >
          Clear Fault
        </button>
      </div>

      {error && (
        <div
          role="status"
          style={{
            display: 'flex',
            alignItems: 'center',
            justifyContent: 'space-between',
            gap: 8,
            padding: '6px 8px',
            background: '#1c1018',
            border: '1px solid #ff4d5e',
            borderRadius: 3,
            fontSize: 11,
          }}
        >
          <span className="error">
            Fusion API unavailable ({error}). Start backend or retry.
          </span>
          <button
            type="button"
            className="btn"
            onClick={() => void pollOnce(1)}
            style={{ padding: '2px 8px', fontSize: 11 }}
          >
            Retry
          </button>
        </div>
      )}

      {/* Main grid canvas + compact MLX90640 32x24 IR thermal preview */}
      <div
        style={{
          display: 'grid',
          gridTemplateColumns: 'minmax(0, 1fr) 172px',
          gap: 8,
          minHeight: 340,
          alignItems: 'stretch',
        }}
      >
        <div
          ref={wrapRef}
          style={{
            position: 'relative',
            minHeight: 340,
            background: '#070c16',
            border: '1px solid #1b2a44',
            borderRadius: 3,
            overflow: 'hidden',
          }}
        >
          <canvas
            ref={gridCanvasRef}
            style={{ display: 'block', width: '100%', height: '100%' }}
            aria-label="2D occupancy grid fusion canvas"
          />
          {!snapshot && !error && (
            <div
              className="muted"
              style={{
                position: 'absolute',
                inset: 0,
                display: 'grid',
                placeItems: 'center',
              }}
            >
              Loading /api/fusion...
            </div>
          )}
        </div>

        {/* Compact MLX90640 32x24 IR thermal preview */}
        <div
          style={{
            display: 'flex',
            flexDirection: 'column',
            gap: 6,
            padding: 8,
            background: '#081020',
            border: '1px solid #1b2a44',
            borderRadius: 3,
          }}
        >
          <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
            <b style={{ fontSize: 11, color: '#ff7d52' }}>MLX90640 IR</b>
            <span className="muted" style={{ fontSize: 10 }}>
              ε={snapshot?.thermal_ir?.assumed_emissivity?.toFixed(2) ?? '0.95'}
            </span>
          </div>
          <canvas
            ref={thermalCanvasRef}
            width={32}
            height={24}
            style={{
              width: '100%',
              aspectRatio: '4 / 3',
              imageRendering: 'pixelated',
              border: '1px solid #1b2a44',
              borderRadius: 2,
              background: '#070c16',
            }}
            aria-label="MLX90640 32x24 thermal IR preview"
          />
          <div style={{ display: 'flex', justifyContent: 'space-between', fontSize: 10 }}>
            <span className="muted">
              {snapshot?.thermal_ir ? `${snapshot.thermal_ir.min_c.toFixed(1)}°C` : '--'}
            </span>
            <span className="muted">
              ±{snapshot?.thermal_ir?.accuracy_c?.toFixed(1) ?? '1.5'}°C
            </span>
            <span style={{ color: '#ffc53d' }}>
              {snapshot?.thermal_ir ? `${snapshot.thermal_ir.max_c.toFixed(1)}°C` : '--'}
            </span>
          </div>
          <div
            style={{
              height: 6,
              borderRadius: 1,
              background: 'linear-gradient(90deg, rgb(10,18,56), rgb(168,42,128), rgb(238,108,42), rgb(255,214,72))',
            }}
          />
          <p className="muted" style={{ fontSize: 10, lineHeight: 1.35 }}>
            32×24 @ 4–8 Hz · emissivity caveat on bare metal
          </p>
          <div style={{ marginTop: 'auto', fontSize: 10, color: '#7f92b0', lineHeight: 1.4 }}>
            <div>
              Grid: {snapshot ? `${snapshot.grid.size}×${snapshot.grid.size}` : '--'} (
              {snapshot ? `${(snapshot.grid.resolution_m * 100).toFixed(1)} cm` : '--'})
            </div>
            <div>
              Occupied: <b style={{ color: '#dbe6f5' }}>{snapshot?.grid.stats.occupied_cells ?? 0}</b> · Free:{' '}
              <b style={{ color: '#dbe6f5' }}>{snapshot?.grid.stats.free_cells ?? 0}</b>
            </div>
          </div>
        </div>
      </div>
    </Panel>
  );
}

export function FusionView(props: FusionViewProps) {
  return (
    <FusionErrorBoundary>
      <FusionViewInner {...props} />
    </FusionErrorBoundary>
  );
}
