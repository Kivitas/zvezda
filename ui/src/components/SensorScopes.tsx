import { useEffect, useRef, useState } from 'react';
import { SUBSYSTEM } from '../lib/theme';
import type { FusionSnapshot, LidarScan, RadarFrame, SonarMount, SonarReading } from '../types';
import {
  FusionErrorBoundary,
  formatRadarVector,
  sonarConeAngles,
  worldAngleToCanvasAngle,
  worldToCanvas,
} from './FusionView';
import { Panel } from './Panel';

const SCOPE_MAX_RANGE_M = 2.4;
export const LIDAR_INVALID_MM = 0xffff;

export type LidarSectorKey = 'left' | 'front' | 'right';

const SECTOR_MASK_BIT: Record<LidarSectorKey, number> = {
  left: 0b001,
  front: 0b010,
  right: 0b100,
};

/** Check whether an RPLIDAR sector minimum range is valid per APID 0x287 mask and 0xFFFF sentinel. */
export function isLidarSectorValid(
  lidar: Pick<LidarScan, 'sector_mins_mm' | 'sector_valid_mask'> | null | undefined,
  sector: LidarSectorKey,
): boolean {
  const mm = lidar?.sector_mins_mm?.[sector];
  if (typeof mm !== 'number' || !Number.isFinite(mm) || mm < 0 || mm >= LIDAR_INVALID_MM) {
    return false;
  }
  const mask = lidar?.sector_valid_mask;
  if (typeof mask === 'number' && Number.isFinite(mask)) {
    return (mask & SECTOR_MASK_BIT[sector]) !== 0;
  }
  return true;
}

/** Format a single LiDAR sector min (mm) or '--' when masked or 0xFFFF invalid. */
export function formatLidarSectorMm(
  lidar: Pick<LidarScan, 'sector_mins_mm' | 'sector_valid_mask'> | null | undefined,
  sector: LidarSectorKey,
): string {
  if (!isLidarSectorValid(lidar, sector)) return '--';
  return String(Math.round(lidar!.sector_mins_mm[sector]));
}

function drawSonarCone(
  ctx: CanvasRenderingContext2D,
  width: number,
  height: number,
  cx: number,
  cy: number,
  scale: number,
  mountAngleRad: number,
  fovRad: number,
  minRangeM: number,
  maxConeM: number,
  reading: SonarReading | undefined,
) {
  const { canvasStart, canvasEnd } = sonarConeAngles(mountAngleRad, fovRad);
  const isolated = Boolean(reading?.isolated);
  const maxPx = maxConeM * scale;
  const deadPx = minRangeM * scale;

  ctx.save();
  // Cone wedge fill (counterclockwise=true because canvasEnd < canvasStart)
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.arc(cx, cy, maxPx, canvasStart, canvasEnd, true);
  ctx.closePath();
  ctx.fillStyle = isolated ? 'rgba(255, 77, 94, 0.06)' : 'rgba(126, 224, 200, 0.08)';
  ctx.fill();
  ctx.strokeStyle = isolated ? 'rgba(255, 77, 94, 0.35)' : 'rgba(126, 224, 200, 0.28)';
  ctx.lineWidth = 1;
  ctx.stroke();

  // 0.22 m dead zone sector inside cone
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.arc(cx, cy, deadPx, canvasStart, canvasEnd, true);
  ctx.closePath();
  ctx.fillStyle = 'rgba(255, 197, 61, 0.14)';
  ctx.fill();

  // Detected echo arc
  if (
    reading &&
    reading.valid &&
    reading.range_m !== null &&
    Number.isFinite(reading.range_m) &&
    reading.range_m <= maxConeM
  ) {
    const rPx = reading.range_m * scale;
    ctx.beginPath();
    ctx.arc(cx, cy, rPx, canvasStart, canvasEnd, true);
    ctx.strokeStyle = isolated ? 'rgba(255, 77, 94, 0.45)' : SUBSYSTEM.sonar;
    ctx.lineWidth = isolated ? 1.5 : 2.5;
    if (isolated) ctx.setLineDash([4, 3]);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  // Multipath ghost echo (dashed amber)
  if (
    reading?.is_ghost &&
    reading.ghost_range_m !== null &&
    Number.isFinite(reading.ghost_range_m) &&
    reading.ghost_range_m <= maxConeM
  ) {
    const gPx = reading.ghost_range_m * scale;
    ctx.save();
    ctx.setLineDash([5, 4]);
    ctx.beginPath();
    ctx.arc(cx, cy, gPx, canvasStart, canvasEnd, true);
    ctx.strokeStyle = '#ffc53d';
    ctx.lineWidth = 2;
    ctx.stroke();
    const midAngle = worldAngleToCanvasAngle(mountAngleRad);
    ctx.fillStyle = '#ffc53d';
    ctx.font = '9px "IBM Plex Mono", ui-monospace, monospace';
    ctx.textAlign = 'center';
    const rawGx = cx + Math.cos(midAngle) * (gPx + 10);
    const rawGy = cy + Math.sin(midAngle) * (gPx + 10);
    const gx = Math.max(22, Math.min(width - 22, rawGx));
    const gy = Math.max(12, Math.min(height - 6, rawGy));
    ctx.fillText('GHOST', gx, gy);
    ctx.restore();
  }

  // Isolated channel: red cross across cone
  if (isolated) {
    const midAngle = worldAngleToCanvasAngle(mountAngleRad);
    const rx = cx + Math.cos(midAngle) * (maxPx * 0.52);
    const ry = cy + Math.sin(midAngle) * (maxPx * 0.52);
    ctx.strokeStyle = '#ff4d5e';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(rx - 7, ry - 7);
    ctx.lineTo(rx + 7, ry + 7);
    ctx.moveTo(rx + 7, ry - 7);
    ctx.lineTo(rx - 7, ry + 7);
    ctx.stroke();
  }

  ctx.restore();
}

function drawLidarLayer(
  ctx: CanvasRenderingContext2D,
  cx: number,
  cy: number,
  scale: number,
  maxScopeM: number,
  lidar: LidarScan,
) {
  ctx.save();
  // Dropout rays (dark matte surfaces)
  ctx.strokeStyle = 'rgba(255, 77, 94, 0.24)';
  ctx.lineWidth = 1;
  ctx.setLineDash([2, 4]);
  for (const ang of lidar?.dropout_angles_rad ?? []) {
    const ca = worldAngleToCanvasAngle(ang);
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + Math.cos(ca) * maxScopeM * scale, cy + Math.sin(ca) * maxScopeM * scale);
    ctx.stroke();
  }
  ctx.setLineDash([]);

  // 360-degree scan points
  ctx.fillStyle = '#4fd6ff';
  for (const pt of lidar?.points ?? []) {
    const [xm, ym] = pt;
    const [px, py] = worldToCanvas(xm, ym, cx, cy, scale);
    ctx.fillRect(px - 1.5, py - 1.5, 3, 3);
  }

  // Sector minimum arcs [L, F, R] matching core/zvezda/sim/sensors.py
  const deg = Math.PI / 180;
  const sectors: { key: LidarSectorKey; label: string; minMm: number | undefined; a0: number; a1: number }[] = [
    { key: 'left', label: 'L', minMm: lidar?.sector_mins_mm?.left, a0: 25 * deg, a1: 90 * deg },
    { key: 'front', label: 'F', minMm: lidar?.sector_mins_mm?.front, a0: -25 * deg, a1: 25 * deg },
    { key: 'right', label: 'R', minMm: lidar?.sector_mins_mm?.right, a0: -90 * deg, a1: -25 * deg },
  ];

  ctx.lineWidth = 2;
  ctx.strokeStyle = 'rgba(79, 214, 255, 0.85)';
  ctx.fillStyle = '#4fd6ff';
  ctx.font = '10px "IBM Plex Mono", ui-monospace, monospace';
  ctx.textAlign = 'center';
  for (const sec of sectors) {
    if (!isLidarSectorValid(lidar, sec.key) || sec.minMm === undefined) continue;
    const rM = sec.minMm / 1000;
    if (!Number.isFinite(rM) || rM > maxScopeM) continue;
    const rPx = rM * scale;
    ctx.beginPath();
    ctx.arc(cx, cy, rPx, worldAngleToCanvasAngle(sec.a0), worldAngleToCanvasAngle(sec.a1), true);
    ctx.stroke();
    const mid = worldAngleToCanvasAngle((sec.a0 + sec.a1) * 0.5);
    ctx.fillText(`${sec.label}:${rM.toFixed(2)}m`, cx + Math.cos(mid) * (rPx + 11), cy + Math.sin(mid) * (rPx + 11));
  }
  ctx.restore();
}

function drawRadarLayer(
  ctx: CanvasRenderingContext2D,
  cx: number,
  cy: number,
  scale: number,
  maxScopeM: number,
  radar: RadarFrame,
) {
  ctx.save();
  // Subtle 120-deg forward radar FOV sector
  const halfFov = ((radar?.fov_deg || 120) * Math.PI) / 360;
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.arc(cx, cy, maxScopeM * scale, worldAngleToCanvasAngle(-halfFov), worldAngleToCanvasAngle(halfFov), true);
  ctx.closePath();
  ctx.strokeStyle = 'rgba(183, 148, 255, 0.22)';
  ctx.setLineDash([4, 4]);
  ctx.stroke();
  ctx.setLineDash([]);

  // Up to 3 tracked HLK-LD2450 targets + velocity vectors
  const targets = (radar?.targets ?? []).slice(0, 3);
  for (const tgt of targets) {
    const [px, py] = worldToCanvas(tgt.x_m, tgt.y_m, cx, cy, scale);
    // Diamond target marker
    ctx.fillStyle = '#b794ff';
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(px, py - 6);
    ctx.lineTo(px + 6, py);
    ctx.lineTo(px, py + 6);
    ctx.lineTo(px - 6, py);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Radial velocity vector (speed_mps along line of sight from rig)
    const rng = Math.hypot(tgt.x_m, tgt.y_m);
    if (rng > 1e-3 && Math.abs(tgt.speed_mps) > 0.005) {
      const ux = tgt.x_m / rng;
      const uy = tgt.y_m / rng;
      // Scale velocity vector visually (1.4 m per 1 m/s, clamped to +/-0.6 m)
      const vecLenM = Math.max(-0.6, Math.min(0.6, tgt.speed_mps * 1.4));
      const [vx, vy] = worldToCanvas(tgt.x_m + ux * vecLenM, tgt.y_m + uy * vecLenM, cx, cy, scale);
      ctx.strokeStyle = '#b794ff';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(px, py);
      ctx.lineTo(vx, vy);
      ctx.stroke();

      // Arrowhead
      const ang = Math.atan2(vy - py, vx - px);
      ctx.beginPath();
      ctx.moveTo(vx, vy);
      ctx.lineTo(vx - 6 * Math.cos(ang - 0.5), vy - 6 * Math.sin(ang - 0.5));
      ctx.lineTo(vx - 6 * Math.cos(ang + 0.5), vy - 6 * Math.sin(ang + 0.5));
      ctx.closePath();
      ctx.fillStyle = '#b794ff';
      ctx.fill();
    }

    ctx.fillStyle = '#e5d8ff';
    ctx.font = '10px "IBM Plex Mono", ui-monospace, monospace';
    ctx.textAlign = 'left';
    ctx.fillText(`T${tgt.target_id} ${tgt.speed_mps >= 0 ? '+' : ''}${tgt.speed_mps.toFixed(2)}m/s`, px + 8, py - 5);
  }
  ctx.restore();
}

function drawScopeCanvas(
  canvas: HTMLCanvasElement,
  width: number,
  height: number,
  snapshot: FusionSnapshot,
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

  const cx = width * 0.5;
  const cy = height * 0.5;
  const radiusPx = Math.max(60, Math.min(width, height) * 0.5 - 22);
  const maxScopeM = SCOPE_MAX_RANGE_M;
  const scale = radiusPx / maxScopeM;

  // Polar range rings
  ctx.save();
  for (const rM of [0.5, 1.0, 1.5, 2.0, 2.4]) {
    const rPx = rM * scale;
    ctx.beginPath();
    ctx.arc(cx, cy, rPx, 0, Math.PI * 2);
    ctx.strokeStyle = rM === 2.4 ? '#25395d' : 'rgba(27, 42, 68, 0.85)';
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.fillStyle = '#7f92b0';
    ctx.font = '9px "IBM Plex Mono", ui-monospace, monospace';
    ctx.textAlign = 'left';
    ctx.fillText(`${rM.toFixed(1)}m`, cx + 3, cy - rPx + 10);
  }

  // Crosshairs
  ctx.strokeStyle = 'rgba(27, 42, 68, 0.75)';
  ctx.beginPath();
  ctx.moveTo(cx - radiusPx, cy);
  ctx.lineTo(cx + radiusPx, cy);
  ctx.moveTo(cx, cy - radiusPx);
  ctx.lineTo(cx, cy + radiusPx);
  ctx.stroke();

  // Global 0.22 m sonar dead-zone circle
  const deadZoneM = snapshot.grid?.sonar_dead_zone_m || 0.22;
  ctx.beginPath();
  ctx.arc(cx, cy, deadZoneM * scale, 0, Math.PI * 2);
  ctx.fillStyle = 'rgba(255, 197, 61, 0.08)';
  ctx.fill();
  ctx.setLineDash([3, 3]);
  ctx.strokeStyle = 'rgba(255, 197, 61, 0.75)';
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.restore();

  // 3x Ultrasonic cones (JSN-SR04T / HC-SR04)
  const mounts: SonarMount[] =
    (snapshot.sonar_mounts?.length ?? 0) > 0
      ? snapshot.sonar_mounts
      : [
          { channel: 0, name: 'left', angle_rad: (35 * Math.PI) / 180, angle_deg: 35, fov_rad: (30 * Math.PI) / 180, fov_deg: 30, min_range_m: 0.22, max_range_m: 4.0 },
          { channel: 1, name: 'front', angle_rad: 0, angle_deg: 0, fov_rad: (30 * Math.PI) / 180, fov_deg: 30, min_range_m: 0.22, max_range_m: 4.0 },
          { channel: 2, name: 'right', angle_rad: (-35 * Math.PI) / 180, angle_deg: -35, fov_rad: (30 * Math.PI) / 180, fov_deg: 30, min_range_m: 0.22, max_range_m: 4.0 },
        ];
  for (const m of mounts) {
    const reading = (snapshot.sonar ?? []).find((s) => s.channel === m.channel);
    drawSonarCone(
      ctx,
      width,
      height,
      cx,
      cy,
      scale,
      m.angle_rad,
      m.fov_rad,
      m.min_range_m,
      Math.min(m.max_range_m, maxScopeM),
      reading,
    );
  }

  // RPLIDAR A1-class 360 scan + sector mins
  if (snapshot.lidar) {
    drawLidarLayer(ctx, cx, cy, scale, maxScopeM, snapshot.lidar);
  }

  // HLK-LD2450 mmWave radar (<= 3 targets)
  if (snapshot.radar) {
    drawRadarLayer(ctx, cx, cy, scale, maxScopeM, snapshot.radar);
  }

  // Rig origin triangle
  ctx.save();
  ctx.fillStyle = '#dbe6f5';
  ctx.beginPath();
  ctx.moveTo(cx, cy - 6);
  ctx.lineTo(cx - 4, cy + 4);
  ctx.lineTo(cx + 4, cy + 4);
  ctx.closePath();
  ctx.fill();
  ctx.fillStyle = '#7f92b0';
  ctx.font = '10px "IBM Plex Mono", ui-monospace, monospace';
  ctx.textAlign = 'center';
  ctx.fillText('FWD (+X)', cx, cy - radiusPx - 6);
  ctx.restore();
}

export interface SensorScopesProps {
  snapshot: FusionSnapshot | null;
}

function SensorScopesInner({ snapshot }: SensorScopesProps) {
  const wrapRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const [size, setSize] = useState<{ w: number; h: number }>({ w: 360, h: 360 });

  useEffect(() => {
    const el = wrapRef.current;
    if (!el || typeof ResizeObserver === 'undefined') return;
    const ro = new ResizeObserver((entries) => {
      const entry = entries[0];
      if (!entry) return;
      const { width, height } = entry.contentRect;
      setSize((prev) =>
        Math.abs(prev.w - width) < 1 && Math.abs(prev.h - height) < 1 ? prev : { w: width, h: height },
      );
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  useEffect(() => {
    if (!snapshot || !canvasRef.current) return;
    drawScopeCanvas(canvasRef.current, size.w, size.h, snapshot);
  }, [snapshot, size]);

  const targets = snapshot?.radar?.targets?.slice(0, 3) ?? [];

  return (
    <Panel
      title="Sensor Scopes"
      className="area-scopes"
      aside={
        <span className="muted" style={{ fontSize: 11 }}>
          JSN-SR04T · RPLIDAR-A1 · HLK-LD2450 (≤3 targets)
        </span>
      }
    >
      {/* Legend */}
      <div style={{ display: 'flex', flexWrap: 'wrap', gap: 10, fontSize: 11 }}>
        <span style={{ color: SUBSYSTEM.sonar }}>■ 3× Sonar 30° (0.22 m DZ)</span>
        <span style={{ color: '#ffc53d' }}>┅ Multipath ghost</span>
        <span style={{ color: '#ff4d5e' }}>✕ Isolated</span>
        <span style={{ color: '#4fd6ff' }}>● LiDAR 360° + [L,F,R]</span>
        <span style={{ color: '#b794ff' }}>◆ HLK-LD2450 (≤3 targets)</span>
      </div>

      {/* Polar top-down canvas */}
      <div
        ref={wrapRef}
        style={{
          position: 'relative',
          minHeight: 340,
          flex: 1,
          background: '#070c16',
          border: '1px solid #1b2a44',
          borderRadius: 3,
          overflow: 'hidden',
        }}
      >
        <canvas
          ref={canvasRef}
          style={{ display: 'block', width: '100%', height: '100%' }}
          aria-label="Polar top-down sensor scopes canvas"
        />
        {!snapshot && (
          <div
            className="muted"
            style={{ position: 'absolute', inset: 0, display: 'grid', placeItems: 'center' }}
          >
            Awaiting perception snapshot...
          </div>
        )}
      </div>

      {/* Compact per-sensor numeric telemetry */}
      <div
        style={{
          display: 'grid',
          gridTemplateColumns: 'repeat(auto-fit, minmax(170px, 1fr))',
          gap: 6,
          fontSize: 11,
        }}
      >
        <div style={{ padding: '6px 8px', background: '#081020', border: '1px solid #1b2a44', borderRadius: 3 }}>
          <div style={{ color: SUBSYSTEM.sonar, fontWeight: 600, marginBottom: 3 }}>Ultrasonic (3× 30°)</div>
          {(snapshot?.sonar ?? []).map((s) => {
            const stuck = Boolean(s?.fault_injected || s?.stuck_fault);
            return (
              <div key={s.channel} style={{ display: 'flex', justifyContent: 'space-between', gap: 6 }}>
                <span className={s?.isolated ? 'bad' : 'muted'}>
                  CH{s.channel} ({s?.name ?? s.channel})
                </span>
                <span style={{ color: s?.isolated ? '#ff4d5e' : stuck ? '#ffc53d' : s?.is_ghost ? '#ffc53d' : '#dbe6f5' }}>
                  {s?.isolated
                    ? 'ISOLATED'
                    : s?.in_dead_zone
                      ? '<0.22m DZ'
                      : s?.range_m !== null && Number.isFinite(s?.range_m)
                        ? `${s.range_m!.toFixed(2)}m${stuck ? ' (stuck)' : s.is_ghost ? ' (ghost)' : ''}`
                        : 'no echo'}
                </span>
              </div>
            );
          })}
        </div>

        <div style={{ padding: '6px 8px', background: '#081020', border: '1px solid #1b2a44', borderRadius: 3 }}>
          <div style={{ color: '#4fd6ff', fontWeight: 600, marginBottom: 3 }}>RPLIDAR A1-class</div>
          <div style={{ display: 'flex', justifyContent: 'space-between' }}>
            <span className="muted">Sector [L,F,R]</span>
            <span>
              {snapshot?.lidar?.sector_mins_mm
                ? `[${formatLidarSectorMm(snapshot.lidar, 'left')}, ${formatLidarSectorMm(snapshot.lidar, 'front')}, ${formatLidarSectorMm(snapshot.lidar, 'right')}] mm`
                : '--'}
            </span>
          </div>
          <div style={{ display: 'flex', justifyContent: 'space-between' }}>
            <span className="muted">Beams / Dropouts</span>
            <span className={(snapshot?.lidar?.dropout_count ?? 0) > 0 ? 'warn' : ''}>
              {snapshot?.lidar ? `${snapshot.lidar.beam_count ?? '--'} / ${snapshot.lidar.dropout_count ?? '--'}` : '--'}
            </span>
          </div>
        </div>

        <div style={{ padding: '6px 8px', background: '#081020', border: '1px solid #1b2a44', borderRadius: 3 }}>
          <div style={{ color: '#b794ff', fontWeight: 600, marginBottom: 3 }}>HLK-LD2450 (≤3 targets)</div>
          {targets.length === 0 ? (
            <div className="muted">No targets tracked</div>
          ) : (
            targets.map((t) => (
              <div key={t.target_id} style={{ whiteSpace: 'nowrap', overflow: 'hidden', textOverflow: 'ellipsis' }}>
                {formatRadarVector(t)}
              </div>
            ))
          )}
        </div>
      </div>

      {/* Honest framing footnote */}
      <div className="muted" style={{ fontSize: 11, borderTop: '1px solid #1b2a44', paddingTop: 4 }}>
        Sonar is a proximity-ops lab stand-in (needs air).
      </div>
    </Panel>
  );
}

export function SensorScopes(props: SensorScopesProps) {
  return (
    <FusionErrorBoundary title="Sensor Scopes" className="area-scopes">
      <SensorScopesInner {...props} />
    </FusionErrorBoundary>
  );
}
