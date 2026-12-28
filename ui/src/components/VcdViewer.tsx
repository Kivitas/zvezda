import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { fetchFpgaUtilization, fetchFpgaVcd } from '../api/client';
import type {
  FpgaResourceCount,
  FpgaUtilization,
  VcdData,
  VcdEvent,
  VcdSeuMarker,
  VcdSignal,
} from '../types';
import { Panel } from './Panel';

export type ValueRadix = 'hex' | 'bin' | 'dec';

const ROW_H = 28;
const AXIS_H = 22;
const LABEL_W = 196;
const DEFAULT_MIN_SPAN = 1;
const ADR_THRESHOLD_PCT = 70;
const TARGET_FMAX_MHZ = 12;

export const ICE40_BUDGET: {
  key: 'luts' | 'ffs' | 'ebr' | 'dsp' | 'spram';
  label: string;
  primitive: string;
  capacity: number;
}[] = [
  { key: 'luts', label: 'LUTs', primitive: 'SB_LUT4', capacity: 5280 },
  { key: 'ffs', label: 'Flip-Flops', primitive: 'SB_DFF*', capacity: 5280 },
  { key: 'ebr', label: 'EBR', primitive: 'SB_RAM40_4K', capacity: 30 },
  { key: 'dsp', label: 'DSP', primitive: 'SB_MAC16', capacity: 8 },
  { key: 'spram', label: 'SPRAM', primitive: 'SB_SPRAM256KA', capacity: 4 },
];

export function clampViewRange(
  start: number,
  end: number,
  tMin: number,
  tMax: number,
  minSpan = DEFAULT_MIN_SPAN,
): [number, number] {
  if (tMax <= tMin) return [tMin, tMin];
  const total = tMax - tMin;
  const effectiveMin = Math.min(total, Math.max(1e-9, minSpan));
  const reqSpan = Math.min(total, Math.max(effectiveMin, end - start));
  let s = start;
  let e = s + reqSpan;
  if (s < tMin) {
    s = tMin;
    e = tMin + reqSpan;
  }
  if (e > tMax) {
    e = tMax;
    s = tMax - reqSpan;
  }
  return [s, e];
}

export function zoomRange(
  viewStart: number,
  viewEnd: number,
  tMin: number,
  tMax: number,
  factor: number,
  anchorRatio = 0.5,
  minSpan = DEFAULT_MIN_SPAN,
): [number, number] {
  if (tMax <= tMin) return [tMin, tMin];
  const total = tMax - tMin;
  const curSpan = Math.max(1e-9, viewEnd - viewStart);
  const ratio = Math.min(1, Math.max(0, anchorRatio));
  const anchor = viewStart + curSpan * ratio;
  const effectiveMin = Math.min(total, Math.max(1e-9, minSpan));
  const nextSpan = Math.min(total, Math.max(effectiveMin, curSpan * factor));
  const nextStart = anchor - nextSpan * ratio;
  return clampViewRange(nextStart, nextStart + nextSpan, tMin, tMax, effectiveMin);
}

export function panRange(
  viewStart: number,
  viewEnd: number,
  tMin: number,
  tMax: number,
  delta: number,
): [number, number] {
  const span = viewEnd - viewStart;
  return clampViewRange(viewStart + delta, viewStart + delta + span, tMin, tMax, Math.min(span, DEFAULT_MIN_SPAN));
}

export function jumpToMarkerRange(
  markerT: number,
  tMin: number,
  tMax: number,
  currentSpan?: number,
): [number, number] {
  if (tMax <= tMin) return [tMin, tMin];
  const total = tMax - tMin;
  const defaultWindow = Math.max(Math.min(total, 20), total * 0.15);
  const span = currentSpan !== undefined ? Math.min(currentSpan, defaultWindow) : defaultWindow;
  const start = markerT - span / 2;
  return clampViewRange(start, start + span, tMin, tMax, Math.min(span, DEFAULT_MIN_SPAN));
}

export function valueAtTime(events: readonly VcdEvent[], t: number): string {
  if (events.length === 0 || t < events[0].t) return 'x';
  let lo = 0;
  let hi = events.length - 1;
  while (lo <= hi) {
    const mid = (lo + hi) >>> 1;
    if (events[mid].t <= t) lo = mid + 1;
    else hi = mid - 1;
  }
  return events[Math.max(0, hi)].value;
}

export function binToHex(bin: string): string {
  const clean = bin.trim().toLowerCase();
  if (!clean) return '0';
  const rem = clean.length % 4;
  const padChar = clean[0] === 'x' || clean[0] === 'z' ? clean[0] : '0';
  const padded = rem === 0 ? clean : padChar.repeat(4 - rem) + clean;
  let out = '';
  for (let i = 0; i < padded.length; i += 4) {
    const nibble = padded.slice(i, i + 4);
    if (nibble === 'xxxx') out += 'X';
    else if (nibble === 'zzzz') out += 'Z';
    else if (/[xz]/.test(nibble)) out += '?';
    else out += parseInt(nibble, 2).toString(16).toUpperCase();
  }
  return out;
}

export function hexToBin(hex: string, width?: number): string {
  const clean = hex.trim().replace(/^0x/i, '').toLowerCase();
  if (!clean) return width ? '0'.repeat(width) : '0';
  let out = '';
  for (const ch of clean) {
    if (ch === 'x') out += 'xxxx';
    else if (ch === 'z') out += 'zzzz';
    else if (/^[0-9a-f]$/.test(ch)) out += parseInt(ch, 16).toString(2).padStart(4, '0');
    else out += '????';
  }
  if (width && width > 0) {
    if (out.length > width) return out.slice(out.length - width);
    if (out.length < width) {
      const pad = out[0] === 'x' || out[0] === 'z' ? out[0] : '0';
      return pad.repeat(width - out.length) + out;
    }
  }
  return out;
}

export function formatSignalValue(value: string, width: number, radix: ValueRadix = 'hex'): string {
  if (!value) return 'x';
  if (value.startsWith('r') || value.startsWith('R')) return value.slice(1);
  const lower = value.toLowerCase();
  if (width <= 1) return lower[lower.length - 1] ?? 'x';
  if (radix === 'bin') return `0b${lower}`;
  if (radix === 'dec') {
    if (!/^[01]+$/.test(lower)) return lower.includes('z') ? 'Z' : 'X';
    return BigInt(`0b${lower}`).toString(10);
  }
  return `0x${binToHex(lower)}`;
}

export function formatTime(t: number, timescale?: string): string {
  if (!Number.isFinite(t)) return '--';
  if (!timescale) {
    return Number.isInteger(t) ? `${t}` : t.toFixed(2);
  }
  const m = /^\s*(\d+)\s*(fs|ps|ns|us|µs|ms|s)\s*$/i.exec(timescale);
  if (!m) return `${t} ${timescale}`;
  const mult = Number(m[1]);
  const unit = m[2].toLowerCase();
  const scaleToNs: Record<string, number> = {
    fs: 1e-6,
    ps: 1e-3,
    ns: 1,
    us: 1e3,
    'µs': 1e3,
    ms: 1e6,
    s: 1e9,
  };
  const ns = t * mult * (scaleToNs[unit] ?? 1);
  const abs = Math.abs(ns);
  const fmt = (v: number) => (Math.abs(v - Math.round(v)) < 1e-6 ? String(Math.round(v)) : v.toFixed(2));
  if (abs === 0) return `0 ${unit}`;
  if (abs < 1) return `${fmt(ns * 1e3)} ps`;
  if (abs < 1e3) return `${fmt(ns)} ns`;
  if (abs < 1e6) return `${fmt(ns / 1e3)} µs`;
  if (abs < 1e9) return `${fmt(ns / 1e6)} ms`;
  return `${fmt(ns / 1e9)} s`;
}

export function signalColor(name: string, width = 1): string {
  const n = name.toLowerCase();
  if (/(fault_inject|\bseu\b|seu_|fi_tmr|fi_dup|err_mask)/.test(n)) return '#ff4d5e';
  if (/(mismatch|fault|error)/.test(n)) return '#ffc53d';
  if (/(voted|tmr_vote)/.test(n)) return '#4fd6ff';
  if (/(heater_gate|heater)/.test(n)) return '#46d89b';
  if (/^(clk|clock|rst|reset)(_|$)/.test(n)) return '#7f92b0';
  return width > 1 ? '#b794ff' : '#9fb4cc';
}

export function signalRowTint(name: string): string | null {
  const n = name.toLowerCase();
  if (/(fault_inject|\bseu\b|seu_|fi_tmr|fi_dup|err_mask)/.test(n)) return 'rgba(255, 77, 94, 0.08)';
  if (/(mismatch)/.test(n)) return 'rgba(255, 197, 61, 0.06)';
  return null;
}

function isNonZeroSignalValue(val: string): boolean {
  const lower = val.toLowerCase();
  if (lower.startsWith('r')) return Number(lower.slice(1)) !== 0;
  return lower.includes('1');
}

export function detectSeuMarkers(signals: readonly VcdSignal[]): VcdSeuMarker[] {
  const markers: VcdSeuMarker[] = [];
  for (const sig of signals) {
    if (!/(fault_inject|\bseu\b|seu_|mismatch|err_mask|fi_tmr|fi_dup)/i.test(sig.name)) continue;
    let prevActive = false;
    for (const ev of sig.events) {
      const active = isNonZeroSignalValue(ev.value);
      if (active && !prevActive) {
        markers.push({
          t: ev.t,
          label: `${sig.name}=${formatSignalValue(ev.value, sig.width, 'hex')}`,
          signal: sig.name,
        });
      }
      prevActive = active;
      if (markers.length >= 64) break;
    }
    if (markers.length >= 64) break;
  }
  return markers.sort((a, b) => a.t - b.t);
}

function extendVcdBits(bits: string, width: number): string {
  const clean = bits.toLowerCase();
  if (width <= 1 || clean.length >= width) return clean;
  const padChar = clean[0] === 'x' || clean[0] === 'z' ? clean[0] : '0';
  return padChar.repeat(width - clean.length) + clean;
}

export function parseVcd(text: string, source?: string): VcdData {
  const trimmed = text.trim();
  if (!trimmed) {
    return { available: false, source, tMin: 0, tMax: 0, signals: [], message: 'Empty VCD file' };
  }

  const tokens = trimmed.split(/\s+/);
  let i = 0;
  let timescale: string | undefined;
  const scopeStack: string[] = [];
  const signals: VcdSignal[] = [];
  const byId = new Map<string, VcdSignal[]>();
  let inDefs = true;

  const readUntilEnd = (): string[] => {
    const out: string[] = [];
    while (i < tokens.length && tokens[i] !== '$end') {
      out.push(tokens[i++]);
    }
    if (i < tokens.length && tokens[i] === '$end') i++;
    return out;
  };

  while (i < tokens.length && inDefs) {
    const tok = tokens[i++];
    if (tok === '$date' || tok === '$version' || tok === '$comment') {
      readUntilEnd();
    } else if (tok === '$timescale') {
      const ts = readUntilEnd().join('');
      if (ts) timescale = ts;
    } else if (tok === '$scope') {
      const parts = readUntilEnd();
      if (parts.length >= 2) scopeStack.push(parts[1]);
    } else if (tok === '$upscope') {
      readUntilEnd();
      scopeStack.pop();
    } else if (tok === '$var') {
      const parts = readUntilEnd();
      if (parts.length >= 4) {
        const kind = parts[0];
        const width = Math.max(1, Number.parseInt(parts[1], 10) || 1);
        const id = parts[2];
        const rawName = parts[3];
        const sig: VcdSignal = {
          id,
          name: rawName,
          scope: scopeStack.join('.') || undefined,
          width,
          kind,
          events: [],
        };
        signals.push(sig);
        const arr = byId.get(id);
        if (arr) arr.push(sig);
        else byId.set(id, [sig]);
      }
    } else if (tok === '$enddefinitions') {
      readUntilEnd();
      inDefs = false;
    }
  }

  let currentTime = 0;
  let seenTime = false;
  let tMin = 0;
  let tMax = 0;

  const record = (id: string, value: string) => {
    const targets = byId.get(id);
    if (!targets) return;
    if (!seenTime) {
      seenTime = true;
      tMin = currentTime;
      tMax = currentTime;
    }
    for (const sig of targets) {
      const norm = sig.width > 1 && !value.startsWith('r') ? extendVcdBits(value, sig.width) : value;
      const last = sig.events[sig.events.length - 1];
      if (last && last.t === currentTime) {
        last.value = norm;
      } else if (!last || last.value !== norm) {
        sig.events.push({ t: currentTime, value: norm });
      }
    }
  };

  while (i < tokens.length) {
    const tok = tokens[i++];
    if (!tok) continue;
    if (tok === '$comment') {
      readUntilEnd();
      continue;
    }
    if (tok.startsWith('$')) continue;
    if (tok.startsWith('#')) {
      const t = Number(tok.slice(1));
      if (Number.isFinite(t)) {
        currentTime = t;
        if (!seenTime) {
          seenTime = true;
          tMin = t;
          tMax = t;
        } else {
          if (t < tMin) tMin = t;
          if (t > tMax) tMax = t;
        }
      }
      continue;
    }
    const ch = tok[0];
    if (ch === 'b' || ch === 'B') {
      if (i >= tokens.length) break;
      const id = tokens[i++];
      record(id, tok.slice(1).toLowerCase());
    } else if (ch === 'r' || ch === 'R') {
      if (i >= tokens.length) break;
      const id = tokens[i++];
      record(id, `r${tok.slice(1)}`);
    } else if (ch === '0' || ch === '1' || ch === 'x' || ch === 'X' || ch === 'z' || ch === 'Z') {
      const id = tok.slice(1);
      if (id) record(id, ch.toLowerCase());
    }
  }

  if (signals.length === 0) {
    return {
      available: false,
      source,
      timescale,
      tMin: 0,
      tMax: 0,
      signals: [],
      message: 'No $var signal definitions found in VCD',
    };
  }

  if (tMax <= tMin) tMax = tMin + 1;
  return {
    available: true,
    source,
    timescale,
    tMin,
    tMax,
    signals,
    seuMarkers: detectSeuMarkers(signals),
  };
}

export function normalizeVcdData(raw: VcdData): VcdData {
  if (!raw.available || !Array.isArray(raw.signals) || raw.signals.length === 0) {
    return { ...raw, available: false, tMin: 0, tMax: 0, signals: [] };
  }
  const signals = raw.signals.map((s) => ({
    ...s,
    width: Math.max(1, s.width || 1),
    events: [...s.events].sort((a, b) => a.t - b.t),
  }));
  let tMin = Number.isFinite(raw.tMin) ? raw.tMin : Infinity;
  let tMax = Number.isFinite(raw.tMax) ? raw.tMax : -Infinity;
  if (!Number.isFinite(tMin) || !Number.isFinite(tMax) || tMax <= tMin) {
    for (const s of signals) {
      if (s.events.length > 0) {
        tMin = Math.min(tMin, s.events[0].t);
        tMax = Math.max(tMax, s.events[s.events.length - 1].t);
      }
    }
    if (!Number.isFinite(tMin)) tMin = 0;
    if (!Number.isFinite(tMax) || tMax <= tMin) tMax = tMin + 1;
  }
  return {
    ...raw,
    available: true,
    tMin,
    tMax,
    signals,
    seuMarkers: raw.seuMarkers && raw.seuMarkers.length > 0 ? raw.seuMarkers : detectSeuMarkers(signals),
  };
}

export function computeUtilizationPct(used: number, available: number): number {
  if (!Number.isFinite(used) || !Number.isFinite(available) || available <= 0) return 0;
  return Math.max(0, (used / available) * 100);
}

export function utilizationColor(pct: number, thresholdPct = ADR_THRESHOLD_PCT): string {
  if (pct >= thresholdPct) return '#ff4d5e';
  if (pct >= thresholdPct * 0.78) return '#ffc53d';
  return '#46d89b';
}

function getResourceItem(
  util: FpgaUtilization | null,
  key: 'luts' | 'ffs' | 'ebr' | 'dsp' | 'spram',
): FpgaResourceCount | undefined {
  if (!util) return undefined;
  return util.resources?.[key] ?? util[key];
}

function firstEventIndexAtOrBefore(events: readonly VcdEvent[], t: number): number {
  if (events.length === 0) return -1;
  let lo = 0;
  let hi = events.length - 1;
  while (lo <= hi) {
    const mid = (lo + hi) >>> 1;
    if (events[mid].t <= t) lo = mid + 1;
    else hi = mid - 1;
  }
  return hi;
}

function drawScalarRow(
  ctx: CanvasRenderingContext2D,
  sig: VcdSignal,
  top: number,
  width: number,
  viewStart: number,
  viewEnd: number,
  color: string,
  tint: string | null,
) {
  if (tint) {
    ctx.fillStyle = tint;
    ctx.fillRect(0, top, width, ROW_H);
  }
  const yHi = top + 5;
  const yLo = top + ROW_H - 5;
  const yMid = top + ROW_H / 2;
  const span = Math.max(1e-9, viewEnd - viewStart);
  const toX = (t: number) => ((t - viewStart) / span) * width;

  const events = sig.events;
  if (events.length === 0) return;

  const startIdx = firstEventIndexAtOrBefore(events, viewStart);
  const yFor = (v: string) => (v === '1' ? yHi : v === '0' ? yLo : yMid);

  // Subtle fill under logic-1 intervals
  ctx.fillStyle = `${color}1c`;
  let fillIdx = startIdx;
  let fillVal = startIdx >= 0 ? events[startIdx].value : 'x';
  let fillX = startIdx >= 0 ? Math.max(0, toX(events[startIdx].t)) : 0;
  while (fillIdx < events.length) {
    const nextIdx = fillIdx + 1;
    const nextT = nextIdx < events.length ? events[nextIdx].t : viewEnd;
    if (nextT > viewStart) {
      const segStart = Math.max(0, fillX);
      const segEnd = Math.min(width, toX(nextT));
      if (fillVal === '1' && segEnd > segStart) {
        ctx.fillRect(segStart, yHi, segEnd - segStart, yLo - yHi);
      }
    }
    if (nextIdx >= events.length || events[nextIdx].t > viewEnd) break;
    fillIdx = nextIdx;
    fillVal = events[fillIdx].value;
    fillX = toX(events[fillIdx].t);
  }

  // Crisp square wave transitions with dense-pixel collapsing
  ctx.strokeStyle = color;
  ctx.lineWidth = 1.5;
  ctx.beginPath();

  const initVal = startIdx >= 0 ? events[startIdx].value : 'x';
  let prevY = yFor(initVal);
  ctx.moveTo(0, prevY);

  let lastPx = 0;
  let minYInPx = prevY;
  let maxYInPx = prevY;

  for (let k = startIdx + 1; k < events.length; k++) {
    const ev = events[k];
    if (ev.t > viewEnd) break;
    const x = toX(ev.t);
    const px = Math.floor(x);
    const nextY = yFor(ev.value);
    if (px === lastPx) {
      minYInPx = Math.min(minYInPx, nextY);
      maxYInPx = Math.max(maxYInPx, nextY);
    } else {
      if (minYInPx !== maxYInPx) {
        ctx.lineTo(lastPx + 0.5, minYInPx);
        ctx.lineTo(lastPx + 0.5, maxYInPx);
      }
      ctx.lineTo(x, prevY);
      ctx.lineTo(x, nextY);
      lastPx = px;
      minYInPx = nextY;
      maxYInPx = nextY;
    }
    prevY = nextY;
  }
  if (minYInPx !== maxYInPx) {
    ctx.lineTo(lastPx + 0.5, minYInPx);
    ctx.lineTo(lastPx + 0.5, maxYInPx);
  }
  ctx.lineTo(width, prevY);
  ctx.stroke();
}

function drawBusRow(
  ctx: CanvasRenderingContext2D,
  sig: VcdSignal,
  top: number,
  width: number,
  viewStart: number,
  viewEnd: number,
  color: string,
  tint: string | null,
  radix: ValueRadix,
) {
  if (tint) {
    ctx.fillStyle = tint;
    ctx.fillRect(0, top, width, ROW_H);
  }
  const yTop = top + 5;
  const yBot = top + ROW_H - 5;
  const yMid = top + ROW_H / 2;
  const span = Math.max(1e-9, viewEnd - viewStart);
  const toX = (t: number) => ((t - viewStart) / span) * width;
  const events = sig.events;
  if (events.length === 0) return;

  const startIdx = Math.max(0, firstEventIndexAtOrBefore(events, viewStart));
  ctx.font = '10px "IBM Plex Mono", ui-monospace, monospace';
  ctx.textBaseline = 'middle';
  ctx.textAlign = 'center';

  for (let k = startIdx; k < events.length; k++) {
    const ev = events[k];
    if (ev.t > viewEnd) break;
    const nextT = k + 1 < events.length ? Math.min(events[k + 1].t, viewEnd) : viewEnd;
    const x0 = Math.max(0, toX(ev.t));
    const x1 = Math.min(width, toX(nextT));
    if (x1 <= x0) continue;

    const segW = x1 - x0;
    const hasLeftEdge = ev.t > viewStart && x0 > 0;
    const hasRightEdge = k + 1 < events.length && events[k + 1].t < viewEnd;
    const slope = Math.min(4, segW * 0.28);

    if (segW < 3) {
      ctx.fillStyle = `${color}55`;
      ctx.fillRect(x0, yTop, Math.max(1, segW), yBot - yTop);
      continue;
    }

    ctx.beginPath();
    if (hasLeftEdge) {
      ctx.moveTo(x0, yMid);
      ctx.lineTo(x0 + slope, yTop);
    } else {
      ctx.moveTo(x0, yTop);
    }
    if (hasRightEdge) {
      ctx.lineTo(x1 - slope, yTop);
      ctx.lineTo(x1, yMid);
      ctx.lineTo(x1 - slope, yBot);
    } else {
      ctx.lineTo(x1, yTop);
      ctx.lineTo(x1, yBot);
    }
    if (hasLeftEdge) {
      ctx.lineTo(x0 + slope, yBot);
    } else {
      ctx.lineTo(x0, yBot);
    }
    ctx.closePath();

    ctx.fillStyle = `${color}18`;
    ctx.fill();
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.25;
    ctx.stroke();

    if (segW >= 28) {
      const label = formatSignalValue(ev.value, sig.width, radix);
      ctx.save();
      ctx.beginPath();
      ctx.rect(x0 + slope + 2, yTop, Math.max(0, segW - slope * 2 - 4), yBot - yTop);
      ctx.clip();
      ctx.fillStyle = '#dbe6f5';
      ctx.fillText(label, (x0 + x1) / 2, yMid + 0.5);
      ctx.restore();
    }
  }
}

export function VcdViewer() {
  const [vcd, setVcd] = useState<VcdData | null>(null);
  const [util, setUtil] = useState<FpgaUtilization | null>(null);
  const [localLabel, setLocalLabel] = useState<string | null>(null);
  const [loading, setLoading] = useState(true);
  const [radix, setRadix] = useState<ValueRadix>('hex');
  const [view, setView] = useState<[number, number]>([0, 1]);
  const [hoverT, setHoverT] = useState<number | null>(null);
  const [dragging, setDragging] = useState(false);

  const fileInputRef = useRef<HTMLInputElement>(null);
  const canvasHostRef = useRef<HTMLDivElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const dragRef = useRef<{ active: boolean; startX: number; origStart: number; origEnd: number }>({
    active: false,
    startX: 0,
    origStart: 0,
    origEnd: 1,
  });

  const loadBackend = useCallback(async (preserveLocal = false) => {
    setLoading(true);
    const [vcdRes, utilRes] = await Promise.allSettled([fetchFpgaVcd(), fetchFpgaUtilization()]);
    if (!preserveLocal) {
      if (vcdRes.status === 'fulfilled') {
        try {
          const norm = normalizeVcdData(vcdRes.value);
          setVcd(norm);
          if (norm.available) setView([norm.tMin, norm.tMax]);
        } catch (err) {
          setVcd({
            available: false,
            tMin: 0,
            tMax: 0,
            signals: [],
            message: err instanceof Error ? err.message : 'Invalid VCD payload',
          });
        }
      } else {
        setVcd({ available: false, tMin: 0, tMax: 0, signals: [] });
      }
    }
    if (utilRes.status === 'fulfilled') {
      setUtil(utilRes.value);
    } else {
      setUtil({ available: false });
    }
    setLoading(false);
  }, []);

  useEffect(() => {
    let live = true;
    void (async () => {
      const [vcdRes, utilRes] = await Promise.allSettled([fetchFpgaVcd(), fetchFpgaUtilization()]);
      if (!live) return;
      if (vcdRes.status === 'fulfilled') {
        try {
          const norm = normalizeVcdData(vcdRes.value);
          setVcd(norm);
          if (norm.available) setView([norm.tMin, norm.tMax]);
        } catch (err) {
          setVcd({
            available: false,
            tMin: 0,
            tMax: 0,
            signals: [],
            message: err instanceof Error ? err.message : 'Invalid VCD payload',
          });
        }
      } else {
        setVcd({ available: false, tMin: 0, tMax: 0, signals: [] });
      }
      if (utilRes.status === 'fulfilled') {
        setUtil(utilRes.value);
      } else {
        setUtil({ available: false });
      }
      setLoading(false);
    })();
    return () => {
      live = false;
    };
  }, []);

  const handleFileChange = (e: React.ChangeEvent<HTMLInputElement>) => {
    const file = e.target.files?.[0];
    if (!file) return;
    const reader = new FileReader();
    reader.onload = () => {
      const text = typeof reader.result === 'string' ? reader.result : '';
      const parsed = parseVcd(text, file.name);
      setVcd(parsed);
      setLocalLabel(file.name);
      setHoverT(null);
      if (parsed.available) {
        setView([parsed.tMin, parsed.tMax]);
      }
    };
    reader.readAsText(file);
    e.target.value = '';
  };

  const tMin = vcd?.tMin ?? 0;
  const tMax = vcd?.tMax ?? 1;
  const [viewStart, viewEnd] = view;
  const totalSpan = Math.max(1e-9, tMax - tMin);
  const viewSpan = Math.max(1e-9, viewEnd - viewStart);
  const isZoomed = Boolean(vcd?.available && viewSpan < totalSpan * 0.999);
  const seuMarkers = useMemo(() => vcd?.seuMarkers ?? [], [vcd]);

  const draw = useCallback(() => {
    const canvas = canvasRef.current;
    const host = canvasHostRef.current;
    if (!canvas || !host || !vcd?.available || vcd.signals.length === 0) return;

    const cssWidth = Math.max(1, host.clientWidth);
    const cssHeight = AXIS_H + vcd.signals.length * ROW_H;
    const dpr = window.devicePixelRatio || 1;
    const targetW = Math.floor(cssWidth * dpr);
    const targetH = Math.floor(cssHeight * dpr);
    if (canvas.width !== targetW || canvas.height !== targetH) {
      canvas.width = targetW;
      canvas.height = targetH;
      canvas.style.width = `${cssWidth}px`;
      canvas.style.height = `${cssHeight}px`;
    }

    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    // Background
    ctx.fillStyle = '#070c16';
    ctx.fillRect(0, 0, cssWidth, cssHeight);

    // Top axis bar
    ctx.fillStyle = '#0b1322';
    ctx.fillRect(0, 0, cssWidth, AXIS_H);
    ctx.strokeStyle = '#1b2a44';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, AXIS_H - 0.5);
    ctx.lineTo(cssWidth, AXIS_H - 0.5);
    ctx.stroke();

    // Time ticks + vertical grid lines
    const tickCount = Math.max(2, Math.min(10, Math.floor(cssWidth / 95)));
    ctx.font = '10px "IBM Plex Mono", ui-monospace, monospace';
    ctx.textBaseline = 'middle';
    for (let i = 0; i <= tickCount; i++) {
      const frac = i / tickCount;
      const x = frac * cssWidth;
      const t = viewStart + frac * viewSpan;
      ctx.strokeStyle = '#121f35';
      ctx.beginPath();
      ctx.moveTo(x, AXIS_H);
      ctx.lineTo(x, cssHeight);
      ctx.stroke();

      ctx.strokeStyle = '#33507c';
      ctx.beginPath();
      ctx.moveTo(x, AXIS_H - 5);
      ctx.lineTo(x, AXIS_H);
      ctx.stroke();

      ctx.fillStyle = '#7f92b0';
      ctx.textAlign = i === 0 ? 'left' : i === tickCount ? 'right' : 'center';
      const padX = i === 0 ? 4 : i === tickCount ? -4 : 0;
      ctx.fillText(formatTime(t, vcd.timescale), x + padX, AXIS_H / 2);
    }

    // Signal rows
    vcd.signals.forEach((sig, idx) => {
      const top = AXIS_H + idx * ROW_H;
      const color = signalColor(sig.name, sig.width);
      const tint = signalRowTint(sig.name);

      if (sig.width <= 1) {
        drawScalarRow(ctx, sig, top, cssWidth, viewStart, viewEnd, color, tint);
      } else {
        drawBusRow(ctx, sig, top, cssWidth, viewStart, viewEnd, color, tint, radix);
      }

      ctx.strokeStyle = '#111c30';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(0, top + ROW_H - 0.5);
      ctx.lineTo(cssWidth, top + ROW_H - 0.5);
      ctx.stroke();
    });

    // SEU event markers
    for (const m of seuMarkers) {
      if (m.t < viewStart || m.t > viewEnd) continue;
      const x = ((m.t - viewStart) / viewSpan) * cssWidth;
      ctx.save();
      ctx.strokeStyle = '#ff4d5e';
      ctx.lineWidth = 1;
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      ctx.moveTo(x, AXIS_H);
      ctx.lineTo(x, cssHeight);
      ctx.stroke();
      ctx.fillStyle = '#ff4d5e';
      ctx.beginPath();
      ctx.moveTo(x - 4, AXIS_H - 7);
      ctx.lineTo(x + 4, AXIS_H - 7);
      ctx.lineTo(x, AXIS_H - 1);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    }

    // Hover crosshair
    if (hoverT !== null && hoverT >= viewStart && hoverT <= viewEnd) {
      const x = ((hoverT - viewStart) / viewSpan) * cssWidth;
      ctx.save();
      ctx.strokeStyle = 'rgba(79, 214, 255, 0.85)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, cssHeight);
      ctx.stroke();
      ctx.restore();
    }
  }, [vcd, viewStart, viewEnd, viewSpan, radix, hoverT, seuMarkers]);

  useEffect(() => {
    draw();
  }, [draw]);

  // ResizeObserver for DPR canvas scaling
  useEffect(() => {
    const host = canvasHostRef.current;
    if (!host) return;
    const ro = new ResizeObserver(() => draw());
    ro.observe(host);
    return () => ro.disconnect();
  }, [draw]);

  // Non-passive wheel listener so wheel-zoom prevents page scroll cleanly
  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas || !vcd?.available) return;
    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      const rect = canvas.getBoundingClientRect();
      const ratio = rect.width > 0 ? Math.min(1, Math.max(0, (e.clientX - rect.left) / rect.width)) : 0.5;
      const factor = e.deltaY < 0 ? 0.72 : 1.38;
      setView(([s, en]) => zoomRange(s, en, tMin, tMax, factor, ratio));
    };
    canvas.addEventListener('wheel', onWheel, { passive: false });
    return () => canvas.removeEventListener('wheel', onWheel);
  }, [vcd?.available, tMin, tMax]);

  // Global mousemove/mouseup during pan drag with cleanup
  useEffect(() => {
    const onMove = (e: MouseEvent) => {
      if (!dragRef.current.active) return;
      const host = canvasHostRef.current;
      if (!host) return;
      const dx = e.clientX - dragRef.current.startX;
      const w = Math.max(1, host.clientWidth);
      const origSpan = dragRef.current.origEnd - dragRef.current.origStart;
      const deltaT = -(dx / w) * origSpan;
      setView(panRange(dragRef.current.origStart, dragRef.current.origEnd, tMin, tMax, deltaT));
    };
    const onUp = () => {
      if (dragRef.current.active) {
        dragRef.current.active = false;
        setDragging(false);
      }
    };
    window.addEventListener('mousemove', onMove);
    window.addEventListener('mouseup', onUp);
    return () => {
      window.removeEventListener('mousemove', onMove);
      window.removeEventListener('mouseup', onUp);
    };
  }, [tMin, tMax]);

  const handleMouseDown = (e: React.MouseEvent<HTMLCanvasElement>) => {
    if (!vcd?.available) return;
    dragRef.current = { active: true, startX: e.clientX, origStart: viewStart, origEnd: viewEnd };
    setDragging(true);
  };

  const handleCanvasMouseMove = (e: React.MouseEvent<HTMLCanvasElement>) => {
    if (!vcd?.available) return;
    const rect = e.currentTarget.getBoundingClientRect();
    if (rect.width <= 0) return;
    const ratio = Math.min(1, Math.max(0, (e.clientX - rect.left) / rect.width));
    setHoverT(viewStart + ratio * viewSpan);
  };

  const readoutT = hoverT ?? (vcd?.available ? viewEnd : null);
  const thresholdPct = util?.threshold_pct ?? ADR_THRESHOLD_PCT;
  const targetMhz = util?.target_mhz ?? TARGET_FMAX_MHZ;
  const anyOverThreshold =
    util?.available === true &&
    (util.ecp5_fallback === true ||
      ('timing_met' in util && util.timing_met === false) ||
      ICE40_BUDGET.some((b) => {
        const item = getResourceItem(util, b.key);
        if (!item) return false;
        const pct = item.pct ?? computeUtilizationPct(item.used, item.available || b.capacity);
        return pct >= thresholdPct;
      }));

  return (
    <Panel
      title="FPGA VCD & utilization"
      className="area-vcd"
      aside={
        <div style={{ display: 'flex', alignItems: 'center', gap: 6, flexWrap: 'wrap' }}>
          <span className="muted" style={{ fontSize: 11 }}>
            {localLabel
              ? `local: ${localLabel}`
              : vcd?.available
                ? vcd.source ?? 'recordings/fpga_seu_masking.vcd'
                : loading
                  ? 'checking /api/fpga/*'
                  : 'offline / awaiting sim'}
          </span>
          <input
            ref={fileInputRef}
            type="file"
            accept=".vcd"
            aria-label="Load local VCD file"
            style={{ display: 'none' }}
            onChange={handleFileChange}
          />
          <button
            type="button"
            className="btn"
            style={{ padding: '2px 8px', fontSize: 11 }}
            onClick={() => fileInputRef.current?.click()}
          >
            Load .vcd
          </button>
          {localLabel && (
            <button
              type="button"
              className="btn"
              style={{ padding: '2px 8px', fontSize: 11 }}
              onClick={() => {
                setLocalLabel(null);
                void loadBackend(false);
              }}
            >
              Backend VCD
            </button>
          )}
          <button
            type="button"
            className="btn"
            style={{ padding: '2px 8px', fontSize: 11 }}
            onClick={() => void loadBackend(Boolean(localLabel))}
          >
            Refresh
          </button>
        </div>
      }
    >
      <div
        style={{
          display: 'flex',
          flexWrap: 'wrap',
          gap: 10,
          alignItems: 'flex-start',
        }}
      >
        {/* Left: Digital Waveform Viewer */}
        <div style={{ flex: '999 1 560px', minWidth: 0, display: 'flex', flexDirection: 'column', gap: 6 }}>
          {/* Toolbar + Cursor Readout */}
          <div
            style={{
              display: 'flex',
              alignItems: 'center',
              gap: 6,
              flexWrap: 'wrap',
              paddingBottom: 4,
              borderBottom: '1px solid var(--line)',
            }}
          >
            <button
              type="button"
              className="btn"
              style={{ padding: '2px 8px', fontSize: 11 }}
              disabled={!vcd?.available}
              onClick={() => setView(([s, e]) => zoomRange(s, e, tMin, tMax, 0.5, 0.5))}
              title="Zoom in"
            >
              + Zoom
            </button>
            <button
              type="button"
              className="btn"
              style={{ padding: '2px 8px', fontSize: 11 }}
              disabled={!vcd?.available || !isZoomed}
              onClick={() => setView(([s, e]) => zoomRange(s, e, tMin, tMax, 2, 0.5))}
              title="Zoom out"
            >
              - Zoom
            </button>
            <button
              type="button"
              className="btn"
              style={{ padding: '2px 8px', fontSize: 11 }}
              disabled={!vcd?.available || !isZoomed}
              onClick={() => setView([tMin, tMax])}
              title="Reset zoom to full trace"
            >
              Reset Zoom
            </button>
            <div className="tabs" role="group" aria-label="Bus radix" style={{ marginLeft: 4 }}>
              {(['hex', 'bin', 'dec'] as const).map((r) => (
                <button
                  key={r}
                  type="button"
                  aria-selected={radix === r}
                  style={{ fontSize: 11, padding: '1px 6px' }}
                  onClick={() => setRadix(r)}
                >
                  {r.toUpperCase()}
                </button>
              ))}
            </div>
            <div style={{ marginLeft: 'auto', fontSize: 11, display: 'flex', gap: 10, alignItems: 'center' }}>
              {vcd?.available ? (
                <>
                  <span className="muted">
                    Window {formatTime(viewStart, vcd.timescale)} .. {formatTime(viewEnd, vcd.timescale)}
                  </span>
                  <span style={{ color: hoverT !== null ? '#4fd6ff' : 'var(--muted)' }}>
                    Cursor: <b>{readoutT !== null ? formatTime(readoutT, vcd.timescale) : '--'}</b>
                  </span>
                </>
              ) : (
                <span className="muted">No waveform active</span>
              )}
            </div>
          </div>

          {/* Clickable SEU Event Markers */}
          {vcd?.available && seuMarkers.length > 0 && (
            <div style={{ display: 'flex', alignItems: 'center', gap: 6, flexWrap: 'wrap' }}>
              <span className="muted" style={{ fontSize: 11 }}>
                SEU events ({seuMarkers.length}):
              </span>
              {seuMarkers.slice(0, 12).map((m, idx) => (
                <button
                  key={`${m.t}-${m.label}-${idx}`}
                  type="button"
                  className="btn"
                  style={{
                    padding: '1px 6px',
                    fontSize: 10,
                    borderColor: '#ff4d5e',
                    color: '#ff8290',
                    background: 'rgba(255, 77, 94, 0.1)',
                  }}
                  title={`Jump to ${m.label} at ${formatTime(m.t, vcd.timescale)}`}
                  onClick={() => {
                    setView(jumpToMarkerRange(m.t, tMin, tMax));
                    setHoverT(m.t);
                  }}
                >
                  SEU @ {formatTime(m.t, vcd.timescale)} ({m.label})
                </button>
              ))}
            </div>
          )}

          {/* Waveform View or Graceful Empty State */}
          {vcd?.available && vcd.signals.length > 0 ? (
            <>
              <div
                style={{
                  display: 'flex',
                  border: '1px solid var(--line)',
                  borderRadius: 3,
                  background: '#070c16',
                  maxHeight: 340,
                  overflowY: 'auto',
                  overflowX: 'hidden',
                }}
              >
                {/* Signal names & cursor value readout column */}
                <div
                  style={{
                    width: LABEL_W,
                    flexShrink: 0,
                    borderRight: '1px solid var(--line)',
                    background: '#0a1120',
                  }}
                >
                  <div
                    style={{
                      height: AXIS_H,
                      padding: '0 8px',
                      display: 'flex',
                      alignItems: 'center',
                      justifyContent: 'space-between',
                      borderBottom: '1px solid var(--line)',
                      background: '#0b1322',
                      fontSize: 10,
                      color: 'var(--muted)',
                    }}
                  >
                    <span>SIGNAL ({vcd.signals.length})</span>
                    <span>VALUE</span>
                  </div>
                  {vcd.signals.map((sig, idx) => {
                    const color = signalColor(sig.name, sig.width);
                    const tint = signalRowTint(sig.name);
                    const rawVal = readoutT !== null ? valueAtTime(sig.events, readoutT) : 'x';
                    const formatted = formatSignalValue(rawVal, sig.width, radix);
                    const fullTitle = `${sig.scope ? `${sig.scope}.` : ''}${sig.name}${sig.width > 1 ? `[${sig.width - 1}:0]` : ''}`;
                    return (
                      <div
                        key={`${sig.id}-${sig.name}-${idx}`}
                        title={fullTitle}
                        style={{
                          height: ROW_H,
                          padding: '0 8px',
                          display: 'grid',
                          gridTemplateColumns: '8px minmax(0, 1fr) auto',
                          gap: 6,
                          alignItems: 'center',
                          borderBottom: '1px solid #111c30',
                          background: tint ?? undefined,
                          fontSize: 11,
                        }}
                      >
                        <span
                          style={{
                            width: 7,
                            height: 7,
                            borderRadius: '50%',
                            background: color,
                            display: 'inline-block',
                          }}
                        />
                        <span style={{ overflow: 'hidden', textOverflow: 'ellipsis', whiteSpace: 'nowrap' }}>
                          {sig.name}
                          {sig.width > 1 && (
                            <span className="muted" style={{ fontSize: 10 }}>
                              [{sig.width - 1}:0]
                            </span>
                          )}
                        </span>
                        <span
                          style={{
                            color: formatted === '1' || (sig.width > 1 && formatted !== '0x0') ? color : 'var(--muted)',
                            fontWeight: 600,
                            fontSize: 10,
                          }}
                        >
                          {formatted}
                        </span>
                      </div>
                    );
                  })}
                </div>

                {/* Canvas waveform track */}
                <div ref={canvasHostRef} style={{ flex: 1, minWidth: 0, position: 'relative' }}>
                  <canvas
                    ref={canvasRef}
                    onMouseDown={handleMouseDown}
                    onMouseMove={handleCanvasMouseMove}
                    onMouseLeave={() => setHoverT(null)}
                    style={{
                      display: 'block',
                      cursor: dragging ? 'grabbing' : 'crosshair',
                    }}
                  />
                </div>
              </div>

              {/* Pan scrubber when zoomed */}
              {isZoomed && (
                <div style={{ display: 'flex', alignItems: 'center', gap: 8, fontSize: 10 }}>
                  <span className="muted">Pan</span>
                  <input
                    type="range"
                    aria-label="Pan waveform"
                    min={tMin}
                    max={Math.max(tMin, tMax - viewSpan)}
                    step={Math.max(1e-6, totalSpan / 1000)}
                    value={viewStart}
                    onChange={(e) => {
                      const nextStart = Number(e.target.value);
                      setView(clampViewRange(nextStart, nextStart + viewSpan, tMin, tMax));
                    }}
                    style={{ flex: 1, accentColor: '#4fd6ff' }}
                  />
                  <span className="muted">{Math.round((totalSpan / viewSpan) * 10) / 10}x</span>
                </div>
              )}
            </>
          ) : (
            <div
              style={{
                border: '1px dashed var(--line)',
                borderRadius: 3,
                padding: '18px 14px',
                background: '#081020',
                display: 'flex',
                flexDirection: 'column',
                gap: 8,
              }}
            >
              <div>
                <b>Waveform not generated yet</b>{' '}
                <span className="muted">(GET /api/fpga/vcd returned available: false)</span>
              </div>
              <p className="muted" style={{ fontSize: 11 }}>
                Run <code style={{ color: '#4fd6ff' }}>make -C fpga sim</code> to generate{' '}
                <code>recordings/fpga_seu_masking.vcd</code>, or load any GTKWave / cocotb /{' '}
                <code>logic_probe</code> <code>.vcd</code> file locally:
              </p>
              <div style={{ display: 'flex', gap: 8, alignItems: 'center' }}>
                <button
                  type="button"
                  className="btn"
                  onClick={() => fileInputRef.current?.click()}
                >
                  Open local .vcd file
                </button>
                <span className="muted" style={{ fontSize: 11 }}>
                  Supports scalar signals, multi-bit buses, wheel zoom, drag pan & SEU markers.
                </span>
              </div>
            </div>
          )}
        </div>

        {/* Right: FPGA Resource Utilization (iCE40UP5K vs ADR-0005 70% threshold) */}
        <div
          style={{
            flex: '1 1 310px',
            minWidth: 280,
            border: '1px solid var(--line)',
            borderRadius: 3,
            padding: '8px 10px',
            background: '#081020',
            display: 'flex',
            flexDirection: 'column',
            gap: 8,
          }}
        >
          <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between', gap: 6 }}>
            <div>
              <div style={{ fontFamily: 'var(--sans)', fontWeight: 600, fontSize: 13 }}>
                iCE40UP5K Utilization
              </div>
              <div className="muted" style={{ fontSize: 10 }}>
                {util?.board ?? 'iCEBreaker (SG48)'} · ADR-0005 {thresholdPct}% ECP5 gate
              </div>
            </div>
            <span
              style={{
                fontSize: 10,
                padding: '1px 6px',
                borderRadius: 2,
                border: '1px solid',
                borderColor: !util?.available ? 'var(--line)' : anyOverThreshold ? '#ff4d5e' : '#46d89b',
                color: !util?.available ? 'var(--muted)' : anyOverThreshold ? '#ff4d5e' : '#46d89b',
              }}
            >
              {!util?.available ? 'PENDING' : anyOverThreshold ? 'ECP5 FALLBACK' : 'FITS ICE40'}
            </span>
          </div>

          <div style={{ display: 'flex', flexDirection: 'column', gap: 7 }}>
            {ICE40_BUDGET.map((b) => {
              const item = getResourceItem(util, b.key);
              const cap = item?.available && item.available > 0 ? item.available : b.capacity;
              const hasData = Boolean(util?.available && item);
              const pct = hasData ? (item!.pct ?? computeUtilizationPct(item!.used, cap)) : 0;
              const barColor = hasData ? utilizationColor(pct, thresholdPct) : '#33507c';
              return (
                <div key={b.key} style={{ display: 'flex', flexDirection: 'column', gap: 2 }}>
                  <div style={{ display: 'flex', justifyContent: 'space-between', fontSize: 11 }}>
                    <span>
                      <b>{b.label}</b>{' '}
                      <span className="muted" style={{ fontSize: 10 }}>
                        {b.primitive}
                      </span>
                    </span>
                    <span style={{ color: hasData && pct >= thresholdPct ? '#ff4d5e' : 'var(--text)' }}>
                      {hasData ? `${item!.used} / ${cap} (${pct.toFixed(1)}%)` : `-- / ${cap}`}
                    </span>
                  </div>
                  <div
                    style={{
                      position: 'relative',
                      height: 8,
                      background: '#0d172a',
                      border: '1px solid #16233a',
                      borderRadius: 2,
                      overflow: 'hidden',
                    }}
                  >
                    {hasData && (
                      <div
                        style={{
                          width: `${Math.min(100, pct)}%`,
                          height: '100%',
                          background: barColor,
                        }}
                      />
                    )}
                    {/* 70% ADR-0005 ECP5-fallback dashed threshold marker */}
                    <div
                      title={`ADR-0005 ${thresholdPct}% ECP5 fallback threshold`}
                      style={{
                        position: 'absolute',
                        left: `${thresholdPct}%`,
                        top: 0,
                        bottom: 0,
                        borderLeft: '1px dashed #ff8a3d',
                        pointerEvents: 'none',
                      }}
                    />
                  </div>
                </div>
              );
            })}

            {/* Fmax vs 12 MHz target */}
            <div
              style={{
                marginTop: 2,
                paddingTop: 6,
                borderTop: '1px solid var(--line)',
                display: 'flex',
                justifyContent: 'space-between',
                alignItems: 'center',
                fontSize: 11,
              }}
            >
              <span>
                <b>Fmax</b>{' '}
                <span className="muted" style={{ fontSize: 10 }}>
                  vs {targetMhz} MHz clk
                </span>
              </span>
              {util?.available && typeof util.fmax_mhz === 'number' ? (
                <span style={{ color: util.fmax_mhz >= targetMhz ? '#46d89b' : '#ff4d5e', fontWeight: 600 }}>
                  {util.fmax_mhz.toFixed(2)} MHz ({util.fmax_mhz >= targetMhz ? 'PASS' : 'FAIL'})
                </span>
              ) : (
                <span className="muted">-- MHz / {targetMhz} MHz</span>
              )}
            </div>
          </div>

          {!util?.available && (
            <p className="muted" style={{ fontSize: 10, lineHeight: 1.4 }}>
              <code>utilization.json</code> not ready yet — run <code>make -C fpga report</code> (nextpnr-ice40).
              Dashed line marks the ADR-0005 {thresholdPct}% ULX3S/ECP5 fallback threshold.
            </p>
          )}
        </div>
      </div>
    </Panel>
  );
}
