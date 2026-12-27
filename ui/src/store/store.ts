import { create } from 'zustand';
import type { Envelope, Link, Mode, Payloads, SourceKind, TcStage } from '../types';
import { Ring } from './ring';

export const HISTORY = 900; // samples at 1 Hz = 15 min
const MAX_EVENTS = 400;
const RESET_JUMP_US = 30e6;

export type EventItem = Payloads['event'] & { id: number; t_us: number };
export interface Transition {
  t_us: number;
  from: Mode;
  to: Mode;
  reason: string;
}
export interface SourceStat {
  id: string;
  kind: SourceKind;
  lastSeq: number;
  gaps: number;
  count: number;
  replayed: boolean;
  syncUs: number;
  channels: string[];
}
export interface TcLine {
  tc_id: number;
  stage: TcStage;
  detail: string;
  t_us: number;
}

export interface Telemetry {
  tUs: number;
  /** key: thermal.<node> | twin.<node> | residual.<channel> | power.<group> */
  series: Map<string, Ring>;
  events: EventItem[];
  transitions: Transition[];
  mode: Mode | null;
  isolated: string[];
  sources: Map<string, SourceStat>;
  commanded: Map<string, number>;
  tcLines: TcLine[];
  incidentRev: number;
  nextEventId: number;
}

export function emptyTelemetry(): Telemetry {
  return {
    tUs: 0,
    series: new Map(),
    events: [],
    transitions: [],
    mode: null,
    isolated: [],
    sources: new Map(),
    commanded: new Map(),
    tcLines: [],
    incidentRev: 0,
    nextEventId: 1,
  };
}

function ring(t: Telemetry, key: string, width: number): Ring {
  let r = t.series.get(key);
  if (!r) t.series.set(key, (r = new Ring(HISTORY, width)));
  return r;
}

/** Fold one batch into the telemetry state (mutates and returns it). */
export function ingest(state: Telemetry, batch: Envelope[]): Telemetry {
  let t = state;
  for (const env of batch) {
    if (env.t_aligned_us < t.tUs - RESET_JUMP_US) t = emptyTelemetry(); // sim was reset
    t.tUs = Math.max(t.tUs, env.t_aligned_us);
    const s = env.t_aligned_us / 1e6;

    let src = t.sources.get(env.source_id);
    if (!src) {
      src = {
        id: env.source_id, kind: env.kind, lastSeq: env.seq, gaps: 0, count: 0,
        replayed: false, syncUs: 0, channels: [],
      };
      t.sources.set(env.source_id, src);
    } else if (env.seq > src.lastSeq + 1) src.gaps += env.seq - src.lastSeq - 1;
    src.lastSeq = env.seq;
    src.count++;
    src.kind = env.kind;
    src.replayed = env.replayed;
    src.syncUs = env.sync_uncertainty_us;
    const seen = (c: string) => {
      if (!src.channels.includes(c)) src.channels.push(c);
    };

    switch (env.type) {
      case 'thermal':
        ring(t, `thermal.${env.payload.node}`, 1).push(s, [env.payload.temp_c]);
        seen(`thermal.${env.payload.node}`);
        break;
      case 'prediction': {
        const p = env.payload;
        if (p.horizon_s === 0) ring(t, `twin.${p.node}`, 3).push(s, [p.temp_c, p.band_lo_c, p.band_hi_c]);
        break;
      }
      case 'residual':
        ring(t, `residual.${env.payload.channel}`, 2).push(s, [env.payload.value, env.payload.sigma]);
        break;
      case 'power': {
        const p = env.payload;
        ring(t, `power.${p.channel}`, 2).push(s, [p.power_w, t.commanded.get(p.channel) ?? NaN]);
        seen(`power.${p.channel}`);
        break;
      }
      case 'load_cmd':
        t.commanded.set(env.payload.group, env.payload.power_w);
        break;
      case 'event': {
        const p = env.payload;
        t.events.push({ ...p, id: t.nextEventId++, t_us: env.t_aligned_us });
        if (t.events.length > MAX_EVENTS) t.events.splice(0, t.events.length - MAX_EVENTS);
        if (p.code === 'FDIR_ISOLATE' && !t.isolated.includes(p.channel)) t.isolated = [...t.isolated, p.channel];
        break;
      }
      case 'mode': {
        const p = env.payload;
        t.mode = p.to_mode;
        t.transitions = [...t.transitions.slice(-19), {
          t_us: env.t_aligned_us, from: p.from_mode, to: p.to_mode, reason: p.reason,
        }];
        if (p.to_mode === 'NOMINAL' && p.from_mode !== 'BOOT') t.isolated = [];
        break;
      }
      case 'tc_report':
        t.tcLines = [...t.tcLines.slice(-39), { ...env.payload, t_us: env.t_aligned_us }];
        break;
      case 'incident':
        t.incidentRev++;
        break;
      default:
        break;
    }
  }
  return t;
}

export interface Focus extends Link {
  rev: number;
}

interface UiState {
  data: Telemetry;
  version: number;
  linkUp: boolean;
  selected: string;
  tab: 'node' | 'power';
  focus: Focus | null;
  apply(batch: Envelope[]): void;
  clear(): void;
  setLink(up: boolean): void;
  select(node: string): void;
  setTab(tab: 'node' | 'power'): void;
  jumpTo(link: Link): void;
}

export const useStore = create<UiState>((set) => ({
  data: emptyTelemetry(),
  version: 0,
  linkUp: false,
  selected: 'fpga',
  tab: 'node',
  focus: null,
  apply: (batch) => set((s) => ({ data: ingest(s.data, batch), version: s.version + 1 })),
  clear: () => set((s) => ({ data: emptyTelemetry(), version: s.version + 1, focus: null })),
  setLink: (linkUp) => set({ linkUp }),
  select: (selected) => set({ selected, tab: 'node', focus: null }),
  setTab: (tab) => set({ tab, focus: null }),
  jumpTo: (link) =>
    set((s) => {
      const [kind, id] = link.channel.split(/\.(.*)/);
      const focus = { ...link, rev: (s.focus?.rev ?? 0) + 1 };
      return kind === 'power' ? { focus, tab: 'power' } : { focus, tab: 'node', selected: id };
    }),
}));
