/** Wire types: mirrors core/zvezda/messages.py (Envelope.to_dict) and CONTRACTS.md. */
export type SourceKind = 'SIM' | 'HW' | 'FPGA' | 'GROUND';
export type Severity = 'INFO' | 'LOW' | 'MEDIUM' | 'HIGH' | 'CRITICAL';
export type Mode = 'BOOT' | 'NOMINAL' | 'DEGRADED' | 'SAFE' | 'SURVIVAL';
export type TcStage = 'ACCEPTED' | 'REJECTED' | 'STARTED' | 'COMPLETED' | 'FAILED' | 'ARMED' | 'EXPIRED';

export interface Payloads {
  thermal: { node: string; temp_c: number };
  power: { channel: string; voltage_v: number; current_a: number; power_w: number };
  load_cmd: { group: string; power_w: number };
  prediction: { node: string; temp_c: number; band_lo_c: number; band_hi_c: number; horizon_s: number };
  residual: { channel: string; value: number; sigma: number; whitened: number };
  event: {
    code: string;
    severity: Severity;
    subsystem: string;
    channel: string;
    message: string;
    level: string;
    data: Record<string, unknown>;
  };
  mode: { from_mode: Mode; to_mode: Mode; reason: string };
  housekeeping: { params: Record<string, number> };
  tc_report: { tc_id: number; stage: TcStage; detail: string };
  incident: { incident_id: string; title: string; severity: Severity };
}

export type Envelope = {
  [T in keyof Payloads]: {
    schema_version: number;
    source_id: string;
    kind: SourceKind;
    replayed: boolean;
    seq: number;
    t_sample_device_us: number;
    t_host_rx_us: number;
    t_aligned_us: number;
    sync_uncertainty_us: number;
    type: T;
    payload: Payloads[T];
  };
}[keyof Payloads];

export interface ModelNode {
  id: string;
  name: string;
  subsystem: string;
  pos: [number, number, number];
  size: [number, number, number];
  limit_c: number;
}
export interface Model {
  nodes: ModelNode[];
  links: { a: string; b: string; kind?: string }[];
  load_groups: { id: string; nodes: string[]; nominal_w: number }[];
}
export interface Health {
  ok: boolean;
  mode: Mode;
  t_us: number;
  running: boolean;
}
export interface Scenario {
  id: string;
  name: string;
  description: string;
  duration_s: number;
}
export interface IncidentSummary {
  incident_id: string;
  title: string;
  severity: Severity;
  t_us: number;
}
export interface Link {
  channel: string;
  t_from_us: number;
  t_to_us: number;
}
export interface Report {
  incident_id: string;
  title: string;
  severity: string;
  t0?: string;
  t0_us: number;
  mode?: { from: string; to: string };
  measured: { text: string; channel: string; first_to_fire?: boolean; link?: Link }[];
  timeline: { t_us: number; text: string; level?: string; kind?: string }[];
  correlation: string[];
  hypotheses: { fault: string; name: string; prob: number; evidence_for: string[]; evidence_against: string[] }[];
  ground_truth?: { text: string; labels: string[] };
  status: string;
}
export interface IncidentDetail {
  report: Report;
  markdown: string;
}
export type Forecast = Record<string, { mean: number; lo: number; hi: number }>;

export interface FaultRequest {
  fault: string;
  target: string;
  magnitude: number;
  duration_s?: number;
}
export interface TcRequest {
  command: string;
  args: Record<string, unknown>;
  step: 'arm' | 'execute';
}

/** Everything the UI needs from a backend; implemented by the HTTP/WS client and the mock. */
export interface DataSource {
  mock: boolean;
  health(): Promise<Health>;
  model(): Promise<Model>;
  scenarios(): Promise<Scenario[]>;
  incidents(): Promise<IncidentSummary[]>;
  /** `reveal` adds the hidden ground truth to the report. */
  incident(id: string, reveal?: boolean): Promise<IncidentDetail>;
  forecast(horizonS: number): Promise<Forecast>;
  runScenario(id: string): Promise<unknown>;
  simControl(action: 'pause' | 'resume' | 'reset', speed?: number): Promise<unknown>;
  setLoad(group: string, power_w: number): Promise<unknown>;
  injectFault(f: FaultRequest): Promise<unknown>;
  tc(r: TcRequest): Promise<{ tc_id: number }>;
  /** Stream envelope batches. Returns an unsubscribe function. */
  subscribe(onBatch: (b: Envelope[]) => void, onLink: (up: boolean) => void): () => void;
}

export interface VcdEvent {
  t: number;
  value: string;
}

export interface VcdSignal {
  id: string;
  name: string;
  scope?: string;
  width: number;
  kind?: string;
  events: VcdEvent[];
}

export interface VcdSeuMarker {
  t: number;
  label: string;
  signal?: string;
}

export interface VcdData {
  available: boolean;
  source?: string;
  timescale?: string;
  tMin: number;
  tMax: number;
  signals: VcdSignal[];
  seuMarkers?: VcdSeuMarker[];
  message?: string;
}

export interface FpgaResourceCount {
  used: number;
  available: number;
  pct?: number;
}

export interface FpgaUtilization {
  available: boolean;
  board?: string;
  target?: string;
  threshold_pct?: number;
  fmax_mhz?: number | null;
  target_mhz?: number;
  ecp5_fallback?: boolean;
  message?: string;
  resources?: {
    luts?: FpgaResourceCount;
    ffs?: FpgaResourceCount;
    ebr?: FpgaResourceCount;
    dsp?: FpgaResourceCount;
    spram?: FpgaResourceCount;
    [key: string]: FpgaResourceCount | undefined;
  };
  luts?: FpgaResourceCount;
  ffs?: FpgaResourceCount;
  ebr?: FpgaResourceCount;
  dsp?: FpgaResourceCount;
  spram?: FpgaResourceCount;
}
