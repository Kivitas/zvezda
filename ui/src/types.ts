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
  timing_met?: boolean | null;
  tmr_preserved_ffs?: number | null;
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

/** Stage 5 perception sensors & occupancy-grid fusion (core/zvezda/fusion/models.py & grid.py). */
export interface SonarMount {
  channel: number;
  name: string;
  angle_rad: number;
  angle_deg: number;
  fov_rad: number;
  fov_deg: number;
  min_range_m: number;
  max_range_m: number;
}

export interface SonarReading {
  t_aligned_us: number;
  channel: number;
  mount_angle_rad: number;
  mount_angle_deg: number;
  fov_rad: number;
  fov_deg: number;
  range_m: number | null;
  raw_echo_us: number;
  valid: boolean;
  in_dead_zone: boolean;
  is_ghost: boolean;
  ghost_range_m: number | null;
  stuck_fault: boolean;
  ringdown_m: number;
  module: string;
  name?: string;
  isolated?: boolean;
  stuck_count?: number;
  recovery_good_count?: number;
  fault_injected?: boolean;
}

export interface LidarScan {
  t_aligned_us: number;
  module: string;
  beam_count: number;
  dropout_count: number;
  dropout_angles_rad: number[];
  max_range_m: number;
  sector_mins_mm: {
    left: number;
    front: number;
    right: number;
  };
  /** Optional bitmask [2:0] = {right, front, left} matching FPGA APID 0x287. */
  sector_valid_mask?: number;
  /** Each entry is [x_m, y_m, range_m, intensity]. */
  points: [number, number, number, number][];
}

export interface RadarTarget {
  target_id: number;
  x_m: number;
  y_m: number;
  speed_mps: number;
  snr_db: number;
}

export interface RadarFrame {
  t_aligned_us: number;
  module: string;
  max_targets: number;
  max_range_m: number;
  fov_deg: number;
  targets: RadarTarget[];
}

export interface ThermalIrFrame {
  t_aligned_us: number;
  module: string;
  width: number;
  height: number;
  refresh_hz: number;
  accuracy_c: number;
  assumed_emissivity: number;
  min_c: number;
  max_c: number;
  temps_c: number[][];
  true_temps_c?: number[][];
  emissivity_map?: number[][];
}

export interface FusionGridStats {
  max_disagreement: number;
  mean_confidence: number;
  blind_spot_cells: number;
  dead_zone_cells: number;
  dropout_cells: number;
  occupied_cells: number;
  free_cells: number;
}

export interface FusionGrid {
  size: number;
  extent_m: number;
  resolution_m: number;
  origin_m: [number, number];
  sonar_dead_zone_m: number;
  isolated_sonar_channels: number[];
  fused: number[][];
  sensors: {
    lidar: number[][];
    sonar: number[][];
    radar: number[][];
  };
  confidence: number[][];
  disagreement: number[][];
  blind_spots: number[][];
  stats: FusionGridStats;
}

export interface SceneObstacle {
  id: string;
  label: string;
  shape: 'box' | 'cylinder';
  pos: [number, number, number];
  size: [number, number, number];
  yaw_rad: number;
  velocity: [number, number, number];
  lidar_reflectivity: number;
  acoustic_reflectivity: number;
  emissivity: number;
  temp_c: number;
}

export interface FusionMetrics {
  max_disagreement: number;
  mean_confidence: number;
  blind_spot_cells: number;
  dead_zone_cells: number;
  dropout_cells: number;
  occupied_cells: number;
  free_cells: number;
  stuck_n: number;
  re_enable_n: number;
  isolated_count: number;
  lidar_dropouts: number;
  radar_target_count: number;
  sonar_slot_period_ms: number;
}

export interface FusionSnapshot {
  t_aligned_us: number;
  mode: Mode;
  isolated_channels: string[];
  grid: FusionGrid;
  sonar: SonarReading[];
  sonar_mounts: SonarMount[];
  lidar: LidarScan;
  radar: RadarFrame;
  thermal_ir: ThermalIrFrame;
  scene_obstacles: SceneObstacle[];
  events: Envelope[];
  mode_history: Envelope[];
  metrics: FusionMetrics;
}

export interface FusionFaultRequest {
  channel: number;
  stuck_m?: number | null;
  action?: 'inject' | 'clear';
}

export interface FusionFaultResponse {
  action: 'inject' | 'clear';
  channel: number;
  stuck_m: number | null;
  emitted_events: Envelope[];
  snapshot: FusionSnapshot;
}

