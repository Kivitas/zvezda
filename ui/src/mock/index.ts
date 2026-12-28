/** In-browser stand-in for the backend: a toy twin, fault injection, FDIR and reports. */
import type {
  DataSource, Envelope, FaultRequest, IncidentDetail, IncidentSummary, Mode, Payloads, Severity,
  SourceKind, TcRequest, TcStage,
} from '../types';
import { MOCK_MODEL } from './model';
import { buildReport, type MockAlarm } from './report';
import { initialTemps, step, type Temps } from './thermal';

interface Fault extends FaultRequest {
  t0: number;
}

const NOMINAL_LOADS = () => Object.fromEntries(MOCK_MODEL.load_groups.map((g) => [g.id, g.nominal_w]));
const IR_NODES = ['fpga', 'regulator', 'battery', 'payload'];
const VOLTS: Record<string, number> = { bus_5v: 5, bus_3v3: 3.3, heater_1: 7.4, payload: 5 };

function rng(seed: number) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let x = Math.imul(a ^ (a >>> 15), 1 | a);
    x ^= x + Math.imul(x ^ (x >>> 7), 61 | x);
    return ((x ^ (x >>> 14)) >>> 0) / 4294967296;
  };
}

export class MockSim implements DataSource {
  readonly mock = true;
  private t = 0;
  private rand = rng(7);
  private plant: Temps = initialTemps();
  private twin: Temps = initialTemps();
  private loads = NOMINAL_LOADS();
  private faults: Fault[] = [];
  private mode: Mode = 'BOOT';
  private running = true;
  private speed = 1;
  private seq: Record<string, number> = {};
  private out: Envelope[] = [];
  private history: Envelope[] = [];
  private cusum: Record<string, number> = {};
  private alarmed = new Set<string>();
  private alarms: MockAlarm[] = [];
  private reports = new Map<string, { summary: IncidentSummary; detail: IncidentDetail }>();
  private incidentNo = 0;
  private activeIncident: string | null = null;
  private lastFault: Fault | null = null;
  private armed: { tc_id: number; req: TcRequest; t: number } | null = null;
  private tcId = 0;
  private stuck: Record<string, number> = {};

  constructor() {
    this.boot();
  }

  /** Settle the network, then record ten minutes of history with one live fault. */
  private boot() {
    Object.assign(this, {
      t: 0, rand: rng(7), loads: NOMINAL_LOADS(), faults: [], mode: 'BOOT' as Mode, out: [], history: [],
      cusum: {}, alarmed: new Set<string>(), alarms: [], reports: new Map(), incidentNo: 0,
      activeIncident: null, lastFault: null, armed: null, stuck: {}, seq: {},
    });
    let temps = initialTemps();
    for (let t = -2400; t < 0; t++) temps = step(temps, 1, t, this.loads);
    this.plant = temps;
    this.twin = { ...temps };
    this.setMode('NOMINAL', 'self-test ok');
    for (const g of MOCK_MODEL.load_groups) this.emit('load_cmd', 'onboard.supervisor', 'SIM', { group: g.id, power_w: g.nominal_w });
    while (this.t < 600) {
      if (this.t === 420) this.addFault({ fault: 'heatsink_degraded', target: 'fpga', magnitude: 6 });
      this.tick(1);
    }
    this.history = this.out;
    this.out = [];
  }

  private emit<T extends keyof Payloads>(type: T, source: string, kind: SourceKind, payload: Payloads[T]) {
    const seq = (this.seq[source] = (this.seq[source] ?? -1) + 1);
    const t_us = Math.round(this.t * 1e6);
    this.out.push({
      schema_version: 1, source_id: source, kind, replayed: false, seq, t_sample_device_us: t_us,
      t_host_rx_us: t_us, t_aligned_us: t_us, sync_uncertainty_us: kind === 'GROUND' ? 0 : 120,
      type, payload,
    } as Envelope);
  }

  private event(code: string, severity: Severity, channel: string, message: string, level: string, source = 'onboard.supervisor') {
    const subsystem = MOCK_MODEL.nodes.find((n) => channel.endsWith(n.id))?.subsystem ?? (channel.startsWith('power.') ? 'power' : 'fdir');
    this.emit('event', source, source.startsWith('ground') ? 'GROUND' : 'SIM', {
      code, severity, subsystem, channel, message, level, data: {},
    });
  }

  private setMode(to: Mode, reason: string) {
    if (to === this.mode) return;
    this.emit('mode', 'onboard.supervisor', 'SIM', { from_mode: this.mode, to_mode: to, reason });
    this.mode = to;
  }

  private command(group: string, power_w: number) {
    this.loads[group] = power_w;
    this.emit('load_cmd', 'onboard.supervisor', 'SIM', { group, power_w });
  }

  private goSafe(reason: string) {
    if (this.mode !== 'NOMINAL' && this.mode !== 'DEGRADED') return;
    this.setMode('SAFE', reason);
    for (const [g, cap] of [['payload', 0], ['heater_1', 0], ['bus_5v', 1]] as const) {
      if (this.loads[g] > cap) {
        this.event('FDIR_LOAD_SHED', 'MEDIUM', `power.${g}`, `${g} ${this.loads[g].toFixed(2)} W -> ${cap.toFixed(2)} W`, 'L2');
        this.command(g, cap);
      }
    }
  }

  private addFault(f: FaultRequest) {
    const fault = { ...f, t0: this.t };
    this.faults.push(fault);
    this.lastFault = fault;
    this.event('FAULT_INJECTED', 'INFO', '', `FAULT_INJECT ${f.fault} on ${f.target} (${f.magnitude})`, '', 'sim.faults');
  }

  private noise(sd: number) {
    return sd * Math.sqrt(-2 * Math.log(this.rand() + 1e-12)) * Math.cos(2 * Math.PI * this.rand());
  }

  private alarm(code: string, severity: Severity, channel: string, message: string, level: string, source: string) {
    this.event(code, severity, channel, message, level, source);
    this.alarms.push({ t_us: Math.round(this.t * 1e6), channel, text: message, level });
  }

  private cusumCheck(channel: string, z: number, text: () => string) {
    const s = (this.cusum[channel] = Math.max(0, (this.cusum[channel] ?? 0) + Math.abs(z) - 2.5));
    if (s > 12 && !this.alarmed.has(channel)) {
      this.alarmed.add(channel);
      this.alarm('ANOM_CUSUM', 'MEDIUM', channel, text(), 'L3', 'ground.anomaly');
    }
  }

  /** How the active faults change the plant: drawn power, extra heat and conductances. */
  private faultEffects() {
    const extraLoad: Record<string, number> = {};
    const extraHeat: Record<string, number> = {};
    const gScale: Record<string, number> = {};
    for (const f of this.faults) {
      // units as in core/zvezda/sim/plant.py
      if (f.fault === 'parasitic_load' && this.loads[f.target] > 0) extraLoad[f.target] = (extraLoad[f.target] ?? 0) + f.magnitude;
      if (f.fault === 'heatsink_degraded') {
        gScale[f.target] = f.magnitude > 1 ? 1 / f.magnitude : Math.max(f.magnitude, 1e-3);
        extraHeat[f.target] = (extraHeat[f.target] ?? 0) + 0.25;
      }
      if (f.fault === 'regulator_efficiency_drop') extraHeat.regulator = (extraHeat.regulator ?? 0) + (f.magnitude >= 1 ? f.magnitude / 100 : f.magnitude) * 20;
      if (f.fault === 'battery_resistance_rise') extraHeat.battery = (extraHeat.battery ?? 0) + f.magnitude * 0.2;
    }
    const actual: Record<string, number> = { ...this.loads };
    for (const g in extraLoad) actual[g] = (actual[g] ?? 0) + extraLoad[g];
    return { actual, extraHeat, gScale };
  }

  private tick(dt: number) {
    this.t += dt;
    this.faults = this.faults.filter((f) => f.duration_s === undefined || this.t - f.t0 < f.duration_s);
    const { actual, extraHeat, gScale } = this.faultEffects();
    this.plant = step(this.plant, dt, this.t, actual, extraHeat, gScale);
    this.twin = step(this.twin, dt, this.t, this.loads);

    let overcurrent = false;
    for (const g of MOCK_MODEL.load_groups) {
      const power = Math.max(0, actual[g.id] + this.noise(0.02));
      const v = VOLTS[g.id] ?? 5;
      if (this.faults.some((f) => f.fault === 'sensor_dropout' && f.target === `sim.power.${g.id}`)) continue;
      this.emit('power', 'sim.power', 'SIM', { channel: g.id, voltage_v: v, current_a: power / v, power_w: power });
      const res = power - this.loads[g.id];
      this.emit('residual', 'ground.twin', 'GROUND', { channel: `power.${g.id}`, value: res, sigma: 0.05, whitened: res / 0.05 });
      this.cusumCheck(`power.${g.id}`, res / 0.1, () => `${g.id} draws ${power.toFixed(2)} W, commanded ${this.loads[g.id].toFixed(2)} W`);
      if (g.id === 'bus_5v' && res > 0.5 && !this.alarmed.has('oc') && this.mode !== 'SAFE') {
        this.alarmed.add('oc');
        this.alarm('FDIR_OVERCURRENT', 'HIGH', 'power.bus_5v', `bus_5v draws ${power.toFixed(2)} W, commanded ${this.loads[g.id].toFixed(2)} W`, 'L2', 'onboard.supervisor');
        overcurrent = true;
      }
    }

    // shed only after every channel was checked against the command it was drawn under
    if (overcurrent) this.goSafe('overcurrent on bus_5v');

    for (const node of MOCK_MODEL.nodes) {
      const id = node.id;
      let meas = this.plant[id] + this.noise(0.12);
      let dropped = false;
      for (const f of this.faults) {
        if (f.target !== id) continue;
        if (f.fault === 'probe_drift') meas += (f.magnitude * (this.t - f.t0)) / 60;
        if (f.fault === 'sensor_noise_burst') meas += this.noise(f.magnitude);
        if (f.fault === 'sensor_stuck') meas = this.stuck[id] ??= meas;
        if (f.fault === 'sensor_dropout') dropped = true;
      }
      const twin = this.twin[id];
      const half = 0.8 + 0.015 * Math.abs(twin - 15);
      this.emit('prediction', 'ground.twin', 'GROUND', { node: id, temp_c: twin, band_lo_c: twin - half, band_hi_c: twin + half, horizon_s: 0 });
      // second, independent source at 0.5 Hz
      const irDue = Math.floor(this.t / 2) > Math.floor((this.t - dt) / 2);
      if (irDue && IR_NODES.includes(id) && !this.faults.some((f) => f.fault === 'sensor_dropout' && f.target.endsWith('ir_array'))) {
        const ir = this.plant[id] + 0.25 + this.noise(0.3);
        this.emit('thermal', 'sim.ir_array', 'SIM', { node: id, temp_c: ir });
        const sigma = half / 1.645;
        this.emit('residual', 'ground.twin', 'GROUND', { channel: `thermal.${id}@ir_array`, value: ir - twin, sigma, whitened: (ir - twin) / sigma });
      }
      if (dropped) continue;
      // the FPGA board is read back from the bench, the rest is simulated
      const kind: SourceKind = id === 'fpga' ? 'FPGA' : id === 'regulator' ? 'HW' : 'SIM';
      this.emit('thermal', `${kind.toLowerCase()}.thermal`, kind, { node: id, temp_c: meas });
      const res = meas - twin;
      this.emit('residual', 'ground.twin', 'GROUND', { channel: `thermal.${id}`, value: res, sigma: half / 1.645, whitened: res / (half / 1.645) });
      this.cusumCheck(`thermal.${id}`, res, () => `${id} ${meas.toFixed(1)} °C vs twin ${twin.toFixed(1)} °C ± ${half.toFixed(1)} °C`);
      if (meas > node.limit_c - 10 && !this.alarmed.has(`y.${id}`)) {
        this.alarmed.add(`y.${id}`);
        this.alarm('FDIR_LIMIT_YELLOW', 'MEDIUM', `thermal.${id}`, `${id} ${meas.toFixed(1)} °C above yellow limit`, 'L1', 'onboard.supervisor');
        if (this.mode === 'NOMINAL') this.setMode('DEGRADED', `${id} yellow limit`);
      }
      if (meas > node.limit_c && !this.alarmed.has(`r.${id}`)) {
        this.alarmed.add(`r.${id}`);
        this.alarm('FDIR_LIMIT_RED', 'HIGH', `thermal.${id}`, `${id} ${meas.toFixed(1)} °C above red limit ${node.limit_c} °C`, 'L2', 'onboard.supervisor');
        this.goSafe(`${id} red limit`);
      }
      if (this.faults.some((f) => f.fault === 'sensor_stuck' && f.target === id && this.t - f.t0 > 10) && !this.alarmed.has(`s.${id}`)) {
        this.alarmed.add(`s.${id}`);
        this.alarm('PLAUS_STUCK', 'MEDIUM', `thermal.${id}`, `${id} reading is stuck`, 'L0', 'ground.anomaly');
        this.event('FDIR_ISOLATE', 'MEDIUM', `thermal.${id}`, `thermal.${id} isolated (PLAUS_STUCK)`, 'L1');
        if (this.mode === 'NOMINAL') this.setMode('DEGRADED', `isolated thermal.${id}`);
      }
    }
    this.updateIncident();
    if (this.armed && this.t - this.armed.t > 10) {
      this.report(this.armed.tc_id, 'EXPIRED', 'arm timeout');
      this.armed = null;
    }
  }

  private updateIncident() {
    if (!this.alarms.length || !this.lastFault) return;
    const last = this.alarms[this.alarms.length - 1];
    if (Math.abs(last.t_us - this.t * 1e6) > 0.5e6) return;
    const isNew = !this.activeIncident;
    const id = (this.activeIncident ??= `INC-${String(++this.incidentNo).padStart(4, '0')}`);
    const main = this.faults.find((f) => f.fault === 'parasitic_load') ?? this.lastFault;
    const truth = this.faults.map((f) => `${f.fault}(${f.target})`).join(' + ');
    const detail = buildReport(id, main.fault, main.target, this.alarms, this.mode, truth);
    const { title, severity, t0_us } = detail.report;
    this.reports.set(id, { summary: { incident_id: id, title, severity: severity as Severity, t_us: t0_us }, detail });
    this.emit('incident', 'ground.autopsy', 'GROUND', { incident_id: id, title, severity: severity as Severity });
    this.event(isNew ? 'INCIDENT_OPEN' : 'INCIDENT_UPDATE', severity as Severity, '', `${id}: ${title}`, '', 'ground.correlator');
  }

  private report(tc_id: number, stage: TcStage, detail = '') {
    this.emit('tc_report', 'onboard.tc', 'SIM', { tc_id, stage, detail });
  }

  // ---------------------------------------------------------------- DataSource
  async health() {
    return { ok: true, mode: this.mode, t_us: Math.round(this.t * 1e6), running: this.running };
  }
  async model() {
    return MOCK_MODEL;
  }
  async scenarios() {
    return [
      { id: 'cfs1', name: 'CFS-1 catastrophic failure', description: 'Parasitic 5 V load while the regulator heatsink lifts.', duration_s: 300 },
      { id: 'hs1', name: 'Heatsink degradation', description: 'FPGA heatsink contact slowly lost.', duration_s: 400 },
      { id: 'sens1', name: 'Stuck probe', description: 'MCU temperature probe freezes.', duration_s: 120 },
    ];
  }
  async incidents() {
    return [...this.reports.values()].map((r) => r.summary).reverse();
  }
  async incident(id: string, reveal = false) {
    const r = this.reports.get(id);
    if (!r) throw new Error(`no incident ${id}`);
    const { report, markdown } = r.detail;
    if (!reveal) return { report: { ...report, ground_truth: undefined }, markdown };
    const truth = `## GROUND TRUTH (SIM/challenge only)\n${report.ground_truth?.text}\n\n`;
    return { report, markdown: markdown.replace('## STATUS', () => `${truth}## STATUS`) };
  }
  async forecast(horizonS: number) {
    let temps = { ...this.plant };
    const { actual, extraHeat, gScale } = this.faultEffects();
    for (let s = 0; s < horizonS; s += 2) temps = step(temps, 2, this.t + s, actual, extraHeat, gScale);
    return Object.fromEntries(
      Object.entries(temps).map(([n, mean]) => {
        const half = 1.2 + horizonS / 450;
        return [n, { mean, lo: mean - half, hi: mean + half }];
      }),
    );
  }
  async runScenario(id: string) {
    if (id === 'cfs1') {
      this.addFault({ fault: 'parasitic_load', target: 'bus_5v', magnitude: 3.5 });
      this.addFault({ fault: 'regulator_efficiency_drop', target: 'regulator', magnitude: 75 });
    } else if (id === 'sens1') this.addFault({ fault: 'sensor_stuck', target: 'mcu', magnitude: 0 });
    else this.addFault({ fault: 'heatsink_degraded', target: 'fpga', magnitude: 8 });
    return { run_id: `mock-${id}` };
  }
  async simControl(action: 'pause' | 'resume' | 'reset', speed?: number) {
    if (speed !== undefined) this.speed = speed;
    if (action === 'pause') this.running = false;
    if (action === 'resume') this.running = true;
    if (action === 'reset') {
      this.boot();
      this.running = true;
    }
    return { ok: true };
  }
  async setLoad(group: string, power_w: number) {
    this.command(group, power_w);
    return { ok: true };
  }
  async injectFault(f: FaultRequest) {
    this.addFault(f);
    return { ok: true };
  }
  async tc(r: TcRequest) {
    const nominal = MOCK_MODEL.load_groups.find((g) => g.id === r.args.group)?.nominal_w ?? 0;
    const hazardous =
      (r.command === 'HEATER_ENABLE' && r.args.on === true) ||
      (r.command === 'SET_LOAD' && Number(r.args.power_w) > nominal * 1.5);
    if (r.step === 'arm' && hazardous) {
      this.armed = { tc_id: ++this.tcId, req: r, t: this.t };
      this.report(this.tcId, 'ARMED', r.command);
      return { tc_id: this.tcId };
    }
    let tc_id: number;
    if (hazardous) {
      if (!this.armed || this.armed.req.command !== r.command) {
        this.report(++this.tcId, 'REJECTED', `${r.command} is hazardous: arm first`);
        return { tc_id: this.tcId };
      }
      tc_id = this.armed.tc_id;
      this.armed = null;
    } else tc_id = ++this.tcId;
    if (r.command === 'MODE_RECOVER' && (this.mode === 'NOMINAL' || this.faults.length)) {
      this.report(tc_id, 'REJECTED', this.faults.length ? 'limit breach active' : 'nothing to recover from NOMINAL');
      return { tc_id };
    }
    this.report(tc_id, 'ACCEPTED', r.command);
    this.report(tc_id, 'STARTED', r.command);
    if (r.command === 'SET_LOAD') this.command(String(r.args.group), Number(r.args.power_w));
    if (r.command === 'HEATER_ENABLE') this.command('heater_1', r.args.on ? 1 : 0);
    if (r.command === 'MODE_RECOVER') {
      this.setMode('NOMINAL', 'ground MODE_RECOVER');
      this.alarmed.clear();
      this.cusum = {};
      this.alarms = [];
      this.activeIncident = null;
    }
    if (r.command === 'FAULT_CLEAR') {
      this.faults = this.faults.filter((f) => f.fault !== r.args.fault);
      this.event('FAULT_CLEARED', 'INFO', '', `FAULT_CLEAR ${String(r.args.fault)}`, '', 'sim.faults');
    }
    this.report(tc_id, 'COMPLETED', r.command);
    return { tc_id };
  }

  subscribe(onBatch: (b: Envelope[]) => void, onLink: (up: boolean) => void) {
    onLink(true);
    let acc = 0;
    let first = true;
    const id = setInterval(() => {
      if (first) {
        first = false;
        onBatch(this.history);
      }
      if (this.running) {
        acc += 0.2 * this.speed;
        while (acc >= 0.5) {
          this.tick(0.5);
          acc -= 0.5;
        }
      }
      if (this.out.length) {
        onBatch(this.out);
        this.out = [];
      }
    }, 200);
    return () => clearInterval(id);
  }
}
