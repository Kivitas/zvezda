import { describe, expect, it } from 'vitest';
import type { Envelope, Payloads } from '../types';
import { emptyTelemetry, ingest } from './store';

function env<T extends keyof Payloads>(type: T, payload: Payloads[T], tS: number, seq = 0): Envelope {
  return {
    schema_version: 1, source_id: `src.${type}`, kind: 'SIM', replayed: false, seq,
    t_sample_device_us: 0, t_host_rx_us: 0, t_aligned_us: tS * 1e6, sync_uncertainty_us: 0, type, payload,
  } as Envelope;
}

describe('ingest', () => {
  it('pairs measured power with the last commanded load and counts seq gaps', () => {
    const t = ingest(emptyTelemetry(), [
      env('load_cmd', { group: 'bus_5v', power_w: 2 }, 1),
      env('power', { channel: 'bus_5v', voltage_v: 5, current_a: 0.5, power_w: 2.5 }, 1, 0),
      env('power', { channel: 'bus_5v', voltage_v: 5, current_a: 0.5, power_w: 2.6 }, 2, 4),
    ]);
    expect(t.series.get('power.bus_5v')!.columns()).toEqual([[1, 2], [2.5, 2.6], [2, 2]]);
    expect(t.sources.get('src.power')!.gaps).toBe(3);
  });

  it('tracks isolations and clears them on recovery to NOMINAL', () => {
    const event = {
      code: 'FDIR_ISOLATE', severity: 'MEDIUM' as const, subsystem: 'fdir', channel: 'thermal.mcu',
      message: '', level: 'L1', data: {},
    };
    let t = ingest(emptyTelemetry(), [env('event', event, 1)]);
    expect(t.isolated).toEqual(['thermal.mcu']);
    t = ingest(t, [env('mode', { from_mode: 'DEGRADED', to_mode: 'NOMINAL', reason: 'ground' }, 2)]);
    expect(t.isolated).toEqual([]);
    expect(t.mode).toBe('NOMINAL');
  });

  it('keeps an IR source apart from the primary probe', () => {
    const from = (source_id: string, e: Envelope): Envelope => ({ ...e, source_id });
    const t = ingest(emptyTelemetry(), [
      from('sim.ir_array', env('thermal', { node: 'fpga', temp_c: 31 }, 1)),
      from('sim.probe.fpga', env('thermal', { node: 'fpga', temp_c: 30 }, 1)),
      from('sim.ir_array', env('thermal', { node: 'fpga', temp_c: 32 }, 1)),
      env('residual', { channel: 'thermal.fpga@sim.ir_array', value: 2, sigma: 1, whitened: 2 }, 1),
    ]);
    expect(t.series.get('thermal.fpga')!.columns()).toEqual([[1], [30]]);
    expect(t.series.get('thermal.fpga@ir_array')!.columns()).toEqual([[1], [32]]);
    expect(t.series.has('residual.thermal.fpga@ir_array')).toBe(true);
  });

  it('drops history when sim time jumps back', () => {
    let t = ingest(emptyTelemetry(), [env('thermal', { node: 'mcu', temp_c: 20 }, 500)]);
    t = ingest(t, [env('thermal', { node: 'mcu', temp_c: 21 }, 1)]);
    expect(t.series.get('thermal.mcu')!.columns()).toEqual([[1], [21]]);
  });
});
