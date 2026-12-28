import { describe, expect, it } from 'vitest';
import type { Envelope, Payloads } from '../types';
import { emptyTelemetry, ingest, useStore } from './store';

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

  it('preserves incidentCount across >400 evicted events and resets on time jump', () => {
    const incEvent = (code: string, incidentId?: string) => ({
      code,
      severity: 'HIGH' as const,
      subsystem: 'thermal',
      channel: 'thermal.fpga',
      message: `${incidentId ?? 'INC'}: anomaly`,
      level: 'L2',
      data: incidentId ? { incident_id: incidentId } : {},
    });

    let t = ingest(emptyTelemetry(), [
      env('event', incEvent('INCIDENT_OPEN', 'INC-0001'), 1, 0),
      env('event', incEvent('INCIDENT_OPEN', 'INC-0001'), 2, 1), // duplicate incident_id ignored
      env('event', incEvent('INCIDENT_UPDATE', 'INC-0001'), 3, 2),
      env('event', incEvent('INCIDENT_OPEN', 'INC-0002'), 4, 3),
      env('event', incEvent('INCIDENT_OPEN'), 5, 4), // no incident_id still counts once
      env('event', incEvent('INCIDENT_CLOSE', 'INC-0001'), 6, 5),
    ]);
    expect(t.incidentCount).toBe(3);

    // Push 450 more events so all original INCIDENT_OPEN events are evicted past MAX_EVENTS (400)
    const filler: Envelope[] = [];
    for (let i = 0; i < 450; i++) {
      filler.push(env('event', incEvent('THERMAL_WARN'), 10 + i, 10 + i));
    }
    t = ingest(t, filler);
    expect(t.events.length).toBe(400);
    expect(t.events.some((e) => e.code === 'INCIDENT_OPEN')).toBe(false);
    expect(t.incidentCount).toBe(3);

    // Sim time jump back resets telemetry and incidentCount
    t = ingest(t, [env('thermal', { node: 'mcu', temp_c: 20 }, 1, 0)]);
    expect(t.incidentCount).toBe(0);
    expect(t.incidentIds.size).toBe(0);
  });

  it('seeds mode only when data.mode is unset without overwriting stream mode', () => {
    useStore.getState().clear();
    expect(useStore.getState().data.mode).toBeNull();
    useStore.getState().seedMode('NOMINAL');
    expect(useStore.getState().data.mode).toBe('NOMINAL');
    useStore.getState().seedMode('SAFE');
    expect(useStore.getState().data.mode).toBe('NOMINAL');
    useStore.getState().clear();
  });
});
