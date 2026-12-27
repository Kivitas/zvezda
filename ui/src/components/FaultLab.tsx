import { useState } from 'react';
import { usePoll } from '../lib/hooks';
import { useStore } from '../store/store';
import type { DataSource, Model } from '../types';
import { Panel, Tabs } from './Panel';

type TargetKind = 'group' | 'node';
const FAULTS: Record<string, { target: TargetKind; def: string; magnitude: number; unit: string }> = {
  parasitic_load: { target: 'group', def: 'bus_5v', magnitude: 1.7, unit: 'W' },
  heatsink_degraded: { target: 'node', def: 'fpga', magnitude: 6, unit: 'x resistance' },
  probe_drift: { target: 'node', def: 'mcu', magnitude: 0.03, unit: '°C/s' },
  sensor_stuck: { target: 'node', def: 'mcu', magnitude: 0, unit: '' },
  sensor_noise_burst: { target: 'node', def: 'radio', magnitude: 10, unit: 'x sigma' },
  sensor_dropout: { target: 'node', def: 'regulator', magnitude: 20, unit: '' },
  battery_resistance_rise: { target: 'node', def: 'battery', magnitude: 4, unit: 'x' },
  regulator_efficiency_drop: { target: 'node', def: 'regulator', magnitude: 6, unit: '' },
};

type Act = (label: string, p: () => Promise<unknown>) => void;

function Inject({ source, model, act }: { source: DataSource; model: Model; act: Act }) {
  const [fault, setFault] = useState('parasitic_load');
  const [target, setTarget] = useState('bus_5v');
  const [magnitude, setMagnitude] = useState('1.7');
  const [duration, setDuration] = useState('');
  const spec = FAULTS[fault];
  const targets = spec.target === 'group' ? model.load_groups.map((g) => g.id) : model.nodes.map((n) => n.id);
  return (
    <form
      className="form"
      onSubmit={(e) => {
        e.preventDefault();
        act(`Injected ${fault} on ${target}`, () =>
          source.injectFault({ fault, target, magnitude: Number(magnitude), duration_s: duration ? Number(duration) : undefined }));
      }}
    >
      <label className="wide">Fault
        <select
          value={fault}
          onChange={(e) => {
            const f = FAULTS[e.target.value];
            setFault(e.target.value);
            setTarget(f.def);
            setMagnitude(String(f.magnitude));
          }}
        >
          {Object.keys(FAULTS).map((f) => <option key={f}>{f}</option>)}
        </select>
      </label>
      <label className="wide">Target
        <select value={target} onChange={(e) => setTarget(e.target.value)}>
          {targets.map((t) => <option key={t}>{t}</option>)}
        </select>
      </label>
      <label>Magnitude {spec.unit && <span className="muted">({spec.unit})</span>}
        <input type="number" step="any" required value={magnitude} onChange={(e) => setMagnitude(e.target.value)} />
      </label>
      <label>Duration (s)
        <input type="number" min="1" placeholder="until reset" value={duration} onChange={(e) => setDuration(e.target.value)} />
      </label>
      <button className="btn wide" type="submit">Inject fault</button>
    </form>
  );
}

function Scenarios({ source, act }: { source: DataSource; act: Act }) {
  const { value, error } = usePoll(() => source.scenarios(), 15000, [source]);
  if (error && !value) return <p className="error">Scenarios unavailable: {error}</p>;
  return (
    <ul className="scenarios">
      {value?.map((s) => (
        <li key={s.id}>
          <div><b>{s.name}</b><span className="muted">{s.description} ({s.duration_s} s)</span></div>
          <button className="btn" onClick={() => act(`Started ${s.id}`, () => source.runScenario(s.id))}>Run</button>
        </li>
      ))}
      {value?.length === 0 && <li className="muted">The server lists no scenarios.</li>}
    </ul>
  );
}

function Loads({ source, model, act }: { source: DataSource; model: Model; act: Act }) {
  const [draft, setDraft] = useState<Record<string, number>>({});
  const commanded = useStore.getState().data.commanded;
  return (
    <ul className="loads">
      {model.load_groups.map((g) => {
        const v = draft[g.id] ?? commanded.get(g.id) ?? g.nominal_w;
        const commit = () => {
          if (draft[g.id] === undefined) return;
          act(`Set ${g.id} to ${v.toFixed(1)} W`, () => source.setLoad(g.id, v));
          setDraft(({ [g.id]: _, ...rest }) => rest);
        };
        return (
          <li key={g.id}>
            <label htmlFor={`load-${g.id}`}>{g.id}</label>
            <input id={`load-${g.id}`} type="range" min="0" max="5" step="0.1" value={v}
              onChange={(e) => setDraft((d) => ({ ...d, [g.id]: Number(e.target.value) }))}
              onPointerUp={commit} onKeyUp={commit} />
            <span>{v.toFixed(1)} W</span>
          </li>
        );
      })}
    </ul>
  );
}

export function FaultLab({ source, model }: { source: DataSource; model: Model }) {
  const [tab, setTab] = useState<'inject' | 'scenarios' | 'loads'>('inject');
  const [status, setStatus] = useState<{ ok: boolean; text: string } | null>(null);
  const [confirm, setConfirm] = useState(false);
  const [speed, setSpeed] = useState('1');
  const [paused, setPaused] = useState(false);
  const clear = useStore((s) => s.clear);
  const act: Act = (label, p) => {
    p().then(
      () => setStatus({ ok: true, text: label }),
      (e: Error) => setStatus({ ok: false, text: e.message }),
    );
  };
  return (
    <Panel
      title="Fault lab"
      className="area-faultlab"
      aside={<Tabs value={tab} options={[['inject', 'Inject'], ['scenarios', 'Scenarios'], ['loads', 'Loads']]} onChange={setTab} />}
    >
      <div className="faultlab-tab">
        {tab === 'inject' && <Inject source={source} model={model} act={act} />}
        {tab === 'scenarios' && <Scenarios source={source} act={act} />}
        {tab === 'loads' && <Loads source={source} model={model} act={act} />}
      </div>
      <p className={status?.ok === false ? 'error status' : 'muted status'} role="status">{status?.text}</p>
      <div className="simctl">
        <button className="btn" onClick={() => {
          const next = !paused;
          setPaused(next);
          act(next ? 'Paused' : 'Resumed', () => source.simControl(next ? 'pause' : 'resume'));
        }}>{paused ? 'Resume' : 'Pause'}</button>
        <button className="btn" onClick={() => {
          clear();
          setPaused(false);
          act('Simulation reset', () => source.simControl('reset'));
        }}>Reset</button>
        <label>Speed
          <select value={speed} onChange={(e) => {
            setSpeed(e.target.value);
            act(`Speed ${e.target.value}x`, () => source.simControl(paused ? 'pause' : 'resume', Number(e.target.value)));
          }}>
            {['1', '2', '5', '10', '30'].map((s) => <option key={s} value={s}>{s}x</option>)}
          </select>
        </label>
      </div>
      <button className="catastrophe" onClick={() => setConfirm(true)}>SIMULATE CATASTROPHIC FAILURE</button>
      {confirm && (
        <div className="overlay" role="dialog" aria-modal="true" aria-labelledby="cfs-title"
          onKeyDown={(e) => e.key === 'Escape' && setConfirm(false)}>
          <div className="confirm">
            <h3 id="cfs-title">Run scenario CFS-1?</h3>
            <p>This injects a catastrophic failure into the simulated spacecraft. Expect alarms, load shedding and a mode change.</p>
            <div>
              <button className="btn" autoFocus onClick={() => setConfirm(false)}>Cancel</button>
              <button className="btn danger" onClick={() => {
                setConfirm(false);
                act('CFS-1 running', () => source.runScenario('cfs1'));
              }}>Run CFS-1</button>
            </div>
          </div>
        </div>
      )}
    </Panel>
  );
}
