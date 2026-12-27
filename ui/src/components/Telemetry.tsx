import type { Model } from '../types';
import { SEVERITY, subsystemColor } from '../lib/theme';
import { useTelemetry } from '../lib/hooks';
import { useStore, type Telemetry as Data } from '../store/store';
import { Chart, type Marker } from './Chart';
import { Panel, Tabs } from './Panel';

const markersFor = (d: Data, channel: string): Marker[] =>
  d.events
    .filter((e) => e.channel === channel && /^(ANOM_|PLAUS_|FDIR_)/.test(e.code))
    .map((e) => ({ t: e.t_us / 1e6, color: SEVERITY[e.severity] }));

/** Align twin (mean, lo, hi) and measurements on the union of their 1 s buckets. */
function nodeSeries(d: Data, node: string): number[][] {
  const twin = d.series.get(`twin.${node}`)?.columns() ?? [[], [], [], []];
  const meas = d.series.get(`thermal.${node}`)?.columns() ?? [[], []];
  const m = new Map(meas[0].map((t, i) => [t, meas[1][i]]));
  const tw = new Map(twin[0].map((t, i) => [t, i]));
  const xs = Array.from(new Set([...twin[0], ...meas[0]])).sort((a, b) => a - b);
  const col = (k: number) => xs.map((t) => (tw.has(t) ? twin[k][tw.get(t)!] : null) as number);
  return [xs, col(3), col(2), col(1), xs.map((t) => (m.get(t) ?? null) as number)];
}

function NodeView({ model, data }: { model: Model; data: Data }) {
  const selected = useStore((s) => s.selected);
  const select = useStore((s) => s.select);
  const focus = useStore((s) => s.focus);
  const node = model.nodes.find((n) => n.id === selected) ?? model.nodes[0];
  const color = subsystemColor(node.subsystem);
  const meas = data.series.get(`thermal.${node.id}`)?.latest()?.[1];
  const twin = data.series.get(`twin.${node.id}`)?.latest();
  const resRing = data.series.get(`residual.thermal.${node.id}`)?.columns();
  const res = resRing
    ? [resRing[0], resRing[2].map((s) => 2 * s), resRing[2].map((s) => -2 * s), resRing[1]]
    : [[], [], [], []];
  const lastRes = resRing?.[1].at(-1);
  const markers = markersFor(data, `thermal.${node.id}`);
  const range: [number, number] | null =
    focus?.channel === `thermal.${node.id}` ? [focus.t_from_us / 1e6, focus.t_to_us / 1e6] : null;
  const fmt = (v: number | undefined) => (v === undefined ? '--.-' : v.toFixed(1));

  return (
    <div className="telemetry">
      <div className="node-pick">
        <span className="dot" style={{ background: color }} />
        <select aria-label="Node" value={node.id} onChange={(e) => select(e.target.value)}>
          {model.nodes.map((n) => (
            <option key={n.id} value={n.id}>{n.name}</option>
          ))}
        </select>
        <span className="muted">limit {node.limit_c} °C</span>
      </div>
      <dl className="readouts">
        <div><dt>Measured</dt><dd style={{ color }}>{fmt(meas)}<small>°C</small></dd></div>
        <div><dt>Twin</dt><dd>{fmt(twin?.[1])}<small>°C</small></dd></div>
        <div><dt>90 % band</dt><dd>{twin ? `±${((twin[3] - twin[2]) / 2).toFixed(1)}` : '--'}<small>°C</small></dd></div>
        <div><dt>Residual</dt><dd>{lastRes === undefined ? '--' : `${lastRes >= 0 ? '+' : ''}${lastRes.toFixed(1)}`}<small>°C</small></dd></div>
      </dl>
      <div className="legend">
        <span style={{ color }}>measured</span>
        <span className="muted">twin (dashed) and band</span>
        {range && <span className="focus-tag">showing incident window</span>}
      </div>
      <div className="chart-main">
        <Chart
          data={nodeSeries(data, node.id)}
          lines={[
            { label: 'hi', color: '#33507c', width: 1 },
            { label: 'lo', color: '#33507c', width: 1 },
            { label: 'twin', color: '#b9c8de', dash: [5, 4] },
            { label: 'measured', color, width: 1.8 },
          ]}
          band={[1, 2]}
          bandColor="rgba(120,160,220,0.14)"
          markers={markers}
          range={range}
        />
      </div>
      <div className="legend"><span className="muted">residual, with ±2σ</span></div>
      <div className="chart-res">
        <Chart
          data={res}
          lines={[
            { label: '+2s', color: '#4a5d80', width: 1, dash: [2, 3] },
            { label: '-2s', color: '#4a5d80', width: 1, dash: [2, 3] },
            { label: 'residual', color: '#ffc53d' },
          ]}
          markers={markers}
          range={range}
        />
      </div>
    </div>
  );
}

function PowerView({ model, data }: { model: Model; data: Data }) {
  const focus = useStore((s) => s.focus);
  return (
    <div className="power-grid">
      {model.load_groups.map((g) => {
        const channel = `power.${g.id}`;
        const cols = data.series.get(channel)?.columns() ?? [[], [], []];
        const last = data.series.get(channel)?.latest();
        const focused = focus?.channel === channel;
        return (
          <div key={g.id} className={`power-cell ${focused ? 'focused' : ''}`}>
            <div className="power-head">
              <b>{g.id}</b>
              <span style={{ color: subsystemColor('power') }}>{last ? last[1].toFixed(2) : '--'} W</span>
              <span className="muted">commanded {last && !Number.isNaN(last[2]) ? last[2].toFixed(2) : '--'} W</span>
            </div>
            <div className="power-chart">
              <Chart
                data={[cols[0], cols[2].map((v) => (Number.isNaN(v) ? (null as unknown as number) : v)), cols[1]]}
                lines={[
                  { label: 'commanded', color: '#b9c8de', dash: [5, 4] },
                  { label: 'measured', color: '#ffb43a' },
                ]}
                markers={markersFor(data, channel)}
                range={focused ? [focus.t_from_us / 1e6, focus.t_to_us / 1e6] : null}
              />
            </div>
          </div>
        );
      })}
    </div>
  );
}

export function TelemetryPanel({ model }: { model: Model }) {
  const data = useTelemetry(500);
  const tab = useStore((s) => s.tab);
  const setTab = useStore((s) => s.setTab);
  return (
    <Panel
      title="Telemetry"
      className="area-telemetry"
      aside={<Tabs value={tab} options={[['node', 'Temperature'], ['power', 'Power']]} onChange={setTab} />}
    >
      {tab === 'node' ? <NodeView model={model} data={data} /> : <PowerView model={model} data={data} />}
    </Panel>
  );
}
