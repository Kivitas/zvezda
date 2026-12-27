import type { Model } from '../types';
import { SEVERITY, subsystemColor } from '../lib/theme';
import { useTelemetry } from '../lib/hooks';
import { baseChannel, secondaryKeys, useStore, type Telemetry as Data } from '../store/store';
import { Chart, type Marker } from './Chart';
import { Panel, Tabs } from './Panel';

const markersFor = (d: Data, channel: string): Marker[] =>
  d.events
    .filter((e) => baseChannel(e.channel) === channel && /^(ANOM_|PLAUS_|FDIR_)/.test(e.code))
    .map((e) => ({ t: e.t_us / 1e6, color: SEVERITY[e.severity] }));

const SECONDARY = ['#e8f27a', '#7ee0c8', '#ff9ad5'];

/** Join column sets ([t, ...values]) on the union of their 1 s buckets; missing = null. */
function join(sets: number[][][]): number[][] {
  const xs = Array.from(new Set(sets.flatMap((s) => s[0]))).sort((a, b) => a - b);
  const cols = sets.flatMap((set) => {
    const at = new Map(set[0].map((t, i) => [t, i]));
    return set.slice(1).map((c) => xs.map((t) => (at.has(t) ? c[at.get(t)!] : null) as number));
  });
  return [xs, ...cols];
}

/** Twin (hi, lo, mean), primary measurement, then one column per secondary source. */
function nodeSeries(d: Data, node: string, extra: string[]): number[][] {
  const [t, mean, lo, hi] = d.series.get(`twin.${node}`)?.columns() ?? [[], [], [], []];
  const cols = (key: string) => d.series.get(key)?.columns() ?? [[], []];
  return join([[t, hi, lo, mean], cols(`thermal.${node}`), ...extra.map(cols)]);
}

/** Primary residual with its 2 sigma envelope, then one column per secondary residual. */
function residualSeries(d: Data, node: string, extra: string[]): number[][] {
  const [t, value, sigma] = d.series.get(`residual.thermal.${node}`)?.columns() ?? [[], [], []];
  return join([
    [t, sigma.map((s) => 2 * s), sigma.map((s) => -2 * s), value],
    ...extra.map((key) => d.series.get(key)!.columns().slice(0, 2)),
  ]);
}

function NodeView({ model, data }: { model: Model; data: Data }) {
  const selected = useStore((s) => s.selected);
  const select = useStore((s) => s.select);
  const focus = useStore((s) => s.focus);
  const node = model.nodes.find((n) => n.id === selected) ?? model.nodes[0];
  const color = subsystemColor(node.subsystem);
  const meas = data.series.get(`thermal.${node.id}`)?.latest()?.[1];
  const twin = data.series.get(`twin.${node.id}`)?.latest();
  const extra = secondaryKeys(data.series, `thermal.${node.id}`);
  const resExtra = secondaryKeys(data.series, `residual.thermal.${node.id}`);
  const lastRes = data.series.get(`residual.thermal.${node.id}`)?.latest()?.[1];
  const sourceName = (key: string) => key.split('@')[1];
  // the same source has the same colour in both charts
  const sources = [...new Set([...extra, ...resExtra].map(sourceName))];
  const extraLine = (key: string) => ({
    label: sourceName(key),
    color: SECONDARY[sources.indexOf(sourceName(key)) % SECONDARY.length],
    dash: [3, 3],
    width: 1.2,
    spanGaps: true, // backup sensors sample slower than the probe
  });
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
        <span style={{ color }}>{extra.length ? 'probe' : 'measured'}</span>
        {sources.map((s, i) => <span key={s} style={{ color: SECONDARY[i % SECONDARY.length] }}>{s} (dashed)</span>)}
        <span className="muted">twin (dashed) and band</span>
        {range && <span className="focus-tag">showing incident window</span>}
      </div>
      <div className="chart-main">
        <Chart
          data={nodeSeries(data, node.id, extra)}
          lines={[
            { label: 'hi', color: '#33507c', width: 1 },
            { label: 'lo', color: '#33507c', width: 1 },
            { label: 'twin', color: '#b9c8de', dash: [5, 4] },
            { label: 'measured', color, width: 1.8 },
            ...extra.map(extraLine),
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
          data={residualSeries(data, node.id, resExtra)}
          lines={[
            { label: '+2s', color: '#4a5d80', width: 1, dash: [2, 3] },
            { label: '-2s', color: '#4a5d80', width: 1, dash: [2, 3] },
            { label: 'residual', color: '#ffc53d' },
            ...resExtra.map(extraLine),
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
