import { useTelemetry } from '../lib/hooks';
import { Panel } from './Panel';

const KIND_COLOR: Record<string, string> = { SIM: '#7f92b0', HW: '#46d89b', FPGA: '#4fd6ff', GROUND: '#b794ff' };

export function HilPanel() {
  const d = useTelemetry(1000);
  const sources = [...d.sources.values()].sort((a, b) => a.id.localeCompare(b.id));
  const channels = sources
    .flatMap((s) => s.channels.map((c) => ({ c, kind: s.kind })))
    .sort((a, b) => a.c.localeCompare(b.c));
  return (
    <Panel title="Hardware in the loop" className="area-hil">
      <div className="channels">
        {channels.map((x) => (
          <span key={x.c} style={{ borderColor: KIND_COLOR[x.kind] }} title={`${x.c} from ${x.kind}`}>
            {x.c} <b style={{ color: KIND_COLOR[x.kind] }}>{x.kind}</b>
          </span>
        ))}
      </div>
      <table className="hil">
        <thead>
          <tr><th>Source</th><th>Kind</th><th>Sync</th><th>Seq gaps</th><th>Replayed</th></tr>
        </thead>
        <tbody>
          {sources.map((s) => (
            <tr key={s.id}>
              <td>{s.id}</td>
              <td style={{ color: KIND_COLOR[s.kind] }}>{s.kind}</td>
              <td>±{s.syncUs} µs</td>
              <td className={s.gaps ? 'warn' : ''}>{s.gaps}</td>
              <td className={s.replayed ? 'warn' : ''}>{s.replayed ? 'yes' : 'no'}</td>
            </tr>
          ))}
          {sources.length === 0 && <tr><td colSpan={5} className="muted">No telemetry received yet.</td></tr>}
        </tbody>
      </table>
    </Panel>
  );
}
