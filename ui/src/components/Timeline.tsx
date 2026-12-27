import { useState } from 'react';
import { fmtT, SEVERITY } from '../lib/theme';
import { useTelemetry } from '../lib/hooks';
import { shortSource, useStore } from '../store/store';
import { Panel, Tabs } from './Panel';

const WINDOW_S = 900;

export function TimelinePanel() {
  const d = useTelemetry(500);
  const jumpTo = useStore((s) => s.jumpTo);
  const [filter, setFilter] = useState<'all' | 'alarms'>('all');
  const now = d.tUs / 1e6;
  const start = Math.max(0, now - WINDOW_S);
  const span = Math.max(60, now - start);
  const events = d.events.filter((e) => filter === 'all' || (e.severity !== 'INFO' && e.severity !== 'LOW'));
  const open = (channel: string, tUs: number) => {
    if (/^(thermal|power)\./.test(channel)) jumpTo({ channel, t_from_us: tUs - 120e6, t_to_us: tUs + 60e6 });
  };
  return (
    <Panel
      title="Event timeline"
      className="area-timeline"
      aside={<Tabs value={filter} options={[['all', 'All'], ['alarms', 'Alarms only']]} onChange={setFilter} />}
    >
      <div className="strip" aria-hidden="true">
        {events.filter((e) => e.t_us / 1e6 >= start).map((e) => (
          <i key={e.id} style={{ left: `${((e.t_us / 1e6 - start) / span) * 100}%`, background: SEVERITY[e.severity] }} />
        ))}
      </div>
      <div className="strip-axis muted"><span>T+{fmtT(start * 1e6)}</span><span>T+{fmtT((start + span) * 1e6)}</span></div>
      <ul className="events">
        {events.length === 0 && <li className="muted">No events. Inject a fault or run a scenario to see detections here.</li>}
        {events.slice(-100).reverse().map((e) => (
          <li key={e.id}>
            <button onClick={() => open(e.channel, e.t_us)} style={{ borderLeftColor: SEVERITY[e.severity] }}>
              <span className="muted">{fmtT(e.t_us)}</span>
              <span className="lvl">{e.level}</span>
              <span className="code" style={{ color: SEVERITY[e.severity] }}>{e.code}</span>
              <span className="msg" title={e.message}>
                {typeof e.data.source_id === 'string' && <b>[{shortSource(e.data.source_id)}] </b>}
                {e.message}
              </span>
            </button>
          </li>
        ))}
      </ul>
    </Panel>
  );
}
