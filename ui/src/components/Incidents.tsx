import { useEffect, useRef, useState } from 'react';
import { fmtT, SEVERITY } from '../lib/theme';
import { usePoll, useTelemetry } from '../lib/hooks';
import { useStore } from '../store/store';
import type { DataSource, IncidentDetail, Link } from '../types';
import { Panel, Tabs } from './Panel';

export function IncidentsPanel({ source }: { source: DataSource }) {
  const rev = useTelemetry(1000).incidentRev;
  const { value, error } = usePoll(() => source.incidents(), 5000, [source, rev]);
  const [open, setOpen] = useState<string | null>(null);
  return (
    <Panel title="Incident reports" className="area-incidents">
      {error && <p className="error">Incident list unavailable: {error}</p>}
      <ul className="incidents">
        {value?.length === 0 && <li className="muted">No incidents. A report is written when detections cluster.</li>}
        {value?.map((i) => (
          <li key={i.incident_id}>
            <button onClick={() => setOpen(i.incident_id)} style={{ borderLeftColor: SEVERITY[i.severity] }}>
              <b>{i.incident_id}</b>
              <span style={{ color: SEVERITY[i.severity] }}>{i.severity}</span>
              <span className="muted">T+{fmtT(i.t_us)}</span>
              <span className="title">{i.title}</span>
            </button>
          </li>
        ))}
      </ul>
      {open && <Modal source={source} id={open} rev={rev} onClose={() => setOpen(null)} />}
    </Panel>
  );
}

function Modal({ source, id, rev, onClose }: { source: DataSource; id: string; rev: number; onClose(): void }) {
  const [detail, setDetail] = useState<IncidentDetail | null>(null);
  const [error, setError] = useState('');
  const [tab, setTab] = useState<'report' | 'markdown'>('report');
  const [reveal, setReveal] = useState(false);
  const jumpTo = useStore((s) => s.jumpTo);
  const ref = useRef<HTMLDialogElement>(null);

  useEffect(() => ref.current?.showModal(), []);
  useEffect(() => {
    let live = true;
    source.incident(id).then(
      (d) => live && setDetail(d),
      (e: Error) => live && setError(e.message),
    );
    return () => {
      live = false;
    };
  }, [source, id, rev]);

  const jump = (link: Link) => {
    jumpTo(link);
    onClose();
  };
  const r = detail?.report;
  // the raw markdown must not leak the hidden answer
  const markdown = reveal ? detail?.markdown : detail?.markdown.replace(/\n## GROUND TRUTH[\s\S]*?(?=\n## |$)/, '');

  return (
    <dialog ref={ref} className="report" onClose={onClose} aria-label={`Incident ${id}`}>
      <header>
        <div>
          <h3>Incident {id}</h3>
          {r && <p>{r.title} <b>{r.severity}</b>{r.mode && <span className="muted"> mode {r.mode.from} to {r.mode.to}</span>}</p>}
        </div>
        <Tabs value={tab} options={[['report', 'Report'], ['markdown', 'Markdown']]} onChange={setTab} />
        <button className="btn" onClick={onClose}>Close</button>
      </header>
      {error && <p className="error">Report unavailable: {error}</p>}
      {!r && !error && <p className="muted">Loading report.</p>}
      {r && tab === 'markdown' && <pre>{markdown}</pre>}
      {r && tab === 'report' && (
        <div className="report-body">
          <h4>Measured</h4>
          <ul>
            {r.measured.map((m, i) => (
              <li key={i}>
                {m.text} {m.first_to_fire && <em>first to fire</em>}{' '}
                {m.link && <button className="linkbtn" onClick={() => jump(m.link!)}>Show {m.link.channel}</button>}
              </li>
            ))}
          </ul>
          <h4>Timeline</h4>
          <ul>
            {r.timeline.map((e, i) => (
              <li key={i}><span className="muted">T+{fmtT(e.t_us)}</span> {e.text} {e.level && <span className="muted">{e.level}</span>}</li>
            ))}
          </ul>
          <h4>Correlation <span className="muted">seen together, not proof</span></h4>
          <ul>{r.correlation.map((c) => <li key={c}>{c}</li>)}</ul>
          <h4>Hypotheses</h4>
          <ol className="hyps">
            {r.hypotheses.map((h) => (
              <li key={h.fault}>
                <div className="hyp-head">
                  <b>{h.name}</b>
                  <span className="bar"><i style={{ width: `${h.prob * 100}%` }} /></span>
                  <span>{h.prob.toFixed(2)}</span>
                </div>
                <div className="muted">For: {h.evidence_for.join('; ') || 'nothing'}</div>
                <div className="muted">Against: {h.evidence_against.join('; ') || 'nothing'}</div>
              </li>
            ))}
          </ol>
          <h4>Ground truth</h4>
          {!r.ground_truth ? <p className="muted">Not available for this incident.</p>
            : reveal ? <p className="truth">{r.ground_truth.text}</p>
            : <button className="btn" onClick={() => setReveal(true)}>Reveal</button>}
          <h4>Status</h4>
          <p className="verdict">{r.status}</p>
        </div>
      )}
    </dialog>
  );
}
