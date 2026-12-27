import { Fragment } from 'react';
import { fmtT, MODE_COLOR } from '../lib/theme';
import { useTelemetry } from '../lib/hooks';
import type { Mode } from '../types';

const MODES: Mode[] = ['BOOT', 'NOMINAL', 'DEGRADED', 'SAFE', 'SURVIVAL'];

export function armedCommand(lines: { tc_id: number; stage: string; detail: string; t_us: number }[]) {
  const last = new Map<number, (typeof lines)[number]>();
  for (const l of lines) last.set(l.tc_id, l);
  return [...last.values()].reverse().find((l) => l.stage === 'ARMED');
}

export function ModeStrip() {
  const d = useTelemetry(300);
  const armed = armedCommand(d.tcLines);
  const history = d.transitions.slice(-3).reverse();
  return (
    <section className="modestrip panel" aria-label="Mode and fault protection">
      <ol className="states">
        {MODES.map((m, i) => (
          <Fragment key={m}>
            {i > 0 && <li className="edge" aria-hidden="true" />}
            <li
              className={m === d.mode ? 'state active' : 'state'}
              aria-current={m === d.mode}
              style={{ '--c': MODE_COLOR[m] } as React.CSSProperties}
            >
              {m}
            </li>
          </Fragment>
        ))}
      </ol>
      <ul className="history" aria-label="Recent mode changes">
        {history.length === 0 && <li className="muted">No mode changes seen yet</li>}
        {history.map((t) => (
          <li key={`${t.t_us}-${t.to}`}>
            <span className="muted">{fmtT(t.t_us)}</span> {t.from} to <b style={{ color: MODE_COLOR[t.to] }}>{t.to}</b>
            <span className="muted"> {t.reason}</span>
          </li>
        ))}
      </ul>
      <div className="fdir-state">
        <div>
          Arm state{' '}
          {armed ? <b className="armed">ARMED: {armed.detail}</b> : <b className="muted">safe</b>}
        </div>
        <div className="isolations">
          Isolated{' '}
          {d.isolated.length === 0
            ? <b className="muted">none</b>
            : d.isolated.map((c) => <b key={c} className="chip">{c}</b>)}
        </div>
      </div>
    </section>
  );
}
