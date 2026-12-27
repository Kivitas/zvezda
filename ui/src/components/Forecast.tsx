import { subsystemColor } from '../lib/theme';
import { usePoll } from '../lib/hooks';
import { useStore } from '../store/store';
import type { DataSource, Model } from '../types';
import { Panel } from './Panel';

const HORIZON_S = 900;
const LO = -30;
const HI = 110;
const pct = (v: number) => `${Math.min(100, Math.max(0, ((v - LO) / (HI - LO)) * 100))}%`;

export function ForecastPanel({ source, model }: { source: DataSource; model: Model }) {
  const { value, error } = usePoll(() => source.forecast(HORIZON_S), 5000, [source]);
  const selected = useStore((s) => s.selected);
  const select = useStore((s) => s.select);
  return (
    <Panel title="Thermal forecast" className="area-forecast" aside={<span className="muted">15 min ahead, 90 % band</span>}>
      {error && <p className="error">Forecast unavailable: {error}</p>}
      {!value && !error && <p className="muted">Waiting for the first forecast.</p>}
      {value && (
        <ul className="forecast">
          {model.nodes.map((n) => {
            const f = value[n.id];
            if (!f) return null;
            const margin = n.limit_c - f.hi;
            const state = margin < 0 ? 'bad' : margin < 10 ? 'warn' : '';
            return (
              <li key={n.id}>
                <button className={selected === n.id ? 'on' : ''} onClick={() => select(n.id)}
                  title={`${f.lo.toFixed(1)} to ${f.hi.toFixed(1)} °C, limit ${n.limit_c} °C`}>
                  <span className="fc-name">{n.id}</span>
                  <span className="fc-track">
                    <i className="fc-band" style={{ left: pct(f.lo), width: `calc(${pct(f.hi)} - ${pct(f.lo)})`, background: subsystemColor(n.subsystem) }} />
                    <i className="fc-mean" style={{ left: pct(f.mean) }} />
                    <i className="fc-limit" style={{ left: pct(n.limit_c) }} />
                  </span>
                  <span className={`fc-val ${state}`}>{f.mean.toFixed(1)}</span>
                </button>
              </li>
            );
          })}
        </ul>
      )}
      {value && <p className="muted fc-key">Bar is the band, white tick the mean, red tick the limit.</p>}
    </Panel>
  );
}
