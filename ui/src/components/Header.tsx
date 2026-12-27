import { fmtT, MODE_COLOR } from '../lib/theme';
import { useTelemetry } from '../lib/hooks';
import { useStore } from '../store/store';

export function Header({ mock }: { mock: boolean }) {
  const d = useTelemetry(250);
  const linkUp = useStore((s) => s.linkUp);
  const color = d.mode ? MODE_COLOR[d.mode] : '#7f92b0';
  return (
    <header className="topbar">
      <svg className="star" viewBox="0 0 24 24" aria-hidden="true">
        <path d="M12 1l2.6 8H23l-6.8 5 2.6 8-6.8-5-6.8 5 2.6-8L1 9h8.4z" />
      </svg>
      <h1>ZVEZDA // MISSION CONTROL</h1>
      <div className="topbar-right">
        {mock && <span className="badge-mock">MOCK DATA</span>}
        <span className="stat">Mode <b className="badge-mode" style={{ color, borderColor: color }}>{d.mode ?? 'unknown'}</b></span>
        <span className="stat">Sim time <b>T+{fmtT(d.tUs)}</b></span>
        <span className="stat">
          Link <b style={{ color: linkUp ? '#46d89b' : '#ff4d5e' }}>{linkUp ? (mock ? 'local sim' : 'up') : 'down'}</b>
        </span>
      </div>
    </header>
  );
}
