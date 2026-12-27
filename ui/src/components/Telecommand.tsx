import { useState } from 'react';
import { fmtT } from '../lib/theme';
import { useTelemetry } from '../lib/hooks';
import type { DataSource, Model, TcStage } from '../types';
import { armedCommand } from './ModeStrip';
import { Panel } from './Panel';

const STAGE_COLOR: Record<TcStage, string> = {
  ACCEPTED: '#4fd6ff', STARTED: '#4fd6ff', COMPLETED: '#46d89b', ARMED: '#ffc53d',
  REJECTED: '#ff4d5e', FAILED: '#ff4d5e', EXPIRED: '#ff8a3d',
};
const COMMANDS = ['SET_LOAD', 'HEATER_ENABLE', 'MODE_RECOVER', 'FAULT_CLEAR'];

export function TelecommandPanel({ source, model }: { source: DataSource; model: Model }) {
  const d = useTelemetry(400);
  const [command, setCommand] = useState('HEATER_ENABLE');
  const [group, setGroup] = useState('bus_5v');
  const [power, setPower] = useState('2.0');
  const [on, setOn] = useState(true);
  const [fault, setFault] = useState('parasitic_load');
  const [error, setError] = useState('');
  const armed = armedCommand(d.tcLines);

  const args: Record<string, unknown> =
    command === 'SET_LOAD' ? { group, power_w: Number(power) }
    : command === 'HEATER_ENABLE' ? { on }
    : command === 'FAULT_CLEAR' ? { fault }
    : {};
  // mirrors TcService.is_hazardous; the server has the final word
  const nominal = model.load_groups.find((g) => g.id === group)?.nominal_w ?? 0;
  const hazardous =
    (command === 'HEATER_ENABLE' && on) || (command === 'SET_LOAD' && Number(power) > nominal * 1.5);
  const armedHere = armed?.detail === command;

  const send = (step: 'arm' | 'execute') => {
    setError('');
    const withId = step === 'execute' && armedHere ? { ...args, tc_id: armed.tc_id } : args;
    source.tc({ command, args: withId, step }).catch((e: Error) => setError(e.message));
  };
  const secondsLeft = armed ? Math.max(0, 10 - (d.tUs - armed.t_us) / 1e6) : 0;

  return (
    <Panel title="Telecommand" className="area-tc"
      aside={<span className={hazardous ? 'hazard' : 'muted'}>{hazardous ? 'Hazardous: two steps' : 'Single step'}</span>}>
      <div className="tc-form">
        <select aria-label="Command" value={command} onChange={(e) => setCommand(e.target.value)}>
          {COMMANDS.map((c) => <option key={c}>{c}</option>)}
        </select>
        {command === 'SET_LOAD' && (
          <>
            <select aria-label="Load group" value={group} onChange={(e) => setGroup(e.target.value)}>
              {model.load_groups.map((g) => <option key={g.id}>{g.id}</option>)}
            </select>
            <input aria-label="Power in watts" type="number" step="0.1" min="0" value={power} onChange={(e) => setPower(e.target.value)} />
          </>
        )}
        {command === 'HEATER_ENABLE' && (
          <select aria-label="Heater state" value={on ? 'on' : 'off'} onChange={(e) => setOn(e.target.value === 'on')}>
            <option value="on">on</option>
            <option value="off">off</option>
          </select>
        )}
        {command === 'FAULT_CLEAR' && <input aria-label="Fault name" value={fault} onChange={(e) => setFault(e.target.value)} />}
      </div>
      <div className="tc-buttons">
        {hazardous && <button className="btn warnbtn" onClick={() => send('arm')}>1. Arm</button>}
        <button className="btn" disabled={hazardous && !armedHere} onClick={() => send('execute')}>
          {hazardous ? '2. Execute' : 'Send command'}
        </button>
        {armedHere && <span className="armed">expires in {secondsLeft.toFixed(0)} s</span>}
      </div>
      {error && <p className="error">Command not sent: {error}</p>}
      <ul className="tc-log">
        {d.tcLines.length === 0 && <li className="muted">Verification reports appear here.</li>}
        {d.tcLines.slice(-12).reverse().map((l, i) => (
          <li key={`${l.tc_id}-${l.stage}-${i}`}>
            <span className="muted">{fmtT(l.t_us)}</span>
            <span>#{l.tc_id}</span>
            <b style={{ color: STAGE_COLOR[l.stage] }}>{l.stage}</b>
            <span className="msg muted" title={l.detail}>{l.detail}</span>
          </li>
        ))}
      </ul>
    </Panel>
  );
}
