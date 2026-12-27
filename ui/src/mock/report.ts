import type { IncidentDetail, Report } from '../types';

export interface MockAlarm {
  t_us: number;
  channel: string;
  text: string;
  level: string;
}

const HYPOTHESES: Record<string, [string, string, string]> = {
  parasitic_load: ['Parasitic load on 5 V rail', 'power and heat rise together', ''],
  heatsink_degraded: ['Degraded heatsink contact', 'thermal residual grows with no power change', 'does not explain a power rise'],
  probe_drift: ['Temperature probe drift', 'slow one-channel trend', 'neighbours do not move'],
  sensor_stuck: ['Stuck temperature sensor', 'reading is flat-lined', ''],
  regulator_efficiency_drop: ['Regulator efficiency drop', 'regulator runs hot', 'rail power matches command'],
  battery_resistance_rise: ['Battery internal resistance rise', 'battery runs hot under load', ''],
};

export function buildReport(
  id: string,
  fault: string,
  target: string,
  alarms: MockAlarm[],
  modeTo: string,
  truth: string,
): IncidentDetail {
  const t0 = alarms[0].t_us;
  const tEnd = alarms[alarms.length - 1].t_us;
  const top = HYPOTHESES[fault] ? fault : 'UNKNOWN';
  const others = Object.keys(HYPOTHESES).filter((f) => f !== top).slice(0, 2);
  const ranked = [top, ...others, 'UNKNOWN'].filter((f, i, a) => a.indexOf(f) === i);
  const probs = [0.71, 0.17, 0.07, 0.05];
  const seen = new Set<string>();
  const power = alarms.find((a) => a.channel.startsWith('power.'));
  const report: Report = {
    incident_id: id,
    title: `${power ? 'POWER' : 'THERMAL'} ANOMALY on ${(power ?? alarms[0]).channel}`,
    severity: modeTo === 'NOMINAL' ? 'MEDIUM' : 'HIGH',
    t0_us: t0,
    mode: { from: 'NOMINAL', to: modeTo },
    measured: alarms
      .filter((a) => !seen.has(a.channel) && seen.add(a.channel))
      .map((a, i) => ({
        text: a.text,
        channel: a.channel,
        first_to_fire: i === 0,
        link: { channel: a.channel, t_from_us: Math.max(0, t0 - 120e6), t_to_us: tEnd + 60e6 },
      })),
    timeline: alarms.map((a) => ({ t_us: a.t_us, text: a.text, level: a.level })),
    correlation: ['No commanded load change in the window.'],
    hypotheses: ranked.map((f, i) => ({
      fault: f,
      name: f === 'UNKNOWN' ? 'UNKNOWN' : HYPOTHESES[f][0],
      prob: probs[i] ?? 0.02,
      evidence_for: f === 'UNKNOWN' || !HYPOTHESES[f][1] ? [] : [HYPOTHESES[f][1]],
      evidence_against: f === 'UNKNOWN' || !HYPOTHESES[f][2] ? [] : [HYPOTHESES[f][2]],
    })),
    ground_truth: { text: truth || `${fault}(${target})`, labels: [fault] },
    status: 'INVESTIGATION REQUIRED — Root cause: NOT CONFIRMED',
  };
  const md = [
    `# ZVEZDA INCIDENT REPORT #${id}`,
    `**${report.title} — Severity: ${report.severity}**`,
    '',
    '## MEASURED (facts; each links to a graph)',
    ...report.measured.map((m) => `- ${m.text}`),
    '',
    '## HYPOTHESES',
    ...report.hypotheses.map((h, i) => `${i + 1}. ${h.name} — ${h.prob.toFixed(2)}`),
    '',
    '## STATUS',
    `**${report.status}**`,
  ].join('\n');
  return { report, markdown: md };
}
