import type { Model } from '../types';

type N = [string, string, string, number, [number, number, number], [number, number, number], number];
// id, name, subsystem, heat capacity J/K, pos, size, limit (values from config/thermal/spacecraft.yaml)
const NODES: N[] = [
  ['structure', 'Structure / main deck', 'structure', 1200, [0, 0, -0.08], [0.27, 0.27, 0.012], 70],
  ['battery', 'Battery pack', 'power', 220, [0.06, -0.06, -0.05], [0.08, 0.06, 0.04], 45],
  ['regulator', 'DC/DC regulator', 'power', 14, [-0.07, -0.07, -0.065], [0.03, 0.03, 0.008], 100],
  ['mcu', 'OBC microcontroller', 'avionics', 25, [-0.05, 0.05, 0], [0.07, 0.07, 0.006], 85],
  ['fpga', 'FPGA avionics board', 'avionics', 40, [0, 0, 0.04], [0.1, 0.1, 0.008], 85],
  ['radio', 'Radio', 'comms', 35, [0.07, 0.07, 0], [0.06, 0.04, 0.012], 70],
  ['payload', 'Payload', 'payload', 120, [0, -0.07, 0.09], [0.1, 0.08, 0.06], 60],
  ['radiator', 'Radiator (+Y)', 'thermal', 180, [0, 0.155, 0], [0.28, 0.006, 0.28], 70],
  ['panel_pz', 'Solar panel +Z (sun)', 'power', 270, [0, 0, 0.155], [0.3, 0.3, 0.008], 100],
  ['panel_nz', 'Panel -Z', 'structure', 250, [0, 0, -0.155], [0.3, 0.3, 0.008], 100],
  ['panel_px', 'Panel +X', 'structure', 250, [0.155, 0, 0], [0.008, 0.3, 0.3], 100],
  ['panel_nx', 'Panel -X', 'structure', 250, [-0.155, 0, 0], [0.008, 0.3, 0.3], 100],
];

export const CAPACITY: Record<string, number> = Object.fromEntries(NODES.map((n) => [n[0], n[3]]));

export const G_LINKS: [string, string, number][] = [
  ['battery', 'structure', 0.6], ['regulator', 'structure', 0.12], ['regulator', 'battery', 0.03],
  ['mcu', 'structure', 0.25], ['fpga', 'structure', 0.3], ['fpga', 'mcu', 0.05], ['radio', 'structure', 0.25],
  ['payload', 'structure', 0.3], ['radiator', 'structure', 0.8], ['panel_pz', 'structure', 0.6],
  ['panel_nz', 'structure', 0.4], ['panel_px', 'structure', 0.4], ['panel_nx', 'structure', 0.4],
];

/** Share of each load group's watts per node. */
export const GROUP_HEAT: Record<string, Record<string, number>> = {
  bus_5v: { fpga: 0.6, radio: 0.4 },
  bus_3v3: { mcu: 0.7, fpga: 0.3 },
  heater_1: { battery: 1 },
  payload: { payload: 1 },
};

export const MOCK_MODEL: Model = {
  nodes: NODES.map(([id, name, subsystem, , pos, size, limit_c]) => ({ id, name, subsystem, pos, size, limit_c })),
  links: [
    ...G_LINKS.map(([a, b]) => ({ a, b })),
    { a: 'panel_pz', b: 'fpga', kind: 'radiative' },
    { a: 'panel_pz', b: 'payload', kind: 'radiative' },
  ],
  load_groups: [
    { id: 'bus_5v', nodes: ['fpga', 'radio'], nominal_w: 2.0 },
    { id: 'bus_3v3', nodes: ['mcu', 'fpga'], nominal_w: 0.8 },
    { id: 'heater_1', nodes: ['battery'], nominal_w: 0.0 },
    { id: 'payload', nodes: ['payload'], nominal_w: 1.5 },
  ],
};
