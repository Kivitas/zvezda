import { describe, expect, it } from 'vitest';
import {
  binToHex,
  clampViewRange,
  computeUtilizationPct,
  formatSignalValue,
  formatTime,
  hexToBin,
  jumpToMarkerRange,
  panRange,
  parseVcd,
  signalColor,
  utilizationColor,
  valueAtTime,
  zoomRange,
} from './VcdViewer';

describe('VcdViewer range helpers (zoom/pan)', () => {
  it('clamps view range within [tMin, tMax] and enforces minSpan', () => {
    expect(clampViewRange(-50, 150, 0, 1000, 10)).toEqual([0, 200]);
    expect(clampViewRange(850, 1100, 0, 1000, 10)).toEqual([750, 1000]);
    expect(clampViewRange(100, 102, 0, 1000, 10)).toEqual([100, 110]);
    expect(clampViewRange(-100, 1500, 0, 1000, 10)).toEqual([0, 1000]);
  });

  it('zooms around an anchor ratio keeping the anchor timestamp fixed', () => {
    // Anchor at 25% of [0, 1000] = 250. Halving span to 500 puts start at 250 - 500*0.25 = 125.
    expect(zoomRange(0, 1000, 0, 1000, 0.5, 0.25, 1)).toEqual([125, 625]);
    // Zooming out beyond full bounds clamps to [0, 1000]
    expect(zoomRange(200, 600, 0, 1000, 4, 0.5, 1)).toEqual([0, 1000]);
  });

  it('pans while preserving span and clamping at edges', () => {
    expect(panRange(200, 500, 0, 1000, 100)).toEqual([300, 600]);
    expect(panRange(200, 500, 0, 1000, -500)).toEqual([0, 300]);
    expect(panRange(600, 900, 0, 1000, 500)).toEqual([700, 1000]);
  });

  it('jumps and centers around an SEU marker', () => {
    const [s, e] = jumpToMarkerRange(420, 0, 1000);
    expect(s).toBeLessThanOrEqual(420);
    expect(e).toBeGreaterThanOrEqual(420);
    expect(e - s).toBeCloseTo(150, 5);
    expect((s + e) / 2).toBeCloseTo(420, 5);
  });
});

describe('VcdViewer hex/bin conversion and value formatting', () => {
  it('converts binary strings to uppercase hex with IEEE 1364 padding', () => {
    expect(binToHex('10101111')).toBe('AF');
    expect(binToHex('101')).toBe('5');
    expect(binToHex('00001010')).toBe('0A');
    expect(binToHex('xxxx')).toBe('X');
    expect(binToHex('zzzz')).toBe('Z');
    expect(binToHex('10xz')).toBe('?');
    expect(binToHex('')).toBe('0');
  });

  it('converts hex strings to binary with optional width', () => {
    expect(hexToBin('0xAF')).toBe('10101111');
    expect(hexToBin('5', 8)).toBe('00000101');
    expect(hexToBin('FF', 4)).toBe('1111');
    expect(hexToBin('X', 4)).toBe('xxxx');
  });

  it('looks up values at timestamps via binary search', () => {
    const events = [
      { t: 10, value: '0' },
      { t: 25, value: '1' },
      { t: 60, value: '0' },
    ];
    expect(valueAtTime(events, 0)).toBe('x');
    expect(valueAtTime(events, 10)).toBe('0');
    expect(valueAtTime(events, 24)).toBe('0');
    expect(valueAtTime(events, 25)).toBe('1');
    expect(valueAtTime(events, 59)).toBe('1');
    expect(valueAtTime(events, 100)).toBe('0');
    expect(valueAtTime([], 10)).toBe('x');
  });

  it('formats scalar, vector, >32-bit, and real signal values', () => {
    expect(formatSignalValue('1', 1)).toBe('1');
    expect(formatSignalValue('0', 1)).toBe('0');
    expect(formatSignalValue('00101010', 8, 'hex')).toBe('0x2A');
    expect(formatSignalValue('00101010', 8, 'bin')).toBe('0b00101010');
    expect(formatSignalValue('00101010', 8, 'dec')).toBe('42');
    // 48-bit timestamp vector (>32 bits)
    expect(formatSignalValue('000000010000000000000000000000000000000000000001', 48, 'dec')).toBe(
      '1099511627777',
    );
    expect(formatSignalValue('r3.14', 32)).toBe('3.14');
  });

  it('formats timestamps with and without VCD timescale', () => {
    expect(formatTime(0, '1ns')).toBe('0 ns');
    expect(formatTime(450, '1ns')).toBe('450 ns');
    expect(formatTime(1500, '1ns')).toBe('1.50 µs');
    expect(formatTime(50, '10ns')).toBe('500 ns');
    expect(formatTime(250)).toBe('250');
  });
});

describe('parseVcd client-side parser', () => {
  const SAMPLE_VCD = `
$date
  Mon Dec 28 2026
$end
$version
  Icarus Verilog
$end
$timescale
  1ns
$end
$scope module top $end
$var wire 1 ! clk $end
$var reg 1 " fault_inject $end
$var wire 1 # mismatch $end
$var wire 8 $ tmr_voted [7:0] $end
$var wire 1 % heater_gate $end
$upscope $end
$enddefinitions $end
#0
$dumpvars
0!
0"
0#
b1010 $
1%
$end
#10
1!
#20
0!
1"
1#
b1010 $
#30
1!
0"
0#
b11111111 $
0%
`;

  it('parses header, signals, timescale, MSB-extended vectors, and SEU markers', () => {
    const data = parseVcd(SAMPLE_VCD, 'sample.vcd');
    expect(data.available).toBe(true);
    expect(data.source).toBe('sample.vcd');
    expect(data.timescale).toBe('1ns');
    expect(data.tMin).toBe(0);
    expect(data.tMax).toBe(30);
    expect(data.signals).toHaveLength(5);

    const voted = data.signals.find((s) => s.name === 'tmr_voted')!;
    expect(voted.width).toBe(8);
    expect(voted.scope).toBe('top');
    expect(valueAtTime(voted.events, 0)).toBe('00001010');
    expect(formatSignalValue(valueAtTime(voted.events, 0), voted.width, 'hex')).toBe('0x0A');
    expect(formatSignalValue(valueAtTime(voted.events, 30), voted.width, 'hex')).toBe('0xFF');

    const heater = data.signals.find((s) => s.name === 'heater_gate')!;
    expect(valueAtTime(heater.events, 15)).toBe('1');
    expect(valueAtTime(heater.events, 30)).toBe('0');

    expect(data.seuMarkers).toEqual([
      { t: 20, label: 'fault_inject=1', signal: 'fault_inject' },
      { t: 20, label: 'mismatch=1', signal: 'mismatch' },
    ]);
  });

  it('returns available: false for empty or definition-less VCDs', () => {
    expect(parseVcd('').available).toBe(false);
    expect(parseVcd('$timescale 1ns $end $enddefinitions $end').available).toBe(false);
  });
});

describe('Signal colors and iCE40UP5K utilization helpers', () => {
  it('assigns consistent subsystem colors to FPGA signals', () => {
    expect(signalColor('fault_inject')).toBe('#ff4d5e');
    expect(signalColor('seu_pulse')).toBe('#ff4d5e');
    expect(signalColor('mismatch')).toBe('#ffc53d');
    expect(signalColor('tmr_voted', 8)).toBe('#4fd6ff');
    expect(signalColor('heater_gate')).toBe('#46d89b');
  });

  it('computes utilization percentages and ADR-0005 threshold colors', () => {
    expect(computeUtilizationPct(2640, 5280)).toBe(50);
    expect(computeUtilizationPct(10, 0)).toBe(0);
    expect(utilizationColor(40, 70)).toBe('#46d89b');
    expect(utilizationColor(60, 70)).toBe('#ffc53d');
    expect(utilizationColor(70, 70)).toBe('#ff4d5e');
  });
});
