/** P5-T7: the dock's pure helpers: chart data in display units, value text, the value axis. */
import { describe, expect, it } from 'vitest';
import { chartData, formatValue, yRange } from '../../src/ui/graphs/dock';
import { emptySeries } from '../../src/ui/graphs/ring';

const DEG = { scale: 180 / Math.PI, unit: { pos: '°', vel: '°/s' } };
const MM = { scale: 1000, unit: { pos: 'mm', vel: 'mm/s' } };

describe('chartData', () => {
  it('display units for positions, as sent for cur and out; NaN becomes a gap', () => {
    const s = emptySeries();
    s.t.push(1, 2);
    s.pos.push(Math.PI / 2, Number.NaN);
    s.target.push(Math.PI, Math.PI);
    s.cur.push(0.5, 0.75);
    expect(chartData(s, ['target', 'pos', 'cur'], DEG.scale)).toEqual([
      [1, 2],
      [180, 180],
      [90, null],
      [0.5, 0.75],
    ]);
  });
});

describe('formatValue', () => {
  it('positions as the rest of the UI writes them (fmtJoint)', () => {
    expect(formatValue('pos', Math.PI / 4, DEG)).toBe('+45.0°');
    expect(formatValue('target', -Math.PI / 4, DEG)).toBe('-45.0°');
    expect(formatValue('pos', 0.15, MM)).toBe('150.0mm');
  });
  it('error with two decimals, velocity, current and output', () => {
    expect(formatValue('err', (0.25 * Math.PI) / 180, DEG)).toBe('+0.25°');
    expect(formatValue('vel', -0.01, MM)).toBe('-10.0mm/s');
    expect(formatValue('cur', 1.234, DEG)).toBe('1.23 A');
    expect(formatValue('out', 0.5, DEG)).toBe('+0.500');
  });
  it('a missing value is a dash', () => {
    expect(formatValue('pos', Number.NaN, DEG)).toBe('—');
  });
});

describe('yRange', () => {
  it('a flat line gets ± the minimum, not a huge range', () => {
    expect(yRange(0, 0, 1)).toEqual([-1, 1]);
    expect(yRange(5, 5, 0.1)).toEqual([4.9, 5.1]);
  });
  it('real data gets 10 % room', () => {
    expect(yRange(0, 10, 1)).toEqual([-0.5, 10.5]);
  });
  it('no data', () => {
    expect(yRange(null, null, 1)).toEqual([-1, 1]);
  });
});
