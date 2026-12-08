/** P7-T10: the last move's analysis as charts and figures in degrees and mm (ui/sim/charts/data.ts). */
import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import type { MotionAnalysisJson, RobotModelJson } from '../../src/api/messages';
import { movingJoints } from '../../src/robots/description';
import { chartGroups, displayOf, figures, lineStyle } from '../../src/ui/sim/charts/data';

const scara = JSON.parse(readFileSync(new URL('../fixtures/robots/scara.json', import.meta.url), 'utf-8')) as RobotModelJson;
const joints = movingJoints(scara);
const t = [0, 0.5, 1];

const analysis: MotionAnalysisJson = {
  duration: 1,
  path_length: 0.2345,
  peak_tool_speed: 0.4,
  peak_joint_speeds: [Math.PI / 2, 0, 0.05, 0],
  series: [
    // Out of order on purpose: the charts follow joint_order.
    { name: 'z_stroke', unit: 'm', t, y: [0, 0.05, 0.1] },
    { name: 'base_yaw', unit: 'rad', t, y: [0, Math.PI / 4, Math.PI / 2] },
    { name: 'base_yaw speed', unit: 'rad/s', t, y: [0, Math.PI / 2, 0] },
    { name: 'tool speed', unit: 'm/s', t, y: [0, 0.4, 0] },
    { name: 'something else', unit: 'V', t, y: [1, 1, 1] },
  ],
};

describe('chart groups', () => {
  it('splits positions, joint speeds and tool speed, in joint order, in display units', () => {
    const [pos, speeds, tool] = chartGroups(analysis, joints);
    expect(pos!.title).toBe('Joint positions');
    expect(pos!.lines.map((l) => l.style.label)).toEqual(['Q1 (Base Yaw) (°)', 'Q3 (Z Stroke Quill) (mm)']);
    expect(pos!.lines[0]!.y[2]).toBeCloseTo(90, 9);
    expect(pos!.lines[1]!.y[2]).toBeCloseTo(100, 9);
    expect(pos!.unit).toBe(''); // degrees and mm mixed: each legend entry names its unit
    expect(speeds!.lines.map((l) => l.style.label)).toEqual(['Q1 (Base Yaw) (°/s)']);
    expect(speeds!.unit).toBe('°/s');
    expect(tool!.lines[0]!.y[1]).toBeCloseTo(400, 9);
    expect(tool!.unit).toBe('mm/s');
  });

  it('every line differs in colour and dash', () => {
    const styles = [0, 1, 2, 3, 4, 5].map((i) => lineStyle(i, ''));
    expect(new Set(styles.map((s) => s.color)).size).toBe(6);
    expect(new Set(styles.map((s) => s.dash.join(','))).size).toBe(6);
  });

  it('leaves unknown units alone', () => {
    expect(displayOf('V')).toEqual({ unit: 'V', scale: 1 });
  });
});

describe('figures', () => {
  it('duration, path length, peak speeds', () => {
    expect(figures(analysis, joints)).toEqual([
      ['Duration', '1.00 s'],
      ['Path length', '234.5 mm'],
      ['Peak tool speed', '400.0 mm/s'],
      ['Peak speed, Q1 (Base Yaw)', '90.0 °/s'],
      ['Peak speed, Q2 (Elbow Yaw)', '0.0 °/s'],
      ['Peak speed, Q3 (Z Stroke Quill)', '50.0 mm/s'],
      ['Peak speed, Q4 (Tool Roll)', '0.0 °/s'],
    ]);
  });
});
