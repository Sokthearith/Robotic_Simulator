/** P5-T8: the step test's units and its result in plain words (ui/tuning/units.ts, metrics.ts). */
import { describe, expect, it } from 'vitest';
import type { JointJson, StepMetricsJson } from '../../src/api/messages';
import { metricLines, stepSummary } from '../../src/ui/tuning/metrics';
import {
  fallbackUnits,
  jointUnits,
  parseDelta,
  seriesScale,
  STEP_LIMIT_SI,
  stepLimit,
} from '../../src/ui/tuning/units';

function joint(over: Partial<JointJson> = {}): JointJson {
  return {
    name: 'shoulder',
    type: 'revolute',
    parent: 'base',
    child: 'upper',
    origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
    axis: [0, 0, 1],
    limits: { lower: -1, upper: 1, velocity: 1, acceleration: 1 },
    label: 'Shoulder',
    display_unit: null,
    hardware: null,
    ...over,
  } as JointJson;
}

const DEG = jointUnits(joint());
const MM = jointUnits(joint({ name: 'z', type: 'prismatic', label: 'Lift' }));

describe('the step size: display units → SI', () => {
  it('degrees for a revolute joint, mm for a prismatic one', () => {
    expect(DEG).toMatchObject({ symbol: '°', word: 'degrees', linear: false });
    expect(MM).toMatchObject({ symbol: 'mm', word: 'mm', linear: true });
    const d = parseDelta('2', DEG);
    expect(d.ok && d.si).toBeCloseTo((2 * Math.PI) / 180, 12);
    const m = parseDelta('-1.5', MM);
    expect(m.ok && m.si).toBeCloseTo(-0.0015, 12);
  });

  it("a joint's own display unit (rad, m)", () => {
    const rad = jointUnits(joint({ display_unit: 'rad' }));
    const r = parseDelta('0.05', rad);
    expect(r.ok && r.si).toBeCloseTo(0.05, 12);
    expect(stepLimit(rad)).toBe(0.0873);
  });

  it('at most 5° or 5 mm, like hw.jog; a typed 5° stays inside the backend limit', () => {
    expect(stepLimit(DEG)).toBe(5);
    expect(stepLimit(MM)).toBe(5);
    const five = parseDelta('-5', DEG);
    expect(five.ok).toBe(true);
    if (five.ok) expect(Math.abs(five.si)).toBeLessThanOrEqual(STEP_LIMIT_SI.angular);
    const big = parseDelta('5.1', DEG);
    expect(big.ok).toBe(false);
    if (!big.ok) expect(big.error).toMatch(/at most 5°/);
    expect(parseDelta('6', MM).ok).toBe(false);
  });

  it('empty, zero and words are refused in plain words', () => {
    for (const text of ['', '0', 'abc', 'Infinity']) {
      const r = parseDelta(text, DEG);
      expect(r.ok).toBe(false);
    }
  });

  it('series in display units', () => {
    expect(seriesScale('rad', DEG)).toEqual({ scale: 180 / Math.PI, unit: '°' });
    expect(seriesScale('m/s', MM)).toEqual({ scale: 1000, unit: 'mm/s' });
    expect(seriesScale('A', DEG)).toEqual({ scale: 1, unit: 'A' });
    expect(seriesScale('1', DEG)).toEqual({ scale: 1, unit: '' });
    expect(seriesScale('rad', fallbackUnits('q9'))).toEqual({ scale: 1, unit: 'rad' });
  });
});

const RAD5 = (5 * Math.PI) / 180;

function metrics(over: Partial<StepMetricsJson> = {}): StepMetricsJson {
  return {
    initial: 0,
    target: RAD5,
    rise_time: 0.042,
    overshoot: 12,
    peak_time: 0.08,
    settling_time: 0.31,
    steady_state_error: 0.0001,
    band: 0.02,
    ...over,
  };
}

describe('metric wording', () => {
  it('overshoot with how far past the target it went, in display units', () => {
    const lines = metricLines(metrics(), null, DEG);
    expect(lines.find((l) => l.key === 'overshoot')).toEqual({
      key: 'overshoot',
      value: 12,
      text: 'Overshoot 12 % (the joint went 0.6° past the target)',
    });
    expect(lines.map((l) => l.text)).toEqual([
      'Overshoot 12 % (the joint went 0.6° past the target)',
      'Rise time 0.042 s (from 10 % to 90 % of the step)',
      'Peak at 0.08 s',
      'Settling time 0.31 s (then it stayed within 2 % of the step around the target)',
      'Steady-state error 0.01° (how far from the target it ended up)',
    ]);
  });

  it("absent times: didn't settle, didn't rise; no overshoot; no peak line", () => {
    const lines = metricLines(
      metrics({ overshoot: 0, rise_time: undefined, peak_time: undefined, settling_time: undefined }),
      null,
      DEG,
    );
    expect(lines.map((l) => [l.key, l.value])).toEqual([
      ['overshoot', 0],
      ['rise', null],
      ['settling', null],
      ['steady', expect.any(Number)],
    ]);
    expect(lines[0]!.text).toBe("No overshoot (the joint didn't go past the target)");
    expect(lines[1]!.text).toBe("Rise time: it didn't reach 90 % of the step");
    expect(lines[2]!.text).toMatch(/^Settling time: didn't settle/);
  });

  it('null is read as absent too', () => {
    const m = metrics({ settling_time: null as unknown as undefined });
    expect(metricLines(m, null, DEG).find((l) => l.key === 'settling')!.value).toBeNull();
  });

  it('millimetres, a zero steady-state error, and the tracking error', () => {
    const m = metrics({ initial: 0.1, target: 0.105, overshoot: 4, steady_state_error: -0.000001 });
    const lines = metricLines(m, { rms: 0.0002, max_abs: 0.001, mean_abs: 0.0001, samples: 100 }, MM);
    expect(lines[0]!.text).toBe('Overshoot 4 % (the joint went 0.2mm past the target)');
    expect(lines.find((l) => l.key === 'steady')!.text).toBe('Steady-state error 0mm (it ended on the target)');
    expect(lines.at(-1)!.text).toBe('Tracking error 0.2mm on average (RMS), 1mm at worst');
    expect(stepSummary(m, MM)).toBe('Lift: a step from 100mm to 105mm');
  });
});
