/** P5-T8: system identification in plain words (ui/tuning/fit.ts). */
import { describe, expect, it } from 'vitest';
import type { JointJson } from '../../src/api/messages';
import {
  MODEL_CHOICES,
  modelLabel,
  modelSeriesIndex,
  paramDisplay,
  paramLines,
  R2_WARN,
  r2Words,
} from '../../src/ui/tuning/fit';
import { jointUnits } from '../../src/ui/tuning/units';

describe('paramLines', () => {
  it('each parameter with its unit, the usual names in words', () => {
    expect(
      paramLines({
        params: { K: 12.345678, tau: 0.05, theta: 0.0021 },
        units: { K: 'rad/s per 1', tau: 's', theta: 's' },
      }).map((p) => p.text),
    ).toEqual(['K (gain) = 12.35 rad/s per 1', 'τ (time constant) = 0.05 s', 'θ (dead time) = 0.0021 s']);
  });

  it('an unknown name or a missing unit is shown as sent', () => {
    expect(paramLines({ params: { zeta: 0.7 }, units: {} })).toEqual([{ name: 'zeta', text: 'zeta = 0.7' }]);
  });
});

describe('r2Words', () => {
  it('a good fit: no warning', () => {
    expect(r2Words(0.973)).toEqual({
      text: 'R² = 0.973: the model explains 97 % of how the joint moved.',
      warning: null,
    });
    expect(r2Words(R2_WARN).warning).toBeNull();
  });

  it('a low R² gets a plain warning', () => {
    const w = r2Words(0.42);
    expect(w.text).toBe('R² = 0.42: the model explains 42 % of how the joint moved.');
    expect(w.warning).toMatch(/^Poor fit: this model doesn't match the recording well/);
  });

  it('a negative R² reads 0 % and warns', () => {
    const w = r2Words(-0.3);
    expect(w.text).toBe('R² = -0.3: the model explains 0 % of how the joint moved.');
    expect(w.warning).not.toBeNull();
    expect(r2Words(Number.NaN).warning).not.toBeNull();
  });
});

describe('models', () => {
  it('both API models, the position model first', () => {
    expect(MODEL_CHOICES.map((m) => m.value)).toEqual(['dc_motor', 'fopdt']);
    expect(modelLabel('fopdt')).toBe('Speed model (first order + dead time)');
  });
});

describe('modelSeriesIndex', () => {
  it("the series named model, wherever it is", () => {
    expect(modelSeriesIndex([{ name: 'model' }, { name: 'pos' }])).toBe(0);
    expect(modelSeriesIndex([{ name: 'vel' }, { name: 'vel_model' }, { name: 'out' }])).toBe(1);
  });
  it('else the last of several (the data first, then the model)', () => {
    expect(modelSeriesIndex([{ name: 'pos' }, { name: 'fit' }])).toBe(1);
  });
  it('none when there is only data', () => {
    expect(modelSeriesIndex([{ name: 'pos' }])).toBe(-1);
    expect(modelSeriesIndex([])).toBe(-1);
  });
});

describe('fit parameters in the display unit, as the chart (P5-H2)', () => {
  const joint = (over: Partial<JointJson> = {}): JointJson =>
    ({
      name: 'j',
      type: 'revolute',
      parent: 'a',
      child: 'b',
      origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
      axis: [0, 0, 1],
      limits: { lower: -1, upper: 1, velocity: 1, acceleration: 1 },
      label: 'J',
      display_unit: null,
      hardware: null,
      ...over,
    }) as JointJson;
  const DEG = jointUnits(joint());
  const MM = jointUnits(joint({ type: 'prismatic' }));

  it('rad → °, m → mm, with the rest of the unit kept', () => {
    expect(paramDisplay(1, 'rad/s per 1', DEG).unit).toBe('°/s per 1');
    expect(paramDisplay(1, 'rad/s per 1', DEG).value).toBeCloseTo(180 / Math.PI, 9);
    expect(paramDisplay(0.01, 'm/s per 1', MM)).toEqual({ value: 10, unit: 'mm/s per 1' });
    expect(paramDisplay(2, 'rad', DEG).unit).toBe('°');
  });

  it('other units unchanged (time, current, a different base, no joint units)', () => {
    expect(paramDisplay(0.05, 's', DEG)).toEqual({ value: 0.05, unit: 's' });
    expect(paramDisplay(3, 'A', DEG)).toEqual({ value: 3, unit: 'A' });
    expect(paramDisplay(3, 'radius', DEG)).toEqual({ value: 3, unit: 'radius' });
    expect(paramDisplay(3, 'm/s per 1', DEG)).toEqual({ value: 3, unit: 'm/s per 1' }); // not this joint's base
    expect(paramDisplay(3, 'rad/s per 1')).toEqual({ value: 3, unit: 'rad/s per 1' });
  });

  it('a ratio is converted on both sides: never °/s per rad/s (P5-H4)', () => {
    expect(paramDisplay(2, 'rad/s per rad/s', DEG)).toEqual({ value: 2, unit: '°/s per °/s' });
    expect(paramDisplay(2, 'm/s per m/s', MM)).toEqual({ value: 2, unit: 'mm/s per mm/s' });
    const k = paramDisplay(1, 'rad/s per A', DEG);
    expect(k.unit).toBe('°/s per A');
    expect(k.value).toBeCloseTo(180 / Math.PI, 9);
    const inverse = paramDisplay(1, '1 per rad', DEG); // only the bottom in the joint's unit
    expect(inverse.unit).toBe('1 per °');
    expect(inverse.value).toBeCloseTo(Math.PI / 180, 12);
  });

  it('paramLines uses them', () => {
    const lines = paramLines({ params: { K: 1, tau: 0.05 }, units: { K: 'rad/s per 1', tau: 's' } }, DEG);
    expect(lines.map((l) => l.text)).toEqual(['K (gain) = 57.3 °/s per 1', 'τ (time constant) = 0.05 s']);
  });
});
