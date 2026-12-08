/** P5-T8: system identification in plain words (ui/tuning/fit.ts). */
import { describe, expect, it } from 'vitest';
import { MODEL_CHOICES, modelLabel, modelSeriesIndex, paramLines, R2_WARN, r2Words } from '../../src/ui/tuning/fit';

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
