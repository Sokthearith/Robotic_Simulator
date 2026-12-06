import { describe, expect, it } from 'vitest';
import { ROBOT_TYPES } from '../../src/api/messages';
import { PATH_TYPES, pathTarget, pickAndPlace, smoothstep } from '../../src/app/paths';
import { golden } from './golden';

describe('paths', () => {
  it('smoothstep is clamped to [0, 1]', () => {
    expect(smoothstep(-1)).toBe(0);
    expect(smoothstep(0.5)).toBe(0.5);
    expect(smoothstep(2)).toBe(1);
  });

  it('pick and place is continuous across its six phases', () => {
    const f = (t: number) => pickAndPlace(t, [-0.3, 0.3], [0.3, 0.3], 0.26, 0.05);
    for (let k = 1; k < 6; k++) {
      const t = k / 0.8;
      const a = f(t - 1e-9);
      const b = f(t + 1e-9);
      expect(Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z)).toBeLessThan(1e-6);
    }
  });

  it.each(ROBOT_TYPES.flatMap((r) => PATH_TYPES.map((p) => [r, p] as const)))(
    '%s %s matches the targets in the v4 golden file (Python port)',
    (robot, path) => {
      const steps = golden.robots[robot].ik[path]!;
      const span = path === 'box' ? 7.5 : 2 * Math.PI;
      steps.forEach((step, i) => {
        const t = pathTarget(robot, path, (span * i) / steps.length);
        expect(t.x).toBeCloseTo(step.target[0], 12);
        expect(t.y).toBeCloseTo(step.target[1], 12);
        expect(t.z).toBeCloseTo(step.target[2], 12);
      });
    },
  );
});
