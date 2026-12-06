import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import type { RobotModelJson } from '../../src/api/messages';
import { PATH_PERIOD, PATH_TYPES, availablePaths, pathTarget, pickAndPlace, smoothstep } from '../../src/app/paths';
import { V4_ROBOTS, golden, zup } from './golden';

function fixture(name: string): RobotModelJson {
  return JSON.parse(readFileSync(new URL(`../fixtures/robots/${name}.json`, import.meta.url), 'utf-8')) as RobotModelJson;
}

describe('paths', () => {
  it('smoothstep is clamped to [0, 1]', () => {
    expect(smoothstep(-1)).toBe(0);
    expect(smoothstep(0.5)).toBe(0.5);
    expect(smoothstep(2)).toBe(1);
  });

  it('pick and place is continuous across its six phases', () => {
    const f = (t: number) => pickAndPlace(t, [-0.3, -0.3], [0.3, -0.3], 0.26, 0.05);
    for (let k = 1; k < 6; k++) {
      const t = k / 0.8;
      const a = f(t - 1e-9);
      const b = f(t + 1e-9);
      expect(Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2])).toBeLessThan(1e-6);
    }
  });

  it('offers only the paths a robot file defines', () => {
    expect(availablePaths(fixture('scara').display.paths)).toEqual(['lissajous', 'circle', 'box']);
    expect(availablePaths(fixture('planar_3dof').display.paths)).toEqual(['circle']);
    const arm = fixture('two_link_arm').display.paths;
    expect(availablePaths(arm)).toEqual([]);
    expect(pathTarget(arm, 'circle', 0)).toBeNull();
  });

  it.each(V4_ROBOTS.flatMap((r) => PATH_TYPES.map((p) => [r, p] as const)))(
    '%s %s from the robot file matches the v4 targets (Z-up)',
    (robot, path) => {
      const paths = fixture(robot).display.paths;
      const steps = golden.robots[robot].ik[path]!;
      steps.forEach((step, i) => {
        const t = pathTarget(paths, path, (PATH_PERIOD[path] * i) / steps.length)!;
        zup(step.target).forEach((v, k) => expect(t[k]).toBeCloseTo(v, 12));
      });
    },
  );
});
