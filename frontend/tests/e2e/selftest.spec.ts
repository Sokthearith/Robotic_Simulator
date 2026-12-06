/**
 * Phase 1.5 acceptance: the browser self-test, now on the generic builder and
 * the backend's generic FK and IK over WS /ws, gives v4's results for the v4
 * robots (legacy/v4/robot_visualizer_4_selftest.json): the same parts, sweep
 * contacts and path counts, and IK errors no larger than v4's. Every other
 * robot file is tested too, with no code naming it.
 */
import { readFileSync } from 'node:fs';
import { expect, test } from '@playwright/test';
import type { SelfTestReport } from '../../src/selftest/selftest';

const v4: SelfTestReport = JSON.parse(
  readFileSync(new URL('../../../legacy/v4/robot_visualizer_4_selftest.json', import.meta.url), 'utf-8'),
);

test('self-test matches the v4 report', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));

  await page.goto('/?selftest=1');
  await expect(page).toHaveTitle('SELFTEST DONE', { timeout: 240_000 });
  const report = (await page.evaluate(() => window.__selftestReport)) as SelfTestReport;
  expect(errors).toEqual([]);

  for (const robot of ['articulated', 'scara'] as const) {
    const got = report.robots[robot]!;
    const ref = v4.robots[robot]!;
    await test.step(robot, () => {
      expect(got.parts, 'collision parts').toBe(ref.parts);
      expect(got.fk_samples).toBe(ref.fk_samples);
      expect(got.fk_max_dev_mm, 'drawn TCP vs backend FK (mm)').toBeLessThan(0.001);
      expect(got.home_hits, 'contacts at home').toEqual(ref.home_hits);
      expect(got.sweep_poses).toBe(ref.sweep_poses);
      const counts = (r: typeof got) =>
        Object.fromEntries(Object.entries(r.sweep_hits).map(([k, v]) => [k, v.count]));
      expect(counts(got), 'interference sweep: colliding pairs and counts').toEqual(counts(ref));
      for (const path of Object.keys(ref.paths)) {
        const g = got.paths[path]!;
        const r = ref.paths[path]!;
        expect(g.samples, `${path} samples`).toBe(r.samples);
        // Plan Step 4: the generic IK is at least as accurate as v4's.
        expect(g.max_err_mm, `${path} max IK error (mm)`).toBeLessThanOrEqual(r.max_err_mm);
        expect(g.clamped, `${path} clamped`).toBe(r.clamped);
        expect(g.interference, `${path} interference`).toBe(r.interference);
      }
    });
  }

  for (const [robot, got] of Object.entries(report.robots)) {
    if (robot in v4.robots) continue;
    await test.step(robot, () => {
      expect(got.parts, 'collision parts').toBeGreaterThan(0);
      expect(got.fk_max_dev_mm, 'drawn TCP vs backend FK (mm)').toBeLessThan(0.001);
      expect(got.home_hits, 'contacts at home').toEqual([]);
      for (const [path, p] of Object.entries(got.paths)) {
        expect(p.samples).toBe(180);
        expect(p.max_err_mm, `${path} max IK error (mm)`).toBeLessThan(0.1);
        expect(p.clamped, `${path} clamped`).toBe(0);
      }
    });
  }
  expect(Object.keys(report.robots), 'every robot file is tested').toEqual(
    expect.arrayContaining(['articulated', 'scara', 'two_link_arm', 'planar_3dof']),
  );
});
