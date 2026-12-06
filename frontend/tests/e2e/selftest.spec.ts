/**
 * Phase 1.5 Step 1 acceptance: the browser self-test gives the same results
 * as the v4 prototype (legacy/v4/robot_visualizer_4_selftest.json).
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
        expect(g.max_err_mm, `${path} max IK error (mm)`).toBe(r.max_err_mm);
        expect(g.clamped, `${path} clamped`).toBe(r.clamped);
        expect(g.interference, `${path} interference`).toBe(r.interference);
      }
    });
  }
});
