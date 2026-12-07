/** Smoke test of the normal UI: loads offline-capable assets, moves the robots over WS /ws. */
import { expect, test } from '@playwright/test';

test('app loads, solves IK and switches robots and modes', async ({ page }) => {
  const errors: string[] = [];
  const external: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  page.on('request', (req) => {
    const host = new URL(req.url()).hostname;
    if (!['localhost', '127.0.0.1'].includes(host)) external.push(req.url());
  });

  await page.goto('/?robot=scara');
  // IK result arrives: the error readout and the reach status are filled in.
  await expect(page.locator('#hud-reach')).toHaveText('Reachable');
  await expect(page.locator('#hud-coll')).toContainText('Clear');
  await expect(page.locator('#joint-telemetry-grid > div')).toHaveCount(4);
  await page.screenshot({ path: 'test-results/scara-dark.png' });

  await page.selectOption('#select-robot-type', 'articulated');
  await expect(page.locator('#joint-telemetry-grid > div')).toHaveCount(6);
  await expect(page.locator('#hud-reach')).toHaveText('Reachable');

  // Phase 1.5 acceptance: a robot added as a file only, with no code change.
  await page.selectOption('#select-robot-type', 'planar_3dof');
  await expect(page.locator('#joint-telemetry-grid > div')).toHaveCount(3);
  await expect(page.locator('#hud-reach')).toHaveText('Reachable');
  await expect(page.locator('#btn-path-circle')).toBeVisible();
  await expect(page.locator('#btn-path-box')).toBeHidden();

  await page.selectOption('#select-robot-type', 'articulated');
  await page.click('#btn-mode-fk');
  await expect(page.locator('#panel-fk')).toBeVisible();
  await expect(page.locator('#btn-mode-fk')).toHaveAttribute('aria-pressed', 'true');
  // Loading a robot is async and rebuilds the FK sliders at its home pose when it
  // finishes. Wait for articulated's 6 sliders (planar_3dof has 3) so the move
  // below isn't undone by a load that ends after it.
  await expect(page.locator('#joint-sliders-container input[type=range]')).toHaveCount(6);
  await page.locator('#slider-q2').fill('60');
  await expect(page.locator('#val-q2')).toHaveText('+60.0°');
  await expect(page.locator('#hud-reach')).toHaveText('FK (manual)');

  await page.click('#btn-theme-toggle');
  await expect(page.locator('html')).toHaveClass(/light/);
  await page.waitForTimeout(400); // let the 200 ms theme transition finish
  await page.screenshot({ path: 'test-results/articulated-light.png' });

  expect(errors).toEqual([]);
  expect(external, 'no CDN or other external requests').toEqual([]);
});
