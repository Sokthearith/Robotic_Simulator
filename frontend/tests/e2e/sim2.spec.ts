/**
 * Phase 7, area C (docs/PLAN-phase-7.md): Simulation 2.0's tools in the main app.
 *
 * 1. Always runs (no Phase 7 backend needed): the Program / Jog / Charts tabs
 *    by keyboard; the view toolbar (orthographic, Iso / Front / Right / Top,
 *    Fit and `F`, PNG export); dragging the IK target's gizmo sends `ik.solve`
 *    at most 30 times a second and moves the target; the collision list; axe
 *    in both themes.
 * 2. Programs (needs P7-T3): build a program from three poses, edit, reorder
 *    and delete, save the JSON, reload the page, load it back, play it to the
 *    end, see the charts and download the CSV.
 * 3. Jog and workspace (needs P7-T4): jog the tool +X in the world frame and
 *    show the workspace cloud.
 *
 * Until area A's backend lands, the backend answers `NOT_AVAILABLE` (and the
 * REST routes 501): tests 2 and 3 see that on screen and skip, saying so.
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';
import { readFile } from 'node:fs/promises';

const ROBOT = 'two_link_arm'; // planar, two joints, IK target at z = 0.15

type Frame = { type: string; [key: string]: unknown };

/** Every WebSocket frame the page sends (parsed). */
function sentFrames(page: Page): Frame[] {
  const sent: Frame[] = [];
  page.on('websocket', (ws) => {
    ws.on('framesent', (f) => {
      try {
        sent.push(JSON.parse(String(f.payload)) as Frame);
      } catch {
        // not JSON
      }
    });
  });
  return sent;
}

async function axe(page: Page, include: string[]): Promise<void> {
  let builder = new AxeBuilder({ page });
  for (const sel of include) builder = builder.include(sel);
  const result = await builder.analyze();
  await page.bringToFront();
  expect(result.violations.map((v) => `${v.id}: ${v.nodes.map((n) => n.target.join(' ')).join(', ')}`)).toEqual([]);
}

async function open(page: Page): Promise<void> {
  await page.goto(`/?robot=${ROBOT}`);
  await expect(page.locator('#hud-reach')).toHaveText('Reachable');
  // Phase 8 S2: the tools are a collapsible section of the Simulate panel, closed at first; it stays
  // open once opened (remembered), so a reload finds it open.
  const tools = page.locator('#sim-sec-tools');
  if ((await tools.getAttribute('open')) === null) await tools.locator('summary').click();
  await expect(page.locator('#sim-tools')).toBeVisible();
}

/** Move the IK target with its sliders (metres) and wait for the robot to get there. */
async function moveTarget(page: Page, x: number, y: number): Promise<void> {
  await page.locator('#slider-target-x').fill(String(x));
  await page.locator('#slider-target-y').fill(String(y));
  await expect(page.locator('#hud-reach')).toHaveText('Reachable');
  await page.waitForTimeout(1500); // the state stream moves at the joints' velocity limits
}

test('Simulation 2.0: tabs, view toolbar, PNG, drag the target, collision list, axe', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  const sent = sentFrames(page);
  await open(page);

  // The tabs: WAI-ARIA, arrow keys.
  const tabs = page.getByRole('tablist', { name: 'Simulation tools' });
  await expect(tabs.getByRole('tab')).toHaveText(['Program', 'Jog', 'Charts']);
  await page.locator('#sim-tab-program').focus();
  await page.keyboard.press('ArrowRight');
  await expect(page.locator('#sim-tab-jog')).toHaveAttribute('aria-selected', 'true');
  await expect(page.locator('#sim-jog')).toBeVisible();
  await page.keyboard.press('ArrowRight');
  await expect(page.locator('#sim-tab-charts')).toBeFocused();
  await expect(page.locator('#charts-empty')).toBeVisible();
  await page.keyboard.press('ArrowRight');
  await expect(page.locator('#sim-program')).toBeVisible();
  // two_link_arm's IK only places the tip: the turn buttons say why they are off.
  await page.click('#sim-tab-jog');
  await expect(page.locator('[data-jog="rx+"]')).toBeDisabled();
  await expect(page.locator('#jog-turn-note')).toBeVisible();
  await page.click('#sim-tab-program');

  // View toolbar.
  const bar = page.getByRole('toolbar', { name: 'View' });
  await expect(bar).toBeVisible();
  await page.click('#view-ortho');
  await expect(page.locator('#view-ortho')).toHaveAttribute('aria-pressed', 'true');
  expect(await page.evaluate(() => window.__simView!.projection())).toBe('orthographic');
  for (const v of ['front', 'right', 'iso', 'top']) await page.click(`#view-${v}`);
  await page.click('#view-fit');
  await page.locator('body').press('f');
  await page.click('#view-ortho');
  expect(await page.evaluate(() => window.__simView!.projection())).toBe('perspective');
  await page.click('#view-ortho');

  // PNG.
  const [download] = await Promise.all([page.waitForEvent('download'), page.click('#view-png')]);
  expect(download.suggestedFilename()).toMatch(new RegExp(`^robot-${ROBOT}-\\d{8}-\\d{6}\\.png$`));
  const png = await readFile((await download.path())!);
  expect([...png.subarray(0, 4)]).toEqual([0x89, 0x50, 0x4e, 0x47]);
  expect(png.length).toBeGreaterThan(5000);

  // Drag the IK target in the top view (orthographic): screen right is +X.
  await page.click('#view-top');
  await expect(page.locator('#view-drag')).toHaveAttribute('aria-pressed', 'true');
  const x0 = await page.locator('#slider-target-x').inputValue();
  const at = await page.evaluate(() => window.__simView!.targetOnPage());
  const before = sent.filter((f) => f.type === 'ik.solve').length;
  await page.mouse.move(at.x, at.y);
  await page.mouse.down();
  const t0 = Date.now();
  for (let i = 1; i <= 60; i++) {
    await page.mouse.move(at.x + i * 1.5, at.y);
    await page.waitForTimeout(8);
  }
  await page.mouse.up();
  const seconds = (Date.now() - t0) / 1000;
  await expect(page.locator('#slider-target-x')).not.toHaveValue(x0);
  expect(Number(await page.locator('#slider-target-x').inputValue())).toBeGreaterThan(Number(x0));
  await page.waitForTimeout(300);
  const solves = sent.filter((f) => f.type === 'ik.solve').length - before;
  expect(solves).toBeGreaterThan(0);
  expect(solves, `${solves} ik.solve in ${seconds.toFixed(2)} s`).toBeLessThanOrEqual(Math.ceil(seconds * 30) + 2);
  // The gizmo can be put away.
  await page.click('#view-drag');
  await expect(page.locator('#view-drag')).toHaveAttribute('aria-pressed', 'false');
  await page.click('#view-drag');

  // Collision list (home pose: nothing touches).
  await page.click('#coll-list-toggle');
  await expect(page.locator('#coll-list')).toBeVisible();
  await expect(page.locator('#coll-list li')).toHaveText(['Nothing touches.']);

  // axe in both themes: the tools, the toolbar and the HUD list.
  const parts = ['#sim-tools', '#view-toolbar', '#collision-hud'];
  await axe(page, parts);
  await page.click('#sim-tab-jog');
  await axe(page, parts);
  await page.click('#btn-theme-toggle');
  await expect(page.locator('html')).toHaveClass(/light/);
  await page.waitForTimeout(300);
  await axe(page, parts);
  await page.click('#sim-tab-program');
  await axe(page, parts);

  expect(errors).toEqual([]);
});

test('Simulation 2.0: build, save, reload, load and play a program; see the charts and the CSV', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  await open(page);
  const status = page.locator('#prog-status');
  await expect(status).toHaveText('No waypoints yet.');
  await expect(page.locator('#prog-play')).toBeDisabled();

  // Three poses (the target sliders move the robot), then one more to delete.
  await moveTarget(page, 0.3, 0.2);
  await page.click('#prog-add');
  await moveTarget(page, 0.15, 0.35);
  await page.click('#prog-add');
  await moveTarget(page, -0.2, 0.3);
  await page.click('#prog-add');
  await page.click('#prog-add');
  await expect(page.locator('#prog-list > li')).toHaveCount(4);
  await page.getByRole('button', { name: 'Delete P4' }).click();
  await expect(page.locator('#prog-list > li')).toHaveCount(3);
  await expect(status).toHaveText('3 waypoints. Ready to play.');

  // Edit waypoint 2: a linear, quintic move at 80 % with a 0.5 s dwell.
  await page.locator('#prog-wp-1-move').selectOption('linear');
  await page.locator('#prog-wp-1-profile').selectOption('quintic');
  await page.locator('#prog-wp-1-speed').fill('80');
  await page.locator('#prog-wp-1-speed').press('Enter');
  await page.locator('#prog-wp-1-dwell').fill('0.5');
  await page.locator('#prog-wp-1-dwell').press('Tab');
  // Reorder by keyboard: P3 up and back down; the focus follows the waypoint.
  await page.getByRole('button', { name: 'Move P3 up' }).click();
  await expect(page.locator('#prog-list > li .sim-wp-title')).toHaveText(['1. P1', '2. P3', '3. P2']);
  await page.getByRole('button', { name: 'Move P3 down' }).click();
  await expect(page.locator('#prog-list > li .sim-wp-title')).toHaveText(['1. P1', '2. P2', '3. P3']);

  // Save.
  const [download] = await Promise.all([page.waitForEvent('download'), page.click('#prog-save')]);
  expect(download.suggestedFilename()).toBe(`program-${ROBOT}.json`);
  const file = (await download.path())!;
  const saved = JSON.parse(await readFile(file, 'utf-8')) as {
    schema: string;
    robot: string;
    joint_order: string[];
    waypoints: { name: string; q: number[]; move: string; speed: number; dwell: number; profile: string }[];
  };
  expect(saved).toMatchObject({ schema: 'program/0.1', robot: ROBOT, joint_order: ['shoulder', 'elbow'] });
  expect(saved.waypoints.map((w) => w.name)).toEqual(['P1', 'P2', 'P3']);
  expect(saved.waypoints[1]).toMatchObject({ move: 'linear', profile: 'quintic', speed: 0.8, dwell: 0.5 });

  // Reload: the program is gone until it is loaded back.
  await open(page);
  await expect(page.locator('#prog-list > li')).toHaveCount(0);
  await page.locator('#prog-file').setInputFiles(file);
  await expect(page.locator('#prog-list > li')).toHaveCount(3);
  await expect(page.locator('#prog-wp-1-move')).toHaveValue('linear');
  await page.screenshot({ path: 'test-results/sim2-program.png' });

  // Play.
  await page.click('#prog-play');
  await expect(status).not.toHaveText(/Checking/);
  const said = (await status.textContent()) ?? '';
  test.skip(/isn't available/.test(said), `programs wait for area A (P7-T3): ${said}`);
  await expect(status).toHaveText(/Finished in/, { timeout: 60_000 });

  // Charts of the move, and its CSV.
  await page.click('#sim-tab-charts');
  await expect(page.locator('#charts-figures')).toBeVisible();
  await expect(page.locator('#charts-body .sim-chart canvas')).toHaveCount(3);
  await expect(page.locator('#charts-figures')).toContainText('Path length');
  await page.screenshot({ path: 'test-results/sim2-charts.png' });
  const csv = await page.request.get('/api/motion/last.csv');
  expect(csv.status()).toBe(200);
  // A `#` header (robot, tool, units), then the columns.
  const lines = (await csv.text()).split('\n');
  expect(lines[0]).toMatch(/^# /);
  expect(lines.find((l) => !l.startsWith('#'))).toMatch(/^t,shoulder,elbow,/);
  await axe(page, ['#sim-tools']);

  expect(errors).toEqual([]);
});

test('Simulation 2.0: jog the tool and show the workspace cloud', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  await open(page);
  await page.click('#sim-tab-jog');

  const x0 = Number(await page.locator('#slider-target-x').inputValue());
  await page.locator('#jog-step').selectOption('20');
  await page.click('[data-jog="x+"]');
  const jog = page.locator('#jog-status');
  await expect(jog).not.toHaveText('');
  const said = (await jog.textContent()) ?? '';
  test.skip(/isn't available/.test(said), `jog waits for area A (P7-T4): ${said}`);
  await expect(jog).toHaveText(/^Tool at /);
  await expect.poll(async () => Number(await page.locator('#slider-target-x').inputValue())).toBeCloseTo(x0 + 0.02, 2);
  await page.click('#jog-frame-tool');
  await expect(page.locator('#jog-frame-tool')).toHaveAttribute('aria-pressed', 'true');
  await page.click('[data-jog="y-"]');
  await expect(jog).toHaveText(/^Tool at /);

  await page.click('#ws-cloud');
  await expect(page.locator('#ws-cloud')).toHaveAttribute('aria-pressed', 'true');
  await expect(page.locator('#ws-cloud-status')).toHaveText(/3000 reachable points\. Reach \d+ mm/, { timeout: 30_000 });
  await page.screenshot({ path: 'test-results/sim2-cloud.png' });
  await page.click('#ws-cloud');
  await expect(page.locator('#ws-cloud-status')).toHaveText('');
  await axe(page, ['#sim-tools']);

  expect(errors).toEqual([]);
});
