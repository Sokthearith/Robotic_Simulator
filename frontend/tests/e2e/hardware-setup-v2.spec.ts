/**
 * Phase 7 (area E): hardware setup v2 in the robot editor
 * (`/#/hardware/setup`, Phase 8).
 *
 * 1. Architecture → motor → driver: impossible motors are greyed out with
 *    the reason; the driver card shows its limits and source; the supply is
 *    checked against it; a 5 V-logic driver asks for a level shifter; an RC
 *    servo has its pulse range and park angle; a planned driver blocks
 *    saving. The profile saved is `hardware-profile/0.2` with `driver_model`.
 * 2. Each joint's wiring diagram: an SVG with a legend and a text list,
 *    a missing pin drawn as a dashed red wire, *Download SVG*.
 * 3. Collapsible panels: *Close all* / *Open all*, remembered on reload.
 *
 * axe finds nothing. Run the backend with ROBOTIC_SIMULATOR_HOME set to keep
 * the saved profile out of your own folder.
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';
import { readFileSync } from 'node:fs';

async function axe(page: Page): Promise<void> {
  const result = await new AxeBuilder({ page }).include('#editor-hardware').analyze();
  await page.bringToFront();
  expect(result.violations.map((v) => `${v.id}: ${v.help} (${v.nodes.map((n) => n.target).join(', ')})`)).toEqual([]);
}

async function openSetup(page: Page): Promise<void> {
  await page.goto('/#/hardware/setup');
  await expect(page.locator('#hws-robot option')).not.toHaveCount(0, { timeout: 20_000 });
  await page.locator('#hws-robot').selectOption('two_link_arm');
  await expect(page.locator('#hws-j-shoulder-card')).toBeVisible();
  await expect(page.locator('#hws-j-elbow-card')).toBeVisible();
}

const J = (part: string): string => `#hws-j-shoulder-${part}`;

test('architecture, motor and driver: blocked choices say why, the checks follow the driver', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  await openSetup(page);
  await page.locator('#hws-j-elbow-board').selectOption(''); // one joint at a time
  await page.locator('#hws-b1-vidpid').fill('10C4:EA60'); // "auto" finds the board by it

  // ---- a stepper driver on the board's pins ------------------------------------
  await page.locator(J('arch')).selectOption('mcu_driver');
  const disabled = await page.locator(`${J('kind')} option:disabled`).count();
  expect(disabled).toBeGreaterThan(0); // an RC servo needs no driver, so it is greyed out
  await expect(page.locator(J('kind-why'))).toContainText('RC servo');
  await page.locator(J('kind')).selectOption('stepper');
  await page.locator(J('model')).selectOption('tmc2209');
  await expect(page.locator(J('driver'))).toHaveValue('step_dir'); // the firmware driver follows
  await expect(page.locator(J('model-card'))).toContainText('Motor supply');
  await expect(page.locator(J('model-card'))).toContainText('Source:');
  await expect(page.locator(J('supply-hint'))).toContainText(' V');

  // The supply against the driver's range:
  await page.locator(J('supply')).fill('60');
  await expect(page.locator(J('supply-problems'))).toContainText('60 V is above');
  await expect(page.locator('#hws-status')).toContainText('to fix');
  await page.locator(J('supply')).fill('24');
  await expect(page.locator(J('supply-problems'))).toBeEmpty();

  // ---- the wiring diagram ---------------------------------------------------------
  const wiring = page.locator(J('wiring'));
  await expect(wiring.locator('svg[role="img"]')).toBeVisible();
  await expect(wiring.locator('svg [data-legend="missing"]')).toHaveCount(1);
  await expect(wiring.locator('svg path[data-kind="motor_power"]')).toHaveCount(1);
  // A pin not chosen is a dashed red wire, said in words too (the page picks no pin for you).
  await page.locator(J('pin-step')).selectOption('26');
  await expect(wiring.locator('svg path[data-missing="true"]')).not.toHaveCount(0);
  await expect(wiring).toContainText('not mapped yet');
  await expect(page.locator('#hws-j-shoulder-wiring-list')).toContainText('not mapped yet: choose a pin');
  await expect(page.locator(J('pin-dir-problems'))).toContainText('choose a pin');
  await page.locator(J('pin-dir')).selectOption('27');
  await expect(wiring.locator('svg path[data-missing="true"]')).toHaveCount(0);
  const download = page.waitForEvent('download');
  await page.locator(J('wiring-download')).click();
  const file = await download;
  expect(file.suggestedFilename()).toBe('shoulder-wiring.svg');
  const svg = readFileSync((await file.path())!, 'utf-8');
  expect(svg.startsWith('<?xml')).toBe(true);
  expect(svg).toContain('<svg');
  expect(svg).toContain('motor power');
  await axe(page);

  // ---- save: hardware-profile/0.2 with the driver model ---------------------------
  await page.locator('#hws-profile-name').fill('e2e_hw_v2');
  const put = page.waitForRequest((r) => r.method() === 'PUT' && r.url().includes('/api/editor/profiles/e2e_hw_v2'));
  await page.locator('#hws-save').click();
  const sent = (await put).postDataJSON() as { profile: { schema: string; devices: { channels: Record<string, unknown>[] }[] } };
  expect(sent.profile.schema).toBe('hardware-profile/0.2');
  expect(sent.profile.devices[0]!.channels[0]).toMatchObject({ driver_model: 'tmc2209', supply_v: 24 });
  await expect(page.locator('#hws-result')).toContainText('Saved the profile');

  // ---- a 5 V-logic driver on a 3.3 V board: the level shifter ----------------------
  await page.locator(J('kind')).selectOption('dc');
  await page.locator(J('model')).selectOption('bts7960');
  await page.locator(J('supply')).fill('12');
  await expect(page.locator(J('shifter'))).toBeVisible();
  await expect(page.locator(J('shifter-problems'))).toContainText('level shifter');
  await page.locator(J('shifter')).check();
  await expect(page.locator(J('shifter-problems'))).toBeEmpty();

  // ---- an RC servo: pulse range, travel, park angle --------------------------------
  await page.locator(J('arch')).selectOption('direct');
  await expect(page.locator(J('kind'))).toHaveValue('rc_servo');
  await page.locator(J('model')).selectOption('servo_sg90');
  await expect(page.locator(J('servo-minUs'))).toHaveValue('500');
  await expect(page.locator(J('servo-parkDeg'))).toBeVisible();
  await page.locator(J('servo-minUs')).fill('400'); // a pulse the SG90 doesn't take
  await expect(page.locator(J('servo-minUs-problems'))).toContainText('outside');
  await page.locator(J('servo-minUs')).fill('500');
  await expect(page.locator(J('servo-minUs-problems'))).toBeEmpty();
  await axe(page);

  // ---- a planned driver: listed, but it blocks saving -------------------------------
  await page.locator(J('arch')).selectOption('mcu_driver');
  await page.locator(J('kind')).selectOption('bldc');
  await page.locator(J('model')).selectOption('simplefoc_mini');
  await expect(page.locator(J('model-card'))).toContainText('firmware');
  await expect(page.locator(J('model-problems'))).toContainText('planned only');
  await expect(page.locator('#hws-status')).toContainText('to fix');
  expect(errors).toEqual([]);
});

test('panels close and open, one line each, and stay as you left them', async ({ page }) => {
  await openSetup(page);
  const shoulder = page.locator('#hws-j-shoulder-panel');
  await expect(shoulder).toHaveAttribute('open', '');
  await expect(shoulder.locator('.collapsible-line')).toContainText('channel 0');
  await page.locator('#hws-close-all').click();
  await expect(shoulder).not.toHaveAttribute('open', '');
  await expect(page.locator('#hws-j-shoulder-driver')).toBeHidden();
  await expect(shoulder.locator('summary')).toBeVisible();
  // Open one by its summary (a native <details>: keyboard and screen readers work).
  await page.locator('#hws-j-elbow-panel > summary').focus();
  await page.keyboard.press('Enter');
  await expect(page.locator('#hws-j-elbow-panel')).toHaveAttribute('open', '');
  await axe(page);

  await page.reload();
  await expect(page.locator('#hws-robot option')).not.toHaveCount(0, { timeout: 20_000 });
  await page.locator('#hws-robot').selectOption('two_link_arm');
  await expect(page.locator('#hws-j-shoulder-panel')).not.toHaveAttribute('open', '');
  await expect(page.locator('#hws-j-elbow-panel')).toHaveAttribute('open', '');
  await page.locator('#hws-open-all').click();
  await expect(page.locator('#hws-j-shoulder-driver')).toBeVisible();
});
