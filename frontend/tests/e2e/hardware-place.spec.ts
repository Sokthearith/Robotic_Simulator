/**
 * Phase 8 S3: the Hardware place and the motors' state on every place that
 * can enable (in-process FakeDevice).
 *
 * - No device: the device panel says so, the steps before *Enable motors*
 *   start with *Connect a device*, whose button opens the connect wizard.
 * - Connected, mapped, not zeroed, hardware mode: the device card (firmware,
 *   channels mapped, link, who controls it); *Enable motors* is offered but
 *   blocked, and the reason (`#hw-enable-reason`) with *Set zeros* is visible
 *   on Hardware, on Lab and in Simulate, and under Enable in the top bar on hover.
 * - A robot with joints the device can't take: *Motors not ready* in the top
 *   bar names the next step and leads to Hardware.
 * - `#/hardware/setup`: the hardware setup covers the view; *Back* returns.
 * - *Disconnect* on the card: the device goes, STOP hides.
 * - axe finds nothing in the Hardware and Lab panels, dark and light.
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';

const ROBOT = 'two_link_arm'; // two joints: shoulder, elbow

async function axe(page: Page, include: string, label: string): Promise<void> {
  const result = await new AxeBuilder({ page }).include(include).analyze();
  await page.bringToFront(); // axe leaves the page in the background (see wizard-jog.spec.ts)
  expect(result.violations.map((v) => `${label}: ${v.id}: ${v.help} (${v.nodes.map((n) => n.target).join(', ')})`)).toEqual([]);
}

const place = (page: Page, name: string) =>
  page.getByRole('navigation', { name: 'Places' }).getByRole('link', { name }).click();

test('Hardware place: devices, the steps before Enable, the reason on every place, setup, disconnect', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  await page.goto(`/?robot=${ROBOT}#/hardware`);
  await expect(page.locator('#joint-telemetry-grid > div')).toHaveCount(2, { timeout: 20_000 });

  // ---- no device -----------------------------------------------------------------
  await expect(page.locator('#hw-devices')).toContainText('No device connected');
  await expect(page.locator('#hw-ready-device')).toHaveAttribute('data-state', 'todo');
  await expect(page.locator('#hw-ready-headline')).toContainText('Motors off');
  await axe(page, '#context-panel', 'dark, no device');
  await page.locator('#hw-ready-do-device').click();
  const wizard = page.locator('dialog.cw');
  await expect(wizard).toBeVisible();

  // ---- connect, map, no zeros ---------------------------------------------------
  await page.locator('#cw-port-fake').check();
  await page.locator('#cw-next').click(); // Connect
  await expect(wizard).toContainText('Channels');
  await page.locator('#cw-next').click(); // Next: map joints
  await expect(wizard).toContainText('shoulder');
  await page.locator('#cw-next').click(); // Save mapping
  await expect(page.locator('#cw-next')).toHaveText(/Done/);
  await page.locator('#cw-next').click(); // Done (opened like Connect a device: the mode stays)
  await expect(wizard).toBeHidden();

  const card = page.locator('#hw-devices .hw-card');
  try {
    await expect(card).toHaveCount(1);
    await expect(card).toContainText('Connected');
    await expect(card).toContainText('0.1.0'); // firmware
    await expect(card).toContainText('2 mapped');
    await expect(card).toContainText('This tab');
    await expect(card.locator('[id$="-rate"]')).toHaveText(/\d+ Hz/);
    await expect(page.locator('#hw-ready-mode')).toHaveAttribute('data-state', 'todo');
    await page.locator('#hw-ready-do-mode').click(); // Switch to Hardware
    await expect(page.locator('#mode-badge')).toHaveText('Hardware', { timeout: 15_000 });

    // Enable is offered but blocked: the reason shows here, in Lab, in Simulate, and under the button.
    const enable = page.locator('#btn-enable');
    await expect(enable).toHaveAttribute('aria-disabled', 'true');
    await expect(page.locator('#hw-ready-zeros')).toHaveAttribute('data-state', 'todo');
    const reason = page.locator('#hw-enable-reason');
    await expect(page.locator('[data-motion-slot="hardware"] #hw-motion-note')).toBeAttached();
    await expect(reason).toBeVisible();
    await expect(reason).toContainText('Set zero on every joint');
    await expect(page.locator('#hw-open-zero')).toBeVisible();
    await axe(page, '#context-panel', 'dark, blocked');
    await enable.hover();
    await expect(page.locator('#btn-enable-tip')).toBeVisible();
    await expect(page.locator('#btn-enable-tip')).toContainText('Set zero');

    await place(page, 'Lab');
    await expect(reason).toBeVisible();
    await expect(page.locator('#lab-ready-more')).toBeVisible();
    await expect(page.locator('#hw-open-zero')).toBeVisible();
    await axe(page, '#context-panel', 'dark, Lab');
    await place(page, 'Simulate');
    await expect(reason).toBeVisible();
    await expect(page.locator('#hw-note-off')).toBeVisible(); // Simulate keeps its own sentences

    // Set zeros (from the note): then Enable is ready, and Hardware says so.
    await place(page, 'Hardware');
    await page.locator('#hw-open-zero').click();
    await expect(wizard).toBeVisible();
    for (const joint of ['shoulder', 'elbow']) {
      await page.locator(`#cw-zero-${joint}`).click();
      await expect(page.locator(`#cw-zeroed-${joint}`)).toHaveText('Zero set');
    }
    await page.keyboard.press('Escape');
    await expect(wizard).toBeHidden();
    await expect(enable).toHaveAttribute('aria-disabled', 'false');
    await expect(reason).toBeHidden();
    await expect(page.locator('#hw-ready-headline')).toHaveText('Ready: press Enable motors in the top bar');

    // Light theme.
    await page.locator('#btn-theme-toggle').click();
    await expect(page.locator('html')).toHaveClass(/light/);
    // The body's and the buttons' colour transitions (150-200 ms): axe would read them half-way.
    const settled = () =>
      page.evaluate(() => [getComputedStyle(document.body).color, getComputedStyle(document.getElementById('hw-setup-link')!).backgroundColor]);
    await expect.poll(settled).toEqual(['rgb(22, 24, 27)', 'rgb(242, 243, 245)']);
    await axe(page, '#context-panel', 'light, Hardware');
    await place(page, 'Lab');
    await axe(page, '#context-panel', 'light, Lab');
    await place(page, 'Hardware');

    // ---- the hardware setup, in this place -----------------------------------------
    await page.locator('#hw-setup-link').click();
    await expect(page).toHaveURL(/#\/hardware\/setup$/);
    await expect(page.locator('#place-hw-setup')).toBeVisible();
    await expect(page.locator('#hw-setup-body #hws-robot option')).not.toHaveCount(0, { timeout: 20_000 });
    await expect(page.locator('#hw-setup-link')).toHaveAttribute('aria-current', 'page');
    await expect(page.locator('#btn-stop')).toBeVisible(); // STOP stays on top of the setup
    await page.locator('#hw-setup-back').click();
    await expect(page).toHaveURL(/#\/hardware$/);
    await expect(page.locator('#place-hw-setup')).toBeHidden();
    await expect(page.locator('#canvas-container canvas')).toBeVisible();

    // A robot the device can't take whole: Enable isn't offered, the top bar says what is missing.
    await page.locator('#select-robot-type').selectOption('scara');
    const why = page.locator('#tb-motors-why');
    await expect(why).toBeVisible({ timeout: 15_000 });
    await expect(enable).toBeHidden();
    await expect(why).toHaveAttribute('aria-label', /^Motors not ready: Map /);
    await expect(page.locator('#hw-ready-mapped')).toHaveAttribute('data-state', 'todo'); // a new robot needs a new mapping
  } finally {
    // ---- disconnect from the card ----------------------------------------------------
    await place(page, 'Hardware');
    await card.getByRole('button', { name: /Disconnect/ }).click();
    await expect(page.locator('#hw-devices')).toContainText('No device connected', { timeout: 15_000 });
    await expect(page.locator('#btn-stop')).toBeHidden();
  }
  expect(errors).toEqual([]);
});
