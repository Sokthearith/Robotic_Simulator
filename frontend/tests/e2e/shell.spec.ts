/**
 * The Studio app shell (Phase 8 S1, ADR-0031): four places on hash routes
 * (`#/build`, `#/simulate` the default, `#/hardware`, `#/lab`), the place tabs mark
 * the current one, Back and Forward work, no horizontal scroll at 1440 and
 * 1280 px, axe finds nothing in the dark and the light theme, and in hardware
 * mode STOP is visible, and `Space` stops, on every place (SAFETY.md).
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';

const ROBOT = 'two_link_arm';
const PLACES = ['build', 'simulate', 'hardware', 'lab'] as const;

async function axe(page: Page, label: string): Promise<void> {
  const result = await new AxeBuilder({ page }).analyze();
  await page.bringToFront(); // axe leaves the page in the background (see wizard-jog.spec.ts)
  expect(result.violations.map((v) => `${label}: ${v.id}: ${v.help} (${v.nodes.map((n) => n.target).join(', ')})`)).toEqual([]);
}

const rail = (page: Page) => page.getByRole('navigation', { name: 'Places' });

/** Nothing wider than the window: not the page, not the top bar. */
async function expectNoHorizontalScroll(page: Page, label: string): Promise<void> {
  const sizes = await page.evaluate(() => {
    const bar = document.querySelector('.topbar')!;
    return { page: document.documentElement.scrollWidth, window: window.innerWidth, bar: bar.scrollWidth, barBox: bar.clientWidth };
  });
  expect(sizes.page, `${label}: page width`).toBeLessThanOrEqual(sizes.window);
  expect(sizes.bar, `${label}: top bar width`).toBeLessThanOrEqual(sizes.barBox);
}

async function showPlace(page: Page, place: (typeof PLACES)[number]): Promise<void> {
  await rail(page).getByRole('link', { name: place[0]!.toUpperCase() + place.slice(1) }).click();
  await expect(page).toHaveURL(new RegExp(`#/${place}`));
  await expect(page.locator('html')).toHaveAttribute('data-place', place);
}

test('four places on hash routes: tabs, back and forward, no horizontal scroll, axe in both themes', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));

  // The default place is Simulate; the hash is written.
  await page.goto(`/?robot=${ROBOT}`);
  await expect(page).toHaveURL(/#\/simulate$/);
  await expect(page.locator('#hud-reach')).toHaveText('Reachable');
  await expect(rail(page).getByRole('link', { name: 'Simulate' })).toHaveAttribute('aria-current', 'page');

  for (const place of PLACES) {
    await showPlace(page, place);
    await expect(rail(page).locator('[aria-current="page"]')).toHaveCount(1);
    await expect(rail(page).getByRole('link', { name: place[0]!.toUpperCase() + place.slice(1) })).toHaveAttribute('aria-current', 'page');
    // What each place shows.
    if (place === 'build') {
      await expect(page.locator('#place-build')).toBeVisible();
      await expect(page.locator('.bd-template')).toHaveCount(8); // the editor mounted on the first visit
      await expect(page).toHaveURL(/#\/build\/builder$/);
    } else {
      await expect(page.locator('#place-build')).toBeHidden();
      await expect(page.locator('#canvas-container canvas')).toBeVisible();
    }
    await expect(page.locator('#panel-ik')).toBeVisible({ visible: place === 'simulate' });
    await expect(page.locator('#hw-connect')).toBeVisible({ visible: place === 'hardware' });
    await expect(page.locator('#lab-show-advanced')).toBeVisible({ visible: place === 'lab' });
  }

  // Back and forward walk the places in order; a sub-path opens the editor's tab.
  await page.goBack();
  await expect(page.locator('html')).toHaveAttribute('data-place', 'hardware');
  await page.goBack();
  await expect(page.locator('html')).toHaveAttribute('data-place', 'simulate');
  await page.goBack();
  await expect(page.locator('html')).toHaveAttribute('data-place', 'build');
  await page.goForward();
  await expect(page.locator('html')).toHaveAttribute('data-place', 'simulate');
  await expect(page.locator('#panel-ik')).toBeVisible();
  await page.goto(`/?robot=${ROBOT}#/build/diagram`);
  await expect(page.getByRole('tab', { name: 'Diagram' })).toHaveAttribute('aria-selected', 'true');
  await page.locator('#hw-setup-link').evaluate((a: HTMLAnchorElement) => a.click()); // the Hardware place's link
  // S3: the hardware setup covers the view in the Hardware place; one mount, moved from Build's tab.
  await expect(page).toHaveURL(/#\/hardware\/setup$/);
  await expect(page.locator('#place-hw-setup')).toBeVisible();
  await expect(page.locator('#hw-setup-body #editor-hardware')).toContainText('Hardware setup');
  await page.goto(`/?robot=${ROBOT}#/build/hardware`); // Build's Hardware tab still has it
  await expect(page.getByRole('tab', { name: 'Hardware' })).toHaveAttribute('aria-selected', 'true');
  await expect(page.locator('#panel-hardware #editor-hardware')).toContainText('Hardware setup');
  // An unknown route is the default place.
  await page.goto(`/?robot=${ROBOT}#/nowhere`);
  await expect(page).toHaveURL(/#\/simulate$/);

  // No horizontal scroll at 1440 and 1280, on every place.
  for (const width of [1440, 1280]) {
    await page.setViewportSize({ width, height: 860 });
    for (const place of PLACES) {
      await showPlace(page, place);
      await expectNoHorizontalScroll(page, `${place} at ${width}`);
    }
  }
  await page.setViewportSize({ width: 1440, height: 900 });

  // axe, every place, dark then light (Advanced on in the light pass, so Lab shows its tools).
  for (const place of PLACES) {
    await showPlace(page, place);
    await axe(page, `dark ${place}`);
  }
  await page.locator('#btn-theme-toggle').click();
  await expect(page.locator('html')).toHaveClass(/light/);
  await page.locator('#btn-view').click();
  await expect(page.locator('#btn-view')).toHaveAttribute('aria-pressed', 'true');
  for (const place of PLACES) {
    await showPlace(page, place);
    await axe(page, `light ${place}`);
  }

  // The context panel hides and comes back.
  await showPlace(page, 'simulate');
  await page.locator('.ctx-place:not([hidden]) .ctx-hide').click();
  await expect(page.locator('#btn-panel-show')).toBeFocused();
  await expect(page.locator('#panel-ik')).toBeHidden();
  await page.locator('#btn-panel-show').click();
  await expect(page.locator('#panel-ik')).toBeVisible();

  expect(errors).toEqual([]);
});

/** Every WebSocket frame the page sent, parsed. */
function recordSent(page: Page): { type: string }[] {
  const sent: { type: string }[] = [];
  page.on('websocket', (ws) =>
    ws.on('framesent', (f) => {
      try {
        sent.push(JSON.parse(String(f.payload)) as { type: string });
      } catch {
        /* not ours */
      }
    }),
  );
  return sent;
}

const stops = (sent: { type: string }[]) => sent.filter((m) => m.type === 'hw.stop').length;

test('hardware mode: STOP is visible and Space stops on every place; the top bar fits at 1280', async ({ page }) => {
  const sent = recordSent(page);
  await page.setViewportSize({ width: 1280, height: 800 });
  await page.goto(`/?robot=${ROBOT}`);
  await expect(page.locator('#joint-telemetry-grid > div')).toHaveCount(2, { timeout: 20_000 });

  // Connect the in-process FakeDevice with the wizard (as hardware.spec.ts does).
  await page.locator('#btn-hw').click();
  const wizard = page.locator('dialog.cw');
  await expect(wizard).toBeVisible();
  await expect(page.locator('#cw-refresh')).toBeEnabled();
  await page.locator('#cw-port-fake').check();
  await page.locator('#cw-next').click(); // Connect
  await expect(wizard).toContainText('Channels');
  await page.locator('#cw-next').click(); // Next: map joints
  await expect(wizard).toContainText('shoulder');
  await page.locator('#cw-next').click(); // Save mapping
  await expect(page.locator('#cw-next')).toHaveText(/Done/);
  await page.locator('#cw-next').click(); // Done: hardware mode
  await expect(wizard).toBeHidden();
  await expect(page.locator('#mode-badge')).toHaveText('Hardware');

  try {
    for (const place of PLACES) {
      await showPlace(page, place);
      const stop = page.locator('#btn-stop');
      await expect(stop, `STOP on ${place}`).toBeVisible();
      await expect(stop).toBeEnabled();
      await expect.poll(async () => (await stop.boundingBox())?.height ?? 0).toBeGreaterThanOrEqual(44);
      await expect(page.locator('#btn-enable')).toBeVisible();
      await expectNoHorizontalScroll(page, `hardware mode, ${place} at 1280`);
      const before = stops(sent);
      await page.locator('body').focus();
      await page.keyboard.press('Space');
      await expect.poll(() => stops(sent), { message: `Space stops on ${place}` }).toBe(before + 1);
    }
    // The Hardware place lists the device as it describes itself.
    await showPlace(page, 'hardware');
    await expect(page.locator('#hw-devices')).toContainText('2 mapped');
    await page.setViewportSize({ width: 1440, height: 900 });
    await expectNoHorizontalScroll(page, 'hardware mode at 1440');
  } finally {
    // Disconnect, so later specs start with no device.
    await page.locator('#btn-device').click();
    await expect(wizard).toBeVisible();
    await page.locator('#cw-disconnect').click();
    await expect(wizard).toContainText('was disconnected');
    await page.keyboard.press('Escape');
    await expect(page.locator('#btn-stop')).toBeHidden();
  }
});

test('quick jump: Ctrl+K opens a searchable list; Enter goes there; Esc closes', async ({ page }) => {
  await page.goto('/');
  await expect(page.locator('#hud-reach')).toHaveText('Reachable');
  const dialog = page.locator('#quick-jump');
  await page.keyboard.press('Control+k');
  await expect(dialog).toBeVisible();
  await page.keyboard.type('build diagram');
  await expect(dialog.getByRole('option')).toHaveCount(1);
  await page.keyboard.press('Enter');
  await expect(dialog).toBeHidden();
  await expect(page).toHaveURL(/#\/build\/diagram$/);

  await page.locator('#btn-quick-jump').click();
  await expect(dialog).toBeVisible();
  await page.keyboard.type('zzzz');
  await expect(dialog.getByRole('option')).toHaveCount(0);
  await page.keyboard.press('Escape');
  await expect(dialog).toBeHidden();
});
