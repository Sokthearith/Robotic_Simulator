/**
 * The robot editor's shell (P6-T1, Phase 6 plan Step 1): `/editor.html`
 * opens with four tabs (Builder, Robot, Diagram, Hardware; the Builder, Phase
 * 7's start view, first: `builder.spec.ts`), each showing its view,
 * the tabs work with the mouse, the keyboard and the URL hash, the page
 * scrolls (the main app's body doesn't), axe finds no violation, and the main
 * app links to it. The views themselves are P6-T7, T8
 * and T10's (`editor.spec.ts`, `diagram.spec.ts`, `hardware-setup.spec.ts`).
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';

async function axe(page: Page): Promise<void> {
  const result = await new AxeBuilder({ page }).analyze();
  await page.bringToFront(); // axe leaves the page in the background (see wizard-jog.spec.ts)
  expect(result.violations.map((v) => `${v.id}: ${v.help} (${v.nodes.map((n) => n.target).join(', ')})`)).toEqual([]);
}

/**
 * The page is taller than the window and the mouse wheel scrolls it to its end,
 * then back. (Script can scroll a body with `overflow: hidden`; a wheel can't.)
 */
async function expectPageScrolls(page: Page): Promise<void> {
  const before = await page.evaluate(() => ({ height: document.documentElement.scrollHeight, window: window.innerHeight }));
  expect(before.height, 'the view is taller than the window').toBeGreaterThan(before.window);
  await page.mouse.move(before.window / 2, before.window / 2);
  await page.mouse.wheel(0, before.height);
  await expect.poll(() => page.evaluate(() => Math.round(window.scrollY + window.innerHeight))).toBeGreaterThanOrEqual(before.height - 1);
  await page.mouse.wheel(0, -before.height);
  await expect.poll(() => page.evaluate(() => window.scrollY)).toBe(0);
}

function tab(page: Page, name: string) {
  return page.getByRole('tab', { name });
}

test('the robot editor opens with its four views in tabs, usable by keyboard, scrolls, axe clean', async ({ page }) => {
  const errors: string[] = [];
  const external: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  page.on('request', (req) => {
    if (!['localhost', '127.0.0.1'].includes(new URL(req.url()).hostname)) external.push(req.url());
  });

  await page.goto('/editor.html');
  await expect(page).toHaveTitle(/Robot editor/);
  await expect(page.getByRole('heading', { level: 1 })).toHaveText(/Robot editor/i);
  await expect(page.getByRole('tab')).toHaveCount(4);
  await expect(tab(page, 'Builder')).toHaveAttribute('aria-selected', 'true');
  await expect(page.locator('#panel-robot')).toBeHidden();
  // The Robot tab's table (P6-T7) opens a draft at start-up (editor.spec.ts);
  // the builder shows the 3D preview beside its templates.
  await expect(page.locator('#editor-table tbody tr')).toHaveCount(3);
  await expect(page.locator('#panel-builder #editor-preview')).toBeVisible();
  await expect(page.locator('.bd-template')).toHaveCount(8);
  await expect(page.locator('#panel-diagram')).toBeHidden();
  for (const button of await page.getByRole('tab').all()) {
    expect((await button.boundingBox())!.height).toBeGreaterThanOrEqual(44);
  }
  await axe(page);

  // The mouse, then the keyboard: arrows wrap, Home and End jump; the hash follows.
  await tab(page, 'Diagram').click();
  await expect(page.locator('#panel-diagram')).toBeVisible();
  await expect(page.locator('#panel-robot')).toBeHidden();
  // The diagram (P6-T8) draws the draft the table opened at start-up.
  await expect(page.locator('#editor-diagram svg[data-view]')).toHaveCount(3);
  // It is taller than the window, and the page scrolls to its end.
  await expectPageScrolls(page);
  await expect(page).toHaveURL(/#diagram$/);
  await tab(page, 'Diagram').press('ArrowRight');
  await expect(tab(page, 'Hardware')).toBeFocused();
  await expect(tab(page, 'Hardware')).toHaveAttribute('aria-selected', 'true');
  await expect(page.locator('#editor-hardware')).toContainText('Hardware setup'); // P6-T10's view replaces the placeholder
  await page.keyboard.press('ArrowRight');
  await expect(tab(page, 'Builder')).toBeFocused();
  await page.keyboard.press('End');
  await expect(tab(page, 'Hardware')).toBeFocused();
  await page.keyboard.press('Home');
  await expect(tab(page, 'Builder')).toHaveAttribute('aria-selected', 'true');
  await expect(tab(page, 'Diagram')).toHaveAttribute('tabindex', '-1');
  await expect(page).toHaveURL(/#builder$/);
  // The Robot tab gets the 3D preview back beside its table.
  await page.keyboard.press('ArrowRight');
  await expect(tab(page, 'Robot')).toHaveAttribute('aria-selected', 'true');
  await expect(page.locator('#panel-robot #editor-preview')).toBeVisible();
  await expect(page).toHaveURL(/#robot$/);

  // A link to a tab opens it, in the light theme too.
  await page.goto('/editor.html?theme=light#hardware');
  await expect(page.locator('html')).toHaveClass(/light/);
  await expect(tab(page, 'Hardware')).toHaveAttribute('aria-selected', 'true');
  await expect(page.locator('#panel-hardware')).toBeVisible();
  await axe(page);

  expect(errors).toEqual([]);
  expect(external, 'no CDN or other external requests').toEqual([]);
});

test('the main app links to the editor, and the editor back to the app', async ({ page }) => {
  await page.goto('/');
  const link = page.getByRole('link', { name: 'Robot editor' });
  await expect(link).toBeVisible();
  await link.click();
  await expect(page).toHaveURL(/\/editor\.html/);
  await page.getByRole('link', { name: 'Back to the simulator' }).click();
  await expect(page.locator('#select-robot-type')).toBeVisible();
});
