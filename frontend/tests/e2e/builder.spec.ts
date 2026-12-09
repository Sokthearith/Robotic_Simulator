/**
 * The robot builder (Phase 7, ADR-0023, P7-T13), the editor's start view:
 * pick a template, insert a joint, fit a gripper, mount it on a wall, undo and
 * redo (keys and buttons), watch the stats change, save, then *Try in the
 * simulator* switches to the Simulate place with the draft loaded (Phase 8:
 * one app, so no new tab). axe clean. The robot
 * it saves is deleted at the end.
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';
import type { EditorDraft } from '../../src/api/messages';

const NAME = 'e2e_builder_arm';

type Joint = { name: string; type: string; mimic?: { joint: string } };

async function axe(page: Page): Promise<void> {
  const result = await new AxeBuilder({ page }).analyze();
  await page.bringToFront(); // axe leaves the page in the background (see wizard-jog.spec.ts)
  expect(result.violations.map((v) => `${v.id}: ${v.help} (${v.nodes.map((n) => n.target).join(', ')})`)).toEqual([]);
}

/** Parts and stats are up to date with the last change. */
async function settled(page: Page): Promise<void> {
  await expect.poll(() => page.evaluate(() => window.__builder!.idle()), { timeout: 10_000 }).toBe(true);
  await page.waitForTimeout(300); // the stats wait 250 ms after a change
  await expect.poll(() => page.evaluate(() => window.__builder!.idle()), { timeout: 10_000 }).toBe(true);
}

const draft = (page: Page) => page.evaluate(() => window.__editor!.state.draft.get() as EditorDraft);
const jointsOf = async (page: Page) => ((await draft(page))['joints'] as Joint[]).map((j) => j.name);
const mountOf = async (page: Page) => (await draft(page))['mount'];
const stat = (page: Page, key: string) => page.evaluate((k) => window.__builder!.stats().find((r) => r.key === k), key);

test.afterAll(async ({ request }) => {
  await request.delete(`/api/editor/robots/${NAME}`);
});

test('build from a template, insert, gripper, wall mount, undo/redo, stats, save, try it in the simulator', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  await page.request.delete(`/api/editor/robots/${NAME}`);

  await page.goto('/#/build');
  await expect(page.getByRole('tab', { name: 'Builder' })).toHaveAttribute('aria-selected', 'true');
  await expect(page.locator('.bd-template')).toHaveCount(8);
  await expect(page.locator('.bd-empty')).toContainText("wasn't made with the builder");

  // A template: the desktop arm, three joints, a fixed tool mount and a pen.
  await page.locator('.bd-template[data-template="desktop"]').click();
  const arm = page.locator('.bd-list .bd-slot[data-joint]');
  await expect(arm).toHaveCount(4);
  await expect(page.locator('[data-key="tool"]')).toContainText('90 mm');
  await settled(page);
  expect(await stat(page, 'dof')).toMatchObject({ value: 3, change: null });
  await expect.poll(() => page.evaluate(() => window.__editorPreview!().parts.length)).toBeGreaterThan(5);
  await axe(page);

  // Insert a revolute joint after J1: one more joint, one more DOF (▲).
  await page.getByRole('button', { name: 'Insert a joint after joint 1' }).click();
  await page.locator('.bd-module[data-module="revolute"]').click();
  await expect(arm).toHaveCount(5);
  await expect(arm.nth(1)).toContainText('J2');
  await settled(page);
  expect(await stat(page, 'dof')).toMatchObject({ value: 4, change: 'up', delta: '+1' });
  await expect(page.locator('.bd-stat[data-stat="dof"]')).toContainText('▲ +1');
  expect(await jointsOf(page)).toContain('rotate');

  // A two-finger gripper: the second finger mimics the first.
  await page.locator('[data-key="tool"]').click();
  await page.locator('.bd-choice[data-choice="gripper2"]').click();
  await settled(page);
  const fingers = ((await draft(page))['joints'] as Joint[]).filter((j) => j.name.startsWith('finger_'));
  expect(fingers.map((j) => [j.name, j.mimic?.joint ?? null])).toEqual([
    ['finger_1_joint', null],
    ['finger_2_joint', 'finger_1_joint'],
  ]);
  await expect(page.locator('[data-key="tool"]')).toContainText('120 mm');

  // A wall mount, 600 mm up.
  await page.locator('[data-key="base"]').click();
  await page.locator('.bd-choice[data-choice="wall"]').click();
  await settled(page);
  expect(await mountOf(page)).toEqual({ type: 'wall', height: '600mm' });
  await expect(page.locator('[data-key="base"]')).toContainText('wall at 600 mm');

  // Undo and redo, by keys and by buttons.
  await page.keyboard.press('Control+z');
  await settled(page);
  expect(await mountOf(page)).toEqual({ type: 'floor', height: '0mm' });
  await page.keyboard.press('Control+y');
  await settled(page);
  expect(await mountOf(page)).toEqual({ type: 'wall', height: '600mm' });
  await page.getByRole('button', { name: 'Undo' }).click();
  await page.getByRole('button', { name: 'Undo' }).click();
  await settled(page);
  expect(await jointsOf(page)).not.toContain('finger_2_joint');
  await page.getByRole('button', { name: 'Redo' }).click();
  await page.getByRole('button', { name: 'Redo' }).click();
  await settled(page);
  expect(await mountOf(page)).toEqual({ type: 'wall', height: '600mm' });
  expect(await jointsOf(page)).toContain('finger_2_joint');
  expect(await page.evaluate(() => window.__builder!.undoSteps())).toBe(3);

  // A D-H slider: one undo step when it settles; the table follows.
  await page.locator('[data-key="joint-1"]').click();
  const box = page.locator('[data-key="dh-a-box"]');
  await box.fill('150');
  await box.press('Enter');
  await settled(page);
  expect(((await draft(page))['joints'] as { name: string; dh?: { a?: unknown } }[]).find((j) => j.name === 'rotate')?.dh?.a).toBe('150mm');
  expect(await page.evaluate(() => window.__builder!.undoSteps())).toBe(4);
  await axe(page);

  // Save: the name dialog, then a saved robot.
  await page.getByRole('button', { name: 'Save', exact: true }).click();
  const dialog = page.getByRole('dialog', { name: 'Save as' });
  await dialog.getByLabel('Robot name').fill(NAME);
  await dialog.getByRole('button', { name: 'Save' }).click();
  await expect(page.locator('#panel-builder .bd-status')).toContainText(`Saved as ${NAME}`);
  await expect(page.locator('.ed-chip')).toHaveText('Saved');

  // Try in the simulator: a .draft beside it, opened in the Simulate place of the same app.
  await page.getByRole('button', { name: 'Try in the simulator' }).click();
  await expect(page.locator('#bd-try-link')).toHaveAttribute('href', `/?robot=${NAME}.draft`);
  await expect(page).toHaveURL(new RegExp(`robot=${NAME}\\.draft#/simulate$`));
  await expect(page.locator('#place-build')).toBeHidden();
  await expect(page.locator('#select-robot-type')).toHaveValue(`${NAME}.draft`, { timeout: 15_000 });
  await expect(page.locator('#hud-coll')).toHaveText(/Clear/, { timeout: 15_000 });
  // Back returns to the builder, with the draft still there.
  await page.goBack();
  await expect(page.locator('#place-build')).toBeVisible();
  expect(await mountOf(page)).toEqual({ type: 'wall', height: '600mm' });
  expect(errors).toEqual([]);
});

test('a robot not made with the builder: pick a template; the Robot tab keeps the D-H table', async ({ page }) => {
  await page.goto('/#/build');
  await expect(page.locator('.bd-empty')).toBeVisible();
  await expect(page.getByRole('button', { name: 'Try in the simulator' })).toBeDisabled();
  await page.getByRole('button', { name: 'Edit it as a D-H table' }).click();
  await expect(page.getByRole('tab', { name: 'Robot' })).toHaveAttribute('aria-selected', 'true');
  await expect(page.locator('#editor-table tbody tr')).toHaveCount(3);
  await expect(page.locator('#panel-robot #editor-preview')).toBeVisible();
});
