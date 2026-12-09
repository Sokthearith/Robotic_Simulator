/**
 * STEP import (ADR-0032): Build › Robot › *Import STEP…* reads a STEP
 * assembly in the browser, guesses each part's link by name, and *Apply*
 * has the backend place the parts and save the robot. The saved robot draws
 * its CAD meshes in Build's 3D preview. The fixture is three boxes
 * (`tests/fixtures/step/two_link_arm.step`, from `tools/make_step_fixture.py`)
 * for the built-in Two-Link Planar Arm. The robot it saves is deleted at the end.
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test } from '@playwright/test';
import type { EditorDraft } from '../../src/api/messages';

const NAME = 'e2e_step_arm';
const FIXTURE = 'tests/fixtures/step/two_link_arm.step';

test.afterAll(async ({ request }) => {
  await request.delete(`/api/editor/robots/${NAME}`);
});

test('a STEP assembly becomes the robot’s CAD meshes', async ({ page }) => {
  await page.goto('/?robot=two_link_arm#/build/robot');
  await expect(page.locator('#ed-import-step')).toBeVisible({ timeout: 30_000 });
  await expect(page.getByText('Editing two_link_arm')).toBeVisible({ timeout: 30_000 }); // the robot is loaded

  await page.locator('[data-testid=step-file]').setInputFiles(FIXTURE);
  const dialog = page.locator('dialog[open]').filter({ hasText: 'Import STEP' });
  await expect(dialog).toBeVisible({ timeout: 60_000 }); // the wasm reader loads on first use

  // Every part is listed, and each link was guessed from the part's name.
  const links = dialog.locator('tbody select');
  await expect(links).toHaveCount(3);
  await expect(links.nth(0)).toHaveValue('base');
  await expect(links.nth(1)).toHaveValue('upper_link');
  await expect(links.nth(2)).toHaveValue('fore_link');
  await expect(dialog).toContainText('3 of 3 parts will be drawn');

  const axe = await new AxeBuilder({ page }).include('dialog[open]').analyze();
  expect(axe.violations.map((v) => `${v.id}: ${v.help}`)).toEqual([]);

  // A built-in robot is saved as a copy first: the name dialog asks for one.
  await dialog.locator('[data-testid=cad-apply]').click();
  const nameInput = page.locator('dialog[open] input[type=text]');
  await expect(nameInput).toBeVisible();
  await nameInput.fill(NAME);
  await nameInput.press('Enter');

  await expect(page.getByText(`Added 3 CAD meshes to ${NAME}`)).toBeVisible({ timeout: 30_000 });

  // The saved robot has one mesh visual per link, served by the backend.
  const draft = await page.evaluate(() => window.__editor!.state.draft.get() as EditorDraft);
  const meshes = (draft['links'] as { name: string; visuals?: { shape: string; uri?: string }[] }[]).flatMap((l) =>
    (l.visuals ?? []).filter((v) => v.shape === 'mesh').map((v) => ({ link: l.name, uri: v.uri! })),
  );
  expect(meshes.map((m) => m.link).sort()).toEqual(['base', 'fore_link', 'upper_link']);
  for (const { uri } of meshes) {
    const reply = await page.request.get(`/api/robots/${NAME}/${uri}`);
    expect(reply.status(), uri).toBe(200);
  }

  // Build's 3D preview draws them.
  await expect.poll(() => page.evaluate(() => window.__editorPreview!().meshes.length), { timeout: 20_000 }).toBe(3);
});

test('a file that is not STEP is refused in plain words', async ({ page }) => {
  await page.goto('/?robot=two_link_arm#/build/robot');
  await expect(page.locator('#ed-import-step')).toBeVisible({ timeout: 30_000 });
  await page.locator('[data-testid=step-file]').setInputFiles({
    name: 'not_a_step.step',
    mimeType: 'application/octet-stream',
    buffer: Buffer.from('this is not a STEP file'),
  });
  await expect(page.locator('dialog[open]').filter({ hasText: 'Import STEP' })).toHaveCount(0);
  await expect(page.getByText(/STEP/).filter({ hasText: /couldn|not|no parts/i }).first()).toBeVisible({ timeout: 60_000 });
});
