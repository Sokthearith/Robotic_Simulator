/**
 * The robot editor's Robot tab (P6-T7, Phase 6 plan Step 4, Done-when 4):
 * a user starts from a preset, edits D-H rows, adds and removes joints, sees
 * the 3D preview follow each edit within 150 ms, saves, then opens the robot
 * in the main app and moves it by IK. Import URDF of a fixture, Export URDF as
 * a download, the unsaved-changes guard, axe 0 violations.
 *
 * Saving writes into the backend's user folder (ROBOTIC_SIMULATOR_HOME, else
 * ~/.robotic_simulator): every robot this spec saves has a unique name and is
 * deleted at the end.
 */
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';

const URDF_DIR = fileURLToPath(new URL('../../../backend/tests/data/urdf/', import.meta.url));
const saved: string[] = [];

async function axe(page: Page): Promise<void> {
  // The page fades its colours in (styles.css, 0.2 s): check the settled colours.
  await page.waitForTimeout(400);
  const result = await new AxeBuilder({ page }).analyze();
  await page.bringToFront(); // axe leaves the page in the background (see wizard-jog.spec.ts)
  expect(result.violations.map((v) => `${v.id}: ${v.help} (${v.nodes.map((n) => n.target).join(', ')})`)).toEqual([]);
}

/** What the 3D preview has drawn (`window.__editorPreview`). */
async function drawn(page: Page) {
  return page.evaluate(() => window.__editorPreview!());
}

const cell = (page: Page, row: number, field: string) => page.locator(`input[data-row="${row}"][data-field="${field}"]`);
const rows = (page: Page) => page.locator('#editor-table tbody tr');

/**
 * Type `value` into a cell from inside the page and time how long until the 3D
 * preview and the kinematic diagram (P6-T8, its frames table) both show joint
 * `joint` at x = `x` (ms each).
 */
async function timeEdit(
  page: Page,
  row: number,
  field: string,
  value: string,
  joint: number,
  x: number,
): Promise<{ preview: number; diagram: number }> {
  return page.evaluate(
    async ({ row, field, value, joint, x }) => {
      const input = document.querySelector<HTMLInputElement>(`input[data-row="${row}"][data-field="${field}"]`)!;
      const name = window.__editorPreview!().joints[joint]!.name;
      const mm = (x * 1000).toFixed(1);
      const t0 = performance.now();
      input.value = value;
      input.dispatchEvent(new Event('input', { bubbles: true }));
      let preview = Infinity;
      let diagram = Infinity;
      while (performance.now() - t0 < 5000 && (preview === Infinity || diagram === Infinity)) {
        const origin = window.__editorPreview!().joints[joint]?.origin;
        if (preview === Infinity && origin && Math.abs(origin[0] - x) < 1e-9) preview = performance.now() - t0;
        const shown = document.querySelector(`#editor-diagram tr[data-joint="${name}"] td:nth-of-type(2)`)?.textContent;
        if (diagram === Infinity && shown === mm) diagram = performance.now() - t0;
        await new Promise((r) => setTimeout(r, 2));
      }
      return { preview, diagram };
    },
    { row, field, value, joint, x },
  );
}

test.afterAll(async ({ request }) => {
  for (const name of saved) await request.delete(`/api/editor/robots/${name}`);
});

test('build a robot from D-H rows, see it follow each edit, save it, move it by IK in the app', async ({ page }) => {
  const errors: string[] = [];
  const external: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  page.on('request', (req) => {
    if (!['localhost', '127.0.0.1'].includes(new URL(req.url()).hostname)) external.push(req.url());
  });

  await page.goto('/#/build/robot'); // the Builder is the start view (builder.spec.ts)
  // The editor opens on its custom preset: three revolute joints in D-H rows, drawn in 3D.
  await expect(page.locator('#ed-start-from')).toHaveValue('new:custom');
  await expect(rows(page)).toHaveCount(3);
  await expect.poll(async () => (await drawn(page)).joints.length).toBe(3);
  expect((await drawn(page)).frames).toEqual(['{0}', '{1}', '{2}', '{3}']);
  await expect(page.locator('.ed-chip')).toHaveText('Not saved yet');
  await axe(page);

  // Each D-H edit is in the 3D preview and the kinematic diagram within 150 ms
  // (J2 sits at J1's a along x).
  const times: number[] = [];
  for (const [value, x] of [
    ['250', 0.25],
    ['180', 0.18],
    ['0.3m', 0.3],
  ] as const) {
    const t = await timeEdit(page, 0, 'a', value, 1, x);
    times.push(t.preview, t.diagram);
  }
  expect(Math.max(...times), `edit -> preview, diagram times ${times.map((t) => t.toFixed(0)).join(', ')} ms`).toBeLessThan(150);
  await expect(page.locator('.ed-chip')).toHaveText('Unsaved changes');
  await expect(cell(page, 0, 'a')).toHaveValue('0.3m');

  // A typing mistake is flagged at the cell; a backend problem is listed and flagged too.
  await cell(page, 1, 'alpha').fill('abc');
  await expect(cell(page, 1, 'alpha')).toHaveAttribute('aria-invalid', 'true');
  await expect(page.locator('#editor-table')).toContainText('Type a number of degrees');
  await cell(page, 1, 'alpha').fill('0');
  await cell(page, 1, 'lower').fill('200');
  await expect(page.locator('.ed-problem-bad')).toContainText('limits.lower');
  await expect(cell(page, 1, 'lower')).toHaveAttribute('aria-invalid', 'true');
  await expect.poll(async () => (await drawn(page)).stale).toBe(true);
  await cell(page, 1, 'lower').fill('-150');
  await expect(page.locator('.ed-problem-bad')).toHaveCount(0);
  await expect.poll(async () => (await drawn(page)).stale).toBe(false);

  // Add a joint (it lands at the end, the tool moves to it), make it prismatic, remove it.
  await page.getByRole('button', { name: 'Add joint' }).click();
  await expect(rows(page)).toHaveCount(4);
  await expect.poll(async () => (await drawn(page)).joints.map((j) => j.tag)).toEqual(['J1', 'J2', 'J3', 'J4']);
  await page.getByLabel('J4 type').selectOption('prismatic');
  await expect.poll(async () => (await drawn(page)).joints.length).toBe(4);
  await expect(page.locator('#editor-table')).toContainText('4 of 8');
  await page.getByRole('button', { name: 'Remove J4 (joint_4)' }).click();
  await expect(rows(page)).toHaveCount(3);
  await expect.poll(async () => (await drawn(page)).joints.length).toBe(3);

  // Reorder: J1 down swaps it with J2 (the joint vector order follows).
  await page.getByRole('button', { name: 'Move J1 (joint_1) down' }).click();
  await expect(page.getByLabel('J1 name')).toHaveValue('joint_2');
  await page.getByRole('button', { name: 'Move J2 (joint_1) up' }).click();
  await expect(page.getByLabel('J1 name')).toHaveValue('joint_1');

  // Selecting a joint in the table highlights it in the 3D preview (the shared selection).
  const pickJ2 = page.locator('#editor-table tbody tr[data-joint="joint_2"] .ed-tag');
  await expect(pickJ2).toHaveAccessibleName(/J2.*select joint_2/);
  await pickJ2.click();
  await expect(pickJ2).toHaveAttribute('aria-pressed', 'true');
  await expect.poll(async () => (await drawn(page)).joints.find((j) => j.selected)?.name).toBe('joint_2');
  expect(await page.evaluate(() => window.__editor!.state.selection.get())).toEqual({ name: 'joint_2', source: 'table' });
  await expect(page.locator('#editor-diagram svg[data-view="side"] .kd-joint.is-selected')).toHaveAttribute('data-joint', 'joint_2');

  // Demo sweeps the joints; Manual and Home bring it back.
  await page.getByRole('button', { name: 'Demo' }).click();
  await expect.poll(async () => (await drawn(page)).q?.some((v) => Math.abs(v) > 0.05) ?? false).toBe(true);
  await page.getByRole('button', { name: 'Home' }).click();
  await expect(page.getByRole('button', { name: 'Manual' })).toHaveAttribute('aria-pressed', 'true');
  await expect.poll(async () => (await drawn(page)).q).toBeNull();

  // Export needs a saved robot.
  await expect(page.getByRole('button', { name: 'Export URDF' })).toBeDisabled();

  // Save: a new robot asks for a name.
  const name = `e2e_arm_${Date.now().toString(36)}`;
  await page.getByRole('button', { name: 'Save', exact: true }).click();
  const dialog = page.getByRole('dialog', { name: 'Save as' });
  await expect(dialog).toBeVisible();
  await axe(page);
  await dialog.getByLabel('Robot name').fill('Scara!');
  await expect(dialog.getByRole('button', { name: 'Save' })).toBeDisabled();
  await dialog.getByLabel('Robot name').fill('scara');
  await expect(dialog).toContainText('built-in robot');
  await dialog.getByLabel('Robot name').fill(name);
  await dialog.getByRole('button', { name: 'Save' }).click();
  saved.push(name);
  await expect(page.locator('.ed-status')).toContainText(`Saved as ${name}`);
  await expect(page.locator('.ed-chip')).toHaveText('Saved');
  await expect(page).toHaveURL(new RegExp(`robot=${name}`));
  const list = (await (await page.request.get('/api/robots')).json()) as { name: string; source: string; joints: number }[];
  expect(list.find((r) => r.name === name)).toMatchObject({ source: 'user', joints: 3 });

  // Export URDF downloads the saved robot.
  const download = page.waitForEvent('download');
  await page.getByRole('button', { name: 'Export URDF' }).click();
  const file = await download;
  expect(file.suggestedFilename()).toBe(`${name}.urdf`);
  const urdf = readFileSync(await file.path(), 'utf8');
  expect(urdf).toContain(`<robot name="${name}"`);
  expect(urdf).toContain('<joint name="joint_1" type="revolute">');

  // A second save overwrites without asking.
  await page.getByLabel('Title').fill('E2E arm');
  await page.getByRole('button', { name: 'Save', exact: true }).click();
  await expect(page.getByRole('dialog')).toHaveCount(0);
  await expect(page.locator('.ed-chip')).toHaveText('Saved');

  // Open it in the Simulate place (Phase 8 S2: in the same page, no reload) and move it by IK.
  await page.evaluate(() => ((window as unknown as { __samePage: boolean }).__samePage = true));
  await page.getByRole('link', { name: 'Open it in the simulator' }).click();
  await expect(page).toHaveURL(new RegExp(`/\\?robot=${name}#/simulate$`));
  expect(await page.evaluate(() => (window as unknown as { __samePage?: boolean }).__samePage)).toBe(true);
  await expect(page.locator('#select-robot-type')).toHaveValue(name);
  await expect(page.locator('#joint-telemetry-grid > div')).toHaveCount(3);
  await expect(page.locator('#hud-reach')).toHaveText('Reachable');
  const before = await page.evaluate(() => window.__viewer!.measured());
  await page.locator('#slider-target-x').fill('0.35');
  await expect.poll(async () => {
    const q = await page.evaluate(() => window.__viewer!.measured());
    return Math.max(...q.map((v, i) => Math.abs(v - before[i]!)));
  }).toBeGreaterThan(0.05);
  await expect(page.locator('#hud-reach')).toHaveText('Reachable');

  expect(errors).toEqual([]);
  expect(external, 'no CDN or other external requests').toEqual([]);
});

test('import a URDF fixture, keep or discard unsaved changes, light theme axe clean', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  await page.goto('/?theme=light#/build/robot');
  await expect(rows(page)).toHaveCount(3);

  // Import URDF: the file picker, then the robot as an unsaved draft and what didn't carry over.
  const chooser = page.waitForEvent('filechooser');
  await page.getByRole('button', { name: 'Import URDF…' }).click();
  await (await chooser).setFiles(`${URDF_DIR}unsupported_elements.urdf`);
  await expect(page.locator('.ed-status')).toContainText('Imported unsupported_elements.urdf');
  await expect(page.locator('.ed-status details summary')).toContainText("didn't carry over");
  await expect(page.locator('#ed-start-from')).toHaveValue('urdf');
  await expect(page.locator('.ed-chip')).toHaveText('Unsaved changes');
  await expect(page.locator('#editor-table')).toContainText('origin');
  await expect.poll(async () => (await drawn(page)).joints.length).toBeGreaterThan(0);
  await axe(page);

  // Importing another file over unsaved changes asks first; "Keep editing" keeps them.
  await page.getByRole('button', { name: 'Import URDF…' }).click();
  const confirm = page.getByRole('dialog', { name: 'Discard your changes?' });
  await expect(confirm).toBeVisible();
  await confirm.getByRole('button', { name: 'Keep editing' }).click();
  await expect(confirm).toHaveCount(0);
  await expect(page.locator('#ed-start-from')).toHaveValue('urdf');

  // Discarding goes on: the SCARA fixture (4 moving joints, 2 fixed).
  const chooser2 = page.waitForEvent('filechooser');
  await page.getByRole('button', { name: 'Import URDF…' }).click();
  await page.getByRole('dialog', { name: 'Discard your changes?' }).getByRole('button', { name: 'Discard changes' }).click();
  await (await chooser2).setFiles(`${URDF_DIR}scara.urdf`);
  await expect(page.locator('.ed-status')).toContainText('Imported scara.urdf: 4 moving joints');
  await expect(rows(page)).toHaveCount(6);
  await expect.poll(async () => (await drawn(page)).joints.map((j) => j.tag)).toEqual(['J1', 'J2', 'J3', 'J4']);

  // Picking a preset over unsaved changes asks too.
  await page.locator('#ed-start-from').selectOption('builtin:planar_3dof');
  await page.getByRole('dialog', { name: 'Discard your changes?' }).getByRole('button', { name: 'Keep editing' }).click();
  await expect(page.locator('#ed-start-from')).toHaveValue('urdf');
  await expect(rows(page)).toHaveCount(6);

  // Leaving the page with unsaved changes asks the browser to confirm.
  let asked = '';
  page.on('dialog', async (d) => {
    asked = d.type();
    await d.dismiss();
  });
  await page.close({ runBeforeUnload: true });
  await expect.poll(() => asked).toBe('beforeunload');
  expect(errors).toEqual([]);
});
