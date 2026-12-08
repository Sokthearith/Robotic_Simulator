/**
 * The kinematic diagram (P6-T8, docs/PLAN-phase-6.md Step 4): side, front and
 * top views drawn from the backend's frames, the textbook symbol for each
 * joint type and axis, the shared selection both ways, the frames table, and
 * axe 0 violations.
 *
 * The joint table (P6-T7) is built at the same time, so this spec drives the
 * editor's state itself: it mounts the diagram on `#editor-diagram` with a
 * fresh `EditorState` (`src/editor/selection.ts`), gives it a built-in robot
 * as the draft and selects joints through `state.selection`, as the table
 * will.
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';
import type { EditorPreview } from '../../src/api/messages';
import type { EditorState } from '../../src/editor/selection';

declare global {
  interface Window {
    __kd: { state: EditorState; previewDraft: (draft: unknown, q?: number[]) => Promise<EditorPreview> };
  }
}

async function axe(page: Page): Promise<void> {
  const result = await new AxeBuilder({ page }).analyze();
  await page.bringToFront(); // axe leaves the page in the background (see wizard-jog.spec.ts)
  expect(result.violations.map((v) => `${v.id}: ${v.help} (${v.nodes.map((n) => n.target).join(', ')})`)).toEqual([]);
}

/**
 * Open the Diagram tab and mount the diagram there on a fresh state, with
 * `robot`'s file as the draft. With `fetchPreview` the diagram asks
 * `POST /api/editor/preview` itself; otherwise the test does and sets
 * `state.preview`, as the table will.
 */
async function mountWith(page: Page, robot: string, fetchPreview: boolean, hash = 'diagram', query = ''): Promise<void> {
  await page.goto(`/editor.html${query}#${hash}`);
  await expect(page.getByRole('tab', { name: 'Diagram' })).toBeVisible();
  // A string, so the browser (through Vite) resolves the imports, not the test runner.
  await page.evaluate(`(async () => {
    const { mountDiagram } = await import('/src/editor/diagram/index.ts');
    const { createEditorState } = await import('/src/editor/selection.ts');
    const { previewDraft } = await import('/src/api/rest.ts');
    const state = createEditorState();
    window.__kd = { state, previewDraft };
    mountDiagram(document.getElementById('editor-diagram'), state, { fetchPreview: ${fetchPreview} });
    const draft = (await (await fetch('/api/editor/robots/${robot}/draft')).json()).robot;
    state.draft.set(draft);
    if (!${fetchPreview}) state.preview.set(await previewDraft(draft));
  })()`);
}

const view = (page: Page, name: string) => page.locator(`svg[data-view="${name}"]`);
const joint = (page: Page, viewName: string, name: string) => view(page, viewName).locator(`.kd-joint[data-joint="${name}"]`);

function trackErrors(page: Page): string[] {
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  page.on('console', (msg) => {
    if (msg.type() === 'error') errors.push(msg.text());
  });
  return errors;
}

test('draws each joint type with its symbol, in three views, from the backend frames', async ({ page }) => {
  const errors = trackErrors(page);
  const previews: string[] = [];
  page.on('request', (req) => {
    if (req.url().endsWith('/api/editor/preview')) previews.push(req.method());
  });

  // SCARA: three revolute joints about z and a prismatic quill along -z.
  await mountWith(page, 'scara', true);
  const diagram = page.locator('#editor-diagram');
  await expect(diagram.getByRole('heading', { name: 'Kinematic diagram' })).toBeVisible();
  for (const name of ['side', 'front', 'top']) await expect(view(page, name).locator('.kd-joint')).toHaveCount(4);
  expect(previews).toContain('POST');
  await expect(diagram.getByRole('status')).toHaveText(/4 joints \(3 revolute, 1 prismatic\)/);
  await expect(diagram.getByRole('img', { name: /Side view of the robot \(x to the right, z up\)/ })).toBeVisible();
  await expect(diagram.getByRole('img', { name: /Front view/ })).toBeVisible();
  await expect(diagram.getByRole('img', { name: /Top view/ })).toBeVisible();

  // A vertical revolute axis: a cylinder from the side, a circle with a dot from the top.
  await expect(joint(page, 'side', 'base_yaw')).toHaveAttribute('data-symbol', 'cylinder');
  await expect(joint(page, 'front', 'elbow_yaw')).toHaveAttribute('data-symbol', 'cylinder');
  await expect(joint(page, 'top', 'base_yaw')).toHaveAttribute('data-symbol', 'circle-dot');
  await expect(joint(page, 'top', 'tool_roll')).toHaveAttribute('data-symbol', 'circle-dot');
  // The prismatic quill: a sleeve from the side, a square box from the top.
  await expect(joint(page, 'side', 'z_stroke')).toHaveAttribute('data-symbol', 'sleeve');
  await expect(joint(page, 'side', 'z_stroke')).toHaveAttribute('data-kind', 'prismatic');
  await expect(joint(page, 'top', 'z_stroke')).toHaveAttribute('data-symbol', 'sleeve-end');
  await expect(joint(page, 'side', 'z_stroke').locator('.kd-rod')).toHaveCount(1);
  // The hatched base and the gripper.
  await expect(view(page, 'side').locator('.kd-base')).toHaveAttribute('data-symbol', 'base-ground');
  await expect(view(page, 'top').locator('.kd-base')).toHaveAttribute('data-symbol', 'base-plate');
  await expect(view(page, 'side').locator('.kd-base .kd-hatch')).toHaveCount(6);
  await expect(view(page, 'side').locator('.kd-toolmark[data-tool="tool"]')).toHaveAttribute('data-symbol', 'gripper');
  // Labels: the textbook joint variables.
  await expect(view(page, 'side').locator('.kd-label')).toHaveText(['θ1', 'θ2', 'd3', 'θ4']);

  // The drawn joints sit where the backend's frames put them: the side view's
  // x follows world x, its y the height, one scale for all views.
  const preview = await page.evaluate(() => window.__kd.state.preview.get()!);
  const zStroke = preview.joints.find((j) => j.name === 'z_stroke')!;
  const elbow = preview.joints.find((j) => j.name === 'elbow_yaw')!;
  const y = async (v: string, name: string): Promise<number> => Number(await joint(page, v, name).getAttribute('data-y'));
  const x = async (v: string, name: string): Promise<number> => Number(await joint(page, v, name).getAttribute('data-x'));
  const scale = ((await y('side', 'elbow_yaw')) - (await y('side', 'z_stroke'))) / (zStroke.origin[2] - elbow.origin[2]);
  expect(scale).toBeGreaterThan(0);
  expect((await x('front', 'z_stroke')) - (await x('front', 'elbow_yaw'))).toBeCloseTo(scale * (zStroke.origin[1] - elbow.origin[1]), 2);
  expect((await y('top', 'elbow_yaw')) - (await y('top', 'z_stroke'))).toBeCloseTo(scale * (zStroke.origin[1] - elbow.origin[1]), 2);

  // The frames table: base, four joints, the tool.
  const table = diagram.getByRole('table', { name: /Joint frames in the base frame/ });
  await expect(table.locator('tbody tr')).toHaveCount(6);
  await expect(table.locator('tr[data-joint="z_stroke"]')).toContainText('prismatic (slides)');
  await expect(table.locator('tr[data-joint="z_stroke"]')).toContainText('−z');
  await expect(table.locator('tr[data-joint="elbow_yaw"] td').nth(2)).toHaveText('-350.0');
  await expect(table.getByRole('rowheader', { name: 'Base (base)' })).toBeVisible();
  await expect(table.getByRole('rowheader', { name: 'Tool (tool)' })).toBeVisible();
  for (const button of await table.getByRole('button').all()) {
    expect((await button.boundingBox())!.height).toBeGreaterThanOrEqual(44);
  }

  // A 6-axis arm: pitch axes along y are circles from the side and cylinders from the top.
  await mountWith(page, 'articulated', false);
  for (const name of ['side', 'front', 'top']) await expect(view(page, name).locator('.kd-joint')).toHaveCount(6);
  await expect(joint(page, 'side', 'shoulder_pitch')).toHaveAttribute('data-symbol', 'circle-dot');
  await expect(joint(page, 'side', 'elbow_pitch')).toHaveAttribute('data-symbol', 'circle-dot');
  await expect(joint(page, 'side', 'forearm_roll')).toHaveAttribute('data-symbol', 'cylinder');
  await expect(joint(page, 'top', 'shoulder_pitch')).toHaveAttribute('data-symbol', 'cylinder');
  await expect(joint(page, 'front', 'shoulder_pitch')).toHaveAttribute('data-symbol', 'cylinder');
  await expect(view(page, 'side').locator('.kd-label')).toHaveText(['θ1', 'θ2', 'θ3', 'θ4', 'θ5', 'θ6']);

  expect(errors).toEqual([]);
});

test('the shared selection: picked elsewhere it is highlighted here, picked here it is shared', async ({ page }) => {
  const errors = trackErrors(page);
  await mountWith(page, 'scara', false);
  await expect(view(page, 'side').locator('.kd-joint')).toHaveCount(4);
  const table = page.getByRole('table', { name: /Joint frames/ });

  // The table (P6-T7) selects a joint: every view highlights it, nothing else.
  await page.evaluate(() => window.__kd.state.selection.set({ name: 'elbow_yaw', source: 'table' }));
  for (const name of ['side', 'front', 'top']) {
    await expect(joint(page, name, 'elbow_yaw')).toHaveClass(/is-selected/);
    await expect(joint(page, name, 'base_yaw')).not.toHaveClass(/is-selected/);
    await expect(view(page, name).locator('.kd-label.is-selected')).toHaveText('θ2');
  }
  await expect(view(page, 'side').locator('.kd-joint.is-selected')).toHaveCount(1);
  await expect(table.getByRole('button', { name: 'θ2 elbow_yaw' })).toHaveAttribute('aria-pressed', 'true');
  await expect(table.locator('tr.is-selected')).toHaveCount(1);
  // The highlight is visible: the halo shows, in the primary colour.
  const halo = joint(page, 'top', 'elbow_yaw').locator('.kd-halo');
  await expect(halo).toHaveCSS('opacity', '1');
  await expect(joint(page, 'top', 'base_yaw').locator('.kd-halo')).toHaveCSS('opacity', '0');

  // A click on a joint in a drawing selects it for every view.
  await joint(page, 'side', 'z_stroke').click();
  expect(await page.evaluate(() => window.__kd.state.selection.get())).toEqual({ name: 'z_stroke', source: 'diagram' });
  await expect(joint(page, 'top', 'z_stroke')).toHaveClass(/is-selected/);
  await expect(joint(page, 'top', 'elbow_yaw')).not.toHaveClass(/is-selected/);

  // The keyboard: a joint's button in the table.
  const roll = table.getByRole('button', { name: 'θ4 tool_roll' });
  await roll.focus();
  await page.keyboard.press('Enter');
  expect(await page.evaluate(() => window.__kd.state.selection.get())).toEqual({ name: 'tool_roll', source: 'diagram' });
  await expect(roll).toHaveAttribute('aria-pressed', 'true');

  // A new pose redraws at once (< 150 ms), keeps the selection and the focus.
  const ms = await page.evaluate(async () => {
    const { state, previewDraft } = window.__kd;
    const next = await previewDraft(state.draft.get(), [0.6, -0.9, 0.05, 0]);
    const t0 = performance.now();
    state.preview.set(next);
    return performance.now() - t0;
  });
  expect(ms).toBeLessThan(150);
  await expect(roll).toBeFocused();
  await expect(roll).toHaveAttribute('aria-pressed', 'true');
  await expect(joint(page, 'side', 'tool_roll')).toHaveClass(/is-selected/);

  // Clearing the selection clears the highlight.
  await page.evaluate(() => window.__kd.state.selection.set(null));
  await expect(page.locator('#editor-diagram .is-selected')).toHaveCount(0);

  // A draft with problems keeps the last good drawing and says why, in plain words.
  await page.evaluate(() =>
    window.__kd.state.preview.set({
      frames: [],
      joints: [],
      dh_frames: [],
      problems: [{ path: 'joints[1].limits.lower', message: 'lower is above upper' }],
      warnings: [],
    }),
  );
  await expect(page.locator('#editor-diagram').getByRole('status')).toHaveText(/doesn’t load yet.*lower is above upper \(joints\[1\]\.limits\.lower\)/);
  await expect(view(page, 'side').locator('.kd-joint')).toHaveCount(4);

  expect(errors).toEqual([]);
});

test('the diagram passes axe in the dark and the light theme', async ({ page }) => {
  await mountWith(page, 'articulated', false);
  await expect(view(page, 'top').locator('.kd-joint')).toHaveCount(6);
  await page.evaluate(() => window.__kd.state.selection.set({ name: 'elbow_pitch', source: 'table' }));
  await axe(page);

  await mountWith(page, 'scara', true, 'diagram', '?theme=light');
  await expect(page.locator('html')).toHaveClass(/light/);
  await expect(view(page, 'side').locator('.kd-joint')).toHaveCount(4);
  await page.evaluate(() => window.__kd.state.selection.set({ name: 'z_stroke', source: 'table' }));
  await axe(page);
});
