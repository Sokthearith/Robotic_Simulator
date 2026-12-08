/**
 * Phase 7 (ADR-0021, ADR-0022; Done-when B): a URDF with STL and OBJ meshes and a
 * mimic gripper imports, and the simulator draws it.
 *
 * The URDF and its mesh files are the backend's test fixtures
 * (backend/tests/data/urdf/mesh_gripper.urdf, backend/tests/data/meshes/). The
 * import converts the meshes to GLB in the backend's user folder
 * (ROBOTIC_SIMULATOR_HOME, else ~/.robotic_simulator) under
 * robots/meshes/e2e_mesh_gripper/; the robot is saved there as
 * e2e_mesh_gripper and deleted at the end (its few small GLBs stay, and the
 * next run overwrites them).
 */
import { readFileSync } from 'node:fs';
import { expect, test } from '@playwright/test';

const DATA = new URL('../../../backend/tests/data/', import.meta.url);
const NAME = 'e2e_mesh_gripper';
const MESH_FILES = ['column_binary.stl', 'bar_ascii.stl', 'finger.obj'];

test.afterAll(async ({ request }) => {
  await request.delete(`/api/editor/robots/${NAME}`);
});

test('a URDF with STL and OBJ meshes and a mimic gripper imports and draws', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  const urdf = readFileSync(new URL('urdf/mesh_gripper.urdf', DATA), 'utf-8').replace(
    '<robot name="mesh_gripper">',
    `<robot name="${NAME}">`,
  );
  const meshes = Object.fromEntries(
    MESH_FILES.map((f) => [f, readFileSync(new URL(`meshes/${f}`, DATA)).toString('base64')]),
  );
  const imported = await page.request.post('/api/editor/urdf/import', { data: { urdf, meshes } });
  expect(imported.status()).toBe(200);
  const result = (await imported.json()) as { robot: Record<string, unknown>; meshes: string[]; warnings: string[] };
  expect(result.meshes.sort()).toEqual([
    `meshes/${NAME}/bar_ascii.glb`,
    `meshes/${NAME}/column_binary.glb`,
    `meshes/${NAME}/finger.glb`,
  ]);
  expect(result.warnings.filter((w) => w.includes('bounding') || w.includes('capsule'))).toHaveLength(4);
  const saved = await page.request.put(`/api/editor/robots/${NAME}`, { data: { robot: result.robot } });
  expect(saved.ok()).toBe(true);

  // Shoulder 0°, left finger open 20 mm: the right finger mimics it (-20 mm).
  await page.goto(`/?robot=${NAME}&q=0,20`);
  const drawn = () => page.evaluate(() => window.__robotMeshes!());
  await expect
    .poll(async () => (await drawn()).map((m) => m.state), { timeout: 15_000 })
    .toEqual(['loaded', 'loaded', 'loaded', 'loaded']);
  const byLink = Object.fromEntries((await drawn()).map((m) => [m.link, m.box!]));

  // The STL column stands 200 mm tall on the floor (Z-up after the GLB's Y-up turn).
  const column = byLink['base']!;
  expect(column.min[2]).toBeCloseTo(0, 4);
  expect(column.max[2]).toBeCloseTo(0.2, 4);
  // The ASCII STL bar lies along +x from the shoulder, 220 mm up.
  const bar = byLink['arm']!;
  expect(bar.max[0] - bar.min[0]).toBeCloseTo(0.2, 4);
  expect((bar.max[2] + bar.min[2]) / 2).toBeCloseTo(0.22, 4);
  // The OBJ fingers: left at +y (20 mm + 20 mm open), right mirrored by the mimic joint.
  const left = byLink['finger_l']!;
  const right = byLink['finger_r']!;
  expect((left.max[1] + left.min[1]) / 2).toBeCloseTo(0.04, 4);
  expect((right.max[1] + right.min[1]) / 2).toBeCloseTo(-0.04, 4);

  // Collision checks use the fitted capsules: clear at this pose.
  await expect(page.locator('#hud-coll')).toHaveText(/Clear/);
  expect(errors).toEqual([]);
});
