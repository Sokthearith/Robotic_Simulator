/**
 * GLB meshes in the 3D view (P6-T5, docs/PLAN-phase-6.md Done-when 3).
 *
 * The robot model the page fetches is two_link_arm with two links drawn by the
 * demo GLB files (robots/meshes/demo/, tools/make_glb.py), which the real
 * backend serves from /api/robots/two_link_arm/meshes/…. The backend session
 * still runs the robot file as it is: meshes are drawn only.
 */
import { expect, test, type Page } from '@playwright/test';

type Shape = Record<string, unknown> & { name?: string; shape: string };
type Link = { name: string; visuals: Shape[]; collisions: Shape[] };

/** Serve two_link_arm's model with `edit` applied to it. */
async function withMeshes(page: Page, edit: (links: Link[]) => void): Promise<void> {
  await page.route('**/api/robots/two_link_arm', async (route) => {
    const reply = await route.fetch();
    const model = (await reply.json()) as { links: Link[] };
    edit(model.links);
    await route.fulfill({ response: reply, json: model });
  });
}

function mesh(name: string, uri: string, xyz: number[] = [0, 0, 0]): Shape {
  return {
    shape: 'mesh',
    name,
    params: { uri, scale: [1, 1, 1] },
    origin: { xyz, rpy: [0, 0, 0] },
    material: null,
    collide: false,
  };
}

const meshes = (page: Page) => page.evaluate(() => window.__robotMeshes!());

test('a robot drawn with GLB meshes loads them, Z-up, and keeps its primitive collisions', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  const glbs: string[] = [];
  page.on('response', (r) => {
    if (r.url().endsWith('.glb')) glbs.push(`${r.status()} ${r.headers()['content-type']} ${new URL(r.url()).pathname}`);
  });
  await withMeshes(page, (links) => {
    const base = links.find((l) => l.name === 'base')!;
    base.visuals.push(mesh('marker column', 'meshes/demo/column.glb', [0.15, 0, 0]));
    const upper = links.find((l) => l.name === 'upper_link')!;
    const plate = upper.visuals[0]!;
    upper.collisions = [{ ...plate, collide: true }];
    upper.visuals = [{ ...mesh('upper mesh', 'meshes/demo/upper_arm.glb'), origin: plate['origin'] }];
  });

  await page.goto('/?robot=two_link_arm&q=0,0');
  await expect
    .poll(async () => (await meshes(page)).map((m) => m.state).sort(), { timeout: 10_000 })
    .toEqual(['loaded', 'loaded']);
  const byName = Object.fromEntries((await meshes(page)).map((m) => [m.uri, m]));
  const column = byName['meshes/demo/column.glb']!.box!;
  // 0.2 m tall along glTF +y: in the robot frame it stands along +z, on top of the base frame
  expect(column.max[2] - column.min[2]).toBeCloseTo(0.2, 4);
  expect(column.max[0] - column.min[0]).toBeCloseTo(0.06, 4);
  expect(column.min[0]).toBeCloseTo(0.12, 4);
  const plate = byName['meshes/demo/upper_arm.glb']!.box!;
  expect(plate.max[2] - plate.min[2]).toBeCloseTo(0.03, 4); // the plate lies flat
  expect(plate.max[0] - plate.min[0]).toBeCloseTo(0.37, 3); // along the arm (q = 0: along +x)

  expect(glbs.sort()).toEqual([
    '200 model/gltf-binary /api/robots/two_link_arm/meshes/demo/column.glb',
    '200 model/gltf-binary /api/robots/two_link_arm/meshes/demo/upper_arm.glb',
  ]);
  // Collisions use the primitives: still clear at the home pose, no warning shown
  await expect(page.locator('#hud-coll')).toHaveText(/Clear/);
  await expect(page.locator('#toast')).toBeHidden();
  expect(errors).toEqual([]);
});

test('a broken or missing GLB shows its link as primitives, with a plain-words warning', async ({ page }) => {
  await page.route('**/meshes/demo/broken.glb', (route) =>
    route.fulfill({ status: 200, contentType: 'model/gltf-binary', body: 'this is not a GLB file' }),
  );
  await withMeshes(page, (links) => {
    const upper = links.find((l) => l.name === 'upper_link')!;
    const plate = upper.visuals[0]!;
    upper.collisions = [{ ...plate, collide: true }];
    upper.visuals = [{ ...mesh('upper mesh', 'meshes/demo/missing.glb'), origin: plate['origin'] }];
    const fore = links.find((l) => l.name === 'fore_link')!;
    fore.collisions = fore.visuals.map((v) => ({ ...v, collide: true }));
    fore.visuals = [mesh('fore mesh', 'meshes/demo/broken.glb')];
  });

  await page.goto('/?robot=two_link_arm');
  await expect.poll(async () => (await meshes(page)).map((m) => m.state), { timeout: 10_000 }).toEqual(['failed', 'failed']);
  const toast = page.locator('#toast');
  await expect(toast).toBeVisible();
  await expect(toast).toContainText(
    "Link 'upper_link': the mesh meshes/demo/missing.glb couldn't be loaded: robot 'two_link_arm' has no mesh meshes/demo/missing.glb",
  );
  await expect(toast).toContainText(
    "Link 'fore_link': the mesh meshes/demo/broken.glb couldn't be loaded: it isn't a valid GLB file",
  );
  await expect(toast).toContainText('its collision shapes are drawn instead');
  await expect(page.locator('#hud-coll')).toHaveText(/Clear/);
});
