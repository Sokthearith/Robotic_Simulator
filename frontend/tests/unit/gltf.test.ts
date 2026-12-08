/**
 * GLB meshes in the viewer (P6-T5, ADR-0018): loading, the Y-up → Z-up turn,
 * the cache, and how `buildRobot` draws a mesh link (its collision primitives
 * while it loads or if it fails, never a collision shape itself).
 *
 * The demo files are robots/meshes/demo/*.glb (tools/make_glb.py).
 */
import { readFileSync } from 'node:fs';
import * as THREE from 'three';
import { describe, expect, it, vi } from 'vitest';
import type { PartData } from '../../src/collision/interference';
import { InterferenceChecker } from '../../src/collision/interference';
import type { RobotModelJson, ShapeJson } from '../../src/robots/description';
import { checkerOptions } from '../../src/robots/description';
import { buildRobot, meshInfo } from '../../src/viewer/buildRobot';
import { GltfCache, explainLoadError, parseGlb, scaleVector } from '../../src/viewer/gltf';

function demo(name: string): ArrayBuffer {
  const bytes = readFileSync(new URL(`../../../robots/meshes/demo/${name}`, import.meta.url));
  return bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer;
}

function fixture(name: string): RobotModelJson {
  return JSON.parse(readFileSync(new URL(`../fixtures/robots/${name}.json`, import.meta.url), 'utf-8')) as RobotModelJson;
}

/** A GLB of `n` triangles (positions only), for the size test. */
function glb(n: number): ArrayBuffer {
  const positions = new Float32Array(n * 9);
  for (let i = 0; i < n; i++) {
    const x = (i % 1000) / 1000;
    const y = Math.floor(i / 1000) / 1000;
    positions.set([x, y, 0, x + 0.001, y, 0, x, y + 0.001, 0.001], i * 9);
  }
  const bin = new Uint8Array(positions.buffer);
  const doc = {
    asset: { version: '2.0' },
    scene: 0,
    scenes: [{ nodes: [0] }],
    nodes: [{ mesh: 0 }],
    meshes: [{ primitives: [{ attributes: { POSITION: 0 } }] }],
    buffers: [{ byteLength: bin.byteLength }],
    bufferViews: [{ buffer: 0, byteOffset: 0, byteLength: bin.byteLength }],
    accessors: [{ bufferView: 0, componentType: 5126, count: n * 3, type: 'VEC3', min: [0, 0, 0], max: [1, 1, 0.001] }],
  };
  let json = new TextEncoder().encode(JSON.stringify(doc));
  const pad = (4 - (json.length % 4)) % 4;
  json = new Uint8Array([...json, ...new Array<number>(pad).fill(0x20)]);
  const out = new Uint8Array(12 + 8 + json.length + 8 + bin.byteLength);
  const view = new DataView(out.buffer);
  view.setUint32(0, 0x46546c67, true); // "glTF"
  view.setUint32(4, 2, true);
  view.setUint32(8, out.length, true);
  view.setUint32(12, json.length, true);
  view.setUint32(16, 0x4e4f534a, true); // "JSON"
  out.set(json, 20);
  view.setUint32(20 + json.length, bin.byteLength, true);
  view.setUint32(24 + json.length, 0x004e4942, true); // "BIN\0"
  out.set(bin, 28 + json.length);
  return out.buffer;
}

function boxOf(obj: THREE.Object3D): THREE.Box3 {
  obj.updateWorldMatrix(true, true);
  return new THREE.Box3().setFromObject(obj, true);
}

describe('loading a GLB', () => {
  it('turns glTF Y-up into the model Z-up', async () => {
    const box = boxOf(await parseGlb(demo('column.glb')));
    // the column is 0.2 m tall along glTF +y: in the model it stands along +z
    expect(box.max.z - box.min.z).toBeCloseTo(0.2, 6);
    expect(box.min.z).toBeCloseTo(0, 6);
    expect(box.max.x - box.min.x).toBeCloseTo(0.06, 6);
    expect(box.max.y - box.min.y).toBeCloseTo(0.06, 6);
  });

  it('a link plate lies flat, its length along +x and its thickness along z', async () => {
    const box = boxOf(await parseGlb(demo('upper_arm.glb')));
    expect([box.min.x, box.max.x]).toEqual([expect.closeTo(-0.04, 6), expect.closeTo(0.33, 6)]);
    expect(box.max.z - box.min.z).toBeCloseTo(0.03, 6);
  });

  it('parses a 1 MB GLB in under a second', async () => {
    const bytes = glb(40_000);
    expect(bytes.byteLength).toBeGreaterThan(1_000_000);
    const t0 = performance.now();
    const scene = await parseGlb(bytes);
    expect(performance.now() - t0).toBeLessThan(1000);
    let triangles = 0;
    scene.traverse((o) => {
      const m = o as THREE.Mesh;
      if (m.isMesh) triangles += m.geometry.getAttribute('position').count / 3;
    });
    expect(triangles).toBe(40_000);
  });

  it('says in plain words when a file is not a GLB', async () => {
    const err = await parseGlb(new TextEncoder().encode('hello, not a mesh').buffer).catch((e: unknown) => e);
    expect(explainLoadError(err)).toMatch(/isn't a valid GLB file/);
  });

  it('caches each file once, shares its geometry, and tries a failed file again', async () => {
    const fetchFile = vi.fn(async (url: string) => {
      if (url.endsWith('broken.glb')) throw new Error('the server answered 404');
      return demo('column.glb');
    });
    const cache = new GltfCache(fetchFile);
    const [a, b] = await Promise.all([cache.instance('/m/column.glb'), cache.instance('/m/column.glb')]);
    expect(fetchFile).toHaveBeenCalledTimes(1);
    expect(a).not.toBe(b);
    const geometry = (o: THREE.Object3D) => (o.getObjectByProperty('isMesh', true) as THREE.Mesh).geometry;
    expect(geometry(a)).toBe(geometry(b));
    await expect(cache.instance('/m/broken.glb')).rejects.toThrow('404');
    await expect(cache.instance('/m/broken.glb')).rejects.toThrow('404');
    expect(fetchFile).toHaveBeenCalledTimes(3);
  });

  it('reads scale as one factor or per axis', () => {
    expect(scaleVector(0.001).toArray()).toEqual([0.001, 0.001, 0.001]);
    expect(scaleVector([1, 2, 3]).toArray()).toEqual([1, 2, 3]);
  });
});

// ---- a robot with a mesh link ---------------------------------------------------
const PLATE_BOX: ShapeJson = {
  shape: 'box',
  name: 'upper box',
  params: { size: [0.37, 0.08, 0.03] },
  origin: { xyz: [0.145, 0, 0], rpy: [0, 0, 0] },
  material: null,
  collide: true,
};

/** two_link_arm with its upper plate drawn by a GLB, and a box for collisions. */
function meshArm(uri = 'meshes/demo/upper_arm.glb'): RobotModelJson {
  const model = fixture('two_link_arm');
  const upper = model.links.find((l) => l.name === 'upper_link')!;
  const plate = upper.visuals[0]!;
  upper.visuals = [
    {
      shape: 'mesh',
      name: 'upper mesh',
      params: { uri, scale: [1, 1, 1] },
      origin: plate.origin,
      material: null,
      collide: false,
    },
  ];
  upper.collisions = [PLATE_BOX];
  return model;
}

/** A cache whose files arrive when the test says so. */
function controlledCache() {
  const pending: { url: string; resolve: (b: ArrayBuffer) => void; reject: (e: Error) => void }[] = [];
  const cache = new GltfCache(
    (url) =>
      new Promise<ArrayBuffer>((resolve, reject) => {
        pending.push({ url, resolve, reject });
      }),
  );
  return { cache, pending };
}

function standIn(root: THREE.Object3D): THREE.Mesh {
  return root.getObjectByName('upper box') as THREE.Mesh;
}

describe('buildRobot with a GLB mesh', () => {
  it('asks the backend for the file next to the robot', async () => {
    const { cache, pending } = controlledCache();
    buildRobot(meshArm(), { meshes: cache });
    await Promise.resolve();
    expect(pending.map((p) => p.url)).toEqual(['/api/robots/two_link_arm/meshes/demo/upper_arm.glb']);
  });

  it('draws the collision primitives while loading, then the mesh in their place', async () => {
    const { cache, pending } = controlledCache();
    const rig = buildRobot(meshArm(), { meshes: cache });
    expect(standIn(rig.root).visible).toBe(true);
    await Promise.resolve();
    pending[0]!.resolve(demo('upper_arm.glb'));
    expect(await rig.meshes).toEqual([]);
    expect(standIn(rig.root).visible).toBe(false);
    const holder = rig.root.getObjectByName('upper mesh')!;
    expect(holder.userData['state']).toBe('loaded');
    // The plate lies along the link's +x, as the hull it replaces (Z-up, in the link frame)
    const link = rig.links['upper_link']!;
    const box = boxOf(holder).applyMatrix4(link.matrixWorld.clone().invert());
    expect(box.min.x).toBeCloseTo(-0.04, 5);
    expect(box.max.x).toBeCloseTo(0.33, 5);
    expect(box.max.z - box.min.z).toBeCloseTo(0.03, 5);
  });

  it('keeps the primitives and says why when the file fails', async () => {
    const { cache, pending } = controlledCache();
    const rig = buildRobot(meshArm('meshes/demo/missing.glb'), { meshes: cache });
    await Promise.resolve();
    pending[0]!.reject(new Error("robot 'two_link_arm' has no mesh meshes/demo/missing.glb"));
    const [problem] = await rig.meshes;
    expect(problem).toBe(
      "Link 'upper_link': the mesh meshes/demo/missing.glb couldn't be loaded: robot 'two_link_arm' has no mesh" +
        ' meshes/demo/missing.glb. The link is drawn without it: its collision shapes are drawn instead.',
    );
    expect(standIn(rig.root).visible).toBe(true);
    expect(rig.root.getObjectByName('upper mesh')!.userData['state']).toBe('failed');
  });

  it('never gives a mesh a collision shape: the checker sees the primitives only', async () => {
    const { cache, pending } = controlledCache();
    const model = meshArm();
    const rig = buildRobot(model, { meshes: cache });
    await Promise.resolve();
    pending[0]!.resolve(demo('upper_arm.glb'));
    await rig.meshes;
    const checker = new InterferenceChecker(rig.root, checkerOptions(model));
    const names = checker.parts.map((p) => p.name);
    expect(names).toContain('upper box');
    expect(names).not.toContain('upper mesh');
    rig.root.traverse((o) => {
      if (o.name === 'upper_arm') expect((o.userData as Partial<PartData>).shape).toBeUndefined();
    });
  });

  it('a mesh that arrives late takes the material the robot was given meanwhile (the ghost)', async () => {
    const { cache, pending } = controlledCache();
    const rig = buildRobot(meshArm(), { meshes: cache });
    const glass = new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.3 });
    rig.root.traverse((o) => {
      const m = o as THREE.Mesh;
      if (!m.isMesh) return;
      m.material = glass;
      m.castShadow = false;
      m.userData = { ghost: true };
    });
    await Promise.resolve();
    pending[0]!.resolve(demo('upper_arm.glb'));
    await rig.meshes;
    const meshes: THREE.Mesh[] = [];
    rig.root.getObjectByName('upper mesh')!.traverse((o) => {
      if ((o as THREE.Mesh).isMesh) meshes.push(o as THREE.Mesh);
    });
    expect(meshes.length).toBeGreaterThan(0);
    for (const m of meshes) {
      expect(m.material).toBe(glass);
      expect(m.castShadow).toBe(false);
      expect(m.userData).toEqual({ ghost: true });
    }
  });

  it('keeps the file colours when the shape names no material', async () => {
    const { cache, pending } = controlledCache();
    const rig = buildRobot(meshArm(), { meshes: cache });
    await Promise.resolve();
    pending[0]!.resolve(demo('upper_arm.glb'));
    await rig.meshes;
    const mesh = rig.root.getObjectByName('upper mesh')!.getObjectByProperty('isMesh', true) as THREE.Mesh;
    expect((mesh.material as THREE.MeshStandardMaterial).color.getHexString()).not.toBe('94a3b8');
    expect(mesh.castShadow).toBe(true);
  });

  it('a robot without meshes is built as before and settles at once', async () => {
    const fetchFile = vi.fn();
    const rig = buildRobot(fixture('two_link_arm'), { meshes: new GltfCache(fetchFile) });
    expect(await rig.meshes).toEqual([]);
    expect(fetchFile).not.toHaveBeenCalled();
  });

  it('lists the meshes drawn in a scene for Playwright, in the robot frame', async () => {
    const { cache, pending } = controlledCache();
    const rig = buildRobot(meshArm(), { meshes: cache });
    const scene = new THREE.Scene();
    scene.add(rig.root);
    expect(meshInfo().filter((m) => m.robot === 'two_link_arm')).toEqual([
      { robot: 'two_link_arm', link: 'upper_link', uri: 'meshes/demo/upper_arm.glb', state: 'loading', box: null },
    ]);
    await Promise.resolve();
    pending[0]!.resolve(demo('upper_arm.glb'));
    await rig.meshes;
    const [info] = meshInfo().filter((m) => m.robot === 'two_link_arm');
    expect(info!.state).toBe('loaded');
    expect(info!.box!.max[2] - info!.box!.min[2]).toBeCloseTo(0.03, 5); // thickness along model z
    scene.remove(rig.root);
    expect(meshInfo().filter((m) => m.robot === 'two_link_arm')).toEqual([]);
  });
});
