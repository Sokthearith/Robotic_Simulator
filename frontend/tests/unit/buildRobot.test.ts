/**
 * Phase 1.5 Step 3: the generic builder draws robots from their description.
 *
 * The models are the served JSON of robots/*.yaml
 * (tests/fixtures/robots, written by tools/make_robot_fixtures.py). For the
 * two v4 robots, every part must match the v4 rig recorded in
 * backend/tests/golden/v4_parts.json: same name, shape and world pose, so the
 * interference checker gives the same results.
 */
import { readFileSync } from 'node:fs';
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import type { PartData } from '../../src/collision/interference';
import { InterferenceChecker } from '../../src/collision/interference';
import type { PartShape } from '../../src/collision/shapes';
import { makeHull, sampleShape } from '../../src/collision/shapes';
import type { RobotModelJson } from '../../src/robots/description';
import { checkerOptions, fromSi, movingJoints, toSi } from '../../src/robots/description';
import { applyOrigin, buildRobot } from '../../src/viewer/buildRobot';
import type { V4Part } from './golden';
import { V4_ROBOTS, golden, v4Parts } from './golden';

function fixture(name: string): RobotModelJson {
  return JSON.parse(
    readFileSync(new URL(`../fixtures/robots/${name}.json`, import.meta.url), 'utf-8'),
  ) as RobotModelJson;
}

function parts(root: THREE.Object3D): (THREE.Mesh & { userData: PartData })[] {
  const out: (THREE.Mesh & { userData: PartData })[] = [];
  root.traverse((o) => {
    if ((o as THREE.Mesh).isMesh && (o.userData as Partial<PartData>).shape) out.push(o as THREE.Mesh & { userData: PartData });
  });
  return out;
}

/** Deep equality, with numbers equal to `tol` (the robot files round some sums). */
function expectClose(a: unknown, b: unknown, tol = 1e-12, path = ''): void {
  if (typeof a === 'number' && typeof b === 'number') {
    if (Math.abs(a - b) > tol) expect.fail(`${path}: ${a} != ${b}`);
  } else if (a && b && typeof a === 'object' && typeof b === 'object') {
    const keys = new Set([...Object.keys(a), ...Object.keys(b)]);
    for (const k of keys) expectClose((a as Record<string, unknown>)[k], (b as Record<string, unknown>)[k], tol, `${path}.${k}`);
  } else {
    expect(a, path).toEqual(b);
  }
}

function worldSamples(p: THREE.Mesh & { userData: PartData }): THREE.Vector3[] {
  const s = p.userData.shape.samples!;
  const out: THREE.Vector3[] = [];
  for (let i = 0; i < s.length; i += 3) out.push(new THREE.Vector3(s[i], s[i + 1], s[i + 2]).applyMatrix4(p.matrixWorld));
  return out;
}

/** Largest distance from a point of one set to the nearest point of the other. */
function hausdorff(a: THREE.Vector3[], b: THREE.Vector3[]): number {
  const directed = (x: THREE.Vector3[], y: THREE.Vector3[]) => {
    let worst = 0;
    for (const p of x) {
      let best = Infinity;
      for (const r of y) best = Math.min(best, p.distanceToSquared(r));
      worst = Math.max(worst, best);
    }
    return Math.sqrt(worst);
  };
  return Math.max(directed(a, b), directed(b, a));
}

// v4 body ids ('base', 'j1', ...) -> link names.
function legacyBodies(model: RobotModelJson): Record<string, string> {
  const out: Record<string, string> = { base: model.base_link };
  movingJoints(model).forEach((j, k) => (out[`j${k + 1}`] = j.child));
  return out;
}

const V4_PARTS = { articulated: 38, scara: 19 } as const;

/**
 * Parts whose samples differ from v4's by up to half a sample step
 * (SAMPLE_STEP = 12 mm), though the solid is the same. Neither changes a v4
 * self-test count (checked by tests/e2e/selftest.spec.ts).
 */
const KNOWN_SAMPLING_DIFFERENCES: Record<string, string> = {
  // scara.yaml turns the plate 180° about its length; the quill hole's ring
  // has an odd number of samples, so it isn't symmetric under that turn.
  'scara/link 2': 'hole ring turned',
  // v4's height is 0.56 - 0.44 = 0.12000000000000005, one more ring of samples than 0.12.
  'scara/spline nut housing': 'one more sample ring in v4',
};
const HALF_SAMPLE_STEP = 0.006;

/** The analytic shape of a recorded v4 part. */
function v4Shape(s: V4Part['shape']): PartShape {
  switch (s.type) {
    case 'box':
      return { type: 'box', hx: s.size[0] / 2, hy: s.size[1] / 2, hz: s.size[2] / 2 };
    case 'cyl':
      return { type: 'cyl', rTop: s.r_top, rBot: s.r_bottom, hy: s.height / 2, rInner: s.r_inner };
    case 'hull':
      return makeHull(s.r1, s.r2, s.length, s.thickness, s.holes.length ? s.holes : null);
  }
}

/** Where v4 sampled a part at recorded pose `k`, in the Y-up world. */
function v4Samples(part: V4Part, k: number): THREE.Vector3[] {
  const s = sampleShape(v4Shape(part.shape));
  const m = new THREE.Matrix4().fromArray(part.world[k]!);
  const out: THREE.Vector3[] = [];
  for (let i = 0; i < s.length; i += 3) out.push(new THREE.Vector3(s[i], s[i + 1], s[i + 2]).applyMatrix4(m));
  return out;
}

/** A generic part's shape in the recorded v4 format (box sizes sorted: a box may be turned onto its edges). */
function asV4Shape(mesh: THREE.Mesh, data: PartData): Record<string, unknown> {
  const s = data.shape;
  if (s.type === 'box') return { type: 'box', size: [2 * s.hx, 2 * s.hy, 2 * s.hz].sort((u, v) => u - v) };
  if (s.type === 'cyl') {
    const segments = (mesh.geometry as THREE.CylinderGeometry).parameters.radialSegments;
    return { type: 'cyl', r_top: s.rTop, r_bottom: s.rBot, height: 2 * s.hy, r_inner: s.rInner, segments };
  }
  if (s.type === 'hull') return { type: 'hull', r1: s.r1, r2: s.r2, length: s.L, thickness: 2 * s.hz, holes: s.holes ?? [] };
  return { type: s.type };
}

function sortedBox(shape: V4Part['shape']): Record<string, unknown> {
  return shape.type === 'box' ? { ...shape, size: [...shape.size].sort((u, v) => u - v) } : shape;
}

describe.each(V4_ROBOTS)('generic %s rig vs the recorded v4 parts', (robot) => {
  const model = fixture(robot);
  const rig = buildRobot(model);
  const joints = movingJoints(model);
  const ref = v4Parts[robot];

  it('has every v4 part, with the same name, body, shape and material', () => {
    const got = parts(rig.root);
    expect(got.length).toBe(ref.parts.length);
    const bodies = legacyBodies(model);
    got.forEach((p, i) => {
      const r = ref.parts[i]!;
      expect(p.name).toBe(r.name);
      expect(p.userData.body).toBe(bodies[r.body]);
      expect(!p.userData.noCollide).toBe(r.collide);
      // The recorded file rounds lengths to 1e-9 m.
      expectClose(asV4Shape(p, p.userData), sortedBox(r.shape), 1e-9, p.name);
      const mat = p.userData.baseMat as THREE.MeshStandardMaterial;
      expect({ color: `#${mat.color.getHexString(THREE.SRGBColorSpace)}`, metalness: mat.metalness, roughness: mat.roughness }).toEqual(
        r.material,
      );
    });
  });

  it('has the same collision parts as v4', () => {
    expect(new InterferenceChecker(rig.root).parts.length).toBe(V4_PARTS[robot]);
  });

  it('samples every part at the same world points as v4 (4 recorded poses)', () => {
    // The robot files turn some parts by a symmetry of their shape (a box
    // onto its edges, a hull flipped about its length), so mesh matrices may
    // differ. What the interference checker sees are the sample points.
    const got = parts(rig.root);
    let worst = 0;
    let worstKnown = 0;
    ref.poses_ui.forEach((qUi, k) => {
      rig.setJointPositions(toSi(joints, qUi));
      rig.root.updateMatrixWorld(true);
      got.forEach((p, i) => {
        if (p.userData.noCollide) return;
        const d = hausdorff(worldSamples(p), v4Samples(ref.parts[i]!, k));
        if (`${robot}/${p.name}` in KNOWN_SAMPLING_DIFFERENCES) worstKnown = Math.max(worstKnown, d);
        else worst = Math.max(worst, d);
      });
      const tcp = new THREE.Matrix4().fromArray(ref.tcp[k]!);
      expect(rig.tcp.getWorldPosition(new THREE.Vector3()).distanceTo(new THREE.Vector3().setFromMatrixPosition(tcp))).toBeLessThan(1e-8);
    });
    // Part positions in the robot files are written with 6 decimals.
    expect(worst).toBeLessThan(2e-6);
    expect(worstKnown).toBeLessThan(HALF_SAMPLE_STEP);
  });

  it('draws the TCP where the v4 FK puts it (< 0.001 mm)', () => {
    const limits = golden.geometry[robot].joints;
    const cases = golden.robots[robot].fk.filter((c) => c.q_ui.every((v, i) => v >= limits[i]!.min && v <= limits[i]!.max));
    expect(cases.length).toBeGreaterThan(200);
    const p = new THREE.Vector3();
    let worst = 0;
    for (const c of cases) {
      rig.setJointPositions(toSi(joints, c.q_ui));
      rig.root.updateMatrixWorld(true);
      rig.tcp.getWorldPosition(p);
      const e = c.result.ee_pos;
      worst = Math.max(worst, Math.hypot(p.x - e.x, p.y - e.y, p.z - e.z));
    }
    expect(worst * 1000).toBeLessThan(0.001);
  });

  it("starts at v4's home and is collision-free there", () => {
    toSi(joints, golden.geometry[robot].home).forEach((v, i) => expect(model.home[i]).toBeCloseTo(v, 12));
    expect(new InterferenceChecker(buildRobot(model).root).check().hits).toEqual([]);
  });
});

describe('generic joint update', () => {
  it('moves a prismatic joint along its axis (SCARA stroke: +q goes down)', () => {
    const rig = buildRobot(fixture('scara'));
    const at = (q3: number) => {
      rig.setJointPositions([0.3, -0.4, q3, 0.2]);
      rig.root.updateMatrixWorld(true);
      return rig.tcp.getWorldPosition(new THREE.Vector3());
    };
    const d = at(0.05).sub(at(0.25));
    // Y-up scene: 0.2 m of stroke lowers the TCP by 0.2 m.
    expect(d.x).toBeCloseTo(0, 12);
    expect(d.y).toBeCloseTo(0.2, 12);
    expect(d.z).toBeCloseTo(0, 12);
  });

  it('builds a robot it has never seen (two_link_arm) and puts its tip at the FK pose', () => {
    const model = fixture('two_link_arm');
    const rig = buildRobot(model);
    expect(rig.joints.map((j) => j.name)).toEqual(['shoulder', 'elbow']);
    for (const [q1, q2] of [[0, Math.PI / 4], [0.7, -1.2], [-2.0, 2.5]] as const) {
      rig.setJointPositions([q1, q2]);
      rig.root.updateMatrixWorld(true);
      const p = rig.endEffectors.tip!.getWorldPosition(new THREE.Vector3());
      // Z-up: planar arm at 0.12 + 0.03 m height; the scene is Y-up: (x, z, -y).
      const x = 0.3 * Math.cos(q1) + 0.25 * Math.cos(q1 + q2);
      const y = 0.3 * Math.sin(q1) + 0.25 * Math.sin(q1 + q2);
      expect(p.x).toBeCloseTo(x, 12);
      expect(p.y).toBeCloseTo(0.15, 12);
      expect(p.z).toBeCloseTo(-y, 12);
    }
    // The elbow pin has collide: false.
    expect(new InterferenceChecker(rig.root).parts.map((p) => p.name)).toEqual(['pedestal', 'foot', 'upper plate', 'fore plate']);
  });

  it('turns a link frame with the URDF rpy convention, R = Rz(yaw) Ry(pitch) Rx(roll)', () => {
    const o = new THREE.Object3D();
    const [r, p, y] = [0.3, -0.5, 1.1];
    applyOrigin(o, { xyz: [1, 2, 3], rpy: [r, p, y] });
    o.updateMatrixWorld(true);
    const expected = new THREE.Matrix4()
      .makeRotationZ(y)
      .multiply(new THREE.Matrix4().makeRotationY(p))
      .multiply(new THREE.Matrix4().makeRotationX(r))
      .setPosition(1, 2, 3);
    o.matrixWorld.elements.forEach((v, i) => expect(v).toBeCloseTo(expected.elements[i]!, 12));
  });
});

describe('collision options from the description', () => {
  it('skips adjacent links and ignore_pairs, and keeps the base off the floor check', () => {
    const model = fixture('two_link_arm');
    const opts = checkerOptions({ ...model, collision: { ...model.collision, ignore_pairs: [['fore_link', 'base']] } });
    expect(opts.floorBody).toBe('base');
    expect(opts.floor).toBe(true);
    expect(opts.skipPair!('base', 'upper_link')).toBe(true); // joined by 'shoulder'
    expect(opts.skipPair!('fore_link', 'upper_link')).toBe(true); // joined by 'elbow', either order
    expect(opts.skipPair!('base', 'fore_link')).toBe(true); // ignore_pairs
    const v4 = checkerOptions(fixture('scara')); // ignore_adjacent: false, as v4
    expect(v4.skipPair!('base', 'link1')).toBe(false);
  });

  it('ignores contacts between adjacent links unless ignore_adjacent is false', () => {
    // Lower the elbow so the fore plate sits inside the upper plate.
    const base = fixture('two_link_arm');
    const model: RobotModelJson = {
      ...base,
      joints: base.joints.map((j) => (j.name === 'elbow' ? { ...j, origin: { xyz: [0.3, 0, 0], rpy: [0, 0, 0] } } : j)),
    };
    const hits = (ignore_adjacent: boolean) => {
      const m = { ...model, collision: { ...model.collision, ignore_adjacent } };
      return new InterferenceChecker(buildRobot(m).root, checkerOptions(m)).check().hits.map((h) => h.bodies);
    };
    expect(hits(false)).toEqual(['upper_link/fore_link']);
    expect(hits(true)).toEqual([]); // the default
  });

  it('checks the floor only when the description asks', () => {
    const model = fixture('scara');
    const rig = buildRobot(model);
    rig.root.position.y = -0.5; // sink the whole robot
    const floorHits = (floor: boolean) =>
      new InterferenceChecker(rig.root, checkerOptions({ ...model, collision: { ...model.collision, floor } }))
        .check()
        .hits.filter((h) => h.b === 'floor');
    expect(floorHits(true).length).toBeGreaterThan(0);
    expect(floorHits(true).every((h) => !h.bodies.startsWith('base/'))).toBe(true);
    expect(floorHits(false)).toEqual([]);
  });
});

describe('description helpers', () => {
  it('converts display units to SI and back', () => {
    const joints = movingJoints(fixture('scara'));
    const qUi = [90, -45, 150, 180];
    const q = toSi(joints, qUi);
    expect(q[0]).toBeCloseTo(Math.PI / 2, 15);
    expect(q[2]).toBeCloseTo(0.15, 15);
    fromSi(joints, q).forEach((v, i) => expect(v).toBeCloseTo(qUi[i]!, 12));
  });

  it('serves a sweep grid for every robot, also for joints the file does not list', () => {
    const model = fixture('two_link_arm'); // lists none: 5 steps per joint
    expect(model.collision.sweep.map((v) => v.length)).toEqual([5, 5]);
    expect(model.collision.sweep[0]![0]).toBeCloseTo((-150 * Math.PI) / 180, 12);
    expect(fixture('articulated').collision.sweep.map((v) => v.length)).toEqual([1, 9, 9, 4, 9, 2]);
  });
});
