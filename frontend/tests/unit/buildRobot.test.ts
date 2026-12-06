/**
 * Phase 1.5 Step 3: the generic builder draws robots from their description.
 *
 * The models are the served JSON of robots/*.yaml
 * (tests/fixtures/robots, written by tools/make_robot_fixtures.py). For the
 * two v4 robots, every part must match the legacy hand-built rig: same name,
 * shape and world pose, so the interference checker gives the same results.
 */
import { readFileSync } from 'node:fs';
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { ROBOT_TYPES } from '../../src/api/messages';
import type { PartData } from '../../src/collision/interference';
import { InterferenceChecker } from '../../src/collision/interference';
import { buildLegacyRobot } from '../../src/robots';
import type { RobotModelJson } from '../../src/robots/description';
import { DEFAULT_SWEEP_STEPS, checkerOptions, fromSi, movingJoints, sweepGrid, toSi } from '../../src/robots/description';
import { applyOrigin, buildRobot } from '../../src/viewer/buildRobot';
import { golden } from './golden';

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

/**
 * Shape parameters without the derived sample points. A box's half sizes are
 * sorted: the robot files may turn a box onto its edges.
 */
function shapeParams(data: PartData): Record<string, unknown> {
  const out: Record<string, unknown> = { ...data.shape };
  delete out.samples;
  if (data.shape.type === 'box') {
    const { hx, hy, hz } = data.shape;
    [out.hx, out.hy, out.hz] = [hx, hy, hz].sort((u, v) => u - v);
  }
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

function randomPose(model: RobotModelJson, rand: () => number): number[] {
  return movingJoints(model).map((j) => j.limits.lower! + rand() * (j.limits.upper! - j.limits.lower!));
}

/** Small deterministic PRNG, so a failure can be reproduced. */
function mulberry32(seed: number): () => number {
  return () => {
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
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

describe.each(ROBOT_TYPES)('generic %s rig', (robot) => {
  const model = fixture(robot);
  const rig = buildRobot(model);
  const legacy = buildLegacyRobot(robot, golden.geometry);
  const joints = movingJoints(model);

  it('has every v4 part, with the same name, body, shape and material', () => {
    const got = parts(rig.root);
    const ref = parts(legacy.root);
    expect(got.length).toBe(ref.length);
    const bodies = legacyBodies(model);
    got.forEach((p, i) => {
      const r = ref[i]!;
      expect(p.name).toBe(r.name);
      expect(p.userData.body).toBe(bodies[r.userData.body]);
      expect(p.userData.noCollide).toBe(r.userData.noCollide);
      expectClose(shapeParams(p.userData), shapeParams(r.userData), 1e-12, p.name);
      const a = p.userData.baseMat as THREE.MeshStandardMaterial;
      const b = r.userData.baseMat as THREE.MeshStandardMaterial;
      expect([a.color.getHex(), a.metalness, a.roughness]).toEqual([b.color.getHex(), b.metalness, b.roughness]);
    });
  });

  it('has the same collision parts as v4', () => {
    expect(new InterferenceChecker(rig.root).parts.length).toBe(V4_PARTS[robot]);
  });

  it('samples every part at the same world points as the legacy rig (20 random poses)', () => {
    // The robot files turn some parts by a symmetry of their shape (a box
    // onto its edges, a hull flipped about its length), so mesh matrices may
    // differ. What the interference checker sees are the sample points.
    const got = parts(rig.root);
    const ref = parts(legacy.root);
    const rand = mulberry32(42);
    let worst = 0;
    let worstKnown = 0;
    for (let k = 0; k < 20; k++) {
      const q = randomPose(model, rand);
      rig.setJointPositions(q);
      legacy.applyJoints(fromSi(joints, q));
      rig.root.updateMatrixWorld(true);
      legacy.root.updateMatrixWorld(true);
      got.forEach((p, i) => {
        if (p.userData.noCollide) return;
        const d = hausdorff(worldSamples(p), worldSamples(ref[i]!));
        if (`${robot}/${p.name}` in KNOWN_SAMPLING_DIFFERENCES) worstKnown = Math.max(worstKnown, d);
        else worst = Math.max(worst, d);
      });
    }
    // Part positions in the robot files are written with 6 decimals.
    expect(worst).toBeLessThan(2e-6);
    expect(worstKnown).toBeLessThan(HALF_SAMPLE_STEP);
  });

  it('draws the TCP where the v4 FK puts it (< 0.001 mm)', () => {
    const legacyJoints = golden.geometry[robot].joints;
    const cases = golden.robots[robot].fk.filter((c) =>
      c.q_ui.every((v, i) => v >= legacyJoints[i]!.min && v <= legacyJoints[i]!.max),
    );
    expect(cases.length).toBeGreaterThan(200);
    const p = new THREE.Vector3();
    let worst = 0;
    for (const c of cases) {
      rig.applyJoints(c.q_ui);
      rig.root.updateMatrixWorld(true);
      rig.tcp.getWorldPosition(p);
      const e = c.result.ee_pos;
      worst = Math.max(worst, Math.hypot(p.x - e.x, p.y - e.y, p.z - e.z));
    }
    expect(worst * 1000).toBeLessThan(0.001);
  });

  it('starts at home and is collision-free there', () => {
    const fresh = buildRobot(model);
    const p = new THREE.Vector3();
    fresh.root.updateMatrixWorld(true);
    fresh.tcp.getWorldPosition(p);
    legacy.applyJoints(golden.geometry[robot].home);
    legacy.root.updateMatrixWorld(true);
    expect(p.distanceTo(legacy.tcp.getWorldPosition(new THREE.Vector3()))).toBeLessThan(1e-12);
    expect(new InterferenceChecker(fresh.root).check().hits).toEqual([]);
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

  it('sweeps evenly between the limits when the model lists no values', () => {
    const model = fixture('two_link_arm');
    const grid = sweepGrid({ ...model, collision: { ...model.collision, sweep: undefined } });
    expect(grid).toHaveLength(2);
    expect(grid[0]).toHaveLength(DEFAULT_SWEEP_STEPS);
    expect(grid[0]![0]).toBeCloseTo((-150 * Math.PI) / 180, 12);
    expect(grid[0]!.at(-1)).toBeCloseTo((150 * Math.PI) / 180, 12);
  });

  it('uses the sweep values of the model when it has them', () => {
    const model = fixture('two_link_arm');
    const sweep = [[0], [-1, 0, 1]];
    expect(sweepGrid({ ...model, collision: { ...model.collision, sweep } })).toBe(sweep);
  });
});
