/**
 * Robot description 0.2 in the viewer (Phase 7, ADR-0021/0022/0024): the mount,
 * mimic joints, capsules and parts are drawn where the backend puts them.
 *
 * The fixture (tests/fixtures/v02/gripper_arm.json, written by
 * backend/tests/test_model_v02.py) holds the served model of the backend's 0.2
 * test robot, the backend's FK of every link at one pose, and the backend's
 * capsule samples.
 */
import { readFileSync } from 'node:fs';
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import type { PartData } from '../../src/collision/interference';
import type { PartShape } from '../../src/collision/shapes';
import { insideShape, sampleShape } from '../../src/collision/shapes';
import type { RobotModelJson } from '../../src/robots/description';
import { movingJoints } from '../../src/robots/description';
import { mimicOf, mountOf } from '../../src/robots/types';
import { applyMount, buildRobot } from '../../src/viewer/buildRobot';
import { GltfCache } from '../../src/viewer/gltf';

interface Fixture {
  model: RobotModelJson;
  q: number[];
  links: Record<string, number[]>;
  capsule_samples: { r: number; hy: number; count: number; first: number[]; last: number[] };
}

const FIXTURE = JSON.parse(
  readFileSync(new URL('../fixtures/v02/gripper_arm.json', import.meta.url), 'utf-8'),
) as Fixture;
const NO_MESHES = new GltfCache(() => Promise.reject(new Error('no meshes in this test')));

/** A link frame in the robot's Z-up model (world) frame, row-major like the backend's. */
function modelFrame(root: THREE.Object3D, link: THREE.Object3D): number[] {
  root.updateMatrixWorld(true);
  const m = root.matrixWorld.clone().invert().multiply(link.matrixWorld);
  return m.clone().transpose().toArray();
}

function partsOf(root: THREE.Object3D): (THREE.Mesh & { userData: PartData })[] {
  const out: (THREE.Mesh & { userData: PartData })[] = [];
  root.traverse((o) => {
    if ((o as THREE.Mesh).isMesh && (o.userData as Partial<PartData>).shape) out.push(o as THREE.Mesh & { userData: PartData });
  });
  return out;
}

describe('robot description 0.2', () => {
  const model = FIXTURE.model;

  it('serves a wall mount and a mimic joint outside the joint vector', () => {
    expect(mountOf(model)).toEqual({ type: 'wall', height: 1.2 });
    expect(movingJoints(model).map((j) => j.name)).toEqual(['shoulder', 'elbow', 'finger_l_joint']);
    const finger = model.joints.find((j) => j.name === 'finger_r_joint')!;
    expect(mimicOf(finger)).toEqual({ joint: 'finger_l_joint', multiplier: -1, offset: 0 });
  });

  it('draws every link where the backend FK puts it (mount and mimic included)', () => {
    const rig = buildRobot(model, { meshes: NO_MESHES });
    rig.setJointPositions(FIXTURE.q);
    for (const [name, expected] of Object.entries(FIXTURE.links)) {
      const got = modelFrame(rig.root, rig.links[name]!);
      got.forEach((v, i) => expect(v, `${name}[${i}]`).toBeCloseTo(expected[i]!, 9));
    }
  });

  it('applies the floor, wall and ceiling mounts', () => {
    const o = new THREE.Object3D();
    applyMount(o, { type: 'ceiling', height: 2 });
    o.updateMatrix();
    expect(new THREE.Vector3(0, 0, 1).applyMatrix4(o.matrix).toArray().map((v) => +v.toFixed(9) + 0)).toEqual([0, 0, 1]);
    applyMount(o, { type: 'wall', height: 1 });
    o.updateMatrix();
    expect(new THREE.Vector3(0, 0, 0.5).applyMatrix4(o.matrix).toArray().map((v) => +v.toFixed(9) + 0)).toEqual([0.5, 0, 1]);
    applyMount(o, { type: 'floor', height: 0 });
    o.updateMatrix();
    expect(o.matrix.equals(new THREE.Matrix4())).toBe(true);
  });

  it('draws capsules that collide and parts that do not', () => {
    const rig = buildRobot(model, { meshes: NO_MESHES });
    const parts = partsOf(rig.root);
    const capsules = parts.filter((p) => p.userData.shape.type === 'capsule');
    expect(capsules.map((p) => p.name).sort()).toEqual(['fore capsule', 'upper capsule']);
    expect(capsules.every((p) => !p.userData.noCollide && p.userData.shape.samples!.length > 0)).toBe(true);
    const housing = parts.find((p) => p.name === 'upper housing')!;
    expect(housing.userData.noCollide).toBe(true);
    expect(housing.userData.shape).toMatchObject({ type: 'cyl', rTop: 0.035, hy: 0.1 });
  });
});

describe('the capsule shape', () => {
  const capsule: PartShape = { type: 'capsule', r: FIXTURE.capsule_samples.r, hy: FIXTURE.capsule_samples.hy };

  it('samples the same points as the backend', () => {
    const pts = sampleShape(capsule);
    const ref = FIXTURE.capsule_samples;
    expect(pts.length / 3).toBe(ref.count);
    Array.from(pts.slice(0, 9)).forEach((v, i) => expect(v).toBeCloseTo(ref.first[i]!, 6));
    Array.from(pts.slice(-9)).forEach((v, i) => expect(v).toBeCloseTo(ref.last[i]!, 6));
  });

  it('is inside within r of its segment', () => {
    expect(insideShape(capsule, 0, 0, 0, 0)).toBe(true);
    expect(insideShape(capsule, 0.029, 0.1, 0, 0)).toBe(true);
    expect(insideShape(capsule, 0, 0.129, 0, 0)).toBe(true); // in the end cap
    expect(insideShape(capsule, 0, 0.129, 0, 0.0015)).toBe(false); // shrunk by the tolerance
    expect(insideShape(capsule, 0.025, 0.12, 0.0, 0)).toBe(false); // past the rounded corner
    expect(insideShape(capsule, 0.031, 0, 0, 0)).toBe(false);
  });
});
