/**
 * Records every part of the legacy (v4) robots: shape, material and world pose
 * at a few joint poses, in v4's Y-up frame. The file is a golden baseline:
 * backend/tests/test_robot_conversion.py checks that robots/*.yaml reproduce
 * each part after the Y-up -> Z-up conversion (Phase 1.5 Step 2).
 *
 * Regenerate only if the legacy builders change (they should not):
 *   npm --prefix frontend test -- -u v4Parts
 */
import * as THREE from 'three';
import { expect, it } from 'vitest';
import type { RobotType } from '../../src/api/messages';
import type { PartData } from '../../src/collision/interference';
import { buildLegacyRobot } from '../../src/robots';
import { golden } from './golden';

// UI units, as in v4: degrees, and millimetres for the SCARA stroke.
const POSES: Record<RobotType, number[][]> = {
  articulated: [
    [0, 0, 0, 0, 0, 0],
    [0, -10, -100, 0, -70, 0],
    [30, 40, -60, 45, 50, -90],
    [-120, 95, -130, -150, 100, 170],
  ],
  scara: [
    [0, 0, 0, 0],
    [0, 0, 150, 0],
    [40, -70, 120, 60],
    [-130, 135, 290, -170],
  ],
};

const round = (v: number) => Math.round(v * 1e9) / 1e9 + 0; // + 0 turns -0 into 0

function matrix(o: THREE.Object3D): number[] {
  return o.matrixWorld.toArray().map(round);
}

function shapeOf(mesh: THREE.Mesh, data: PartData) {
  const s = data.shape;
  if (s.type === 'box') return { type: 'box', size: [2 * s.hx, 2 * s.hy, 2 * s.hz].map(round) };
  if (s.type === 'cyl') {
    const geo = mesh.geometry as THREE.CylinderGeometry;
    return {
      type: 'cyl',
      r_top: s.rTop,
      r_bottom: s.rBot,
      height: round(2 * s.hy),
      r_inner: s.rInner,
      segments: geo.parameters.radialSegments,
    };
  }
  if (s.type === 'sphere') return { type: 'sphere', radius: s.r }; // v4 has none
  return {
    type: 'hull',
    r1: s.r1,
    r2: s.r2,
    length: s.L,
    thickness: round(2 * s.hz),
    holes: s.holes ?? [],
  };
}

function snapshot(robot: RobotType) {
  const rig = buildLegacyRobot(robot, golden.geometry);
  const meshes: { mesh: THREE.Mesh; data: PartData }[] = [];
  rig.root.traverse((o) => {
    const data = o.userData as Partial<PartData>;
    if ((o as THREE.Mesh).isMesh && data.shape) meshes.push({ mesh: o as THREE.Mesh, data: data as PartData });
  });
  const parts = meshes.map(({ mesh, data }) => {
    const mat = data.baseMat as THREE.MeshStandardMaterial;
    return {
      body: data.body,
      name: mesh.name,
      collide: !data.noCollide,
      shape: shapeOf(mesh, data),
      material: { color: `#${mat.color.getHexString(THREE.SRGBColorSpace)}`, metalness: mat.metalness, roughness: mat.roughness },
      world: [] as number[][],
    };
  });
  const tcp: number[][] = [];
  for (const q of POSES[robot]) {
    rig.applyJoints(q);
    rig.root.updateMatrixWorld(true);
    meshes.forEach(({ mesh }, i) => parts[i]!.world.push(matrix(mesh)));
    tcp.push(matrix(rig.tcp));
  }
  return { poses_ui: POSES[robot], tcp, parts };
}

it('v4 parts baseline is unchanged', async () => {
  const data = { articulated: snapshot('articulated'), scara: snapshot('scara') };
  await expect(JSON.stringify(data, null, 1) + '\n').toMatchFileSnapshot(
    '../../../backend/tests/golden/v4_parts.json',
  );
});
