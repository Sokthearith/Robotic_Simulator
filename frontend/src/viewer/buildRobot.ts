/**
 * The generic robot builder (Phase 1.5 Step 3): a loaded robot model
 * (docs/ROBOT_DESCRIPTION.md §10) -> a `THREE.Group` tree.
 *
 * Scene graph, per joint:
 *
 *     parent link ── origin group (joint origin: xyz, rpy)
 *                      └── motion group = child link frame
 *                            (revolute: rotation about axis; prismatic: axis · q)
 *
 * The model is Z-up (ADR-0002). The returned root carries the one rotation
 * that maps it to three.js Y-up, so everything under it stays in model frames.
 *
 * Shapes follow §3 of the spec. The collision module's part shapes are
 * three.js-style (cylinder along local Y, hull along local +Y), so each mesh
 * gets a fixed local turn from the spec's frame: cylinder Z -> Y, hull X -> Y.
 * Every mesh carries its analytic shape, so the interference checker tests
 * the geometry that is drawn.
 */
import * as THREE from 'three';
import type { JointJson, OriginJson, RobotModelJson, ShapeJson } from '../robots/description';
import { movingJoints, toSi } from '../robots/description';
import type { ModelRig } from '../robots/types';
import { PartBuilder } from './parts';

/** Z-up model -> three.js Y-up: (x, y, z) -> (x, z, -y), a -90° turn about X. */
export const ZUP_TO_YUP = new THREE.Euler(-Math.PI / 2, 0, 0);

/** Shape frame -> mesh frame: the spec's cylinder axis (Z) onto three.js Y. */
const CYLINDER_TURN = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2);
/** Shape frame -> mesh frame: the spec's hull length (+X) onto the part builder's +Y. */
const HULL_TURN = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), -Math.PI / 2);

const DEFAULT_MATERIAL = { color: '#94a3b8', metalness: 0.2, roughness: 0.5 };
const TCP_COLOR = 0x22d3ee;

/** Place an object at a spec origin: xyz, then R = Rz(yaw) Ry(pitch) Rx(roll). */
export function applyOrigin(obj: THREE.Object3D, origin: OriginJson): void {
  const [x, y, z] = origin.xyz;
  const [roll, pitch, yaw] = origin.rpy;
  obj.position.set(x, y, z);
  // three.js order 'ZYX' builds the matrix Rz · Ry · Rx, the URDF convention.
  obj.quaternion.setFromEuler(new THREE.Euler(roll, pitch, yaw, 'ZYX'));
}

interface JointNode {
  joint: JointJson;
  /** The child link frame; this is what the joint value moves. */
  motion: THREE.Group;
  axis: THREE.Vector3;
}

export function buildRobot(model: RobotModelJson): ModelRig {
  const materials = new Map<string, THREE.MeshStandardMaterial>();
  const material = (name: string | null): THREE.MeshStandardMaterial => {
    const key = name ?? '';
    let mat = materials.get(key);
    if (!mat) {
      const m = (name && model.materials[name]) || DEFAULT_MATERIAL;
      mat = new THREE.MeshStandardMaterial({ color: m.color, metalness: m.metalness, roughness: m.roughness });
      materials.set(key, mat);
    }
    return mat;
  };

  const P = new PartBuilder();
  const root = P.root;
  root.name = model.name;
  root.rotation.copy(ZUP_TO_YUP);

  const linkFrames: Record<string, THREE.Object3D> = {};
  const base = new THREE.Group();
  base.name = model.base_link;
  root.add(base);

  // Walk the tree from the base link, adding a link's shapes before its
  // children, so parts come out in the same order as v4's builders.
  const nodes = new Map<string, JointNode>();
  const addLink = (name: string, frame: THREE.Object3D) => {
    linkFrames[name] = frame;
    const link = model.links.find((l) => l.name === name)!;
    for (const shape of link.visuals) addShape(P, frame, link.name, shape, material(shape.material), true);
    for (const shape of link.collisions) addShape(P, frame, link.name, shape, material(shape.material), false);
    for (const joint of model.joints) {
      if (joint.parent !== name) continue;
      const origin = new THREE.Group();
      origin.name = `${joint.name} origin`;
      applyOrigin(origin, joint.origin);
      frame.add(origin);
      const motion = new THREE.Group();
      motion.name = joint.child;
      origin.add(motion);
      nodes.set(joint.name, { joint, motion, axis: new THREE.Vector3(...joint.axis) });
      addLink(joint.child, motion);
    }
  };
  addLink(model.base_link, base);

  const endEffectors: Record<string, THREE.Object3D> = {};
  for (const ee of model.end_effectors) {
    const anchor = new THREE.Object3D();
    anchor.name = ee.name;
    applyOrigin(anchor, ee.origin);
    anchor.add(new THREE.Mesh(new THREE.SphereGeometry(0.006, 16, 12), new THREE.MeshBasicMaterial({ color: TCP_COLOR })));
    linkFrames[ee.parent]!.add(anchor);
    endEffectors[ee.name] = anchor;
  }

  const joints = movingJoints(model);
  const moving = joints.map((j) => nodes.get(j.name)!);

  const setJointPositions = (q: readonly number[]) => {
    moving.forEach(({ joint, motion, axis }, i) => {
      const v = q[i] ?? 0;
      if (joint.type === 'prismatic') motion.position.copy(axis).multiplyScalar(v);
      else motion.quaternion.setFromAxisAngle(axis, v);
    });
  };
  setJointPositions(model.home);

  return {
    root,
    model,
    joints,
    links: linkFrames,
    endEffectors,
    tcp: endEffectors[model.end_effectors[0]!.name]!,
    setJointPositions,
    applyJoints: (qUi) => setJointPositions(toSi(joints, qUi)),
  };
}

/** One spec §3 shape as a mesh with its collision shape, in the link frame. */
function addShape(
  P: PartBuilder,
  frame: THREE.Object3D,
  body: string,
  shape: ShapeJson,
  mat: THREE.Material,
  visible: boolean,
): void {
  const name = shape.name ?? `${body} ${shape.shape}`;
  const opts = { noCollide: !shape.collide };
  let mesh: THREE.Mesh;
  let turn: THREE.Quaternion | null = null;
  switch (shape.shape) {
    case 'box': {
      const [x, y, z] = shape.params.size;
      mesh = P.box(frame, body, name, mat, x, y, z, undefined, undefined, opts);
      break;
    }
    case 'cylinder': {
      const p = shape.params;
      mesh = P.cyl(frame, body, name, mat, p.radius_top, p.radius_bottom, p.length, undefined, undefined, {
        ...opts,
        rInner: p.radius_inner,
        ...(p.segments ? { segments: p.segments } : {}),
      });
      turn = CYLINDER_TURN;
      break;
    }
    case 'sphere':
      mesh = P.sphere(frame, body, name, mat, shape.params.radius, undefined, undefined, opts);
      break;
    case 'hull': {
      const p = shape.params;
      // Hole centres are in the spec's hull frame (length along +X); the
      // part builder's hull runs along +Y, so (x, y) -> (-y, x).
      const holes = p.holes.map((h) => ({ x: -h.center[1], y: h.center[0], r: h.radius }));
      mesh = P.hull(frame, body, name, mat, p.r1, p.r2, p.length, p.thickness, undefined, undefined, {
        ...opts,
        ...(holes.length ? { holes } : {}),
      });
      turn = HULL_TURN;
      break;
    }
    default:
      // 'mesh' is rejected by the loader until Phase 6.
      throw new Error(`${body}/${name}: shape '${shape.shape}' is not supported by the viewer yet`);
  }
  applyOrigin(mesh, shape.origin);
  if (turn) mesh.quaternion.multiply(turn);
  mesh.visible = visible;
}
