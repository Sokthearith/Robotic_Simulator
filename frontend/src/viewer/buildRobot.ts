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
 *
 * GLB mesh shapes (P6-T5, ADR-0018) are drawn only: they load in the
 * background (`viewer/gltf.ts`), carry no collision shape, and while they load,
 * or if they fail to, the link's collision primitives are drawn in their place.
 * `rig.meshes` settles when every mesh has loaded or failed, with a plain-words
 * problem for each failure.
 *
 * Robot description 0.2 (Phase 7):
 * - **mount** (ADR-0024): the base link frame sits at the mount transform
 *   (floor raised by `height`; wall: base Z along world +X; ceiling: base Z
 *   down), as the backend's FK puts it, so every drawn frame is in world
 *   coordinates.
 * - **mimic joints** (ADR-0022) are not in `q`: `setJointPositions` sets each
 *   one to `multiplier × leader + offset`, the coupling the backend serves
 *   (no FK here: one multiply-add per follower, exactly the backend's value).
 * - **capsule** shapes are drawn (with their collision shape, along local Z
 *   like a cylinder); **part** shapes are drawn as detailed procedural CAD
 *   parts (`viewer/cad/`, P7-T9) and never collide.
 */
import * as THREE from 'three';
import { meshUrl } from '../api/rest';
import type { JointJson, MountJson, OriginJson, RobotModelJson, ShapeJson } from '../robots/description';
import { movingJoints } from '../robots/description';
import type { MeshShape, ModelRig, PartShape } from '../robots/types';
import { isMesh, mimicOf, mountOf } from '../robots/types';
import { explainLoadError, meshCache, scaleVector, type GltfCache } from './gltf';
import { boxSize, defaultAccent, partGeometry, roundSize, ROUND_KINDS } from './cad/kinds';
import { PartLooks } from './cad/looks';
import { PartBuilder } from './parts';

export interface BuildOptions {
  /** Where GLB meshes come from (tests pass their own). */
  meshes?: GltfCache;
}

/** A robot drawn by `buildRobot`: the rig, and how its GLB meshes loaded. */
export interface BuiltRobot extends ModelRig {
  /** Settles once every mesh has loaded or failed: one plain-words problem per failure. */
  meshes: Promise<string[]>;
}

/** One GLB mesh of a drawn robot, for tests: its state and its box in the model frame. */
export interface MeshInfo {
  robot: string;
  link: string;
  uri: string;
  state: 'loading' | 'loaded' | 'failed';
  /** Axis-aligned box in the robot's (Z-up) base frame, metres; null until loaded. */
  box: { min: [number, number, number]; max: [number, number, number] } | null;
}

/** Z-up model -> three.js Y-up: (x, y, z) -> (x, z, -y), a -90° turn about X. */
export const ZUP_TO_YUP = new THREE.Euler(-Math.PI / 2, 0, 0);

/** Shape frame -> mesh frame: the spec's cylinder axis (Z) onto three.js Y. */
const CYLINDER_TURN = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2);
/** Shape frame -> mesh frame: the spec's hull length (+X) onto the part builder's +Y. */
const HULL_TURN = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), -Math.PI / 2);

const DEFAULT_MATERIAL = { color: '#94a3b8', metalness: 0.2, roughness: 0.5 };
const TCP_COLOR = 0x22d3ee;

/** The base frame for a mount (ADR-0024), applied to `obj` in the Z-up model frame. */
export function applyMount(obj: THREE.Object3D, mount: MountJson): void {
  obj.position.set(0, 0, mount.height);
  if (mount.type === 'wall') obj.rotation.set(0, Math.PI / 2, 0); // base Z along world +X
  else if (mount.type === 'ceiling') obj.rotation.set(Math.PI, 0, 0); // base Z down
  else obj.rotation.set(0, 0, 0);
}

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

export function buildRobot(model: RobotModelJson, options: BuildOptions = {}): BuiltRobot {
  const cache = options.meshes ?? meshCache;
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

  const looks = new PartLooks(material);
  const P = new PartBuilder();
  const root = P.root;
  root.name = model.name;
  root.userData['robotRoot'] = true;
  root.rotation.copy(ZUP_TO_YUP);

  const linkFrames: Record<string, THREE.Object3D> = {};
  const base = new THREE.Group();
  base.name = model.base_link;
  applyMount(base, mountOf(model));
  root.add(base);

  // Walk the tree from the base link, adding a link's shapes before its
  // children, so parts come out in the same order as v4's builders.
  const nodes = new Map<string, JointNode>();
  const meshLoads: Promise<string[]>[] = [];
  const addLink = (name: string, frame: THREE.Object3D) => {
    linkFrames[name] = frame;
    const link = model.links.find((l) => l.name === name)!;
    const meshes: MeshShape[] = [];
    for (const shape of link.visuals) {
      if (isMesh(shape)) meshes.push(shape);
      else addShape(P, frame, link.name, shape, material(shape.material), true, looks);
    }
    // The loader refuses a mesh under collisions (meshes are drawn only).
    const standIns = link.collisions
      .filter((shape) => !isMesh(shape))
      .map((shape) =>
        addShape(P, frame, link.name, shape as Exclude<ShapeJson, MeshShape>, material(shape.material), false, looks),
      );
    if (meshes.length) {
      const loads = meshes.map((shape) =>
        addMesh(cache, model.name, frame, link.name, shape, material(shape.material), standIns.length > 0),
      );
      for (const m of standIns) m.visible = true; // drawn while the meshes load
      meshLoads.push(
        Promise.all(loads).then((problems) => {
          const failed = problems.filter((p): p is string => p !== null);
          if (!failed.length) for (const m of standIns) m.visible = false;
          return failed;
        }),
      );
    }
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
  const followers = model.joints.flatMap((j) => {
    const mimic = mimicOf(j);
    if (!mimic || j.type === 'fixed') return [];
    return [{ node: nodes.get(j.name)!, leader: model.joint_order.indexOf(mimic.joint), mimic }];
  });

  const pose = ({ joint, motion, axis }: JointNode, v: number) => {
    if (joint.type === 'prismatic') motion.position.copy(axis).multiplyScalar(v);
    else motion.quaternion.setFromAxisAngle(axis, v);
  };
  const setJointPositions = (q: readonly number[]) => {
    moving.forEach((node, i) => pose(node, q[i] ?? 0));
    for (const { node, leader, mimic } of followers) pose(node, mimic.multiplier * (q[leader] ?? 0) + mimic.offset);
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
    meshes: Promise.all(meshLoads).then((lists) => lists.flat()),
  };
}

/** Every GLB mesh drawn in a scene now (not the ghost's), for Playwright. */
export function meshInfo(): MeshInfo[] {
  const out: MeshInfo[] = [];
  for (const ref of HOLDERS) {
    const holder = ref.deref();
    if (!holder) {
      HOLDERS.delete(ref);
      continue;
    }
    let root: THREE.Object3D = holder;
    let robot: THREE.Object3D | null = null;
    while (root.parent) {
      if (root.userData['robotRoot']) robot = root;
      root = root.parent;
    }
    if (!(root as THREE.Scene).isScene || !robot || robot.name.endsWith('(ghost)')) continue;
    const data = holder.userData as {
      link: string;
      uri: string;
      state: MeshInfo['state'];
    };
    let box: MeshInfo['box'] = null;
    if (data.state === 'loaded') {
      robot.updateWorldMatrix(true, true);
      const world = new THREE.Box3().setFromObject(holder, true);
      const toModel = robot.matrixWorld.clone().invert();
      const local = new THREE.Box3();
      for (const x of [world.min.x, world.max.x])
        for (const y of [world.min.y, world.max.y])
          for (const z of [world.min.z, world.max.z]) local.expandByPoint(new THREE.Vector3(x, y, z).applyMatrix4(toModel));
      box = { min: local.min.toArray(), max: local.max.toArray() };
    }
    out.push({
      robot: robot.name,
      link: data.link,
      uri: data.uri,
      state: data.state,
      box,
    });
  }
  return out;
}

/** Holders of the meshes built so far; weak, so dropped robots are forgotten. */
const HOLDERS = new Set<WeakRef<THREE.Object3D>>();

declare global {
  interface Window {
    /** The GLB meshes drawn now, for Playwright (tests/e2e/meshes.spec.ts). */
    __robotMeshes?: () => MeshInfo[];
  }
}
if (typeof window !== 'undefined') window.__robotMeshes = meshInfo;

/**
 * One GLB mesh shape: a holder at the shape's origin and scale, filled when the
 * file has loaded. Resolves to null, or to a plain-words problem if it failed.
 *
 * Until then the holder holds a hidden "carrier" mesh with the shape's
 * material. Whatever later changes it (the ghost robot swaps every material
 * for its glass) is copied onto the loaded meshes, so they match the rest of
 * their robot.
 */
function addMesh(
  cache: GltfCache,
  robot: string,
  frame: THREE.Object3D,
  link: string,
  shape: MeshShape,
  mat: THREE.Material,
  hasStandIns: boolean,
): Promise<string | null> {
  const uri = shape.params.uri;
  const holder = new THREE.Group();
  holder.name = shape.name ?? `${link} mesh`;
  holder.userData = { link, uri, state: 'loading' };
  applyOrigin(holder, shape.origin);
  const scaled = new THREE.Group();
  scaled.scale.copy(scaleVector(shape.params.scale));
  holder.add(scaled);
  const carrier = new THREE.Mesh(new THREE.BufferGeometry(), mat);
  carrier.name = `${holder.name} (loading)`;
  carrier.visible = false;
  carrier.castShadow = true;
  carrier.receiveShadow = true;
  scaled.add(carrier);
  frame.add(holder);
  HOLDERS.add(new WeakRef(holder));
  const path = uri.startsWith('meshes/') ? uri.slice('meshes/'.length) : uri;
  return cache.instance(meshUrl(robot, path)).then(
    (scene) => {
      const ownMaterial = shape.material !== null || carrier.material !== mat;
      scene.traverse((o) => {
        const m = o as THREE.Mesh;
        if (!m.isMesh) return;
        if (ownMaterial) m.material = carrier.material;
        m.castShadow = carrier.castShadow;
        m.receiveShadow = carrier.receiveShadow;
        m.renderOrder = carrier.renderOrder;
        m.raycast = carrier.raycast;
        m.userData = { ...carrier.userData }; // no collision shape: never checked
      });
      scaled.remove(carrier);
      carrier.geometry.dispose();
      scaled.add(scene);
      holder.userData['state'] = 'loaded';
      return null;
    },
    (err: unknown) => {
      holder.userData['state'] = 'failed';
      const instead = hasStandIns ? 'its collision shapes are drawn instead' : 'it has no collision shapes to draw instead';
      return `Link '${link}': the mesh ${uri} couldn't be loaded: ${explainLoadError(err)}. The link is drawn without it: ${instead}.`;
    },
  );
}

/**
 * A procedural CAD part (ADR-0023, P7-T9): the detailed geometry of its kind
 * (`viewer/cad/`), one merged mesh with a material per detail slot. Drawn
 * only: its capsules collide. Round kinds carry a cylinder shape (radius,
 * length), the rest a box (`size`), turned like the plain primitives.
 */
function addPart(
  P: PartBuilder,
  frame: THREE.Object3D,
  body: string,
  name: string,
  shape: PartShape,
  looks: PartLooks,
): { mesh: THREE.Mesh; turn: THREE.Quaternion | null } {
  const { kind, params, finish } = shape.params;
  const { geometry, slots } = partGeometry(kind, params);
  const accent = typeof params['accent'] === 'string' ? params['accent'] : defaultAccent(kind, params);
  const mats = looks.materials(slots, shape.material, finish, accent);
  const opts = { noCollide: true };
  if (ROUND_KINDS.has(kind)) {
    geometry.rotateX(-Math.PI / 2); // part Z -> mesh Y; CYLINDER_TURN turns it back
    const { r, length } = roundSize(params);
    const mesh = new THREE.Mesh(geometry, mats);
    return { mesh: P.custom(frame, body, name, mesh, { type: 'cyl', rTop: r, rBot: r, hy: length / 2, rInner: 0 }, opts), turn: CYLINDER_TURN };
  }
  const [x, y, z] = boxSize(params);
  const mesh = new THREE.Mesh(geometry, mats);
  return { mesh: P.custom(frame, body, name, mesh, { type: 'box', hx: x / 2, hy: y / 2, hz: z / 2 }, opts), turn: null };
}

/** One spec §3 shape as a mesh with its collision shape, in the link frame. */
function addShape(
  P: PartBuilder,
  frame: THREE.Object3D,
  body: string,
  shape: Exclude<ShapeJson, MeshShape>,
  mat: THREE.Material,
  visible: boolean,
  looks: PartLooks,
): THREE.Mesh {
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
    case 'capsule':
      mesh = P.capsule(frame, body, name, mat, shape.params.radius, shape.params.length, undefined, undefined, opts);
      turn = CYLINDER_TURN;
      break;
    case 'part':
      ({ mesh, turn } = addPart(P, frame, body, name, shape, looks));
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
      throw new Error(`${body}/${name}: shape '${(shape as ShapeJson).shape}' is not supported by the viewer`);
  }
  applyOrigin(mesh, shape.origin);
  if (turn) mesh.quaternion.multiply(turn);
  mesh.visible = visible;
  return mesh;
}
