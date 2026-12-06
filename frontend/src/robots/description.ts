/**
 * The loaded robot model as served by `GET /api/robots/{name}`
 * (docs/ROBOT_DESCRIPTION.md §10): SI units, Z-up, defaults filled in.
 *
 * Phase 1.5 Step 3. These types mirror `RobotModel.to_json()` in
 * backend/src/robotic_simulator/model/robot.py; they move to
 * `api/messages.ts` with the WebSocket messages of Step 5.
 */
import type { CheckerOptions } from '../collision/interference';

export type Vec3Tuple = [number, number, number];

export interface OriginJson {
  xyz: Vec3Tuple;
  /** Roll, pitch, yaw about fixed X, Y, Z (URDF): R = Rz(yaw) Ry(pitch) Rx(roll). */
  rpy: Vec3Tuple;
}

export interface MaterialJson {
  color: string;
  metalness: number;
  roughness: number;
}

export interface BoxParams {
  size: Vec3Tuple;
}

export interface CylinderParams {
  radius_top: number;
  radius_bottom: number;
  length: number;
  radius_inner: number;
  segments: number | null;
}

export interface SphereParams {
  radius: number;
}

export interface HullParams {
  r1: number;
  r2: number;
  length: number;
  thickness: number;
  holes: { center: [number, number]; radius: number }[];
}

interface ShapeBase {
  origin: OriginJson;
  name: string | null;
  material: string | null;
  collide: boolean;
}

export type ShapeJson =
  | (ShapeBase & { shape: 'box'; params: BoxParams })
  | (ShapeBase & { shape: 'cylinder'; params: CylinderParams })
  | (ShapeBase & { shape: 'sphere'; params: SphereParams })
  | (ShapeBase & { shape: 'hull'; params: HullParams })
  | (ShapeBase & { shape: 'mesh'; params: Record<string, unknown> });

export interface LinkJson {
  name: string;
  visuals: ShapeJson[];
  collisions: ShapeJson[];
  mass: number | null;
  com: Vec3Tuple | null;
}

export type JointType = 'revolute' | 'continuous' | 'prismatic' | 'fixed';
export type DisplayUnit = 'deg' | 'rad' | 'mm' | 'm';

export interface JointJson {
  name: string;
  type: JointType;
  parent: string;
  child: string;
  origin: OriginJson;
  /** Unit vector in the joint frame. */
  axis: Vec3Tuple;
  limits: { lower: number | null; upper: number | null; velocity: number | null; acceleration: number | null };
  label: string;
  display_unit: DisplayUnit | null;
  hardware: unknown;
}

export interface EndEffectorJson {
  name: string;
  parent: string;
  origin: OriginJson;
}

export interface CollisionJson {
  ignore_adjacent: boolean;
  ignore_pairs: [string, string][];
  floor: boolean;
  /**
   * Joint values the self-test's interference sweep tries, one list per
   * moving joint in `joint_order` (SI). Not served yet: see `sweepGrid`.
   */
  sweep?: number[][];
}

export interface RobotModelJson {
  schema: 'robot-description/0.1';
  name: string;
  title: string;
  description: string | null;
  base_link: string;
  materials: Record<string, MaterialJson>;
  links: LinkJson[];
  joints: JointJson[];
  end_effectors: EndEffectorJson[];
  /** In `joint_order`, SI. */
  home: number[];
  ik: Record<string, unknown>;
  collision: CollisionJson;
  display: {
    target_range: { x: [number, number]; y: [number, number]; z: [number, number] } | null;
    default_target: Vec3Tuple | null;
  };
  joint_order: string[];
}

/** `GET /api/robots/{name}`. */
export async function fetchRobotModel(name: string): Promise<RobotModelJson> {
  const url = `/api/robots/${encodeURIComponent(name)}`;
  const resp = await fetch(url);
  if (!resp.ok) throw new Error(`${url} -> HTTP ${resp.status}`);
  return (await resp.json()) as RobotModelJson;
}

/** The moving joints, in `joint_order`: the joint vector order. */
export function movingJoints(model: RobotModelJson): JointJson[] {
  return model.joint_order.map((name) => model.joints.find((j) => j.name === name)!);
}

/** The unit a joint is shown in: its `display_unit`, else degrees or millimetres. */
export function displayUnit(joint: JointJson): DisplayUnit {
  return joint.display_unit ?? (joint.type === 'prismatic' ? 'mm' : 'deg');
}

const UNIT_SCALE: Record<DisplayUnit, number> = { deg: Math.PI / 180, rad: 1, mm: 0.001, m: 1 };

/** Display units (e.g. degrees, mm) -> SI, per joint. */
export function toSi(joints: readonly JointJson[], q: readonly number[]): number[] {
  return q.map((v, i) => v * UNIT_SCALE[displayUnit(joints[i]!)]);
}

/** SI -> display units, per joint. */
export function fromSi(joints: readonly JointJson[], q: readonly number[]): number[] {
  return q.map((v, i) => v / UNIT_SCALE[displayUnit(joints[i]!)]);
}

/** Lower and upper limit of a moving joint (SI); a continuous joint turns ±π. */
export function jointRange(joint: JointJson): [number, number] {
  return [joint.limits.lower ?? -Math.PI, joint.limits.upper ?? Math.PI];
}

/**
 * Interference checker options from the `collision` block: skip pairs of
 * links joined by a joint (unless `ignore_adjacent: false`) and the
 * `ignore_pairs`; the base link stands on the floor.
 */
export function checkerOptions(model: RobotModelJson): CheckerOptions {
  const skip = new Set<string>();
  const key = (a: string, b: string) => (a < b ? `${a}\n${b}` : `${b}\n${a}`);
  if (model.collision.ignore_adjacent) {
    for (const j of model.joints) skip.add(key(j.parent, j.child));
  }
  for (const [a, b] of model.collision.ignore_pairs) skip.add(key(a, b));
  return {
    floorBody: model.base_link,
    floor: model.collision.floor,
    skipPair: (a, b) => skip.has(key(a, b)),
  };
}

/** Steps per joint in the default sweep, when the model doesn't list values. */
export const DEFAULT_SWEEP_STEPS = 5;

/**
 * The self-test's interference sweep: joint values per moving joint (SI).
 * Uses `collision.sweep` when the model has it, else evenly spaced values
 * across each joint's range.
 */
export function sweepGrid(model: RobotModelJson): number[][] {
  if (model.collision.sweep) return model.collision.sweep;
  return movingJoints(model).map((joint) => {
    const [lo, hi] = jointRange(joint);
    const n = DEFAULT_SWEEP_STEPS;
    // A continuous joint wraps around, so -π and +π would be the same pose.
    const span = joint.type === 'continuous' ? ((hi - lo) * (n - 1)) / n : hi - lo;
    return Array.from({ length: n }, (_, i) => lo + (span * i) / (n - 1));
  });
}
