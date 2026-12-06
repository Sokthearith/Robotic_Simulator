/**
 * Helpers for the loaded robot model served by `GET /api/robots/{name}`
 * (docs/ROBOT_DESCRIPTION.md §10): SI units, Z-up, defaults filled in.
 * The types themselves live in `api/messages.ts`.
 */
import type { DisplayUnit, JointJson, RobotModelJson, RobotSummary } from '../api/messages';
import type { CheckerOptions } from '../collision/interference';

export type * from '../api/messages';

/** `GET /api/robots`: every robot file, with load problems if any. */
export async function fetchRobotList(): Promise<RobotSummary[]> {
  const resp = await fetch('/api/robots');
  if (!resp.ok) throw new Error(`/api/robots -> HTTP ${resp.status}`);
  return (await resp.json()) as RobotSummary[];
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
