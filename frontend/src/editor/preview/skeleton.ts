/**
 * What the 3D preview draws for a draft (P6-T7): a stick figure of the robot
 * from the frames the backend computed (`POST /api/editor/preview`; ADR-0001,
 * the browser runs no FK). Bones join the joint origins and D-H frames, each
 * moving joint is drawn on its axis, and the D-H frames (or, for a robot
 * without D-H rows, the link frames) get an x/y/z triad. Pure: no DOM, no
 * three.js, so the unit tests check it as it is.
 */
import type { EditorDraft, EditorPreview } from '../../api/messages';
import { jointTag, joints, type JointType } from '../table/draft';
import { parseQuantity } from '../table/units';

export type Vec3 = [number, number, number];
/** A 4x4 transform, row-major, 16 numbers (the backend's layout). */
export type Matrix = readonly number[];

/** The backend's preview reply: `EditorPreview` and two fields P6-T6 adds. */
export interface PreviewReply extends EditorPreview {
  /** Each D-H joint's textbook frame *i*, in D-H row order. */
  dh_frames?: { name: string; matrix: number[] }[];
  /** The loader's notes on a draft that loads. */
  warnings?: string[];
}

export interface SkeletonJoint {
  name: string;
  /** "J1", "J2", … */
  tag: string;
  type: JointType;
  /** World origin and unit axis (metres), from the backend. */
  origin: Vec3;
  axis: Vec3;
}

export interface SkeletonFrame {
  /** "{0}", "{1}", … for D-H frames; the link name otherwise. */
  label: string;
  matrix: Matrix;
}

export interface Skeleton {
  bones: [Vec3, Vec3][];
  joints: SkeletonJoint[];
  frames: SkeletonFrame[];
  tools: { name: string; position: Vec3 }[];
}

/** Where the matrix moves the point `p` (no kinematics: one transform the backend made). */
export function transformPoint(m: Matrix, p: Vec3): Vec3 {
  return [
    m[0]! * p[0] + m[1]! * p[1] + m[2]! * p[2] + m[3]!,
    m[4]! * p[0] + m[5]! * p[1] + m[6]! * p[2] + m[7]!,
    m[8]! * p[0] + m[9]! * p[1] + m[10]! * p[2] + m[11]!,
  ];
}

/** A frame's origin. */
export function originOf(m: Matrix): Vec3 {
  return [m[3]!, m[7]!, m[11]!];
}

const IDENTITY: Matrix = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];

function far(a: Vec3, b: Vec3): boolean {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) > 1e-6;
}

/**
 * The stick figure for `draft` as the backend posed it in `reply`, or null
 * when the reply has no frames (the draft has problems).
 *
 * Bones, per joint (parent link P, child link C): from P's attachment point to
 * C's frame, where a D-H joint attaches to P's D-H frame and an origin joint
 * to P's link frame (docs/ROBOT_DESCRIPTION.md §4a); then, for a D-H joint,
 * C's frame to its own D-H frame (the `a` bar). Each end effector hangs from
 * its link's D-H frame, else its link frame.
 */
export function buildSkeleton(draft: EditorDraft, reply: PreviewReply | null): Skeleton | null {
  if (!reply || reply.frames.length === 0) return null;
  const linkFrame = new Map(reply.frames.map((f) => [f.name, f.matrix]));
  const dhFrame = new Map((reply.dh_frames ?? []).map((f) => [f.name, f.matrix]));
  const list = joints(draft);
  const jointOfLink = new Map(list.map((j) => [j.child, j]));
  const base = String(draft['base_link'] ?? reply.frames[0]!.name);

  /** The point a link's children start from: its joint's D-H frame, else its frame. */
  const attach = (link: string, viaDh: boolean): Vec3 | null => {
    const joint = jointOfLink.get(link);
    const dh = joint && viaDh ? dhFrame.get(joint.name) : undefined;
    const frame = dh ?? linkFrame.get(link);
    return frame ? originOf(frame) : null;
  };

  const bones: [Vec3, Vec3][] = [];
  const push = (a: Vec3 | null, b: Vec3 | null) => {
    if (a && b && far(a, b)) bones.push([a, b]);
  };
  for (const joint of list) {
    const child = linkFrame.get(joint.child);
    if (!child) continue;
    const isDh = dhFrame.has(joint.name);
    push(attach(joint.parent, isDh), originOf(child));
    const own = dhFrame.get(joint.name);
    if (own) push(originOf(child), originOf(own));
  }

  const tools: Skeleton['tools'] = [];
  const ees = Array.isArray(draft['end_effectors']) ? (draft['end_effectors'] as Record<string, unknown>[]) : [];
  for (const ee of ees) {
    const parent = String(ee['parent'] ?? '');
    const frame = linkFrame.get(parent);
    if (!frame) continue;
    const origin = (ee['origin'] ?? {}) as { xyz?: unknown[] };
    const local = [0, 1, 2].map((i) => parseQuantity(origin.xyz?.[i] ?? 0, 'length') ?? 0) as Vec3;
    const position = transformPoint(frame, local);
    push(attach(parent, true), position);
    tools.push({ name: String(ee['name'] ?? 'tool'), position });
  }

  const byName = new Map(list.map((j, i) => [j.name, { joint: j, index: i }]));
  const skeletonJoints: SkeletonJoint[] = reply.joints.flatMap((j) => {
    const found = byName.get(j.name);
    if (!found) return [];
    return [
      {
        name: j.name,
        tag: jointTag(draft, found.index),
        type: found.joint.type,
        origin: [...j.origin] as Vec3,
        axis: [...j.axis] as Vec3,
      },
    ];
  });

  let frames: SkeletonFrame[];
  if (dhFrame.size) {
    frames = [{ label: '{0}', matrix: linkFrame.get(base) ?? IDENTITY }];
    for (const f of reply.dh_frames ?? []) {
      const found = byName.get(f.name);
      const tag = found ? jointTag(draft, found.index) : f.name;
      frames.push({ label: `{${tag.replace(/^J/, '')}}`, matrix: f.matrix });
    }
  } else {
    frames = reply.frames.map((f) => ({ label: f.name, matrix: f.matrix }));
  }
  return { bones, joints: skeletonJoints, frames, tools };
}

/** The bounding radius of everything drawn, about the base (for the camera). */
export function reach(skeleton: Skeleton): number {
  let r = 0;
  const see = (p: Vec3) => (r = Math.max(r, Math.hypot(...p)));
  for (const [a, b] of skeleton.bones) {
    see(a);
    see(b);
  }
  for (const t of skeleton.tools) see(t.position);
  return r;
}
