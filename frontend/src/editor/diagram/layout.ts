/**
 * The kinematic diagram's layout (P6-T8): what to draw in each view, as plain
 * data (no DOM), from the backend's preview and the draft robot file.
 *
 * - `buildModel` reads the preview's frames and joints (world, SI) and the
 *   draft's joint types and tree. It computes no pose (ADR-0001).
 * - `layoutView` projects that model onto one view (`project.ts`) and picks
 *   each symbol: a revolute joint whose axis points at the viewer is a circle
 *   with a dot, one in the plane a cylinder; a prismatic joint is a sleeve
 *   (a square box when seen end-on); the base is hatched; each free end of
 *   the chain gets a gripper.
 */
import type { EditorDraft, EditorPreview, Vec3Tuple } from '../../api/messages';
import {
  type Fit,
  type ScreenPoint,
  type View,
  directionOnScreen,
  fitPoints,
  isEndOn,
  project,
  toScreen,
  translation,
} from './project';

export type JointKind = 'revolute' | 'prismatic';

/** A moving joint, in the robot's `joint_order`. */
export interface DiagramJoint {
  name: string;
  /** 1-based, in `joint_order`. */
  index: number;
  kind: JointKind;
  /** The textbook joint variable: `θ1` (revolute) or `d3` (prismatic). */
  label: string;
  /** The world point the axis passes through (m). */
  origin: Vec3Tuple;
  /** Unit axis, world. */
  axis: Vec3Tuple;
}

/** A free end of the chain, where the tool is drawn. */
export interface DiagramTool {
  link: string;
  at: Vec3Tuple;
  /** The chain's points from the tool back to the base, nearest first (for the gripper's direction). */
  trail: Vec3Tuple[];
}

export interface DiagramModel {
  /** The base link's frame origin. */
  base: Vec3Tuple;
  joints: DiagramJoint[];
  /** The links, as straight lines between joint points (world). */
  segments: [Vec3Tuple, Vec3Tuple][];
  tools: DiagramTool[];
  /** Each link frame's origin, by link name, in the preview's order. */
  frames: { name: string; origin: Vec3Tuple }[];
}

interface DraftJoint {
  name: string;
  type: string;
  parent: string;
  child: string;
}

/** The draft's joints that name a parent and a child (the rest are the loader's problems, not ours). */
function draftJoints(draft: EditorDraft | null): DraftJoint[] {
  const joints = draft?.['joints'];
  if (!Array.isArray(joints)) return [];
  const out: DraftJoint[] = [];
  for (const j of joints as unknown[]) {
    if (typeof j !== 'object' || j === null) continue;
    const { name, type, parent, child } = j as Record<string, unknown>;
    if (typeof name === 'string' && typeof parent === 'string' && typeof child === 'string') {
      out.push({ name, type: typeof type === 'string' ? type : 'revolute', parent, child });
    }
  }
  return out;
}

const same = (a: Vec3Tuple, b: Vec3Tuple): boolean =>
  Math.abs(a[0] - b[0]) < 1e-12 && Math.abs(a[1] - b[1]) < 1e-12 && Math.abs(a[2] - b[2]) < 1e-12;

/** What the diagram draws for a preview (and the draft it came from, for joint types and the tree). */
export function buildModel(preview: EditorPreview, draft: EditorDraft | null): DiagramModel {
  const frames = preview.frames.map((f) => ({ name: f.name, origin: translation(f.matrix) }));
  const origin = new Map(frames.map((f) => [f.name, f.origin]));
  const tree = draftJoints(draft);
  const byName = new Map(tree.map((j) => [j.name, j]));

  const joints: DiagramJoint[] = preview.joints.map((j, i) => {
    const kind: JointKind = byName.get(j.name)?.type === 'prismatic' ? 'prismatic' : 'revolute';
    return {
      name: j.name,
      index: i + 1,
      kind,
      label: `${kind === 'prismatic' ? 'd' : 'θ'}${i + 1}`,
      origin: j.origin,
      axis: j.axis,
    };
  });
  const jointOrigin = new Map(joints.map((j) => [j.name, j.origin]));

  const baseName = typeof draft?.['base_link'] === 'string' ? (draft['base_link'] as string) : frames[0]?.name;
  const base = (baseName !== undefined ? origin.get(baseName) : undefined) ?? [0, 0, 0];

  const segments: [Vec3Tuple, Vec3Tuple][] = [];
  const push = (a: Vec3Tuple, b: Vec3Tuple): void => {
    if (!same(a, b)) segments.push([a, b]);
  };
  // The points of each joint from its child back to its parent: child frame, joint point, parent frame.
  const pointsOf = new Map<string, Vec3Tuple[]>();
  const parentJoint = new Map<string, DraftJoint>(); // child link -> the joint that carries it
  for (const j of tree) {
    const p = origin.get(j.parent);
    const c = origin.get(j.child);
    if (p === undefined || c === undefined) continue;
    const at = jointOrigin.get(j.name);
    if (at !== undefined) {
      push(p, at);
      push(at, c);
      pointsOf.set(j.child, [c, at, p]);
    } else {
      push(p, c);
      pointsOf.set(j.child, [c, p]);
    }
    parentJoint.set(j.child, j);
  }

  let tools: DiagramTool[];
  if (tree.length > 0) {
    const parents = new Set(tree.map((j) => j.parent));
    tools = [];
    for (const [link, points] of pointsOf) {
      if (parents.has(link)) continue;
      // Walk back to the base for the gripper's direction.
      const trail: Vec3Tuple[] = [...points];
      let up = parentJoint.get(parentJoint.get(link)!.parent);
      for (let guard = 0; up !== undefined && guard < 64; guard++) {
        trail.push(...(pointsOf.get(up.child) ?? []).slice(1));
        up = parentJoint.get(up.parent);
      }
      tools.push({ link, at: points[0]!, trail: trail.slice(1) });
    }
  } else {
    // No tree (no draft): the frames in order are the chain.
    for (let i = 1; i < frames.length; i++) push(frames[i - 1]!.origin, frames[i]!.origin);
    const last = frames.at(-1);
    tools =
      last !== undefined && frames.length > 1
        ? [{ link: last.name, at: last.origin, trail: frames.slice(0, -1).reverse().map((f) => f.origin) }]
        : [];
  }
  return { base, joints, segments, tools, frames };
}

/** Every world point the diagram draws, for `fitPoints`. */
export function modelPoints(model: DiagramModel): Vec3Tuple[] {
  return [model.base, ...model.frames.map((f) => f.origin), ...model.joints.map((j) => j.origin)];
}

export function fitModel(model: DiagramModel): Fit {
  return fitPoints(modelPoints(model));
}

// ---------------------------------------------------------------------------
// One view

/** The symbol radius, in SVG units. */
export const R = 9;

export type SymbolName = 'circle-dot' | 'cylinder' | 'sleeve' | 'sleeve-end';

export interface JointMark {
  joint: string;
  index: number;
  kind: JointKind;
  label: string;
  symbol: SymbolName;
  x: number;
  y: number;
  /** The axis's direction on the screen, degrees from +x toward +y (down); 0 when end-on. */
  angle: number;
  /** Toward the viewer (m): nearer joints are drawn later. */
  depth: number;
}

export interface Line {
  x1: number;
  y1: number;
  x2: number;
  y2: number;
}

export interface BaseMark {
  x: number;
  y: number;
  /** `ground`: a hatched ground line under a stem (side and front); `plate`: a hatched square (top). */
  style: 'ground' | 'plate';
  /** The outline (ground line and stem, or the plate's square), then the hatching. */
  outline: Line[];
  hatch: Line[];
}

export interface ToolMark {
  link: string;
  x: number;
  y: number;
  /** Where the gripper points, degrees from +x toward +y; null when the chain points at the viewer. */
  angle: number | null;
}

export interface LabelMark {
  joint: string;
  text: string;
  x: number;
  y: number;
  anchor: 'start' | 'end';
}

export interface ViewLayout {
  view: View;
  size: number;
  links: Line[];
  base: BaseMark;
  joints: JointMark[];
  tools: ToolMark[];
  labels: LabelMark[];
}

const deg = (rad: number): number => (rad * 180) / Math.PI;

function symbolFor(kind: JointKind, endOn: boolean): SymbolName {
  if (kind === 'prismatic') return endOn ? 'sleeve-end' : 'sleeve';
  return endOn ? 'circle-dot' : 'cylinder';
}

function baseMark(at: ScreenPoint, view: View): BaseMark {
  const { x, y } = at;
  if (view.name === 'top') {
    const h = 1.6 * R;
    const outline: Line[] = [
      { x1: x - h, y1: y - h, x2: x + h, y2: y - h },
      { x1: x + h, y1: y - h, x2: x + h, y2: y + h },
      { x1: x + h, y1: y + h, x2: x - h, y2: y + h },
      { x1: x - h, y1: y + h, x2: x - h, y2: y - h },
    ];
    // Lines u + w = c across the square (u, w from its top-left corner, w down), clipped to it.
    const hatch: Line[] = [];
    const side = 2 * h;
    for (let k = 1; k < 6; k++) {
      const c = (k * 2 * side) / 6;
      const [a, b] = c <= side ? [[0, c], [c, 0]] : [[c - side, side], [side, c - side]];
      hatch.push({ x1: x - h + a[0]!, y1: y - h + a[1]!, x2: x - h + b[0]!, y2: y - h + b[1]! });
    }
    return { x, y, style: 'plate', outline, hatch };
  }
  const gy = y + 1.8 * R;
  const half = 2.2 * R;
  const outline: Line[] = [
    { x1: x, y1: y, x2: x, y2: gy },
    { x1: x - half, y1: gy, x2: x + half, y2: gy },
  ];
  const hatch: Line[] = [];
  const n = 6;
  for (let k = 0; k < n; k++) {
    const hx = x - half + ((k + 1) * 2 * half) / n;
    hatch.push({ x1: hx, y1: gy, x2: hx - 0.7 * R, y2: gy + 0.7 * R });
  }
  return { x, y, style: 'ground', outline, hatch };
}

interface Box {
  x0: number;
  y0: number;
  x1: number;
  y1: number;
}

const overlaps = (a: Box, b: Box): boolean => a.x0 < b.x1 && b.x0 < a.x1 && a.y0 < b.y1 && b.y0 < a.y1;

/** Place each joint's label next to it, away from the other labels and the symbols. */
function placeLabels(joints: JointMark[], size: number): LabelMark[] {
  const taken: Box[] = joints.map((j) => ({ x0: j.x - R, y0: j.y - R, x1: j.x + R, y1: j.y + R }));
  const out: LabelMark[] = [];
  for (const j of [...joints].sort((a, b) => a.index - b.index)) {
    const w = 7 * [...j.label].length + 2;
    const h = 12;
    const tries: [number, number, 'start' | 'end'][] = [];
    for (const ring of [1, 2, 3]) {
      const d = R + 3 + (ring - 1) * 12;
      tries.push([d, -d + 4, 'start'], [-d, -d + 4, 'end'], [d, d + 8, 'start'], [-d, d + 8, 'end']);
    }
    let pick: LabelMark | null = null;
    for (const [dx, dy, anchor] of tries) {
      const x = j.x + dx;
      const y = j.y + dy; // the text baseline
      const box = anchor === 'start' ? { x0: x, y0: y - h + 2, x1: x + w, y1: y + 2 } : { x0: x - w, y0: y - h + 2, x1: x, y1: y + 2 };
      const inside = box.x0 >= 0 && box.y0 >= 0 && box.x1 <= size && box.y1 <= size;
      if (inside && !taken.some((t) => overlaps(t, box))) {
        taken.push(box);
        pick = { joint: j.joint, text: j.label, x, y, anchor };
        break;
      }
    }
    out.push(pick ?? { joint: j.joint, text: j.label, x: j.x + R + 3, y: j.y - R + 1, anchor: 'start' });
  }
  return out;
}

/** What to draw in `view`, with every view of the robot sharing `fit`. */
export function layoutView(model: DiagramModel, view: View, fit: Fit): ViewLayout {
  const screen = (p: Vec3Tuple): ScreenPoint => toScreen(p, view, fit);
  const links = model.segments.map(([a, b]) => {
    const p = screen(a);
    const q = screen(b);
    return { x1: p.x, y1: p.y, x2: q.x, y2: q.y };
  });
  const joints = model.joints
    .map((j): JointMark => {
      const at = screen(j.origin);
      const endOn = isEndOn(j.axis, view);
      const d = directionOnScreen(j.axis, view);
      return {
        joint: j.name,
        index: j.index,
        kind: j.kind,
        label: j.label,
        symbol: symbolFor(j.kind, endOn),
        x: at.x,
        y: at.y,
        angle: endOn ? 0 : deg(Math.atan2(d.y, d.x)),
        depth: project(j.origin, view).depth,
      };
    })
    // Far to near, so the nearer symbol is on top; joint order breaks ties.
    .sort((a, b) => a.depth - b.depth || a.index - b.index);
  const tools = model.tools.map((t): ToolMark => {
    const at = screen(t.at);
    let angle: number | null = null;
    for (const p of t.trail) {
      const q = screen(p);
      if (Math.hypot(at.x - q.x, at.y - q.y) > 0.5) {
        angle = deg(Math.atan2(at.y - q.y, at.x - q.x));
        break;
      }
    }
    return { link: t.link, x: at.x, y: at.y, angle };
  });
  return {
    view,
    size: fit.size,
    links,
    base: baseMark(screen(model.base), view),
    joints,
    tools,
    labels: placeLabels(joints, fit.size),
  };
}
