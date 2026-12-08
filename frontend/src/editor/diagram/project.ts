/**
 * The kinematic diagram's projections (P6-T8): world points (Z-up, metres,
 * ADR-0002) onto the side, front and top views, then onto the SVG.
 *
 * Pure functions, no DOM. The points come from the backend
 * (`POST /api/editor/preview`, ADR-0001): this file only projects them, it
 * never computes a pose.
 */
import type { Vec3Tuple } from '../../api/messages';

export type ViewName = 'side' | 'front' | 'top';

/**
 * One orthographic view: `u` points right on the screen, `v` up, `n` toward
 * the viewer (`u × v = n`, right-handed).
 */
export interface View {
  name: ViewName;
  title: string;
  /** Which way the screen axes point, for the view's caption: "x →, z ↑". */
  axes: { right: string; up: string };
  u: Vec3Tuple;
  v: Vec3Tuple;
  n: Vec3Tuple;
}

/**
 * Side: from −y (x right, z up). Front: from +x (y right, z up). Top: from +z
 * (x right, y up). The side and front views share the height, the side and
 * top views share x, as in a technical drawing.
 */
export const VIEWS: Record<ViewName, View> = {
  side: { name: 'side', title: 'Side', axes: { right: 'x', up: 'z' }, u: [1, 0, 0], v: [0, 0, 1], n: [0, -1, 0] },
  front: { name: 'front', title: 'Front', axes: { right: 'y', up: 'z' }, u: [0, 1, 0], v: [0, 0, 1], n: [1, 0, 0] },
  top: { name: 'top', title: 'Top', axes: { right: 'x', up: 'y' }, u: [1, 0, 0], v: [0, 1, 0], n: [0, 0, 1] },
};

export const VIEW_ORDER: readonly ViewName[] = ['side', 'front', 'top'];

export function dot(a: Vec3Tuple, b: Vec3Tuple): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/** A point in a view: `u` right, `v` up (metres), `depth` toward the viewer. */
export interface Projected {
  u: number;
  v: number;
  depth: number;
}

export function project(p: Vec3Tuple, view: View): Projected {
  return { u: dot(p, view.u), v: dot(p, view.v), depth: dot(p, view.n) };
}

/** The translation of a 4×4 row-major matrix (the backend's `frames[].matrix`). */
export function translation(m: readonly number[]): Vec3Tuple {
  return [m[3] ?? 0, m[7] ?? 0, m[11] ?? 0];
}

/** cos 45°: an axis at least this much toward the viewer is drawn end-on. */
export const END_ON = Math.SQRT1_2;

/** Whether a unit `axis` points (mostly) toward or away from the viewer of `view`. */
export function isEndOn(axis: Vec3Tuple, view: View): boolean {
  return Math.abs(dot(axis, view.n)) >= END_ON;
}

/**
 * Where the views land on the screen. All three views share one scale (so a
 * link is as long in each), and the centre of the robot's bounding box is
 * the centre of each square view.
 */
export interface Fit {
  /** The side of each view's square `viewBox`, in SVG units. */
  size: number;
  /** SVG units per metre. */
  scale: number;
  /** The world point drawn at the centre of every view. */
  center: Vec3Tuple;
}

/** The smallest extent a fit uses (m), so a robot of one point still has a scale. */
export const MIN_EXTENT = 0.05;

/** Fit `points` into square views of `size` units with `pad` units left at each edge. */
export function fitPoints(points: readonly Vec3Tuple[], size = 320, pad = 44): Fit {
  if (points.length === 0) return { size, scale: (size - 2 * pad) / MIN_EXTENT, center: [0, 0, 0] };
  const lo: Vec3Tuple = [Infinity, Infinity, Infinity];
  const hi: Vec3Tuple = [-Infinity, -Infinity, -Infinity];
  for (const p of points) {
    for (let i = 0; i < 3; i++) {
      lo[i] = Math.min(lo[i]!, p[i]!);
      hi[i] = Math.max(hi[i]!, p[i]!);
    }
  }
  const extent = Math.max(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2], MIN_EXTENT);
  return {
    size,
    scale: (size - 2 * pad) / extent,
    center: [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2],
  };
}

/** A point on the SVG: `x` right, `y` down. */
export interface ScreenPoint {
  x: number;
  y: number;
}

/** Where world point `p` is drawn in `view`. */
export function toScreen(p: Vec3Tuple, view: View, fit: Fit): ScreenPoint {
  const q = project(p, view);
  const c = project(fit.center, view);
  return { x: fit.size / 2 + (q.u - c.u) * fit.scale, y: fit.size / 2 - (q.v - c.v) * fit.scale };
}

/** A world direction on the screen (`y` down), not normalised. */
export function directionOnScreen(d: Vec3Tuple, view: View): ScreenPoint {
  return { x: dot(d, view.u), y: -dot(d, view.v) };
}
