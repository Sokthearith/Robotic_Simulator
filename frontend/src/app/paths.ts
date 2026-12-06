/**
 * Auto trajectories for the IK target, from the robot file's `display.paths`
 * (docs/ROBOT_DESCRIPTION.md §8a). Z-up, metres.
 *
 * The shapes are v4's: a 3D Lissajous figure, a circle and pick-and-place
 * ("box"). robots/articulated.yaml and scara.yaml carry v4's parameters,
 * converted to Z-up, so the targets equal v4's (frontend/tests/unit/paths.test.ts).
 */
import type { DisplayPathsJson, Vec3 } from '../api/messages';

export type PathType = 'lissajous' | 'circle' | 'box';
export const PATH_TYPES: readonly PathType[] = ['lissajous', 'circle', 'box'];

/** One full loop of each path, in path time `t`. Pick-and-place takes 6 phases at 0.8/s. */
export const PATH_PERIOD: Record<PathType, number> = { lissajous: 2 * Math.PI, circle: 2 * Math.PI, box: 7.5 };

export function smoothstep(u: number): number {
  u = Math.min(1, Math.max(0, u));
  return u * u * (3 - 2 * u);
}

/** Down at `a`, up, across to `b`, down, up, back across: six eased phases. */
export function pickAndPlace(
  t: number,
  a: readonly [number, number],
  b: readonly [number, number],
  zHigh: number,
  zLow: number,
): Vec3 {
  const ph = (t * 0.8) % 6;
  const k = Math.floor(ph);
  const u = smoothstep(ph - k);
  const lerp = (p: number, q: number) => p + (q - p) * u;
  switch (k) {
    case 0:
      return [a[0], a[1], lerp(zHigh, zLow)];
    case 1:
      return [a[0], a[1], lerp(zLow, zHigh)];
    case 2:
      return [lerp(a[0], b[0]), lerp(a[1], b[1]), zHigh];
    case 3:
      return [b[0], b[1], lerp(zHigh, zLow)];
    case 4:
      return [b[0], b[1], lerp(zLow, zHigh)];
    default:
      return [lerp(b[0], a[0]), lerp(b[1], a[1]), zHigh];
  }
}

/** The paths a robot file defines, in button order. */
export function availablePaths(paths: DisplayPathsJson): PathType[] {
  return PATH_TYPES.filter((type) => paths[type] !== null);
}

/** The target at path time `t`, or null if the robot has no such path. */
export function pathTarget(paths: DisplayPathsJson, type: PathType, t: number): Vec3 | null {
  switch (type) {
    case 'lissajous': {
      const p = paths.lissajous;
      if (!p) return null;
      return [0, 1, 2].map((i) => p.center[i]! + p.amplitude[i]! * Math.sin(p.frequency[i]! * t)) as Vec3;
    }
    case 'circle': {
      const p = paths.circle;
      if (!p) return null;
      return [p.center[0] + p.radius * Math.cos(t), p.center[1] - p.radius * Math.sin(t), p.center[2]];
    }
    case 'box': {
      const p = paths.box;
      if (!p) return null;
      return pickAndPlace(t, p.a, p.b, p.z_high, p.z_low);
    }
  }
}
