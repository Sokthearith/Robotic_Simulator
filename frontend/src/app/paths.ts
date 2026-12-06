/**
 * Parametric auto trajectories, unchanged from v4. Each one stays inside its
 * robot's reachable, collision-free zone (v4 Y-up world, metres).
 *
 * tools/make_v4_baselines.py has a 1:1 Python port for the golden IK tests;
 * keep the two in step until paths come from the robot description.
 */
import type { RobotType, Vec3Json } from '../api/messages';

export type PathType = 'lissajous' | 'circle' | 'box';
export const PATH_TYPES: readonly PathType[] = ['lissajous', 'circle', 'box'];

export function smoothstep(u: number): number {
  u = Math.min(1, Math.max(0, u));
  return u * u * (3 - 2 * u);
}

export function pickAndPlace(
  t: number,
  A: readonly [number, number],
  B: readonly [number, number],
  yHi: number,
  yLo: number,
): Vec3Json {
  const ph = (t * 0.8) % 6;
  const k = Math.floor(ph);
  const u = smoothstep(ph - k);
  const lerp = (a: number, b: number) => a + (b - a) * u;
  switch (k) {
    case 0:
      return { x: A[0], y: lerp(yHi, yLo), z: A[1] };
    case 1:
      return { x: A[0], y: lerp(yLo, yHi), z: A[1] };
    case 2:
      return { x: lerp(A[0], B[0]), y: yHi, z: lerp(A[1], B[1]) };
    case 3:
      return { x: B[0], y: lerp(yHi, yLo), z: B[1] };
    case 4:
      return { x: B[0], y: lerp(yLo, yHi), z: B[1] };
    default:
      return { x: lerp(B[0], A[0]), y: yHi, z: lerp(B[1], A[1]) };
  }
}

export function pathTarget(robot: RobotType, type: PathType, t: number): Vec3Json {
  if (robot === 'scara') {
    if (type === 'lissajous') return { x: 0.38 * Math.sin(t), y: 0.17 + 0.1 * Math.sin(3 * t), z: 0.38 + 0.14 * Math.sin(2 * t) };
    if (type === 'circle') return { x: 0.17 * Math.cos(t), y: 0.12, z: 0.42 + 0.17 * Math.sin(t) };
    return pickAndPlace(t, [-0.3, 0.3], [0.3, 0.3], 0.26, 0.05);
  }
  if (type === 'lissajous') return { x: 0.35 * Math.sin(t), y: 0.25 + 0.15 * Math.sin(3 * t), z: 0.35 + 0.12 * Math.sin(2 * t) };
  if (type === 'circle') return { x: 0.2 * Math.cos(t), y: 0.28, z: 0.42 + 0.2 * Math.sin(t) };
  return pickAndPlace(t, [-0.3, 0.35], [0.3, 0.35], 0.3, 0.06);
}
