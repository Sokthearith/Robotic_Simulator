import { readFileSync } from 'node:fs';

/** The two v4 robots, which have golden baselines. */
export const V4_ROBOTS = ['articulated', 'scara'] as const;
export type V4Robot = (typeof V4_ROBOTS)[number];

type XYZ = { x: number; y: number; z: number };

/** The parts of the frozen v4 baselines these tests use. Points are v4's Y-up world. */
export interface Golden {
  geometry: Record<V4Robot, { joints: { min: number; max: number }[]; home: number[] }>;
  robots: Record<
    V4Robot,
    {
      fk: { q_ui: number[]; result: { ee_pos: XYZ } }[];
      ik: Record<string, { target: [number, number, number] }[]>;
    }
  >;
}

/** The v4 FK/IK baselines written by tools/make_v4_baselines.py. */
export const golden: Golden = JSON.parse(
  readFileSync(new URL('../../../backend/tests/golden/v4_fk_ik.json', import.meta.url), 'utf-8'),
);

export interface V4Part {
  body: string;
  name: string;
  collide: boolean;
  shape:
    | { type: 'box'; size: [number, number, number] }
    | { type: 'cyl'; r_top: number; r_bottom: number; height: number; r_inner: number; segments: number }
    | { type: 'hull'; r1: number; r2: number; length: number; thickness: number; holes: { x: number; y: number; r: number }[] };
  material: { color: string; metalness: number; roughness: number };
  /** Column-major world matrix (Y-up) at each pose. */
  world: number[][];
}

/**
 * Every v4 part (shape, material, world pose at 4 joint poses), recorded from
 * the v4 mesh builders before they were deleted. Frozen: never regenerate it.
 */
export const v4Parts: Record<V4Robot, { poses_ui: number[][]; tcp: number[][]; parts: V4Part[] }> = JSON.parse(
  readFileSync(new URL('../../../backend/tests/golden/v4_parts.json', import.meta.url), 'utf-8'),
);

/** A v4 Y-up point in the Z-up frame (ADR-0002). */
export function zup(p: XYZ | readonly number[]): [number, number, number] {
  const [x, y, z] = Array.isArray(p) ? p : [(p as XYZ).x, (p as XYZ).y, (p as XYZ).z];
  return [x!, -z!, y!];
}
