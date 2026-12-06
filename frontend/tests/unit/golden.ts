import { readFileSync } from 'node:fs';
import type { LegacyConfig, RobotType, SolverResult } from '../../src/api/messages';

export interface Golden {
  geometry: LegacyConfig;
  robots: Record<
    RobotType,
    {
      fk: { q_ui: number[]; result: SolverResult }[];
      ik: Record<string, { target: [number, number, number]; result: SolverResult }[]>;
    }
  >;
}

/** The v4 baselines written by tools/make_v4_baselines.py. */
export const golden: Golden = JSON.parse(
  readFileSync(new URL('../../../backend/tests/golden/v4_fk_ik.json', import.meta.url), 'utf-8'),
);
