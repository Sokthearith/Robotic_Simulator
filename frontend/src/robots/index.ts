import type { LegacyConfig, RobotType } from '../api/messages';
import { buildLegacyArticulated } from './legacyArticulated';
import { buildLegacyScara } from './legacyScara';
import type { RobotRig } from './types';

/**
 * The two hand-built v4 robots. The app draws robots with the generic
 * `viewer/buildRobot.ts` since Phase 1.5 Step 3; these stay only as the
 * reference for the v4 parts baseline and the builder comparison tests, and
 * are deleted in the Phase 1.5 final integration.
 */
export function buildLegacyRobot(type: RobotType, cfg: LegacyConfig): RobotRig {
  return type === 'articulated' ? buildLegacyArticulated(cfg.articulated) : buildLegacyScara(cfg.scara);
}
