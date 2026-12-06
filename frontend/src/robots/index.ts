import type { LegacyConfig, RobotType } from '../api/messages';
import { buildLegacyArticulated } from './legacyArticulated';
import { buildLegacyScara } from './legacyScara';
import type { RobotRig } from './types';

/** The two hand-built v4 robots. Phase 1.5 Step 3 replaces this with one generic builder. */
export function buildRobot(type: RobotType, cfg: LegacyConfig): RobotRig {
  return type === 'articulated' ? buildLegacyArticulated(cfg.articulated) : buildLegacyScara(cfg.scara);
}
