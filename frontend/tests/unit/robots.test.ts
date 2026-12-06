import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { ROBOT_TYPES } from '../../src/api/messages';
import { InterferenceChecker } from '../../src/collision/interference';
import { buildLegacyRobot } from '../../src/robots';
import { golden } from './golden';

// Collision part counts in the v4 self-test report.
const V4_PARTS = { articulated: 38, scara: 19 } as const;

describe.each(ROBOT_TYPES)('legacy %s rig', (robot) => {
  const cfg = golden.geometry;
  const rig = buildLegacyRobot(robot, cfg);

  it('has the same collision parts as v4', () => {
    expect(new InterferenceChecker(rig.root).parts.length).toBe(V4_PARTS[robot]);
  });

  it('draws the TCP where the v4 FK puts it (< 0.001 mm)', () => {
    const joints = cfg[robot].joints;
    const inLimits = golden.robots[robot].fk.filter((c) =>
      c.q_ui.every((v, i) => v >= joints[i]!.min && v <= joints[i]!.max),
    );
    expect(inLimits.length).toBeGreaterThan(200);
    const p = new THREE.Vector3();
    let worst = 0;
    for (const c of inLimits) {
      rig.applyJoints(c.q_ui);
      rig.root.updateMatrixWorld(true);
      rig.tcp.getWorldPosition(p);
      const e = c.result.ee_pos;
      worst = Math.max(worst, Math.hypot(p.x - e.x, p.y - e.y, p.z - e.z));
    }
    // ee_pos is rounded to 1e-6 m by the API, so allow that plus float error.
    expect(worst * 1000).toBeLessThan(0.001);
  });

  it('is collision-free at home', () => {
    rig.applyJoints(cfg[robot].home);
    expect(new InterferenceChecker(rig.root).check().hits).toEqual([]);
  });
});
