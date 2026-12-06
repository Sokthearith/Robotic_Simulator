/**
 * Browser self-test (open `/?selftest=1`), ported unchanged from v4:
 *
 * 1. Drawn TCP vs backend FK at 60 random joint states.
 * 2. Joint-space interference sweep over a fixed grid.
 * 3. Interference and IK error along the three auto paths (180 samples each).
 *
 * The report is posted to `/api/report` (when the backend runs with
 * `--report`) and exposed as `window.__selftestReport` for Playwright, which
 * compares it with `legacy/v4/robot_visualizer_4_selftest.json`.
 */
import * as THREE from 'three';
import type { RobotType, Vec3Json } from '../api/messages';
import { ROBOT_TYPES } from '../api/messages';
import { postReport, solveFk, solveIk } from '../api/rest';
import type { App } from '../app/controller';
import { PATH_TYPES, pathTarget } from '../app/paths';

export interface PathReport {
  samples: number;
  max_err_mm: number;
  max_tilt_deg: number;
  clamped: number;
  interference: number;
  examples: { target: Vec3Json; q: number[]; hits: string[] }[];
}

export interface RobotReport {
  parts: number;
  fk_samples: number;
  fk_max_dev_mm: number;
  sweep_poses: number;
  sweep_hits: Record<string, { bodies: string; count: number; example: number[] }>;
  home_hits?: string[];
  paths: Record<string, PathReport>;
}

export interface SelfTestReport {
  robots: Partial<Record<RobotType, RobotReport>>;
}

declare global {
  interface Window {
    __selftestReport?: SelfTestReport;
  }
}

function linspace(a: number, b: number, n: number): number[] {
  return Array.from({ length: n }, (_, i) => a + ((b - a) * i) / (n - 1));
}

/** The v4 sweep grids. Moved into the robot description in Phase 1.5 Step 3. */
const SWEEP_GRID: Record<RobotType, number[][]> = {
  articulated: [[0], linspace(-60, 110, 9), linspace(-140, 30, 9), [-90, 0, 45, 90], linspace(-110, 110, 9), [0, 90]],
  scara: [[-135, -45, 0, 90, 135], linspace(-140, 140, 15), linspace(0, 300, 7), [0, 90]],
};

export async function runSelfTest(app: App): Promise<SelfTestReport> {
  app.mode = 'selftest';
  const out = app.ui.selftestOutput;
  out.classList.remove('hidden');
  const report: SelfTestReport = { robots: {} };

  for (const robot of ROBOT_TYPES) {
    app.setRobot(robot, false);
    const cfg = app.cfg[robot];
    const R: RobotReport = {
      parts: app.checker.parts.length,
      fk_samples: 0,
      fk_max_dev_mm: 0,
      sweep_poses: 0,
      sweep_hits: {},
      paths: {},
    };

    // 1) Drawn TCP vs backend FK at random joint states
    const p = new THREE.Vector3();
    for (let k = 0; k < 60; k++) {
      const q = cfg.joints.map((j) => j.min + Math.random() * (j.max - j.min));
      app.jointValues = q;
      app.updateMesh();
      app.rig.root.updateMatrixWorld(true);
      app.rig.tcp.getWorldPosition(p);
      const res = await solveFk({ robot_type: robot, q });
      const d = Math.hypot(p.x - res.ee_pos.x, p.y - res.ee_pos.y, p.z - res.ee_pos.z) * 1000;
      R.fk_max_dev_mm = Math.max(R.fk_max_dev_mm, d);
      R.fk_samples++;
    }

    // 2) Joint-space sweep: home pose + grid
    const grid = SWEEP_GRID[robot];
    app.jointValues = [...cfg.home];
    app.updateMesh();
    R.home_hits = app.checker.check().hits.map((h) => `${h.a} <-> ${h.b}`);
    const idx = grid.map(() => 0);
    let done = false;
    while (!done) {
      app.jointValues = idx.map((v, i) => grid[i]![v]!);
      app.updateMesh();
      for (const h of app.checker.check().hits) {
        const key = `${h.a} <-> ${h.b}`;
        R.sweep_hits[key] ??= { bodies: h.bodies, count: 0, example: app.jointValues.map((v) => Math.round(v)) };
        R.sweep_hits[key].count++;
      }
      R.sweep_poses++;
      if (R.sweep_poses % 400 === 0) {
        out.textContent = `${robot}: sweep ${R.sweep_poses} poses...`;
        await new Promise((r) => setTimeout(r, 0));
      }
      let k = idx.length - 1;
      while (k >= 0) {
        idx[k]!++;
        if (idx[k]! < grid[k]!.length) break;
        idx[k] = 0;
        k--;
      }
      if (k < 0) done = true;
    }

    // 3) Auto trajectories through the backend IK
    for (const path of PATH_TYPES) {
      const P: PathReport = { samples: 0, max_err_mm: 0, max_tilt_deg: 0, clamped: 0, interference: 0, examples: [] };
      const span = path === 'box' ? 7.5 : 2 * Math.PI;
      for (let i = 0; i < 180; i++) {
        const tgt = pathTarget(robot, path, (span * i) / 180);
        const res = await solveIk({ robot_type: robot, ...tgt });
        app.jointValues = res.q_ui.slice();
        app.updateMesh();
        const hits = app.checker.check().hits;
        P.samples++;
        P.max_err_mm = Math.max(P.max_err_mm, res.error_mm);
        P.max_tilt_deg = Math.max(P.max_tilt_deg, res.tool_tilt_deg);
        if (res.clamped) P.clamped++;
        if (hits.length) {
          P.interference++;
          if (P.examples.length < 3) {
            P.examples.push({ target: tgt, q: app.jointValues, hits: hits.map((h) => `${h.a} <-> ${h.b}`) });
          }
        }
      }
      R.paths[path] = P;
    }
    report.robots[robot] = R;
  }

  out.textContent = JSON.stringify(report, null, 2);
  window.__selftestReport = report;
  try {
    await postReport(report);
  } catch {
    // Expected unless the backend runs with --report.
  }
  document.title = 'SELFTEST DONE';
  return report;
}
