/**
 * Browser self-test (open `/?selftest=1`), ported from v4. For every robot
 * file that loads:
 *
 * 1. Drawn TCP vs backend FK (`fk.compute`) at 60 random joint states within the limits.
 * 2. Joint-space interference sweep: the home pose, then every pose of the
 *    `collision.sweep` grid.
 * 3. Interference and IK error along each of the robot's `display.paths`
 *    (180 samples each), solved one after another by `ik.solve`, so each
 *    solve starts from the previous answer, as in v4.
 *
 * Nothing here names a robot: a new robot file is tested with no code change.
 * Errors are rounded like v4's report (0.01 mm, 0.01°).
 *
 * The report is posted to `/api/report` (when the backend runs with
 * `--report`) and exposed as `window.__selftestReport` for Playwright, which
 * compares the v4 robots with `legacy/v4/robot_visualizer_4_selftest.json`.
 */
import * as THREE from 'three';
import type { Vec3 } from '../api/messages';
import { postReport } from '../api/rest';
import type { App } from '../app/controller';
import { PATH_PERIOD, availablePaths, pathTarget } from '../app/paths';
import { fromSi, jointRange } from '../robots/description';

export interface PathReport {
  samples: number;
  max_err_mm: number;
  max_tilt_deg: number;
  clamped: number;
  interference: number;
  examples: { target: Vec3; q: number[]; hits: string[] }[];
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
  robots: Record<string, RobotReport>;
}

declare global {
  interface Window {
    __selftestReport?: SelfTestReport;
  }
}

const round2 = (v: number) => Math.round(v * 100) / 100;

export async function runSelfTest(app: App): Promise<SelfTestReport> {
  app.mode = 'selftest';
  const out = app.ui.selftestOutput;
  out.classList.remove('hidden');
  const report: SelfTestReport = { robots: {} };

  for (const { name } of app.robots.filter((r) => r.joints !== null)) {
    out.textContent = `${name}: loading...`;
    await app.setRobot(name);
    const { rig, model, ws } = app;
    const { joints } = rig;
    const tcpName = model.end_effectors[0]!.name;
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
      const q = joints.map((j) => {
        const [lo, hi] = jointRange(j);
        return lo + Math.random() * (hi - lo);
      });
      rig.setJointPositions(q);
      rig.root.updateMatrixWorld(true);
      rig.tcp.getWorldPosition(p); // three.js Y-up world
      const m = (await ws.request({ type: 'fk.compute', q })).ee[tcpName]!;
      // Backend Z-up (x, y, z) is (x, z, -y) in the Y-up scene.
      const d = Math.hypot(p.x - m[3]!, p.y - m[11]!, p.z + m[7]!) * 1000;
      R.fk_max_dev_mm = Math.max(R.fk_max_dev_mm, d);
      R.fk_samples++;
    }

    // 2) Joint-space sweep: home pose + grid (SI, in joint order)
    const grid = model.collision.sweep;
    rig.setJointPositions(model.home);
    R.home_hits = app.checker.check().hits.map((h) => `${h.a} <-> ${h.b}`);
    const idx = grid.map(() => 0);
    let done = grid.length === 0;
    while (!done) {
      const q = idx.map((v, i) => grid[i]![v]!);
      rig.setJointPositions(q);
      for (const h of app.checker.check().hits) {
        const key = `${h.a} <-> ${h.b}`;
        R.sweep_hits[key] ??= { bodies: h.bodies, count: 0, example: fromSi(joints, q).map((v) => Math.round(v)) };
        R.sweep_hits[key].count++;
      }
      R.sweep_poses++;
      if (R.sweep_poses % 400 === 0) {
        out.textContent = `${name}: sweep ${R.sweep_poses} poses...`;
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

    // 3) The robot's demo paths through the backend IK
    for (const path of availablePaths(model.display.paths)) {
      out.textContent = `${name}: ${path} path...`;
      const P: PathReport = { samples: 0, max_err_mm: 0, max_tilt_deg: 0, clamped: 0, interference: 0, examples: [] };
      for (let i = 0; i < 180; i++) {
        const tgt = pathTarget(model.display.paths, path, (PATH_PERIOD[path] * i) / 180)!;
        // apply: the session seeds the next solve from this answer, as v4 did.
        const res = await ws.request({ type: 'ik.solve', target: { xyz: tgt }, apply: true });
        rig.setJointPositions(res.q);
        const hits = app.checker.check().hits;
        P.samples++;
        P.max_err_mm = Math.max(P.max_err_mm, round2(res.error_m * 1000));
        P.max_tilt_deg = Math.max(P.max_tilt_deg, round2((res.tilt_rad * 180) / Math.PI));
        if (res.clamped) P.clamped++;
        if (hits.length) {
          P.interference++;
          if (P.examples.length < 3) {
            P.examples.push({ target: tgt, q: res.q, hits: hits.map((h) => `${h.a} <-> ${h.b}`) });
          }
        }
      }
      R.paths[path] = P;
    }
    report.robots[name] = R;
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
