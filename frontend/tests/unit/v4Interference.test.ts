/**
 * Records what the browser's interference check (the v4 check, on the generic
 * rig) finds at 500 random in-limit poses per robot file, plus both sides of
 * the onset of each contact found. The file is a
 * baseline: backend/tests/test_collision.py checks that the backend's port
 * (robotic_simulator.collision) finds exactly the same pairs (Phase 2, P2-T7).
 *
 * The generic rig samples every part like v4 (buildRobot.test.ts), and the
 * backend sweep counts are checked against the v4 self-test report directly.
 *
 * Regenerate only if the frontend check or a robot file changes on purpose:
 *   npm --prefix frontend test -- -u v4Interference
 */
import { readdirSync, readFileSync } from 'node:fs';
import { expect, it } from 'vitest';
import type { RobotModelJson } from '../../src/api/messages';
import { InterferenceChecker } from '../../src/collision/interference';
import { checkerOptions, jointRange, movingJoints } from '../../src/robots/description';
import { buildRobot } from '../../src/viewer/buildRobot';

const POSES = 500;

/** Small deterministic PRNG, so the baseline is reproducible. */
function mulberry32(seed: number): () => number {
  return () => {
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function record(model: RobotModelJson) {
  const rig = buildRobot(model);
  const checker = new InterferenceChecker(rig.root, checkerOptions(model));
  const joints = movingJoints(model);
  const rand = mulberry32(20261206);
  const poses: { q: number[]; hits: [string, string][] }[] = [];
  for (let k = 0; k < POSES; k++) {
    const q = joints.map((j) => {
      const [lo, hi] = jointRange(j);
      return lo + rand() * (hi - lo);
    });
    rig.setJointPositions(q);
    poses.push({ q, hits: hitsAt(q) });
  }
  // Contacts are rare at random poses, so also record both sides of each
  // contact's onset: bisect from home (clear) towards each colliding pose.
  // These poses sit at the 1.5 mm tolerance, where a port would differ first.
  const boundary: typeof poses = [];
  if (hitsAt(model.home).length === 0) {
    for (const { q } of poses.filter((p) => p.hits.length)) {
      let lo = 0;
      let hi = 1;
      const at = (u: number) => model.home.map((h, i) => h + (q[i]! - h) * u);
      for (let step = 0; step < 16; step++) {
        const mid = (lo + hi) / 2;
        if (hitsAt(at(mid)).length) hi = mid;
        else lo = mid;
      }
      for (const u of [lo, hi]) boundary.push({ q: at(u), hits: hitsAt(at(u)) });
    }
  }
  return { parts: checker.parts.map((p) => p.name), poses: [...poses, ...boundary] };

  function hitsAt(q: number[]): [string, string][] {
    rig.setJointPositions(q);
    return checker.check().hits.map((h) => [h.a, h.b] as [string, string]);
  }
}

it('interference baseline is unchanged', async () => {
  const dir = new URL('../fixtures/robots/', import.meta.url);
  const robots = readdirSync(dir)
    .filter((f) => f.endsWith('.json'))
    .sort()
    .map((f) => JSON.parse(readFileSync(new URL(f, dir), 'utf-8')) as RobotModelJson);
  // One pose per line keeps the file readable and the diffs small.
  const lines = robots.map((model) => {
    const { parts, poses } = record(model);
    const body = poses.map((p) => `   ${JSON.stringify(p)}`).join(',\n');
    return ` ${JSON.stringify(model.name)}: {\n  "parts": ${JSON.stringify(parts)},\n  "poses": [\n${body}\n  ]\n }`;
  });
  const text = `{\n${lines.join(',\n')}\n}\n`;
  JSON.parse(text); // valid JSON
  await expect(text).toMatchFileSnapshot('../../../backend/tests/golden/v4_interference.json');
});
