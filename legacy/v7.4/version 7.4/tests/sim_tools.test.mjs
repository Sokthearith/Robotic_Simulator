// Node tests for the Simulation 2.0 additions: collision checking, workspace, motion analysis
//   node tests/sim_tools.test.mjs
import assert from 'node:assert/strict';
import { PRESETS } from '../frontend/js/kinematics.js';
import { descriptionFromDH, poseFromDH } from '../frontend/js/platform/model/description.js';
import { buildHierarchy } from '../frontend/js/platform/model/hierarchy.js';
import { segmentDistance, capsuleDistance, capsuleFromBox, collidersFromDescription, createCollisionChecker, firstCollision } from '../frontend/js/platform/sim/collision.js';
import { sampleWorkspace, analyseMotion, motionCsv } from '../frontend/js/platform/sim/workspace.js';
import { planJointMove } from '../frontend/js/platform/sim/trajectory.js';

const DEG = Math.PI / 180;
const close = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b}`);

// 1. geometry
close(segmentDistance([0, 0, 0], [1, 0, 0], [0.5, 1, 0], [0.5, 2, 0]), 1, 1e-12, 'perpendicular segments');
close(segmentDistance([0, 0, 0], [1, 0, 0], [2, 0, 0], [3, 0, 0]), 1, 1e-12, 'collinear gap');
close(segmentDistance([0, 0, 0], [1, 0, 0], [0, 1, 1], [1, 1, 1]), Math.SQRT2, 1e-12, 'parallel');
close(segmentDistance([0, 0, 0], [0, 0, 0], [1, 0, 0], [1, 0, 0]), 1, 1e-12, 'points');
close(capsuleDistance({ a: [0, 0, 0], b: [1, 0, 0], r: 0.1 }, { a: [0.5, 0.15, -1], b: [0.5, 0.15, 1], r: 0.1 }), -0.05, 1e-12, 'overlap depth');
const cap = capsuleFromBox([0, 0, 0], [[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0.5, 0.1, 0.1]);
close(cap.r, 0.1, 1e-12, 'box capsule radius');
close(cap.b[0] - cap.a[0], 0.8, 1e-12, 'box capsule length');

// 2. 6-DOF arm: home pose clear, elbow folded back into the base collides, floor hits detected
const six = PRESETS.articulated6.build();
const desc = descriptionFromDH(six);
const h = buildHierarchy(desc);
const colliders = collidersFromDescription(desc);
assert.ok(colliders.length >= 8, 'primitive capsules');
const checker = createCollisionChecker(desc, h, colliders);
assert.equal(checker.checkPose(poseFromDH(six, [0, 0, 0, 0, 0, 0])).colliding, false, 'home pose is free');
assert.equal(checker.checkPose(poseFromDH(six, [0.5, 0.3, -0.4, 0.2, 0.3, 0])).colliding, false, 'ordinary pose is free');
const folded = checker.checkPose(poseFromDH(six, [0, 0, -100 * DEG, 0, 110 * DEG, 0]));
assert.ok(folded.colliding && folded.pairs.some(p => p.a === 'link_2' || p.b === 'link_2'), `wrist folded into the upper arm: ${JSON.stringify(folded.pairs)}`);
// floor: a 300 mm arm on a horizontal axis 100 mm above the floor, swung down
const pendulum = {
    name: 'pendulum', source: 'urdf', materials: {}, root: 'base', tip: 'arm',
    links: [
        { name: 'base', visuals: [], collisions: [{ origin: { xyz: [0, 0, 0.05], rpy: [0, 0, 0] }, geometry: { type: 'box', size: [0.1, 0.1, 0.1] } }] },
        { name: 'arm', visuals: [], collisions: [{ origin: { xyz: [0.15, 0, 0], rpy: [0, Math.PI / 2, 0] }, geometry: { type: 'cylinder', radius: 0.02, length: 0.3 } }] },
    ],
    joints: [{ name: 'swing', type: 'revolute', parent: 'base', child: 'arm', origin: { xyz: [0, 0, 0.12], rpy: [0, 0, 0] }, axis: [0, 1, 0], limit: { lower: -2, upper: 2, velocity: 1, effort: 1 }, mimic: null }],
};
const ph = buildHierarchy(pendulum);
const pc = createCollisionChecker(pendulum, ph, collidersFromDescription(pendulum));
assert.equal(pc.checkPose({ swing: 0 }).colliding, false, 'horizontal arm is clear');
const down = pc.checkPose({ swing: 1.2 });            // +y rotation tips +x downwards
assert.ok(down.floor.length === 1 && down.floor[0].link === 'arm', `arm swung into the floor: ${JSON.stringify(down)}`);
close(pc.checkPose({ swing: 0 }).clearance, 0.1, 1e-9, 'arm clearance to the floor = 120 - 20 mm');
assert.ok(checker.checkPose(poseFromDH(six, [0, 0, 0, 0, 0, 0])).clearance > 0, 'positive clearance');
// a planned move into the folded pose reports its first collision time
const plan = planJointMove(desc.joints, poseFromDH(six, [0, 0, 0, 0, 0, 0]), poseFromDH(six, [0, 0, -100 * DEG, 0, 110 * DEG, 0]));
const hit = firstCollision(checker, plan);
assert.ok(hit && hit.t > 0 && hit.t <= plan.duration, 'first collision found during the move');

// 3. ceiling-mounted robot: no floor checks of the base
const hung = { ...PRESETS.articulated6.build(), base: { type: 'plate', mount: 'ceiling', height: 900 } };
const hungDesc = descriptionFromDH(hung);
const hungChecker = createCollisionChecker(hungDesc, buildHierarchy(hungDesc), collidersFromDescription(hungDesc));
assert.equal(hungChecker.checkPose(poseFromDH(hung, [0, 0, 0, 0, 0, 0])).colliding, false);

// 4. workspace: deterministic, inside the reach
const w1 = sampleWorkspace(desc, h, 'tcp', { count: 500 });
const w2 = sampleWorkspace(desc, h, 'tcp', { count: 500 });
assert.equal(w1.points.length, 500);
assert.deepEqual(w1.points[17], w2.points[17]);
assert.ok(w1.reach > 0.4 && w1.reach < 0.8, `reach ${w1.reach}`);
const scara = PRESETS.scara.build();
const sd = descriptionFromDH(scara);
const ws = sampleWorkspace(sd, buildHierarchy(sd), 'tcp', { count: 800 });
assert.ok(ws.zMax - ws.zMin <= 0.150 + 1e-9 && ws.zMax - ws.zMin > 0.12, 'SCARA z range = Z stroke');

// 5. motion analysis: arrives, velocity peak within the planner limit, CSV header
const movable = h.movable.filter(j => !j.name.startsWith('ee_'));
const a = analyseMotion(plan, desc, h, 'tcp', movable, { samples: 200 });
close(a.values[2][a.values[2].length - 1], -100 * DEG, 1e-9, 'joint 3 arrives');
assert.ok(Math.max(...a.velocities[2].map(Math.abs)) <= 90 * DEG * 1.02, 'joint speed limit');
assert.ok(a.pathLength > 0.1);
const csv = motionCsv(a).split('\n');
assert.equal(csv.length, 201);
assert.ok(csv[0].startsWith('t_s,Base Yaw_deg'));
console.log(`sim tools tests passed (collision: ${checker.stats.colliders} capsules, ${checker.stats.pairs} pairs checked)`);
