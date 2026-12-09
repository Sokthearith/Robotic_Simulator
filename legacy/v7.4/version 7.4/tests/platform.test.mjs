// Node tests for the robot platform (model + simulation layers, v7.2 + v7.3 joint types / end effectors):
//   node tests/platform.test.mjs
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';

import { PRESETS, forwardKinematics, toolOf, isMoving, column } from '../frontend/js/kinematics.js';
import { fromXyzRpy, toXyzRpy, position, multiply, rotZ, rotY, rotX, translation, rotationError, norm } from '../frontend/js/platform/math.js';
import { buildHierarchy } from '../frontend/js/platform/model/hierarchy.js';
import { descriptionFromDH, poseFromDH, dhFromPose, FINGER_JOINT } from '../frontend/js/platform/model/description.js';
import { parseURDF, exportURDF, parseXml } from '../frontend/js/platform/model/urdf.js';
import { resolveMeshFile, meshFormat } from '../frontend/js/platform/model/mesh-loader.js';
import { linkTransforms, toolTransform } from '../frontend/js/platform/sim/fk.js';
import { solveIK } from '../frontend/js/platform/sim/ik.js';
import { clampPose, violations, nearLimit } from '../frontend/js/platform/sim/limits.js';
import { planJointMove, planLinearMove, buildProgram, profile, minimumDuration } from '../frontend/js/platform/sim/trajectory.js';

const here = dirname(fileURLToPath(import.meta.url));
const DEG = Math.PI / 180;
const close = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b}`);
const closeVec = (a, b, tol, msg) => a.forEach((v, i) => close(v, b[i], tol, `${msg}[${i}]`));
let seed = 7;
const random = () => {
    seed = (seed * 16807) % 2147483647;
    return seed / 2147483647;
};

// 1. math: xyz/rpy round trip, including gimbal lock
for (const rpy of [[0.3, -0.7, 2.1], [0, Math.PI / 2, 0.4], [1.2, -Math.PI / 2, 0], [0, 0, 0]]) {
    const T = fromXyzRpy([0.1, -0.2, 0.3], rpy);
    const back = fromXyzRpy(...Object.values(toXyzRpy(T)));
    T.forEach((row, r) => closeVec(row, back[r], 1e-9, `rpy ${rpy}`));
}
closeVec(rotationError(rotZ(0.4), rotZ(0.1)), [0, 0, 0.3], 1e-12, 'rotation error');

// 2. studio D-H model -> description: same frames as the D-H forward kinematics
for (const key of ['articulated6', 'scara']) {
    const model = PRESETS[key].build();
    const desc = descriptionFromDH(model);
    const h = buildHierarchy(desc);
    assert.ok(h.ok, h.errors.join('; '));
    // moving joints + one gripper joint (the other fingers mimic it)
    assert.equal(h.movable.length, model.joints.length + (toolOf(model).spec.fingers ? 1 : 0));
    assert.equal(h.tip, 'tcp');
    for (let trial = 0; trial < 20; trial++) {
        const q = model.joints.map(j => (j.type === 'P' ? j.min + (j.max - j.min) * random() : (j.min + (j.max - j.min) * random()) * DEG));
        const dhFk = forwardKinematics(model, q);
        const frames = linkTransforms(desc, h, poseFromDH(model, q));
        // link_k sits on joint k's axis = origin of D-H frame {k-1}; tool0 = D-H frame {n}
        model.joints.forEach((j, i) => {
            const F = dhFk.frames[i];
            const slide = j.type === 'P' ? q[i] : 0;           // a prismatic link frame rides along z
            const expected = position(F).map((v, k) => (v + F[k][2] * slide) / 1000);
            closeVec(position(frames.get(`link_${i + 1}`)), expected, 1e-9, `${key} link_${i + 1}`);
        });
        const T = frames.get('tool0');
        dhFk.tool.slice(0, 3).forEach((row, r) => closeVec(T[r].slice(0, 3), row.slice(0, 3), 1e-9, `${key} tool rotation`));
        closeVec(position(frames.get('tool0')), dhFk.position.map(v => v / 1000), 1e-9, `${key} tool0`);
        closeVec(position(frames.get('tcp')), dhFk.tcpPosition.map(v => v / 1000), 1e-9, `${key} tcp`);
        assert.deepEqual(dhFromPose(model, poseFromDH(model, q)).map(v => +v.toFixed(9)), q.map(v => +v.toFixed(9)));
    }
}
console.log('  D-H model -> description: frames identical for 6-DOF and SCARA (40 random poses)');

// 3. URDF: parse the sample (branched gripper, mimic finger, meshes), export, parse again
const sample = readFileSync(join(here, '..', 'frontend', 'samples', 'urdf', 'dclab_demo_arm', 'dclab_demo_arm.urdf'), 'utf8');
const { description: arm, warnings } = parseURDF(sample);
assert.deepEqual(warnings, []);
assert.equal(arm.name, 'dclab_demo_arm');
assert.equal(arm.links.length, 9);
assert.equal(arm.joints.length, 8);
const armH = buildHierarchy(arm);
assert.ok(armH.ok, armH.errors.join('; '));
assert.equal(armH.root, 'base_link');
assert.deepEqual(armH.movable.map(j => j.name), ['base_yaw', 'shoulder', 'elbow', 'wrist_pitch', 'finger_left_joint']);
assert.deepEqual(armH.tips.sort(), ['finger_left', 'finger_right', 'tool0']);
assert.deepEqual(armH.chain('tool0').map(j => j.name), ['base_yaw', 'shoulder', 'elbow', 'wrist_pitch', 'wrist_to_gripper', 'tool_joint']);
assert.equal(arm.links[0].visuals[0].geometry.type, 'mesh');
assert.deepEqual(arm.links[0].visuals[0].material.color, [0.12, 0.13, 0.15, 1]);
// mimic: the right finger follows the left one, in the opposite direction (its own axis is -y)
const fingers = linkTransforms(arm, armH, { finger_left_joint: 0.02 });
close(position(fingers.get('finger_left'))[1] - position(fingers.get('finger_right'))[1], 0.024 + 0.04, 1e-9, 'gripper opening');
// tool position at zero: x = 0.28 + 0.24 + 0.07 + 0.1, z = 0.06 + 0.14
closeVec(position(toolTransform(arm, armH, {})), [0.69, 0, 0.2], 1e-9, 'tool at zero pose');
const again = parseURDF(exportURDF(arm)).description;
assert.equal(again.joints.length, arm.joints.length);
const pose = { base_yaw: 0.4, shoulder: 0.5, elbow: -0.9, wrist_pitch: 0.3 };
closeVec(position(toolTransform(again, buildHierarchy(again), pose)), position(toolTransform(arm, armH, pose)), 1e-6, 'export round trip');
// the D-H robot exported to URDF gives the same tool position
const six = PRESETS.articulated6.build();
const sixDesc = descriptionFromDH(six);
const sixUrdf = parseURDF(exportURDF(sixDesc)).description;
const q6 = [0.3, 0.5, -0.4, 0.2, 0.7, -0.1];
closeVec(position(toolTransform(sixUrdf, buildHierarchy(sixUrdf), poseFromDH(six, q6))), forwardKinematics(six, q6).tcpPosition.map(v => v / 1000), 1e-5, 'D-H -> URDF');
assert.equal(buildHierarchy(sixUrdf).tip, 'tcp');
console.log('  URDF: sample parsed (8 joints, branched, mimic, meshes), export -> parse round trip, D-H robot exported');

// 4. URDF errors and the XML reader
assert.throws(() => parseURDF('<robot name="x"><xacro:macro name="m"/></robot>'), /xacro/);
assert.throws(() => parseURDF('<notarobot/>'), /robot/);
assert.throws(() => parseURDF('<robot><link name="a"></robot>'), /XML/);
const xml = parseXml('<?xml version="1.0"?><!-- c --><a x="1 &amp; 2"><b/><![CDATA[<raw>]]></a>');
assert.equal(xml.children[0].attrs.x, '1 & 2');
assert.equal(xml.children[0].text, '<raw>');
const loop = buildHierarchy({ links: [{ name: 'a' }, { name: 'b' }], joints: [
    { name: 'j1', type: 'fixed', parent: 'a', child: 'b' }, { name: 'j2', type: 'fixed', parent: 'b', child: 'a' }] });
assert.ok(!loop.ok);

// 5. mesh paths
const files = [{ name: 'base.stl', path: 'dclab_demo_arm/meshes/base.stl' }, { name: 'gripper_body.stl', path: 'x/gripper_body.stl' }, { name: 'other.STL' }];
assert.equal(resolveMeshFile('package://dclab_demo_arm/meshes/base.stl', files).name, 'base.stl');
assert.equal(resolveMeshFile('meshes/gripper_body.stl', files).name, 'gripper_body.stl');
assert.equal(resolveMeshFile('package://p/meshes/OTHER.stl', files).name, 'other.STL');
assert.equal(resolveMeshFile('missing.dae', files), null);
assert.deepEqual(['a.STL', 'b.dae', 'c.glb', 'd.obj', 'e.step'].map(meshFormat), ['stl', 'dae', 'gltf', 'obj', null]);
console.log('  hierarchy errors, XML reader, mesh path matching: ok');

// 6. IK: random reachable targets (from FK of random poses) on the 6-DOF arm, position + orientation
const sixH = buildHierarchy(sixDesc);
let solved = 0;
let iterations = 0;
for (let trial = 0; trial < 25; trial++) {
    const qTarget = six.joints.map(j => (j.min + (j.max - j.min) * (0.2 + 0.6 * random())) * DEG);
    const T = toolTransform(sixDesc, sixH, poseFromDH(six, qTarget));
    const start = poseFromDH(six, qTarget.map(v => v + (random() - 0.5) * 0.6));
    const rotation = [[T[0][0], T[0][1], T[0][2]], [T[1][0], T[1][1], T[1][2]], [T[2][0], T[2][1], T[2][2]]];
    const r = solveIK(sixDesc, sixH, start, { position: position(T), rotation }, { orientation: true });
    if (r.converged) solved += 1;
    iterations += r.iterations;
    if (r.converged) {
        assert.ok(r.positionError < 1e-4 && r.orientationError < 1e-3);
        assert.deepEqual(violations(sixH.movable, r.pose), []);
    }
}
assert.ok(solved >= 23, `6-DOF IK solved ${solved}/25`);
console.log(`  IK 6-DOF (pose + orientation): ${solved}/25 solved, ${(iterations / 25).toFixed(0)} iterations on average`);

// SCARA, position only; an unreachable target is reported, not "solved"
const scara = PRESETS.scara.build();
const scaraDesc = descriptionFromDH(scara);
const scaraH = buildHierarchy(scaraDesc);
let r = solveIK(scaraDesc, scaraH, {}, { position: [0.25, 0.15, 0.1] });   // tool z range 40-190 mm
assert.ok(r.converged, `SCARA ${r.positionError}`);
closeVec(position(toolTransform(scaraDesc, scaraH, r.pose)), [0.25, 0.15, 0.1], 1e-4, 'SCARA target');
r = solveIK(scaraDesc, scaraH, {}, { position: [1.5, 0, 0.2] });
assert.ok(!r.converged && r.positionError > 0.5);
// the URDF demo arm: IK on its tool chain, fingers untouched
r = solveIK(arm, armH, { finger_left_joint: 0.01 }, { position: [0.45, 0.2, 0.35] });
assert.ok(r.converged, `demo arm ${r.positionError}`);
assert.equal(r.pose.finger_left_joint, 0.01);
// fully stretched (singular) start: solved through the restarts
r = solveIK(arm, armH, {}, { position: [0.42, 0.18, 0.3] });
assert.ok(r.converged, `singular start ${r.positionError}`);
// 4 axes cannot hold any orientation: position exact, orientation as close as it gets
const armT = toolTransform(arm, armH, {});
r = solveIK(arm, armH, { shoulder: 0.3, elbow: -0.6 }, { position: [0.42, 0.18, 0.3], rotation: [[armT[0][0], armT[0][1], armT[0][2]], [armT[1][0], armT[1][1], armT[1][2]], [armT[2][0], armT[2][1], armT[2][2]]] }, { orientation: true });
assert.ok(r.converged && r.softOrientation && r.positionError < 1e-4, JSON.stringify([r.positionError, r.softOrientation]));
console.log('  IK SCARA, unreachable target, URDF demo arm: ok');

// 7. limits
const clamped = clampPose(sixH.movable, { joint_1: 10, joint_2: -10 });
close(clamped.joint_1, 170 * DEG, 1e-12, 'clamp upper');
close(clamped.joint_2, -60 * DEG, 1e-12, 'clamp lower');
assert.equal(violations(sixH.movable, { joint_1: 3.5 })[0].side, 'upper');
assert.ok(nearLimit(sixH.movable[0], 168 * DEG) && !nearLimit(sixH.movable[0], 0));

// 8. trajectories
close(profile('trapezoid', 0.5), 0.5, 1e-12, 'trapezoid midpoint');
close(profile('quintic', 1), 1, 1e-12, 'quintic end');
const from = poseFromDH(six, [0, 0, 0, 0, 0, 0]);
const to = poseFromDH(six, [1.0, 0.3, -0.5, 0, 0, 0]);
const plan = planJointMove(sixDesc.joints, from, to);
close(plan.duration, minimumDuration('trapezoid', 1.0, 90 * DEG, 360 * DEG), 1e-9, 'slowest joint sets the duration');
closeVec(Object.values(plan.sample(plan.duration)).slice(0, 3), [1.0, 0.3, -0.5], 1e-12, 'arrives');
// all joints keep the same fraction of their move (synchronised): check the peak speed
const dt = 0.001;
let peak = 0;
for (let t = 0; t < plan.duration; t += dt) peak = Math.max(peak, Math.abs(plan.sample(t + dt).joint_1 - plan.sample(t).joint_1) / dt);
assert.ok(peak <= 90 * DEG * 1.001, `peak ${peak / DEG} deg/s`);
const mid = plan.sample(plan.duration / 2);
close(mid.joint_2 / 0.3, mid.joint_1 / 1.0, 1e-12, 'synchronised');
// linear move: the tool stays on the straight line
const start6 = poseFromDH(six, [0, 30 * DEG, -60 * DEG, 0, -60 * DEG, 0]);
const T0 = toolTransform(sixDesc, sixH, start6);
const goal = { position: position(T0).map((v, k) => v + [0.08, 0.1, -0.05][k]), rotation: null };
const line = planLinearMove(sixDesc, sixH, start6, goal, { keepOrientation: true });
assert.ok(line.ok, line.error);
const p0 = position(T0);
for (let k = 0; k <= 10; k++) {
    const p = position(toolTransform(sixDesc, sixH, line.sample(line.duration * k / 10)));
    const along = [0.08, 0.1, -0.05];
    const u = along.map(v => v / norm(along));
    const d = p.map((v, i) => v - p0[i]);
    const proj = d[0] * u[0] + d[1] * u[1] + d[2] * u[2];
    const off = norm(d.map((v, i) => v - proj * u[i]));
    assert.ok(off < 0.0015, `linear move ${off * 1000} mm off the line`);
}
// program: joint move, linear move, dwell
const wp = [
    { pose: start6 },
    { pose: line.end, move: 'linear' },
    { pose: from, move: 'joint', dwell: 0.5 },
];
const program = buildProgram(sixDesc, sixH, wp);
assert.deepEqual(program.errors, []);
assert.equal(program.segments.length, 3);
closeVec(Object.values(program.sample(program.duration).pose).slice(0, 6), Object.values(from), 1e-9, 'program end');
console.log(`  trajectories: synchronised joint move ${plan.duration.toFixed(2)} s, linear move within 1.5 mm, program ${program.duration.toFixed(2)} s`);

// 9. v7.3: every template, joint types C / F, base mounts, end effectors
const randomQ = model => model.joints.map(j => {
    if (j.type === 'F') return 0;
    if (j.type === 'C') return (random() - 0.5) * 4 * Math.PI;
    const v = j.min + (j.max - j.min) * random();
    return j.type === 'P' ? v : v * DEG;
});
const expectSameTcp = (model, label, trials = 10) => {
    const desc = descriptionFromDH(model);
    const h = buildHierarchy(desc);
    assert.ok(h.ok, `${label}: ${h.errors.join('; ')}`);
    const moving = model.joints.filter(isMoving).length;
    assert.equal(h.movable.length, moving + (toolOf(model).spec.fingers ? 1 : 0), `${label} movable`);
    for (let k = 0; k < trials; k++) {
        const q = randomQ(model);
        const fk = forwardKinematics(model, q);
        const T = linkTransforms(desc, h, poseFromDH(model, q)).get('tcp');
        closeVec(position(T), fk.tcpPosition.map(v => v / 1000), 1e-9, `${label} tcp`);
        for (const c of [0, 1, 2]) closeVec(column(T, c), column(fk.tcp, c), 1e-9, `${label} tcp axis ${c}`);
    }
    return { desc, h };
};
for (const key of Object.keys(PRESETS)) expectSameTcp(PRESETS[key].build(), key);

// joint types in the description
const mixed = PRESETS.custom.build();
mixed.joints = [
    { name: 'Spin', type: 'C', theta: 0, d: 150, a: 0, alpha: 90, min: -180, max: 180, lead: 8 },
    { name: 'Bracket', type: 'F', theta: 30, d: 0, a: 120, alpha: -90, min: 0, max: 0, lead: 8 },
    { name: 'Slide', type: 'P', theta: 0, d: 50, a: 0, alpha: 0, min: 0, max: 200, lead: 8 },
    { name: 'Roll', type: 'R', theta: 0, d: 40, a: 0, alpha: 0, min: -90, max: 90, lead: 8 },
];
mixed.tool = { type: 'gripper3', length: 130, open: 1 };
const { desc: mixedDesc } = expectSameTcp(mixed, 'C/F/P/R + 3-finger gripper', 20);
const typeOf = name => mixedDesc.joints.find(j => j.name === name).type;
assert.deepEqual(['joint_1', 'joint_2', 'joint_3', 'joint_4'].map(typeOf), ['continuous', 'fixed', 'prismatic', 'revolute']);
assert.ok(!('joint_2' in poseFromDH(mixed, [0.1, 5, 20, 0.2])), 'fixed joints have no pose value');
assert.deepEqual(dhFromPose(mixed, poseFromDH(mixed, [0.1, 0, 20, 0.2])).map(v => +v.toFixed(9)), [0.1, 0, 20, 0.2]);
// three fingers: two mimic the first, all open to closed + stroke / 2 (6 mm + 20 mm) from the axis
const fingers3 = mixedDesc.joints.filter(j => j.name.startsWith('ee_finger_'));
assert.equal(fingers3.length, 3);
assert.deepEqual(fingers3.map(j => j.mimic?.joint ?? null), [null, FINGER_JOINT, FINGER_JOINT]);
{
    const h = buildHierarchy(mixedDesc);
    const frames = linkTransforms(mixedDesc, h, poseFromDH(mixed, [0, 0, 0, 0]));
    const tool = frames.get('tool0');
    for (const name of ['ee_finger_1', 'ee_finger_2', 'ee_finger_3']) {
        const d = position(frames.get(name)).map((v, k) => v - position(tool)[k]);
        const along = d[0] * tool[0][2] + d[1] * tool[1][2] + d[2] * tool[2][2];
        close(Math.sqrt(norm(d) ** 2 - along ** 2), 0.006 + 0.02, 1e-9, `${name} radial opening`);
    }
}
// URDF export keeps the new joint types and the mimic fingers
const mixedUrdf = parseURDF(exportURDF(mixedDesc)).description;
assert.deepEqual(['joint_1', 'joint_2', 'joint_3'].map(n => mixedUrdf.joints.find(j => j.name === n).type), ['continuous', 'fixed', 'prismatic']);
assert.equal(mixedUrdf.joints.find(j => j.name === 'ee_finger_3').mimic.joint, FINGER_JOINT);
const qMixed = [0.7, 0, 120, -0.4];
closeVec(position(toolTransform(mixedUrdf, buildHierarchy(mixedUrdf), poseFromDH(mixed, qMixed))), forwardKinematics(mixed, qMixed).tcpPosition.map(v => v / 1000), 1e-5, 'mixed -> URDF');

// wall and ceiling mounts move frame {0}: base z along +x (wall) or down (ceiling)
for (const [mount, z] of [['wall', [1, 0, 0]], ['ceiling', [0, 0, -1]]]) {
    const model = PRESETS.articulated6.build();
    model.base = { type: 'pedestal', mount, height: 700 };
    const { desc, h } = expectSameTcp(model, `${mount} mount`);
    const B = linkTransforms(desc, h, {}).get('base_link');
    closeVec(column(B, 2), z, 1e-12, `${mount} base axis`);
    close(position(B)[2], 0.7, 1e-12, `${mount} height`);
}
// IK reaches a TCP target on a ceiling-mounted arm (tip = tcp)
{
    const model = PRESETS.articulated6.build();
    model.base = { type: 'plate', mount: 'ceiling', height: 900 };
    const desc = descriptionFromDH(model);
    const h = buildHierarchy(desc);
    const goal = position(toolTransform(desc, h, poseFromDH(model, [0.4, 0.3, -0.5, 0.2, 0.6, 0])));
    const r = solveIK(desc, h, poseFromDH(model, [0, 0, 0, 0, 0, 0]), { position: goal });
    assert.ok(r.converged, `ceiling IK ${r.positionError}`);
}
console.log('  v7.3: 8 templates, C / F joints, 2- and 3-finger grippers, wall / ceiling mounts: TCP identical in D-H, description and URDF');

console.log('platform tests passed');
