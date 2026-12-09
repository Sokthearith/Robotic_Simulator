// node tests/kinematics.test.mjs
import assert from 'node:assert/strict';
import { PRESETS, forwardKinematics, DEG, validateModel, hardwareToModel, rpyDegrees, column, jointRange, baseTransform } from '../frontend/js/kinematics.js';
import { renderDiagram } from '../frontend/js/kinematic-diagram.js';

const near = (a, b, tol = 1e-6) => a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) < tol, `${a} != ${b}`));

// 6-DOF at zero: upper arm straight up (theta offset 90), forearm forward -> tool at (300, 0, 400)
const arm = PRESETS.articulated6.build();
let fk = forwardKinematics(arm, [0, 0, 0, 0, 0, 0]);
near(fk.position, [300, 0, 400]);
near(fk.frames[2].map(r => r[3]).slice(0, 3), [0, 0, 400]);   // shoulder -> elbow 250 up
// base yaw 90 deg swings the tool to +y
fk = forwardKinematics(arm, [90 * DEG, 0, 0, 0, 0, 0]);
near(fk.position, [0, 300, 400]);
// shoulder -90 deg lays the upper arm forward: elbow at (250, 0, 150)
fk = forwardKinematics(arm, [0, -90 * DEG, 0, 0, 0, 0]);
near(fk.frames[2].map(r => r[3]).slice(0, 3), [250, 0, 150]);
// wrist pitch does not move the wrist centre (spherical wrist)
const wristA = forwardKinematics(arm, [0.3, 0.2, -0.4, 0.5, 0, 0]).frames[5].map(r => r[3]);
const wristB = forwardKinematics(arm, [0.3, 0.2, -0.4, 0.5, 1.0, 0.7]).frames[5].map(r => r[3]);
near(wristA, wristB);

// SCARA: tool at (400, 0, 250 - 0 - 60) = (400, 0, 190); stroke moves straight down
const scara = PRESETS.scara.build();
near(forwardKinematics(scara, [0, 0, 0, 0]).position, [400, 0, 190]);
near(forwardKinematics(scara, [0, 0, 100, 0]).position, [400, 0, 90]);
near(forwardKinematics(scara, [90 * DEG, 0, 0, 0]).position, [0, 400, 190]);
// elbow 90: link 2 points along +y from (225, 0)
near(forwardKinematics(scara, [0, 90 * DEG, 0, 0]).position, [225, 175, 190]);
// tool axis points down
near(forwardKinematics(scara, [0, 0, 0, 0]).tool.map(r => r[2]).slice(0, 3), [0, 0, -1]);

// Custom planar 3R: x = sum a_i cos(sum q)
const planar = PRESETS.custom.build();
const q = [0.3, -0.5, 0.9];
const x = 200 * Math.cos(0.3) + 150 * Math.cos(-0.2) + 80 * Math.cos(0.7);
const y = 200 * Math.sin(0.3) + 150 * Math.sin(-0.2) + 80 * Math.sin(0.7);
near(forwardKinematics(planar, q).position, [x, y, 200]);
// (v7.3) last twist 180 deg: the tool points down, yaw still = sum of the joint angles
near(column(forwardKinematics(planar, q).tool, 2), [0, 0, -1]);
near(column(forwardKinematics(planar, q).tool, 0), [Math.cos(0.7), Math.sin(0.7), 0]);

// Prismatic hardware value: one joint turn = lead mm
assert.equal(hardwareToModel(scara.joints[2], 2 * Math.PI), 8);
assert.deepEqual(validateModel(arm), []);
assert.ok(validateModel({ ...planar, joints: [...planar.joints, { ...planar.joints[0] }] }).length > 0);
// Kinematic diagram: one symbol per joint in every view, prismatic drawn as a sleeve, selection highlighted
for (const [key, preset] of Object.entries(PRESETS)) {
    const m = preset.build();
    for (const view of ['side', 'front', 'top']) {
        const svg = renderDiagram(m, m.joints.map(() => 0.2), { view, selected: 1 });
        assert.equal((svg.match(/class="kd-joint"/g) || []).length, m.joints.length, `${key} ${view}`);
        assert.ok(!svg.includes('NaN'), `${key} ${view} has NaN`);
        assert.ok(svg.includes('#f97316'), 'selected joint highlighted');
    }
}
const scaraSide = renderDiagram(scara, [0, 0, 50, 0], { view: 'side' });
assert.ok(scaraSide.includes('J3 (P)'));
// SCARA from the top: the vertical joint axes point at the viewer -> circle symbols with a dot
const scaraTop = renderDiagram(scara, [0.4, 0.6, 0, 0], { view: 'top', showFrames: false });
assert.ok((scaraTop.match(/r="11"/g) || []).length >= 2);
// v7.3 templates: joint axes and tool directions at the zero pose
const axes = m => forwardKinematics(m, m.joints.map(() => 0)).frames.map(T => column(T, 2));
const cart = PRESETS.cartesian.build();
const ca = axes(cart);
near(ca[0], [0, 0, 1]);     // lift Z
near(ca[1], [0, 1, 0]);     // travel Y
near(ca[2], [1, 0, 0]);     // travel X
near(column(forwardKinematics(cart, [0, 0, 0, 0]).tcp, 2), [0, 0, -1]);
near(forwardKinematics(cart, [50, 60, 70, 0]).tcpPosition, [150 + 70, 150 + 60, 100 + 50]);   // one axis per world direction
const desk = PRESETS.desktop.build();
near(column(forwardKinematics(desk, [0, 0, 0, 0]).tcp, 2), [0, 0, -1]);       // pen points down
near(forwardKinematics(desk, [0, 0, 0, 0]).tcpPosition, [190, 0, 160]);
const tilt = PRESETS.pantilt.build();
near(column(forwardKinematics(tilt, [0, 0]).tcp, 2), [1, 0, 0]);             // camera looks forward
// continuous / fixed joints
assert.deepEqual(jointRange(tilt.joints[0]).map(v => +v.toFixed(6)), [-2 * Math.PI, 2 * Math.PI].map(v => +v.toFixed(6)));
assert.deepEqual(jointRange(desk.joints[3]), [0, 0]);
near(forwardKinematics(desk, [0, 0, 0, 5]).tcpPosition, forwardKinematics(desk, [0, 0, 0, 0]).tcpPosition);   // fixed: q ignored
assert.ok(validateModel({ ...desk, joints: desk.joints.map(j => ({ ...j, type: 'Q' })) }).some(e => /unknown joint type/.test(e)));
assert.ok(validateModel({ ...desk, joints: desk.joints.map(j => ({ ...j, type: 'F' })) }).some(e => /moving joint/.test(e)));
// mounts: frame {0}
near(column(baseTransform({ base: { mount: 'wall', height: 500 } }), 2), [1, 0, 0]);
near(column(baseTransform({ base: { mount: 'ceiling', height: 900 } }), 3), [0, 0, 900]);
const hung = { ...arm, base: { type: 'plate', mount: 'ceiling', height: 900 } };
near(forwardKinematics(hung, [0, 0, 0, 0, 0, 0]).position, [300, 0, 900 - 400]);
// diagram: C and F symbols and labels
const tiltSvg = renderDiagram(tilt, [0.3, 0.2], { view: 'side' });
assert.ok(tiltSvg.includes('J1 (C)') && tiltSvg.includes('A15,15'));
const deskSvg = renderDiagram(desk, [0, 0.3, -0.2, 0], { view: 'side' });
assert.ok(deskSvg.includes('J4 (F)') && deskSvg.includes('width="14"'));
const hungSvg = renderDiagram(hung, [0, 0.2, 0, 0, 0, 0], { view: 'side' });
assert.ok(hungSvg.includes('ceiling') && !hungSvg.includes('NaN'));
console.log('kinematics + diagram tests passed');
