// node tests/kinematics.test.mjs
import assert from 'node:assert/strict';
import { PRESETS, forwardKinematics, DEG, validateModel, hardwareToModel, rpyDegrees } from '../frontend/js/kinematics.js';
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
near(forwardKinematics(planar, q).position, [x, y, 120]);
near(rpyDegrees(forwardKinematics(planar, q).tool), [0, 0, 0.7 / DEG]);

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
console.log('kinematics + diagram tests passed');
