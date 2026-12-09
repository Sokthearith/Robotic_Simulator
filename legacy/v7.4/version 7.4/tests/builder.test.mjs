// Node tests for the v7.3 Robot Builder logic:  node tests/builder.test.mjs
import assert from 'node:assert/strict';

import { PRESETS, MAX_JOINTS, MAX_ELEMENTS, validateModel, forwardKinematics, toolOf, baseOf } from '../frontend/js/kinematics.js';
import {
    fromTemplate, normalize, insertModule, duplicateJoint, removeJoint, moveJoint, updateJoint, setJointType,
    setTool, setBase, setStyle, robotStats, warningsFor, movingCount, uniqueName, MODULES,
} from '../frontend/js/builder-catalog.js';

// 1. every template is a valid robot with a tool, a base and a style
for (const key of Object.keys(PRESETS)) {
    const model = fromTemplate(key);
    assert.deepEqual(validateModel(model), [], key);
    assert.ok(model.tool && model.base && model.style, key);
    assert.equal(warningsFor(model).filter(w => w.level === 'error').length, 0, key);
}

// 2. modules: inserted at the right place, names unique, template becomes custom, input untouched
const scara = fromTemplate('scara');
const before = JSON.stringify(scara);
let r = insertModule(scara, 4, 'wrist3');
assert.equal(r.error, null);
assert.deepEqual(r.inserted, [4, 5, 6]);
assert.equal(r.model.joints.length, 7);
assert.equal(r.model.kind, 'custom');
assert.equal(JSON.stringify(scara), before, 'insert must not mutate its input');
assert.deepEqual(validateModel(r.model), []);
r = insertModule(r.model, 0, 'wrist3');                // names collide -> "Wrist 1 2" ...
const names = r.model.joints.map(j => j.name);
assert.equal(new Set(names).size, names.length, 'unique names');
assert.ok(names.every(n => n.length <= 15));
for (const key of Object.keys(MODULES)) {
    const out = insertModule(fromTemplate('custom'), 1, key);
    assert.equal(out.error, null, key);
    assert.deepEqual(validateModel(out.model), [], key);
}

// 3. limits: at most 8 moving joints and 12 parts
let big = fromTemplate('articulated6');
big = insertModule(big, 6, 'wrist2').model;           // 8 moving
assert.equal(movingCount(big), MAX_JOINTS);
assert.match(insertModule(big, 0, 'revolute').error, /moving joints/);
assert.equal(insertModule(big, 0, 'fixed').error, null, 'fixed brackets need no motor');
let many = big;
while (many.joints.length < MAX_ELEMENTS) many = insertModule(many, 0, 'fixed').model;
assert.match(insertModule(many, 0, 'fixed').error, /including fixed/);
assert.match(duplicateJoint(big, 0).error, /moving joints/);

// 4. joint type changes pick sensible ranges
const j = fromTemplate('articulated6').joints[1];
assert.deepEqual([setJointType(j, 'P').min, setJointType(j, 'P').max], [0, 150]);
assert.deepEqual([setJointType(setJointType(j, 'P'), 'R').min, setJointType(setJointType(j, 'P'), 'R').max], [-180, 180]);
assert.deepEqual([setJointType(j, 'F').min, setJointType(j, 'F').max], [0, 0]);
assert.equal(setJointType(j, 'C').type, 'C');
assert.equal(setJointType(j, 'X').type, j.type, 'unknown type ignored');
const typed = updateJoint(fromTemplate('articulated6'), 2, { type: 'F' });
assert.deepEqual(validateModel(typed), []);
assert.equal(movingCount(typed), 5);

// 5. move, duplicate, remove, rename
const six = fromTemplate('articulated6');
const moved = moveJoint(six, 0, 5).model;
assert.equal(moved.joints[5].name, six.joints[0].name);
assert.equal(moved.joints[0].name, six.joints[1].name);
const dup = duplicateJoint(six, 2);
assert.equal(dup.model.joints.length, 7);
assert.notEqual(dup.model.joints[3].name, six.joints[2].name);
assert.equal(removeJoint(six, 0).model.joints.length, 5);
const onlyOne = fromTemplate('pantilt');
const single = removeJoint(onlyOne, 0).model;
assert.match(removeJoint(single, 0).error, /moving joint/);
assert.equal(updateJoint(six, 1, { name: six.joints[0].name }).joints[1].name, `${six.joints[0].name} 2`);
assert.equal(uniqueName(six, 'x'.repeat(30)).length, 15);

// 6. tool, base and paint
let t = setTool(six, { type: 'torch' });
assert.equal(toolOf(t).length, 190, 'new tool -> its default length');
t = setTool(t, { length: 250 });
assert.equal(toolOf(t).length, 250);
assert.equal(six.kind, 'articulated6');
assert.equal(t.kind, 'articulated6', 'tool changes keep the template');
let b = setBase(six, { mount: 'wall' });
assert.deepEqual([baseOf(b).mount, baseOf(b).height], ['wall', 600]);
b = setBase(setBase(six, { type: 'riser' }), {});
assert.equal(baseOf(b).height, 300);
assert.equal(setStyle(six, { housing: 'orange' }).style.housing, 'orange');
// a longer tool moves the TCP by exactly the difference along the tool axis
const tcp = m => forwardKinematics(m, m.joints.map(() => 0)).tcpPosition;
const longer = setTool(six, { length: toolOf(six).length + 100 });
const diff = tcp(longer).map((v, k) => v - tcp(six)[k]);
assert.ok(Math.abs(Math.hypot(...diff) - 100) < 1e-9);

// 7. stats: deterministic, sensible numbers
const s1 = robotStats(six);
const s2 = robotStats(six);
assert.equal(s1.reach, s2.reach);
assert.equal(s1.dof, 6);
assert.ok(s1.reach >= Math.hypot(...tcp(six)) - 150 - 1e-9, 'reach covers the zero pose (from the base origin)');
assert.ok(s1.reach < 1000 && s1.zMax > s1.zMin);
const sc = robotStats(fromTemplate('scara'));
assert.ok(Math.abs(sc.zMax - sc.zMin - 150) < 1e-6, `SCARA vertical range = its 150 mm Z stroke (${sc.zMax - sc.zMin})`);
assert.equal(robotStats(fromTemplate('cartesian')).prismatic, 3);
// floor-mounted robots that dig into the floor get a warning
const low = setBase(fromTemplate('articulated6'), { type: 'none' });
low.joints[0].d = 20;
assert.ok(warningsFor(low).some(w => w.level === 'info' && /below the base plane/.test(w.text)));

// 8. normalize keeps old (v7.2) saved models working
const old = { kind: 'custom', name: 'old', joints: PRESETS.custom.build().joints };
const norm = normalize(old);
assert.equal(norm.tool.type, 'flange');
assert.equal(norm.base.mount, 'floor');
assert.deepEqual(validateModel(norm), []);

console.log('builder tests passed');
