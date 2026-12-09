// Node test for frontend/js/hw-catalog.js:  node tests/hw_catalog.test.mjs
import assert from 'node:assert/strict';
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import {
    defaultDraft, validateDraft, toDeviceConfig, fromDeviceConfig, generateSketch, newJoint, busUsage,
} from '../frontend/js/hw-catalog.js';

const here = dirname(fileURLToPath(import.meta.url));

// 1. Four ODrive joints on two MKS ODrive Minis: valid
const draft = defaultDraft(['base', 'shoulder', 'elbow', 'wrist']);
draft.joints.forEach(j => { j.minDeg = -90; j.maxDeg = 90; j.gear = 10; });
let result = validateDraft(draft);
assert.deepEqual(result.errors, [], JSON.stringify(result.errors));
assert.deepEqual(draft.joints.map(j => j.node), [0, 1, 2, 3]);

// 2. Duplicate CAN ID is an error on that joint
draft.joints[3].node = 2;
result = validateDraft(draft);
assert.ok(result.errors.some(e => e.text.includes('CAN ID 2')));
assert.equal(result.fields['j3.node'], 'error');
draft.joints[3].node = 3;

// 3. Pin rules for the classic ESP32
draft.can.tx = 34;
assert.ok(validateDraft(draft).errors.some(e => e.text.includes('input-only')));
draft.can.tx = 7;
assert.ok(validateDraft(draft).errors.some(e => e.text.includes('flash')));
draft.can.tx = 12;
assert.ok(validateDraft(draft).warnings.some(e => e.text.includes('strapping')));
draft.can.tx = 5;
assert.ok(!validateDraft(draft).warnings.some(e => e.field === 'can.tx'));

// 4. Mixed encoders: quadrature on the SPI clock pin collides
const mixed = defaultDraft(['base', 'shoulder']);
mixed.joints[0].minDeg = -180; mixed.joints[0].maxDeg = 180; mixed.joints[0].gear = 10;
mixed.joints[1].node = 2; mixed.joints[1].encoder = 'as5600'; mixed.joints[1].gear = 20; mixed.joints[1].reversed = true;
mixed.joints[1].minDeg = -90; mixed.joints[1].maxDeg = 90;
const enc1 = newJoint(2, 'aux_ab', 'none'); enc1.encoder = 'quadrature'; enc1.a = 18; enc1.b = 33; enc1.cpr = 4000;
const enc2 = newJoint(3, 'aux_spi', 'none'); enc2.encoder = 'as5047'; enc2.cs = 15; enc2.rev = true;
mixed.joints.push(enc1, enc2);
result = validateDraft(mixed);
assert.ok(result.errors.some(e => e.text.includes('GPIO 18 is already used')), JSON.stringify(result.errors));
enc1.a = 32;
result = validateDraft(mixed);
assert.deepEqual(result.errors, [], JSON.stringify(result.errors));

// 5. Encoder-only joint without encoder is refused; two AS5600 refused
const lonely = newJoint(4, 'x', 'none'); lonely.encoder = 'none';
assert.ok(validateDraft({ ...mixed, joints: [...mixed.joints, lonely] }).errors.some(e => e.text.includes('needs an encoder')));
const second = newJoint(4, 'y', 'none'); second.encoder = 'as5600';
assert.ok(validateDraft({ ...mixed, joints: [...mixed.joints, second] }).errors.some(e => e.text.includes('AS5600')));

// 6. Board config round trip (degrees <-> radians)
const cfg = toDeviceConfig(mixed);
assert.equal(cfg.can.tx, 5);
assert.equal(cfg.joints[1].dir, -1);
assert.ok(Math.abs(cfg.joints[0].max - Math.PI) < 1e-3);
assert.deepEqual(cfg.joints[2].enc, { type: 'quadrature', a: 32, b: 33, cpr: 4000 });
assert.equal(JSON.stringify({ t: 'SET_CONFIG', s: 1, cfg }).length < 1900, true);
const back = fromDeviceConfig(cfg, mixed);
assert.deepEqual(back.joints.map(j => [j.name, j.driver, j.node, j.encoder, j.gear, j.reversed, j.minDeg, j.maxDeg]),
    mixed.joints.map(j => [j.name, j.driver, j.driver === 'odrive_can' ? j.node : back.joints[mixed.joints.indexOf(j)].node, j.encoder, j.gear, j.reversed, j.minDeg, j.maxDeg]));

// 7. ESP32-S3 / C3 defaults are valid out of the box
for (const key of ['esp32s3', 'esp32c3']) {
    const d = defaultDraft(['a', 'b']);
    d.board = key;
    const board = (await import('../frontend/js/hw-catalog.js')).boardByKey(key);
    d.can = { ...d.can, ...board.defaults.can };
    d.joints.forEach(j => { j.minDeg = -10; j.maxDeg = 10; });
    assert.deepEqual(validateDraft(d).errors, [], key);
}

// 8. Generated sketch, written out for an arduino-cli compile check
const sketch = generateSketch(mixed, 'Test arm');
const out = join(here, 'generated', 'dclab_robot');
mkdirSync(out, { recursive: true });
writeFileSync(join(out, 'dclab_robot.ino'), sketch);
writeFileSync(join(here, 'generated', 'config.json'), JSON.stringify(cfg, null, 2));
// 9. Joint <-> model links: defaults follow the index, survive "Read from board", duplicates refused
const linked = defaultDraft(['base', 'shoulder', 'elbow']);
assert.deepEqual(linked.joints.map(j => j.model), [0, 1, 2]);
linked.joints.splice(0, 1);                      // delete hardware joint 1
assert.deepEqual(linked.joints.map(j => [j.name, j.model]), [['shoulder', 1], ['elbow', 2]]);
const reread = fromDeviceConfig(toDeviceConfig(linked), linked);
assert.deepEqual(reread.joints.map(j => j.model), [1, 2]);
assert.ok(!('model' in toDeviceConfig(linked).joints[0]), 'the link stays in the studio, not on the board');
linked.joints[1].model = 1;
assert.ok(validateDraft(linked).errors.some(e => e.field === 'j1.model'));

// 10. MCP2515 SPI CAN module (your FireBeetle setup): CS + SPI pins instead of TX/RX
const mcpDraft = defaultDraft(['joint_1']);
mcpDraft.can.xcvr = 'MCP2515';
mcpDraft.can.bitrate = 250000;
mcpDraft.joints[0].node = 2;
mcpDraft.joints[0].gear = 100;
mcpDraft.joints[0].minDeg = -180;
mcpDraft.joints[0].maxDeg = 180;
result = validateDraft(mcpDraft);
assert.deepEqual(result.errors, [], JSON.stringify(result.errors));
assert.ok(result.warnings.some(w => w.text.includes('MISO')), 'warns about the 5 V MISO line');
const mcpCfg = toDeviceConfig(mcpDraft);
assert.deepEqual(mcpCfg.can, { type: 'mcp2515', cs: 5, xtal: 8, bitrate: 250000, xcvr: 'MCP2515' });
assert.deepEqual(mcpCfg.spi, { sck: 18, miso: 19, mosi: 23 });
assert.equal(fromDeviceConfig(mcpCfg, defaultDraft([])).can.xcvr, 'MCP2515');
mcpDraft.can.cs = 18;   // collides with SPI SCK
assert.ok(validateDraft(mcpDraft).errors.some(e => e.text.includes('GPIO 18')));
mcpDraft.can.cs = 5;
const mcpSketch = generateSketch(mcpDraft, 'FireBeetle test');
assert.ok(mcpSketch.includes('CanBus can = CanBus::mcp2515(5, 250000, 8000000);'));
assert.ok(mcpSketch.includes('Encoder::setSpiPins(18, 19, 23);'));
mkdirSync(join(here, 'generated', 'dclab_mcp2515'), { recursive: true });
writeFileSync(join(here, 'generated', 'dclab_mcp2515', 'dclab_mcp2515.ino'), mcpSketch);

// 11. v7 - no CAN at all: stepper + DC motor driven from ESP32 pins, PID on the ESP32
const local = defaultDraft([]);
const arm = newJoint(0, 'arm', 'stepdir');
Object.assign(arm, {
    stepPin: 25, dirPin: 26, enPin: 27, spr: 3200,
    mencType: 'as5047', mencCs: 15,            // motor shaft, SPI
    encoder: 'as5600',                          // joint output, I2C
    gear: 5, minDeg: -120, maxDeg: 120, vmaxDeg: 170, amaxDeg: 1100, ferrDeg: 17,
    kp: 25, kff: 1,
});
const wrist = newJoint(1, 'wrist', 'pwm_dc');
Object.assign(wrist, {
    dcMode: 'pwm_dir', pwmPin: 32, dirPin: 33, pwmHz: 20000,
    mencType: 'quadrature', mencA: 34, mencB: 35, mencCpr: 1200,
    encoder: 'driver', gear: 30, minDeg: -170, maxDeg: 170,
    kp: 0.5, ki: 0.8, kd: 0.01, imax: 0.4, omax: 0.9,
});
local.joints = [arm, wrist];
result = validateDraft(local);
assert.deepEqual(result.errors, [], JSON.stringify(result.errors));
assert.ok(result.warnings.some(w => w.text.includes('pull-ups')), 'GPIO 34/35 pull-up warning');
const usage = busUsage(local);
assert.deepEqual([usage.can, usage.spi, usage.i2c, usage.local], [false, true, true, 2]);
const localCfg = toDeviceConfig(local);
assert.equal(localCfg.can, undefined, 'no CAN section when no ODrive is used');
assert.deepEqual(localCfg.joints[0].drv, { type: 'stepdir', step: 25, dir: 26, en: 27, spr: 3200 });
assert.deepEqual(localCfg.joints[0].menc, { type: 'as5047', cs: 15 });
assert.deepEqual(localCfg.joints[0].enc, { type: 'as5600' });
assert.deepEqual(localCfg.joints[0].pid, { kp: 25, kff: 1 });
assert.ok(Math.abs(localCfg.joints[0].ferr - 17 * Math.PI / 180) < 1e-3);
assert.deepEqual(localCfg.joints[1].drv, { type: 'dc', mode: 'pwm_dir', pwm: 32, dir: 33, en: -1, hz: 20000 });
assert.deepEqual(localCfg.joints[1].menc, { type: 'quadrature', a: 34, b: 35, cpr: 1200 });
assert.equal(localCfg.joints[1].fb, 'motor');
assert.ok(JSON.stringify({ t: 'SET_CONFIG', s: 1, cfg: localCfg }).length < 1900);

// 12. Round trip keeps every ESP32-motor field
const localBack = fromDeviceConfig(localCfg, local);
const keys = ['driver', 'stepPin', 'dirPin', 'enPin', 'spr', 'pwmPin', 'pwmHz', 'dcMode', 'mencType', 'mencA', 'mencB', 'mencCpr', 'mencCs',
    'encoder', 'gear', 'minDeg', 'maxDeg', 'kp', 'ki', 'kd', 'kff', 'imax', 'omax', 'fb'];
local.joints.forEach((j, i) => keys.forEach(k => assert.deepEqual(localBack.joints[i][k], j[k], `${j.name}.${k}`)));
assert.ok(Math.abs(localBack.joints[0].ferrDeg - 17) < 0.01);
assert.ok(Math.abs(localBack.joints[0].amaxDeg - 1100) < 0.1);

// 13. ESP32-motor rules
const clone = () => JSON.parse(JSON.stringify(local));
let bad = clone();
bad.joints[1].mencType = 'none';                          // DC motor without any encoder
assert.ok(validateDraft(bad).errors.some(e => e.text.includes('DC motor needs an encoder')));
bad.joints[1].encoder = 'quadrature'; bad.joints[1].a = 16; bad.joints[1].b = 17; bad.joints[1].fb = 'joint';
assert.deepEqual(validateDraft(bad).errors, [], 'DC motor on the joint encoder is allowed');
assert.ok(validateDraft(bad).warnings.some(w => w.text.includes('backlash is inside the loop')));
bad = clone();
bad.joints[0].fb = 'joint'; bad.joints[0].encoder = 'driver';
assert.ok(validateDraft(bad).errors.some(e => e.field === 'j0.fb'));
bad = clone();
bad.joints[0].stepPin = 34;                               // input-only
assert.ok(validateDraft(bad).errors.some(e => e.field === 'j0.stepPin' && e.text.includes('input-only')));
bad = clone();
bad.joints[0].dirPin = 32;                                // collides with the DC PWM pin
assert.ok(validateDraft(bad).errors.some(e => e.text.includes('GPIO 32 is already used')));
bad = clone();
bad.joints[1].omax = 1.5;
assert.ok(validateDraft(bad).errors.some(e => e.field === 'j1.omax'));
bad = clone();
bad.joints[1].pwmHz = 50;
assert.ok(validateDraft(bad).errors.some(e => e.field === 'j1.pwmHz'));
bad = clone();
bad.joints[0].kp = -1;
assert.ok(validateDraft(bad).errors.some(e => e.field === 'j0.kp'));
bad = clone();
bad.joints[1].mencType = 'as5600';                        // second AS5600 on the bus (joint 0 has one)
assert.ok(validateDraft(bad).errors.some(e => e.text.includes('AS5600')));
bad = clone();
bad.joints[0].mencType = 'none';                          // open-loop stepper: allowed, warned
assert.deepEqual(validateDraft(bad).errors, []);
assert.ok(validateDraft(bad).warnings.some(w => w.text.includes('open loop')));
assert.equal(toDeviceConfig(bad).joints[0].pid, undefined, 'no PID for an open-loop stepper');
bad = clone();
for (let k = 0; k < 3; k++) {
    const extra = newJoint(2 + k, `dc${k}`, 'pwm_dc');
    Object.assign(extra, { dcMode: 'in_in', in1Pin: [4, 13, 18][k], in2Pin: [16, 17, 19][k], mencType: 'quadrature', mencA: [21, 22, 23][k], mencB: [36, 39, 14][k], minDeg: -1, maxDeg: 1 });
    bad.joints.push(extra);
}
assert.ok(validateDraft(bad).errors.some(e => e.text.includes('At most 4 motors')), JSON.stringify(validateDraft(bad).errors));

// 14. Mixed: ODrive on CAN + ESP32 stepper on the same board
const hybrid = defaultDraft(['shoulder']);
hybrid.joints[0].minDeg = -90; hybrid.joints[0].maxDeg = 90;
const base = newJoint(1, 'base', 'stepdir');
Object.assign(base, { stepPin: 25, dirPin: 26, mencType: 'quadrature', mencA: 32, mencB: 33, mencCpr: 4000, fb: 'motor', minDeg: -180, maxDeg: 180, enHi: true, motorRev: true });
hybrid.joints.push(base);
assert.deepEqual(validateDraft(hybrid).errors, []);
const hybridCfg = toDeviceConfig(hybrid);
assert.equal(hybridCfg.can.type, 'twai');
assert.deepEqual(hybridCfg.joints[1].drv, { type: 'stepdir', step: 25, dir: 26, en: -1, spr: 3200, en_hi: true, rev: true });

// 15. Sketches for the arduino-cli compile check
const localSketch = generateSketch(local, 'No-CAN arm');
assert.ok(!localSketch.includes('CanBus'), 'no CAN object without ODrive joints');
assert.ok(localSketch.includes('LocalMotor arm_motor = LocalMotor::stepDir(25, 26, 27, 3200);'));
assert.ok(localSketch.includes('LocalMotor wrist_motor = LocalMotor::dcPwmDir(32, 33, -1, 20000);'));
assert.ok(localSketch.includes('.encoder(arm_motor_enc)'));
assert.ok(localSketch.includes('.pid(25, 0, 0)'));
assert.ok(localSketch.includes('robot.addJoint("arm", arm_motor, arm_encoder).gearRatio(5)'));
assert.ok(localSketch.includes('.followingError('));
const jointFb = clone();
jointFb.joints[1].encoder = 'quadrature'; jointFb.joints[1].a = 16; jointFb.joints[1].b = 17; jointFb.joints[1].fb = 'joint'; jointFb.joints[1].mencType = 'none';
jointFb.joints[1].dcMode = 'in_in'; jointFb.joints[1].in1Pin = 32; jointFb.joints[1].in2Pin = 33;
assert.deepEqual(validateDraft(jointFb).errors, []);
const jointFbSketch = generateSketch(jointFb, 'Joint feedback');
assert.ok(jointFbSketch.includes('LocalMotor::dcInIn(32, 33, 20000)'));
assert.ok(jointFbSketch.includes('.feedback(Feedback::Joint)'));
const hybridSketch = generateSketch(hybrid, 'Hybrid');
assert.ok(hybridSketch.includes('CanBus can(5, 4, 500000);'));
assert.ok(hybridSketch.includes('.reversed()') && hybridSketch.includes('.enableActiveHigh()'));
for (const [name, text] of [['dclab_local', localSketch], ['dclab_joint_fb', jointFbSketch], ['dclab_hybrid', hybridSketch]]) {
    mkdirSync(join(here, 'generated', name), { recursive: true });
    writeFileSync(join(here, 'generated', name, `${name}.ino`), text);
}

// 16. v7.1 - calibration values from the board survive "Read from board" -> "Send to board"
const calCfg = JSON.parse(JSON.stringify(localCfg));
calCfg.joints[0].offset = 0.1234;
calCfg.joints[0].enc.zero = -0.5;
calCfg.joints[0].drv.rev = true;
calCfg.joints[1].home = 0.25;
const calDraft = fromDeviceConfig(calCfg, local);
assert.equal(calDraft.joints[0].offset, 0.1234);
assert.equal(calDraft.joints[0].encZero, -0.5);
assert.equal(calDraft.joints[0].motorRev, true);
assert.equal(calDraft.joints[1].home, 0.25);
const resent = toDeviceConfig(calDraft);
assert.equal(resent.joints[0].offset, 0.1234);
assert.equal(resent.joints[0].enc.zero, -0.5);
assert.equal(resent.joints[0].drv.rev, true);
assert.equal(resent.joints[1].home, 0.25);
assert.equal(resent.joints[1].enc.zero, undefined, 'no joint encoder, no encoder zero');
const calSketch = generateSketch(calDraft, 'Calibrated');
assert.ok(calSketch.includes('arm_encoder.setZeroOffset(-0.5);'));
assert.ok(calSketch.includes('.homeDegrees(14.32)'));
assert.ok(!calSketch.includes('.offset('), 'absolute joint encoder: no offset needed');
mkdirSync(join(here, 'generated', 'dclab_calibrated'), { recursive: true });
writeFileSync(join(here, 'generated', 'dclab_calibrated', 'dclab_calibrated.ino'), calSketch);

console.log(sketch);
console.log(mcpSketch);
console.log(localSketch);
console.log('hw-catalog tests passed');
