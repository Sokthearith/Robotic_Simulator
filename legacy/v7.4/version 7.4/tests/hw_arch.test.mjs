// Node tests for the v7.4 hardware architectures:  node tests/hw_arch.test.mjs
//   - v7.3 drafts migrate without changing what is sent to the board
//   - every catalog entry is consistent
//   - each architecture path: selection, validation, pin mapping, device config, diagram
import assert from 'node:assert/strict';
import {
    defaultDraft, newJoint, toDeviceConfig, fromDeviceConfig, validateDraft, generateSketch, migrateJoint, BOARDS, boardByKey, pinUsage, busUsage,
} from '../frontend/js/hw-catalog.js';
import {
    ARCHITECTURES, MOTOR_TYPES, DRIVER_MODELS, SIGNAL_FIELDS, driverModel, compatibleDrivers, motorBlockedReason,
    ensureArch, setArchitecture, setMotorType, applyDriverModel, syncArchFromDriver,
} from '../frontend/js/hw-arch.js';
import { wiringModel, renderWiring } from '../frontend/js/wiring-diagram.js';

const clone = v => JSON.parse(JSON.stringify(v));
const texts = list => list.map(e => e.text).join(' | ');
const hasError = (result, pattern) => result.errors.some(e => pattern.test(e.text));

// ------------------------------------------------------------------ 1. catalog consistency
const FIRMWARE = ['odrive_can', 'stepdir', 'pwm_dc', 'servo'];
for (const d of DRIVER_MODELS) {
    assert.ok(ARCHITECTURES[d.arch], `${d.id}: architecture`);
    assert.ok(d.motors.length && d.motors.every(m => MOTOR_TYPES[m]), `${d.id}: motor types`);
    assert.ok(d.firmware === null || FIRMWARE.includes(d.firmware.driver), `${d.id}: firmware path`);
    assert.ok(d.firmware || d.unsupported, `${d.id}: unsupported drivers explain why`);
    d.signals.forEach(s => assert.ok(SIGNAL_FIELDS.includes(s.field), `${d.id}.${s.id}: field ${s.field}`));
    if (d.arch === 'direct') assert.ok(d.motors.every(m => !MOTOR_TYPES[m].needsDriver), `${d.id}: only driverless motors connect directly`);
    if (d.motorSupply) assert.ok(!(d.motorSupply.min > d.motorSupply.max), `${d.id}: supply range`);
    if (!d.legacy && !d.generic && d.firmware) assert.ok(d.verified, `${d.id}: catalog data must say what was verified`);
}
assert.ok(motorBlockedReason('direct', 'dc') && motorBlockedReason('direct', 'stepper') && motorBlockedReason('direct', 'bldc'), 'bare motors never connect to MCU pins');
assert.equal(motorBlockedReason('direct', 'servo'), null);
assert.ok(motorBlockedReason('can', 'stepper'), 'no CAN stepper in the catalog');
assert.ok(motorBlockedReason('mcu_driver', 'servo'), 'servo is direct');
assert.deepEqual(compatibleDrivers('mcu_driver', 'stepper').filter(d => !d.legacy).map(d => d.id), ['a4988', 'drv8825', 'tmc2209']);

// ------------------------------------------------------------------ 2. v7.3 drafts: migration keeps the board config identical
const old = defaultDraft(['base', 'shoulder', 'elbow', 'wrist', 'probe']);
old.joints.forEach(j => {
    for (const key of ['arch', 'motorType', 'driverModel', 'supplyV', 'levelShifter', 'motorFeedback', 'servoPin', 'servoMinUs', 'servoMaxUs', 'servoRangeDeg', 'foc1Pin', 'foc2Pin', 'foc3Pin', 'focEnPin', 'hallA', 'hallB', 'hallC']) delete j[key];
});
Object.assign(old.joints[1], { driver: 'stepdir', stepPin: 25, dirPin: 26, enPin: 27, spr: 3200, mencType: 'none' });
Object.assign(old.joints[2], { driver: 'pwm_dc', dcMode: 'in_in', in1Pin: 32, in2Pin: 33, mencType: 'quadrature', mencA: 34, mencB: 35 });
Object.assign(old.joints[3], { driver: 'pwm_dc', dcMode: 'pwm_dir', pwmPin: 13, dirPin: 14, mencType: 'as5600' });
Object.assign(old.joints[4], { driver: 'none', encoder: 'quadrature', a: 16, b: 17 });
old.joints.forEach((j, i) => Object.assign(j, { minDeg: -90, maxDeg: 90 }));
const beforeConfig = toDeviceConfig(clone(old));
const beforeErrors = validateDraft(clone(old)).errors;
const migrated = clone(old);
migrated.joints.forEach(migrateJoint);
assert.deepEqual(migrated.joints.map(j => j.driverModel), ['odrive', 'stepdir_generic', 'hbridge_in_in', 'hbridge_pwm_dir', null]);
assert.deepEqual(migrated.joints.map(j => j.arch), ['can', 'mcu_driver', 'mcu_driver', 'mcu_driver', 'none']);
assert.deepEqual(migrated.joints.map(j => j.motorType), ['bldc', 'stepper', 'dc', 'dc', null]);
assert.deepEqual(toDeviceConfig(migrated), beforeConfig, 'board config unchanged by the migration');
assert.deepEqual(validateDraft(migrated).errors, beforeErrors, 'no new errors for old configurations');
assert.ok(validateDraft(migrated).infos.some(i => /generic/.test(i.text)), 'generic entries invite picking the exact driver');
// the board config read back keeps the hardware description
applyDriverModel(migrated.joints[1], 'a4988');
const readBack = fromDeviceConfig(toDeviceConfig(migrated), migrated);
assert.equal(readBack.joints[1].driverModel, 'a4988');
assert.equal(readBack.joints[0].driverModel, 'odrive');
// changing the firmware driver in the table re-syncs the description
const synced = clone(migrated.joints[1]);
synced.driver = 'pwm_dc';
synced.dcMode = 'pwm_dir';
syncArchFromDriver(synced);
assert.equal(synced.driverModel, 'hbridge_pwm_dir');
console.log('  migration: v7.3 drafts -> generic entries, identical board config and errors');

// ------------------------------------------------------------------ 3. paths
const board = boardByKey('esp32');
const draftWith = setup => {
    const d = defaultDraft(['j1']);
    setup(d.joints[0], d);
    return d;
};

// 3a. ODrive over CAN (baseline): valid, CAN in the device config, diagram has CAN + phases from the driver
{
    const d = draftWith(j => Object.assign(j, { minDeg: -90, maxDeg: 90 }));
    const result = validateDraft(d);
    assert.deepEqual(result.errors, []);
    assert.equal(toDeviceConfig(d).joints[0].drv.type, 'odrive_can');
    const w = wiringModel(d, 0, board);
    assert.ok(w.wires.some(x => x.kind === 'can') && w.wires.some(x => x.kind === 'phase'));
}

// 3b. MCU -> A4988 -> stepper: required pins, supply range, device config
{
    const d = draftWith(j => {
        setArchitecture(j, 'mcu_driver');
        setMotorType(j, 'stepper');
        applyDriverModel(j, 'a4988');
        Object.assign(j, { minDeg: -90, maxDeg: 90 });
    });
    let result = validateDraft(d);
    assert.ok(hasError(result, /STEP: choose a pin/) && hasError(result, /DIR: choose a pin/), texts(result.errors));
    Object.assign(d.joints[0], { stepPin: 25, dirPin: 26, enPin: null, supplyV: 24 });
    result = validateDraft(d);
    assert.deepEqual(result.errors, [], texts(result.errors));
    assert.deepEqual(toDeviceConfig(d).joints[0].drv, { type: 'stepdir', step: 25, dir: 26, en: -1, spr: 3200 });
    d.joints[0].supplyV = 40;
    assert.ok(hasError(validateDraft(d), /above the Pololu A4988 carrier limit of 35 V/));
    d.joints[0].supplyV = 5;
    assert.ok(hasError(validateDraft(d), /below the Pololu A4988 carrier minimum of 8 V/));
    d.joints[0].supplyV = 24;
    d.joints[0].stepPin = 34;                    // input-only pin cannot drive STEP
    assert.ok(hasError(validateDraft(d), /input-only/));
    d.joints[0].stepPin = 6;                     // flash pin
    assert.ok(hasError(validateDraft(d), /flash/));
    d.joints[0].stepPin = 25;
    const w = wiringModel(d, 0, board);
    const mcuPorts = w.nodes.find(n => n.id === 'mcu').ports.map(p => p.label);
    assert.ok(mcuPorts.includes('GPIO 25 · STEP') && mcuPorts.includes('GPIO 26 · DIR'), mcuPorts.join(','));
    assert.ok(w.wires.some(x => x.kind === 'logic' && x.to === 'drv.vdd'), 'A4988 VDD from the MCU 3V3');
}

// 3c. BTS7960: 5 V logic buffer -> level shifter required
{
    const d = draftWith(j => {
        setArchitecture(j, 'mcu_driver');
        setMotorType(j, 'dc');
        applyDriverModel(j, 'bts7960');
        Object.assign(j, { in1Pin: 32, in2Pin: 33, mencA: 34, mencB: 35, supplyV: 12, minDeg: -90, maxDeg: 90 });
    });
    assert.equal(d.joints[0].driver, 'pwm_dc');
    assert.equal(d.joints[0].dcMode, 'in_in');
    assert.ok(hasError(validateDraft(d), /level shifter/));
    d.joints[0].levelShifter = true;
    assert.deepEqual(validateDraft(d).errors, [], texts(validateDraft(d).errors));
    assert.ok(validateDraft(d).infos.some(i => /from 5 V/.test(i.text)), 'logic powered from 5 V');
    // L298N: VIH 2.3 V -> 3.3 V is fine without a shifter
    applyDriverModel(d.joints[0], 'l298n');
    d.joints[0].levelShifter = false;
    assert.ok(!hasError(validateDraft(d), /level shifter/));
    // MD10C switches the firmware to PWM + DIR
    applyDriverModel(d.joints[0], 'md10c');
    Object.assign(d.joints[0], { pwmPin: 13, dirPin: 14 });
    assert.equal(toDeviceConfig(d).joints[0].drv.mode, 'pwm_dir');
}

// 3d. Direct: RC servo - pin, pulse limits, no motor encoder, own supply, firmware 'servo'
{
    const d = draftWith(j => {
        setArchitecture(j, 'direct');
        Object.assign(j, { minDeg: -45, maxDeg: 45 });
    });
    const j = d.joints[0];
    assert.equal(j.motorType, 'servo');
    assert.equal(j.driver, 'servo');
    assert.ok(hasError(validateDraft(d), /servo signal: choose a pin/));
    applyDriverModel(j, 'servo_mg996r');
    Object.assign(j, { servoPin: 18, servoMinUs: 1000, servoMaxUs: 2000, servoRangeDeg: 90, supplyV: 6 });
    let result = validateDraft(d);
    assert.deepEqual(result.errors, [], texts(result.errors));
    const cfg = toDeviceConfig(d).joints[0];
    assert.deepEqual(cfg.drv, { type: 'servo', pin: 18, min_us: 1000, max_us: 2000, range: 1.5708 });
    const back = fromDeviceConfig(toDeviceConfig(d), d).joints[0];
    assert.deepEqual([back.driver, back.servoPin, back.servoMinUs, back.servoMaxUs, back.servoRangeDeg, back.driverModel], ['servo', 18, 1000, 2000, 90, 'servo_mg996r']);
    j.supplyV = 12;
    assert.ok(hasError(validateDraft(d), /above .* 6\.6 V/), 'servo supply checked');
    j.supplyV = 6;
    j.servoMaxUs = 2600;
    assert.ok(hasError(validateDraft(d), /outside the TowerPro MG996R servo range/));
    j.servoMaxUs = 2000;
    j.mencType = 'quadrature';
    assert.ok(hasError(validateDraft(d), /closes its loop inside/));
    j.mencType = 'none';
    // safety: no power wire touches the MCU; the servo supply feeds the servo
    const w = wiringModel(d, 0, board);
    assert.ok(w.wires.filter(x => x.kind === 'motor' || x.kind === 'phase').every(x => !x.from.startsWith('mcu.') && !x.to.startsWith('mcu.')), 'no motor power from MCU pins');
    assert.ok(w.wires.some(x => x.kind === 'motor' && x.from.startsWith('psu.') && x.to.startsWith('servo.')));
    assert.ok(w.notes.some(n => /Never power the servo from the MCU/.test(n)));
    assert.ok(generateSketch(d).includes('LocalMotor::servo(18, 1000, 2000, 1.5708)'));
    assert.ok(generateSketch(d).includes('DCLabRobot 0.4+'));
    // a direct DC motor is refused
    j.motorType = 'dc';
    assert.ok(hasError(validateDraft(d), /cannot be connected to MCU pins/));
}

// 3e. BLDC from MCU pins (SimpleFOC Mini): planned, not sent; its pins still checked for conflicts
{
    const d = defaultDraft(['a', 'b']);
    applyDriverModel(d.joints[0], 'a4988');
    Object.assign(d.joints[0], { stepPin: 25, dirPin: 26, supplyV: 12, minDeg: -1, maxDeg: 1 });
    setArchitecture(d.joints[1], 'mcu_driver');
    setMotorType(d.joints[1], 'bldc');
    assert.equal(d.joints[1].driverModel, 'simplefoc_mini');
    Object.assign(d.joints[1], { foc1Pin: 25, foc2Pin: 27, foc3Pin: 14, focEnPin: 12, encoder: 'quadrature', a: 16, b: 17 });
    const result = validateDraft(d);
    assert.ok(hasError(result, /not in DCLabRobot yet/), texts(result.errors));
    assert.ok(hasError(result, /GPIO 25 is already used/), 'pin conflict across joints');
    const w = wiringModel(d, 1, board);
    assert.equal(w.wires.filter(x => x.kind === 'phase').length, 3, 'three motor phases');
}

// 3f. every path draws without NaN, every required-but-unmapped pin is a dashed "missing" wire
for (const model of DRIVER_MODELS) {
    const d = defaultDraft(['x']);
    applyDriverModel(d.joints[0], model.id);
    const w = wiringModel(d, 0, board);
    const svg = renderWiring(w);
    assert.ok(svg.startsWith('<svg') && !svg.includes('NaN'), `${model.id}: svg`);
    const required = model.signals.filter(s => s.required).length;
    assert.ok(w.wires.filter(x => x.kind === 'missing').length >= required, `${model.id}: missing pins drawn`);
    assert.ok(w.wires.filter(x => ['motor', 'phase'].includes(x.kind)).every(x => !x.from.startsWith('mcu.') && !x.to.startsWith('mcu.')), `${model.id}: motor power never from the MCU`);
}
// other boards: pins checked against that board (ESP32-C3 has no GPIO 25)
{
    const d = draftWith(j => applyDriverModel(j, 'servo_sg90'));
    d.board = 'esp32c3';
    Object.assign(d.joints[0], { servoPin: 25, supplyV: 5 });
    assert.ok(hasError(validateDraft(d), /GPIO 25 does not exist/));
    assert.ok(BOARDS.length >= 3);
}
// CAN pins are only taken while a joint uses a CAN driver
{
    const d = defaultDraft(['a']);
    assert.ok(busUsage(d).can);
    assert.equal(pinUsage(d).get(5), 'CAN TX');
    assert.equal(pinUsage(d).get(4), 'CAN RX');
    applyDriverModel(d.joints[0], 'a4988');
    Object.assign(d.joints[0], { stepPin: 5, dirPin: 4, supplyV: 12, minDeg: -1, maxDeg: 1 });   // the old CAN pins, now free
    assert.ok(!busUsage(d).can);
    assert.equal(pinUsage(d).get(5), 'J1 STEP');
    assert.deepEqual(validateDraft(d).errors, [], texts(validateDraft(d).errors));
    assert.equal(toDeviceConfig(d).can, undefined, 'no CAN section sent');
    // back to CAN: the same pins now clash with the stepper of another joint
    d.joints.push(migrateJoint(newJoint(1)));
    Object.assign(d.joints[1], { minDeg: -1, maxDeg: 1 });
    assert.ok(hasError(validateDraft(d), /GPIO 5 is already used/));
}
console.log('  paths: CAN/ODrive, A4988, BTS7960 / L298N / MD10C, RC servo (direct), SimpleFOC (planned) - validation, pins, config, diagram');
console.log('hw-arch tests passed');
