// Node test for frontend/js/calibration.js:  node tests/calibration.test.mjs
import assert from 'node:assert/strict';
import {
    jointInfo, analyzeDirection, analyzeClosedLoopMove, visualFix, autoTuneStep, testTravel,
    gearFromMeasurement, limitsFrom, calibrationSnippet, calibrationChanges, stepApplies, responseScore,
} from '../frontend/js/calibration.js';

const DEG = Math.PI / 180;

// Same joints as tools/simulated_board.py
const base = jointInfo({ name: 'Base Yaw', drv: { type: 'stepdir', step: 25, dir: 26, en: 27, spr: 3200 }, menc: { type: 'as5047', cs: 15 }, enc: { type: 'as5600' }, gear: 5, dir: 1 });
const shoulder = jointInfo({ drv: { type: 'odrive_can', node: 1 }, enc: { type: 'quadrature', a: 32, b: 33, cpr: 4000 }, gear: 10 });
const elbow = jointInfo({ drv: { type: 'dc', mode: 'pwm_dir' }, menc: { type: 'quadrature' }, enc: { type: 'driver' }, gear: 30 });
const openStepper = jointInfo({ drv: { type: 'stepdir' }, enc: { type: 'as5600' }, gear: 4 });

// 1. joint info
assert.equal(base.driver, 'stepdir');
assert.ok(base.hasMenc && base.hasJenc && base.absoluteJenc && !base.openLoop);
assert.ok(shoulder.hasJenc && !shoulder.absoluteJenc && !shoulder.local);
assert.ok(elbow.hasMenc && !elbow.hasJenc);
assert.ok(openStepper.openLoop);
assert.equal(stepApplies('tune', openStepper), false);
assert.equal(stepApplies('gear', jointInfo({ drv: { type: 'none' }, enc: { type: 'as5600' } })), false);
assert.equal(testTravel(base), 0.5);
assert.ok(Math.abs(testTravel(elbow) - 4 * DEG * 30) < 1e-9);
assert.equal(testTravel(jointInfo({ drv: { type: 'stepdir' }, gear: 100 })), 3.0);

// 2. everything right
let r = analyzeDirection({ motor_encoder: 0.49, joint_encoder: 0.08 }, base);
assert.equal(r.status, 'ok');
assert.ok(Math.abs(r.gearEstimate - 0.49 / 0.08) < 1e-9);

// 3. stepper coil reversed: both encoders see the motor going backwards -> reverse the MOTOR
r = analyzeDirection({ motor_encoder: -0.49, joint_encoder: -0.08 }, base);
assert.deepEqual(r.fix, { rev: true });

// 4. motor encoder reversed, joint encoder follows the command -> reverse the MOTOR ENCODER
r = analyzeDirection({ motor_encoder: -0.49, joint_encoder: 0.08 }, base);
assert.deepEqual(r.fix, { mrev: true });

// 5. joint encoder reversed only
r = analyzeDirection({ motor_encoder: 0.49, joint_encoder: -0.08 }, base);
assert.deepEqual(r.fix, { erev: true });

// 6. already reversed motor + dir -1: the fix toggles the current setting
const flipped = jointInfo({ drv: { type: 'stepdir', rev: true }, menc: { type: 'as5047' }, enc: { type: 'as5600', rev: true }, gear: 5, dir: -1 });
r = analyzeDirection({ motor_encoder: 0.4, joint_encoder: -0.07 }, flipped);   // dir -1: joint should go negative
assert.equal(r.status, 'ok', r.lines.join(' '));
r = analyzeDirection({ motor_encoder: 0.4, joint_encoder: 0.07 }, flipped);
assert.deepEqual(r.fix, { erev: false });

// 7. DC elbow without a joint encoder: motor encoder reversed -> reverse the motor encoder
r = analyzeDirection({ motor_encoder: -1.5, joint_encoder: null }, elbow);
assert.deepEqual(r.fix, { mrev: true });

// 8. nothing moved / joint encoder silent / open-loop stepper
assert.equal(analyzeDirection({ motor_encoder: 0.001, joint_encoder: 0 }, base).status, 'no_motion');
assert.equal(analyzeDirection({ motor_encoder: 0.4, joint_encoder: 0.0001 }, base).status, 'no_joint_motion');
assert.deepEqual(analyzeDirection({ motor_encoder: null, joint_encoder: -0.05 }, openStepper).fix, { erev: true });
assert.equal(analyzeDirection({ motor_encoder: null, joint_encoder: 0.05 }, openStepper).status, 'ok');

// 9. ODrive: closed-loop move
assert.deepEqual(analyzeClosedLoopMove({ dm: 3 * DEG, dj: -2.8 * DEG }, shoulder).fix, { erev: true });
assert.equal(analyzeClosedLoopMove({ dm: 3 * DEG, dj: 2.8 * DEG }, shoulder).status, 'ok');
assert.equal(analyzeClosedLoopMove({ dm: 0.1 * DEG, dj: 0 }, shoulder).status, 'no_motion');

// 10. wrong way by eye: flip dir, and the joint encoder with it
assert.deepEqual(visualFix(base), { dir: -1, erev: true });
assert.deepEqual(visualFix(elbow), { dir: -1 });

// 11. gear from a protractor, limits with a margin
assert.ok(Math.abs(gearFromMeasurement(30, 90, 84.375) - 32) < 1e-9);
assert.equal(gearFromMeasurement(30, 90, 0), null);
const lim = limitsFrom(1.0, -1.2, 2);
assert.ok(Math.abs(lim.min - (-1.2 + 2 * DEG)) < 1e-12 && Math.abs(lim.max - (1.0 - 2 * DEG)) < 1e-12);
assert.equal(limitsFrom(0.01, 0.02, 2), null);

// 12. auto-tune rules
const A = 5 * DEG;
let step = autoTuneStep('pid', { kp: 20, ki: 0 }, { rise_time: null }, A);
assert.equal(step.gains.kp, 32);
step = autoTuneStep('pid', { kp: 20, ki: 0 }, { rise_time: 0.05, overshoot_pct: 30, settled: true }, A);
assert.equal(step.gains.kp, 13);
step = autoTuneStep('pid', { kp: 0.5, ki: 0.5 }, { rise_time: 0.05, overshoot_pct: 40, settled: false }, A);
assert.deepEqual([step.gains.kp, step.gains.ki], [0.425, 0.3], 'integral wind-up: ki is reduced first');
step = autoTuneStep('pid', { kp: 0.5, ki: 0.5 }, { rise_time: 0.05, overshoot_pct: 10, settled: false }, A);
assert.deepEqual([step.gains.kp, step.gains.ki], [0.5, 0.3]);
step = autoTuneStep('pid', { kp: 20, ki: 0 }, { rise_time: 0.05, overshoot_pct: 10, settled: true }, A);
assert.equal(step.gains.kp, 17);
step = autoTuneStep('pid', { kp: 20, ki: 0 }, { rise_time: 0.05, overshoot_pct: 3, settled: false }, A);
assert.equal(step.gains.kp, 15);
step = autoTuneStep('pid', { kp: 0.5, ki: 0 }, { rise_time: 0.05, overshoot_pct: 3, settled: true, steady_state_error: 0.2 * A }, A);
assert.equal(step.gains.ki, 0.25);
step = autoTuneStep('odrive', { pos_gain: 20 }, { rise_time: 0.6, overshoot_pct: 0, settled: true, steady_state_error: 0 }, A);
assert.equal(step.gains.pos_gain, 28);
step = autoTuneStep('pid', { kp: 20, ki: 0 }, { rise_time: 0.06, overshoot_pct: 4, settled: true, steady_state_error: 0 }, A);
assert.ok(step.done);

// 13. sketch snippet and change list
const values = { gear: 5.2, rev: true, min: -1, max: 1.2, ezero: 0.123, offset: 0.5 };
const code = calibrationSnippet('Base Yaw', base, values, { kp: 25, ki: 0, kd: 0, kff: 1 });
assert.ok(code.includes('.gearRatio(5.2)'));
assert.ok(code.includes('Base_Yaw_motor.reversed();'));
assert.ok(code.includes('Base_Yaw_encoder.setZeroOffset(0.12300);'));
assert.ok(code.includes('.limitsDegrees(-57.3, 68.8)'));
assert.ok(code.includes('.pid(25, 0, 0)'));
assert.deepEqual(calibrationChanges(base, { ...base, ...values, hasLimits: true }).sort(), ['ezero', 'gear', 'max', 'min', 'offset', 'rev']);

assert.deepEqual(calibrationChanges({ ...base, hasLimits: false, min: null, max: null }, { ...base, hasLimits: false, min: 0, max: 0 }), [],
    '"no limits" before and after is not a change');
assert.ok(responseScore({ rise_time: 0.08, overshoot_pct: 3, settled: true }) < responseScore({ rise_time: 0.05, overshoot_pct: 40, settled: false }));

console.log('calibration tests passed');
