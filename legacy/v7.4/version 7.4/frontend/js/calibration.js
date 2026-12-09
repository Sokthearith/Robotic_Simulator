// Calibration wizard logic: pure functions (no DOM), tested in tests/calibration.test.mjs.
//
// Signs used everywhere (all angles in radians):
//   motor encoder delta  menc  motor rad, after the configured "reverse" of the motor encoder
//   joint encoder delta  jenc  joint rad, after the configured "reverse" of the joint encoder
//   motor side at the joint = motor / (gear x dir)  ->  must move the same way as the joint encoder
//
// Wizard steps: wiring -> direction -> gear -> zero & limits -> tune -> save

export const STEPS = [
    { key: 'wiring', label: 'Wiring', icon: 'cable' },
    { key: 'direction', label: 'Direction', icon: 'arrow-left-right' },
    { key: 'gear', label: 'Gear ratio', icon: 'cog' },
    { key: 'zero', label: 'Zero & limits', icon: 'crosshair' },
    { key: 'tune', label: 'First tuning', icon: 'activity' },
    { key: 'save', label: 'Save', icon: 'save' },
];

const DEG = Math.PI / 180;
const finite = v => typeof v === 'number' && Number.isFinite(v);
const ENCODERS = ['quadrature', 'as5047', 'as5600'];

// What the wizard needs to know about one joint of the board configuration
export function jointInfo(cfg) {
    const drvType = cfg?.drv?.type || 'none';
    const driver = drvType === 'odrive_can' ? 'odrive' : drvType === 'stepdir' ? 'stepdir' : drvType === 'dc' ? 'dc' : 'none';
    const enc = cfg?.enc?.type;
    const menc = cfg?.menc?.type;
    const hasJenc = ENCODERS.includes(enc);
    const hasMenc = ENCODERS.includes(menc);
    const local = driver === 'stepdir' || driver === 'dc';
    return {
        driver,
        local,
        hasMotor: driver !== 'none',
        hasMenc,
        hasJenc,
        jencType: hasJenc ? enc : null,
        absoluteJenc: enc === 'as5047' || enc === 'as5600',
        openLoop: driver === 'stepdir' && !hasMenc && cfg?.fb !== 'joint',
        fb: cfg?.fb === 'joint' ? 'joint' : 'motor',
        gear: finite(cfg?.gear) && cfg.gear > 0 ? cfg.gear : 1,
        dir: (cfg?.dir ?? 1) < 0 ? -1 : 1,
        rev: !!cfg?.drv?.rev,
        mrev: !!cfg?.menc?.rev,
        erev: !!cfg?.enc?.rev,
        offset: finite(cfg?.offset) ? cfg.offset : 0,
        ezero: finite(cfg?.enc?.zero) ? cfg.enc.zero : 0,
        home: finite(cfg?.home) ? cfg.home : null,
        min: finite(cfg?.min) ? cfg.min : null,
        max: finite(cfg?.max) ? cfg.max : null,
        hasLimits: finite(cfg?.min) && finite(cfg?.max) && cfg.min < cfg.max,
    };
}

export function driverLabel(info) {
    if (info.driver === 'odrive') return 'ODrive on CAN';
    if (info.driver === 'stepdir') return info.openLoop ? 'Stepper (open loop)' : 'Stepper + ESP32 PID';
    if (info.driver === 'dc') return 'DC motor + ESP32 PID';
    return 'Encoder only';
}

// Which wizard steps apply to this joint
export function stepApplies(step, info) {
    switch (step) {
        case 'direction':
        case 'zero':
        case 'save':
            return info.hasMotor || info.hasJenc;
        case 'gear':
            return info.hasMotor;
        case 'tune':
            return info.hasMotor && !info.openLoop;
        default:
            return true;
    }
}

// Motor travel for the open-loop direction test: about 4 degrees at the joint, so the joint
// encoder sees the move through the backlash, but never more than the firmware allows.
export function testTravel(info) {
    const wanted = Math.max(0.5, 4 * DEG * info.gear);
    return Math.min(wanted, info.driver === 'stepdir' ? 3.0 : 6.3);
}

const MOTOR_MOVE_MIN = 0.02;   // motor rad
const JOINT_MOVE_MIN = 0.003;  // joint rad (0.17 deg)

/**
 * Reads the result of the open-loop direction test (TEST_DIR) of an ESP32-driven motor.
 * result: {motor_encoder, joint_encoder, commanded}; returns
 *   {status: 'ok' | 'fix' | 'no_motion' | 'no_joint_motion', fix: {rev?, mrev?, erev?}, lines: [...], gearEstimate}
 * The command was "motor forward". When the motor encoder and the joint encoder disagree with it,
 * the joint encoder decides whether the motor or its encoder is reversed. Whether "forward" is the
 * robot model's positive direction is checked afterwards by eye (visualFix).
 */
export function analyzeDirection(result, info) {
    const m = finite(result?.motor_encoder) ? result.motor_encoder : null;
    const j = finite(result?.joint_encoder) ? result.joint_encoder : null;
    const lines = [];
    const fix = {};
    const motorMoved = m !== null && Math.abs(m) >= MOTOR_MOVE_MIN;
    const jointMoved = j !== null && Math.abs(j) >= JOINT_MOVE_MIN;

    if (info.hasMenc && !motorMoved && !jointMoved) {
        return {
            status: 'no_motion', fix, gearEstimate: null,
            lines: ['Nothing moved: check the motor power supply, the driver EN pin and the motor wires (or raise the test move).'],
        };
    }
    if (!info.hasMenc && info.hasJenc && !jointMoved) {
        return {
            status: 'no_motion', fix, gearEstimate: null,
            lines: ['The joint encoder did not see a move: check the motor power, the driver and the encoder wiring.'],
        };
    }
    if (!info.hasMenc && !info.hasJenc) {
        return {
            status: 'ok', fix, gearEstimate: null,
            lines: ['No encoder to compare with (open-loop stepper): check the direction by eye in the next part.'],
        };
    }

    let mEff = m;
    let jEff = j;
    if (info.hasMenc) {
        if (m > 0) {
            lines.push('Motor and motor encoder agree: the motor encoder counts up when the motor turns forward.');
        } else {
            const jointAgrees = jointMoved && Math.sign(j) === info.dir;   // joint encoder followed the command
            if (jointAgrees) {
                fix.mrev = !info.mrev;
                lines.push('The motor encoder counts backwards (the joint encoder agrees with the command): reverse the motor encoder.');
                mEff = -m;
            } else if (!info.hasJenc) {
                // Without a joint encoder, "motor reversed" and "encoder reversed" look the same here:
                // reverse the encoder so the loop is stable; the check by eye then sets the direction.
                fix.mrev = !info.mrev;
                lines.push('Motor and motor encoder disagree: reverse the motor encoder (the check by eye below confirms the direction).');
                mEff = -m;
            } else {
                fix.rev = !info.rev;
                lines.push('The motor turned the wrong way for the command (its encoder counted down): reverse the motor.');
                mEff = -m;
                jEff = j === null ? null : -j;
            }
        }
    }
    if (info.hasJenc) {
        if (!jointMoved) {
            lines.push('The joint encoder did not see the move: it is not reading, or the backlash is larger than the test move.');
            return { status: Object.keys(fix).length ? 'fix' : 'no_joint_motion', fix, lines, gearEstimate: null };
        }
        // expected sign of the joint encoder: same as the motor side at the joint
        const expected = info.hasMenc ? Math.sign(mEff) * info.dir : info.dir;
        if (Math.sign(jEff) !== expected) {
            fix.erev = !info.erev;
            lines.push(info.hasMenc
                ? 'The joint encoder counts the other way from the motor side: reverse the joint encoder.'
                : 'The joint encoder counts the other way from the command: reverse the joint encoder.');
        } else {
            lines.push('The joint encoder agrees with the motor side.');
        }
    }
    const gearEstimate = info.hasMenc && info.hasJenc && motorMoved && jointMoved ? Math.abs(m / j) : null;
    return { status: Object.keys(fix).length ? 'fix' : 'ok', fix, lines, gearEstimate };
}

/**
 * ODrive (or any closed-loop motor): a small commanded move; dm = motor-side change at the joint,
 * dj = joint-encoder change. The ODrive keeps its own motor/encoder direction consistent.
 */
export function analyzeClosedLoopMove({ dm, dj }, info) {
    const lines = [];
    const fix = {};
    if (!finite(dm) || Math.abs(dm) < 0.5 * DEG) {
        return { status: 'no_motion', fix, lines: ['The motor did not follow the move: is the ODrive calibrated and in closed loop (check its errors)?'] };
    }
    lines.push('The ODrive moved where it was told.');
    if (!info.hasJenc) return { status: 'ok', fix, lines };
    if (!finite(dj) || Math.abs(dj) < JOINT_MOVE_MIN) {
        lines.push('The joint encoder did not see the move: check its wiring and mounting.');
        return { status: 'no_joint_motion', fix, lines };
    }
    if (Math.sign(dj) !== Math.sign(dm)) {
        fix.erev = !info.erev;
        lines.push('The joint encoder counts the other way from the motor side: reverse the joint encoder.');
        return { status: 'fix', fix, lines };
    }
    lines.push('The joint encoder agrees with the motor side.');
    return { status: 'ok', fix, lines, gearEstimate: Math.abs(dm / dj) * info.gear };
}

// The joint moved the wrong way for the robot model: flip the joint direction. The joint encoder
// is read in joint coordinates, so it flips too, to stay consistent with the motor side.
export function visualFix(info) {
    const fix = { dir: -info.dir };
    if (info.hasJenc) fix.erev = !info.erev;
    return fix;
}

// Gear ratio from a protractor measurement: commanded joint move vs the angle really measured
export function gearFromMeasurement(gear, commandedDeg, measuredDeg) {
    if (!(finite(gear) && finite(commandedDeg) && finite(measuredDeg)) || measuredDeg === 0) return null;
    return gear * Math.abs(commandedDeg / measuredDeg);
}

export function limitsFrom(lowPos, highPos, marginDeg) {
    if (!finite(lowPos) || !finite(highPos)) return null;
    const lo = Math.min(lowPos, highPos) + marginDeg * DEG;
    const hi = Math.max(lowPos, highPos) - marginDeg * DEG;
    return lo < hi ? { min: lo, max: hi } : null;
}

// ------------------------------------------------------------------ first tuning
// One step of a careful automatic tuning: scale the main gain from the step-response metrics.
// kind 'pid' -> kp (and ki for a steady-state error), kind 'odrive' -> pos_gain.
export const TUNE_MAX_ITERATIONS = 6;

export function autoTuneStep(kind, gains, metrics, amplitude) {
    const key = kind === 'odrive' ? 'pos_gain' : 'kp';
    const current = finite(gains?.[key]) ? gains[key] : (kind === 'odrive' ? 20 : 1);
    const next = { ...gains };
    const overshoot = metrics?.overshoot_pct;
    const rise = metrics?.rise_time;
    const settled = !!metrics?.settled;
    const sse = metrics?.steady_state_error;
    const scale = factor => {
        next[key] = Number((current * factor).toPrecision(4));
    };
    if (!finite(rise)) {
        scale(1.6);
        return { done: false, gains: next, reason: `never reached 90 %: ${key} x1.6` };
    }
    // PI loop: overshoot comes mostly from the integral (wind-up); lowering kp would only remove damping
    const integral = kind === 'pid' && gains?.ki > 0;
    if (integral && finite(overshoot) && overshoot > 8) {
        next.ki = Number((gains.ki * 0.6).toPrecision(3));
        if (overshoot > 25) scale(0.85);
        return { done: false, gains: next, reason: `overshoot ${overshoot.toFixed(0)} % with an integral: ki x0.6${overshoot > 25 ? `, ${key} x0.85` : ''}` };
    }
    if (finite(overshoot) && overshoot > 15) {
        scale(0.65);
        return { done: false, gains: next, reason: `overshoot ${overshoot.toFixed(0)} %: ${key} x0.65` };
    }
    if (finite(overshoot) && overshoot > 8) {
        scale(0.85);
        return { done: false, gains: next, reason: `overshoot ${overshoot.toFixed(0)} %: ${key} x0.85` };
    }
    if (!settled) {
        if (integral && finite(overshoot) && overshoot > 2) {
            next.ki = Number((gains.ki * 0.7).toPrecision(3));
            return { done: false, gains: next, reason: `not settled (slow integral): ki x0.7` };
        }
        scale(0.75);
        return { done: false, gains: next, reason: `not settled: ${key} x0.75` };
    }
    if (kind === 'pid' && finite(sse) && Math.abs(sse) > 0.03 * Math.abs(amplitude) && !(gains?.ki > 0)) {
        next.ki = Number((current * 0.5).toPrecision(3));
        return { done: false, gains: next, reason: `steady-state error ${(Math.abs(sse / amplitude) * 100).toFixed(1)} %: add ki = ${next.ki}` };
    }
    if (finite(overshoot) && overshoot < 2 && rise > 0.25) {
        scale(1.4);
        return { done: false, gains: next, reason: `clean but slow (rise ${(rise * 1000).toFixed(0)} ms): ${key} x1.4` };
    }
    return { done: true, gains: { ...gains }, reason: 'good response: keeping these gains' };
}

// ------------------------------------------------------------------ results
// Calibration values -> lines for a sketch that declares its hardware in code
export function calibrationSnippet(name, info, values, gains = null) {
    const id = String(name).replace(/[^A-Za-z0-9_]/g, '_');
    const v = { ...info, ...values };
    const lines = [`// "${name}" - calibration from DC_LAB Studio`];
    const joint = [`robot.addJoint("${name}", ${id}_motor${v.hasJenc ? `, ${id}_encoder` : ''})`, `.gearRatio(${Number(v.gear.toPrecision(6))})`];
    if (v.dir < 0) joint.push('.reversed()');
    if (finite(v.min) && finite(v.max) && v.min < v.max) {
        joint.push(`.limitsDegrees(${(v.min / DEG).toFixed(1)}, ${(v.max / DEG).toFixed(1)})`);
    }
    // the motor-side offset only matters when nothing sets the zero at startup
    if (finite(v.offset) && v.offset !== 0 && !v.absoluteJenc && !finite(v.home)) joint.push(`.offset(${v.offset.toFixed(5)})`);
    if (finite(v.home)) joint.push(`.homeDegrees(${(v.home / DEG).toFixed(1)})`);
    lines.push(`${joint.join('\n    ')};`);
    if (v.local && v.rev) lines.push(`${id}_motor.reversed();`);
    if (v.local && v.mrev) lines.push(`${id}_motor_enc.reversed();`);
    if (v.hasJenc && v.erev) lines.push(`${id}_encoder.reversed();`);
    if (v.hasJenc && finite(v.ezero) && v.ezero !== 0) lines.push(`${id}_encoder.setZeroOffset(${v.ezero.toFixed(5)});`);
    if (gains && v.local) {
        lines.push(`${id}_motor.pid(${gains.kp}, ${gains.ki}, ${gains.kd}).feedForward(${gains.kff});`);
    }
    if (gains && v.driver === 'odrive') {
        lines.push(`// odrivetool: odrv0.axis0.controller.config.pos_gain = ${gains.pos_gain}`);
    }
    return lines.join('\n');
}

// Score of a step response for picking the best tuning run (lower is better)
export function responseScore(metrics) {
    const rise = finite(metrics?.rise_time) ? metrics.rise_time : 10;
    const overshoot = finite(metrics?.overshoot_pct) ? metrics.overshoot_pct : 100;
    return (metrics?.settled ? 0 : 100) + overshoot + rise * 20;
}

// Values the wizard will save, compared with what the board started with
export function calibrationChanges(before, after) {
    const keys = ['gear', 'dir', 'rev', 'mrev', 'erev', 'offset', 'ezero', 'home', 'min', 'max'];
    const value = (info, k) => ((k === 'min' || k === 'max') && !info?.hasLimits ? null : info?.[k] ?? null);
    return keys.filter(k => {
        const a = value(before, k);
        const b = value(after, k);
        if (typeof a === 'number' && typeof b === 'number') return Math.abs(a - b) > 1e-6;
        return a !== b;
    });
}
