// Motion trajectories.
//
//   planJointMove(joints, from, to, {profile: 'trapezoid' | 'quintic', speed})
//       every joint moves along the same normalised profile, so they start and stop together
//       (a straight line in joint space). The duration is set by the slowest joint's limits.
//   planLinearMove(description, hierarchy, from, targetPose4x4, {speed, keepOrientation})
//       the tool moves along a straight line (IK every few millimetres).
//   buildProgram(description, hierarchy, waypoints, options)
//       a sequence of joint / linear moves between waypoints -> one timeline.
//   Each plan: {duration, sample(t) -> pose, ok, error}

import { motionLimits, isMovable } from '../model/description.js';
import { solveIK } from './ik.js';
import { toolTransform } from './fk.js';
import { position, sub, norm, lerp, slerpRotation } from '../math.js';

const ACCEL_FRACTION = 0.25;    // trapezoid: 25 % accelerate, 50 % cruise, 25 % brake

// Normalised position s(tau), tau in [0, 1]
export function profile(kind, tau) {
    const t = Math.min(1, Math.max(0, tau));
    if (kind === 'quintic') return t * t * t * (10 - 15 * t + 6 * t * t);
    const f = ACCEL_FRACTION;
    const v = 1 / (1 - f);                       // peak normalised speed
    if (t < f) return (v / (2 * f)) * t * t;
    if (t > 1 - f) return 1 - (v / (2 * f)) * (1 - t) * (1 - t);
    return v * (t - f / 2);
}

// Shortest duration for distance D with these limits on the normalised profile
export function minimumDuration(kind, distance, vmax, amax) {
    if (distance <= 0) return 0;
    if (kind === 'quintic') return Math.max(1.875 * distance / vmax, Math.sqrt(5.7735 * distance / amax));
    const f = ACCEL_FRACTION;
    return Math.max(distance / (vmax * (1 - f)), Math.sqrt(distance / (f * (1 - f) * amax)));
}

export function planJointMove(joints, from, to, { profile: kind = 'trapezoid', speed = 1 } = {}) {
    const movable = joints.filter(isMovable);
    let duration = 0;
    for (const joint of movable) {
        const distance = Math.abs((to[joint.name] ?? 0) - (from[joint.name] ?? 0));
        const { velocity, acceleration } = motionLimits(joint);
        duration = Math.max(duration, minimumDuration(kind, distance, velocity * speed, acceleration * speed * speed));
    }
    const sample = t => {
        const s = duration > 0 ? profile(kind, t / duration) : 1;
        const pose = { ...from };
        for (const joint of movable) {
            const a = from[joint.name] ?? 0;
            const b = to[joint.name] ?? 0;
            pose[joint.name] = a + (b - a) * s;
        }
        return pose;
    };
    return { type: 'joint', duration, sample, ok: true, end: { ...from, ...to } };
}

const rotation3 = T => [[T[0][0], T[0][1], T[0][2]], [T[1][0], T[1][1], T[1][2]], [T[2][0], T[2][1], T[2][2]]];

export function planLinearMove(description, hierarchy, from, target, {
    speed = 0.1,                 // m/s along the path
    acceleration = 0.4,          // m/s^2
    keepOrientation = true,
    stepLength = 0.004,          // IK every 4 mm
    tip = hierarchy.tip,
} = {}) {
    const startT = toolTransform(description, hierarchy, from, tip);
    const p0 = position(startT);
    const p1 = target.position;
    const R0 = rotation3(startT);
    const R1 = target.rotation || R0;
    const length = norm(sub(p1, p0));
    const steps = Math.max(2, Math.ceil(length / stepLength));
    const poses = [{ ...from }];
    const joints = hierarchy.chain(tip).filter(isMovable);
    let error = null;
    for (let k = 1; k <= steps; k++) {
        const s = k / steps;
        const goal = { position: lerp(p0, p1, s), rotation: keepOrientation ? slerpRotation(R0, R1, s) : null };
        // no restarts here: every step must stay close to the previous one (continuity)
        const r = solveIK(description, hierarchy, poses[k - 1], goal, { tip, orientation: keepOrientation, maxIterations: 80, restarts: 0 });
        if (!r.converged) {
            error = `the straight line leaves the reachable space at ${(s * 100).toFixed(0)} % (${(r.positionError * 1000).toFixed(1)} mm off)`;
            break;
        }
        // a big joint jump means the arm flipped (singularity / other solution)
        const jump = Math.max(...joints.map(j => Math.abs((r.pose[j.name] ?? 0) - (poses[k - 1][j.name] ?? 0))));
        if (jump > 0.35) {
            error = `the arm would flip near ${(s * 100).toFixed(0)} % of the line (singularity)`;
            break;
        }
        poses.push(r.pose);
    }
    const duration = minimumDuration('trapezoid', length, speed, acceleration) || 0.001;
    const sample = t => {
        const s = profile('trapezoid', t / duration) * (poses.length - 1);
        const k = Math.min(poses.length - 2, Math.floor(s));
        if (poses.length < 2) return { ...poses[0] };
        const frac = s - k;
        const a = poses[k];
        const b = poses[k + 1];
        const pose = { ...a };
        for (const j of joints) pose[j.name] = (a[j.name] ?? 0) + ((b[j.name] ?? 0) - (a[j.name] ?? 0)) * frac;
        return pose;
    };
    return { type: 'linear', duration, sample, ok: !error, error, end: poses[poses.length - 1], length };
}

// waypoints: [{pose, move: 'joint' | 'linear', speed (0..1), dwell (s)}]
export function buildProgram(description, hierarchy, waypoints, { profile: kind = 'trapezoid', linearSpeed = 0.1 } = {}) {
    const segments = [];
    let time = 0;
    const errors = [];
    for (let i = 1; i < waypoints.length; i++) {
        const a = segments.length ? segments[segments.length - 1].plan.end : waypoints[0].pose;
        const wp = waypoints[i];
        let plan;
        if (wp.move === 'linear') {
            const T = toolTransform(description, hierarchy, wp.pose);
            plan = planLinearMove(description, hierarchy, a, { position: position(T), rotation: rotation3(T) }, { speed: linearSpeed * (wp.speed || 1) });
            if (!plan.ok) {
                errors.push(`move ${i}: ${plan.error} - using a joint move instead`);
                plan = planJointMove(description.joints, a, wp.pose, { profile: kind, speed: wp.speed || 1 });
            }
        } else {
            plan = planJointMove(description.joints, a, wp.pose, { profile: kind, speed: wp.speed || 1 });
        }
        segments.push({ start: time, plan, index: i });
        time += plan.duration;
        if (wp.dwell > 0) {
            const hold = plan.end;
            segments.push({ start: time, plan: { type: 'dwell', duration: wp.dwell, sample: () => ({ ...hold }), end: hold }, index: i });
            time += wp.dwell;
        }
    }
    const sample = t => {
        if (!segments.length) return { pose: { ...(waypoints[0]?.pose || {}) }, segment: 0 };
        const clamped = Math.min(Math.max(0, t), time);
        let seg = segments[segments.length - 1];
        for (const s of segments) {
            if (clamped <= s.start + s.plan.duration) {
                seg = s;
                break;
            }
        }
        return { pose: seg.plan.sample(clamped - seg.start), segment: seg.index };
    };
    return { duration: time, segments, sample, errors };
}
