// Inverse kinematics for any joint chain (root -> tip link): damped least squares (DLS)
// on the geometric Jacobian, with joint limits and an adaptive damping factor.
//
//   const r = solveIK(description, hierarchy, startPose, { position: [x, y, z], rotation: R3x3 | null },
//                     { tip: 'tool0', orientation: false });
//   r.pose, r.converged, r.positionError (m), r.orientationError (rad), r.iterations
//
//   dq = J^T (J J^T + lambda^2 I)^-1 e      e = [target position - tool position ; w * orientation error]

import { position, rotateVector, cross, sub, norm, rotationError, solveLinear, scale } from '../math.js';
import { linkTransforms, jointFrames } from './fk.js';
import { clampJoint } from './limits.js';
import { isMovable } from '../model/description.js';

const DEFAULTS = {
    maxIterations: 200,
    tolerance: 1e-4,            // 0.1 mm
    angleTolerance: 1e-3,       // 0.06 deg
    orientationWeight: 0.25,    // metres of error per radian of orientation error
    lambda: 0.02,
    maxStepRad: 0.25,
    maxStepM: 0.03,
};

const rotation3 = T => [[T[0][0], T[0][1], T[0][2]], [T[1][0], T[1][1], T[1][2]], [T[2][0], T[2][1], T[2][2]]];

function residual(description, hierarchy, pose, tip, target, opts) {
    const frames = linkTransforms(description, hierarchy, pose);
    const tipT = frames.get(tip);
    const ep = sub(target.position, position(tipT));
    const eo = opts.orientation && target.rotation ? rotationError(target.rotation, rotation3(tipT)) : [0, 0, 0];
    return { frames, tipT, ep, eo, posErr: norm(ep), oriErr: norm(eo) };
}

// Public solver: tries the start pose first; when that fails (singular start such as a fully
// stretched arm, or a local minimum) it retries from seed poses and keeps the solution closest
// to the start. Chains with fewer than 6 axes cannot hold any orientation: there the orientation
// is a soft wish (low weight) and the position is polished exactly afterwards.
export function solveIK(description, hierarchy, startPose, target, options = {}) {
    const opts = { restarts: 8, ...options };
    const tip = opts.tip || hierarchy.tip;
    const joints = hierarchy.chain(tip).filter(isMovable);
    const wantsOrientation = !!(opts.orientation && target.rotation);
    const soft = wantsOrientation && joints.length < 6;

    const attempt = seed => {
        if (!soft) return solveCore(description, hierarchy, seed, target, opts);
        const first = solveCore(description, hierarchy, seed, target, { ...opts, orientationWeight: 0.03, requirePosition: true });
        const polished = solveCore(description, hierarchy, first.pose, target, { ...opts, orientation: false });
        const frames = linkTransforms(description, hierarchy, polished.pose);
        const R = rotation3(frames.get(tip));
        return { ...polished, orientationError: norm(rotationError(target.rotation, R)), softOrientation: true };
    };

    let best = attempt(startPose);
    if (best.converged || !opts.restarts) return best;
    const distance = pose => joints.reduce((s, j) => s + Math.abs((pose[j.name] ?? 0) - (startPose[j.name] ?? 0)), 0);
    let seedState = 12345;
    const random = () => {
        seedState = (seedState * 16807) % 2147483647;
        return seedState / 2147483647;
    };
    const solutions = [];
    for (let k = 0; k < opts.restarts; k++) {
        const seed = { ...startPose };
        for (const j of joints) {
            const lo = j.limit && j.limit.lower < j.limit.upper ? j.limit.lower : -Math.PI;
            const hi = j.limit && j.limit.lower < j.limit.upper ? j.limit.upper : Math.PI;
            // first seeds: small nudges off the start (leaves a singularity), then spread over the range
            seed[j.name] = k < 2
                ? clampJoint(j, (startPose[j.name] ?? 0) + (k === 0 ? 0.25 : -0.25) * (random() + 0.5))
                : lo + (hi - lo) * random();
        }
        const r = attempt(seed);
        if (r.converged) solutions.push(r);
        else if (r.positionError < best.positionError) best = r;
        if (solutions.length >= 3) break;
    }
    if (solutions.length) {
        solutions.sort((a, b) => distance(a.pose) - distance(b.pose));
        return { ...solutions[0], restarted: true };
    }
    return best;
}

function solveCore(description, hierarchy, startPose, target, options = {}) {
    const opts = { ...DEFAULTS, ...options };
    const tip = opts.tip || hierarchy.tip;
    const joints = hierarchy.chain(tip).filter(isMovable);
    let pose = { ...startPose };
    joints.forEach(j => {
        pose[j.name] = clampJoint(j, pose[j.name] ?? 0);
    });
    if (!joints.length) {
        const r = residual(description, hierarchy, pose, tip, target, opts);
        return { pose, converged: r.posErr < opts.tolerance, iterations: 0, positionError: r.posErr, orientationError: r.oriErr, joints: [] };
    }
    const w = opts.orientationWeight;
    const rows = opts.orientation && target.rotation ? 6 : 3;
    let lambda = opts.lambda;
    let current = residual(description, hierarchy, pose, tip, target, opts);
    let iterations = 0;

    for (; iterations < opts.maxIterations; iterations++) {
        if (current.posErr < opts.tolerance && (opts.requirePosition || current.oriErr < opts.angleTolerance)) break;
        const jf = jointFrames(description, hierarchy, pose, current.frames);
        const pTip = position(current.tipT);
        // Jacobian columns
        const J = Array.from({ length: rows }, () => new Array(joints.length).fill(0));
        joints.forEach((joint, c) => {
            const F = jf.get(joint.name);
            const axis = rotateVector(F, joint.axis || [0, 0, 1]);
            const axisN = scale(axis, 1 / (norm(axis) || 1));
            let lin;
            let ang;
            if (joint.type === 'prismatic') {
                lin = axisN;
                ang = [0, 0, 0];
            } else {
                lin = cross(axisN, sub(pTip, position(F)));
                ang = axisN;
            }
            for (let r = 0; r < 3; r++) J[r][c] = lin[r];
            if (rows === 6) for (let r = 0; r < 3; r++) J[3 + r][c] = w * ang[r];
        });
        const e = rows === 6 ? [...current.ep, ...current.eo.map(v => v * w)] : current.ep;
        // (J J^T + lambda^2 I) y = e ;  dq = J^T y
        const A = Array.from({ length: rows }, (_, r) => Array.from({ length: rows }, (_, c) => {
            let s = 0;
            for (let k = 0; k < joints.length; k++) s += J[r][k] * J[c][k];
            return s + (r === c ? lambda * lambda : 0);
        }));
        const y = solveLinear(A, e);
        if (!y) {
            lambda *= 2;
            continue;
        }
        let dq = joints.map((_, k) => J.reduce((s, row, r) => s + row[k] * y[r], 0));
        // limit the step size
        const worst = Math.max(...dq.map((v, k) => Math.abs(v) / (joints[k].type === 'prismatic' ? opts.maxStepM : opts.maxStepRad)));
        if (worst > 1) dq = dq.map(v => v / worst);
        const trial = { ...pose };
        joints.forEach((joint, k) => {
            trial[joint.name] = clampJoint(joint, (pose[joint.name] ?? 0) + dq[k]);
        });
        const next = residual(description, hierarchy, trial, tip, target, opts);
        const before = current.posErr + w * current.oriErr;
        const after = next.posErr + w * next.oriErr;
        if (after < before) {
            pose = trial;
            current = next;
            lambda = Math.max(opts.lambda * 0.1, lambda * 0.6);
        } else {
            lambda *= 2.5;
            if (lambda > 10) break;          // stuck (target out of reach or blocked by a limit)
        }
    }
    const converged = current.posErr < opts.tolerance && (rows === 3 || opts.requirePosition || current.oriErr < opts.angleTolerance);
    return {
        pose,
        converged,
        iterations,
        positionError: current.posErr,
        orientationError: current.oriErr,
        joints: joints.map(j => j.name),
    };
}
