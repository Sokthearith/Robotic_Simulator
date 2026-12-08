// Simplified robot models described with standard Denavit-Hartenberg parameters.
//
// Joint i moves about (revolute, R) or along (prismatic, P) the axis z(i-1).
// Each joint carries four parameters, lengths in mm and angles in degrees:
//   theta  angle from x(i-1) to x(i) about z(i-1)   (R: offset + joint variable)
//   d      distance along z(i-1) to the common normal (P: offset + joint variable)
//   a      length of the common normal, along x(i)
//   alpha  angle from z(i-1) to z(i) about x(i)
//   A_i = RotZ(theta) * TransZ(d) * TransX(a) * RotX(alpha),   T_0^n = A_1 * A_2 * ... * A_n
//
// Joint variables q: radians for R joints, millimetres for P joints.

export const DEG = Math.PI / 180;
export const MAX_JOINTS = 8;

// ------------------------------------------------------------------ matrices

export function identity() {
    return [
        [1, 0, 0, 0],
        [0, 1, 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1],
    ];
}

export function multiply(A, B) {
    const C = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
    for (let r = 0; r < 4; r++) {
        for (let c = 0; c < 4; c++) {
            C[r][c] = A[r][0] * B[0][c] + A[r][1] * B[1][c] + A[r][2] * B[2][c] + A[r][3] * B[3][c];
        }
    }
    return C;
}

export function dhMatrix(theta, d, a, alpha) {
    const ct = Math.cos(theta);
    const st = Math.sin(theta);
    const ca = Math.cos(alpha);
    const sa = Math.sin(alpha);
    return [
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0, sa, ca, d],
        [0, 0, 0, 1],
    ];
}

export const column = (T, c) => [T[0][c], T[1][c], T[2][c]];
const add = (p, v, s = 1) => [p[0] + v[0] * s, p[1] + v[1] * s, p[2] + v[2] * s];

// ------------------------------------------------------------------ joints

export function jointParams(joint, q = 0) {
    if (joint.type === 'P') {
        return { theta: joint.theta * DEG, d: joint.d + q, a: joint.a, alpha: joint.alpha * DEG };
    }
    return { theta: joint.theta * DEG + q, d: joint.d, a: joint.a, alpha: joint.alpha * DEG };
}

// Joint limits in the joint's own unit: rad for R, mm for P
export function jointRange(joint) {
    const scale = joint.type === 'P' ? 1 : DEG;
    return [joint.min * scale, joint.max * scale];
}

export function clampToRange(joint, q) {
    const [lo, hi] = jointRange(joint);
    return Math.min(hi, Math.max(lo, q));
}

// Value from the board (rad at the joint, see DCLabRobot Joint) -> model variable.
// Prismatic joints: one joint turn = one lead-screw turn = `lead` mm.
export function hardwareToModel(joint, value) {
    if (typeof value !== 'number' || !Number.isFinite(value)) return null;
    return joint.type === 'P' ? (value / (2 * Math.PI)) * (joint.lead || 8) : value;
}

// ------------------------------------------------------------------ forward kinematics

// Returns frames T_0..T_n (4x4), the knee points where each link bends
// (end of the d segment, start of the a segment) and the tool position.
export function forwardKinematics(model, q = []) {
    const frames = [identity()];
    const knees = [];
    model.joints.forEach((joint, i) => {
        const prev = frames[i];
        const p = jointParams(joint, q[i] ?? 0);
        knees.push(add(column(prev, 3), column(prev, 2), p.d));
        frames.push(multiply(prev, dhMatrix(p.theta, p.d, p.a, p.alpha)));
    });
    const tool = frames[frames.length - 1];
    return { frames, knees, tool, position: column(tool, 3) };
}

// Roll-pitch-yaw (Z-Y-X) of a rotation, degrees
export function rpyDegrees(T) {
    const pitch = Math.atan2(-T[2][0], Math.hypot(T[0][0], T[1][0]));
    const yaw = Math.atan2(T[1][0], T[0][0]);
    const roll = Math.atan2(T[2][1], T[2][2]);
    return [roll / DEG, pitch / DEG, yaw / DEG];
}

// ------------------------------------------------------------------ presets

function J(name, type, theta, d, a, alpha, min, max, extra = {}) {
    return { name, type, theta, d, a, alpha, min, max, lead: 8, ...extra };
}

export const PRESETS = {
    articulated6: {
        label: '6-DOF arm',
        build: () => ({
            kind: 'articulated6',
            name: '6-DOF articulated arm',
            joints: [
                J('Base Yaw', 'R', 0, 150, 0, 90, -170, 170),
                J('Shoulder Pitch', 'R', 90, 0, 250, 0, -60, 110),
                J('Elbow Pitch', 'R', 0, 0, 0, 90, -140, 30),
                J('Forearm Roll', 'R', 0, 220, 0, -90, -170, 170),
                J('Wrist Pitch', 'R', 0, 0, 0, 90, -110, 110),
                J('Tool Roll', 'R', 0, 80, 0, 0, -180, 180),
            ],
            lengths: [
                { label: 'Base height', joint: 0, param: 'd' },
                { label: 'Upper arm', joint: 1, param: 'a' },
                { label: 'Forearm', joint: 3, param: 'd' },
                { label: 'Tool / flange', joint: 5, param: 'd' },
            ],
        }),
    },
    scara: {
        label: 'SCARA',
        build: () => ({
            kind: 'scara',
            name: '4-DOF SCARA',
            joints: [
                J('Base Yaw', 'R', 0, 250, 225, 0, -135, 135),
                J('Elbow Yaw', 'R', 0, 0, 175, 180, -140, 140),
                J('Z Stroke', 'P', 0, 0, 0, 0, 0, 150, { lead: 8 }),
                J('Tool Roll', 'R', 0, 60, 0, 0, -180, 180),
            ],
            lengths: [
                { label: 'Column height', joint: 0, param: 'd' },
                { label: 'Link 1', joint: 0, param: 'a' },
                { label: 'Link 2', joint: 1, param: 'a' },
                { label: 'Tool length', joint: 3, param: 'd' },
            ],
        }),
    },
    custom: {
        label: 'Custom',
        build: () => ({
            kind: 'custom',
            name: 'Custom robot',
            joints: [
                J('Joint 1', 'R', 0, 120, 200, 0, -180, 180),
                J('Joint 2', 'R', 0, 0, 150, 0, -150, 150),
                J('Joint 3', 'R', 0, 0, 80, 0, -150, 150),
            ],
            lengths: [],
        }),
    },
};

export function newJoint(index) {
    return J(`Joint ${index + 1}`, 'R', 0, 0, 100, 0, -180, 180);
}

// Presets keep their name and length shortcuts until the joint list itself changes
export function toCustom(model) {
    if (model.kind === 'custom') return model;
    return { ...model, kind: 'custom', name: `Custom (from ${model.name})`, lengths: [] };
}

export function validateModel(model) {
    const errors = [];
    if (!model.joints.length) errors.push('Add at least one joint.');
    if (model.joints.length > MAX_JOINTS) errors.push(`At most ${MAX_JOINTS} joints (the DCLabRobot library limit).`);
    const names = new Set();
    model.joints.forEach((j, i) => {
        const label = `J${i + 1}`;
        if (!j.name || j.name.length > 15) errors.push(`${label}: name must be 1-15 characters.`);
        else if (names.has(j.name)) errors.push(`${label}: name "${j.name}" is used twice.`);
        names.add(j.name);
        for (const key of ['theta', 'd', 'a', 'alpha', 'min', 'max']) {
            if (typeof j[key] !== 'number' || !Number.isFinite(j[key])) errors.push(`${label}: ${key} must be a number.`);
        }
        if (j.min >= j.max) errors.push(`${label}: min must be smaller than max.`);
        if (j.type === 'P' && !(j.lead > 0)) errors.push(`${label}: lead must be > 0 mm per turn.`);
    });
    return errors;
}
