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
// Joint variables q: radians for R / C joints, millimetres for P joints (F joints have none).
//
// Joint types (v7.3):
//   R  revolute    rotates about z(i-1) within [min, max]
//   C  continuous  rotates about z(i-1) without limits (wheels, spindles, endless rolls)
//   P  prismatic   slides along z(i-1) within [min, max] mm
//   F  fixed       a rigid bracket / offset: same four parameters, no motion
// End effector (model.tool): {type, length (mm, flange -> TCP along the tool axis), open (0..1)}
// Base (model.base): {type, mount: floor | wall | ceiling, height (mm)}: where frame {0} sits

export const DEG = Math.PI / 180;
export const MAX_JOINTS = 8;          // moving joints (the DCLabRobot library limit)
export const MAX_ELEMENTS = 12;       // moving + fixed

export const JOINT_TYPES = {
    R: { label: 'Revolute', moves: true, unit: 'deg' },
    C: { label: 'Continuous', moves: true, unit: 'deg', unlimited: true },
    P: { label: 'Prismatic', moves: true, unit: 'mm' },
    F: { label: 'Fixed', moves: false, unit: '' },
};

export const isMoving = joint => joint.type !== 'F';
export const isRotary = joint => joint.type === 'R' || joint.type === 'C';

// End effectors: default TCP length (mm, from the flange) and gripper finger stroke (mm, total)
export const TOOL_TYPES = {
    flange: { label: 'Flange only', length: 0, fingers: 0 },
    gripper2: { label: 'Parallel gripper', length: 120, fingers: 2, stroke: 50 },
    gripper3: { label: '3-finger gripper', length: 130, fingers: 3, stroke: 40 },
    vacuum: { label: 'Vacuum cup', length: 95, fingers: 0 },
    magnet: { label: 'Electromagnet', length: 55, fingers: 0 },
    torch: { label: 'Welding torch', length: 190, fingers: 0 },
    spindle: { label: 'Spindle / drill', length: 170, fingers: 0 },
    pen: { label: 'Pen / marker', length: 120, fingers: 0 },
    camera: { label: 'Camera', length: 70, fingers: 0 },
};

export const BASE_TYPES = {
    pedestal: { label: 'Pedestal' },
    plate: { label: 'Floor plate' },
    riser: { label: 'Riser column' },
    none: { label: 'None' },
};
export const MOUNTS = {
    floor: { label: 'Floor', height: 0 },
    wall: { label: 'Wall', height: 600 },
    ceiling: { label: 'Ceiling', height: 900 },
};

export function toolOf(model) {
    const tool = model.tool || { type: 'flange' };
    const spec = TOOL_TYPES[tool.type] || TOOL_TYPES.flange;
    return {
        type: TOOL_TYPES[tool.type] ? tool.type : 'flange',
        length: Number.isFinite(tool.length) ? Math.max(0, tool.length) : spec.length,
        open: Number.isFinite(tool.open) ? Math.min(1, Math.max(0, tool.open)) : 0.5,
        spec,
    };
}

export function baseOf(model) {
    const base = model.base || {};
    const mount = MOUNTS[base.mount] ? base.mount : 'floor';
    const type = BASE_TYPES[base.type] ? base.type : 'pedestal';
    const height = Number.isFinite(base.height) ? Math.max(0, base.height) : (type === 'riser' && mount === 'floor' ? 300 : MOUNTS[mount].height);
    return { type, mount, height };
}

// Frame {0} in the world: floor (z up, raised by a riser), wall (z along +x), ceiling (z down)
export function baseTransform(model) {
    const { mount, height } = baseOf(model);
    if (mount === 'wall') return [[0, 0, 1, 0], [0, 1, 0, 0], [-1, 0, 0, height], [0, 0, 0, 1]];
    if (mount === 'ceiling') return [[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, height], [0, 0, 0, 1]];
    return [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, height], [0, 0, 0, 1]];
}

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
    if (joint.type === 'F') {
        return { theta: joint.theta * DEG, d: joint.d, a: joint.a, alpha: joint.alpha * DEG };
    }
    return { theta: joint.theta * DEG + q, d: joint.d, a: joint.a, alpha: joint.alpha * DEG };
}

// Joint limits in the joint's own unit: rad for R / C, mm for P (continuous: one turn each way)
export function jointRange(joint) {
    if (joint.type === 'F') return [0, 0];
    if (joint.type === 'C') return [-2 * Math.PI, 2 * Math.PI];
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
// tool / position = the flange (frame {n}); tcp / tcpPosition = the end effector's tool point
export function forwardKinematics(model, q = []) {
    const frames = [model.base ? baseTransform(model) : identity()];
    const knees = [];
    model.joints.forEach((joint, i) => {
        const prev = frames[i];
        const p = jointParams(joint, q[i] ?? 0);
        knees.push(add(column(prev, 3), column(prev, 2), p.d));
        frames.push(multiply(prev, dhMatrix(p.theta, p.d, p.a, p.alpha)));
    });
    const tool = frames[frames.length - 1];
    const tcp = multiply(tool, dhMatrix(0, toolOf(model).length, 0, 0));
    return { frames, knees, tool, position: column(tool, 3), tcp, tcpPosition: column(tcp, 3) };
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
            tool: { type: 'gripper2', length: 120, open: 0.5 },
            base: { type: 'pedestal', mount: 'floor', height: 0 },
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
            tool: { type: 'vacuum', length: 40, open: 0.5 },   // lowest TCP = floor level
            base: { type: 'pedestal', mount: 'floor', height: 0 },
        }),
    },
    custom: {
        label: 'Custom',
        build: () => ({
            kind: 'custom',
            name: 'Custom robot',
            joints: [
                J('Joint 1', 'R', 0, 200, 200, 0, -180, 180),
                J('Joint 2', 'R', 0, 0, 150, 0, -150, 150),
                J('Joint 3', 'R', 0, 0, 80, 180, -150, 150),   // alpha 180: the tool points down
            ],
            lengths: [],
            tool: { type: 'gripper2', length: 110, open: 0.5 },
            base: { type: 'pedestal', mount: 'floor', height: 0 },
        }),
    },
    cartesian: {
        label: 'Cartesian',
        build: () => ({
            kind: 'cartesian',
            name: 'Cartesian gantry',
            joints: [
                J('Lift Z', 'P', 0, 250, 0, -90, 0, 300),
                J('Travel Y', 'P', 90, 150, 0, 90, 0, 400),
                J('Travel X', 'P', 90, 150, 0, 90, 0, 400),
                J('Tool Roll', 'R', 0, 40, 0, 0, -180, 180),
            ],
            lengths: [],
            tool: { type: 'gripper2', length: 110, open: 0.5 },
            base: { type: 'plate', mount: 'floor', height: 0 },
        }),
    },
    cylindrical: {
        label: 'Cylindrical',
        build: () => ({
            kind: 'cylindrical',
            name: 'Cylindrical robot',
            joints: [
                J('Base Yaw', 'R', 0, 150, 0, 0, -170, 170),
                J('Lift', 'P', 90, 120, 0, 90, 0, 300),
                J('Reach', 'P', 0, 150, 0, 90, 0, 300),
                J('Wrist Roll', 'C', 0, 40, 0, 0, -180, 180),
            ],
            lengths: [],
            tool: { type: 'gripper2', length: 110, open: 0.5 },
            base: { type: 'pedestal', mount: 'floor', height: 0 },
        }),
    },
    polar: {
        label: 'Polar',
        build: () => ({
            kind: 'polar',
            name: 'Polar (spherical) robot',
            joints: [
                J('Base Yaw', 'R', 0, 250, 0, 90, -170, 170),
                J('Pitch', 'R', 90, 0, 0, 90, -45, 80),
                J('Extend', 'P', 0, 180, 0, 0, 0, 300),
            ],
            lengths: [],
            tool: { type: 'spindle', length: 150, open: 0.5 },
            base: { type: 'pedestal', mount: 'floor', height: 0 },
        }),
    },
    desktop: {
        label: 'Desktop 3-axis',
        build: () => ({
            kind: 'desktop',
            name: 'Desktop 3-axis arm',
            joints: [
                J('Base', 'R', 0, 100, 0, 90, -150, 150),
                J('Shoulder', 'R', 90, 0, 150, 0, -20, 120),
                J('Elbow', 'R', -90, 0, 160, 0, -120, 60),
                J('Tool mount', 'F', 0, 0, 30, 90, 0, 0),     // fixed pen holder: tool axis down
            ],
            lengths: [],
            tool: { type: 'pen', length: 90, open: 0.5 },
            base: { type: 'plate', mount: 'floor', height: 0 },
        }),
    },
    pantilt: {
        label: 'Pan-tilt camera',
        build: () => ({
            kind: 'pantilt',
            name: 'Pan-tilt camera head',
            joints: [
                J('Pan', 'C', 0, 120, 0, 90, -180, 180),
                J('Tilt', 'R', 90, 0, 0, 90, -60, 60),
            ],
            lengths: [],
            tool: { type: 'camera', length: 60, open: 0.5 },
            base: { type: 'plate', mount: 'floor', height: 0 },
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
    const moving = model.joints.filter(isMoving).length;
    if (moving > MAX_JOINTS) errors.push(`At most ${MAX_JOINTS} moving joints (the DCLabRobot library limit).`);
    if (model.joints.length > MAX_ELEMENTS) errors.push(`At most ${MAX_ELEMENTS} joints including fixed ones.`);
    if (!moving) errors.push('Add at least one moving joint (R, C or P).');
    const names = new Set();
    model.joints.forEach((j, i) => {
        const label = `J${i + 1}`;
        if (!j.name || j.name.length > 15) errors.push(`${label}: name must be 1-15 characters.`);
        else if (names.has(j.name)) errors.push(`${label}: name "${j.name}" is used twice.`);
        names.add(j.name);
        for (const key of ['theta', 'd', 'a', 'alpha', 'min', 'max']) {
            if (typeof j[key] !== 'number' || !Number.isFinite(j[key])) errors.push(`${label}: ${key} must be a number.`);
        }
        if ((j.type === 'R' || j.type === 'P') && j.min >= j.max) errors.push(`${label}: min must be smaller than max.`);
        if (!JOINT_TYPES[j.type]) errors.push(`${label}: unknown joint type "${j.type}".`);
        if (j.type === 'P' && !(j.lead > 0)) errors.push(`${label}: lead must be > 0 mm per turn.`);
    });
    return errors;
}
