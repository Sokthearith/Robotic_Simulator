// Robot Builder catalogue and pure editing logic (no DOM, testable in Node).
//
//   templates      starting robots (every PRESET) with an icon and a short description
//   modules        parts you can snap into the chain: single joints and ready-made groups
//                  (spherical wrist, 2-axis wrist, universal joint, linear lift, XY gantry)
//   edits          insertModule / moveJoint / duplicateJoint / removeJoint / setJointType
//                  return a NEW model ({model, error, inserted}) and never mutate the input
//   robotStats     DOF, reach and vertical range of the tool point (deterministic sampling)

import {
    PRESETS, JOINT_TYPES, TOOL_TYPES, BASE_TYPES, MOUNTS, MAX_JOINTS, MAX_ELEMENTS,
    forwardKinematics, jointRange, isMoving, toolOf, baseOf, validateModel,
} from './kinematics.js';

export const TEMPLATE_INFO = {
    articulated6: { icon: 'bot', blurb: 'Industrial 6-axis arm with a spherical wrist and a parallel gripper.' },
    scara: { icon: 'move-horizontal', blurb: 'Fast pick & place: two horizontal arms, a Z quill and a vacuum cup.' },
    custom: { icon: 'wrench', blurb: 'Your own chain - starts as a simple 3-axis planar arm.' },
    cartesian: { icon: 'box', blurb: 'XYZ gantry built from linear rails - precise and stiff.' },
    cylindrical: { icon: 'cylinder', blurb: 'Rotating column with a lift and a radial reach axis.' },
    polar: { icon: 'orbit', blurb: 'Spherical robot: yaw, pitch and a telescopic boom.' },
    desktop: { icon: 'pen-tool', blurb: 'Small 3-axis desktop arm with a pen holder.' },
    pantilt: { icon: 'cctv', blurb: 'Endless pan + tilt head carrying a camera.' },
};

export const JOINT_CARDS = {
    R: { icon: 'rotate-cw', blurb: 'Rotates within a range' },
    C: { icon: 'refresh-cw', blurb: 'Spins endlessly (wheel, roll)' },
    P: { icon: 'move-vertical', blurb: 'Slides along its axis' },
    F: { icon: 'link-2', blurb: 'Rigid bracket / offset' },
};

export const TOOL_ICONS = {
    flange: 'circle-dot', gripper2: 'grip-horizontal', gripper3: 'asterisk', vacuum: 'circle-arrow-down',
    magnet: 'magnet', torch: 'flame', spindle: 'drill', pen: 'pen-line', camera: 'camera',
};

export const BASE_ICONS = { pedestal: 'cone', plate: 'square', riser: 'tower-control', none: 'circle-off' };
export const MOUNT_ICONS = { floor: 'arrow-down-to-line', wall: 'arrow-left-to-line', ceiling: 'arrow-up-to-line' };

export const COLOURS = ['blue', 'orange', 'yellow', 'red', 'green', 'teal', 'purple', 'white', 'graphite', 'black', 'silver'];
export const COLOUR_HEX = {
    blue: '#2f5f8f', orange: '#e8590c', yellow: '#f2b705', red: '#c92a2a', green: '#2b8a3e', teal: '#0c8599',
    purple: '#6741d9', white: '#e9ecef', graphite: '#3a3f47', black: '#1f2227', silver: '#c8cdd4',
};
export const FINISHES = { metal: 'Metallic', matte: 'Matte', gloss: 'Gloss' };
export const LINK_STYLES = { auto: 'Machined plate', tube: 'Round tube', beam: 'T-slot beam' };
export const LINEAR_STYLES = { rail: 'Linear rail', telescopic: 'Telescopic', quill: 'Quill / spline' };
export const SNAP_ANGLES = [-90, 0, 90, 180];

function J(name, type, theta, d, a, alpha, min, max, extra = {}) {
    return { name, type, theta, d, a, alpha, min, max, lead: 8, ...extra };
}

export const MODULES = {
    revolute: { label: 'Revolute joint', icon: 'rotate-cw', blurb: 'One rotary axis', build: () => [J('Rotate', 'R', 0, 0, 120, 0, -180, 180)] },
    continuous: { label: 'Continuous joint', icon: 'refresh-cw', blurb: 'Endless rotation', build: () => [J('Spin', 'C', 0, 60, 0, 0, -180, 180)] },
    prismatic: { label: 'Linear axis', icon: 'move-vertical', blurb: 'Slides 0-150 mm', build: () => [J('Slide', 'P', 0, 60, 0, 0, 0, 150)] },
    fixed: { label: 'Fixed bracket', icon: 'link-2', blurb: 'Rigid offset, no motor', build: () => [J('Bracket', 'F', 0, 0, 80, 0, 0, 0)] },
    wrist3: {
        label: 'Spherical wrist', icon: 'globe', blurb: '3 axes meeting in one point',
        build: () => [
            J('Wrist 1', 'R', 0, 0, 0, 90, -170, 170),
            J('Wrist 2', 'R', 0, 0, 0, -90, -110, 110),
            J('Wrist 3', 'R', 0, 60, 0, 0, -180, 180),
        ],
    },
    wrist2: {
        label: '2-axis wrist', icon: 'git-commit-vertical', blurb: 'Pitch + roll',
        build: () => [J('Wrist pitch', 'R', 0, 0, 0, 90, -110, 110), J('Wrist roll', 'R', 90, 60, 0, 0, -180, 180)],
    },
    universal: {
        label: 'Universal joint', icon: 'cross', blurb: 'Two crossed axes',
        build: () => [J('U-joint 1', 'R', 0, 0, 0, 90, -90, 90), J('U-joint 2', 'R', 0, 0, 80, 0, -90, 90)],
    },
    lift: { label: 'Linear lift', icon: 'arrow-up-down', blurb: 'Z stroke 0-200 mm', build: () => [J('Lift', 'P', 0, 60, 0, 0, 0, 200)] },
    gantry: {
        label: 'XY gantry', icon: 'grid-3x3', blurb: 'Two crossed linear axes',
        build: () => [J('Travel X', 'P', 90, 100, 0, 90, 0, 300), J('Travel Y', 'P', 90, 100, 0, 90, 0, 300)],
    },
};

// ------------------------------------------------------------------ helpers
export const clone = model => JSON.parse(JSON.stringify(model));
export const movingCount = model => model.joints.filter(isMoving).length;

export function uniqueName(model, wanted, skip = -1) {
    const base = String(wanted || 'Joint').replace(/[^A-Za-z0-9_\- ]/g, '').slice(0, 15) || 'Joint';
    const taken = new Set(model.joints.filter((_, i) => i !== skip).map(j => j.name));
    if (!taken.has(base)) return base;
    for (let k = 2; k < 100; k++) {
        const suffix = ` ${k}`;
        const name = base.slice(0, 15 - suffix.length) + suffix;
        if (!taken.has(name)) return name;
    }
    return base;
}

function asCustom(model) {
    const next = clone(model);
    if (next.kind !== 'custom') {
        next.kind = 'custom';
        next.name = (`Custom ${model.name || ''}`).trim().slice(0, 40);
        next.lengths = [];
    }
    return next;
}

// A template ready for the builder (tool and base always present)
export function fromTemplate(key) {
    return normalize((PRESETS[key] || PRESETS.custom).build());
}

export function normalize(model) {
    const next = clone(model);
    const tool = toolOf(next);
    next.tool = { type: tool.type, length: tool.length, open: tool.open };
    next.base = baseOf(next);
    next.style = { housing: 'blue', link: 'silver', finish: 'metal', ...(next.style || {}) };
    return next;
}

// ------------------------------------------------------------------ edits (all return a new model)
export function setJointType(joint, type) {
    if (!JOINT_TYPES[type] || joint.type === type) return { ...joint };
    const next = { ...joint, type };
    if (type === 'P') {
        Object.assign(next, { min: 0, max: 150, lead: joint.lead || 8 });
        if (joint.type === 'F' && next.d < 30) next.d = 60;
    } else if (type === 'F') {
        Object.assign(next, { min: 0, max: 0 });
    } else if (joint.type === 'P' || joint.type === 'F' || !(joint.min < joint.max)) {
        Object.assign(next, { min: -180, max: 180 });
    }
    return next;
}

export function canAdd(model, joints) {
    const moving = movingCount(model) + joints.filter(isMoving).length;
    if (model.joints.length + joints.length > MAX_ELEMENTS) return `At most ${MAX_ELEMENTS} joints including fixed ones.`;
    if (moving > MAX_JOINTS) return `At most ${MAX_JOINTS} moving joints (the DCLabRobot library limit).`;
    return null;
}

export function insertModule(model, index, moduleKey) {
    const module = MODULES[moduleKey];
    if (!module) return { model, error: `Unknown module "${moduleKey}".`, inserted: [] };
    const joints = module.build();
    const error = canAdd(model, joints);
    if (error) return { model, error, inserted: [] };
    const next = asCustom(model);
    const at = Math.max(0, Math.min(index, next.joints.length));
    joints.forEach((j, k) => {
        j.name = uniqueName(next, j.name);
        next.joints.splice(at + k, 0, j);
    });
    return { model: next, error: null, inserted: joints.map((_, k) => at + k) };
}

export function duplicateJoint(model, index) {
    const joint = model.joints[index];
    if (!joint) return { model, error: 'No such joint.', inserted: [] };
    const error = canAdd(model, [joint]);
    if (error) return { model, error, inserted: [] };
    const next = asCustom(model);
    const copy = clone(joint);
    copy.name = uniqueName(next, joint.name);
    next.joints.splice(index + 1, 0, copy);
    return { model: next, error: null, inserted: [index + 1] };
}

export function removeJoint(model, index) {
    if (!model.joints[index]) return { model, error: 'No such joint.' };
    const next = asCustom(model);
    next.joints.splice(index, 1);
    if (!next.joints.some(isMoving)) return { model, error: 'The robot needs at least one moving joint.' };
    return { model: next, error: null };
}

export function moveJoint(model, from, to) {
    const n = model.joints.length;
    if (from < 0 || from >= n) return { model, error: 'No such joint.' };
    const target = Math.max(0, Math.min(n - 1, to));
    if (target === from) return { model, error: null };
    const next = asCustom(model);
    const [joint] = next.joints.splice(from, 1);
    next.joints.splice(target, 0, joint);
    return { model: next, error: null };
}

export function updateJoint(model, index, patch) {
    const next = asCustom(model);
    if (!next.joints[index]) return next;
    if (patch.type) next.joints[index] = setJointType(next.joints[index], patch.type);
    const { type, ...rest } = patch;
    Object.assign(next.joints[index], rest);
    if (rest.name !== undefined) next.joints[index].name = uniqueName(next, rest.name, index);
    return next;
}

// Tool and base changes do not turn a template into a custom robot (same kinematic chain)
export function setTool(model, patch) {
    const next = clone(model);
    const tool = toolOf(next);
    const merged = { type: tool.type, length: tool.length, open: tool.open, ...patch };
    if (patch.type && patch.type !== tool.type && patch.length === undefined) merged.length = TOOL_TYPES[patch.type]?.length ?? merged.length;
    next.tool = merged;
    return next;
}

export function setBase(model, patch) {
    const next = clone(model);
    const base = { ...baseOf(next), ...patch };
    if (patch.mount && patch.height === undefined) base.height = MOUNTS[patch.mount].height;
    if (patch.type === 'riser' && base.mount === 'floor' && patch.height === undefined && base.height < 50) base.height = 300;
    if (patch.type && patch.type !== 'riser' && base.mount === 'floor' && patch.height === undefined) base.height = 0;
    next.base = base;
    return next;
}

export function setStyle(model, patch) {
    const next = clone(model);
    next.style = { housing: 'blue', link: 'silver', finish: 'metal', ...(next.style || {}), ...patch };
    return next;
}

// ------------------------------------------------------------------ stats
function lcg(seed) {
    let s = seed >>> 0;
    return () => {
        s = (Math.imul(s, 1664525) + 1013904223) >>> 0;
        return s / 4294967296;
    };
}

// Sampled workspace of the tool point: reach (max distance from the base axis origin), the
// horizontal reach and the world z range. Deterministic: the same robot gives the same numbers.
export function robotStats(model, samples = 700) {
    const moving = model.joints.filter(isMoving);
    const fixed = model.joints.length - moving.length;
    const tool = toolOf(model);
    const base = baseOf(model);
    const rand = lcg(12345 + model.joints.length);
    const ranges = model.joints.map(j => jointRange(j));
    const origin = forwardKinematics(model, []).frames[0];
    const o = [origin[0][3], origin[1][3], origin[2][3]];
    const zAxis = [origin[0][2], origin[1][2], origin[2][2]];
    let reach = 0;
    let radial = 0;
    let zMin = Infinity;
    let zMax = -Infinity;
    const points = [];
    const visit = q => {
        const p = forwardKinematics(model, q).tcpPosition;
        const d = [p[0] - o[0], p[1] - o[1], p[2] - o[2]];
        const along = d[0] * zAxis[0] + d[1] * zAxis[1] + d[2] * zAxis[2];
        reach = Math.max(reach, Math.hypot(...d));
        radial = Math.max(radial, Math.sqrt(Math.max(0, d[0] ** 2 + d[1] ** 2 + d[2] ** 2 - along ** 2)));
        zMin = Math.min(zMin, p[2]);
        zMax = Math.max(zMax, p[2]);
        points.push(p);
    };
    visit(model.joints.map(() => 0));
    for (let k = 0; k < samples; k++) {
        visit(ranges.map(([lo, hi]) => (k % 7 === 0 ? (rand() < 0.5 ? lo : hi) : lo + (hi - lo) * rand())));
    }
    return {
        dof: moving.length,
        fixed,
        prismatic: moving.filter(j => j.type === 'P').length,
        rotary: moving.filter(j => j.type !== 'P').length,
        reach,
        radial,
        zMin,
        zMax,
        tool: TOOL_TYPES[tool.type].label,
        gripper: !!tool.spec.fingers,
        mount: MOUNTS[base.mount].label,
        base: BASE_TYPES[base.type].label,
        points,
    };
}

// One-line description of a joint for the slot cards
export function describeJoint(joint) {
    const type = JOINT_TYPES[joint.type]?.label || joint.type;
    if (joint.type === 'F') return `${type} · d ${joint.d} / a ${joint.a} mm`;
    if (joint.type === 'C') return `${type} · endless`;
    if (joint.type === 'P') return `${type} · ${joint.min}…${joint.max} mm`;
    return `${type} · ${joint.min}°…${joint.max}°`;
}

export function warningsFor(model) {
    const warnings = validateModel(model).map(text => ({ level: 'error', text }));
    const stats = robotStats(model, 200);
    const base = baseOf(model);
    if (base.mount === 'floor' && stats.zMin < -1) {
        warnings.push({ level: 'info', text: `The tool point can reach ${Math.round(-stats.zMin)} mm below the base plane - fine on a table, otherwise limit a joint range or raise the base.` });
    }
    const first = model.joints[0];
    if (first?.type === 'P' && base.mount === 'floor' && base.type !== 'none' && first.d + Math.min(first.min, first.max) < 40) {
        warnings.push({ level: 'info', text: 'J1 slides down to the base: raise its d offset so the carriage clears the pedestal.' });
    }
    model.joints.forEach((j, i) => {
        if (isMoving(j) && j.d === 0 && j.a === 0 && i === model.joints.length - 1 && toolOf(model).length === 0) {
            warnings.push({ level: 'info', text: `J${i + 1} has no length after it: add a tool or a d/a length to see it move the tool point.` });
        }
    });
    return warnings;
}
