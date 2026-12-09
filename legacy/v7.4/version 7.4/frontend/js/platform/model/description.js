// RobotDescription: the one robot format of the platform (same structure and units as URDF).
//
//   {
//     name, source: 'dh' | 'urdf',
//     links:  [{ name, visuals: [{ origin: {xyz, rpy}, geometry, material }], collisions: [...] }],
//     joints: [{ name, type, parent, child, origin: {xyz, rpy}, axis: [x, y, z],
//                limit: {lower, upper, velocity, effort} | null, mimic: {joint, multiplier, offset} | null }],
//     materials: { name: [r, g, b, a] },
//     root, tip,                     // base link and default end-effector link
//     dh: <studio D-H model> | null  // kept for the procedural CAD geometry of D-H robots
//   }
//   geometry: {type: 'box', size} | {type: 'cylinder', radius, length} | {type: 'sphere', radius}
//             | {type: 'mesh', filename, scale}
// Lengths in metres, angles in radians, joint values in rad (revolute) or m (prismatic).

import { dh as dhTransform, toXyzRpy, identity, multiply, position, column, sub, norm } from '../math.js';
import { MOVABLE_TYPES } from './hierarchy.js';
import { toolOf, baseTransform } from '../../kinematics.js';

const DEG = Math.PI / 180;
const MM = 0.001;

export const DEFAULT_VELOCITY = { revolute: 90 * DEG, continuous: 90 * DEG, prismatic: 0.2 };   // rad/s, m/s

export function origin(xyz = [0, 0, 0], rpy = [0, 0, 0]) {
    return { xyz: [...xyz], rpy: [...rpy] };
}

// Speed / acceleration limits used by the trajectory planner
export function motionLimits(joint) {
    const velocity = joint.limit?.velocity > 0 ? joint.limit.velocity : DEFAULT_VELOCITY[joint.type] || DEFAULT_VELOCITY.revolute;
    return { velocity, acceleration: velocity * 4 };
}

export function isMovable(joint) {
    return MOVABLE_TYPES.has(joint.type) && !joint.mimic;
}

// ------------------------------------------------------------------ studio D-H model -> description
// D-H step i:  A_i(q) = Rz(theta_i) Tz(d_i) Tx(a_i) Rx(alpha_i), the joint variable added to theta
// (revolute) or d (prismatic). Because Rz/Tz commute with each other,  A_i(q) = Motion_z(q) * F_i
// with the fixed part F_i = A_i(0). In URDF terms joint i sits at frame {i-1} with axis z, and the
// fixed part F_i becomes the origin of joint i+1 (and of the fixed tool joint after the last one).
export function descriptionFromDH(model) {
    const n = model.joints.length;
    const fixed = model.joints.map(j => dhTransform(j.theta * DEG, j.d * MM, j.a * MM, j.alpha * DEG));
    const linkName = i => (i === 0 ? 'base_link' : `link_${i}`);
    const links = [{ name: 'world', visuals: [], collisions: [] }, { name: 'base_link', visuals: [], collisions: [] }];
    const B = baseTransform(model).map((row, r) => (r < 3 ? [row[0], row[1], row[2], row[3] * MM] : row));
    const joints = [{
        name: 'base_mount', type: 'fixed', parent: 'world', child: 'base_link',
        origin: toXyzRpy(B), axis: [0, 0, 1], limit: null, mimic: null,
    }];

    // zero-pose frames (for the primitive visuals written to URDF), in the base frame
    const frames = [identity()];
    fixed.forEach((F, i) => frames.push(multiply(frames[i], F)));

    model.joints.forEach((j, i) => {
        const prismatic = j.type === 'P';
        const type = j.type === 'P' ? 'prismatic' : j.type === 'C' ? 'continuous' : j.type === 'F' ? 'fixed' : 'revolute';
        const scale = prismatic ? MM : DEG;
        links.push({ name: linkName(i + 1), visuals: [], collisions: [] });
        joints.push({
            name: jointNameFor(model, i),
            type,
            parent: linkName(i),
            child: linkName(i + 1),
            origin: i === 0 ? origin() : toXyzRpy(fixed[i - 1]),
            axis: [0, 0, 1],
            limit: type === 'revolute' || type === 'prismatic'
                ? { lower: j.min * scale, upper: j.max * scale, velocity: DEFAULT_VELOCITY[type], effort: 0 }
                : type === 'continuous' ? { lower: 0, upper: 0, velocity: DEFAULT_VELOCITY.continuous, effort: 0 } : null,
            mimic: null,
            label: j.name,
        });
    });
    links.push({ name: 'tool0', visuals: [], collisions: [] });
    joints.push({
        name: 'tool_joint', type: 'fixed', parent: linkName(n), child: 'tool0',
        origin: toXyzRpy(fixed[n - 1] || identity()), axis: [0, 0, 1], limit: null, mimic: null,
    });
    addEndEffector(model, links, joints);

    // Simple primitive visuals (used by the URDF export; the studio draws the CAD geometry instead)
    const reach = Math.max(0.2, ...frames.map(T => norm(position(T))));
    const radius = Math.min(0.09, Math.max(0.02, reach * 0.06));
    addPrimitiveVisuals(model, links.slice(1), frames, radius);

    return {
        name: model.name || 'robot',
        source: 'dh',
        links,
        joints,
        materials: { aluminium: [0.78, 0.8, 0.83, 1], joint_blue: [0.17, 0.42, 0.69, 1] },
        root: 'world',
        tip: 'tcp',
        dh: model,
    };
}

// End effector links in the tool frame (z = tool axis): tcp at the tool length, gripper fingers
// as prismatic joints (the others mimic the first) so FK, IK and URDF export all know them.
export const FINGER_JOINT = 'ee_finger_1';

export function fingerLayout(model) {
    const tool = toolOf(model);
    const count = tool.spec.fingers || 0;
    if (!count) return [];
    const L = tool.length * MM;
    const base = Math.max(0.012, L * 0.5);                   // finger roots: half way to the TCP
    const closed = 0.006;                                     // half gap when closed (m)
    return Array.from({ length: count }, (_, k) => {
        const angle = count === 2 ? (k === 0 ? 0 : Math.PI) : (2 * Math.PI * k) / count;
        const dir = [Math.cos(angle), Math.sin(angle), 0];
        return { name: `ee_finger_${k + 1}`, link: `ee_finger_${k + 1}`, dir, origin: [dir[0] * closed, dir[1] * closed, base], length: L - base };
    });
}

function addEndEffector(model, links, joints) {
    const tool = toolOf(model);
    links.push({ name: 'tcp', visuals: [], collisions: [] });
    joints.push({ name: 'tcp_joint', type: 'fixed', parent: 'tool0', child: 'tcp', origin: origin([0, 0, tool.length * MM]), axis: [0, 0, 1], limit: null, mimic: null });
    const stroke = (tool.spec.stroke || 0) * MM / 2;          // per finger
    fingerLayout(model).forEach((finger, k) => {
        links.push({ name: finger.link, visuals: [], collisions: [] });
        joints.push({
            name: finger.name, type: 'prismatic', parent: 'tool0', child: finger.link,
            origin: origin(finger.origin), axis: finger.dir,
            limit: { lower: 0, upper: stroke, velocity: 0.05, effort: 20 },
            mimic: k === 0 ? null : { joint: FINGER_JOINT, multiplier: 1, offset: 0 },
            label: k === 0 ? 'Gripper' : undefined,
        });
    });
}

export function jointNameFor(model, i) {
    return `joint_${i + 1}`;
}

// Studio joint values (rad / mm) <-> description pose {jointName: rad | m}
export function poseFromDH(model, q) {
    const pose = {};
    model.joints.forEach((j, i) => {
        if (j.type === 'F') return;
        const v = q[i] ?? 0;
        pose[jointNameFor(model, i)] = j.type === 'P' ? v * MM : v;
    });
    const tool = toolOf(model);
    if (tool.spec.fingers) pose[FINGER_JOINT] = tool.open * (tool.spec.stroke || 0) * MM / 2;
    return pose;
}

export function dhFromPose(model, pose) {
    return model.joints.map((j, i) => {
        if (j.type === 'F') return 0;
        const v = pose[jointNameFor(model, i)] ?? 0;
        return j.type === 'P' ? v / MM : v;
    });
}

function addPrimitiveVisuals(model, links, frames, radius) {
    const local = (T, p) => {
        // world point -> link frame (rigid inverse applied to a point)
        const d = sub(p, position(T));
        return [0, 1, 2].map(c => T[0][c] * d[0] + T[1][c] * d[1] + T[2][c] * d[2]);
    };
    const cylinderBetween = (T, a, b, r, material) => {
        const pa = local(T, a);
        const pb = local(T, b);
        const length = norm(sub(pb, pa));
        if (length < 1e-4) return null;
        const mid = pa.map((v, k) => (v + pb[k]) / 2);
        const dir = sub(pb, pa).map(v => v / length);
        // URDF cylinders run along z: rotate z onto dir
        const rpy = rpyAligningZ(dir);
        return { origin: origin(mid, rpy), geometry: { type: 'cylinder', radius: r, length }, material: { name: material } };
    };
    // URDF-style link frames sit on their joint axis: at the zero pose link_k is D-H frame {k-1}
    const linkFrameAtZero = k => (k === 0 ? frames[0] : frames[k - 1]);
    model.joints.forEach((j, i) => {
        const prev = frames[i];
        const next = frames[i + 1];
        const T = linkFrameAtZero(i + 1);                 // link_{i+1} carries the d and a segments
        const o0 = position(prev);
        const knee = o0.map((v, k) => v + column(prev, 2)[k] * j.d * MM);
        const r = radius * Math.max(0.45, 1 - 0.12 * i);
        const visuals = links[i + 1].visuals;
        const d = cylinderBetween(T, o0, knee, r * 0.75, 'aluminium');
        const a = cylinderBetween(T, knee, position(next), r * 0.75, 'aluminium');
        if (d) visuals.push(d);
        if (a) visuals.push(a);
        // joint housing on the parent link, along the joint axis
        const P = linkFrameAtZero(i);
        const axis = column(prev, 2);
        const h = cylinderBetween(P, o0.map((v, k) => v - axis[k] * r), o0.map((v, k) => v + axis[k] * r), r, 'joint_blue');
        if (h) links[i].visuals.push(h);
    });
    links.forEach(link => {
        link.collisions = link.visuals.map(v => ({ origin: v.origin, geometry: v.geometry }));
    });
}

// rpy that rotates the z axis onto `dir`
function rpyAligningZ(dir) {
    const [x, y, z] = dir;
    const pitch = Math.atan2(Math.hypot(x, y), z);
    const yaw = Math.atan2(y, x);
    // R = Rz(yaw) Ry(pitch): z axis -> (cos yaw sin pitch, sin yaw sin pitch, cos pitch)
    return [0, pitch, yaw];
}

export function cloneDescription(description) {
    const { dh, ...rest } = description;
    return { ...JSON.parse(JSON.stringify(rest)), dh: dh || null };
}
