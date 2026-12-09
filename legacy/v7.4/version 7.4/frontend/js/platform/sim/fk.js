// Forward kinematics on the joint tree (works for any URDF, serial or branched).
//
//   const frames = linkTransforms(description, hierarchy, pose);   // Map linkName -> 4x4 (world)
//   const T = toolTransform(description, hierarchy, pose);         // end-effector link
//
// pose = {jointName: value}; missing joints are 0. Mimic joints follow their source joint.

import { identity, multiply, fromXyzRpy, axisAngle, translation, scale, normalize } from '../math.js';

// Cache of the fixed origin matrices (they never change for a description)
const originCache = new WeakMap();

function originMatrix(joint) {
    let m = originCache.get(joint);
    if (!m) {
        m = fromXyzRpy(joint.origin?.xyz, joint.origin?.rpy);
        originCache.set(joint, m);
    }
    return m;
}

export function jointValue(joint, pose, joints) {
    if (joint.mimic) {
        const source = joints.get(joint.mimic.joint);
        const base = source ? jointValue(source, pose, joints) : 0;
        return base * (joint.mimic.multiplier ?? 1) + (joint.mimic.offset ?? 0);
    }
    return pose[joint.name] ?? 0;
}

// Transform produced by the joint's own motion (after its origin)
export function motion(joint, value) {
    switch (joint.type) {
        case 'revolute':
        case 'continuous':
            return axisAngle(normalize(joint.axis || [0, 0, 1]), value);
        case 'prismatic':
            return translation(scale(normalize(joint.axis || [0, 0, 1]), value));
        default:
            return identity();
    }
}

export function linkTransforms(description, hierarchy, pose = {}) {
    const frames = new Map();
    if (!hierarchy.root) return frames;
    frames.set(hierarchy.root, identity());
    for (const joint of hierarchy.order) {
        const parent = frames.get(joint.parent);
        if (!parent) continue;
        const value = jointValue(joint, pose, hierarchy.joints);
        frames.set(joint.child, multiply(multiply(parent, originMatrix(joint)), motion(joint, value)));
    }
    return frames;
}

// World frame of each joint (origin applied, before its motion): axis position and direction
export function jointFrames(description, hierarchy, pose = {}, frames = linkTransforms(description, hierarchy, pose)) {
    const out = new Map();
    for (const joint of hierarchy.order) {
        const parent = frames.get(joint.parent);
        if (parent) out.set(joint.name, multiply(parent, originMatrix(joint)));
    }
    return out;
}

export function toolTransform(description, hierarchy, pose = {}, tip = hierarchy.tip) {
    return linkTransforms(description, hierarchy, pose).get(tip) || identity();
}
