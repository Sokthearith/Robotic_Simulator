// Joint limits: clamp, check and warn near the end of travel.
// Continuous joints and joints without a <limit> are unlimited.

export function hasRange(joint) {
    return (joint.type === 'revolute' || joint.type === 'prismatic') && joint.limit && joint.limit.lower < joint.limit.upper;
}

export function clampJoint(joint, value) {
    if (!hasRange(joint)) return value;
    return Math.min(joint.limit.upper, Math.max(joint.limit.lower, value));
}

export function clampPose(joints, pose) {
    const out = { ...pose };
    for (const joint of joints) {
        if (joint.name in out) out[joint.name] = clampJoint(joint, out[joint.name]);
    }
    return out;
}

// [{joint, value, side: 'lower' | 'upper', by}] for values outside the range
export function violations(joints, pose, tolerance = 1e-9) {
    const out = [];
    for (const joint of joints) {
        if (!hasRange(joint)) continue;
        const v = pose[joint.name] ?? 0;
        if (v < joint.limit.lower - tolerance) out.push({ joint: joint.name, value: v, side: 'lower', by: joint.limit.lower - v });
        if (v > joint.limit.upper + tolerance) out.push({ joint: joint.name, value: v, side: 'upper', by: v - joint.limit.upper });
    }
    return out;
}

// 0 at the middle of the range, 1 at a limit (null without a range)
export function limitUsage(joint, value) {
    if (!hasRange(joint)) return null;
    const mid = (joint.limit.lower + joint.limit.upper) / 2;
    const half = (joint.limit.upper - joint.limit.lower) / 2;
    return Math.min(1, Math.abs(value - mid) / half);
}

export function nearLimit(joint, value, fraction = 0.92) {
    const usage = limitUsage(joint, value);
    return usage !== null && usage >= fraction;
}
