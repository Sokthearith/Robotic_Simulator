// Workspace sampling and trajectory analysis for Simulation 2.0 (pure math).
//
//   sampleWorkspace(description, hierarchy, tip, { count, seed })  -> { points, reach, zMin, zMax }
//   analyseMotion(plan, description, hierarchy, tip, joints, { samples }) -> time series of joint
//       values / velocities and the tool speed, for charts and CSV export

import { linkTransforms } from './fk.js';
import { hasRange } from './limits.js';
import { position, sub, norm } from '../math.js';

function lcg(seed) {
    let s = seed >>> 0;
    return () => {
        s = (Math.imul(s, 1664525) + 1013904223) >>> 0;
        return s / 4294967296;
    };
}

// Random poses inside the joint limits (continuous joints: one turn) -> tool positions.
// Deterministic for a given seed, so the same robot always shows the same cloud.
export function sampleWorkspace(description, hierarchy, tip, { count = 3000, seed = 1 } = {}) {
    const rand = lcg(seed);
    const joints = hierarchy.chain(tip).filter(j => hierarchy.movable.includes(j));
    const root = position(linkTransforms(description, hierarchy, {}).get(hierarchy.root) || [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]);
    const points = [];
    let reach = 0;
    let zMin = Infinity;
    let zMax = -Infinity;
    for (let k = 0; k < count; k++) {
        const pose = {};
        for (const j of joints) {
            const [lo, hi] = hasRange(j) ? [j.limit.lower, j.limit.upper] : j.type === 'prismatic' ? [0, 0] : [-Math.PI, Math.PI];
            pose[j.name] = lo + (hi - lo) * rand();
        }
        const T = linkTransforms(description, hierarchy, pose).get(tip);
        if (!T) continue;
        const p = position(T);
        points.push(p);
        reach = Math.max(reach, norm(sub(p, root)));
        zMin = Math.min(zMin, p[2]);
        zMax = Math.max(zMax, p[2]);
    }
    return { points, reach, zMin, zMax };
}

// Sample a planned motion: joint values (rad / m), joint velocities (numerical) and tool speed
export function analyseMotion(plan, description, hierarchy, tip, joints, { samples = 240 } = {}) {
    const n = Math.max(2, samples);
    const t = [];
    const values = joints.map(() => []);
    const tool = [];
    for (let k = 0; k < n; k++) {
        const time = (plan.duration * k) / (n - 1);
        const sample = plan.sample(time);
        const pose = sample.pose || sample;
        t.push(time);
        joints.forEach((j, i) => values[i].push(pose[j.name] ?? 0));
        const T = linkTransforms(description, hierarchy, pose).get(tip);
        tool.push(T ? position(T) : [0, 0, 0]);
    }
    const derivative = series => series.map((_, k) => {
        const a = Math.max(0, k - 1);
        const b = Math.min(n - 1, k + 1);
        return t[b] > t[a] ? (series[b] - series[a]) / (t[b] - t[a]) : 0;
    });
    const velocities = values.map(derivative);
    const toolSpeed = tool.map((_, k) => {
        const a = Math.max(0, k - 1);
        const b = Math.min(n - 1, k + 1);
        return t[b] > t[a] ? norm(sub(tool[b], tool[a])) / (t[b] - t[a]) : 0;
    });
    const pathLength = tool.slice(1).reduce((sum, p, k) => sum + norm(sub(p, tool[k])), 0);
    return { t, joints, values, velocities, tool, toolSpeed, pathLength, duration: plan.duration };
}

// CSV of an analysed motion: time, joint values (deg / mm), tool x y z (mm)
export function motionCsv(analysis) {
    const head = ['t_s', ...analysis.joints.map(j => `${j.label || j.name}_${j.type === 'prismatic' ? 'mm' : 'deg'}`), 'tool_x_mm', 'tool_y_mm', 'tool_z_mm', 'tool_speed_mm_s'];
    const rows = analysis.t.map((time, k) => [
        time.toFixed(4),
        ...analysis.joints.map((j, i) => (j.type === 'prismatic' ? analysis.values[i][k] * 1000 : (analysis.values[i][k] * 180) / Math.PI).toFixed(4)),
        ...analysis.tool[k].map(v => (v * 1000).toFixed(3)),
        (analysis.toolSpeed[k] * 1000).toFixed(3),
    ].join(','));
    return [head.join(','), ...rows].join('\n');
}
