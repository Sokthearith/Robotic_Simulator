// Collision checking with capsules (pure math, no Three.js).
//
//   colliders: [{ link, a: [x, y, z], b: [x, y, z], r }]   capsule = segment a-b swept by radius r,
//              a / b in the LINK frame (metres). The renderer builds them from the CAD parts /
//              URDF meshes it draws (see RobotRenderer.colliders()).
//   const checker = createCollisionChecker(description, hierarchy, colliders, { floor: true });
//   const result = checker.check(frames);       // frames = linkTransforms(...) at the pose to test
//   result = { colliding, pairs: [{a, b, depth}], floor: [{link, depth}], clearance }
//
// Allowed-collision rules (like a MoveIt "disabled collisions" matrix):
//   - parts of the same rigid body (links joined by fixed joints) never collide with each other
//   - rigid bodies joined by one moving joint (neighbours) are skipped: they touch at the joint
//   - pairs that already overlap at the home pose (all joints 0) are treated as designed contact
//   - the floor (z = 0) is checked for every body except the base and bodies already touching it
//     at the home pose

import { transformPoint, sub, dot, add, scale, norm, fromXyzRpy, position, column } from '../math.js';
import { linkTransforms } from './fk.js';

const TOLERANCE = 0.002;          // 2 mm of overlap before a contact counts as a collision

// Closest distance between segments p1-q1 and p2-q2 (Ericson, Real-Time Collision Detection 5.1.9)
export function segmentDistance(p1, q1, p2, q2) {
    const d1 = sub(q1, p1);
    const d2 = sub(q2, p2);
    const r = sub(p1, p2);
    const a = dot(d1, d1);
    const e = dot(d2, d2);
    const f = dot(d2, r);
    let s;
    let t;
    if (a <= 1e-12 && e <= 1e-12) return norm(r);
    if (a <= 1e-12) {
        s = 0;
        t = Math.min(1, Math.max(0, f / e));
    } else {
        const c = dot(d1, r);
        if (e <= 1e-12) {
            t = 0;
            s = Math.min(1, Math.max(0, -c / a));
        } else {
            const b = dot(d1, d2);
            const denom = a * e - b * b;
            s = denom > 1e-12 ? Math.min(1, Math.max(0, (b * f - c * e) / denom)) : 0;
            t = (b * s + f) / e;
            if (t < 0) {
                t = 0;
                s = Math.min(1, Math.max(0, -c / a));
            } else if (t > 1) {
                t = 1;
                s = Math.min(1, Math.max(0, (b - c) / a));
            }
        }
    }
    const c1 = add(p1, scale(d1, s));
    const c2 = add(p2, scale(d2, t));
    return norm(sub(c1, c2));
}

// Signed distance between two capsules (negative = overlap depth)
export function capsuleDistance(A, B) {
    return segmentDistance(A.a, A.b, B.a, B.b) - A.r - B.r;
}

// Capsule that covers an oriented box: axis along the longest side, radius from the other two
export function capsuleFromBox(center, axes, halfSizes) {
    const order = [0, 1, 2].sort((i, j) => halfSizes[j] - halfSizes[i]);
    const [long, mid, short] = order;
    const r = (halfSizes[mid] + halfSizes[short]) / 2;
    const half = Math.max(0, halfSizes[long] - r);
    const dir = axes[long];
    return { a: add(center, scale(dir, -half)), b: add(center, scale(dir, half)), r };
}

// Rigid bodies: links joined by fixed joints share one body id; neighbours = one moving joint apart
function rigidBodies(hierarchy) {
    const body = new Map();
    const parentBody = new Map();
    let next = 0;
    if (hierarchy.root) body.set(hierarchy.root, next++);
    for (const joint of hierarchy.order) {
        const parent = body.get(joint.parent);
        if (joint.type === 'fixed') {
            body.set(joint.child, parent);
        } else {
            const id = next++;
            body.set(joint.child, id);
            parentBody.set(id, parent);
        }
    }
    return { body, parentBody, baseBody: body.get(hierarchy.root) };
}

export function createCollisionChecker(description, hierarchy, colliders, { floor = true, floorZ = 0 } = {}) {
    const { body, parentBody, baseBody } = rigidBodies(hierarchy);
    const list = colliders.filter(c => body.has(c.link)).map((c, index) => ({ ...c, index, body: body.get(c.link) }));
    const neighbours = (x, y) => parentBody.get(x) === y || parentBody.get(y) === x;

    const place = frames => list.map(c => {
        const T = frames.get(c.link);
        return T ? { ...c, wa: transformPoint(T, c.a), wb: transformPoint(T, c.b) } : null;
    });

    // candidate pairs: different, non-neighbouring bodies
    const candidates = [];
    for (let i = 0; i < list.length; i++) {
        for (let j = i + 1; j < list.length; j++) {
            const x = list[i].body;
            const y = list[j].body;
            if (x !== y && !neighbours(x, y)) candidates.push([i, j]);
        }
    }

    // home-pose baseline: designed contacts are allowed
    const home = place(linkTransforms(description, hierarchy, {}));
    const allowed = new Set();
    const floorAllowed = new Set();
    for (const [i, j] of candidates) {
        const A = home[i];
        const B = home[j];
        if (A && B && segmentDistance(A.wa, A.wb, B.wa, B.wb) - A.r - B.r < TOLERANCE) allowed.add(`${list[i].body}:${list[j].body}`);
    }
    for (const c of home) {
        if (c && Math.min(c.wa[2], c.wb[2]) - c.r < floorZ + TOLERANCE) floorAllowed.add(c.body);
    }
    const active = candidates.filter(([i, j]) => !allowed.has(`${list[i].body}:${list[j].body}`));

    function check(frames) {
        const placed = place(frames);
        const pairs = new Map();
        let clearance = Infinity;
        for (const [i, j] of active) {
            const A = placed[i];
            const B = placed[j];
            if (!A || !B) continue;
            const d = segmentDistance(A.wa, A.wb, B.wa, B.wb) - A.r - B.r;
            if (d < clearance) clearance = d;
            if (d < -TOLERANCE) {
                const key = A.link < B.link ? `${A.link}|${B.link}` : `${B.link}|${A.link}`;
                const depth = -d;
                if (!pairs.has(key) || pairs.get(key).depth < depth) pairs.set(key, { a: A.link, b: B.link, depth });
            }
        }
        const floorHits = new Map();
        if (floor) {
            for (const c of placed) {
                if (!c || c.body === baseBody || floorAllowed.has(c.body)) continue;
                const low = Math.min(c.wa[2], c.wb[2]) - c.r - floorZ;
                if (low < clearance) clearance = low;
                if (low < -TOLERANCE && (!floorHits.has(c.link) || floorHits.get(c.link).depth < -low)) floorHits.set(c.link, { link: c.link, depth: -low });
            }
        }
        const pairList = [...pairs.values()].sort((p, q) => q.depth - p.depth);
        const floorList = [...floorHits.values()].sort((p, q) => q.depth - p.depth);
        return { colliding: pairList.length > 0 || floorList.length > 0, pairs: pairList, floor: floorList, clearance };
    }

    return {
        check,
        checkPose: pose => check(linkTransforms(description, hierarchy, pose)),
        stats: { colliders: list.length, pairs: active.length, allowedAtHome: allowed.size },
    };
}

// Scan a trajectory (plan.sample(t) -> pose or {pose}) for the first collision
export function firstCollision(checker, plan, step = 0.02) {
    for (let t = 0; t <= plan.duration + 1e-9; t += step) {
        const sample = plan.sample(Math.min(t, plan.duration));
        const result = checker.checkPose(sample.pose || sample);
        if (result.colliding) return { t, result };
    }
    return null;
}

// Capsules from the description's own collision (else visual) primitives: box, cylinder, sphere.
// Meshes are skipped here - the renderer measures loaded meshes itself.
export function collidersFromDescription(description) {
    const out = [];
    for (const link of description.links) {
        const shapes = link.collisions?.length ? link.collisions : link.visuals || [];
        for (const shape of shapes) {
            const g = shape.geometry;
            const T = fromXyzRpy(shape.origin?.xyz, shape.origin?.rpy);
            const center = position(T);
            const axes = [column(T, 0), column(T, 1), column(T, 2)];
            let capsule = null;
            if (g?.type === 'cylinder') capsule = capsuleFromBox(center, axes, [g.radius, g.radius, g.length / 2]);
            else if (g?.type === 'box') capsule = capsuleFromBox(center, axes, g.size.map(v => v / 2));
            else if (g?.type === 'sphere') capsule = { a: center, b: center, r: g.radius };
            if (capsule) out.push({ link: link.name, ...capsule });
        }
    }
    return out;
}
