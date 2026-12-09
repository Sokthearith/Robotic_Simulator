// Geometry: procedural CAD-style parts and URDF primitives.
//
// Parts are built along their local +Y axis (like Three.js cylinders / lathes) and placed with
// basis matrices. Every mesh carries userData.mat (a materials.js key or "paint:<colour>:<finish>") and userData.noEdges for
// tiny details (bolts) that should not get outline edges.
//
// buildDhParts(THREE, dhModel) turns a studio D-H robot into realistic parts per link:
//   base pedestal, motor housings with end caps and bolt circles, rotating output flanges,
//   machined link plates for the "a" segments, columns for the "d" segments, a linear-axis sleeve
//   with a spline shaft for prismatic joints, and an ISO flange with a parallel gripper.

import { forwardKinematics, toolOf, baseOf } from '../../kinematics.js';

const SEGMENTS = 56;

function mesh(THREE, geometry, mat, extra = {}) {
    const m = new THREE.Mesh(geometry, null);
    m.userData.mat = mat;
    Object.assign(m.userData, extra);
    m.castShadow = true;
    m.receiveShadow = true;
    return m;
}

function lathe(THREE, points) {
    return new THREE.LatheGeometry(points.map(([r, y]) => new THREE.Vector2(r, y)), SEGMENTS);
}

// Hex bolt heads on a circle, merged into one geometry (normal along +Y, sitting on y = 0)
async function boltCircle(THREE, count, circleRadius, headRadius, headHeight, phase = 0) {
    const { mergeGeometries } = await import('three/addons/utils/BufferGeometryUtils.js');
    const parts = [];
    for (let k = 0; k < count; k++) {
        const a = phase + (2 * Math.PI * k) / count;
        const g = new THREE.CylinderGeometry(headRadius, headRadius, headHeight, 6);
        g.translate(Math.cos(a) * circleRadius, headHeight / 2, Math.sin(a) * circleRadius);
        parts.push(g);
    }
    return mergeGeometries(parts);
}

// ------------------------------------------------------------------ parts (local +Y)
export async function motorHousing(THREE, r, mat = 'anodized', slipRing = false) {
    const h = r;                         // half length -> length 2r
    const group = new THREE.Group();
    group.add(mesh(THREE, lathe(THREE, [[0, -h], [0.92 * r, -h], [r, -h + 0.08 * r], [r, h - 0.08 * r], [0.92 * r, h], [0, h]]), mat));
    if (slipRing) {
        // continuous joint: a slip-ring band in the accent colour
        const ring = mesh(THREE, new THREE.CylinderGeometry(1.04 * r, 1.04 * r, 0.16 * r, SEGMENTS), 'accent');
        ring.position.y = h - 0.3 * r;
        group.add(ring);
    }
    const band = mesh(THREE, new THREE.CylinderGeometry(1.025 * r, 1.025 * r, 0.12 * r, SEGMENTS), 'darkAnodized');
    band.position.y = -h + 0.34 * r;
    group.add(band);
    const cap = mesh(THREE, lathe(THREE, [[0, 0], [0.7 * r, 0], [0.7 * r, 0.05 * r], [0.64 * r, 0.08 * r], [0, 0.08 * r]]), 'darkAnodized');
    cap.rotation.x = Math.PI;            // on the back face (-Y)
    cap.position.y = -h;
    group.add(cap);
    const bolts = mesh(THREE, await boltCircle(THREE, 6, 0.5 * r, 0.055 * r, 0.035 * r, Math.PI / 6), 'steel', { noEdges: true });
    bolts.rotation.x = Math.PI;
    bolts.position.y = -h - 0.08 * r;
    group.add(bolts);
    // cable gland on the back half of the housing
    const gland = mesh(THREE, new THREE.CylinderGeometry(0.11 * r, 0.13 * r, 0.22 * r, 16), 'rubber', { noEdges: true });
    gland.rotation.z = Math.PI / 2;
    gland.position.set(-r - 0.08 * r, -h + 0.55 * r, 0);
    group.add(gland);
    return group;
}

export async function outputFlange(THREE, r) {
    const group = new THREE.Group();
    group.add(mesh(THREE, lathe(THREE, [[0, 0], [0.8 * r, 0], [0.8 * r, 0.05 * r], [0.74 * r, 0.08 * r], [0, 0.08 * r]]), 'machined'));
    const bolts = mesh(THREE, await boltCircle(THREE, 8, 0.6 * r, 0.045 * r, 0.03 * r), 'steel', { noEdges: true });
    bolts.position.y = 0.08 * r;
    group.add(bolts);
    return group;
}

// U-yoke for a tilt / wrist-pitch joint whose tool starts on the joint axis (pan-tilt heads).
// Local frame: +Y = joint axis, +X = toward the parent link (the bridge side).
// Parent part: two cheeks at y = +-gap, a bridge under them and the motor pod outside the +Y cheek.
export async function yokeFrame(THREE, r, gap, drop, mat = 'anodized', link = 'aluminium') {
    const group = new THREE.Group();
    const t = 0.2 * r;
    for (const side of [-1, 1]) {
        const disc = mesh(THREE, new THREE.CylinderGeometry(r, r, t, SEGMENTS), link);
        disc.position.y = side * (gap + t / 2);
        group.add(disc);
        const plate = mesh(THREE, new THREE.BoxGeometry(drop, t, 2 * r), link);
        plate.position.set(drop / 2, side * (gap + t / 2), 0);
        group.add(plate);
        const boss = mesh(THREE, new THREE.CylinderGeometry(0.42 * r, 0.42 * r, t * 1.3, 32), 'machined');
        boss.position.y = side * (gap + t / 2);
        group.add(boss);
    }
    const bridgeT = 0.28 * r;
    const bridge = mesh(THREE, new THREE.BoxGeometry(bridgeT, 2 * (gap + t), 1.4 * r), link);
    bridge.position.x = drop + bridgeT / 2;
    group.add(bridge);
    // motor pod on the outside of the +Y cheek
    const pod = await motorHousing(THREE, 0.62 * r, mat);
    pod.position.y = gap + t + 0.62 * r;
    group.add(pod);
    group.userData.drop = drop + bridgeT;
    return group;
}

// Child side of the yoke: a trunnion shaft between the cheeks (+-gap along local Y)
export function trunnion(THREE, r, gap) {
    const group = new THREE.Group();
    const shaft = mesh(THREE, new THREE.CylinderGeometry(0.24 * r, 0.24 * r, 2 * gap, 32), 'machined');
    group.add(shaft);
    const hub = mesh(THREE, new THREE.CylinderGeometry(0.5 * r, 0.5 * r, 0.9 * r, 40), 'darkAnodized');
    group.add(hub);
    return group;
}

// Column / tube from y = 0 to y = length with collars at both ends
export function column(THREE, length, r, mat = 'aluminium') {
    const group = new THREE.Group();
    const body = mesh(THREE, new THREE.CylinderGeometry(r, r, length, SEGMENTS), mat);
    body.position.y = length / 2;
    group.add(body);
    for (const y of [0.05 * r, length - 0.05 * r]) {
        const collar = mesh(THREE, new THREE.CylinderGeometry(1.1 * r, 1.1 * r, 0.12 * r, SEGMENTS), 'darkAnodized');
        collar.position.y = Math.min(Math.max(y, 0.06 * r), length - 0.06 * r);
        group.add(collar);
    }
    return group;
}

// Machined link plate: stadium outline from x = 0 to x = length, thickness along local Z,
// with a recessed cover on both faces. (Local X = along the link, Z = joint axis.)
export function linkPlate(THREE, length, r, thickness, mat = 'aluminium') {
    const w = 0.86 * r;
    const stadium = (L, radius) => {
        const s = new THREE.Shape();
        s.moveTo(0, -radius);
        s.lineTo(L, -radius);
        s.absarc(L, 0, radius, -Math.PI / 2, Math.PI / 2, false);
        s.lineTo(0, radius);
        s.absarc(0, 0, radius, Math.PI / 2, (3 * Math.PI) / 2, false);
        return s;
    };
    const group = new THREE.Group();
    const bevel = 0.06 * r;
    const bodyGeo = new THREE.ExtrudeGeometry(stadium(length, w - bevel), {
        depth: thickness - 2 * bevel, bevelEnabled: true, bevelThickness: bevel, bevelSize: bevel, bevelSegments: 2, curveSegments: 28,
    });
    bodyGeo.translate(0, 0, -(thickness - 2 * bevel) / 2);
    group.add(mesh(THREE, bodyGeo, mat));
    if (length > 2.4 * r) {
        const inset = 0.42 * r;
        for (const side of [1, -1]) {
            const coverGeo = new THREE.ExtrudeGeometry(stadium(length - 2 * inset, w * 0.55), { depth: 0.035 * r, bevelEnabled: false, curveSegments: 24 });
            const cover = mesh(THREE, coverGeo, 'darkAnodized');
            cover.position.set(inset, 0, side > 0 ? thickness / 2 - 0.005 * r : -thickness / 2 - 0.03 * r);
            group.add(cover);
        }
    }
    return group;
}

// Cast base pedestal along +Y, height returned in userData.height
export async function pedestal(THREE, r) {
    const height = 0.55 * r;
    const group = new THREE.Group();
    group.add(mesh(THREE, lathe(THREE, [[0, 0], [2.0 * r, 0], [2.0 * r, 0.12 * r], [1.86 * r, 0.18 * r], [1.25 * r, 0.22 * r],
        [1.12 * r, height - 0.05 * r], [1.06 * r, height], [0, height]]), 'castIron'));
    const bolts = mesh(THREE, await boltCircle(THREE, 8, 1.62 * r, 0.09 * r, 0.06 * r, Math.PI / 8), 'steel', { noEdges: true });
    bolts.position.y = 0.18 * r;
    group.add(bolts);
    group.userData.height = height;
    return group;
}

// Linear axis: square guide sleeve (parent) and a spline shaft (child), both along +Y
export function guideSleeve(THREE, length, r, mat = 'anodized') {
    const group = new THREE.Group();
    const body = mesh(THREE, new THREE.BoxGeometry(1.5 * r, length, 1.5 * r), mat);
    group.add(body);
    for (const x of [-0.8 * r, 0.8 * r]) {
        const rail = mesh(THREE, new THREE.BoxGeometry(0.12 * r, length * 0.92, 0.5 * r), 'darkAnodized');
        rail.position.x = x;
        group.add(rail);
    }
    return group;
}

export function splineShaft(THREE, length, r) {
    const group = new THREE.Group();
    const shaft = mesh(THREE, new THREE.CylinderGeometry(0.36 * r, 0.36 * r, length, 40), 'machined');
    shaft.position.y = length / 2;
    group.add(shaft);
    const stop = mesh(THREE, new THREE.CylinderGeometry(0.55 * r, 0.55 * r, 0.12 * r, 40), 'darkAnodized');
    stop.position.y = length - 0.06 * r;
    group.add(stop);
    return group;
}

// ISO flange + parallel gripper along +Y (fingers point to +Y)
export function gripper(THREE, r) {
    const group = new THREE.Group();
    const flange = mesh(THREE, new THREE.CylinderGeometry(0.62 * r, 0.62 * r, 0.1 * r, SEGMENTS), 'machined');
    flange.position.y = 0.05 * r;
    group.add(flange);
    const body = mesh(THREE, new THREE.BoxGeometry(1.5 * r, 0.7 * r, 0.8 * r), 'darkAnodized');
    body.position.y = 0.1 * r + 0.35 * r;
    group.add(body);
    for (const side of [-1, 1]) {
        const finger = mesh(THREE, new THREE.BoxGeometry(0.2 * r, 1.05 * r, 0.55 * r), 'aluminium');
        finger.position.set(side * 0.45 * r, 0.8 * r + 0.52 * r, 0);
        group.add(finger);
        const pad = mesh(THREE, new THREE.BoxGeometry(0.06 * r, 0.6 * r, 0.45 * r), 'rubber', { noEdges: true });
        pad.position.set(side * 0.32 * r, 0.8 * r + 0.75 * r, 0);
        group.add(pad);
    }
    return group;
}

// ------------------------------------------------------------------ URDF primitives
export function primitive(THREE, geometry) {
    switch (geometry.type) {
        case 'box':
            return mesh(THREE, new THREE.BoxGeometry(...geometry.size), null);
        case 'cylinder': {
            const g = new THREE.CylinderGeometry(geometry.radius, geometry.radius, geometry.length, 48);
            g.rotateX(Math.PI / 2);            // URDF cylinders run along z
            return mesh(THREE, g, null);
        }
        case 'sphere':
            return mesh(THREE, new THREE.SphereGeometry(geometry.radius, 40, 20), null);
        default:
            return null;
    }
}

// Aluminium extrusion beam (T-slot profile) from y = 0 to y = length, square side `size`
export function extrusionBeam(THREE, length, size, mat = 'aluminium') {
    const s = size / 2;
    const slot = size * 0.13;
    const depth = size * 0.2;
    const pts = [];
    // square outline with a slot in the middle of each side (counter-clockwise)
    const side = (ax, ay, bx, by, nx, ny) => {
        const mx = (ax + bx) / 2;
        const my = (ay + by) / 2;
        const tx = (bx - ax) / (2 * s);
        const ty = (by - ay) / (2 * s);
        pts.push([ax, ay], [mx - tx * slot, my - ty * slot], [mx - tx * slot - nx * depth, my - ty * slot - ny * depth],
            [mx + tx * slot - nx * depth, my + ty * slot - ny * depth], [mx + tx * slot, my + ty * slot]);
    };
    side(-s, -s, s, -s, 0, -1);
    side(s, -s, s, s, 1, 0);
    side(s, s, -s, s, 0, 1);
    side(-s, s, -s, -s, -1, 0);
    const shape = new THREE.Shape();
    shape.moveTo(...pts[0]);
    pts.slice(1).forEach(p => shape.lineTo(...p));
    shape.closePath();
    const hole = new THREE.Path();
    hole.absarc(0, 0, size * 0.12, 0, Math.PI * 2, true);
    shape.holes.push(hole);
    const geometry = new THREE.ExtrudeGeometry(shape, { depth: length, bevelEnabled: false, curveSegments: 16 });
    geometry.rotateX(-Math.PI / 2);         // extrusion 0..length along +Z -> 0..length along +Y
    const group = new THREE.Group();
    group.add(mesh(THREE, geometry, mat));
    for (const y of [0, length - 0.03 * size]) {
        const cap = mesh(THREE, new THREE.BoxGeometry(size * 1.02, 0.03 * size, size * 1.02), 'darkAnodized');
        cap.position.y = y + 0.015 * size;
        group.add(cap);
    }
    return group;
}

// Linear axis carriage block (centred on y = 0)
export function carriage(THREE, r, mat = 'anodized') {
    const group = new THREE.Group();
    group.add(mesh(THREE, new THREE.BoxGeometry(2.0 * r, 1.8 * r, 1.3 * r), mat));
    const top = mesh(THREE, new THREE.BoxGeometry(1.7 * r, 1.5 * r, 0.12 * r), 'machined');
    top.position.z = 0.71 * r;
    group.add(top);
    return group;
}

// Fixed joint: a compact adapter block with a flange
export function adapterBlock(THREE, r, mat = 'darkAnodized') {
    const group = new THREE.Group();
    group.add(mesh(THREE, new THREE.BoxGeometry(1.25 * r, 1.25 * r, 1.25 * r), mat));
    const flange = mesh(THREE, new THREE.CylinderGeometry(0.7 * r, 0.7 * r, 0.12 * r, SEGMENTS), 'machined');
    flange.position.y = 0.68 * r;
    group.add(flange);
    return group;
}

// ------------------------------------------------------------------ bases (local +Y = base z)
export function floorPlate(THREE, r) {
    const group = new THREE.Group();
    const plate = mesh(THREE, new THREE.BoxGeometry(4.2 * r, 0.22 * r, 4.2 * r), 'castIron');
    plate.position.y = 0.11 * r;
    group.add(plate);
    for (const [x, z] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
        const bolt = mesh(THREE, new THREE.CylinderGeometry(0.12 * r, 0.12 * r, 0.08 * r, 6), 'steel', { noEdges: true });
        bolt.position.set(x * 1.7 * r, 0.26 * r, z * 1.7 * r);
        group.add(bolt);
    }
    group.userData.height = 0.22 * r;
    return group;
}

export function mountPanel(THREE, size) {
    const panel = mesh(THREE, new THREE.BoxGeometry(size, 0.02, size), 'plastic');
    panel.position.y = -0.011;
    return panel;
}

// ------------------------------------------------------------------ end effectors (local +Y = tool axis, 0 -> L)
function cyl(THREE, r0, r1, y0, y1, mat, segments = SEGMENTS) {
    const m = mesh(THREE, new THREE.CylinderGeometry(r1, r0, Math.max(1e-4, y1 - y0), segments), mat);
    m.position.y = (y0 + y1) / 2;
    return m;
}

function box(THREE, sx, y0, y1, sz, mat, x = 0, z = 0) {
    const m = mesh(THREE, new THREE.BoxGeometry(sx, Math.max(1e-4, y1 - y0), sz), mat);
    m.position.set(x, (y0 + y1) / 2, z);
    return m;
}

export function endEffectorBody(THREE, type, r, L, mats = {}) {
    const group = new THREE.Group();
    const body = mats.body || 'darkAnodized';
    group.add(cyl(THREE, 0.62 * r, 0.62 * r, 0, 0.1 * r, 'machined'));           // ISO flange
    const base = Math.max(0.12 * r, L * 0.5);
    switch (type) {
        case 'gripper2':
            group.add(box(THREE, 1.9 * r, 0.1 * r, base, 0.9 * r, body));
            group.add(box(THREE, 2.1 * r, base - 0.12 * r, base, 0.5 * r, 'machined'));    // finger guide
            break;
        case 'gripper3':
            group.add(cyl(THREE, 0.95 * r, 0.95 * r, 0.1 * r, base, body));
            group.add(cyl(THREE, 1.05 * r, 1.05 * r, base - 0.1 * r, base, 'machined'));
            break;
        case 'vacuum':
            group.add(cyl(THREE, 0.42 * r, 0.42 * r, 0.1 * r, 0.25 * L, body));
            group.add(cyl(THREE, 0.16 * r, 0.16 * r, 0.25 * L, 0.62 * L, 'steel'));
            for (let k = 0; k < 3; k++) {
                const y = 0.62 * L + k * 0.07 * L;
                group.add(cyl(THREE, 0.34 * r, 0.42 * r, y, y + 0.05 * L, 'rubber'));
            }
            group.add(mesh(THREE, lathe(THREE, [[0, 0.83 * L], [0.3 * r, 0.83 * L], [0.78 * r, L], [0.7 * r, L], [0, L * 0.99]]), 'rubber'));
            break;
        case 'magnet':
            group.add(cyl(THREE, 0.32 * r, 0.32 * r, 0.1 * r, 0.42 * L, 'steel'));
            group.add(cyl(THREE, 1.15 * r, 1.15 * r, 0.42 * L, L, 'castIron'));
            group.add(cyl(THREE, 1.17 * r, 1.17 * r, 0.6 * L, 0.72 * L, 'paint:red:matte'));
            break;
        case 'torch':
            group.add(cyl(THREE, 0.5 * r, 0.5 * r, 0.1 * r, 0.45 * L, 'rubber'));
            group.add(cyl(THREE, 0.34 * r, 0.24 * r, 0.45 * L, 0.82 * L, 'steel'));
            group.add(cyl(THREE, 0.24 * r, 0.1 * r, 0.82 * L, L, 'paint:orange:metal'));
            break;
        case 'spindle':
            group.add(cyl(THREE, 0.92 * r, 0.92 * r, 0.1 * r, 0.55 * L, mats.body && mats.body !== 'darkAnodized' ? body : 'paint:white:gloss'));
            group.add(cyl(THREE, 0.94 * r, 0.94 * r, 0.42 * L, 0.47 * L, 'darkAnodized'));
            group.add(cyl(THREE, 0.42 * r, 0.16 * r, 0.55 * L, 0.7 * L, 'steel'));
            group.add(cyl(THREE, 0.06 * r, 0.06 * r, 0.7 * L, L * 0.97, 'machined', 16));
            group.add(cyl(THREE, 0.06 * r, 0.005 * r, L * 0.97, L, 'machined', 16));
            break;
        case 'pen':
            group.add(cyl(THREE, 0.55 * r, 0.55 * r, 0.1 * r, 0.32 * L, body));
            group.add(cyl(THREE, 0.17 * r, 0.17 * r, 0.12 * L, 0.88 * L, 'paint:blue:gloss', 24));
            group.add(cyl(THREE, 0.17 * r, 0.03 * r, 0.88 * L, L, 'rubber', 24));
            break;
        case 'camera':
            group.add(box(THREE, 0.9 * r, 0.1 * r, 0.22 * L, 0.9 * r, 'machined'));
            group.add(box(THREE, 1.7 * r, 0.22 * L, 0.72 * L, 1.15 * r, body));
            group.add(cyl(THREE, 0.42 * r, 0.42 * r, 0.72 * L, 0.97 * L, 'rubber'));
            group.add(cyl(THREE, 0.32 * r, 0.32 * r, 0.97 * L, L, 'paint:teal:gloss'));
            break;
        default:
            break;
    }
    return group;
}

// One gripper finger in its own link frame: local +Y = tool axis, +X = opening direction
export function gripperFinger(THREE, r, length, three = false) {
    const group = new THREE.Group();
    const t = three ? 0.22 * r : 0.2 * r;
    group.add(box(THREE, t, 0, length, three ? 0.42 * r : 0.6 * r, 'aluminium', t / 2));
    group.add(box(THREE, 0.06 * r, length * 0.45, length * 0.97, three ? 0.32 * r : 0.48 * r, 'rubber', -0.03 * r));
    return group;
}

// ------------------------------------------------------------------ D-H robot -> parts per link
const MM = 0.001;

function v3(THREE, a) {
    return new THREE.Vector3(a[0], a[1], a[2]);
}

// Matrix placing a part's local +Y on `axis` at `origin` (x hint optional)
export function alongY(THREE, origin, axis, xHint) {
    const y = axis.clone().normalize();
    let x = xHint ? xHint.clone() : (Math.abs(y.z) < 0.9 ? new THREE.Vector3(0, 0, 1) : new THREE.Vector3(1, 0, 0));
    x.sub(y.clone().multiplyScalar(x.dot(y)));
    if (x.lengthSq() < 1e-10) x = Math.abs(y.x) < 0.9 ? new THREE.Vector3(1, 0, 0) : new THREE.Vector3(0, 1, 0);
    x.sub(y.clone().multiplyScalar(x.dot(y))).normalize();
    const z = new THREE.Vector3().crossVectors(x, y).normalize();
    return new THREE.Matrix4().makeBasis(x, y, z).setPosition(origin);
}

function basisXZ(THREE, origin, xDir, zDir) {
    const x = xDir.clone().normalize();
    const z = zDir.clone().sub(x.clone().multiplyScalar(zDir.dot(x))).normalize();
    const y = new THREE.Vector3().crossVectors(z, x).normalize();
    return new THREE.Matrix4().makeBasis(x, y, z).setPosition(origin);
}

export function dhRadius(model, index) {
    const fk = forwardKinematics({ ...model, base: undefined }, model.joints.map(() => 0));
    const reach = Math.max(200, ...fk.frames.map(T => Math.hypot(T[0][3], T[1][3], T[2][3]))) * MM;
    const r0 = Math.min(0.085, Math.max(0.022, reach * 0.08));
    return r0 * Math.max(0.5, 1 - 0.1 * index);
}

// Paint keys from the robot's style and a joint's own colour
export function styleKeys(model, joint) {
    const style = model.style || {};
    const finish = style.finish || 'metal';
    const housingColour = joint?.style?.color || style.housing || 'blue';
    const linkColour = joint?.style?.linkColor || style.link || 'silver';
    return {
        housing: `paint:${housingColour}:${finish}`,
        link: linkColour === 'silver' ? 'aluminium' : `paint:${linkColour}:${finish}`,
        tool: style.tool ? `paint:${style.tool}:${finish}` : 'darkAnodized',
    };
}

export function linearStyle(model, joint) {
    return joint?.style?.linear || (model.kind === 'scara' ? 'quill' : 'rail');
}

// Returns Map(linkName -> [{object, matrix}]) with matrices in the LINK frame.
// frameZero(linkName) -> THREE.Matrix4: the link's world frame at the zero pose (from the description FK)
export async function buildDhParts(THREE, model, frameZero) {
    const n = model.joints.length;
    const fk = forwardKinematics(model, model.joints.map(() => 0));
    const frames = fk.frames.map(T => new THREE.Matrix4().set(
        T[0][0], T[0][1], T[0][2], T[0][3] * MM, T[1][0], T[1][1], T[1][2], T[1][3] * MM,
        T[2][0], T[2][1], T[2][2], T[2][3] * MM, 0, 0, 0, 1));
    const originOf = m => new THREE.Vector3().setFromMatrixPosition(m);
    const zOf = m => new THREE.Vector3().setFromMatrixColumn(m, 2).normalize();
    const xOf = m => new THREE.Vector3().setFromMatrixColumn(m, 0).normalize();
    const knees = fk.knees.map(k => v3(THREE, k).multiplyScalar(MM));
    const linkName = k => (k === 0 ? 'base_link' : `link_${k}`);
    const parts = new Map();
    const put = (name, object, worldMatrix) => {
        const frame = frameZero(name);
        if (!frame) return;
        const local = frame.clone().invert().multiply(worldMatrix);
        if (!parts.has(name)) parts.set(name, []);
        parts.get(name).push({ object, matrix: local });
    };
    const size = i => model.joints[i]?.style?.size || 1;
    const radius = i => dhRadius(model, i) * size(i);
    const base = baseOf(model);
    const B = frames[0];
    const baseOrigin = originOf(B);
    const baseZ = zOf(B);

    // ---- base
    const r0 = dhRadius(model, 0);
    let pedestalTop = 0;
    if (base.type === 'pedestal' || base.type === 'riser') {
        const p = await pedestal(THREE, r0);
        put('base_link', p, alongY(THREE, baseOrigin, baseZ, xOf(B)));
        pedestalTop = p.userData.height;
    } else if (base.type === 'plate') {
        const p = floorPlate(THREE, r0);
        put('base_link', p, alongY(THREE, baseOrigin, baseZ, xOf(B)));
        pedestalTop = p.userData.height;
    }
    if (base.type === 'riser' && base.mount === 'floor' && base.height * MM > 0.02) {
        const drop = base.height * MM;
        const foot = baseOrigin.clone().addScaledVector(baseZ, -drop);
        put('base_link', column(THREE, drop, 1.15 * r0, 'castIron'), alongY(THREE, foot, baseZ, xOf(B)));
        put('base_link', floorPlate(THREE, r0 * 1.2), alongY(THREE, foot, baseZ, xOf(B)));
    }
    if (base.mount !== 'floor') {
        put('base_link', mountPanel(THREE, Math.max(0.35, r0 * 12)), alongY(THREE, baseOrigin, baseZ, xOf(B)));
    }

    // ---- yokes: the last rotary joint carries the tool on its own axis (d = a = 0), e.g. a
    // pan-tilt head. A housing there would swallow the tool, so it becomes a U-yoke.
    const tool = toolOf(model);
    const yokes = model.joints.map((joint, i) => i === n - 1 && (joint.type === 'R' || joint.type === 'C')
        && tool.type !== 'flange' && Math.abs(joint.d) < 1e-6 && Math.abs(joint.a) < 1e-6);
    const yokeDrop = i => 1.45 * radius(i) + 0.28 * radius(i);

    // ---- joints and links
    const housings = [];      // {center, r}
    for (let i = 0; i < n; i++) {
        const joint = model.joints[i];
        const keys = styleKeys(model, joint);
        const prev = frames[i];
        const o = originOf(prev);
        const axis = zOf(prev);
        const next = originOf(frames[i + 1]);
        const knee = knees[i];
        const r = radius(i);
        const parent = linkName(i);
        const child = linkName(i + 1);
        const toNext = (knee.distanceTo(o) > 1e-6 ? knee : next).clone().sub(o);
        const side = toNext.dot(axis) < -1e-9 ? -1 : 1;
        const outAxis = axis.clone().multiplyScalar(side);

        let shift = 0;
        if (i === 0 && o.distanceTo(baseOrigin) < 1e-6) shift = (pedestalTop + r) * (axis.dot(baseZ) * side >= 0 ? 1 : -1);
        const previous = housings[i - 1];
        if (previous && previous.center.distanceTo(o) < previous.r + r) {
            const clearance = previous.r + r + 0.12 * r;
            const along = toNext.dot(outAxis);
            shift = Math.min(clearance, along > 0.4 * r ? along - 0.2 * r : clearance);
        }
        const center = o.clone().addScaledVector(outAxis, shift);
        let startOffset = 0;       // where the child's "d" part may start, measured from o along the axis

        if (joint.type === 'P') {
            const style = linearStyle(model, joint);
            const lo = Math.min(joint.min, joint.max) * MM;
            const hi = Math.max(joint.min, joint.max) * MM;
            const stroke = Math.max(0.02, hi - lo);
            if (style === 'quill') {
                put(parent, guideSleeve(THREE, 2.4 * r, r, keys.housing), alongY(THREE, o, axis, xOf(prev)));
                put(child, splineShaft(THREE, stroke + 2.4 * r, r), alongY(THREE, o.clone().addScaledVector(axis, 0.3 * r), axis.clone().negate(), xOf(prev)));
                startOffset = 1.2 * r;
            } else if (style === 'telescopic') {
                const barrelLen = stroke + 0.8 * r;
                put(parent, column(THREE, barrelLen, 0.7 * r, keys.housing), alongY(THREE, o.clone().addScaledVector(axis, lo - barrelLen + 0.2 * r), axis));
                put(child, column(THREE, stroke + 0.6 * r, 0.42 * r, 'machined'), alongY(THREE, o.clone().addScaledVector(axis, -(stroke + 0.4 * r)), axis));
                startOffset = 0.25 * r;
            } else {
                // linear guide: extrusion rail beside the axis, carriage on the moving link
                let sideDir = xOf(prev);
                if (Math.abs(sideDir.dot(axis)) > 0.9) sideDir = new THREE.Vector3(0, 0, 1);
                sideDir.sub(axis.clone().multiplyScalar(sideDir.dot(axis))).normalize().negate();
                const railOffset = 1.25 * r;
                let railLow = lo - 1.2 * r;
                const railHigh = hi + 1.2 * r;
                // never into the base / floor: a rail standing on the base starts on top of it
                if (i === 0 && axis.dot(baseZ) > 0.99) {
                    const floorLevel = pedestalTop - o.clone().sub(baseOrigin).dot(baseZ);
                    railLow = Math.max(railLow, Math.min(floorLevel, lo));
                }
                const railStart = o.clone().addScaledVector(axis, railLow).addScaledVector(sideDir, railOffset);
                put(parent, extrusionBeam(THREE, Math.max(0.02, railHigh - railLow), 1.1 * r, keys.link), alongY(THREE, railStart, axis, sideDir));
                put(child, carriage(THREE, r, keys.housing), alongY(THREE, o.clone().addScaledVector(sideDir, railOffset * 0.45), axis, new THREE.Vector3().crossVectors(axis, sideDir)));
                startOffset = 0.9 * r;
            }
            housings.push({ center: o, r });
        } else if (joint.type === 'F') {
            put(parent, adapterBlock(THREE, r * 0.8), alongY(THREE, center, outAxis, xOf(prev)));
            housings.push({ center, r: r * 0.7 });
            startOffset = Math.max(0, shift) + 0.6 * r;
        } else if (yokes[i]) {
            // bridge side = toward where the parent link arrives (previous knee / origin)
            const from = i > 0 ? (knees[i - 1].distanceTo(o) > 1e-6 ? knees[i - 1] : originOf(frames[i - 1])) : baseOrigin;
            let toward = from.clone().sub(o);
            toward.sub(axis.clone().multiplyScalar(toward.dot(axis)));
            if (toward.lengthSq() < 1e-10) {
                toward = baseZ.clone().negate().sub(axis.clone().multiplyScalar(-baseZ.dot(axis)));
            }
            if (toward.lengthSq() < 1e-10) toward = xOf(prev);
            const gap = 1.05 * r;
            put(parent, await yokeFrame(THREE, r, gap, 1.45 * r, keys.housing, keys.link), alongY(THREE, o, axis, toward.normalize()));
            put(child, trunnion(THREE, r, gap), alongY(THREE, o, axis, toward));
            housings.push({ center: o, r: 0.5 * r });
            startOffset = 0;
        } else {
            put(parent, await motorHousing(THREE, r, keys.housing, joint.type === 'C'), alongY(THREE, center, outAxis, xOf(prev)));
            put(child, await outputFlange(THREE, r), alongY(THREE, center.clone().addScaledVector(outAxis, r), outAxis, xOf(prev)));
            housings.push({ center, r });
            startOffset = Math.max(0, shift) + 0.95 * r;
        }

        // "d" segment along the joint axis
        const linkStyle = joint.style?.link || 'auto';
        const segR = 0.66 * r;
        const dLen = knee.distanceTo(o);
        if (dLen > 0.4 * r) {
            const dDir = knee.clone().sub(o).normalize();
            const start = dDir.dot(outAxis) > 0 ? startOffset : (joint.type === 'P' ? startOffset : 0.95 * r);
            const nextJoint = model.joints[i + 1];
            const meets = knee.distanceTo(next) < 1e-6;
            const nextHousing = yokes[i + 1] && meets ? yokeDrop(i + 1)
                : nextJoint && nextJoint.type !== 'P' && meets ? radius(i + 1) * 0.6 : 0;
            const length = dLen - start - nextHousing;
            if (length > 0.15 * r) {
                const at = alongY(THREE, o.clone().addScaledVector(dDir, start), dDir, xOf(prev));
                put(child, linkStyle === 'beam' ? extrusionBeam(THREE, length, 1.3 * segR, keys.link) : column(THREE, length, segR, keys.link), at);
            }
        }
        // "a" segment across the joint axis
        const aLen = next.distanceTo(knee) - (yokes[i + 1] ? yokeDrop(i + 1) : 0);
        if (aLen > 0.4 * r) {
            const aDir = next.clone().sub(knee).normalize();
            const plateR = Math.max(radius(Math.min(i + 1, n - 1)), r * 0.85);
            if (linkStyle === 'beam') {
                put(child, extrusionBeam(THREE, aLen, 1.3 * segR, keys.link), alongY(THREE, knee, aDir, axis));
            } else if (linkStyle === 'tube') {
                put(child, column(THREE, aLen, segR, keys.link), alongY(THREE, knee, aDir, axis));
            } else {
                put(child, linkPlate(THREE, aLen, plateR, Math.min(1.1 * r, r), keys.link), basisXZ(THREE, knee, aDir, axis));
            }
        }
    }

    // ---- end effector: body on tool0, fingers on their own links
    const toolFrame = frames[n];
    const rt = dhRadius(model, Math.max(0, n - 1)) * 0.85;
    const L = Math.max(tool.length * MM, 0.02);
    const zT = zOf(toolFrame);
    const xT = xOf(toolFrame);
    const keys = styleKeys(model, null);
    put('tool0', endEffectorBody(THREE, tool.type, rt, L, { body: keys.tool }), alongY(THREE, originOf(toolFrame), zT, xT));
    for (const link of ['ee_finger_1', 'ee_finger_2', 'ee_finger_3']) {
        const F = frameZero(link);
        if (!F) continue;
        const fOrigin = originOf(F);
        const radial = fOrigin.clone().sub(originOf(toolFrame));
        radial.sub(zT.clone().multiplyScalar(radial.dot(zT)));
        const length = Math.max(0.01, L - fOrigin.clone().sub(originOf(toolFrame)).dot(zT));
        put(link, gripperFinger(THREE, rt, length, tool.type === 'gripper3'), alongY(THREE, fOrigin, zT, radial.lengthSq() > 1e-12 ? radial : xT));
    }
    return parts;
}
