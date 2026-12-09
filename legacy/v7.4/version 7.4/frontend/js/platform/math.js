// Rigid-body math shared by the robot platform (no DOM, no Three.js).
// 4x4 homogeneous transforms are row-major nested arrays, like kinematics.js:
//   T[r][c], translation in column 3. Lengths in metres, angles in radians (URDF units).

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

export function chain(...matrices) {
    return matrices.reduce((acc, m) => multiply(acc, m), identity());
}

export function translation([x, y, z]) {
    return [
        [1, 0, 0, x],
        [0, 1, 0, y],
        [0, 0, 1, z],
        [0, 0, 0, 1],
    ];
}

// Rotation of `angle` about a unit axis (Rodrigues)
export function axisAngle(axis, angle) {
    const [x, y, z] = normalize(axis);
    const c = Math.cos(angle);
    const s = Math.sin(angle);
    const t = 1 - c;
    return [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0],
        [0, 0, 0, 1],
    ];
}

export const rotX = a => axisAngle([1, 0, 0], a);
export const rotY = a => axisAngle([0, 1, 0], a);
export const rotZ = a => axisAngle([0, 0, 1], a);

// URDF origin: translation xyz, then fixed-axis roll-pitch-yaw  R = Rz(yaw) Ry(pitch) Rx(roll)
export function fromXyzRpy(xyz = [0, 0, 0], rpy = [0, 0, 0]) {
    return chain(translation(xyz), rotZ(rpy[2]), rotY(rpy[1]), rotX(rpy[0]));
}

export function toXyzRpy(T) {
    const xyz = [T[0][3], T[1][3], T[2][3]];
    const sy = -T[2][0];
    let roll;
    let pitch;
    let yaw;
    if (Math.abs(sy) > 1 - 1e-9) {
        // gimbal lock: pitch = +/-90 deg, put everything into yaw
        pitch = Math.sign(sy) * Math.PI / 2;
        roll = 0;
        yaw = Math.atan2(-T[0][1], T[1][1]);
    } else {
        pitch = Math.asin(Math.max(-1, Math.min(1, sy)));
        roll = Math.atan2(T[2][1], T[2][2]);
        yaw = Math.atan2(T[1][0], T[0][0]);
    }
    return { xyz: xyz.map(clean), rpy: [roll, pitch, yaw].map(clean) };
}

// Standard Denavit-Hartenberg link transform
export function dh(theta, d, a, alpha) {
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

export function invertRigid(T) {
    const R = [[T[0][0], T[1][0], T[2][0]], [T[0][1], T[1][1], T[2][1]], [T[0][2], T[1][2], T[2][2]]];
    const p = [T[0][3], T[1][3], T[2][3]];
    const t = R.map(row => -(row[0] * p[0] + row[1] * p[1] + row[2] * p[2]));
    return [
        [R[0][0], R[0][1], R[0][2], t[0]],
        [R[1][0], R[1][1], R[1][2], t[1]],
        [R[2][0], R[2][1], R[2][2], t[2]],
        [0, 0, 0, 1],
    ];
}

export const position = T => [T[0][3], T[1][3], T[2][3]];
export const column = (T, c) => [T[0][c], T[1][c], T[2][c]];

export function transformPoint(T, p) {
    return [0, 1, 2].map(r => T[r][0] * p[0] + T[r][1] * p[1] + T[r][2] * p[2] + T[r][3]);
}

export function rotateVector(T, v) {
    return [0, 1, 2].map(r => T[r][0] * v[0] + T[r][1] * v[1] + T[r][2] * v[2]);
}

// Orientation error as a rotation vector (axis x angle) that turns `current` into `target`
export function rotationError(target, current) {
    // R = Rt * Rc^T
    const R = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (let r = 0; r < 3; r++) {
        for (let c = 0; c < 3; c++) {
            R[r][c] = target[r][0] * current[c][0] + target[r][1] * current[c][1] + target[r][2] * current[c][2];
        }
    }
    const cosAngle = Math.max(-1, Math.min(1, (R[0][0] + R[1][1] + R[2][2] - 1) / 2));
    const angle = Math.acos(cosAngle);
    const v = [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]];
    if (angle < 1e-9) return [0, 0, 0];
    const s = Math.sin(angle);
    if (Math.abs(s) < 1e-6) {
        // ~180 deg: axis from the diagonal
        const axis = [Math.sqrt(Math.max(0, (R[0][0] + 1) / 2)), Math.sqrt(Math.max(0, (R[1][1] + 1) / 2)), Math.sqrt(Math.max(0, (R[2][2] + 1) / 2))];
        if (R[0][1] < 0) axis[1] = -axis[1];
        if (R[0][2] < 0) axis[2] = -axis[2];
        return scale(normalize(axis), angle);
    }
    return scale(v, angle / (2 * s));
}

export const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
export const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
export const norm = a => Math.hypot(a[0], a[1], a[2]);

export function normalize(a) {
    const n = norm(a);
    return n > 1e-12 ? [a[0] / n, a[1] / n, a[2] / n] : [0, 0, 1];
}

export function lerp(a, b, t) {
    return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
}

// Rotation matrix interpolation along the shortest arc (for linear moves)
export function slerpRotation(R0, R1, t) {
    const err = rotationError(R1, R0);
    const angle = norm(err);
    if (angle < 1e-9) return R0.map(row => row.slice());
    const S = axisAngle(err, angle * t);
    return [0, 1, 2].map(r => [0, 1, 2].map(c => S[r][0] * R0[0][c] + S[r][1] * R0[1][c] + S[r][2] * R0[2][c]));
}

function clean(v) {
    return Math.abs(v) < 1e-12 ? 0 : v;
}

// Solve A x = b (small dense systems, partial pivoting). Returns null when singular.
export function solveLinear(A, b) {
    const n = b.length;
    const M = A.map((row, i) => [...row, b[i]]);
    for (let col = 0; col < n; col++) {
        let pivot = col;
        for (let r = col + 1; r < n; r++) {
            if (Math.abs(M[r][col]) > Math.abs(M[pivot][col])) pivot = r;
        }
        if (Math.abs(M[pivot][col]) < 1e-14) return null;
        [M[col], M[pivot]] = [M[pivot], M[col]];
        for (let r = 0; r < n; r++) {
            if (r === col) continue;
            const f = M[r][col] / M[col][col];
            if (f === 0) continue;
            for (let c = col; c <= n; c++) M[r][c] -= f * M[col][c];
        }
    }
    return M.map((row, i) => row[n] / row[i]);
}
