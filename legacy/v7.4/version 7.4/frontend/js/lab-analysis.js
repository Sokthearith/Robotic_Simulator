// Motor lab analysis: pure functions (no DOM), tested in tests/lab_analysis.test.mjs.
//
// Encoder compare: a joint can report two positions, both as an angle at the joint:
//   motor side    mpos = motor encoder / gear ratio   (or counted steps of an open-loop stepper)
//   joint encoder jpos = encoder on the joint output, after the gearbox
// Their difference d = mpos - jpos shows what happens between the motor and the joint:
//   backlash / lost motion   d jumps by a fixed amount when the direction reverses
//   gear-ratio error         d grows in proportion to the joint angle
//   slip / missed steps      d drifts and does not come back
//   compliance (belt, flex)  d follows the load / acceleration
// All angles are radians, times seconds.

const finite = v => typeof v === 'number' && Number.isFinite(v);

export function median(values) {
    const sorted = values.filter(finite).sort((a, b) => a - b);
    if (!sorted.length) return null;
    const mid = Math.floor(sorted.length / 2);
    return sorted.length % 2 ? sorted[mid] : (sorted[mid - 1] + sorted[mid]) / 2;
}

export function linearFit(xs, ys) {
    let n = 0;
    let sx = 0;
    let sy = 0;
    let sxx = 0;
    let sxy = 0;
    let syy = 0;
    for (let i = 0; i < xs.length; i++) {
        const x = xs[i];
        const y = ys[i];
        if (!finite(x) || !finite(y)) continue;
        n += 1;
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
        syy += y * y;
    }
    if (n < 2) return null;
    const vx = sxx - (sx * sx) / n;
    if (vx <= 1e-15) return null;
    const slope = (sxy - (sx * sy) / n) / vx;
    const intercept = (sy - slope * sx) / n;
    const vy = syy - (sy * sy) / n;
    const r2 = vy > 1e-15 ? ((sxy - (sx * sy) / n) ** 2) / (vx * vy) : 1;
    return { slope, intercept, r2, n };
}

// Central-difference velocity of `values(t)`, k samples either side
export function velocity(t, values, k = 2) {
    const out = new Array(values.length).fill(null);
    for (let i = 0; i < values.length; i++) {
        const a = Math.max(0, i - k);
        const b = Math.min(values.length - 1, i + k);
        if (b <= a || !finite(values[a]) || !finite(values[b]) || !(t[b] > t[a])) continue;
        out[i] = (values[b] - values[a]) / (t[b] - t[a]);
    }
    return out;
}

/**
 * Compare the motor-side position with the joint encoder.
 * @param {{t:number[], mpos:(number|null)[], jpos:(number|null)[], gear?:number}} data
 */
export function encoderCompare({ t, mpos, jpos, gear = null }) {
    const T = [];
    const M = [];
    const J = [];
    for (let i = 0; i < t.length; i++) {
        if (finite(t[i]) && finite(mpos[i]) && finite(jpos[i])) {
            T.push(t[i]);
            M.push(mpos[i]);
            J.push(jpos[i]);
        }
    }
    const n = T.length;
    const result = {
        n, mean: null, rms: null, std: null, maxAbs: null, span: null,
        backlash: null, backlashSamples: { forward: 0, backward: 0 },
        drift: null, scale: null, gearSuggested: null, jointSpan: null,
        reversals: 0,
    };
    if (n < 5) return result;

    const diff = M.map((m, i) => m - J[i]);
    let sum = 0;
    let sumSq = 0;
    let maxAbs = 0;
    let lo = Infinity;
    let hi = -Infinity;
    diff.forEach(d => {
        sum += d;
        sumSq += d * d;
        maxAbs = Math.max(maxAbs, Math.abs(d));
        lo = Math.min(lo, d);
        hi = Math.max(hi, d);
    });
    result.mean = sum / n;
    result.rms = Math.sqrt(sumSq / n);
    result.std = Math.sqrt(Math.max(0, sumSq / n - result.mean ** 2));
    result.maxAbs = maxAbs;
    result.span = hi - lo;
    result.jointSpan = Math.max(...J) - Math.min(...J);

    // Direction of motion from the motor side (it moves first when the gearbox has play)
    const v = velocity(T, M);
    const vmax = Math.max(...v.filter(finite).map(Math.abs), 0);
    const threshold = Math.max(0.02, 0.08 * vmax);
    const forward = [];
    const backward = [];
    const direction = new Array(n).fill(0);
    let last = 0;
    v.forEach((value, i) => {
        if (!finite(value)) return;
        if (value > threshold) direction[i] = 1;
        if (value < -threshold) direction[i] = -1;
        if (direction[i] === 1) forward.push(diff[i]);
        if (direction[i] === -1) backward.push(diff[i]);
        if (direction[i] && last && direction[i] !== last) result.reversals += 1;
        if (direction[i]) last = direction[i];
    });
    result.backlashSamples = { forward: forward.length, backward: backward.length };
    let offsetForward = null;
    let offsetBackward = null;
    if (forward.length >= 5 && backward.length >= 5) {
        offsetForward = median(forward);
        offsetBackward = median(backward);
        result.backlash = offsetForward - offsetBackward;   // > 0: motor leads the joint in both directions
    }

    // Drift of the difference over time (slip, missed steps, encoder losing counts)
    const fitTime = linearFit(T, diff);
    result.drift = fitTime ? fitTime.slope : null;

    // Gear-ratio check. mpos = jpos * (true gear / configured gear)  =>  d grows with jpos.
    // Fit d = offset(direction) + scale * jpos + lag * velocity + compliance * acceleration on the
    // moving samples, so backlash (direction offset), encoder delay (velocity term) and inertia /
    // belt stretch (acceleration term - correlated with position in a back-and-forth move)
    // do not leak into the scale.
    if (result.jointSpan > 0.17) {
        const acc = velocity(T, v, 3);
        const moving = direction.map((dir, i) => !!dir && finite(v[i]) && finite(acc[i]));
        // A pure sine has acceleration = -w^2 x: then position and acceleration cannot be told
        // apart, so the acceleration term is only used when it is not collinear with the angle.
        const accFit = linearFit(J.filter((_, i) => moving[i]), acc.filter((_, i) => moving[i]));
        const useAcc = accFit !== null && accFit.r2 < 0.8;
        const rows = [];
        const targets = [];
        const twoSided = offsetForward !== null;
        direction.forEach((dir, i) => {
            if (!moving[i]) return;
            const tail = useAcc ? [J[i], v[i], acc[i]] : [J[i], v[i]];
            rows.push(twoSided ? [dir === 1 ? 1 : 0, dir === -1 ? 1 : 0, ...tail] : [1, ...tail]);
            targets.push(diff[i]);
        });
        const coef = rows.length >= 20 ? leastSquares(rows, targets) : null;
        if (coef) {
            const scale = coef[coef.length - (useAcc ? 3 : 2)];
            result.scale = scale;
            if (finite(gear) && gear !== 0) result.gearSuggested = gear * (1 + scale);
        }
    }
    return result;
}

// Ordinary least squares via the normal equations (small, well-conditioned problems only)
export function leastSquares(rows, targets) {
    const n = rows[0]?.length || 0;
    if (!n) return null;
    const a = Array.from({ length: n }, () => new Array(n + 1).fill(0));
    rows.forEach((row, k) => {
        for (let i = 0; i < n; i++) {
            for (let j = 0; j < n; j++) a[i][j] += row[i] * row[j];
            a[i][n] += row[i] * targets[k];
        }
    });
    for (let col = 0; col < n; col++) {
        let pivot = col;
        for (let r = col + 1; r < n; r++) {
            if (Math.abs(a[r][col]) > Math.abs(a[pivot][col])) pivot = r;
        }
        if (Math.abs(a[pivot][col]) < 1e-12) return null;
        [a[col], a[pivot]] = [a[pivot], a[col]];
        for (let r = 0; r < n; r++) {
            if (r === col) continue;
            const f = a[r][col] / a[col][col];
            for (let c = col; c <= n; c++) a[r][c] -= f * a[col][c];
        }
    }
    return a.map((row, i) => row[n] / row[i]);
}

// Position tracking error target - actual (only where both exist)
export function trackingStats(target, actual) {
    let n = 0;
    let sum = 0;
    let sumSq = 0;
    let maxAbs = 0;
    for (let i = 0; i < target.length; i++) {
        if (!finite(target[i]) || !finite(actual[i])) continue;
        const e = target[i] - actual[i];
        n += 1;
        sum += e;
        sumSq += e * e;
        maxAbs = Math.max(maxAbs, Math.abs(e));
    }
    if (!n) return { n: 0, mean: null, rms: null, maxAbs: null };
    return { n, mean: sum / n, rms: Math.sqrt(sumSq / n), maxAbs };
}

// Plain-language reading of encoderCompare(), angles shown in degrees
export function compareHints(stats, { localStepperOpenLoop = false } = {}) {
    const deg = v => (v * 180) / Math.PI;
    const hints = [];
    if (!stats || stats.n < 5) return ['Move the joint (a pattern with direction changes works best) to compare the two encoders.'];
    if (stats.backlash === null) {
        hints.push('Backlash: needs motion in both directions - run the back-and-forth pattern.');
    } else if (Math.abs(deg(stats.backlash)) < 0.05) {
        hints.push(`Backlash below 0.05° - the drive train is stiff.`);
    } else {
        hints.push(`Backlash / lost motion about ${Math.abs(deg(stats.backlash)).toFixed(2)}° at the joint.`);
    }
    if (stats.gearSuggested !== null && Math.abs(stats.scale) > 0.01) {
        hints.push(`The difference grows with the angle (${(stats.scale * 100).toFixed(1)} %): the gear ratio may be ${stats.gearSuggested.toFixed(3)} instead of the configured value.`);
    }
    if (stats.drift !== null && Math.abs(deg(stats.drift)) > 0.2 && stats.reversals >= 2) {
        hints.push(`The difference drifts ${deg(stats.drift).toFixed(2)}°/s: ${localStepperOpenLoop ? 'the stepper is missing steps' : 'something slips (belt, coupling set screw) or an encoder loses counts'}.`);
    }
    if (stats.backlash !== null && stats.std !== null && deg(stats.std) > 2 * Math.abs(deg(stats.backlash)) + 0.5) {
        hints.push('Large spread without a clear direction pattern: check encoder mounting, noise or the gear ratio.');
    }
    return hints;
}

export function toCsv(header, rows) {
    const cell = v => (v === null || v === undefined || (typeof v === 'number' && !Number.isFinite(v)) ? '' : String(v));
    return [header.join(','), ...rows.map(r => r.map(cell).join(','))].join('\n') + '\n';
}

// Telemetry rate the link can carry: ~10 bits per byte, about 70 bytes per joint per frame
export function sustainableRate(baud, joints, options = [10, 20, 50, 100, 200]) {
    const bytesPerFrame = 30 + 70 * Math.max(1, joints);
    const max = (0.7 * (baud || 115200)) / 10 / bytesPerFrame;
    let best = options[0];
    options.forEach(rate => {
        if (rate <= max) best = rate;
    });
    return best;
}
