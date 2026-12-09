// Node test for frontend/js/lab-analysis.js:  node tests/lab_analysis.test.mjs
import assert from 'node:assert/strict';
import {
    median, linearFit, encoderCompare, trackingStats, compareHints, toCsv, sustainableRate,
} from '../frontend/js/lab-analysis.js';

const DEG = Math.PI / 180;
const close = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b}`);

// Joint behind a gearbox with play: the joint only moves once the motor side has taken up the gap
function backlashRun({ backlash = 0.6 * DEG, amplitude = 30 * DEG, period = 2, seconds = 8, hz = 100, scale = 1, drift = 0 }) {
    const t = [];
    const mpos = [];
    const jpos = [];
    let joint = 0;
    for (let i = 0; i <= seconds * hz; i++) {
        const time = i / hz;
        const motor = amplitude * Math.sin((2 * Math.PI * time) / period);
        if (motor - joint > backlash / 2) joint = motor - backlash / 2;
        if (joint - motor > backlash / 2) joint = motor + backlash / 2;
        t.push(time);
        // the motor side reads `scale` x the true joint angle (wrong gear ratio) and may drift (slip)
        mpos.push(motor * scale + drift * time);
        jpos.push(joint);
    }
    return { t, mpos, jpos };
}

// 1. helpers
assert.equal(median([3, 1, 2]), 2);
assert.equal(median([4, 1, 3, 2]), 2.5);
assert.equal(median([null, NaN]), null);
const fit = linearFit([0, 1, 2, 3], [1, 3, 5, 7]);
close(fit.slope, 2, 1e-12, 'slope');
close(fit.intercept, 1, 1e-12, 'intercept');
close(fit.r2, 1, 1e-12, 'r2');
assert.equal(linearFit([1, 1], [2, 3]), null);

// 2. backlash of 0.6 deg is measured from the direction reversals
let stats = encoderCompare(backlashRun({}));
assert.ok(stats.n > 700);
close(stats.backlash, 0.6 * DEG, 0.02 * DEG, 'backlash');
close(stats.mean, 0, 0.05 * DEG, 'no mean offset');
assert.ok(stats.reversals >= 6, `reversals ${stats.reversals}`);
assert.ok(Math.abs(stats.drift) < 0.01 * DEG, 'no drift');
assert.ok(stats.gearSuggested === null, 'no gear given');
assert.ok(compareHints(stats)[0].includes('0.60'), compareHints(stats)[0]);

// 3. gear-ratio error: the motor side reads 2 % too much -> suggested gear 10 x 1.02
stats = encoderCompare({ ...backlashRun({ scale: 1.02 }), gear: 10 });
close(stats.scale, 0.02, 0.002, 'scale');
close(stats.gearSuggested, 10.2, 0.02, 'suggested gear');
close(stats.backlash, 0.6 * DEG, 0.05 * DEG, 'backlash with scale error');
assert.ok(compareHints(stats).some(h => h.includes('gear ratio')));

// 3b. encoder delay (joint encoder read 20 ms late) must not look like a gear error
{
    const run = backlashRun({});
    const lagged = run.jpos.map((_, i) => run.jpos[Math.max(0, i - 2)]);
    const lagStats = encoderCompare({ t: run.t, mpos: run.mpos, jpos: lagged, gear: 5 });
    assert.ok(Math.abs(lagStats.scale) < 0.005, `lag leaked into the gear check: ${lagStats.scale}`);
    assert.ok(!compareHints(lagStats).some(h => h.includes('gear ratio')));
}

// 4. slip / missed steps: the difference drifts 0.5 deg/s
stats = encoderCompare(backlashRun({ drift: 0.5 * DEG }));
close(stats.drift, 0.5 * DEG, 0.02 * DEG, 'drift');
assert.ok(compareHints(stats, { localStepperOpenLoop: true }).some(h => h.includes('missing steps')));

// 5. one direction only: no backlash estimate, a clear hint
const oneWay = { t: [], mpos: [], jpos: [] };
for (let i = 0; i < 200; i++) {
    oneWay.t.push(i / 100);
    oneWay.mpos.push(i * 0.01);
    oneWay.jpos.push(i * 0.01 - 0.003);
}
stats = encoderCompare(oneWay);
assert.equal(stats.backlash, null);
close(stats.mean, 0.003, 1e-9, 'constant offset');
assert.ok(compareHints(stats)[0].includes('both directions'));

// 6. missing values are skipped; too few samples -> empty result
stats = encoderCompare({ t: [0, 1, 2], mpos: [0, null, 1], jpos: [0, 0, null] });
assert.equal(stats.n, 1);
assert.equal(stats.rms, null);
assert.ok(compareHints(stats)[0].includes('Move the joint'));

// 7. tracking error
const track = trackingStats([1, 1, 1, null], [0.9, 1.1, 1.0, 5]);
assert.equal(track.n, 3);
close(track.rms, Math.sqrt((0.01 + 0.01) / 3), 1e-12, 'rms');
close(track.maxAbs, 0.1, 1e-12, 'max');

// 8. CSV and telemetry rate
assert.equal(toCsv(['a', 'b'], [[1, null], [NaN, 'x']]), 'a,b\n1,\n,x\n');
assert.equal(sustainableRate(115200, 6), 10);   // 9 values per joint row: 115200 baud is slow for 6 joints
assert.equal(sustainableRate(921600, 6), 100);
assert.equal(sustainableRate(921600, 1), 200);

console.log('lab-analysis tests passed');
