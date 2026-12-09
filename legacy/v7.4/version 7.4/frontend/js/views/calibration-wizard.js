// Calibration wizard (#/calibrate?j=N): brings one joint at a time from "wired up" to
// "moving correctly" - wiring check, direction test, gear ratio, zero & limits, a careful
// automatic first tuning, and saving everything on the board (DCLabRobot 0.3.1: TEST_DIR,
// SET_CAL, ZERO with a value). Changes are applied live while you go; "Save" stores them.

import { esc, refreshIcons } from '../util.js';
import { encoderCompare, sustainableRate } from '../lab-analysis.js';
import {
    STEPS, jointInfo, driverLabel, stepApplies, testTravel, analyzeDirection, analyzeClosedLoopMove, visualFix,
    gearFromMeasurement, limitsFrom, autoTuneStep, TUNE_MAX_ITERATIONS, calibrationSnippet, calibrationChanges,
    responseScore,
} from '../calibration.js';
import { announceCalibrated } from '../joint-bus.js';

const DEG = Math.PI / 180;
const PROGRESS_KEY = 'dclab-calibration-v1';
const finite = v => typeof v === 'number' && Number.isFinite(v);
const fmt = (v, digits = 2) => (finite(v) ? v.toFixed(digits) : '-');
const deg = (v, digits = 2) => (finite(v) ? `${(v / DEG).toFixed(digits)}°` : '-');
const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));

function loadProgress() {
    try {
        return JSON.parse(localStorage.getItem(PROGRESS_KEY)) || {};
    } catch {
        return {};
    }
}

export function mountCalibrationWizard(root, store, socket) {
    let state = store.get();
    let visible = false;
    let joint = 0;
    let step = 'wiring';
    let telemetry = null;
    let progress = loadProgress();      // {jointName: {steps: {wiring: 'done'|'skipped'}, saved: iso date}}
    let live = null;                     // jointInfo of the selected joint, kept up to date with live changes
    let before = null;                   // jointInfo when the wizard started on this joint
    let busy = null;
    let samples = [];                    // {t, mpos, jpos} of the selected joint while recording
    let recording = false;
    let rateSent = false;
    let liveTimer = null;
    let tuned = null;                    // {kind, original, gains, rows: []}
    const scratch = {};                  // per-step working values (reset when the joint changes)

    root.innerHTML = `
    <div class="fade-in pt-8">
        <a href="#/hardware" class="inline-flex items-center gap-2 text-sm text-muted hover:text-blue-500 transition">
            <i data-lucide="arrow-left" class="w-4 h-4"></i> Back to hardware
        </a>
        <div class="flex flex-wrap items-end justify-between gap-4 mt-3">
            <div>
                <h1 class="text-3xl font-extrabold tracking-tight">Calibration wizard</h1>
                <p class="mt-2 text-sm text-muted max-w-3xl">From "wired up" to "moving correctly", one joint at a time: check the encoders, the motor direction, the gear ratio, set zero and limits, do a careful first tuning, then save it all on the board. Changes are applied live as you go; nothing is stored until <b>Save</b>.</p>
            </div>
            <div class="flex items-center gap-2">
                <span id="cw-pill" class="pill pill-warn"><span class="dot"></span>No board</span>
                <a href="#/lab" class="btn btn-outline btn-sm"><i data-lucide="line-chart" class="w-4 h-4"></i> Motor lab</a>
                <button id="cw-stop" class="btn btn-stop btn-sm" title="Esc"><i data-lucide="octagon" class="w-4 h-4"></i> STOP ALL (Esc)</button>
            </div>
        </div>
        <div id="cw-banner" class="mt-4"></div>

        <div class="cw-grid mt-5">
            <section class="panel p-4 min-w-0">
                <h2 class="text-sm font-bold px-1">Joints</h2>
                <div id="cw-joints" class="mt-3 flex flex-col gap-2"></div>
                <p class="mt-3 px-1 text-[11px] text-muted">Start with the joint nearest the base. Keep the robot clear and a hand near STOP: some steps move the motor.</p>
            </section>
            <section class="panel p-5 min-w-0">
                <div id="cw-steps" class="cw-steps"></div>
                <div id="cw-live" class="ml-readouts mt-4"></div>
                <div id="cw-body" class="mt-5"></div>
                <div id="cw-message" class="mt-4"></div>
                <div class="flex flex-wrap items-center gap-2 mt-5 pt-4 border-t border-slate-500/20">
                    <button id="cw-back" class="btn btn-outline btn-sm"><i data-lucide="chevron-left" class="w-4 h-4"></i> Back</button>
                    <span id="cw-busy" class="text-xs text-muted"></span>
                    <div class="ml-auto flex gap-2">
                        <button id="cw-skip" class="btn btn-outline btn-sm">Skip this step</button>
                        <button id="cw-next" class="btn btn-blue btn-sm">Next <i data-lucide="chevron-right" class="w-4 h-4"></i></button>
                    </div>
                </div>
            </section>
        </div>
    </div>`;

    const $ = sel => root.querySelector(sel);

    // ------------------------------------------------------------ board helpers
    const ready = () => state.device?.state === 'connected' && state.robot?.detected;
    const caps = () => state.robot?.hello?.caps || [];
    const names = () => state.robot?.hello?.joints || [];
    const configJoint = k => state.robot?.config?.joints?.[k] || null;
    const latest = () => telemetry?.joints?.[joint] || null;
    const jointName = () => names()[joint] || `joint ${joint + 1}`;
    const record = () => {
        const name = jointName();
        if (!progress[name]) progress[name] = { steps: {} };
        return progress[name];
    };
    const saveProgress = () => {
        try {
            localStorage.setItem(PROGRESS_KEY, JSON.stringify(progress));
        } catch {
            // storage disabled
        }
    };

    function markStep(key, value = 'done') {
        record().steps[key] = value;
        saveProgress();
        renderSteps();
        renderJoints();
    }

    // Position frame the board's POS commands use: the motor side, or the joint encoder when the PID follows it
    function frameNow(t = latest()) {
        if (!t) return null;
        if (live?.fb === 'joint' && finite(t.jpos)) return t.jpos;
        if (finite(t.mpos)) return t.mpos;
        return t.pos;
    }

    const command = (cmd, value) => socket.request('robot.command', value === undefined ? { cmd, joint } : { cmd, joint, value });

    async function ensureDisabled() {
        if (latest()?.enabled) {
            await command('disable');
            await sleep(150);
        }
    }

    async function ensureEnabled() {
        if (latest()?.fault) await command('clear_fault');
        if (!latest()?.enabled) {
            await command('enable');
            await sleep(250);
        }
    }

    // Wait until the setpoint reached `goal` and the joint has stopped
    async function waitMove(goal, timeoutMs = 6000) {
        const started = performance.now();
        let calm = 0;
        while (performance.now() - started < timeoutMs) {
            await sleep(50);
            const t = latest();
            if (!t || t.fault) return false;
            const there = finite(t.tgt) ? Math.abs(t.tgt - goal) < 0.05 * DEG : true;
            const stopped = Math.abs(t.vel || 0) < 1.5 * DEG;
            calm = there && stopped ? calm + 50 : 0;
            if (calm >= 250) return true;
        }
        return false;
    }

    async function moveTo(goal) {
        await command('position', goal);
        return waitMove(goal);
    }

    async function setCal(cal, save = false) {
        const reply = await socket.request('robot.calib.set', { joint, cal, save }, 5000);
        live = { ...live, ...cal };
        if (finite(reply.offset)) live.offset = reply.offset;
        if (finite(reply.ezero)) live.ezero = reply.ezero;
        return reply;
    }

    async function run(label, fn) {
        if (busy) return null;
        busy = label;
        renderBusy();
        try {
            return await fn();
        } catch (err) {
            showMessage('error', `${label}: ${err.message}`);
            return null;
        } finally {
            busy = null;
            renderBusy();
            renderBody();
        }
    }

    function showMessage(level, text) {
        const el = $('#cw-message');
        if (!text) {
            el.innerHTML = '';
            return;
        }
        const cls = level === 'error' ? 'banner-err' : level === 'ok' ? 'banner-ok' : level === 'warn' ? 'banner-warn' : 'banner-note';
        const icon = level === 'error' ? 'x-circle' : level === 'ok' ? 'check-circle-2' : level === 'warn' ? 'alert-triangle' : 'info';
        el.innerHTML = `<div class="${cls}"><i data-lucide="${icon}" class="w-4 h-4 mt-0.5 shrink-0"></i><span>${esc(text)}</span></div>`;
        refreshIcons();
    }

    // ------------------------------------------------------------ joint selection
    function selectJoint(index) {
        joint = index;
        const cfg = configJoint(joint);
        live = cfg ? jointInfo(cfg) : null;
        before = live ? { ...live } : null;
        tuned = null;
        Object.keys(scratch).forEach(k => delete scratch[k]);
        samples = [];
        const steps = record().steps;
        step = STEPS.find(s => stepApplies(s.key, live || {}) && !steps[s.key])?.key || 'save';
        showMessage(null);
        renderAll();
    }

    // ------------------------------------------------------------ render: frame
    function renderPill() {
        const pill = $('#cw-pill');
        let banner = '';
        if (state.device?.state !== 'connected') {
            pill.className = 'pill pill-warn';
            pill.innerHTML = '<span class="dot"></span>No board';
            banner = '<div class="banner-note"><i data-lucide="info" class="w-4 h-4 mt-0.5 shrink-0"></i><span>Connect a board in <a class="text-blue-500" href="#/hardware">Hardware connection</a>. To try the wizard without hardware: <code>python tools/simulated_board.py --calibrate --miswired</code> (a simulated robot with wiring mistakes to find).</span></div>';
        } else if (!state.robot?.detected) {
            pill.className = 'pill pill-wait';
            pill.innerHTML = '<span class="dot"></span>Looking for library';
        } else {
            pill.className = 'pill pill-ok';
            pill.innerHTML = `<span class="dot"></span>DCLabRobot ${esc(state.robot.hello?.ver || '')}`;
            if (!caps().includes('calib')) {
                banner = '<div class="banner-warn"><i data-lucide="alert-triangle" class="w-4 h-4 shrink-0"></i><span>This board runs an older DCLabRobot. The wizard needs <b>DCLabRobot 0.3.1</b> (direction test, live calibration, saving zero and limits): install the library from "Arduino Library - Updated v0.3.1" and upload again.</span></div>';
            } else if (!state.robot.config) {
                banner = '<div class="banner-note"><i data-lucide="info" class="w-4 h-4 mt-0.5 shrink-0"></i><span>The board has no hardware configured yet: set it up in Hardware control first.</span></div>';
            }
        }
        $('#cw-banner').innerHTML = banner;
    }

    function renderJoints() {
        const list = names();
        $('#cw-joints').innerHTML = list.length ? list.map((name, i) => {
            const info = jointInfo(configJoint(i));
            const rec = progress[name] || { steps: {} };
            const applicable = STEPS.filter(s => stepApplies(s.key, info));
            const done = applicable.filter(s => rec.steps[s.key]).length;
            const badge = rec.saved
                ? `<span class="chip">✓ calibrated ${esc(new Date(rec.saved).toLocaleDateString())}</span>`
                : done ? `<span class="chip chip-warn">${done}/${applicable.length} steps</span>` : '<span class="chip">not calibrated</span>';
            return `<button class="cw-joint ${i === joint ? 'active' : ''}" data-joint="${i}">
                <div class="font-semibold text-sm">${i + 1}. ${esc(name)}</div>
                <div class="text-[11px] text-muted">${esc(driverLabel(info))}${info.hasJenc ? ` · joint enc ${esc(info.jencType)}` : ''}</div>
                <div class="mt-1">${badge}</div>
            </button>`;
        }).join('') : '<div class="text-xs text-muted px-1">No joints - connect a configured board.</div>';
    }

    function renderSteps() {
        const rec = record();
        $('#cw-steps').innerHTML = STEPS.map((s, i) => {
            const applies = live ? stepApplies(s.key, live) : true;
            const status = rec.steps[s.key];
            const cls = [s.key === step ? 'active' : '', status === 'done' ? 'done' : '', status === 'skipped' ? 'skipped' : '', applies ? '' : 'na'].join(' ');
            return `<button class="cw-step ${cls}" data-step="${s.key}" ${applies ? '' : 'disabled title="Not needed for this joint"'}>
                <span class="cw-num">${status === 'done' ? '✓' : i + 1}</span> ${s.label}</button>`;
        }).join('');
    }

    function renderLive() {
        const t = latest();
        const cell = (label, value, cls = '') => `<div class="ml-readout ${cls}"><div class="k">${label}</div><div class="v val">${value}</div></div>`;
        const stateText = !t ? '-' : t.fault ? 'FAULT' : t.enabled ? 'enabled' : 'disabled';
        $('#cw-live').innerHTML = [
            cell('State', stateText, t?.fault ? 'bad' : t?.enabled ? 'ok' : ''),
            cell('Position', deg(t?.pos)),
            cell('Motor side', deg(t?.mpos), 'motor'),
            cell('Joint encoder', deg(t?.jpos), 'joint'),
            cell('Δ motor − joint', finite(t?.mpos) && finite(t?.jpos) ? deg(t.mpos - t.jpos, 3) : '-', 'diff'),
            cell('Target', deg(t?.tgt)),
        ].join('');
        if (step === 'wiring') updateWiring();
    }

    function renderBusy() {
        $('#cw-busy').innerHTML = busy ? `<i data-lucide="loader" class="w-3.5 h-3.5 spin inline"></i> ${esc(busy)}…` : '';
        const index = STEPS.findIndex(s => s.key === step);
        $('#cw-back').disabled = !!busy || index === 0;
        $('#cw-next').disabled = !!busy;
        $('#cw-skip').disabled = !!busy || step === 'save';
        $('#cw-next').innerHTML = step === 'save' ? 'Next joint <i data-lucide="chevron-right" class="w-4 h-4"></i>' : 'Next <i data-lucide="chevron-right" class="w-4 h-4"></i>';
        root.querySelectorAll('#cw-body button').forEach(b => {
            if (!b.dataset.always) b.disabled = !!busy || !ready() || !live || b.dataset.need === '1';
        });
        refreshIcons();
    }

    function renderAll() {
        renderPill();
        renderJoints();
        renderSteps();
        renderLive();
        renderBody();
    }

    // ------------------------------------------------------------ render: steps
    const box = (title, html) => `<div class="subtle-box p-4 mt-3"><div class="text-sm font-semibold">${title}</div><div class="mt-2 text-xs">${html}</div></div>`;
    const check = (ok, text) => `<div class="cw-check ${ok === true ? 'ok' : ok === false ? 'bad' : ''}"><span>${ok === true ? '✓' : ok === false ? '✗' : '…'}</span>${text}</div>`;
    const lines = items => `<ul class="list-disc pl-5 space-y-0.5 mt-2">${items.map(l => `<li>${esc(l)}</li>`).join('')}</ul>`;
    const jogButtons = (steps = [-15, -5, -1, 1, 5, 15]) => `<div class="flex flex-wrap gap-1 mt-2">
        <button class="btn btn-outline btn-sm" data-act="enable">Enable</button>
        <button class="btn btn-outline btn-sm" data-act="disable" title="Free to move by hand">Disable</button>
        ${steps.map(s => `<button class="btn btn-outline btn-sm" data-act="jog" data-deg="${s}">${s > 0 ? '+' : ''}${s}°</button>`).join('')}</div>`;

    function renderBody() {
        const body = $('#cw-body');
        if (!live) {
            body.innerHTML = '<div class="text-sm text-muted">Select a joint of a connected, configured board.</div>';
            renderBusy();
            return;
        }
        const renderers = { wiring: bodyWiring, direction: bodyDirection, gear: bodyGear, zero: bodyZero, tune: bodyTune, save: bodySave };
        body.innerHTML = `<h2 class="text-lg font-bold">${esc(STEPS.find(s => s.key === step).label)} <span class="text-sm font-normal text-muted">· ${esc(jointName())} (${esc(driverLabel(live))})</span></h2>${renderers[step]()}`;
        renderBusy();
    }

    // ---- 1. wiring
    function bodyWiring() {
        const w = scratch.wiring || (scratch.wiring = { m: null, j: null });
        const local = live.local;
        return `
            <p class="text-sm text-muted mt-2">Disable the joint and turn it slowly by hand, back and forth by a few degrees. Every encoder gets a tick when it sees the movement.${local ? ' If the gearbox cannot be turned by hand, use <b>Nudge the motor</b> (a short open-loop move).' : ''}</p>
            <div class="flex flex-wrap gap-2 mt-3">
                <button class="btn btn-outline btn-sm" data-act="disable"><i data-lucide="power-off" class="w-4 h-4"></i> Disable joint</button>
                ${local && caps().includes('calib') ? '<button class="btn btn-outline btn-sm" data-act="nudge"><i data-lucide="move" class="w-4 h-4"></i> Nudge the motor</button>' : ''}
                <button class="btn btn-outline btn-sm" data-act="wiring-reset"><i data-lucide="rotate-ccw" class="w-4 h-4"></i> Start again</button>
            </div>
            <div id="cw-wiring" class="mt-4 flex flex-col gap-2">${wiringChecks(w)}</div>`;
    }

    function wiringChecks(w) {
        const span = r => (r ? r.hi - r.lo : 0);
        const items = [];
        if (live.hasMotor) {
            const label = live.openLoop ? 'Motor side (counted steps - only changes when the motor is driven)' : live.driver === 'odrive' ? 'Motor side (ODrive encoder)' : 'Motor encoder';
            const ok = span(w.m) >= 2 * DEG ? true : null;
            items.push(check(live.openLoop && !w.m ? null : ok, `${label}: moved ${deg(span(w.m), 1)}`));
        }
        if (live.hasJenc) {
            items.push(check(span(w.j) >= 2 * DEG ? true : null, `Joint encoder (${esc(live.jencType)}): moved ${deg(span(w.j), 1)}`));
        }
        if (live.hasMotor && live.hasJenc && w.corr !== undefined && span(w.m) >= 2 * DEG && span(w.j) >= 2 * DEG) {
            items.push(check(w.corr > 0 ? true : false, w.corr > 0 ? 'Both encoders count the same way' : 'The two encoders count opposite ways - the Direction step fixes it'));
        }
        const t = latest();
        if (t && !t.online) items.push(check(false, 'The board reports this joint offline (encoder not answering / driver not on CAN)'));
        if (t?.fault) items.push(check(false, 'The joint has a fault - see Hardware control > Live joints'));
        return items.join('');
    }

    function updateWiring() {
        const w = scratch.wiring;
        const t = latest();
        if (!w || !t) return;
        const grow = (range, value) => (finite(value) ? (range ? { lo: Math.min(range.lo, value), hi: Math.max(range.hi, value) } : { lo: value, hi: value }) : range);
        w.m = grow(w.m, t.mpos);
        w.j = grow(w.j, t.jpos);
        if (finite(t.mpos) && finite(t.jpos)) {
            if (w.prev) {
                const dm = t.mpos - w.prev.m;
                const dj = t.jpos - w.prev.j;
                if (Math.abs(dm) > 0.05 * DEG && Math.abs(dj) > 0.05 * DEG) w.corr = (w.corr || 0) + Math.sign(dm * dj);
            }
            w.prev = { m: t.mpos, j: t.jpos };
        }
        const el = $('#cw-wiring');
        if (el) el.innerHTML = wiringChecks(w);
        const needM = live.hasMotor && !live.openLoop;
        const okM = !needM || (w.m && w.m.hi - w.m.lo >= 2 * DEG);
        const okJ = !live.hasJenc || (w.j && w.j.hi - w.j.lo >= 2 * DEG);
        if (okM && okJ && record().steps.wiring !== 'done') {
            markStep('wiring');
            showMessage('ok', 'Every encoder sees the movement. Next: the direction check.');
        }
    }

    // ---- 2. direction
    function bodyDirection() {
        const d = scratch.direction || (scratch.direction = {});
        let test = '';
        if (live.local) {
            test = `<p class="text-sm text-muted mt-2">The motor is moved a little <b>open loop</b> (no PID): about 4° at the joint. The wizard checks that the motor encoder and the joint encoder count the same way as the command - a reversed encoder makes the PID run away.</p>
                <button class="btn btn-blue btn-sm mt-3" data-act="dir-test"><i data-lucide="play" class="w-4 h-4"></i> Run direction test</button>`;
        } else if (live.driver === 'odrive') {
            test = `<p class="text-sm text-muted mt-2">The ODrive checks its own motor direction during its calibration. Here the joint makes a small closed-loop move (+3°) and the wizard checks that ${live.hasJenc ? 'the joint encoder agrees with the motor side' : 'the ODrive follows'}.</p>
                <button class="btn btn-blue btn-sm mt-3" data-act="dir-odrive"><i data-lucide="play" class="w-4 h-4"></i> Run direction test</button>`;
        } else {
            test = '<p class="text-sm text-muted mt-2">Encoder-only joint: turn it by hand in the robot model\'s positive direction and check the value goes up.</p>';
        }
        let result = '';
        if (d.analysis) {
            const fixes = Object.entries(d.analysis.fix).map(([k, v]) => `<span class="chip chip-warn">${{ rev: 'reverse motor', mrev: 'reverse motor encoder', erev: 'reverse joint encoder' }[k]}: ${v ? 'on' : 'off'}</span>`).join(' ');
            result = box(d.analysis.status === 'ok' ? '✓ Directions agree' : d.analysis.status === 'fix' ? 'Fix needed' : 'Check the hardware',
                `${lines(d.analysis.lines)}${d.raw ? `<div class="mt-2 text-muted val">motor encoder ${fmt(d.raw.motor_encoder, 3)} rad · joint encoder ${deg(d.raw.joint_encoder)}</div>` : ''}
                ${fixes ? `<div class="mt-3 flex flex-wrap gap-2 items-center">${fixes}<button class="btn btn-blue btn-sm" data-act="dir-fix"><i data-lucide="wrench" class="w-4 h-4"></i> Apply fix and test again</button></div>` : ''}`);
        }
        let eye = '';
        if (d.analysis?.status === 'ok' || (!live.local && live.driver !== 'odrive')) {
            eye = box('Check by eye: is "+" the robot model\'s positive direction?', `
                <p>Positive = the direction the joint turns when its slider in the <b>Robot model</b> panel moves right (for a revolute joint: counter-clockwise looking down its axis, right-hand rule).</p>
                ${live.hasMotor ? '<button class="btn btn-outline btn-sm mt-2" data-act="eye-move"><i data-lucide="eye" class="w-4 h-4"></i> Enable and move +10°</button>' : ''}
                ${d.eyeMoved || !live.hasMotor ? `<div class="mt-3 flex flex-wrap gap-2 items-center"><span>Did it move the positive way?</span>
                    <button class="btn btn-blue btn-sm" data-act="eye-yes">Yes</button>
                    <button class="btn btn-danger btn-sm" data-act="eye-no">No - flip the joint direction</button></div>` : ''}
                ${d.eyeDone ? `<div class="mt-2 text-green-500">✓ ${esc(d.eyeDone)}</div>` : ''}`);
        }
        return test + result + eye;
    }

    async function runDirectionTest() {
        const d = scratch.direction;
        await ensureDisabled();
        const raw = await socket.request('robot.calib.test_direction', { joint, amount: testTravel(live), duty: 0.3 }, 8000);
        d.raw = raw;
        d.analysis = analyzeDirection(raw, live);
        d.eyeMoved = false;
        d.eyeDone = null;
        if (d.analysis.status === 'ok') showMessage('ok', 'Directions agree. Now check the positive direction by eye.');
        else if (d.analysis.status === 'fix') showMessage('warn', 'A direction is reversed: press "Apply fix and test again".');
        else showMessage('error', d.analysis.lines[0]);
    }

    async function runOdriveDirection() {
        const d = scratch.direction;
        await ensureEnabled();
        const t0 = latest();
        const start = frameNow(t0);
        if (!finite(start)) throw new Error('no position feedback from the ODrive');
        await moveTo(start + 3 * DEG);
        const t1 = latest();
        d.raw = null;
        d.analysis = analyzeClosedLoopMove({ dm: t1.mpos - t0.mpos, dj: finite(t1.jpos) && finite(t0.jpos) ? t1.jpos - t0.jpos : null }, live);
        await moveTo(start);
        await command('disable');
        d.eyeMoved = false;
        d.eyeDone = null;
        if (d.analysis.status === 'ok') showMessage('ok', 'The ODrive and the joint encoder agree. Now check the positive direction by eye.');
        else if (d.analysis.status === 'fix') showMessage('warn', 'The joint encoder is reversed: press "Apply fix and test again".');
        else showMessage('error', d.analysis.lines[0]);
    }

    async function applyDirectionFix() {
        const d = scratch.direction;
        await ensureDisabled();
        await setCal(d.analysis.fix);
        showMessage('info', 'Fix applied (live). Testing again…');
        if (live.local) await runDirectionTest();
        else await runOdriveDirection();
    }

    async function eyeMove() {
        const d = scratch.direction;
        await ensureEnabled();
        d.eyeStart = frameNow();
        await moveTo(d.eyeStart + 10 * DEG);
        d.eyeMoved = true;
    }

    async function eyeAnswer(positive) {
        const d = scratch.direction;
        if (live.hasMotor && finite(d.eyeStart) && latest()?.enabled) await moveTo(d.eyeStart);
        if (live.hasMotor) await ensureDisabled();
        if (!positive) {
            await setCal(visualFix(live));
            d.eyeDone = 'Joint direction flipped' + (live.hasJenc ? ' (the joint encoder with it)' : '') + '. Move +10° again to confirm if you like.';
            d.eyeMoved = false;
        } else {
            d.eyeDone = 'Positive direction confirmed.';
            markStep('direction');
            showMessage('ok', 'Direction done. Next: the gear ratio.');
        }
    }

    // ---- 3. gear
    function bodyGear() {
        const g = scratch.gear || (scratch.gear = { commanded: 90 });
        const auto = live.hasJenc && live.hasMotor;
        let html = `<p class="text-sm text-muted mt-2">Configured gear ratio: <b class="val">${fmt(live.gear, 4)}:1</b> (motor turns per joint turn).</p>`;
        if (auto) {
            html += `<p class="text-sm text-muted mt-2">The joint moves ±15° twice; the wizard compares the motor side with the joint encoder. A wrong ratio makes the difference grow with the angle; backlash is measured at the same time.</p>
                <button class="btn btn-blue btn-sm mt-3" data-act="gear-auto"><i data-lucide="play" class="w-4 h-4"></i> Run gear check</button>`;
            if (g.stats) {
                const s = g.stats;
                const change = s.gearSuggested && Math.abs(s.scale) > 0.003;
                html += box('Result', `
                    <div class="status-row"><span class="k">Measured ratio</span><span class="v val">${s.gearSuggested ? s.gearSuggested.toFixed(3) : '-'}:1 (${s.scale !== null ? `${(s.scale * 100).toFixed(2)} %` : '-'})</span></div>
                    <div class="status-row"><span class="k">Backlash</span><span class="v val">${s.backlash !== null ? deg(Math.abs(s.backlash), 2) : '-'}</span></div>
                    ${change ? `<button class="btn btn-blue btn-sm mt-3" data-act="gear-use" data-gear="${s.gearSuggested.toFixed(4)}">Use ${s.gearSuggested.toFixed(3)}:1</button>` : '<p class="mt-2 text-green-500">✓ The configured ratio is right (within 0.3 %).</p>'}`);
            }
        } else if (live.hasMotor) {
            html += box('Measure with a protractor (no joint encoder)', `
                <p>Mark where the joint is, press <b>Move</b>, then measure how far it really turned.</p>
                <div class="flex flex-wrap items-end gap-2 mt-2">
                    <label class="text-[11px] text-muted">command °<input id="cw-g-cmd" class="mini mt-0.5" style="width:80px" type="number" value="${g.commanded}"></label>
                    <button class="btn btn-outline btn-sm" data-act="gear-move">Enable and move</button>
                    <label class="text-[11px] text-muted">measured °<input id="cw-g-meas" class="mini mt-0.5" style="width:80px" type="number" step="any" value="${g.measured ?? ''}"></label>
                    <button class="btn btn-outline btn-sm" data-act="gear-calc">Compute</button>
                </div>
                ${g.suggested ? `<p class="mt-2">Real ratio ≈ <b class="val">${g.suggested.toFixed(3)}:1</b></p><button class="btn btn-blue btn-sm mt-2" data-act="gear-use" data-gear="${g.suggested.toFixed(4)}">Use ${g.suggested.toFixed(3)}:1</button>` : ''}`);
        }
        html += box('Or type the ratio', `<div class="flex flex-wrap items-end gap-2">
            <input id="cw-g-manual" class="mini" style="width:100px" type="number" step="any" min="0" value="${fmt(live.gear, 4)}">
            <button class="btn btn-outline btn-sm" data-act="gear-manual">Apply</button>
            <span class="text-muted">e.g. pulley teeth 60 / 12 = 5, gearbox 30:1 x belt 2:1 = 60</span></div>`);
        return html;
    }

    async function gearAuto() {
        const g = scratch.gear;
        await ensureEnabled();
        const center = frameNow();
        let amplitude = 15 * DEG;
        if (live.hasLimits) amplitude = Math.min(amplitude, Math.max(3 * DEG, Math.min(center - live.min, live.max - center) * 0.8));
        samples = [];
        recording = true;
        try {
            for (const target of [center + amplitude, center - amplitude, center + amplitude, center - amplitude, center]) {
                if (!(await moveTo(target))) throw new Error('the joint did not reach its target (fault or blocked?)');
            }
        } finally {
            recording = false;
        }
        await command('disable');
        g.stats = encoderCompare({ t: samples.map(s => s.t), mpos: samples.map(s => s.mpos), jpos: samples.map(s => s.jpos), gear: live.gear });
        if (!g.stats.gearSuggested) throw new Error('not enough movement recorded - raise the telemetry rate or the travel');
        const change = Math.abs(g.stats.scale) > 0.003;
        showMessage(change ? 'warn' : 'ok', change ? `The real ratio looks like ${g.stats.gearSuggested.toFixed(3)}:1 - press "Use" to apply it.` : 'The gear ratio is right.');
        if (!change) markStep('gear');
    }

    async function gearUse(value) {
        if (!(value > 0)) throw new Error('the ratio must be > 0');
        await ensureDisabled();
        await setCal({ gear: Number(value) });
        markStep('gear');
        showMessage('ok', `Gear ratio ${Number(value).toFixed(3)}:1 applied (live). Zero moves with it: set zero in the next step.`);
    }

    // ---- 4. zero & limits
    function bodyZero() {
        const z = scratch.zero || (scratch.zero = { margin: 3, mode: live.absoluteJenc ? 'absolute' : (finite(live.home) ? 'power_on' : 'session'), pose: finite(live.home) ? Number((live.home / DEG).toFixed(1)) : 0 });
        let zero;
        if (live.absoluteJenc) {
            zero = box('Zero', `<p>This joint has an <b>absolute</b> joint encoder (${esc(live.jencType)}): it knows its angle at every power-up. Move the joint to its zero pose, then press Set zero.</p>
                ${jogButtons()}
                <button class="btn btn-blue btn-sm mt-3" data-act="zero-set"><i data-lucide="crosshair" class="w-4 h-4"></i> Set zero here</button>
                ${z.done ? `<span class="ml-2 text-green-500">✓ ${esc(z.done)}</span>` : ''}`);
        } else {
            zero = box('Zero', `<p>${live.hasJenc ? 'The joint encoder is incremental' : 'There is no joint encoder'}, so the board cannot know the angle at power-up. Choose:</p>
                <label class="flex items-center gap-2 mt-2"><input type="radio" name="cw-zmode" value="power_on" ${z.mode === 'power_on' ? 'checked' : ''}> <b>Power-on pose</b> - the joint is always at the same pose when the board starts (against an end stop, a pin, a mark)</label>
                <label class="flex items-center gap-2 mt-1"><input type="radio" name="cw-zmode" value="session" ${z.mode === 'session' ? 'checked' : ''}> Zero by hand every session (Zero button in Live joints)</label>
                ${jogButtons()}
                <div class="flex flex-wrap items-end gap-2 mt-3">
                    ${z.mode === 'power_on' ? `<label class="text-[11px] text-muted">this pose is (°)<input id="cw-z-pose" class="mini mt-0.5" style="width:90px" type="number" step="any" value="${z.pose}"></label>` : ''}
                    <button class="btn btn-blue btn-sm" data-act="zero-set"><i data-lucide="crosshair" class="w-4 h-4"></i> ${z.mode === 'power_on' ? 'Set this pose' : 'Set zero here'}</button>
                    ${z.done ? `<span class="text-green-500">✓ ${esc(z.done)}</span>` : ''}
                </div>`);
        }
        const limitText = live.hasLimits ? `${deg(live.min, 1)} … ${deg(live.max, 1)}` : 'none';
        const limits = box('Limits', `<p>Current limits: <b class="val">${limitText}</b>. Move to each end of the safe travel (jog slowly, or disable and move it by hand), mark it, then apply. A margin keeps the joint off the hard stop.</p>
            <label class="flex items-center gap-2 mt-2"><input type="checkbox" data-act-check="limits-clear" ${z.cleared ? 'checked' : ''}> Remove the limits while I find the ends (careful)</label>
            ${jogButtons([-10, -2, 2, 10])}
            <div class="flex flex-wrap items-end gap-2 mt-3">
                <button class="btn btn-outline btn-sm" data-act="limit-low">This is the low end${finite(z.low) ? ` (${deg(z.low, 1)})` : ''}</button>
                <button class="btn btn-outline btn-sm" data-act="limit-high">This is the high end${finite(z.high) ? ` (${deg(z.high, 1)})` : ''}</button>
                <label class="text-[11px] text-muted">margin °<input id="cw-l-margin" class="mini mt-0.5" style="width:70px" type="number" step="any" min="0" value="${z.margin}"></label>
                <button class="btn btn-blue btn-sm" data-act="limit-apply" ${finite(z.low) && finite(z.high) ? '' : 'disabled data-need="1"'}>Apply limits</button>
                <button class="btn btn-outline btn-sm" data-act="limit-none">No limits</button>
            </div>`);
        return zero + limits;
    }

    async function zeroSet() {
        const z = scratch.zero;
        if (live.absoluteJenc) {
            const reply = await command('zero', 0);
            live.offset = reply.offset;
            live.ezero = reply.ezero ?? live.ezero;
            live.home = null;
            z.done = 'zero set (saved with Save)';
        } else if (z.mode === 'power_on') {
            const poseDeg = Number($('#cw-z-pose')?.value);
            if (!Number.isFinite(poseDeg)) throw new Error('type the angle of this pose');
            z.pose = poseDeg;
            const reply = await command('zero', poseDeg * DEG);
            live.offset = reply.offset;
            if (finite(reply.ezero)) live.ezero = reply.ezero;
            await setCal({ home: poseDeg * DEG });
            z.done = `this pose is ${poseDeg}° - the board takes it as its power-on pose`;
        } else {
            const reply = await command('zero', 0);
            live.offset = reply.offset;
            if (finite(reply.ezero)) live.ezero = reply.ezero;
            if (finite(live.home)) await setCal({ home: null });
            live.home = null;
            z.done = 'zero set for this session';
        }
        z.zeroed = true;
        if (z.limitsDone) markStep('zero');
        showMessage('ok', 'Zero set. Positions now start from here.');
    }

    async function limitApply(none = false) {
        const z = scratch.zero;
        let lim = { min: 0, max: 0 };
        if (!none) {
            const margin = Number($('#cw-l-margin')?.value) || 0;
            z.margin = margin;
            lim = limitsFrom(z.low, z.high, margin);
            if (!lim) throw new Error('the two ends are too close for this margin');
        }
        await setCal(lim);
        live.hasLimits = lim.min < lim.max;
        z.cleared = false;
        z.limitsDone = true;
        const text = none ? 'Limits removed: the board accepts any target.' : `Limits ${deg(lim.min, 1)} … ${deg(lim.max, 1)} applied (live).`;
        if (z.zeroed) {
            markStep('zero');
            showMessage('ok', `${text} Zero and limits done.`);
        } else {
            showMessage('info', `${text} Set the zero too (above) to finish this step.`);
        }
    }

    // ---- 5. tune
    function bodyTune() {
        const amp = scratch.tuneAmp ?? 5;
        let html = `<p class="text-sm text-muted mt-2">A careful automatic first tuning: small step tests (default 5°), the main gain (${live.driver === 'odrive' ? 'ODrive pos_gain' : 'ESP32 PID kp'}) is raised or lowered after each one until the response is fast with little overshoot. For fine tuning, use the Motor lab afterwards.</p>
            <div class="flex flex-wrap items-end gap-2 mt-3">
                <label class="text-[11px] text-muted">step °<input id="cw-t-amp" class="mini mt-0.5" style="width:70px" type="number" step="any" min="1" max="20" value="${amp}"></label>
                <button class="btn btn-blue btn-sm" data-act="tune-run"><i data-lucide="play" class="w-4 h-4"></i> Start auto-tune</button>
                ${tuned ? '<button class="btn btn-outline btn-sm" data-act="tune-revert">Revert to the original gains</button>' : ''}
            </div>`;
        if (tuned) {
            const gainText = g => Object.entries(g).filter(([k]) => tuned.names.includes(k)).map(([k, v]) => `${k}=${finite(v) ? Number(v.toPrecision(4)) : v}`).join(' ');
            html += `<div class="mt-3 overflow-x-auto"><table class="hw-table"><thead><tr><th>#</th><th>Gains</th><th>Rise</th><th>Overshoot</th><th>Settled</th><th>Decision</th></tr></thead><tbody>
                ${tuned.rows.map((r, i) => `<tr><td>${i + 1}</td><td class="val text-[11px]">${esc(gainText(r.gains))}</td>
                    <td class="val">${finite(r.metrics.rise_time) ? `${(r.metrics.rise_time * 1000).toFixed(0)} ms` : '-'}</td>
                    <td class="val">${finite(r.metrics.overshoot_pct) ? `${r.metrics.overshoot_pct.toFixed(1)} %` : '-'}</td>
                    <td>${r.metrics.settled ? 'yes' : 'no'}</td><td class="text-[11px]">${esc(r.reason)}</td></tr>`).join('')}
            </tbody></table></div>
            <p class="mt-2 text-xs">Now active: <b class="val">${esc(gainText(tuned.gains))}</b> (original: ${esc(gainText(tuned.original))}). They are saved with <b>Save</b>.</p>`;
        }
        return html;
    }

    async function tuneRun() {
        const amp = Math.max(1, Math.min(20, Number($('#cw-t-amp')?.value) || 5));
        scratch.tuneAmp = amp;
        const info = await socket.request('robot.gains.get', { joint });
        if (!info.names?.length) throw new Error('this joint has no gains to tune');
        const kind = info.kind === 'odrive' ? 'odrive' : 'pid';
        let gains = { ...info.gains };
        if (kind === 'odrive' && !finite(gains.pos_gain)) gains = { pos_gain: 20, vel_gain: 0.16, vel_int_gain: 0.32 };
        tuned = { kind, names: info.names, original: tuned?.original || { ...info.gains }, gains, rows: [] };
        if (kind === 'odrive' && !finite(info.gains.pos_gain)) {
            await socket.request('robot.gains.set', { joint, gains, save: false });
        }
        await ensureEnabled();
        // Start where the test steps (+/- amp) stay inside the limits, or they are clamped and never "arrive"
        if (live.hasLimits) {
            const margin = 1.5 * amp * DEG;
            if (live.max - live.min < 2 * margin) throw new Error('the travel between the limits is too small for this step size');
            const here = frameNow();
            const safe = Math.min(Math.max(here, live.min + margin), live.max - margin);
            if (Math.abs(safe - here) > 0.1 * DEG) await moveTo(safe);
        }
        for (let i = 0; i < TUNE_MAX_ITERATIONS; i++) {
            busy = `Step test ${i + 1}/${TUNE_MAX_ITERATIONS}`;
            renderBusy();
            const result = await socket.request('robot.step_test', { joint, amplitude: amp * DEG * (i % 2 ? -1 : 1), duration: 1.2, return_to_start: false }, 12000);
            const decision = autoTuneStep(kind, gains, result.metrics, amp * DEG);
            tuned.rows.push({ gains: { ...gains }, metrics: result.metrics, reason: decision.reason });
            renderBody();
            if (decision.done) break;
            gains = decision.gains;
            const reply = await socket.request('robot.gains.set', { joint, gains, save: false });
            gains = { ...reply.gains };
            tuned.gains = gains;
            if (latest()?.fault) throw new Error('the joint faulted - gains reverted is advised');
        }
        const last = tuned.rows[tuned.rows.length - 1];
        const converged = last.reason.startsWith('good');
        if (!converged) {
            // no clear winner: go back to the best response seen
            const best = tuned.rows.reduce((a, b) => (responseScore(b.metrics) < responseScore(a.metrics) ? b : a));
            gains = Object.fromEntries(Object.entries(best.gains).filter(([k, v]) => tuned.names.includes(k) && finite(v)));
            const reply = await socket.request('robot.gains.set', { joint, gains, save: false });
            gains = { ...reply.gains };
            tuned.bestRun = tuned.rows.indexOf(best) + 1;
        }
        tuned.gains = gains;
        await command('disable');
        markStep('tune');
        showMessage(converged ? 'ok' : 'warn', converged
            ? 'Tuned. The gains are saved in the next step.'
            : `No clear optimum in ${tuned.rows.length} tests: kept the best one (test ${tuned.bestRun}). Fine-tune it in the Motor lab.`);
    }

    async function tuneRevert() {
        if (!tuned) return;
        const original = Object.fromEntries(Object.entries(tuned.original).filter(([, v]) => finite(v)));
        if (Object.keys(original).length) await socket.request('robot.gains.set', { joint, gains: original, save: false });
        tuned = null;
        showMessage('info', 'Original gains restored.');
    }

    // ---- 6. save
    function calibrationPayload() {
        const cal = { gear: live.gear, dir: live.dir, offset: live.offset };
        if (live.hasLimits) {
            cal.min = live.min;
            cal.max = live.max;
        } else {
            cal.min = 0;
            cal.max = 0;
        }
        cal.home = finite(live.home) ? live.home : null;
        if (live.local) cal.rev = live.rev;
        if (live.local && live.hasMenc) cal.mrev = live.mrev;
        if (live.hasJenc) {
            cal.erev = live.erev;
            cal.ezero = live.ezero;
        }
        return cal;
    }

    function bodySave() {
        const changes = calibrationChanges(before, live);
        const label = {
            gear: 'Gear ratio', dir: 'Joint direction', rev: 'Reverse motor', mrev: 'Reverse motor encoder', erev: 'Reverse joint encoder',
            offset: 'Zero (motor side offset)', ezero: 'Zero (joint encoder)', home: 'Power-on pose', min: 'Low limit', max: 'High limit',
        };
        const show = (k, v, info) => {
            if ((k === 'min' || k === 'max') && !info.hasLimits) return 'none';
            if (v === null || v === undefined) return '-';
            if (typeof v === 'boolean') return v ? 'on' : 'off';
            if (k === 'gear') return `${Number(v.toPrecision(5))}:1`;
            if (k === 'dir') return v < 0 ? 'reversed' : 'normal';
            return deg(v, 2);
        };
        const rows = changes.map(k => `<tr><td>${label[k]}</td><td class="val">${show(k, before[k], before)}</td><td class="val font-semibold">${show(k, live[k], live)}</td></tr>`).join('');
        const sketch = state.robot?.hello?.src === 'sketch';
        const rec = record();
        const code = calibrationSnippet(jointName(), live, calibrationPayload(), tuned?.gains);
        return `
            <p class="text-sm text-muted mt-2">${changes.length || (tuned && !tuned.saved) ? 'These changes are active now but not stored: a restart would undo them.' : rec.saved ? 'Everything is saved on the board.' : 'Nothing changed for this joint.'}</p>
            ${changes.length ? `<table class="hw-table mt-3"><thead><tr><th>Setting</th><th>Before</th><th>Now</th></tr></thead><tbody>${rows}</tbody></table>` : ''}
            ${tuned ? `<p class="mt-2 text-xs">Tuned gains: <b class="val">${esc(Object.entries(tuned.gains).filter(([k]) => tuned.names.includes(k)).map(([k, v]) => `${k}=${Number(v.toPrecision(4))}`).join(' '))}</b>${tuned.kind === 'odrive' ? ' (ODrive gains live in the ODrive: also run odrv0.save_configuration() in odrivetool)' : ''}</p>` : ''}
            <div class="flex flex-wrap gap-2 mt-4">
                <button class="btn btn-blue btn-sm" data-act="save" ${sketch ? 'disabled data-need="1" title="This sketch declares its hardware in code"' : ''}><i data-lucide="save" class="w-4 h-4"></i> Save to board</button>
                <button class="btn btn-outline btn-sm" data-act="copy-code" data-always="1"><i data-lucide="copy" class="w-4 h-4"></i> Copy as sketch code</button>
            </div>
            ${rec.saved ? `<p class="mt-2 text-green-500 text-sm">✓ Saved on the board ${esc(new Date(rec.saved).toLocaleString())}.</p>` : ''}
            ${sketch ? '<p class="mt-2 text-xs text-muted">This board\'s sketch declares its hardware in code: copy these lines into the sketch and upload it again.</p>' : ''}
            <pre class="log-box code-box mt-3" style="height:auto;max-height:220px">${esc(code)}</pre>`;
    }

    async function saveAll() {
        await ensureDisabled();
        await setCal(calibrationPayload(), true);
        if (tuned) {
            const gains = Object.fromEntries(Object.entries(tuned.gains).filter(([k, v]) => tuned.names.includes(k) && finite(v)));
            await socket.request('robot.gains.set', { joint, gains, save: true });
            tuned.saved = true;
        }
        const rec = record();
        rec.saved = new Date().toISOString();
        rec.steps.save = 'done';
        saveProgress();
        before = { ...live };
        await socket.request('robot.config.get', {}, 4000).catch(() => null);
        announceCalibrated({ joint, name: jointName(), config: state.robot?.config, date: rec.saved });
        renderJoints();
        renderSteps();
        showMessage('ok', `${jointName()} calibrated and saved on the board.`);
    }

    // ------------------------------------------------------------ events
    root.addEventListener('click', async ev => {
        const button = ev.target.closest('button');
        if (!button || button.disabled) return;
        if (button.dataset.joint !== undefined) {
            if (busy) return;
            selectJoint(Number(button.dataset.joint));
            history.replaceState(null, '', `#/calibrate?j=${joint}`);
            return;
        }
        if (button.dataset.step) {
            step = button.dataset.step;
            showMessage(null);
            renderSteps();
            renderBody();
            return;
        }
        const act = button.dataset.act;
        switch (button.id || act) {
            case 'cw-stop':
                socket.request('robot.command', { cmd: 'stop' }).then(() => showMessage('ok', 'STOP sent: all axes idle.')).catch(err => showMessage('error', `STOP failed: ${err.message}`));
                return;
            case 'cw-back': {
                const i = STEPS.findIndex(s => s.key === step);
                const prev = STEPS.slice(0, i).reverse().find(s => stepApplies(s.key, live || {}));
                if (prev) step = prev.key;
                showMessage(null);
                renderSteps();
                renderBody();
                return;
            }
            case 'cw-skip':
            case 'cw-next': {
                if (button.id === 'cw-skip' && !record().steps[step]) markStep(step, 'skipped');
                if (step === 'save') {
                    if (joint + 1 < names().length) selectJoint(joint + 1);
                    return;
                }
                const i = STEPS.findIndex(s => s.key === step);
                const next = STEPS.slice(i + 1).find(s => stepApplies(s.key, live || {}));
                if (next) step = next.key;
                showMessage(null);
                renderSteps();
                renderBody();
                return;
            }
            default:
                break;
        }
        switch (act) {
            case 'enable':
                await run('Enabling', () => ensureEnabled());
                break;
            case 'disable':
                await run('Disabling', () => command('disable'));
                break;
            case 'jog':
                await run('Moving', async () => {
                    await ensureEnabled();
                    const t = latest();
                    const base = finite(t?.tgt) ? t.tgt : frameNow(t);
                    await command('position', base + Number(button.dataset.deg) * DEG);
                });
                break;
            case 'nudge':
                await run('Nudging', async () => {
                    await ensureDisabled();
                    await socket.request('robot.calib.test_direction', { joint, amount: testTravel(live), duty: 0.3 }, 8000);
                });
                break;
            case 'wiring-reset':
                scratch.wiring = { m: null, j: null };
                renderBody();
                break;
            case 'dir-test':
                await run('Direction test', runDirectionTest);
                break;
            case 'dir-odrive':
                await run('Direction test', runOdriveDirection);
                break;
            case 'dir-fix':
                await run('Applying fix', applyDirectionFix);
                break;
            case 'eye-move':
                await run('Moving +10°', eyeMove);
                break;
            case 'eye-yes':
                await run('Confirming', () => eyeAnswer(true));
                break;
            case 'eye-no':
                await run('Flipping direction', () => eyeAnswer(false));
                break;
            case 'gear-auto':
                await run('Gear check', gearAuto);
                break;
            case 'gear-use':
                await run('Applying gear ratio', () => gearUse(Number(button.dataset.gear)));
                break;
            case 'gear-manual':
                await run('Applying gear ratio', () => gearUse(Number($('#cw-g-manual').value)));
                break;
            case 'gear-move':
                await run('Moving', async () => {
                    const g = scratch.gear;
                    g.commanded = Number($('#cw-g-cmd').value) || 90;
                    await ensureEnabled();
                    const start = frameNow();
                    await moveTo(start + g.commanded * DEG);
                });
                break;
            case 'gear-calc': {
                const g = scratch.gear;
                g.measured = Number($('#cw-g-meas').value);
                g.suggested = gearFromMeasurement(live.gear, g.commanded, g.measured);
                if (!g.suggested) showMessage('error', 'Type the measured angle first.');
                renderBody();
                break;
            }
            case 'zero-set':
                await run('Setting zero', zeroSet);
                break;
            case 'limit-low':
            case 'limit-high': {
                const z = scratch.zero;
                z[act === 'limit-low' ? 'low' : 'high'] = frameNow();
                renderBody();
                break;
            }
            case 'limit-apply':
                await run('Applying limits', () => limitApply(false));
                break;
            case 'limit-none':
                await run('Removing limits', () => limitApply(true));
                break;
            case 'tune-run':
                await run('Auto-tune', tuneRun);
                break;
            case 'tune-revert':
                await run('Reverting gains', tuneRevert);
                break;
            case 'save':
                await run('Saving', saveAll);
                break;
            case 'copy-code':
                try {
                    await navigator.clipboard.writeText(calibrationSnippet(jointName(), live, calibrationPayload(), tuned?.gains));
                    showMessage('ok', 'Copied.');
                } catch {
                    showMessage('error', 'Copy failed - select the code and press Ctrl+C.');
                }
                break;
            default:
                break;
        }
    });

    root.addEventListener('change', async ev => {
        if (ev.target.name === 'cw-zmode') {
            scratch.zero.mode = ev.target.value;
            renderBody();
        }
        if (ev.target.dataset.actCheck === 'limits-clear') {
            const z = scratch.zero;
            if (ev.target.checked) {
                if (!confirm('Remove the position limits while you find the ends? Jog slowly - nothing stops the joint at its hard stops.')) {
                    ev.target.checked = false;
                    return;
                }
                z.saved = live.hasLimits ? { min: live.min, max: live.max } : null;
                await run('Removing limits', () => setCal({ min: 0, max: 0 }));
                live.hasLimits = false;
                z.cleared = true;
            } else if (z.saved) {
                await run('Restoring limits', () => setCal(z.saved));
                live.hasLimits = true;
                z.cleared = false;
            }
        }
    });

    document.addEventListener('keydown', ev => {
        if (ev.key === 'Escape' && visible && ready()) socket.request('robot.command', { cmd: 'stop' }).catch(() => {});
    });

    socket.on('robot.telemetry', payload => {
        telemetry = payload;
    });
    socket.on('robot.samples', payload => {
        if (!recording) return;
        const col = payload.joints?.[joint];
        if (!col) return;
        (payload.ms || []).forEach((ms, i) => {
            samples.push({ t: finite(ms) ? ms / 1000 : performance.now() / 1000, mpos: col.mpos?.[i], jpos: col.jpos?.[i] });
        });
    });

    async function ensureRate() {
        if (rateSent || !ready() || !visible) return;
        rateSent = true;
        const hz = Math.min(100, sustainableRate(state.device?.baud, names().length));
        await socket.request('robot.telemetry_rate', { hz }).catch(() => {});
    }

    // ------------------------------------------------------------ public
    function update(next) {
        const previousKey = (state.robot?.hello?.joints || []).join('|') + (state.robot?.config?.joints?.[joint]?.drv?.type || '');
        const wasReady = ready();
        state = next;
        if (!ready()) rateSent = false;
        renderPill();
        const key = names().join('|') + (configJoint(joint)?.drv?.type || '');
        if (key !== previousKey || (ready() && !wasReady) || (!live && configJoint(joint))) {
            if (joint >= names().length) joint = 0;
            if (!busy) selectJoint(joint);
        } else {
            renderJoints();
            renderBusy();
        }
        ensureRate();
    }

    function onShow() {
        visible = true;
        progress = loadProgress();
        const match = /[?&]j=(\d+)/.exec(location.hash);
        if (match && Number(match[1]) < Math.max(1, names().length)) joint = Number(match[1]);
        selectJoint(joint);
        ensureRate();
        clearInterval(liveTimer);
        liveTimer = setInterval(renderLive, 120);
    }

    function onHide() {
        visible = false;
        clearInterval(liveTimer);
        liveTimer = null;
        recording = false;
    }

    renderAll();
    return { update, onShow, onHide };
}
