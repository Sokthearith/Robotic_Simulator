// Motor lab (#/lab): live encoder graphs, motor-encoder vs joint-encoder comparison,
// manual moves and test patterns, and - under "Advanced" - live PID gain tuning with
// step-response tests. Everything real-time runs on the board; this page only sends
// set-points / gains and plots the telemetry the backend forwards (robot.samples).

import { esc, refreshIcons } from '../util.js';
import { drawTimeChart, drawXYChart } from '../chart.js';
import { encoderCompare, trackingStats, compareHints, toCsv, sustainableRate } from '../lab-analysis.js';
import { ODRIVE_STATES } from '../hw-catalog.js';

const DEG = 180 / Math.PI;
const BUFFER_SECONDS = 120;
const RECORD_MAX_ROWS = 200000;
const RATES = [10, 20, 50, 100, 200];
const WINDOWS = [2, 5, 10, 30, 60];
const FIELDS = ['pos', 'vel', 'mpos', 'jpos', 'tgt', 'out', 'en'];
const COLORS = {
    target: '#f59e0b', pos: '#3b82f6', motor: '#a855f7', joint: '#22c55e', diff: '#ef4444', vel: '#06b6d4', out: '#f97316', err: '#ef4444',
};
const GAIN_HELP = {
    kp: 'proportional', ki: 'integral', kd: 'derivative', kff: 'velocity feed-forward', imax: 'integral limit', omax: 'output limit',
    pos_gain: '(turn/s) per turn', vel_gain: 'A per (turn/s)', vel_int_gain: 'A per turn',
};
const GRAPHS = [
    { key: 'position', label: 'Position', icon: 'move' },
    { key: 'compare', label: 'Encoder compare', icon: 'git-compare' },
    { key: 'velocity', label: 'Velocity', icon: 'gauge' },
    { key: 'control', label: 'Error & output', icon: 'sliders-horizontal' },
];

const finite = v => typeof v === 'number' && Number.isFinite(v);
const fmt = (v, digits = 2) => (finite(v) ? v.toFixed(digits) : '-');
const toDeg = v => (finite(v) ? v * DEG : null);

export function mountMotorLab(root, store, socket) {
    let state = store.get();
    let visible = false;
    let joint = 0;
    let buffers = [];
    let jointKey = '';
    let lastMs = null;
    let paused = false;
    let pausedAt = null;
    let graph = 'position';
    let windowSec = 10;
    let recording = null;          // { rows: [], names: [] }
    let gains = null;              // last robot.gains.get reply for `joint`
    let gainsError = null;
    let steps = [];                // step-test results, newest first
    let pattern = null;            // running test pattern
    let rateSent = false;
    let rate = null;
    let frame = null;
    let lastStats = 0;
    let lastReadout = 0;

    root.innerHTML = `
    <div class="fade-in pt-8">
        <a href="#/hardware" class="inline-flex items-center gap-2 text-sm text-muted hover:text-blue-500 transition">
            <i data-lucide="arrow-left" class="w-4 h-4"></i> Back to hardware
        </a>
        <div class="flex flex-wrap items-end justify-between gap-4 mt-3">
            <div>
                <h1 class="text-3xl font-extrabold tracking-tight">Motor lab</h1>
                <p class="mt-2 text-sm text-muted max-w-3xl">Live encoder graphs, motor encoder vs joint encoder comparison, test moves and - under <b>Advanced</b> - PID tuning with step-response tests. The control loops run on the board; this page only sends targets and gains.</p>
            </div>
            <div class="flex items-center gap-2">
                <span id="ml-pill" class="pill pill-warn"><span class="dot"></span>No board</span>
                <button id="ml-stop" class="btn btn-stop btn-sm" title="Esc"><i data-lucide="octagon" class="w-4 h-4"></i> STOP ALL (Esc)</button>
            </div>
        </div>
        <div id="ml-banner" class="mt-4"></div>

        <section class="panel p-5 mt-5">
            <div class="flex flex-wrap items-center gap-3">
                <div class="select-wrap" style="max-width:240px;flex:0 0 240px"><select id="ml-joint" class="mini" title="Joint"></select></div>
                <div id="ml-joint-info" class="flex flex-wrap gap-2"></div>
                <div class="flex flex-wrap gap-2 ml-auto">
                    <button id="ml-enable" class="btn btn-blue btn-sm"><i data-lucide="power" class="w-4 h-4"></i> Enable</button>
                    <button id="ml-disable" class="btn btn-outline btn-sm"><i data-lucide="power-off" class="w-4 h-4"></i> Disable</button>
                    <button id="ml-clear" class="btn btn-outline btn-sm"><i data-lucide="rotate-ccw" class="w-4 h-4"></i> Clear faults</button>
                    <button id="ml-zero" class="btn btn-outline btn-sm" title="Current position becomes 0 (until restart)">Zero</button>
                    <div class="select-wrap" style="max-width:180px;flex:0 0 180px"><select id="ml-rate" class="mini" title="Telemetry rate (all joints)">
                        ${RATES.map(r => `<option value="${r}">${r} Hz telemetry</option>`).join('')}
                    </select></div>
                </div>
            </div>
            <div id="ml-readouts" class="ml-readouts mt-4"></div>
        </section>

        <div class="ml-grid mt-5">
            <section class="panel p-5 min-w-0">
                <div class="flex flex-wrap items-center justify-between gap-3">
                    <div class="segmented" id="ml-graphs">
                        ${GRAPHS.map(g => `<button class="seg-btn ${g.key === graph ? 'active' : ''}" data-graph="${g.key}"><i data-lucide="${g.icon}" class="w-3.5 h-3.5"></i> ${g.label}</button>`).join('')}
                    </div>
                    <div class="flex flex-wrap items-center gap-2">
                        <div class="select-wrap" style="max-width:110px;flex:0 0 110px"><select id="ml-window" class="mini" title="Time window">
                            ${WINDOWS.map(w => `<option value="${w}" ${w === windowSec ? 'selected' : ''}>${w} s</option>`).join('')}
                        </select></div>
                        <button id="ml-pause" class="btn btn-outline btn-sm"><i data-lucide="pause" class="w-4 h-4"></i> Pause</button>
                        <button id="ml-record" class="btn btn-outline btn-sm" title="Record every joint to a CSV file"><i data-lucide="circle-dot" class="w-4 h-4"></i> Record</button>
                        <button id="ml-csv" class="btn btn-outline btn-sm" title="Download the visible window of this joint"><i data-lucide="download" class="w-4 h-4"></i> CSV</button>
                        <button id="ml-reset" class="btn btn-outline btn-sm" title="Clear the graphs"><i data-lucide="eraser" class="w-4 h-4"></i></button>
                    </div>
                </div>
                <canvas id="ml-chart" class="ml-chart mt-3"></canvas>
                <p id="ml-chart-note" class="mt-2 text-xs text-muted"></p>
            </section>

            <section class="panel p-5 min-w-0">
                <h2 class="text-sm font-bold">Motor encoder vs joint encoder</h2>
                <p class="mt-1 text-xs text-muted">Both as an angle at the joint, over the visible window. &Delta; = motor side &minus; joint encoder.</p>
                <canvas id="ml-xy" class="ml-xy mt-3"></canvas>
                <div id="ml-compare" class="mt-3"></div>
            </section>
        </div>

        <section class="panel p-5 mt-5">
            <h2 class="text-sm font-bold">Move</h2>
            <div class="flex flex-wrap items-end gap-3 mt-3">
                <label class="text-[11px] text-muted">Target (&deg; at the joint)
                    <div class="flex gap-1 mt-0.5">
                        <input id="ml-target" class="mini" style="width:100px" type="number" step="any" placeholder="deg">
                        <button id="ml-go" class="btn btn-outline btn-sm">Go</button>
                    </div>
                </label>
                <div class="flex flex-wrap gap-1">
                    ${[-45, -10, -1, 1, 10, 45].map(s => `<button class="btn btn-outline btn-sm" data-jog="${s}">${s > 0 ? '+' : ''}${s}&deg;</button>`).join('')}
                </div>
                <div class="ml-divider"></div>
                <label class="text-[11px] text-muted">Test pattern
                    <select id="ml-pattern" class="mini mt-0.5" style="width:170px">
                        <option value="square">Back and forth (steps)</option>
                        <option value="sine">Sine (tracking)</option>
                        <option value="triangle">Triangle (constant speed)</option>
                    </select>
                </label>
                <label class="text-[11px] text-muted">&plusmn; amplitude &deg;<input id="ml-pat-amp" class="mini mt-0.5" style="width:80px" type="number" step="any" value="20"></label>
                <label class="text-[11px] text-muted">period s<input id="ml-pat-period" class="mini mt-0.5" style="width:70px" type="number" step="any" min="0.2" value="2"></label>
                <label class="text-[11px] text-muted">cycles (0 = until stopped)<input id="ml-pat-cycles" class="mini mt-0.5" style="width:90px" type="number" min="0" step="1" value="5"></label>
                <button id="ml-pat-run" class="btn btn-blue btn-sm"><i data-lucide="play" class="w-4 h-4"></i> Run pattern</button>
            </div>
            <p id="ml-move-note" class="mt-2 text-xs text-muted">The pattern runs around the current position. Moves use the board's speed / acceleration limits and joint limits. A back-and-forth pattern is the best input for the backlash measurement.</p>
            <div id="ml-message" class="mt-3"></div>
        </section>

        <details id="ml-advanced" class="panel p-5 mt-5 ml-details">
            <summary class="text-sm font-bold cursor-pointer select-none"><i data-lucide="flask-conical" class="w-4 h-4 inline"></i> Advanced: PID tuning and step response</summary>
            <div class="grid lg:grid-cols-5 gap-5 mt-4">
                <div class="lg:col-span-2 min-w-0">
                    <div class="flex items-center justify-between">
                        <h3 class="text-sm font-semibold">Controller gains</h3>
                        <button id="ml-gains-reload" class="btn btn-outline btn-sm" title="Read the gains from the board"><i data-lucide="refresh-cw" class="w-3.5 h-3.5"></i></button>
                    </div>
                    <div id="ml-gains" class="mt-2"></div>
                    <div class="flex flex-wrap gap-2 mt-3">
                        <button id="ml-gains-apply" class="btn btn-blue btn-sm" title="Use these gains now (lost at restart)"><i data-lucide="check" class="w-4 h-4"></i> Apply</button>
                        <button id="ml-gains-save" class="btn btn-outline btn-sm" title="Apply and store in the board's flash"><i data-lucide="save" class="w-4 h-4"></i> Apply &amp; save to board</button>
                        <button id="ml-gains-copy" class="btn btn-outline btn-sm" title="Copy the gains as Arduino / odrivetool code"><i data-lucide="copy" class="w-4 h-4"></i> Copy as code</button>
                    </div>
                    <p id="ml-gains-note" class="mt-2 text-xs text-muted"></p>

                    <h3 class="text-sm font-semibold mt-6">Step-response test</h3>
                    <div class="flex flex-wrap items-end gap-2 mt-2">
                        <label class="text-[11px] text-muted">step &deg;<input id="ml-step-amp" class="mini mt-0.5" style="width:80px" type="number" step="any" value="10"></label>
                        <label class="text-[11px] text-muted">record s<input id="ml-step-dur" class="mini mt-0.5" style="width:70px" type="number" step="any" min="0.3" max="10" value="1.5"></label>
                        <label class="flex items-center gap-1 text-[11px] text-muted pb-2"><input id="ml-step-return" type="checkbox" checked> return to start</label>
                        <button id="ml-step-run" class="btn btn-blue btn-sm"><i data-lucide="activity" class="w-4 h-4"></i> Run step test</button>
                    </div>
                    <p class="mt-2 text-xs text-muted">The target jumps without a motion profile, so the graph shows the controller itself. Keep the step small (&le; 90&deg;), the joint free to move, and a hand near STOP.</p>
                    <div id="ml-step-metrics" class="mt-3"></div>
                </div>
                <div class="lg:col-span-3 min-w-0">
                    <canvas id="ml-step-chart" class="ml-chart"></canvas>
                    <div id="ml-step-history" class="mt-3 overflow-x-auto"></div>
                </div>
            </div>
        </details>
    </div>`;

    const $ = sel => root.querySelector(sel);

    // ------------------------------------------------------------ state helpers
    const ready = () => state.device?.state === 'connected' && state.robot?.detected;
    const names = () => state.robot?.hello?.joints || [];
    const caps = () => state.robot?.hello?.caps || [];
    const controlKind = k => state.robot?.hello?.ctl?.[k] || (latest(k)?.motor ? 'odrive' : 'none');
    const configJoint = k => state.robot?.config?.joints?.[k] || null;
    const latest = k => state.robot && telemetry?.joints?.[k];
    let telemetry = null;

    function driverType(k) {
        const drv = configJoint(k)?.drv?.type;
        if (drv) return drv;
        const kind = controlKind(k);
        return kind === 'odrive' ? 'odrive_can' : kind === 'none' ? 'none' : 'local';
    }

    function outputUnit(k) {
        const drv = driverType(k);
        if (drv === 'stepdir') return 'motor rad/s';
        if (drv === 'dc') return 'duty';
        return '';
    }

    // ------------------------------------------------------------ sample buffers
    function resetBuffers(count = names().length) {
        buffers = Array.from({ length: count }, () => ({ t: [], ...Object.fromEntries(FIELDS.map(f => [f, []])) }));
        lastMs = null;
    }

    function onSamples(payload) {
        const ms = payload.ms || [];
        const rows = payload.joints || [];
        if (rows.length !== buffers.length) resetBuffers(rows.length);
        const hostNow = performance.now();
        for (let i = 0; i < ms.length; i++) {
            let time;
            if (finite(ms[i])) {
                if (lastMs !== null && ms[i] < lastMs - 1000) resetBuffers(rows.length);   // board restarted
                lastMs = ms[i];
                time = ms[i] / 1000;
            } else {
                time = (hostNow - (ms.length - 1 - i) * 10) / 1000;
            }
            rows.forEach((row, k) => {
                const buffer = buffers[k];
                buffer.t.push(time);
                FIELDS.forEach(f => buffer[f].push(row[f]?.[i] ?? null));
            });
            if (recording && recording.rows.length < RECORD_MAX_ROWS) {
                const line = [time.toFixed(4)];
                rows.forEach(row => {
                    line.push(toDeg(row.tgt?.[i]), toDeg(row.pos?.[i]), toDeg(row.mpos?.[i]), toDeg(row.jpos?.[i]), toDeg(row.vel?.[i]), row.out?.[i] ?? null);
                });
                recording.rows.push(line);
            }
        }
        // trim old samples in chunks
        buffers.forEach(buffer => {
            const n = buffer.t.length;
            if (!n) return;
            const cutoff = buffer.t[n - 1] - BUFFER_SECONDS;
            if (buffer.t[0] < cutoff - 5) {
                let drop = 0;
                while (drop < n && buffer.t[drop] < cutoff) drop += 1;
                buffer.t.splice(0, drop);
                FIELDS.forEach(f => buffer[f].splice(0, drop));
            }
        });
        if (recording) updateRecordButton();
    }

    // Samples of joint k inside the visible window
    function windowData(k) {
        const buffer = buffers[k];
        if (!buffer || !buffer.t.length) return null;
        const end = paused && pausedAt !== null ? pausedAt : buffer.t[buffer.t.length - 1];
        const start = end - windowSec;
        let first = buffer.t.length - 1;
        while (first > 0 && buffer.t[first - 1] >= start) first -= 1;
        const slice = key => buffer[key].slice(first);
        let last = buffer.t.length;
        if (paused && pausedAt !== null) {
            while (last > first && buffer.t[last - 1] > end) last -= 1;
        }
        const cut = arr => arr.slice(0, last - first);
        const data = { x0: start, x1: end, t: cut(slice('t')) };
        FIELDS.forEach(f => {
            data[f] = cut(slice(f));
        });
        return data;
    }

    // ------------------------------------------------------------ drawing
    function draw() {
        frame = null;
        if (!visible) return;
        const data = windowData(joint);
        const series = [];
        let yLabel = 'deg';
        let y2Label = '';
        const deg = arr => arr.map(toDeg);
        const empty = ready() ? 'Waiting for telemetry…' : 'Connect a board (or start the simulated board) to see live data';
        if (data) {
            const t = data.t;
            const hasM = data.mpos.some(finite);
            const hasJ = data.jpos.some(finite);
            if (graph === 'position') {
                series.push({ label: 'target', color: COLORS.target, t, y: deg(data.tgt), dash: [6, 4] });
                series.push({ label: 'position', color: COLORS.pos, t, y: deg(data.pos), width: 2 });
                if (hasM && hasJ) {
                    series.push({ label: 'motor side', color: COLORS.motor, t, y: deg(data.mpos), width: 1, alpha: 0.7 });
                    series.push({ label: 'joint enc', color: COLORS.joint, t, y: deg(data.jpos), width: 1, alpha: 0.7 });
                }
            } else if (graph === 'compare') {
                series.push({ label: 'motor side', color: COLORS.motor, t, y: deg(data.mpos) });
                series.push({ label: 'joint encoder', color: COLORS.joint, t, y: deg(data.jpos) });
                if (hasM && hasJ) {
                    series.push({ label: 'Δ (right axis)', color: COLORS.diff, t, y: data.mpos.map((m, i) => (finite(m) && finite(data.jpos[i]) ? (m - data.jpos[i]) * DEG : null)), axis: 'right', width: 1.2 });
                    y2Label = 'Δ deg';
                }
            } else if (graph === 'velocity') {
                yLabel = 'deg/s';
                series.push({ label: 'velocity', color: COLORS.vel, t, y: deg(data.vel), width: 1.8 });
            } else {
                series.push({ label: 'error = target - position', color: COLORS.err, t, y: data.tgt.map((g, i) => (finite(g) && finite(data.pos[i]) ? (g - data.pos[i]) * DEG : null)) });
                if (data.out.some(finite)) {
                    series.push({ label: `output${outputUnit(joint) ? ` (${outputUnit(joint)})` : ''}`, color: COLORS.out, t, y: data.out, axis: 'right', width: 1.2 });
                    y2Label = outputUnit(joint) || 'output';
                }
            }
            drawTimeChart($('#ml-chart'), { series, x0: data.x0, x1: data.x1, yLabel, y2Label, xLabel: 'board time s', emptyText: empty });
            drawXYChart($('#ml-xy'), {
                series: hasM && hasJ ? [{ label: 'joint enc vs motor side', color: COLORS.joint, x: deg(data.mpos), y: deg(data.jpos) }] : [],
                xLabel: 'motor side (deg)', yLabel: 'joint encoder (deg)',
                emptyText: compareUnavailableText(),
            });
        } else {
            drawTimeChart($('#ml-chart'), { series: [], x0: 0, x1: 1, emptyText: empty });
            drawXYChart($('#ml-xy'), { series: [], emptyText: compareUnavailableText() });
        }
        const now = performance.now();
        if (now - lastStats > 250) {
            lastStats = now;
            renderCompare(data);
        }
        if (now - lastReadout > 100) {
            lastReadout = now;
            renderReadouts();
        }
        if (!paused) schedule();
    }

    function schedule() {
        if (!frame && visible) frame = requestAnimationFrame(draw);
    }

    function compareUnavailableText() {
        const cfg = configJoint(joint);
        if (!cfg) return 'Needs a motor-side position and a joint encoder';
        const hasJoint = ['quadrature', 'as5047', 'as5600'].includes(cfg.enc?.type);
        if (!hasJoint) return 'No joint encoder on this joint (add one in Hardware control)';
        if (!cfg.drv || cfg.drv.type === 'none') return 'No motor on this joint: nothing to compare';
        return 'Waiting for both positions…';
    }

    // ------------------------------------------------------------ panels
    function renderJointSelect() {
        const list = names();
        const key = list.join('|');
        if (key === jointKey) return;
        jointKey = key;
        if (joint >= list.length) joint = 0;
        $('#ml-joint').innerHTML = list.length
            ? list.map((n, i) => `<option value="${i}" ${i === joint ? 'selected' : ''}>Joint ${i + 1} · ${esc(n)}</option>`).join('')
            : '<option value="">no joints</option>';
        gains = null;
        loadGains();
        renderJointInfo();
    }

    function renderJointInfo() {
        const cfg = configJoint(joint);
        const kind = controlKind(joint);
        const chips = [];
        const drv = cfg?.drv?.type;
        if (drv === 'odrive_can') chips.push(`ODrive on CAN · node ${cfg.drv.node}`);
        else if (drv === 'stepdir') chips.push(`Stepper Step/Dir on ESP32 · ${kind === 'open' ? 'open loop' : 'ESP32 PID'}`);
        else if (drv === 'dc') chips.push(`DC motor ${cfg.drv.mode === 'in_in' ? 'IN1/IN2' : 'PWM/DIR'} on ESP32 · ESP32 PID`);
        else if (kind && kind !== 'none') chips.push(kind === 'odrive' ? 'ODrive' : kind === 'pid' ? 'ESP32 PID' : 'open loop');
        else chips.push('encoder only');
        if (cfg?.menc?.type) chips.push(`motor enc ${cfg.menc.type}`);
        if (['quadrature', 'as5047', 'as5600'].includes(cfg?.enc?.type)) chips.push(`joint enc ${cfg.enc.type}`);
        if (cfg?.fb === 'joint') chips.push('PID on joint encoder');
        if (finite(cfg?.gear) && cfg.gear !== 1) chips.push(`gear ${cfg.gear}:1`);
        $('#ml-joint-info').innerHTML = chips.map(c => `<span class="chip">${esc(c)}</span>`).join('');
    }

    function stateText(t) {
        if (!t) return '-';
        if (!t.motor) return t.online ? 'encoder ok' : 'encoder fault';
        if (t.fault) return 'FAULT';
        if (t.local) return t.state === 8 ? 'running' : t.state === 1 ? 'idle' : 'not started';
        return ODRIVE_STATES[t.state] || `state ${t.state}`;
    }

    function renderReadouts() {
        const t = latest(joint);
        const cell = (label, value, unit = '', cls = '') => `<div class="ml-readout ${cls}"><div class="k">${label}</div><div class="v val">${value}<span class="u">${unit}</span></div></div>`;
        const diff = t && finite(t.mpos) && finite(t.jpos) ? (t.mpos - t.jpos) * DEG : null;
        const error = t && finite(t.tgt) && finite(t.pos) ? (t.tgt - t.pos) * DEG : null;
        $('#ml-readouts').innerHTML = [
            cell('State', esc(stateText(t)), '', t?.fault ? 'bad' : t?.enabled ? 'ok' : ''),
            cell('Position', fmt(toDeg(t?.pos)), '°'),
            cell('Target', fmt(toDeg(t?.tgt)), '°'),
            cell('Error', fmt(error, 3), '°'),
            cell('Velocity', fmt(toDeg(t?.vel), 1), '°/s'),
            cell('Motor side', fmt(toDeg(t?.mpos)), '°', 'motor'),
            cell('Joint encoder', fmt(toDeg(t?.jpos)), '°', 'joint'),
            cell('Δ motor − joint', fmt(diff, 3), '°', 'diff'),
            cell('Output', fmt(t?.out, 3), outputUnit(joint) ? ` ${outputUnit(joint)}` : ''),
        ].join('');
    }

    function renderCompare(data) {
        const box = $('#ml-compare');
        if (!data || !data.mpos.some(finite) || !data.jpos.some(finite)) {
            box.innerHTML = `<div class="text-xs text-muted">${esc(compareUnavailableText())}. The comparison needs a motor-side position (ODrive encoder, motor encoder or counted steps) <i>and</i> an encoder on the joint output.</div>`;
            return;
        }
        const gear = configJoint(joint)?.gear;
        const stats = encoderCompare({ t: data.t, mpos: data.mpos, jpos: data.jpos, gear });
        const tracking = trackingStats(data.tgt, data.pos);
        const openLoop = controlKind(joint) === 'open';
        const row = (k, v) => `<div class="status-row"><span class="k">${k}</span><span class="v val">${v}</span></div>`;
        const deg = (v, d = 3) => (finite(v) ? `${(v * DEG).toFixed(d)}°` : '-');
        box.innerHTML = `
            ${row('Mean Δ (offset)', deg(stats.mean))}
            ${row('RMS Δ / max |Δ|', `${deg(stats.rms)} / ${deg(stats.maxAbs)}`)}
            ${row('Backlash (direction change)', stats.backlash === null ? '<span class="text-muted">move both ways</span>' : deg(Math.abs(stats.backlash)))}
            ${row('Drift of Δ', finite(stats.drift) ? `${(stats.drift * DEG).toFixed(3)}°/s` : '-')}
            ${row('Gear check', stats.gearSuggested === null ? '<span class="text-muted">needs &gt; 10° of travel</span>' : `${(stats.scale * 100).toFixed(2)} % → ${stats.gearSuggested.toFixed(3)}:1`)}
            ${row('Tracking error RMS (target − position)', deg(tracking.rms))}
            <ul class="mt-2 list-disc pl-5 text-xs space-y-0.5">${compareHints(stats, { localStepperOpenLoop: openLoop }).map(h => `<li>${esc(h)}</li>`).join('')}</ul>`;
    }

    function renderPill() {
        const pill = $('#ml-pill');
        const device = state.device || {};
        const robot = state.robot || {};
        let html = '';
        if (device.state !== 'connected') {
            pill.className = 'pill pill-warn';
            pill.innerHTML = '<span class="dot"></span>No board';
            html = `<div class="banner-note"><i data-lucide="info" class="w-4 h-4 mt-0.5 shrink-0"></i><span>No board connected. Connect one in <a class="text-blue-500" href="#/hardware">Hardware connection</a>, or try everything without hardware: <code>python tools/simulated_board.py --lab</code> (simulated stepper, DC motor and ODrive joints with backlash).</span></div>`;
        } else if (!robot.detected) {
            pill.className = 'pill pill-wait';
            pill.innerHTML = `<span class="dot"></span>${robot.restarting ? 'Board restarting' : 'Looking for library'}`;
            html = '<div class="banner-note"><i data-lucide="loader" class="w-4 h-4 mt-0.5 shrink-0"></i><span>Waiting for the DCLabRobot library on the board…</span></div>';
        } else {
            const hello = robot.hello || {};
            pill.className = 'pill pill-ok';
            pill.innerHTML = `<span class="dot"></span>DCLabRobot ${esc(hello.ver || '')}`;
            if (!caps().includes('tel_ext')) {
                html = '<div class="banner-warn"><i data-lucide="alert-triangle" class="w-4 h-4 shrink-0"></i><span>This board runs an older DCLabRobot: graphs show position and velocity only. Install DCLabRobot 0.3.0 for motor/joint encoder comparison, targets, PID output and tuning.</span></div>';
            }
            const tdrop = robot.status?.tdrop;
            if (tdrop) {
                html += `<div class="banner-warn mt-2"><i data-lucide="alert-triangle" class="w-4 h-4 shrink-0"></i><span>The board skipped ${tdrop} telemetry frames: the serial link is too slow for this rate. Lower the rate or use 921600 baud.</span></div>`;
            }
        }
        $('#ml-banner').innerHTML = html;
    }

    function renderButtons() {
        const ok = ready();
        const t = latest(joint);
        const motor = !!t?.motor || ['odrive', 'pid', 'open'].includes(controlKind(joint));
        ['#ml-enable', '#ml-disable', '#ml-go', '#ml-pat-run', '#ml-step-run'].forEach(sel => {
            $(sel).disabled = !ok || !motor;
        });
        root.querySelectorAll('[data-jog]').forEach(b => {
            b.disabled = !ok || !motor;
        });
        ['#ml-clear', '#ml-zero', '#ml-rate', '#ml-gains-reload'].forEach(sel => {
            $(sel).disabled = !ok;
        });
        $('#ml-stop').disabled = !ok;
        const tunable = ok && gains && gains.names?.length;
        ['#ml-gains-apply', '#ml-gains-save'].forEach(sel => {
            $(sel).disabled = !tunable;
        });
        $('#ml-gains-copy').disabled = !(gains && gains.names?.length);
        $('#ml-pat-run').innerHTML = pattern ? '<i data-lucide="square" class="w-4 h-4"></i> Stop pattern' : '<i data-lucide="play" class="w-4 h-4"></i> Run pattern';
        if (pattern) $('#ml-pat-run').disabled = false;
        $('#ml-pause').innerHTML = paused ? '<i data-lucide="play" class="w-4 h-4"></i> Resume' : '<i data-lucide="pause" class="w-4 h-4"></i> Pause';
        if (rate !== null) $('#ml-rate').value = String(rate);
        updateRecordButton();
        refreshIcons();
    }

    function updateRecordButton() {
        const button = $('#ml-record');
        if (recording) {
            const seconds = recording.rows.length > 1 ? Number(recording.rows[recording.rows.length - 1][0]) - Number(recording.rows[0][0]) : 0;
            button.classList.add('recording');
            button.innerHTML = `<span class="rec-dot"></span> Stop &amp; save (${seconds.toFixed(0)} s)`;
        } else {
            button.classList.remove('recording');
            button.innerHTML = '<i data-lucide="circle-dot" class="w-4 h-4"></i> Record';
        }
    }

    function showMessage(level, text, target = '#ml-message') {
        const el = $(target);
        if (!text) {
            el.innerHTML = '';
            return;
        }
        const cls = level === 'error' ? 'banner-err' : level === 'ok' ? 'banner-ok' : 'banner-note';
        const icon = level === 'error' ? 'x-circle' : level === 'ok' ? 'check-circle-2' : 'info';
        el.innerHTML = `<div class="${cls}"><i data-lucide="${icon}" class="w-4 h-4 mt-0.5 shrink-0"></i><span>${esc(text)}</span></div>`;
        refreshIcons();
    }

    async function send(label, fn, target = '#ml-message') {
        try {
            return await fn();
        } catch (err) {
            showMessage('error', `${label}: ${err.message}`, target);
            return null;
        }
    }

    const command = (cmd, value) => socket.request('robot.command', value === undefined ? { cmd, joint } : { cmd, joint, value });

    // ------------------------------------------------------------ gains
    async function loadGains() {
        gainsError = null;
        if (!ready()) {
            gains = null;
            renderGains();
            return;
        }
        if (!caps().includes('gains')) {
            gains = null;
            gainsError = 'This board runs an older DCLabRobot library: update it to 0.3.0 to tune gains from here.';
            renderGains();
            return;
        }
        const wanted = joint;
        try {
            const reply = await socket.request('robot.gains.get', { joint: wanted });
            if (wanted !== joint) return;
            gains = reply;
        } catch (err) {
            gains = null;
            gainsError = err.message;
        }
        renderGains();
    }

    function renderGains() {
        const box = $('#ml-gains');
        if (gainsError) {
            box.innerHTML = `<div class="text-xs text-muted">${esc(gainsError)}</div>`;
        } else if (!gains) {
            box.innerHTML = `<div class="text-xs text-muted">${ready() ? 'Reading gains…' : 'Connect a board to read its gains.'}</div>`;
        } else if (!gains.names?.length) {
            const text = gains.kind === 'open'
                ? 'Open-loop stepper: it counts steps, there is no PID to tune. Add a motor encoder (or use the joint encoder as feedback) in Hardware control to close the loop.'
                : 'This joint has no motor controller to tune (encoder only).';
            box.innerHTML = `<div class="text-xs text-muted">${esc(text)}</div>`;
        } else {
            const intro = gains.kind === 'odrive'
                ? 'ODrive cascaded loop (position P &rarr; velocity PI), sent over CAN. Units as in odrivetool.'
                : `ESP32 PID at 1 kHz on the ${gains.feedback === 'joint' ? 'joint' : 'motor'} encoder, output = ${gains.driver === 'stepdir' ? 'motor speed in rad/s (stepper)' : 'PWM duty -1..1 (DC motor)'}. Gains act on motor radians.`;
            box.innerHTML = `
                <p class="text-xs text-muted">${intro}</p>
                <div class="grid grid-cols-3 gap-2 mt-2">
                    ${gains.names.map(name => `<label class="text-[11px] text-muted" title="${esc(GAIN_HELP[name] || '')}">${esc(name)}
                        <input class="mini mt-0.5 val" type="number" step="any" data-gain="${esc(name)}" value="${finite(gains.gains?.[name]) ? Number(gains.gains[name].toPrecision(6)) : ''}"></label>`).join('')}
                </div>`;
        }
        const source = gains?.source;
        $('#ml-gains-note').textContent = gains?.names?.length
            ? (source === 'sketch'
                ? 'This board\'s sketch declares its hardware: "save" keeps the gains in flash on top of the sketch values. Copy them into the sketch when you are happy.'
                : 'Apply = try now (lost on restart). Apply & save = stored with the board configuration.')
            : '';
        renderButtons();
    }

    function readGainInputs() {
        const values = {};
        let bad = null;
        root.querySelectorAll('[data-gain]').forEach(input => {
            if (input.value === '') return;
            const n = Number(input.value);
            if (!Number.isFinite(n)) bad = input.dataset.gain;
            else values[input.dataset.gain] = n;
        });
        if (bad) throw new Error(`${bad} is not a number`);
        return values;
    }

    function gainsAsCode() {
        if (!gains?.names?.length) return '';
        const g = { ...gains.gains, ...readGainInputs() };
        const name = names()[joint] || `joint_${joint + 1}`;
        if (gains.kind === 'odrive') {
            return [
                `# odrivetool - joint "${name}"`,
                `odrv0.axis0.controller.config.pos_gain = ${g.pos_gain}`,
                `odrv0.axis0.controller.config.vel_gain = ${g.vel_gain}`,
                `odrv0.axis0.controller.config.vel_integrator_gain = ${g.vel_int_gain}`,
                'odrv0.save_configuration()',
            ].join('\n');
        }
        const id = name.replace(/[^A-Za-z0-9_]/g, '_');
        return `// DCLabRobot - joint "${name}"\n${id}_motor.pid(${g.kp}, ${g.ki}, ${g.kd})\n    .feedForward(${g.kff})\n    .integralLimit(${g.imax})\n    .outputLimit(${g.omax});`;
    }

    async function applyGains(save) {
        let values;
        try {
            values = readGainInputs();
        } catch (err) {
            showMessage('error', err.message, '#ml-gains-note');
            return;
        }
        if (!Object.keys(values).length) return;
        const reply = await send('Gains', () => socket.request('robot.gains.set', { joint, gains: values, save }, 4000), '#ml-gains-note');
        if (!reply) return;
        gains = reply;
        renderGains();
        $('#ml-gains-note').textContent = save
            ? (reply.saved ? 'Applied and saved on the board.' : 'Applied. The board could not save them (sketch-configured boards keep the sketch values at restart).')
            : 'Applied - try a step test. Not saved: the board goes back to its stored gains at restart.';
    }

    // ------------------------------------------------------------ step test
    async function runStepTest() {
        const amplitude = Number($('#ml-step-amp').value) / DEG;
        const duration = Number($('#ml-step-dur').value) || 1.5;
        if (!finite(amplitude) || amplitude === 0) {
            showMessage('error', 'Type a step size in degrees.', '#ml-step-metrics');
            return;
        }
        stopPattern();
        const button = $('#ml-step-run');
        button.disabled = true;
        button.innerHTML = '<i data-lucide="loader" class="w-4 h-4 spin"></i> Recording…';
        refreshIcons();
        if ((rate ?? 0) < 50) showMessage('info', 'Tip: 100 Hz telemetry or more gives a much better step graph (921600 baud).', '#ml-step-metrics');
        const result = await send('Step test', () => socket.request('robot.step_test', {
            joint, amplitude, duration, return_to_start: $('#ml-step-return').checked,
        }, (duration + 6) * 1000), '#ml-step-metrics');
        button.innerHTML = '<i data-lucide="activity" class="w-4 h-4"></i> Run step test';
        renderButtons();
        if (!result) return;
        steps.unshift({ ...result, run: (steps[0]?.run || 0) + 1 });
        steps = steps.slice(0, 8);
        renderStep();
    }

    function renderStep() {
        const current = steps.find(s => s.joint === joint);
        const sameJoint = steps.filter(s => s.joint === joint);
        const series = [];
        sameJoint.slice(1, 4).reverse().forEach(s => {
            series.push({ label: `run ${s.run}`, color: '#94a3b8', t: s.t, y: s.pos.map(toDeg), alpha: 0.45, width: 1.2 });
        });
        if (current) {
            series.push({ label: 'target', color: COLORS.target, t: current.t, y: current.tgt.map(toDeg), dash: [6, 4] });
            if (current.mpos.some(finite)) series.push({ label: 'motor side', color: COLORS.motor, t: current.t, y: current.mpos.map(toDeg), width: 1, alpha: 0.7 });
            series.push({ label: `position (run ${current.run})`, color: COLORS.pos, t: current.t, y: current.pos.map(toDeg), width: 2 });
        }
        const x1 = current ? Math.max(...current.t) : 1;
        const x0 = current ? Math.min(...current.t) : 0;
        drawTimeChart($('#ml-step-chart'), { series, x0, x1, yLabel: 'deg', xLabel: 's after the step', emptyText: 'Run a step test to see the response' });
        if (!current) {
            $('#ml-step-metrics').innerHTML = '';
            $('#ml-step-history').innerHTML = '';
            return;
        }
        const m = current.metrics || {};
        const row = (k, v) => `<div class="status-row"><span class="k">${k}</span><span class="v val">${v}</span></div>`;
        const ms = v => (finite(v) ? `${(v * 1000).toFixed(0)} ms` : '-');
        const jm = current.joint_metrics;
        $('#ml-step-metrics').innerHTML = `
            ${row('Measured on', esc(current.signal || 'position') + (current.signal === 'motor side' ? ' (the PID\'s sensor)' : ''))}
            ${row('Rise time (10-90 %)', ms(m.rise_time))}
            ${row('Overshoot', finite(m.overshoot_pct) ? `${m.overshoot_pct.toFixed(1)} %` : '-')}
            ${row('Settling time (2 %)', m.settled ? ms(m.settling_time) : '<span class="text-red-500">not settled</span>')}
            ${row('Steady-state error', finite(m.steady_state_error) ? `${(m.steady_state_error * DEG).toFixed(3)}°` : '-')}
            ${row('IAE', finite(m.iae) ? `${(m.iae * DEG).toFixed(3)} °·s` : '-')}
            ${jm ? row('Joint encoder (after the gearbox)', `overshoot ${finite(jm.overshoot_pct) ? jm.overshoot_pct.toFixed(1) : '-'} % · error ${finite(jm.steady_state_error) ? (jm.steady_state_error * DEG).toFixed(3) : '-'}°`) : ''}
            <ul class="mt-2 list-disc pl-5 text-xs space-y-0.5">${(current.hints || []).map(h => `<li>${esc(h)}</li>`).join('')}</ul>`;
        const gainText = s => (s.gains?.gains ? Object.entries(s.gains.gains).filter(([k]) => (s.gains.names || []).includes(k)).map(([k, v]) => `${k}=${Number(v.toPrecision(4))}`).join(' ') : '-');
        $('#ml-step-history').innerHTML = `
            <table class="hw-table">
                <thead><tr><th>Run</th><th>Step</th><th>Gains</th><th>Rise</th><th>Overshoot</th><th>Settling</th><th>SS error</th></tr></thead>
                <tbody>${sameJoint.map(s => `<tr>
                    <td>${s.run}</td><td class="val">${(s.amplitude * DEG).toFixed(1)}°</td><td class="val text-[11px]">${esc(gainText(s))}</td>
                    <td class="val">${ms(s.metrics?.rise_time)}</td>
                    <td class="val">${finite(s.metrics?.overshoot_pct) ? `${s.metrics.overshoot_pct.toFixed(1)} %` : '-'}</td>
                    <td class="val">${s.metrics?.settled ? ms(s.metrics.settling_time) : 'no'}</td>
                    <td class="val">${finite(s.metrics?.steady_state_error) ? `${(s.metrics.steady_state_error * DEG).toFixed(3)}°` : '-'}</td>
                </tr>`).join('')}</tbody>
            </table>`;
    }

    // ------------------------------------------------------------ test patterns
    function stopPattern(reason) {
        if (!pattern) return;
        clearTimeout(pattern.timer);
        pattern = null;
        if (reason) showMessage('info', reason);
        renderButtons();
    }

    function startPattern() {
        const t = latest(joint);
        if (!finite(t?.pos)) {
            showMessage('error', 'No position feedback from that joint yet.');
            return;
        }
        if (!t.enabled) {
            showMessage('error', 'Enable the joint first.');
            return;
        }
        const amplitude = Number($('#ml-pat-amp').value) / DEG;
        const period = Math.max(0.2, Number($('#ml-pat-period').value) || 2);
        const cycles = Math.max(0, Math.floor(Number($('#ml-pat-cycles').value) || 0));
        if (!finite(amplitude) || amplitude === 0) {
            showMessage('error', 'Type an amplitude in degrees.');
            return;
        }
        const kind = $('#ml-pattern').value;
        const center = t.pos;
        const started = performance.now();
        const target = joint;
        pattern = { timer: null, joint: target };
        let lastHalf = -1;
        const tick = async () => {
            if (!pattern || pattern.joint !== target) return;
            const live = latest(target);
            if (!ready() || live?.fault || !live?.enabled) {
                stopPattern(live?.fault ? 'Pattern stopped: the joint reported a fault.' : 'Pattern stopped: the joint is not enabled.');
                return;
            }
            const elapsed = (performance.now() - started) / 1000;
            if (cycles && elapsed >= cycles * period) {
                await command('position', center).catch(() => {});
                stopPattern('Pattern finished - back at the start position.');
                return;
            }
            const phase = (elapsed % period) / period;
            let value = null;
            if (kind === 'square') {
                const half = Math.floor(elapsed / (period / 2));
                if (half !== lastHalf) {
                    lastHalf = half;
                    value = center + (half % 2 === 0 ? amplitude : -amplitude);
                }
            } else if (kind === 'sine') {
                value = center + amplitude * Math.sin(2 * Math.PI * phase);
            } else {
                const tri = phase < 0.25 ? phase * 4 : phase < 0.75 ? 2 - phase * 4 : phase * 4 - 4;
                value = center + amplitude * tri;
            }
            if (value !== null) {
                try {
                    await command('position', value);
                } catch (err) {
                    stopPattern(`Pattern stopped: ${err.message}`);
                    return;
                }
            }
            if (pattern) pattern.timer = setTimeout(tick, kind === 'square' ? 20 : 40);
        };
        showMessage('info', `Running ${kind === 'square' ? 'back-and-forth' : kind} pattern ±${(amplitude * DEG).toFixed(1)}° around ${(center * DEG).toFixed(1)}°. STOP or Esc halts the motors.`);
        tick();
        renderButtons();
    }

    // ------------------------------------------------------------ CSV
    function download(name, text) {
        const blob = new Blob([text], { type: 'text/csv' });
        const link = document.createElement('a');
        link.href = URL.createObjectURL(blob);
        link.download = name;
        link.click();
        URL.revokeObjectURL(link.href);
    }

    function stamp() {
        return new Date().toISOString().replace(/[:T]/g, '-').slice(0, 19);
    }

    function windowCsv() {
        const data = windowData(joint);
        if (!data || !data.t.length) {
            showMessage('error', 'No data to export yet.');
            return;
        }
        const header = ['t_s', 'target_deg', 'position_deg', 'velocity_dps', 'motor_side_deg', 'joint_encoder_deg', 'diff_deg', 'output', 'enabled'];
        const rows = data.t.map((t, i) => [
            t.toFixed(4), toDeg(data.tgt[i]), toDeg(data.pos[i]), toDeg(data.vel[i]), toDeg(data.mpos[i]), toDeg(data.jpos[i]),
            finite(data.mpos[i]) && finite(data.jpos[i]) ? (data.mpos[i] - data.jpos[i]) * DEG : null, data.out[i], data.en[i] ? 1 : 0,
        ]);
        const name = (names()[joint] || `joint${joint + 1}`).replace(/[^A-Za-z0-9_-]/g, '_');
        download(`motorlab_${name}_${stamp()}.csv`, toCsv(header, rows));
    }

    function toggleRecording() {
        if (!recording) {
            recording = { rows: [], names: [...names()] };
            updateRecordButton();
            return;
        }
        const done = recording;
        recording = null;
        updateRecordButton();
        refreshIcons();
        if (!done.rows.length) {
            showMessage('error', 'Nothing was recorded (no telemetry arrived).');
            return;
        }
        const header = ['t_s'];
        done.names.forEach(n => {
            const id = n.replace(/[^A-Za-z0-9_-]/g, '_');
            header.push(`${id}_target_deg`, `${id}_position_deg`, `${id}_motor_side_deg`, `${id}_joint_encoder_deg`, `${id}_velocity_dps`, `${id}_output`);
        });
        download(`motorlab_recording_${stamp()}.csv`, toCsv(header, done.rows));
        showMessage('ok', `Saved ${done.rows.length} samples of ${done.names.length} joint(s).`);
    }

    // ------------------------------------------------------------ telemetry rate
    async function ensureRate() {
        if (rateSent || !ready() || !visible) return;
        rateSent = true;
        const wanted = Math.min(100, sustainableRate(state.device?.baud, names().length));
        const reply = await send('Telemetry rate', () => socket.request('robot.telemetry_rate', { hz: wanted }));
        if (reply) {
            rate = wanted;
            renderButtons();
            if (wanted < 100) {
                $('#ml-chart-note').textContent = `Telemetry set to ${wanted} Hz - the most ${state.device?.baud || ''} baud carries for ${names().length} joint(s). Use 921600 baud in the sketch (robot.begin(921600)) for 100 Hz graphs.`;
            } else {
                $('#ml-chart-note').textContent = `Telemetry ${wanted} Hz. Time axis = the board's clock.`;
            }
        }
    }

    // ------------------------------------------------------------ events
    root.addEventListener('click', async ev => {
        const button = ev.target.closest('button');
        if (!button || button.disabled) return;
        if (button.dataset.graph) {
            graph = button.dataset.graph;
            root.querySelectorAll('[data-graph]').forEach(b => b.classList.toggle('active', b.dataset.graph === graph));
            schedule();
            if (paused) draw();
            return;
        }
        if (button.dataset.jog !== undefined) {
            const t = latest(joint);
            if (!finite(t?.pos)) {
                showMessage('error', 'No position feedback from that joint yet.');
                return;
            }
            const base = finite(t.tgt) ? t.tgt : t.pos;
            const value = base + Number(button.dataset.jog) / DEG;
            $('#ml-target').value = (value * DEG).toFixed(1);
            await send('Move', () => command('position', value));
            return;
        }
        switch (button.id) {
            case 'ml-stop':
                stopAll();
                break;
            case 'ml-enable':
                if (await send('Enable', () => command('enable'))) showMessage('ok', 'Joint enabled.');
                break;
            case 'ml-disable':
                stopPattern();
                if (await send('Disable', () => command('disable'))) showMessage('ok', 'Joint disabled.');
                break;
            case 'ml-clear':
                await send('Clear faults', () => socket.request('robot.command', { cmd: 'clear_fault' }));
                break;
            case 'ml-zero':
                if (await send('Zero', () => command('zero'))) showMessage('ok', 'Joint zeroed (kept until the board restarts).');
                break;
            case 'ml-go': {
                const deg = parseFloat($('#ml-target').value);
                if (!Number.isFinite(deg)) {
                    showMessage('error', 'Type a target angle in degrees first.');
                    break;
                }
                await send('Move', () => command('position', deg / DEG));
                break;
            }
            case 'ml-pat-run':
                if (pattern) stopPattern('Pattern stopped.');
                else startPattern();
                break;
            case 'ml-pause':
                paused = !paused;
                pausedAt = paused ? (buffers[joint]?.t.at(-1) ?? null) : null;
                renderButtons();
                schedule();
                break;
            case 'ml-record':
                toggleRecording();
                break;
            case 'ml-csv':
                windowCsv();
                break;
            case 'ml-reset':
                resetBuffers();
                schedule();
                if (paused) draw();
                break;
            case 'ml-gains-reload':
                gains = null;
                renderGains();
                loadGains();
                break;
            case 'ml-gains-apply':
                applyGains(false);
                break;
            case 'ml-gains-save':
                applyGains(true);
                break;
            case 'ml-gains-copy':
                try {
                    await navigator.clipboard.writeText(gainsAsCode());
                    $('#ml-gains-note').textContent = 'Copied.';
                } catch {
                    $('#ml-gains-note').textContent = gainsAsCode();
                }
                break;
            case 'ml-step-run':
                runStepTest();
                break;
            default:
                break;
        }
    });

    $('#ml-joint').addEventListener('change', ev => {
        stopPattern('Pattern stopped (joint changed).');
        joint = Number(ev.target.value) || 0;
        gains = null;
        renderJointInfo();
        renderGains();
        loadGains();
        renderStep();
        renderButtons();
        schedule();
        if (paused) draw();
    });
    $('#ml-window').addEventListener('change', ev => {
        windowSec = Number(ev.target.value) || 10;
        schedule();
        if (paused) draw();
    });
    $('#ml-rate').addEventListener('change', async ev => {
        const hz = Number(ev.target.value);
        if (await send('Telemetry rate', () => socket.request('robot.telemetry_rate', { hz }))) {
            rate = hz;
            $('#ml-chart-note').textContent = `Telemetry ${hz} Hz.`;
        }
    });
    $('#ml-advanced').addEventListener('toggle', () => {
        if ($('#ml-advanced').open) {
            if (!gains) loadGains();
            renderStep();
        }
    });

    function stopAll() {
        stopPattern();
        socket.request('robot.command', { cmd: 'stop' })
            .then(() => showMessage('ok', 'STOP sent: all axes idle.'))
            .catch(err => showMessage('error', `STOP failed: ${err.message}. Cut motor power if needed.`));
    }

    document.addEventListener('keydown', ev => {
        if (ev.key === 'Escape' && visible && ready()) stopAll();
    });
    window.addEventListener('resize', () => {
        if (visible) {
            schedule();
            if (paused) draw();
            renderStep();
        }
    });

    socket.on('robot.samples', onSamples);
    socket.on('robot.telemetry', payload => {
        telemetry = payload;
    });
    socket.on('robot.state', () => {
        rateSent = rateSent && ready();
    });

    // ------------------------------------------------------------ public
    function update(next) {
        const wasReady = ready();
        state = next;
        if (!ready()) {
            stopPattern();
            rateSent = false;
        }
        if (names().length !== buffers.length) resetBuffers();
        renderJointSelect();
        renderPill();
        renderButtons();
        if (ready() && !wasReady) {
            renderJointInfo();
            loadGains();
        }
        ensureRate();
    }

    function onShow() {
        visible = true;
        const match = /[?&]j=(\d+)/.exec(location.hash);
        if (match && Number(match[1]) < Math.max(1, names().length)) {
            joint = Number(match[1]);
            jointKey = '';
            renderJointSelect();
            $('#ml-joint').value = String(joint);
            gains = null;
            loadGains();
        }
        renderJointInfo();
        renderPill();
        renderButtons();
        ensureRate();
        schedule();
        renderStep();
    }

    function onHide() {
        visible = false;
        stopPattern();
        if (frame) cancelAnimationFrame(frame);
        frame = null;
    }

    resetBuffers();
    renderJointSelect();
    renderPill();
    renderGains();
    renderButtons();
    return { update, onShow, onHide };
}
