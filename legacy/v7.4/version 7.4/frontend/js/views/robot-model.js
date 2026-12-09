// Robot model panel (beside Hardware control): choose a 6-DOF arm, a SCARA or a custom
// robot, set its arm lengths and joints as Denavit-Hartenberg parameters, and watch the
// simplified robot (3D + kinematic diagram). The selected joint is highlighted everywhere,
// new joints pop in, and in "Follow encoders" mode the model moves with the board.

import { esc, refreshIcons } from '../util.js';
import {
    PRESETS, DEG, MAX_JOINTS, MAX_ELEMENTS, forwardKinematics, rpyDegrees, newJoint, toCustom, validateModel,
    hardwareToModel, clampToRange, jointRange, isMoving, toolOf, JOINT_TYPES,
} from '../kinematics.js';
import { setJointType } from '../builder-catalog.js';
import { renderDiagram, VIEWS } from '../kinematic-diagram.js';
import { createViewer } from '../platform/render/cad-viewer.js';
import {
    selectJoint, onSelect, onAdded, announceAdded, publishModel, onHardware, getHardware, requestApplyJoints, publishPose,
    announceModelJointRemoved, onRequestModel,
} from '../joint-bus.js';

const STORAGE_KEY = 'dclab-robot-model-v1';
const CUSTOM_KEY = 'dclab-robot-model-custom-v1';
const SESSION_TO_PRESET = { articulated: 'articulated6', scara: 'scara' };
const WIGGLE_MS = 1400;
const ENCODER_LABELS = { driver: 'driver encoder', quadrature: 'AB encoder', as5047: 'AS5047', as5600: 'AS5600', none: 'no encoder' };

function load(key) {
    try {
        const value = JSON.parse(localStorage.getItem(key));
        if (value && Array.isArray(value.joints) && value.joints.length) return value;
    } catch {
        // ignore
    }
    return null;
}

const isNum = v => typeof v === 'number' && Number.isFinite(v);
const column3 = T => [T[0][3], T[1][3], T[2][3]];
const fmt = (v, d = 1) => (isNum(v) ? v.toFixed(d) : '-');

export function mountRobotModel(root, store, socket) {
    let state = store.get();
    let model = load(STORAGE_KEY);
    let modelIsAuto = !model;
    let selected = null;
    let mode = ['manual', 'follow', 'demo'].includes(new URLSearchParams(location.search).get('mode'))
        ? new URLSearchParams(location.search).get('mode')
        : 'manual';   // e.g. /?mode=follow#/hardware
    let showFrames = true;
    let diagramView = 'side';
    let manualQ = [];
    let displayQ = [];
    let telemetry = null;
    let hardware = getHardware();
    let wiggle = null;
    let viewer = null;
    let lastDiagram = 0;
    let lastReadout = 0;

    root.innerHTML = `
    <section class="panel p-6">
        <div class="flex flex-wrap items-start justify-between gap-3">
            <div>
                <h2 class="text-base font-bold">Robot model</h2>
                <p class="mt-1 text-xs text-muted">CAD-style model generated from the Denavit-Hartenberg parameters (edit a length and the parts follow). Joint <i>i</i> here = joint <i>i</i> in Hardware control. Open it in <a href="#/sim2" class="text-blue-500">Simulation 2.0</a> for IK, trajectories and URDF.</p>
            </div>
            <div class="flex flex-col items-end gap-2 hide-collapsed">
                <a href="#/builder" class="btn btn-primary btn-sm" title="Customise the robot like a loadout: joints, modules, end effector, base and paint"><i data-lucide="sparkles" class="w-4 h-4"></i> Open Robot Builder</a>
                <div class="segmented flex-wrap" id="rm-presets">
                    ${Object.entries(PRESETS).map(([key, p]) => `<button class="seg-btn" data-preset="${key}">${esc(p.label)}</button>`).join('')}
                </div>
            </div>
        </div>

        <div class="rm-viewer mt-4" id="rm-viewer">
            <div class="rm-toolbar">
                <div class="segmented" id="rm-modes">
                    <button class="seg-btn" data-mode="manual" title="Move joints with the sliders">Manual</button>
                    <button class="seg-btn" data-mode="follow" title="Move with the encoder values from the board">Follow encoders</button>
                    <button class="seg-btn" data-mode="demo" title="Sweep every joint">Demo</button>
                </div>
                <button class="icon-btn rm-icon" id="rm-frames" title="Show / hide D-H frames"><i data-lucide="axis-3d" class="w-4 h-4"></i></button>
                <button class="icon-btn rm-icon" id="rm-reframe" title="Reset view"><i data-lucide="scan" class="w-4 h-4"></i></button>
            </div>
            <div class="rm-badge" id="rm-badge"></div>
            <div class="rm-loading" id="rm-loading">Loading 3D view…</div>
        </div>

        <div class="mt-4">
            <div class="flex items-center justify-between gap-2">
                <h3 class="text-sm font-bold">Joint values</h3>
                <span id="rm-follow-note" class="text-[11px] text-muted"></span>
            </div>
            <div id="rm-values" class="mt-2 grid gap-1.5"></div>
            <div id="rm-tool" class="mt-2"></div>
        </div>

        <div class="grid md:grid-cols-5 gap-4 mt-5">
            <div class="md:col-span-3">
                <div class="flex items-center justify-between gap-2">
                    <h3 class="text-sm font-bold">Kinematic diagram</h3>
                    <select id="rm-view" class="mini" style="width:auto">
                        ${Object.entries(VIEWS).map(([key, v]) => `<option value="${key}">${esc(v.label)}</option>`).join('')}
                    </select>
                </div>
                <div id="rm-diagram" class="kd-box mt-2"></div>
            </div>
            <div class="md:col-span-2">
                <h3 class="text-sm font-bold" id="rm-pose-title">End effector (frame {<span id="rm-n">n</span>})</h3>
                <div id="rm-pose" class="mt-2 subtle-box p-3 text-xs"></div>
            </div>
        </div>

        <div id="rm-lengths-wrap" class="mt-5">
            <h3 class="text-sm font-bold">Arm lengths</h3>
            <div id="rm-lengths" class="grid grid-cols-2 md:grid-cols-4 gap-2 mt-2"></div>
        </div>

        <div class="mt-5">
            <div class="flex flex-wrap items-center justify-between gap-2">
                <h3 class="text-sm font-bold">Joints &amp; D-H parameters <span id="rm-name" class="text-muted font-normal"></span></h3>
                <div class="flex gap-2">
                    <button id="rm-add" class="btn btn-outline btn-sm"><i data-lucide="plus" class="w-4 h-4"></i> Add joint</button>
                    <button id="rm-apply" class="btn btn-outline btn-sm" title="Use these joint names and count in Hardware control"><i data-lucide="arrow-left-right" class="w-4 h-4"></i> Use in Hardware control</button>
                </div>
            </div>
            <div class="mt-2 overflow-x-auto"><table class="hw-table" id="rm-dh"></table></div>
            <div id="rm-errors" class="mt-2"></div>
        </div>

        <details class="mt-5 rm-details">
            <summary class="text-sm font-bold cursor-pointer">What are Denavit-Hartenberg (D-H) parameters?</summary>
            <div class="mt-3 text-xs leading-relaxed space-y-2">
                <p>The D-H convention puts one coordinate frame <b>{i}</b> on every link, so that each joint is described by only <b>four numbers</b>. Joint <i>i</i> rotates about (R) or slides along (P) the axis <b>z<sub>i-1</sub></b>. The axis <b>x<sub>i</sub></b> is the common perpendicular between z<sub>i-1</sub> and z<sub>i</sub>. Frame {0} is the base.</p>
                <table class="hw-table">
                    <thead><tr><th>Parameter</th><th>Meaning</th><th>Variable for</th></tr></thead>
                    <tbody>
                        <tr><td><b>&theta;<sub>i</sub></b></td><td>angle from x<sub>i-1</sub> to x<sub>i</sub>, measured about z<sub>i-1</sub></td><td>revolute joint (&theta; = offset + q)</td></tr>
                        <tr><td><b>d<sub>i</sub></b></td><td>distance from o<sub>i-1</sub> along z<sub>i-1</sub> to the common perpendicular</td><td>prismatic joint (d = offset + q)</td></tr>
                        <tr><td><b>a<sub>i</sub></b></td><td>length of the common perpendicular, measured along x<sub>i</sub> (the "link length")</td><td>constant</td></tr>
                        <tr><td><b>&alpha;<sub>i</sub></b></td><td>twist from z<sub>i-1</sub> to z<sub>i</sub>, measured about x<sub>i</sub></td><td>constant</td></tr>
                    </tbody>
                </table>
                <p>Each joint gives one transform, applied in this order:</p>
                <div class="rm-matrix-eq">
                    <span>A<sub>i</sub> = Rot<sub>z</sub>(&theta;<sub>i</sub>) &middot; Trans<sub>z</sub>(d<sub>i</sub>) &middot; Trans<sub>x</sub>(a<sub>i</sub>) &middot; Rot<sub>x</sub>(&alpha;<sub>i</sub>) =</span>
                    <div class="rm-matrix">
                        <span>c&theta;</span><span>-s&theta; c&alpha;</span><span>s&theta; s&alpha;</span><span>a c&theta;</span>
                        <span>s&theta;</span><span>c&theta; c&alpha;</span><span>-c&theta; s&alpha;</span><span>a s&theta;</span>
                        <span>0</span><span>s&alpha;</span><span>c&alpha;</span><span>d</span>
                        <span>0</span><span>0</span><span>0</span><span>1</span>
                    </div>
                </div>
                <p>Chaining them gives the pose of the tool in the base frame: <b>T<sub>0</sub><sup>n</sup> = A<sub>1</sub> A<sub>2</sub> &hellip; A<sub>n</sub></b> (forward kinematics). The panel above shows this matrix live.</p>
                <p>In the 3D view and the diagram, <span style="color:#ef4444">x is red</span>, <span style="color:#22c55e">y is green</span> and <span style="color:#3b82f6">z is blue</span>. In the drawn robot, each link is its two D-H segments: <b>d</b> along z<sub>i-1</sub>, then <b>a</b> along x<sub>i</sub>. The "zero pose" is the pose with every joint variable q = 0; use the &theta; and d offsets to choose it, so it matches the position where your encoders read 0.</p>
            </div>
        </details>
    </section>`;

    const $ = sel => root.querySelector(sel);

    // ------------------------------------------------------------ model state
    function presetForSession() {
        return SESSION_TO_PRESET[state.session?.robot_type] || 'articulated6';
    }

    function setModel(next, { save = true, reframe = false } = {}) {
        model = next;
        const n = model.joints.length;
        manualQ = model.joints.map((j, i) => clampToRange(j, manualQ[i] ?? 0));
        displayQ = model.joints.map((_, i) => displayQ[i] ?? manualQ[i]);
        if (selected !== null && selected >= n) selected = null;
        if (save) {
            modelIsAuto = false;
            try {
                localStorage.setItem(STORAGE_KEY, JSON.stringify(model));
                if (model.kind === 'custom') localStorage.setItem(CUSTOM_KEY, JSON.stringify(model));
            } catch {
                // storage unavailable
            }
        }
        publishModel(model);
        viewer?.setModel(model, { reframe });
        renderAll();
    }

    if (!model) model = PRESETS[presetForSession()].build();
    manualQ = model.joints.map(() => 0);
    displayQ = manualQ.slice();
    publishModel(model);

    // ------------------------------------------------------------ rendering
    function renderPresets() {
        root.querySelectorAll('[data-preset]').forEach(b => b.classList.toggle('active', b.dataset.preset === model.kind));
        $('#rm-name').textContent = `- ${model.name}`;
        const frameN = $('#rm-n');
        if (frameN) frameN.textContent = model.joints.length;   // the TCP readout replaces this title
    }

    function renderLengths() {
        const lengths = model.lengths || [];
        $('#rm-lengths-wrap').classList.toggle('hidden', !lengths.length);
        $('#rm-lengths').innerHTML = lengths.map((l, k) => `
            <label class="text-[11px] text-muted">${esc(l.label)} <span class="opacity-70">(J${l.joint + 1} ${l.param})</span>
                <div class="flex items-center gap-1"><input class="mini" type="number" step="1" min="0" data-length="${k}" value="${model.joints[l.joint][l.param]}"><span>mm</span></div>
            </label>`).join('');
    }

    function renderTable() {
        const rows = model.joints.map((j, i) => {
            const p = j.type === 'P';
            const rotary = j.type === 'R' || j.type === 'C';
            const ranged = j.type === 'R' || j.type === 'P';
            const cell = (key, unit, variable) => `
                <td><div class="flex items-center gap-1"><input class="mini ${variable ? 'rm-var' : ''}" style="width:68px" type="number" step="any" data-dh="${i}.${key}" value="${j[key]}"${variable ? ` title="${key === 'theta' ? '&theta;' : 'd'} = offset + q (joint variable)"` : ''}><span class="text-[10px] text-muted">${unit}</span></div></td>`;
            return `
            <tr data-row="${i}" class="${selected === i ? 'row-sel' : ''}">
                <td class="font-semibold">J${i + 1}</td>
                <td><input class="mini" style="width:112px" maxlength="15" data-dh="${i}.name" value="${esc(j.name)}"></td>
                <td><select class="mini" style="width:58px" data-dh="${i}.type" title="R revolute · C continuous · P prismatic · F fixed">${Object.entries(JOINT_TYPES).map(([key, t]) => `<option value="${key}" ${j.type === key ? 'selected' : ''} title="${t.label}">${key}</option>`).join('')}</select></td>
                ${cell('theta', '&deg;', rotary)}
                ${cell('d', 'mm', p)}
                ${cell('a', 'mm', false)}
                ${cell('alpha', '&deg;', false)}
                <td>${ranged
                    ? `<div class="flex gap-1"><input class="mini" style="width:58px" type="number" step="any" data-dh="${i}.min" value="${j.min}"><input class="mini" style="width:58px" type="number" step="any" data-dh="${i}.max" value="${j.max}"></div>`
                    : `<span class="text-muted text-[11px]">${j.type === 'C' ? 'endless (&plusmn;360&deg; in the sliders)' : 'fixed - no motion'}</span>`}</td>
                <td>${p ? `<input class="mini" style="width:56px" type="number" step="any" min="0" data-dh="${i}.lead" value="${j.lead}" title="Lead: mm per joint (screw) turn - converts the board value">` : '<span class="text-muted">-</span>'}</td>
                <td><button class="icon-btn" style="width:30px;height:30px" data-remove="${i}" title="Remove joint" ${model.joints.length <= 1 ? 'disabled' : ''}><i data-lucide="trash-2" class="w-3.5 h-3.5"></i></button></td>
            </tr>`;
        });
        $('#rm-dh').innerHTML = `
            <thead><tr><th>i</th><th>Name</th><th>Type</th><th>&theta;<sub>i</sub></th><th>d<sub>i</sub></th><th>a<sub>i</sub></th><th>&alpha;<sub>i</sub></th><th>Range (&deg; / mm)</th><th>Lead</th><th></th></tr></thead>
            <tbody>${rows.join('')}</tbody>`;
        $('#rm-add').disabled = model.joints.length >= MAX_ELEMENTS || model.joints.filter(isMoving).length >= MAX_JOINTS;
        const errors = validateModel(model);
        $('#rm-errors').innerHTML = errors.length
            ? `<div class="banner-err"><i data-lucide="x-circle" class="w-4 h-4 mt-0.5 shrink-0"></i><span>${errors.map(esc).join('<br>')}</span></div>`
            : '';
    }

    // Hardware joint that drives model joint i (Hardware control > "Model joint" column)
    function hardwareJointFor(i) {
        hardware = getHardware() || hardware;   // always the latest Hardware control draft
        return hardware?.joints?.find(j => j.model === i) || null;
    }

    // Telemetry row of model joint i: the board reports joints in its own order, matched by name
    function telemetryIndexFor(i) {
        const hw = hardwareJointFor(i);
        if (!hw) return null;
        const boardNames = state.robot?.hello?.joints || [];
        const k = boardNames.indexOf(hw.name);
        if (k >= 0) return k;
        // Names differ (e.g. hardware declared in the sketch): match the ODrive CAN ID
        if (hw.driver === 'odrive_can') {
            const boardJoints = state.robot?.config?.joints || [];
            const byNode = boardJoints.findIndex(j => j?.drv?.type === 'odrive_can' && j.drv.node === Number(hw.node));
            if (byNode >= 0) return byNode;
        }
        return null;
    }

    function telemetryFor(i) {
        const k = telemetryIndexFor(i);
        return k === null ? null : telemetry?.joints?.[k] || null;
    }

    function hardwareInfo(i) {
        const hw = hardwareJointFor(i);
        if (!hw) return { text: 'no hardware joint', cls: 'chip-warn' };
        const parts = [];
        if (hw.driver === 'odrive_can') parts.push(`CAN ID ${hw.node}`);
        if (hw.driver === 'stepdir') parts.push(hw.mencType && hw.mencType !== 'none' ? 'ESP32 stepper + PID' : 'ESP32 stepper');
        if (hw.driver === 'pwm_dc') parts.push('ESP32 DC motor + PID');
        if (hw.calibrated) parts.push('✓ calibrated');
        if (hw.encoder && hw.encoder !== 'driver') parts.push(ENCODER_LABELS[hw.encoder] || hw.encoder);
        if (hw.driver === 'none' && (!hw.encoder || hw.encoder === 'none')) parts.push('not set');
        return { text: `HW "${hw.name}" · ${parts.join(' · ')}`, cls: '' };
    }

    function jointStatus(i) {
        const t = telemetryFor(i);
        if (!t || !state.robot?.detected) return null;
        if (t.fault) return 'fault';
        return t.online ? 'online' : null;
    }

    function renderValues() {
        const rows = model.joints.map((j, i) => {
            const [lo, hi] = jointRange(j);
            const p = j.type === 'P';
            if (j.type === 'F') {
                return `
            <div class="rm-value rm-value-fixed ${selected === i ? 'row-sel' : ''}" data-row="${i}">
                <span class="rm-jn">J${i + 1}</span>
                <span class="rm-name" title="${esc(j.name)}">${esc(j.name)}</span>
                <span class="text-[11px] text-muted">fixed bracket - no motor</span>
                <span class="val rm-num">-</span>
                <span class="chip">fixed</span>
            </div>`;
            }
            const info = hardwareInfo(i);
            const status = jointStatus(i);
            return `
            <div class="rm-value ${selected === i ? 'row-sel' : ''}" data-row="${i}">
                <span class="rm-jn">J${i + 1}</span>
                <span class="rm-name" title="${esc(j.name)}">${esc(j.name)}</span>
                <input type="range" class="rm-slider" data-slider="${i}" min="${lo}" max="${hi}" step="${p ? 0.5 : 0.002}" value="${manualQ[i]}" ${mode !== 'manual' ? 'disabled' : ''}>
                <span class="val rm-num" id="rm-val-${i}">-</span>
                <span class="chip ${info.cls} ${status === 'fault' ? 'chip-err' : ''}" title="Hardware control joint ${i + 1}">${status ? `<span class="sys-dot ${status === 'fault' ? 'warn' : 'ok'}"></span>` : ''}${esc(info.text)}</span>
            </div>`;
        });
        renderTool();
        hardware = getHardware() || hardware;
        const unlinked = (hardware?.joints || []).filter(j => typeof j.model !== 'number' || j.model >= model.joints.length);
        $('#rm-values').innerHTML = rows.join('') + (unlinked.length
            ? `<p class="text-[11px] text-orange-500">Not linked to a model joint: ${unlinked.map(j => `"${esc(j.name)}"`).join(', ')} - pick one in Hardware control &gt; Model joint, or add a joint here.</p>`
            : '');
    }

    // End effector line: type, TCP length and (grippers) the opening slider
    function renderTool() {
        const tool = toolOf(model);
        const grip = tool.spec.fingers
            ? `<input type="range" class="rm-slider" id="rm-grip" min="0" max="1" step="0.01" value="${tool.open}" title="Gripper opening">
               <span class="val rm-num" id="rm-grip-val">${Math.round(tool.open * (tool.spec.stroke || 0))} mm</span>`
            : '<span></span><span></span>';
        $('#rm-tool').innerHTML = `
            <div class="rm-value rm-value-tool">
                <span class="rm-jn"><i data-lucide="hand" class="w-3.5 h-3.5"></i></span>
                <span class="rm-name">${esc(tool.spec.label)}${tool.length ? ` · TCP ${tool.length} mm` : ''}</span>
                ${grip}
                <a href="#/builder" class="chip" title="Change the end effector in the Robot Builder">change</a>
            </div>`;
    }

    function renderModeNote() {
        root.querySelectorAll('[data-mode]').forEach(b => b.classList.toggle('active', b.dataset.mode === mode));
        let note = '';
        if (mode === 'follow') {
            if (!state.robot?.detected) note = 'Waiting for a DCLabRobot board - connect it in the Hardware connection panel.';
            else if (!telemetry?.joints?.length) note = 'Board connected - waiting for encoder values…';
            else {
                const following = model.joints.filter((_, i) => telemetryFor(i)).length;
                note = following
                    ? `Following ${following} joint(s) from the board, live.`
                    : 'No model joint is linked to a joint on the board yet (check the names / "Model joint" in Hardware control, then Send to board).';
            }
        } else if (mode === 'demo') {
            note = 'Demo: every joint sweeps through its range.';
        } else {
            note = 'Drag a slider, or click a joint in the 3D view or the diagram.';
        }
        $('#rm-follow-note').textContent = note;
        root.querySelectorAll('[data-slider]').forEach(s => { s.disabled = mode !== 'manual'; });
    }

    function renderBadge() {
        const badge = $('#rm-badge');
        if (selected === null || !model.joints[selected]) {
            badge.innerHTML = `<span class="text-muted">${esc(model.name)} · ${model.joints.length} joints</span>`;
            return;
        }
        const j = model.joints[selected];
        const info = j.type === 'F' ? { text: 'no motor' } : hardwareInfo(selected);
        const how = { R: 'revolute about', C: 'continuous about', P: 'prismatic along', F: 'fixed, frame' }[j.type] || '';
        badge.innerHTML = `<span class="rm-badge-sel">J${selected + 1} · ${esc(j.name)}</span> <span class="text-muted">${how} z<sub>${selected}</sub> · ${esc(info.text)}</span>`;
    }

    function renderAll() {
        renderPresets();
        renderLengths();
        renderTable();
        renderValues();
        renderModeNote();
        renderBadge();
        drawDiagram(true);
        updateReadout(true);
        refreshIcons();
    }

    function drawDiagram(force = false) {
        const now = performance.now();
        if (!force && now - lastDiagram < 90) return;
        lastDiagram = now;
        const status = model.joints.map((_, i) => jointStatus(i));
        $('#rm-diagram').innerHTML = renderDiagram(model, displayQ, { view: diagramView, selected, showFrames, status });
    }

    function updateReadout(force = false) {
        const now = performance.now();
        if (!force && now - lastReadout < 120) return;
        lastReadout = now;
        const fk = forwardKinematics(model, displayQ);
        const tool = toolOf(model);
        const T = tool.length ? fk.tcp : fk.tool;
        const [x, y, z] = column3(T);
        const [roll, pitch, yaw] = rpyDegrees(T);
        const cells = T.map(row => row.map((v, c) => `<span>${c === 3 ? fmt(v, 1) : fmt(v, 3)}</span>`).join('')).join('');
        $('#rm-pose-title').innerHTML = tool.length
            ? `Tool point (TCP, ${tool.length} mm past frame {${model.joints.length}})`
            : `End effector (frame {${model.joints.length}})`;
        $('#rm-pose').innerHTML = `
            <div class="grid grid-cols-3 gap-2">
                <div><div class="text-muted">x</div><div class="val text-sm font-semibold">${fmt(x)} mm</div></div>
                <div><div class="text-muted">y</div><div class="val text-sm font-semibold">${fmt(y)} mm</div></div>
                <div><div class="text-muted">z</div><div class="val text-sm font-semibold">${fmt(z)} mm</div></div>
                <div><div class="text-muted">roll</div><div class="val">${fmt(roll)}&deg;</div></div>
                <div><div class="text-muted">pitch</div><div class="val">${fmt(pitch)}&deg;</div></div>
                <div><div class="text-muted">yaw</div><div class="val">${fmt(yaw)}&deg;</div></div>
            </div>
            <div class="mt-3 text-muted">${model.base && model.base.mount && model.base.mount !== 'floor' || model.base?.height ? 'T<sub>base</sub> &middot; ' : ''}T<sub>0</sub><sup>${model.joints.length}</sup> = A<sub>1</sub>&hellip;A<sub>${model.joints.length}</sub>${tool.length ? ` &middot; T<sub>z</sub>(${tool.length})` : ''}</div>
            <div class="rm-matrix rm-matrix-num mt-1">${cells}</div>`;
        model.joints.forEach((j, i) => {
            const el = $(`#rm-val-${i}`);
            if (el) el.textContent = j.type === 'P' ? `${fmt(displayQ[i])} mm` : `${fmt(displayQ[i] / DEG)}°`;
            if (j.type === 'F') return;
            if (mode !== 'manual') {
                const slider = root.querySelector(`[data-slider="${i}"]`);
                if (slider) slider.value = displayQ[i];   // the slider shows where the robot is
            }
        });
    }

    // ------------------------------------------------------------ pose loop
    function targetPose(now) {
        return model.joints.map((j, i) => {
            if (j.type === 'F') return 0;
            let q = manualQ[i];
            if (mode === 'follow') {
                const value = hardwareToModel(j, telemetryFor(i)?.pos);
                if (value !== null) q = value;
            } else if (mode === 'demo') {
                const [lo, hi] = j.type === 'C' ? [-Math.PI, Math.PI] : jointRange(j);
                const mid = (lo + hi) / 2;
                q = mid + ((hi - lo) / 2) * 0.6 * Math.sin(now / 1400 + i * 1.3);
            }
            if (wiggle && wiggle.index === i && mode !== 'follow') {
                const k = (now - wiggle.start) / WIGGLE_MS;
                if (k < 1) {
                    const [lo, hi] = jointRange(j);
                    const amp = Math.min(j.type === 'P' ? 20 : 18 * DEG, (hi - lo) / 5);
                    q = clampToRange(j, q + amp * Math.sin(k * Math.PI * 4) * (1 - k));
                }
            }
            return q;
        });
    }

    let lastFrame = performance.now();
    let lastPublished = 0;
    function tick(now) {
        requestAnimationFrame(tick);
        if (now - lastPublished > 33 && displayQ.length) {
            lastPublished = now;
            publishPose(displayQ.slice());   // Simulation 2.0 can mirror this pose, even while this panel is hidden
        }
        if (root.offsetParent === null) {
            displayQ = targetPose(now);      // keep following (encoders / demo) while hidden
            return;
        }
        const dt = Math.min(0.1, (now - lastFrame) / 1000);
        lastFrame = now;
        const target = targetPose(now);
        const k = mode === 'follow' ? Math.min(1, dt * 18) : Math.min(1, dt * 12);
        displayQ = target.map((q, i) => (displayQ[i] ?? q) + (q - (displayQ[i] ?? q)) * k);
        if (viewer) {
            viewer.setPose(displayQ);
            viewer.setStatus(model.joints.map((_, i) => jointStatus(i)));
        }
        drawDiagram();
        updateReadout();
    }
    requestAnimationFrame(tick);

    // ------------------------------------------------------------ selection
    function setSelected(index, { animate = true, broadcast = true } = {}) {
        selected = index;
        if (animate && index !== null) wiggle = { index, start: performance.now() };
        viewer?.setSelected(index);
        root.querySelectorAll('[data-row]').forEach(el => el.classList.toggle('row-sel', Number(el.dataset.row) === index));
        renderBadge();
        drawDiagram(true);
        if (broadcast) selectJoint(index, 'model');
    }

    onSelect(({ index, source }) => {
        if (source === 'model') return;
        setSelected(index, { broadcast: false });
    });

    onAdded(({ index, source }) => {
        if (source === 'model') return;
        if (index < model.joints.length) viewer?.markAdded(index);
    });

    // The Robot Builder hands over a finished robot (keeps the joint values where they still fit)
    onRequestModel(({ model: next, reframe }) => {
        if (!next?.joints?.length) return;
        if (next.joints.length !== model.joints.length) {
            manualQ = [];
            displayQ = [];
        }
        setModel(JSON.parse(JSON.stringify(next)), { reframe: reframe ?? true });
    });

    onHardware(draft => {
        hardware = draft;
        renderValues();
        renderBadge();
        renderModeNote();
    });

    socket.on('robot.telemetry', payload => {
        const first = !telemetry;
        telemetry = payload;
        if (first) renderModeNote();
    });

    // ------------------------------------------------------------ events
    root.addEventListener('click', ev => {
        const button = ev.target.closest('button');
        const row = ev.target.closest('[data-row]');
        const diagramJoint = ev.target.closest('[data-joint]');

        if (diagramJoint && root.querySelector('#rm-diagram').contains(diagramJoint)) {
            setSelected(Number(diagramJoint.dataset.joint));
            return;
        }
        if (button?.dataset.preset) {
            const key = button.dataset.preset;
            if (key === model.kind) return;
            const next = key === 'custom' ? (load(CUSTOM_KEY) || PRESETS.custom.build()) : PRESETS[key].build();
            manualQ = [];
            displayQ = [];
            selected = null;
            setModel(next, { reframe: true });
            return;
        }
        if (button?.dataset.mode) {
            mode = button.dataset.mode;
            renderModeNote();
            return;
        }
        if (button?.dataset.remove !== undefined) {
            const index = Number(button.dataset.remove);
            const next = toCustom(model);
            next.joints = model.joints.filter((_, i) => i !== index);
            manualQ.splice(index, 1);
            displayQ.splice(index, 1);
            if (selected === index) selected = null;
            else if (selected !== null && selected > index) selected -= 1;
            setModel(next);
            announceModelJointRemoved(index);
            setSelected(selected, { animate: false });   // re-share the shifted selection
            return;
        }
        if (button?.id === 'rm-add') {
            const next = toCustom(model);
            next.joints = [...model.joints, newJoint(model.joints.length)];
            setModel(next);
            const index = next.joints.length - 1;
            viewer?.markAdded(index);
            announceAdded(index, 'model');
            setSelected(index);
            return;
        }
        if (button?.id === 'rm-apply') {
            const moving = model.joints.map((j, i) => ({ name: j.name, i })).filter(({ i }) => model.joints[i].type !== 'F');
            requestApplyJoints(moving.map(m => m.name), moving.map(m => m.i));
            return;
        }
        if (button?.id === 'rm-frames') {
            showFrames = !showFrames;
            button.classList.toggle('active', showFrames);
            viewer?.setShowFrames(showFrames);
            drawDiagram(true);
            return;
        }
        if (button?.id === 'rm-reframe') {
            viewer?.frameRobot();
            return;
        }
        if (row && !button && ev.target.tagName !== 'INPUT' && ev.target.tagName !== 'SELECT') {
            setSelected(Number(row.dataset.row));
        }
    });

    root.addEventListener('focusin', ev => {
        const row = ev.target.closest('[data-row]');
        if (row && Number(row.dataset.row) !== selected) setSelected(Number(row.dataset.row), { animate: false });
    });

    root.addEventListener('input', ev => {
        const el = ev.target;
        if (el.id === 'rm-grip') {
            const tool = toolOf(model);
            model.tool = { type: tool.type, length: tool.length, open: Number(el.value) };
            const label = $('#rm-grip-val');
            if (label) label.textContent = `${Math.round(model.tool.open * (tool.spec.stroke || 0))} mm`;
            saveSilently();
            return;
        }
        if (el.dataset.slider !== undefined) {
            const i = Number(el.dataset.slider);
            manualQ[i] = Number(el.value);
            if (selected !== i) setSelected(i, { animate: false });
            return;
        }
        if (el.dataset.length !== undefined) {
            const spec = model.lengths[Number(el.dataset.length)];
            const value = Number(el.value);
            if (!Number.isFinite(value)) return;
            model.joints[spec.joint][spec.param] = value;
            saveSilently();
            return;
        }
        if (el.dataset.dh && el.tagName === 'INPUT') {
            const [index, key] = el.dataset.dh.split('.');
            const joint = model.joints[Number(index)];
            if (key === 'name') {
                joint.name = el.value.replace(/[^A-Za-z0-9_\- ]/g, '').slice(0, 15);
            } else {
                const value = Number(el.value);
                if (el.value === '' || !Number.isFinite(value)) return;
                joint[key] = value;
            }
            saveSilently();
        }
    });

    root.addEventListener('change', ev => {
        const el = ev.target;
        if (el.id === 'rm-view') {
            diagramView = el.value;
            drawDiagram(true);
            return;
        }
        if (el.dataset.dh && el.tagName === 'SELECT') {
            const index = Number(el.dataset.dh.split('.')[0]);
            const next = toCustom(model);
            next.joints = model.joints.map((j, i) => (i === index ? setJointType(j, el.value) : j));
            manualQ[index] = 0;
            setModel(next);
            viewer?.markAdded(index);
            return;
        }
        if (el.dataset.dh || el.dataset.length !== undefined) {
            setModel(model);   // full re-render once the edit is committed
        }
    });

    // Edits while typing: update geometry and the readouts without rebuilding the inputs
    function saveSilently() {
        modelIsAuto = false;
        manualQ = model.joints.map((j, i) => clampToRange(j, manualQ[i] ?? 0));
        try {
            localStorage.setItem(STORAGE_KEY, JSON.stringify(model));
            if (model.kind === 'custom') localStorage.setItem(CUSTOM_KEY, JSON.stringify(model));
        } catch {
            // ignore
        }
        publishModel(model);
        viewer?.setModel(model);
        const errors = validateModel(model);
        $('#rm-errors').innerHTML = errors.length
            ? `<div class="banner-err"><i data-lucide="x-circle" class="w-4 h-4 mt-0.5 shrink-0"></i><span>${errors.map(esc).join('<br>')}</span></div>`
            : '';
        drawDiagram(true);
        updateReadout(true);
    }

    // ------------------------------------------------------------ 3D view
    createViewer($('#rm-viewer'), { onPick: index => setSelected(index) })
        .then(v => {
            viewer = v;
            $('#rm-loading').remove();
            viewer.setModel(model, { reframe: true });
            viewer.setShowFrames(showFrames);
            viewer.setSelected(selected);
            $('#rm-frames').classList.toggle('active', showFrames);
        })
        .catch(err => {
            $('#rm-loading').textContent = `3D view unavailable (${err.message}). The diagram and D-H table still work.`;
        });

    renderAll();

    return {
        update(next) {
            const prevRobot = state.session?.robot_type;
            state = next;
            if (modelIsAuto && state.session?.robot_type && state.session.robot_type !== prevRobot) {
                const preset = presetForSession();
                if (preset !== model.kind) {
                    model = PRESETS[preset].build();
                    manualQ = [];
                    displayQ = [];
                    setModel(model, { save: false, reframe: true });
                }
            }
            renderModeNote();
        },
        onShow() {
            viewer?.frameRobot();
        },
    };
}
