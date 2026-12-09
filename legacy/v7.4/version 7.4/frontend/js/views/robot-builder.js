// Robot Builder (#/builder): customise the robot like a game loadout.
//
//   left    the build: base slot, one slot per joint (drag to reorder, + to insert a part),
//           end-effector slot and paint slot
//   centre  live CAD preview (turntable, click a part to select it, test motion) and the
//           stat bars (DOF, reach, vertical range) that show what each change did
//   right   the customise panel of the selected slot: joint type cards, lengths with sliders,
//           twist snaps, range, link / linear style, colour and size; base and mount; tool
//           cards with TCP length and grip; paint and finish; or the part picker
//
// Every change is applied to the Robot model panel (and so to Simulation 2.0 and Hardware
// control) through the joint bus. Undo / redo with Ctrl+Z / Ctrl+Y.

import { esc, refreshIcons } from '../util.js';
import {
    PRESETS, JOINT_TYPES, TOOL_TYPES, BASE_TYPES, MOUNTS, DEG, MAX_JOINTS, MAX_ELEMENTS,
    toolOf, baseOf, jointRange, clampToRange, isMoving, validateModel,
} from '../kinematics.js';
import {
    TEMPLATE_INFO, JOINT_CARDS, TOOL_ICONS, BASE_ICONS, MOUNT_ICONS, COLOURS, COLOUR_HEX, FINISHES,
    LINK_STYLES, LINEAR_STYLES, SNAP_ANGLES, MODULES, fromTemplate, normalize, insertModule, duplicateJoint,
    removeJoint, moveJoint, updateJoint, setTool, setBase, setStyle, robotStats, describeJoint, warningsFor,
    movingCount, canAdd,
} from '../builder-catalog.js';
import { createViewer } from '../platform/render/cad-viewer.js';
import { getModel, onModel, requestModel } from '../joint-bus.js';

const HISTORY_LIMIT = 80;
const APPLY_DELAY_MS = 250;
const TEST_MS = 1800;
const STAT_SCALE = { reach: 1500, span: 1500 };

export function mountRobotBuilder(root) {
    let visible = false;
    let model = normalize(getModel() || fromTemplate('articulated6'));
    let selection = { kind: 'joint', index: 0 };   // {kind: 'base' | 'joint' | 'tool' | 'paint' | 'add', index}
    let history = [];
    let future = [];
    let dragBase = null;          // model JSON before a slider drag (one undo step per drag)
    let viewer = null;
    let stats = robotStats(model);
    let previousStats = null;
    let deltaUntil = 0;
    let applyTimer = null;
    let statsTimer = null;
    const TURNTABLE_KEY = 'dclab-builder-turntable';
    let turntable = localStorage.getItem(TURNTABLE_KEY) === '1';   // off unless the user switched it on
    let demo = false;
    let test = null;              // {index, start} | {tool: true, start}
    let q = model.joints.map(() => 0);
    let message = null;
    let dragFrom = null;
    let mode = 'orbit';           // 'orbit' (camera) | 'move' (drag parts to move joints)
    let jointDrag = null;         // {index, x, y, q0}
    let poseOpen = true;

    root.innerHTML = `
    <div class="fade-in pt-8">
        <a href="#/start" class="inline-flex items-center gap-2 text-sm text-muted hover:text-blue-500 transition">
            <i data-lucide="arrow-left" class="w-4 h-4"></i> Back to start
        </a>
        <div class="flex flex-wrap items-end justify-between gap-4 mt-3">
            <div>
                <h1 class="text-3xl font-extrabold tracking-tight">Robot Builder</h1>
                <p class="mt-2 text-sm text-muted max-w-3xl">Pick a template, then customise every slot: joints, ready-made modules, end effector, base and paint. The model updates live in Robot model, Simulation 2.0 and Hardware control.</p>
            </div>
            <div class="flex flex-wrap items-center gap-2">
                <button id="rb-undo" class="btn btn-outline btn-sm" title="Undo (Ctrl+Z)"><i data-lucide="undo-2" class="w-4 h-4"></i></button>
                <button id="rb-redo" class="btn btn-outline btn-sm" title="Redo (Ctrl+Y)"><i data-lucide="redo-2" class="w-4 h-4"></i></button>
                <label class="btn btn-outline btn-sm cursor-pointer" title="Load a robot saved as JSON"><i data-lucide="upload" class="w-4 h-4"></i> Load<input id="rb-load" type="file" accept=".json" class="hidden"></label>
                <button id="rb-save" class="btn btn-outline btn-sm" title="Save this robot as JSON"><i data-lucide="download" class="w-4 h-4"></i> Save</button>
                <a href="#/hardware" class="btn btn-outline btn-sm" title="Robot model + Hardware control"><i data-lucide="box" class="w-4 h-4"></i> Robot model</a>
                <a href="#/sim2" class="btn btn-primary btn-sm" title="IK, trajectories, URDF export"><i data-lucide="play" class="w-4 h-4"></i> Simulation 2.0</a>
            </div>
        </div>

        <div class="rb-templates mt-4" id="rb-templates"></div>
        <div id="rb-message" class="mt-3"></div>

        <div class="rb-grid mt-4">
            <aside class="panel p-3 rb-build min-w-0">
                <div class="flex items-center justify-between px-1">
                    <h2 class="text-sm font-bold">Build</h2>
                    <span id="rb-count" class="text-[11px] text-muted"></span>
                </div>
                <div id="rb-slots" class="mt-2"></div>
                <div id="rb-warnings" class="mt-3"></div>
            </aside>

            <section class="rb-stage min-w-0">
                <div class="rb-viewport" id="rb-viewport">
                    <div class="s2-toolbar">
                        <div class="flex flex-wrap gap-2">
                            <div class="s2-group">
                                <button class="s2-tool" data-mode="orbit" title="Drag to rotate the camera, right-drag to pan, wheel to zoom"><i data-lucide="rotate-3d" class="w-3.5 h-3.5"></i> Camera</button>
                                <button class="s2-tool" data-mode="move" title="Drag a part of the robot to rotate / slide its joint"><i data-lucide="hand" class="w-3.5 h-3.5"></i> Move joints</button>
                            </div>
                            <div class="s2-group">
                                <button class="s2-tool" data-act="turntable" title="Slowly turn the robot"><i data-lucide="refresh-ccw" class="w-3.5 h-3.5"></i> Turntable</button>
                                <button class="s2-tool" data-act="demo" title="Move every joint through its range"><i data-lucide="activity" class="w-3.5 h-3.5"></i> Demo</button>
                                <button class="s2-tool" data-act="test" title="Wiggle the selected joint / cycle the gripper"><i data-lucide="zap" class="w-3.5 h-3.5"></i> Test</button>
                            </div>
                        </div>
                        <div class="s2-group">
                            ${['iso', 'front', 'right', 'top'].map(v => `<button class="s2-tool" data-view="${v}" title="${v} view">${v === 'iso' ? 'Iso' : v[0].toUpperCase() + v.slice(1)}</button>`).join('')}
                            <button class="s2-tool" data-act="frames" title="Link frames">Frames</button>
                            <button class="s2-tool" data-act="fit" title="Fit the robot"><i data-lucide="scan" class="w-3.5 h-3.5"></i></button>
                        </div>
                    </div>
                    <div class="rb-name" id="rb-name"></div>
                    <div class="rb-pose" id="rb-pose"></div>
                    <div class="rb-hint" id="rb-hint"></div>
                    <div class="s2-loading" id="rb-loading">Starting the renderer…</div>
                </div>
                <div class="rb-stats panel p-3 mt-3" id="rb-stats"></div>
            </section>

            <aside class="panel p-4 rb-custom min-w-0" id="rb-custom"></aside>
        </div>
    </div>`;

    const $ = sel => root.querySelector(sel);

    // ------------------------------------------------------------ state changes
    function snapshot() {
        return JSON.stringify(model);
    }

    // A finished change: one undo step, re-render, apply to the Robot model panel
    function commit(next, { select = null, rebuildPanel = true, reframe = false } = {}) {
        if (!next) return;
        const before = dragBase || snapshot();
        dragBase = null;
        if (JSON.stringify(next) === before && !select) {
            renderAll(rebuildPanel);
            return;
        }
        history.push(before);
        if (history.length > HISTORY_LIMIT) history.shift();
        future = [];
        setModelState(next, { select, rebuildPanel, reframe });
    }

    // A change in progress (slider drag / typing): live preview, undo step on the final commit
    function preview(next) {
        if (!dragBase) dragBase = snapshot();
        model = next;
        q = model.joints.map((j, i) => clampToRange(j, q[i] ?? 0));
        viewer?.setModel(model);
        scheduleStats();
        scheduleApply();
        renderSlots();
        renderName();
    }

    function setModelState(next, { select = null, rebuildPanel = true, reframe = false } = {}) {
        const topologyChanged = next.joints.length !== model.joints.length;
        model = next;
        if (topologyChanged) q = model.joints.map(() => 0);
        q = model.joints.map((j, i) => clampToRange(j, q[i] ?? 0));
        if (select) selection = select;
        if (selection.kind === 'joint' && selection.index >= model.joints.length) selection = { kind: 'joint', index: model.joints.length - 1 };
        viewer?.setModel(model, { reframe });
        updateStats(true);
        scheduleApply(0);
        renderAll(rebuildPanel);
    }

    function undo() {
        if (!history.length) return;
        future.push(snapshot());
        setModelState(JSON.parse(history.pop()), { reframe: false });
    }

    function redo() {
        if (!future.length) return;
        history.push(snapshot());
        setModelState(JSON.parse(future.pop()), { reframe: false });
    }

    function scheduleApply(delay = APPLY_DELAY_MS) {
        clearTimeout(applyTimer);
        applyTimer = setTimeout(() => {
            // only complete, valid robots go to the rest of the studio
            if (!validateModel(model).length) requestModel(JSON.parse(JSON.stringify(model)), 'builder');
        }, delay);
    }

    function scheduleStats() {
        clearTimeout(statsTimer);
        statsTimer = setTimeout(() => updateStats(true), 160);
    }

    function updateStats(showDelta) {
        const next = robotStats(model);
        if (showDelta) {
            previousStats = stats;
            deltaUntil = performance.now() + 4000;
        }
        stats = next;
        renderStats();
        renderWarnings();
    }

    function say(level, text) {
        message = text ? { level, text, at: performance.now() } : null;
        renderMessage();
    }

    // ------------------------------------------------------------ rendering
    function renderAll(rebuildPanel = true) {
        renderTemplates();
        renderSlots();
        renderName();
        renderStats();
        renderWarnings();
        if (rebuildPanel) renderCustom();
        renderToolbar();
        renderPose();
        $('#rb-undo').disabled = !history.length;
        $('#rb-redo').disabled = !future.length;
        viewer?.setSelected(selection.kind === 'joint' ? selection.index : null);
        viewer?.setHighlight(selection.kind === 'base' || selection.kind === 'tool' ? selection.kind : null);
        refreshIcons();
    }

    function renderMessage() {
        $('#rb-message').innerHTML = message
            ? `<div class="${message.level === 'error' ? 'banner-err' : 'banner-note'}"><i data-lucide="${message.level === 'error' ? 'x-circle' : 'info'}" class="w-4 h-4 mt-0.5 shrink-0"></i><span>${esc(message.text)}</span></div>`
            : '';
        refreshIcons();
    }

    function renderTemplates() {
        $('#rb-templates').innerHTML = Object.entries(PRESETS).map(([key, preset]) => `
            <button class="rb-template ${model.kind === key ? 'active' : ''}" data-template="${key}" title="${esc(TEMPLATE_INFO[key]?.blurb || '')}">
                <i data-lucide="${TEMPLATE_INFO[key]?.icon || 'bot'}" class="w-5 h-5"></i>
                <span class="rb-template-name">${esc(preset.label)}</span>
            </button>`).join('');
    }

    function renderName() {
        const tool = toolOf(model);
        $('#rb-name').innerHTML = `<div class="font-bold">${esc(model.name || 'Robot')}</div>
            <div class="text-muted text-[11px]">${movingCount(model)} DOF · ${esc(tool.spec.label)} · ${esc(MOUNTS[baseOf(model).mount].label)} mount</div>`;
        $('#rb-count').textContent = `${movingCount(model)}/${MAX_JOINTS} moving · ${model.joints.length}/${MAX_ELEMENTS} total`;
    }

    function slotClass(kind, index = null) {
        const active = selection.kind === kind && (index === null || selection.index === index);
        return `rb-slot ${active ? 'active' : ''}`;
    }

    function inserter(index) {
        const active = selection.kind === 'add' && selection.index === index;
        return `<button class="rb-insert ${active ? 'active' : ''}" data-insert="${index}" title="Insert a part here"><i data-lucide="plus" class="w-3.5 h-3.5"></i></button>`;
    }

    function renderSlots() {
        const base = baseOf(model);
        const tool = toolOf(model);
        const style = model.style || {};
        const joints = model.joints.map((j, i) => {
            const card = JOINT_CARDS[j.type] || JOINT_CARDS.R;
            const colour = j.style?.color || style.housing || 'blue';
            return `${inserter(i)}
            <div class="${slotClass('joint', i)} rb-joint-slot" data-slot="joint" data-index="${i}" draggable="true">
                <span class="rb-grip" title="Drag to reorder"><i data-lucide="grip-vertical" class="w-3.5 h-3.5"></i></span>
                <span class="rb-slot-icon rb-type-${j.type}" style="--swatch:${COLOUR_HEX[colour] || COLOUR_HEX.blue}"><i data-lucide="${card.icon}" class="w-4 h-4"></i></span>
                <span class="min-w-0 flex-1">
                    <span class="rb-slot-title">J${i + 1} · ${esc(j.name)}</span>
                    <span class="rb-slot-sub">${esc(describeJoint(j))}</span>
                </span>
                <span class="rb-slot-actions">
                    <button data-act="up" data-index="${i}" title="Move up" ${i === 0 ? 'disabled' : ''}><i data-lucide="chevron-up" class="w-3.5 h-3.5"></i></button>
                    <button data-act="down" data-index="${i}" title="Move down" ${i === model.joints.length - 1 ? 'disabled' : ''}><i data-lucide="chevron-down" class="w-3.5 h-3.5"></i></button>
                    <button data-act="duplicate" data-index="${i}" title="Duplicate"><i data-lucide="copy" class="w-3.5 h-3.5"></i></button>
                    <button data-act="remove" data-index="${i}" title="Remove"><i data-lucide="trash-2" class="w-3.5 h-3.5"></i></button>
                </span>
            </div>`;
        }).join('');
        $('#rb-slots').innerHTML = `
            <div class="${slotClass('base')}" data-slot="base">
                <span class="rb-slot-icon rb-type-base"><i data-lucide="${BASE_ICONS[base.type]}" class="w-4 h-4"></i></span>
                <span class="min-w-0 flex-1">
                    <span class="rb-slot-title">Base</span>
                    <span class="rb-slot-sub">${esc(BASE_TYPES[base.type].label)} · ${esc(MOUNTS[base.mount].label)}${base.height ? ` · ${base.height} mm` : ''}</span>
                </span>
            </div>
            ${joints}
            ${inserter(model.joints.length)}
            <div class="${slotClass('tool')}" data-slot="tool">
                <span class="rb-slot-icon rb-type-tool"><i data-lucide="${TOOL_ICONS[tool.type]}" class="w-4 h-4"></i></span>
                <span class="min-w-0 flex-1">
                    <span class="rb-slot-title">End effector</span>
                    <span class="rb-slot-sub">${esc(tool.spec.label)}${tool.length ? ` · TCP ${tool.length} mm` : ''}</span>
                </span>
            </div>
            <div class="${slotClass('paint')}" data-slot="paint">
                <span class="rb-slot-icon rb-paint-dots">
                    <span style="background:${COLOUR_HEX[style.housing || 'blue']}"></span>
                    <span style="background:${COLOUR_HEX[style.link || 'silver']}"></span>
                </span>
                <span class="min-w-0 flex-1">
                    <span class="rb-slot-title">Paint</span>
                    <span class="rb-slot-sub">${esc(style.housing || 'blue')} / ${esc(style.link || 'silver')} · ${esc(FINISHES[style.finish || 'metal'])}</span>
                </span>
            </div>`;
    }

    const fmtMm = v => `${Math.round(v)} mm`;

    function statBar(label, value, max, unit, deltaValue) {
        const pct = Math.max(2, Math.min(100, (value / max) * 100));
        const showDelta = deltaValue !== null && Math.abs(deltaValue) >= 1 && performance.now() < deltaUntil;
        const delta = showDelta ? `<span class="rb-delta ${deltaValue > 0 ? 'up' : 'down'}">${deltaValue > 0 ? '▲' : '▼'} ${Math.abs(Math.round(deltaValue))}</span>` : '';
        return `<div class="rb-stat">
            <div class="flex justify-between text-[11px]"><span class="text-muted">${label}</span><span class="val font-semibold">${Math.round(value)} ${unit} ${delta}</span></div>
            <div class="rb-bar"><span style="width:${pct.toFixed(1)}%"></span></div>
        </div>`;
    }

    function renderStats() {
        const prev = previousStats;
        const span = stats.zMax - stats.zMin;
        const pips = Array.from({ length: MAX_JOINTS }, (_, k) => `<span class="${k < stats.dof ? 'on' : ''}"></span>`).join('');
        $('#rb-stats').innerHTML = `
            <div class="rb-stats-grid">
                <div class="rb-stat">
                    <div class="flex justify-between text-[11px]"><span class="text-muted">Degrees of freedom</span><span class="val font-semibold">${stats.dof}${prev && prev.dof !== stats.dof && performance.now() < deltaUntil ? ` <span class="rb-delta ${stats.dof > prev.dof ? 'up' : 'down'}">${stats.dof > prev.dof ? '▲' : '▼'} ${Math.abs(stats.dof - prev.dof)}</span>` : ''}</span></div>
                    <div class="rb-pips">${pips}</div>
                </div>
                ${statBar('Reach (tool point)', stats.reach, STAT_SCALE.reach, 'mm', prev ? stats.reach - prev.reach : null)}
                ${statBar('Horizontal reach', stats.radial, STAT_SCALE.reach, 'mm', prev ? stats.radial - prev.radial : null)}
                ${statBar('Vertical range', span, STAT_SCALE.span, 'mm', prev ? span - (prev.zMax - prev.zMin) : null)}
            </div>
            <div class="flex flex-wrap gap-1.5 mt-2 text-[11px]">
                <span class="chip">${stats.rotary} rotary</span>
                <span class="chip">${stats.prismatic} linear</span>
                <span class="chip">${stats.fixed} fixed</span>
                <span class="chip">${esc(stats.tool)}</span>
                <span class="chip">${esc(stats.base)} · ${esc(stats.mount)}</span>
                <span class="chip" title="Lowest / highest tool point (world z)">z ${fmtMm(stats.zMin)} … ${fmtMm(stats.zMax)}</span>
            </div>
            <p class="text-[10.5px] text-muted mt-1.5">Reach and ranges are sampled from the joint limits (700 poses), not a guaranteed workspace. No payload or torque check.</p>`;
    }

    function renderWarnings() {
        const list = warningsFor(model);
        $('#rb-warnings').innerHTML = list.length
            ? list.map(w => `<div class="rb-warn rb-warn-${w.level}"><i data-lucide="${w.level === 'error' ? 'x-circle' : w.level === 'warn' ? 'alert-triangle' : 'info'}" class="w-3.5 h-3.5 shrink-0 mt-0.5"></i><span>${esc(w.text)}</span></div>`).join('')
            : '<div class="rb-warn rb-warn-ok"><i data-lucide="check-circle-2" class="w-3.5 h-3.5 shrink-0 mt-0.5"></i><span>Valid robot - applied to Robot model.</span></div>';
        refreshIcons();
    }

    function renderToolbar() {
        root.querySelector('[data-act="turntable"]')?.classList.toggle('active', turntable);
        root.querySelector('[data-act="demo"]')?.classList.toggle('active', demo);
        root.querySelectorAll('[data-mode]').forEach(b => b.classList.toggle('active', b.dataset.mode === mode));
        $('#rb-viewport').classList.toggle('rb-move-mode', mode === 'move');
        $('#rb-hint').innerHTML = mode === 'move'
            ? '<b>Move joints:</b> drag a part left / right (or up / down) to turn or slide its joint · switch to <b>Camera</b> to look around'
            : '<b>Camera:</b> left-drag rotate · right-drag or Shift-drag pan · wheel zoom · click a part to select it';
    }

    // ------------------------------------------------------------ pose (joint values in the preview)
    const jointUnit = j => (j.type === 'P' ? 'mm' : '°');
    const showValue = (j, v) => (j.type === 'P' ? `${v.toFixed(1)} mm` : `${(v / DEG).toFixed(1)}°`);
    const sliderRange = j => (j.type === 'C' ? [-Math.PI, Math.PI] : jointRange(j));
    const sliderStep = j => (j.type === 'P' ? 0.5 : 0.002);

    function renderPose() {
        const rows = model.joints.map((j, i) => {
            if (j.type === 'F') return '';
            const [lo, hi] = sliderRange(j);
            return `<div class="rb-pose-row ${selection.kind === 'joint' && selection.index === i ? 'active' : ''}">
                <button class="rb-pose-name" data-slot="joint" data-index="${i}" title="${esc(j.name)}">J${i + 1}</button>
                <input type="range" class="rm-slider" data-pose="${i}" min="${lo}" max="${hi}" step="${sliderStep(j)}" value="${q[i] ?? 0}">
                <span class="val" data-pose-val="${i}">${showValue(j, q[i] ?? 0)}</span>
            </div>`;
        }).join('');
        $('#rb-pose').innerHTML = `
            <div class="flex items-center justify-between gap-2">
                <button class="rb-pose-title" data-act="pose-toggle"><i data-lucide="${poseOpen ? 'chevron-down' : 'chevron-up'}" class="w-3.5 h-3.5"></i> Pose</button>
                <button class="rb-chip" data-act="home" title="All joints to 0">Home</button>
            </div>
            ${poseOpen ? `<div class="mt-1.5">${rows}</div>` : ''}`;
        refreshIcons();
    }

    // Joint value changed by a slider or a drag: move the preview, keep the sliders in step
    function setJointValue(i, value) {
        const j = model.joints[i];
        if (!j || j.type === 'F') return;
        const [lo, hi] = sliderRange(j);
        q[i] = Math.min(hi, Math.max(lo, value));
        demo = false;
        renderToolbar();
        root.querySelectorAll(`[data-pose="${i}"], [data-pose-panel="${i}"]`).forEach(el => {
            if (document.activeElement !== el) el.value = q[i];
        });
        root.querySelectorAll(`[data-pose-val="${i}"]`).forEach(el => {
            el.textContent = showValue(j, q[i]);
        });
    }

    function setMode(next) {
        mode = next;
        jointDrag = null;
        viewer?.setCameraControls(mode === 'orbit');
        if (mode === 'move' && turntable) setTurntable(false);
        renderToolbar();
    }

    // ------------------------------------------------------------ customise panel
    const swatches = (field, current, { allowDefault = false } = {}) => `
        <div class="rb-swatches">
            ${allowDefault ? `<button class="rb-swatch rb-swatch-default ${!current ? 'active' : ''}" data-field="${field}" data-value="" title="Robot colour"><i data-lucide="paintbrush" class="w-3 h-3"></i></button>` : ''}
            ${COLOURS.map(c => `<button class="rb-swatch ${current === c ? 'active' : ''}" data-field="${field}" data-value="${c}" title="${c}" style="background:${COLOUR_HEX[c]}"></button>`).join('')}
        </div>`;

    const chips = (field, options, current) => `
        <div class="rb-chips">${Object.entries(options).map(([key, label]) => `<button class="rb-chip ${current === key ? 'active' : ''}" data-field="${field}" data-value="${key}">${esc(label)}</button>`).join('')}</div>`;

    function slider(field, label, value, min, max, step, unit, extra = '') {
        return `<div class="rb-slider">
            <div class="flex items-center justify-between gap-2">
                <span class="text-[12px] font-semibold">${label}</span>
                <span class="flex items-center gap-1"><input class="mini rb-num" type="number" step="${step}" data-num="${field}" value="${value}"><span class="text-[11px] text-muted w-6">${unit}</span></span>
            </div>
            <input type="range" class="rm-slider" data-range="${field}" min="${min}" max="${max}" step="${step}" value="${value}">
            ${extra}
        </div>`;
    }

    const snaps = (field, values, unit = '°') => `<div class="rb-snaps">${values.map(v => `<button class="rb-chip" data-snap="${field}" data-value="${v}">${v}${unit}</button>`).join('')}</div>`;

    function jointPanel(i) {
        const j = model.joints[i];
        if (!j) return '<p class="text-sm text-muted">Select a slot on the left.</p>';
        const style = j.style || {};
        const isP = j.type === 'P';
        const ranged = j.type === 'R' || j.type === 'P';
        const rangeMin = isP ? -500 : -360;
        const rangeMax = isP ? 1000 : 360;
        const quick = isP ? [[0, 100], [0, 200], [0, 400], [-150, 150]] : [[-90, 90], [-135, 135], [-180, 180], [-360, 360]];
        return `
            <div class="flex items-center justify-between gap-2">
                <div>
                    <div class="rb-eyebrow">Joint J${i + 1}</div>
                    <input class="rb-title-input" maxlength="15" data-name="${i}" value="${esc(j.name)}">
                </div>
                <div class="flex gap-1">
                    <button class="icon-btn rm-icon" data-act="test" title="Test this joint"><i data-lucide="zap" class="w-4 h-4"></i></button>
                    <button class="icon-btn rm-icon" data-act="duplicate" data-index="${i}" title="Duplicate"><i data-lucide="copy" class="w-4 h-4"></i></button>
                    <button class="icon-btn rm-icon" data-act="remove" data-index="${i}" title="Remove"><i data-lucide="trash-2" class="w-4 h-4"></i></button>
                </div>
            </div>

            ${j.type !== 'F' ? (() => {
                const [lo, hi] = sliderRange(j);
                return `<div class="rb-move-box">
                    <div class="flex items-center justify-between gap-2">
                        <span class="text-[12px] font-semibold"><i data-lucide="hand" class="w-3.5 h-3.5 inline"></i> Move ${isP ? '(position)' : '(angle)'}</span>
                        <span class="val text-[12px] font-semibold" data-pose-val="${i}">${showValue(j, q[i] ?? 0)}</span>
                    </div>
                    <input type="range" class="rm-slider" data-pose-panel="${i}" min="${lo}" max="${hi}" step="${sliderStep(j)}" value="${q[i] ?? 0}">
                    <div class="rb-snaps">
                        <button class="rb-chip" data-nudge="${i}" data-value="${isP ? -10 : -15}">${isP ? '−10 mm' : '−15°'}</button>
                        <button class="rb-chip" data-nudge="${i}" data-value="0">0</button>
                        <button class="rb-chip" data-nudge="${i}" data-value="${isP ? 10 : 15}">${isP ? '+10 mm' : '+15°'}</button>
                    </div>
                </div>`;
            })() : ''}

            <div class="rb-section">Joint type</div>
            <div class="rb-cards rb-cards-4">
                ${Object.entries(JOINT_TYPES).map(([key, t]) => `
                    <button class="rb-card ${j.type === key ? 'active' : ''}" data-type="${key}" title="${esc(JOINT_CARDS[key].blurb)}" ${key !== 'F' && j.type === 'F' && movingCount(model) >= MAX_JOINTS ? 'disabled' : ''}>
                        <i data-lucide="${JOINT_CARDS[key].icon}" class="w-5 h-5"></i><span>${esc(t.label)}</span>
                    </button>`).join('')}
            </div>
            <p class="text-[11px] text-muted mt-1.5">${esc(JOINT_CARDS[j.type].blurb)}.</p>

            <div class="rb-section">Shape</div>
            ${slider(`${i}.d`, 'Offset along axis (d)', j.d, -400, 800, 1, 'mm')}
            ${slider(`${i}.a`, 'Link length (a)', j.a, 0, 800, 1, 'mm')}
            ${slider(`${i}.alpha`, 'Twist to next axis (α)', j.alpha, -180, 180, 1, '°', snaps(`${i}.alpha`, SNAP_ANGLES))}
            ${slider(`${i}.theta`, isP || j.type === 'F' ? 'Rotation (θ)' : 'Zero angle (θ offset)', j.theta, -180, 180, 1, '°', snaps(`${i}.theta`, SNAP_ANGLES))}

            ${ranged ? `
            <div class="rb-section">Range</div>
            ${slider(`${i}.min`, 'Min', j.min, rangeMin, rangeMax, 1, isP ? 'mm' : '°')}
            ${slider(`${i}.max`, 'Max', j.max, rangeMin, rangeMax, 1, isP ? 'mm' : '°')}
            <div class="rb-snaps">${quick.map(([lo, hi]) => `<button class="rb-chip" data-range-preset="${lo},${hi}">${lo}…${hi}</button>`).join('')}</div>
            ${isP ? slider(`${i}.lead`, 'Lead (mm per motor turn)', j.lead || 8, 1, 40, 0.5, 'mm') : ''}` : `
            <p class="text-[11px] text-muted mt-3">${j.type === 'C' ? 'Continuous joints spin without limits (shown as ±360° in the sliders).' : 'Fixed joints have no motor - use them for brackets, offsets and tool mounts.'}</p>`}

            <div class="rb-section">Look</div>
            <div class="text-[12px] font-semibold mb-1">Link</div>
            ${chips(`${i}.style.link`, LINK_STYLES, style.link || 'auto')}
            ${isP ? `<div class="text-[12px] font-semibold mb-1 mt-3">Linear axis</div>${chips(`${i}.style.linear`, LINEAR_STYLES, style.linear || (model.kind === 'scara' ? 'quill' : 'rail'))}` : ''}
            <div class="text-[12px] font-semibold mb-1 mt-3">Housing colour</div>
            ${swatches(`${i}.style.color`, style.color, { allowDefault: true })}
            ${slider(`${i}.style.size`, 'Part size', style.size || 1, 0.6, 1.6, 0.05, '×')}`;
    }

    function basePanel() {
        const base = baseOf(model);
        return `
            <div class="rb-eyebrow">Base</div>
            <div class="text-lg font-bold">Base &amp; mounting</div>
            <div class="rb-section">Base</div>
            <div class="rb-cards rb-cards-4">
                ${Object.entries(BASE_TYPES).map(([key, b]) => `<button class="rb-card ${base.type === key ? 'active' : ''}" data-base-type="${key}"><i data-lucide="${BASE_ICONS[key]}" class="w-5 h-5"></i><span>${esc(b.label)}</span></button>`).join('')}
            </div>
            <div class="rb-section">Mount</div>
            <div class="rb-cards rb-cards-3">
                ${Object.entries(MOUNTS).map(([key, m]) => `<button class="rb-card ${base.mount === key ? 'active' : ''}" data-mount="${key}"><i data-lucide="${MOUNT_ICONS[key]}" class="w-5 h-5"></i><span>${esc(m.label)}</span></button>`).join('')}
            </div>
            ${slider('base.height', base.mount === 'floor' ? 'Riser height' : 'Mount height above the floor', base.height, 0, 1500, 5, 'mm')}
            <p class="text-[11px] text-muted mt-2">Wall mounts point the first axis along +x, ceiling mounts point it down. Frame {0} moves with the mount, so FK, IK and URDF export include it.</p>`;
    }

    function toolPanel() {
        const tool = toolOf(model);
        return `
            <div class="rb-eyebrow">End effector</div>
            <div class="text-lg font-bold">${esc(tool.spec.label)}</div>
            <div class="rb-section">Tool</div>
            <div class="rb-cards rb-cards-3">
                ${Object.entries(TOOL_TYPES).map(([key, t]) => `<button class="rb-card ${tool.type === key ? 'active' : ''}" data-tool="${key}"><i data-lucide="${TOOL_ICONS[key]}" class="w-5 h-5"></i><span>${esc(t.label)}</span></button>`).join('')}
            </div>
            ${slider('tool.length', 'Tool length (flange → TCP)', tool.length, 0, 400, 1, 'mm')}
            ${tool.spec.fingers ? slider('tool.open', `Grip opening (stroke ${tool.spec.stroke} mm)`, tool.open, 0, 1, 0.01, '', `<button class="rb-chip mt-1" data-act="test"><i data-lucide="zap" class="w-3 h-3"></i> Cycle gripper</button>`) : ''}
            <div class="text-[12px] font-semibold mb-1 mt-3">Tool body colour</div>
            ${swatches('style.tool', model.style?.tool, { allowDefault: true })}
            <p class="text-[11px] text-muted mt-2">The TCP (tool centre point) is what IK in Simulation 2.0 moves. Grippers export to URDF as prismatic fingers (the others mimic the first).</p>`;
    }

    function paintPanel() {
        const style = model.style || {};
        return `
            <div class="rb-eyebrow">Paint</div>
            <input class="rb-title-input" maxlength="40" data-robot-name value="${esc(model.name || '')}">
            <div class="rb-section">Joint housings</div>
            ${swatches('style.housing', style.housing || 'blue')}
            <div class="rb-section">Links</div>
            ${swatches('style.link', style.link || 'silver')}
            <div class="rb-section">Finish</div>
            ${chips('style.finish', FINISHES, style.finish || 'metal')}
            <div class="rb-section">Quick schemes</div>
            <div class="rb-chips">
                ${[['Industrial', 'orange', 'graphite', 'metal'], ['Classic', 'blue', 'silver', 'metal'], ['Cobot', 'white', 'silver', 'gloss'], ['Stealth', 'black', 'graphite', 'matte'], ['Lab', 'teal', 'white', 'gloss']]
                    .map(([name, h, l, f]) => `<button class="rb-chip" data-scheme="${h},${l},${f}"><span class="rb-dot" style="background:${COLOUR_HEX[h]}"></span><span class="rb-dot" style="background:${COLOUR_HEX[l]}"></span>${name}</button>`).join('')}
            </div>
            <p class="text-[11px] text-muted mt-2">A joint's own housing colour (in its slot) overrides the robot colour.</p>`;
    }

    function addPanel(index) {
        return `
            <div class="rb-eyebrow">Insert at position ${index + 1}</div>
            <div class="text-lg font-bold">Add a part</div>
            <div class="rb-section">Single joints</div>
            <div class="rb-cards rb-cards-2">
                ${['revolute', 'continuous', 'prismatic', 'fixed'].map(key => moduleCard(key, index)).join('')}
            </div>
            <div class="rb-section">Modules</div>
            <div class="rb-cards rb-cards-2">
                ${['wrist3', 'wrist2', 'universal', 'lift', 'gantry'].map(key => moduleCard(key, index)).join('')}
            </div>
            <p class="text-[11px] text-muted mt-2">${movingCount(model)}/${MAX_JOINTS} moving joints and ${model.joints.length}/${MAX_ELEMENTS} parts used.</p>`;
    }

    function moduleCard(key, index) {
        const m = MODULES[key];
        const joints = m.build();
        const count = joints.length;
        const blocked = canAdd(model, joints);
        return `<button class="rb-card rb-module" data-module="${key}" data-index="${index}" ${blocked ? `disabled title="${esc(blocked)}"` : ''}>
            <i data-lucide="${m.icon}" class="w-5 h-5"></i><span>${esc(m.label)}</span><small>${esc(m.blurb)}${count > 1 ? ` · ${count} joints` : ''}</small>
        </button>`;
    }

    function renderCustom() {
        const panel = $('#rb-custom');
        const s = selection;
        panel.innerHTML = s.kind === 'base' ? basePanel()
            : s.kind === 'tool' ? toolPanel()
                : s.kind === 'paint' ? paintPanel()
                    : s.kind === 'add' ? addPanel(s.index)
                        : jointPanel(s.index);
        refreshIcons();
    }

    // ------------------------------------------------------------ editing helpers
    function select(next) {
        selection = next;
        test = null;
        renderAll(true);
        if (next.kind === 'joint' || next.kind === 'tool') test = { ...next, start: performance.now() };
    }

    function setField(field, value, { live = false } = {}) {
        const [head, ...rest] = field.split('.');
        let next;
        if (head === 'base') next = setBase(model, { [rest[0]]: value });
        else if (head === 'tool') next = setTool(model, { [rest[0]]: value });
        else if (head === 'style') next = setStyle(model, { [rest[0]]: value || undefined });
        else {
            const index = Number(head);
            const joint = model.joints[index];
            if (!joint) return;
            if (rest[0] === 'style') {
                const style = { ...(joint.style || {}), [rest[1]]: value === '' ? undefined : value };
                Object.keys(style).forEach(k => style[k] === undefined && delete style[k]);
                next = updateJoint(model, index, { style });
            } else {
                next = updateJoint(model, index, { [rest[0]]: value });
            }
        }
        if (live) preview(next);
        else commit(next, { rebuildPanel: true });
    }

    function applyResult(result, selectAfter) {
        if (result.error) {
            say('error', result.error);
            return;
        }
        say(null);
        commit(result.model, { select: selectAfter });
        if (result.inserted) result.inserted.forEach(i => viewer?.markAdded(i));
    }

    // ------------------------------------------------------------ events
    root.addEventListener('click', ev => {
        const el = ev.target.closest('button, [data-slot]');
        if (!el || !root.contains(el)) return;
        const d = el.dataset;
        if (d.template) {
            const next = fromTemplate(d.template);
            q = next.joints.map(() => 0);
            commit(next, { select: { kind: 'joint', index: 0 }, reframe: true });
            say('info', `${PRESETS[d.template].label}: ${TEMPLATE_INFO[d.template]?.blurb || ''}`);
            return;
        }
        if (d.insert !== undefined) {
            select({ kind: 'add', index: Number(d.insert) });
            return;
        }
        if (d.module) {
            const index = Number(d.index);
            const result = insertModule(model, index, d.module);
            applyResult(result, result.inserted?.length ? { kind: 'joint', index: result.inserted[0] } : null);
            return;
        }
        if (d.mode) {
            setMode(d.mode);
            return;
        }
        if (d.view) {
            viewer?.setView(d.view);
            return;
        }
        if (d.nudge !== undefined) {
            const i = Number(d.nudge);
            const j = model.joints[i];
            const step = Number(d.value);
            setJointValue(i, step === 0 ? 0 : (q[i] ?? 0) + (j.type === 'P' ? step : step * DEG));
            return;
        }
        if (d.act) {
            const index = d.index !== undefined ? Number(d.index) : null;
            switch (d.act) {
                case 'home':
                    model.joints.forEach((_, i) => setJointValue(i, 0));
                    break;
                case 'pose-toggle':
                    poseOpen = !poseOpen;
                    renderPose();
                    break;
                case 'up':
                case 'down': {
                    const to = d.act === 'up' ? index - 1 : index + 1;
                    applyResult(moveJoint(model, index, to), { kind: 'joint', index: Math.max(0, Math.min(model.joints.length - 1, to)) });
                    break;
                }
                case 'duplicate': {
                    const result = duplicateJoint(model, index);
                    applyResult(result, { kind: 'joint', index: index + 1 });
                    break;
                }
                case 'remove': {
                    const result = removeJoint(model, index);
                    applyResult(result, { kind: 'joint', index: Math.max(0, index - 1) });
                    break;
                }
                case 'turntable':
                    setTurntable(!turntable);
                    break;
                case 'demo':
                    demo = !demo;
                    renderToolbar();
                    break;
                case 'test':
                    if (selection.kind === 'joint' || selection.kind === 'tool') test = { ...selection, start: performance.now() };
                    break;
                case 'frames':
                    el.classList.toggle('active');
                    viewer?.setShowFrames(el.classList.contains('active'));
                    break;
                case 'fit':
                    viewer?.frameRobot();
                    break;
                default:
                    break;
            }
            ev.stopPropagation();
            return;
        }
        if (d.type) {
            setField(`${selection.index}.type`, d.type);
            viewer?.markAdded(selection.index);
            return;
        }
        if (d.baseType) {
            commit(setBase(model, { type: d.baseType }), { reframe: true });
            return;
        }
        if (d.mount) {
            commit(setBase(model, { mount: d.mount }), { reframe: true });
            return;
        }
        if (d.tool) {
            commit(setTool(model, { type: d.tool }));
            test = { kind: 'tool', start: performance.now() };
            return;
        }
        if (d.scheme) {
            const [housing, link, finish] = d.scheme.split(',');
            commit(setStyle(model, { housing, link, finish }));
            return;
        }
        if (d.snap) {
            setField(d.snap, Number(d.value));
            return;
        }
        if (d.rangePreset) {
            const [lo, hi] = d.rangePreset.split(',').map(Number);
            const next = updateJoint(model, selection.index, { min: lo, max: hi });
            commit(next);
            return;
        }
        if (d.field !== undefined && d.value !== undefined) {
            setField(d.field, d.value);
            return;
        }
        if (d.slot) {
            select(d.slot === 'joint' ? { kind: 'joint', index: Number(d.index) } : { kind: d.slot });
        }
    });

    root.addEventListener('input', ev => {
        const el = ev.target;
        const poseIndex = el.dataset.pose ?? el.dataset.posePanel;
        if (poseIndex !== undefined) {
            setJointValue(Number(poseIndex), Number(el.value));
            return;
        }
        const field = el.dataset.range || el.dataset.num;
        if (field) {
            const value = Number(el.value);
            if (el.value === '' || !Number.isFinite(value)) return;
            // keep the paired slider / number box in step
            const twin = root.querySelector(el.dataset.range ? `[data-num="${field}"]` : `[data-range="${field}"]`);
            if (twin && twin !== el) twin.value = value;
            setField(field, value, { live: true });
            return;
        }
        if (el.dataset.name !== undefined) {
            const index = Number(el.dataset.name);
            preview(updateJoint(model, index, { name: el.value.replace(/[^A-Za-z0-9_\- ]/g, '').slice(0, 15) }));
            return;
        }
        if (el.dataset.robotName !== undefined) {
            preview({ ...JSON.parse(JSON.stringify(model)), name: el.value.slice(0, 40) });
        }
    });

    root.addEventListener('change', ev => {
        const el = ev.target;
        if (el.id === 'rb-load') {
            loadFile(el.files?.[0]);
            el.value = '';
            return;
        }
        if (el.dataset.range || el.dataset.num || el.dataset.name !== undefined || el.dataset.robotName !== undefined) {
            // end of a drag / edit: one undo step, panel refreshed (e.g. a joint name made unique)
            if (dragBase) commit(JSON.parse(JSON.stringify(model)), { rebuildPanel: !el.dataset.range });
            else renderAll(false);
        }
    });

    // Drag a joint slot onto another to reorder
    root.addEventListener('dragstart', ev => {
        const slot = ev.target.closest?.('.rb-joint-slot');
        if (!slot) return;
        dragFrom = Number(slot.dataset.index);
        slot.classList.add('dragging');
        ev.dataTransfer.effectAllowed = 'move';
        ev.dataTransfer.setData('text/plain', String(dragFrom));
    });
    root.addEventListener('dragover', ev => {
        const slot = ev.target.closest?.('.rb-joint-slot');
        if (slot && dragFrom !== null) {
            ev.preventDefault();
            root.querySelectorAll('.rb-joint-slot.drop').forEach(s => s.classList.remove('drop'));
            slot.classList.add('drop');
        }
    });
    root.addEventListener('drop', ev => {
        const slot = ev.target.closest?.('.rb-joint-slot');
        if (!slot || dragFrom === null) return;
        ev.preventDefault();
        const to = Number(slot.dataset.index);
        const from = dragFrom;
        dragFrom = null;
        applyResult(moveJoint(model, from, to), { kind: 'joint', index: to });
    });
    root.addEventListener('dragend', () => {
        dragFrom = null;
        root.querySelectorAll('.rb-joint-slot.drop, .rb-joint-slot.dragging').forEach(s => s.classList.remove('drop', 'dragging'));
    });

    function setTurntable(on) {
        turntable = on;
        try {
            localStorage.setItem(TURNTABLE_KEY, on ? '1' : '0');
        } catch {
            // storage unavailable
        }
        viewer?.setAutoRotate(turntable && visible);
        renderToolbar();
    }

    // Move mode: press on a part and drag to turn / slide the joint that moves it
    const viewport = $('#rb-viewport');
    viewport.addEventListener('pointerdown', ev => {
        if (mode !== 'move' || ev.target.tagName !== 'CANVAS' || ev.button !== 0 || !viewer) return;
        const hit = viewer.pickAt(ev.clientX, ev.clientY);
        if (!hit || hit.kind === 'base') return;
        let index = hit.index;
        while (index >= 0 && model.joints[index]?.type === 'F') index -= 1;     // brackets move with the joint before them
        if (index < 0) return;
        jointDrag = { index, x: ev.clientX, y: ev.clientY, q0: q[index] ?? 0 };
        try {
            ev.target.setPointerCapture(ev.pointerId);      // keep receiving moves outside the canvas
        } catch {
            // synthetic / unknown pointer: the viewport listeners still work
        }
        if (!(selection.kind === 'joint' && selection.index === index)) {
            selection = { kind: 'joint', index };
            renderAll(true);
        }
        ev.preventDefault();
    }, true);
    viewport.addEventListener('pointermove', ev => {
        if (!jointDrag) return;
        const j = model.joints[jointDrag.index];
        const pixels = (ev.clientX - jointDrag.x) - (ev.clientY - jointDrag.y);    // right / up = positive
        const [lo, hi] = sliderRange(j);
        const perPixel = j.type === 'P' ? Math.max(0.2, (hi - lo) / 400) : 0.6 * DEG;
        setJointValue(jointDrag.index, jointDrag.q0 + pixels * perPixel);
    });
    const endJointDrag = () => {
        jointDrag = null;
    };
    viewport.addEventListener('pointerup', endJointDrag);
    viewport.addEventListener('pointercancel', endJointDrag);

    // Grabbing the view stops the turntable, so the camera stays where the user leaves it
    $('#rb-viewport').addEventListener('pointerdown', ev => {
        if (turntable && ev.target.tagName === 'CANVAS') setTurntable(false);
    });
    $('#rb-viewport').addEventListener('wheel', () => {
        if (turntable) setTurntable(false);
    }, { passive: true });

    $('#rb-undo').addEventListener('click', undo);
    $('#rb-redo').addEventListener('click', redo);
    $('#rb-save').addEventListener('click', () => {
        const blob = new Blob([JSON.stringify(model, null, 2)], { type: 'application/json' });
        const a = document.createElement('a');
        a.href = URL.createObjectURL(blob);
        a.download = `${(model.name || 'robot').replace(/[^A-Za-z0-9_-]+/g, '_')}.dclab-robot.json`;
        a.click();
        setTimeout(() => URL.revokeObjectURL(a.href), 2000);
    });

    async function loadFile(file) {
        if (!file) return;
        try {
            const data = JSON.parse(await file.text());
            if (!Array.isArray(data?.joints) || !data.joints.length) throw new Error('no joints in the file');
            const next = normalize(data);
            const errors = validateModel(next);
            if (errors.length) throw new Error(errors[0]);
            commit(next, { select: { kind: 'joint', index: 0 }, reframe: true });
            say('info', `Loaded "${next.name}".`);
        } catch (err) {
            say('error', `Could not load ${file.name}: ${err.message}`);
        }
    }

    window.addEventListener('keydown', ev => {
        if (!visible || !(ev.ctrlKey || ev.metaKey)) return;
        const typing = ['INPUT', 'TEXTAREA', 'SELECT'].includes(document.activeElement?.tagName) && document.activeElement.type !== 'range';
        if (typing) return;
        const key = ev.key.toLowerCase();
        if (key === 'z' && !ev.shiftKey) {
            ev.preventDefault();
            undo();
        } else if (key === 'y' || (key === 'z' && ev.shiftKey)) {
            ev.preventDefault();
            redo();
        }
    });

    // The Robot model panel changed the robot (presets, D-H table) while the builder was hidden
    onModel(next => {
        if (visible || !next) return;
        const normalized = normalize(next);
        if (JSON.stringify(normalized) !== snapshot()) {
            model = normalized;
            q = model.joints.map(() => 0);
            if (selection.kind === 'joint' && selection.index >= model.joints.length) selection = { kind: 'joint', index: 0 };
            stats = robotStats(model);
            previousStats = null;
        }
    });

    // ------------------------------------------------------------ animation (preview only)
    function poseAt(now) {
        return model.joints.map((j, i) => {
            if (j.type === 'F') return 0;
            const [lo, hi] = j.type === 'C' ? [-Math.PI, Math.PI] : jointRange(j);
            let value = q[i] ?? 0;
            if (demo) value = (lo + hi) / 2 + ((hi - lo) / 2) * 0.55 * Math.sin(now / 1300 + i * 1.2);
            if (test && test.kind === 'joint' && test.index === i) {
                const k = (now - test.start) / TEST_MS;
                if (k < 1) {
                    const amp = Math.min(j.type === 'P' ? (hi - lo) * 0.35 : 35 * DEG, (hi - lo) / 2.5);
                    const centre = Math.min(hi - amp, Math.max(lo + amp, value));
                    value = centre + amp * Math.sin(k * Math.PI * 2) * Math.sin(k * Math.PI);
                }
            }
            return clampToRange(j, value);
        });
    }

    let lastTool = null;
    function tick(now) {
        requestAnimationFrame(tick);
        if (!visible || !viewer) return;
        if (test && now - test.start > TEST_MS) test = null;
        viewer.setPose(poseAt(now));
        // gripper cycling (Test part on the tool) animates the opening only in the preview
        const tool = toolOf(model);
        if (test?.kind === 'tool' && tool.spec.fingers) {
            const k = (now - test.start) / TEST_MS;
            const open = 0.5 + 0.5 * Math.cos(k * Math.PI * 2);
            const shown = { ...model, tool: { type: tool.type, length: tool.length, open } };
            viewer.setModel(shown);
            lastTool = true;
        } else if (lastTool) {
            viewer.setModel(model);
            lastTool = null;
        }
        if (message && message.level !== 'error' && now - message.at > 6000) say(null);
        if (previousStats && now > deltaUntil) {
            previousStats = null;
            renderStats();
        }
    }
    requestAnimationFrame(tick);

    // ------------------------------------------------------------ 3D view
    createViewer($('#rb-viewport'), {
        onPick: index => select({ kind: 'joint', index }),
        onPickPart: part => select({ kind: part }),
    })
        .then(v => {
            viewer = v;
            $('#rb-loading')?.remove();
            viewer.setModel(model, { reframe: true });
            viewer.setAutoRotate(turntable && visible);
            viewer.setCameraControls(mode === 'orbit');
            renderAll(false);
        })
        .catch(err => {
            $('#rb-loading').textContent = `3D preview unavailable (${err.message}). The builder still edits the robot.`;
        });

    renderAll(true);

    return {
        update() {},
        onShow() {
            visible = true;
            const current = getModel();
            if (current) {
                const normalized = normalize(current);
                if (JSON.stringify(normalized) !== snapshot()) {
                    model = normalized;
                    q = model.joints.map(() => 0);
                    stats = robotStats(model);
                }
            }
            if (selection.kind === 'joint' && selection.index >= model.joints.length) selection = { kind: 'joint', index: 0 };
            viewer?.setModel(model, { reframe: true });
            viewer?.setAutoRotate(turntable);
            renderAll(true);
        },
        onHide() {
            visible = false;
            viewer?.setAutoRotate(false);
            clearTimeout(applyTimer);
            if (!validateModel(model).length) requestModel(JSON.parse(JSON.stringify(model)), 'builder');
        },
    };
}
