// Simulation 2.0 (#/sim2): the robot platform workspace.
//
//   Robot Model System   description from the Robot model panel (D-H) or an imported URDF + meshes
//   Rendering Engine     CAD-style renderer (materials, studio lighting, shadows, edges, CAD views)
//   Simulation           FK on the joint tree, DLS inverse kinematics, joint limits,
//                        joint / linear motion trajectories and programs of waypoints
//
// It never commands the hardware. "Mirror Robot model" shows the pose of the Robot model panel
// (manual, demo or live encoders) read-only.

import { esc, refreshIcons } from '../util.js';
import { createRenderer } from '../platform/render/renderer.js';
import { buildHierarchy } from '../platform/model/hierarchy.js';
import { descriptionFromDH, poseFromDH, isMovable } from '../platform/model/description.js';
import { parseURDF, exportURDF } from '../platform/model/urdf.js';
import { MeshLibrary, meshFormat } from '../platform/model/mesh-loader.js';
import { linkTransforms } from '../platform/sim/fk.js';
import { solveIK } from '../platform/sim/ik.js';
import { clampJoint, hasRange, nearLimit } from '../platform/sim/limits.js';
import { planJointMove, planLinearMove, buildProgram } from '../platform/sim/trajectory.js';
import { position, toXyzRpy, multiply, axisAngle } from '../platform/math.js';
import { createCollisionChecker, firstCollision } from '../platform/sim/collision.js';
import { sampleWorkspace, analyseMotion, motionCsv } from '../platform/sim/workspace.js';
import { drawTimeChart } from '../chart.js';
import { getModel, onModel, onPose, getPose } from '../joint-bus.js';

const DEG = Math.PI / 180;
const PROGRAM_KEY = 'dclab-sim2-programs-v1';
const TRACE_MAX = 3000;
const DEMO_URDF = '/static/samples/urdf/dclab_demo_arm/dclab_demo_arm.urdf';
const DEMO_MESHES = ['meshes/base.stl', 'meshes/gripper_body.stl'];
const finite = v => typeof v === 'number' && Number.isFinite(v);
const rot3 = T => [[T[0][0], T[0][1], T[0][2]], [T[1][0], T[1][1], T[1][2]], [T[2][0], T[2][1], T[2][2]]];
const CHART_COLORS = ['#3b82f6', '#f97316', '#22c55e', '#a855f7', '#ef4444', '#14b8a6', '#eab308', '#ec4899'];
const JOG_STEPS = [1, 5, 10, 25, 50];
const JOG_ANGLES = [1, 5, 15];

export function mountSimulation2(root, store) {
    let visible = false;
    let source = 'model';            // 'model' (Robot model panel) | 'urdf'
    let mirror = false;              // follow the Robot model panel's pose
    let description = null;
    let hierarchy = null;
    let pose = {};
    let view = null;
    let tab = 'joints';
    let meshes = null;
    let urdfInfo = null;             // {fileName, warnings, missing}
    let tip = null;
    let keepOrientation = true;
    let dragIK = false;
    let lastIK = null;
    let motion = null;               // running plan {plan, t, loop, kind}
    let trace = [];
    let showTrace = true;
    let programSettings = { profile: 'trapezoid', speed: 1, loop: false };
    let waypoints = [];
    let programErrors = [];
    let modelTimer = null;
    let collide = true;              // live collision check (self + floor)
    let checker = null;
    let collision = null;            // last check result
    let workspaceOn = false;
    let workspaceInfo = null;
    let lastPlan = null;             // {plan, label, collision, analysis} - shown in the Charts tab
    let jog = { step: 10, angle: 5, frame: 'world' };
    let jogTimer = null;

    root.innerHTML = `
    <div class="fade-in pt-8">
        <a href="#/start" class="inline-flex items-center gap-2 text-sm text-muted hover:text-blue-500 transition">
            <i data-lucide="arrow-left" class="w-4 h-4"></i> Back to start
        </a>
        <div class="flex flex-wrap items-end justify-between gap-4 mt-3">
            <div>
                <h1 class="text-3xl font-extrabold tracking-tight">Simulation 2.0</h1>
                <p class="mt-2 text-sm text-muted max-w-3xl">CAD-style robot workspace: robots from the Robot model panel or a URDF file, forward and inverse kinematics on the joint tree, joint limits, and motion programs. It never moves the real robot.</p>
            </div>
            <div class="flex flex-wrap items-center gap-2">
                <div class="segmented">
                    <button class="seg-btn" data-source="model" title="The robot defined in Hardware connection > Robot model"><i data-lucide="box" class="w-3.5 h-3.5"></i> Robot model</button>
                    <button class="seg-btn" data-source="urdf" title="An imported URDF"><i data-lucide="file-code-2" class="w-3.5 h-3.5"></i> URDF</button>
                </div>
                <label class="btn btn-outline btn-sm cursor-pointer" title="Pick the .urdf together with its mesh files"><i data-lucide="upload" class="w-4 h-4"></i> Import URDF<input id="s2-files" type="file" multiple accept=".urdf,.xml,.stl,.dae,.obj,.glb,.gltf" class="hidden"></label>
                <label class="btn btn-outline btn-sm cursor-pointer" title="Pick the robot's package folder (URDF + meshes)"><i data-lucide="folder-open" class="w-4 h-4"></i> Folder<input id="s2-folder" type="file" webkitdirectory class="hidden"></label>
                <button id="s2-demo" class="btn btn-outline btn-sm" title="A 4-axis arm with a gripper (branched tree, mimic joint, STL meshes)"><i data-lucide="sparkles" class="w-4 h-4"></i> Demo URDF</button>
                <button id="s2-export" class="btn btn-outline btn-sm"><i data-lucide="download" class="w-4 h-4"></i> Export URDF</button>
            </div>
        </div>
        <div id="s2-banner" class="mt-3"></div>

        <div class="s2-grid mt-4">
            <aside class="panel p-4 min-w-0 s2-side">
                <div class="segmented w-full" id="s2-tabs">
                    <button class="seg-btn active" data-tab="joints">Joints</button>
                    <button class="seg-btn" data-tab="ik">IK</button>
                    <button class="seg-btn" data-tab="program">Program</button>
                    <button class="seg-btn" data-tab="charts">Charts</button>
                    <button class="seg-btn" data-tab="robot">Robot</button>
                </div>
                <div id="s2-panel" class="mt-4"></div>
            </aside>
            <section class="s2-viewport" id="s2-viewport">
                <div class="s2-toolbar">
                    <div class="s2-group">
                        ${['iso', 'front', 'right', 'top'].map(v => `<button class="s2-tool" data-view="${v}" title="${v} view">${v === 'iso' ? 'Iso' : v[0].toUpperCase() + v.slice(1)}</button>`).join('')}
                        <button class="s2-tool" data-act="fit" title="Fit the robot"><i data-lucide="scan" class="w-3.5 h-3.5"></i></button>
                    </div>
                    <div class="s2-group">
                        <button class="s2-tool" data-act="projection" id="s2-proj" title="Perspective / orthographic">Persp</button>
                        <button class="s2-tool active" data-flag="edges" title="CAD outline edges">Edges</button>
                        <button class="s2-tool active" data-flag="shadows" title="Shadows">Shadows</button>
                        <button class="s2-tool" data-flag="frames" title="Link frames">Frames</button>
                        <button class="s2-tool active" data-flag="grid" title="Floor grid">Grid</button>
                        <button class="s2-tool active" data-act="collide" title="Live self-collision and floor check (red = touching)"><i data-lucide="shield-alert" class="w-3.5 h-3.5"></i> Collisions</button>
                        <button class="s2-tool" data-act="workspace" title="Show the reachable tool points"><i data-lucide="sparkles" class="w-3.5 h-3.5"></i> Workspace</button>
                        <button class="s2-tool" data-act="shot" title="Save a PNG"><i data-lucide="camera" class="w-3.5 h-3.5"></i></button>
                    </div>
                </div>
                <div class="s2-hud" id="s2-hud"></div>
                <div class="s2-loading" id="s2-loading">Starting the renderer…</div>
            </section>
        </div>
    </div>`;

    const $ = sel => root.querySelector(sel);

    // ------------------------------------------------------------ robot
    const movable = () => (hierarchy ? hierarchy.movable : []);
    const chainJoints = () => (hierarchy ? hierarchy.chain(tip || hierarchy.tip).filter(isMovable) : []);

    async function setDescription(next, { keepPose = true, reframe = true } = {}) {
        description = next;
        hierarchy = buildHierarchy(next);
        if (!hierarchy.ok) {
            showBanner('error', `This robot cannot be used: ${hierarchy.errors.join('; ')}`);
            return;
        }
        if (!tip || !hierarchy.links.has(tip)) tip = hierarchy.tip;
        const previous = keepPose ? pose : {};
        pose = {};
        for (const j of hierarchy.movable) pose[j.name] = clampJoint(j, previous[j.name] ?? 0);
        stopMotion();
        trace = [];
        loadProgram();
        if (view) {
            await view.setRobot(next, { meshes, reframe });
            view.setTrace([]);
            applyPose();
        }
        renderPanel();
        renderBanner();
    }

    function fromRobotModel({ reframe = false } = {}) {
        const model = getModel();
        if (!model) return;
        const next = descriptionFromDH(model);
        setDescription(next, { keepPose: true, reframe });
    }

    function applyPose() {
        if (!view || !description) return;
        view.setPose(pose);
        if (collide && checker && view.frames) {
            collision = checker.check(view.frames);
            view.setAlertLinks(collision.colliding ? [...collision.pairs.flatMap(c => [c.a, c.b]), ...collision.floor.map(f => f.link)] : []);
        } else if (collision) {
            collision = null;
            view.setAlertLinks([]);
        }
        if (showTrace && motion) {
            const T = view.toolMatrix();
            if (T) {
                trace.push(position(T));
                if (trace.length > TRACE_MAX) trace.shift();
                view.setTrace(trace);
            }
        }
        renderHud();
        if (tab === 'joints') updateJointInputs();
    }

    function toolPose() {
        if (!description) return null;
        const frames = linkTransforms(description, hierarchy, pose);
        return frames.get(tip || hierarchy.tip) || null;
    }

    // ------------------------------------------------------------ banner / HUD
    function showBanner(level, text) {
        const cls = level === 'error' ? 'banner-err' : level === 'warn' ? 'banner-warn' : level === 'ok' ? 'banner-ok' : 'banner-note';
        const icon = level === 'error' ? 'x-circle' : level === 'warn' ? 'alert-triangle' : level === 'ok' ? 'check-circle-2' : 'info';
        $('#s2-banner').innerHTML = text ? `<div class="${cls}"><i data-lucide="${icon}" class="w-4 h-4 mt-0.5 shrink-0"></i><span>${text}</span></div>` : '';
        refreshIcons();
    }

    function renderBanner() {
        root.querySelectorAll('[data-source]').forEach(b => b.classList.toggle('active', b.dataset.source === source));
        if (source === 'urdf' && urdfInfo) {
            const missing = meshes?.missing?.size ? ` · <b>${meshes.missing.size} mesh file(s) not found</b> (shown as small boxes) - import them together with the URDF` : '';
            const warn = urdfInfo.warnings.length ? ` · ${urdfInfo.warnings.length} warning(s), see Robot tab` : '';
            showBanner(missing || warn ? 'warn' : 'ok', `URDF <b>${esc(urdfInfo.fileName)}</b>: ${esc(description?.name || '')}, ${description?.links.length} links, ${movable().length} moving joints${warn}${missing}`);
        } else if (source === 'model') {
            showBanner('note', `Robot from the <a class="text-blue-500" href="#/hardware">Robot model</a> panel (<b>${esc(getModel()?.name || '')}</b>): edit its D-H table and this view follows.${mirror ? ' <b>Mirroring</b> its pose (manual / demo / live encoders).' : ''}`);
        }
    }

    function renderHud() {
        const T = toolPose();
        if (!T) {
            $('#s2-hud').innerHTML = '';
            return;
        }
        const { rpy } = toXyzRpy(T);
        const p = position(T).map(v => v * 1000);
        const warnings = chainJoints().filter(j => nearLimit(j, pose[j.name])).map(j => esc(j.label || j.name));
        const ik = lastIK ? `<div class="${lastIK.converged ? 'text-green-500' : 'text-orange-400'}">IK ${lastIK.converged ? 'ok' : 'not reached'} · ${(lastIK.positionError * 1000).toFixed(2)} mm · ${lastIK.iterations} it</div>` : '';
        const playing = motion ? `<div class="text-blue-400">${esc(motion.label)} ${motion.t.toFixed(2)} / ${motion.plan.duration.toFixed(2)} s</div>` : '';
        $('#s2-hud').innerHTML = `
            <div class="font-semibold">${esc(tip || '')}</div>
            <div class="val">X ${p[0].toFixed(1)}  Y ${p[1].toFixed(1)}  Z ${p[2].toFixed(1)} mm</div>
            <div class="val">R ${(rpy[0] / DEG).toFixed(1)}  P ${(rpy[1] / DEG).toFixed(1)}  Y ${(rpy[2] / DEG).toFixed(1)}°</div>
            ${ik}${playing}
            ${warnings.length ? `<div class="text-orange-400">near limit: ${warnings.join(', ')}</div>` : ''}
            ${collisionLine()}
            ${workspaceOn && workspaceInfo ? `<div class="text-muted">workspace: reach ${(workspaceInfo.reach * 1000).toFixed(0)} mm · z ${(workspaceInfo.zMin * 1000).toFixed(0)}…${(workspaceInfo.zMax * 1000).toFixed(0)} mm</div>` : ''}`;
    }

    // Friendly name of a link: the joint that moves it, "base" or "tool"
    function linkLabel(name) {
        if (!hierarchy) return name;
        if (name === hierarchy.root || name === 'base_link') return 'base';
        if (/^(tool0|tcp|ee_finger_\d+)$/.test(name)) return name.startsWith('ee_finger') ? 'gripper' : 'tool';
        let joint = hierarchy.parentJointOf.get(name);
        while (joint && !isMovable(joint)) joint = hierarchy.parentJointOf.get(joint.parent);
        return joint ? (joint.label || joint.name) : name;
    }

    function collisionLine() {
        if (!collide) return '';
        if (!checker) return '<div class="text-muted">collision check: measuring the parts…</div>';
        if (!collision) return '';
        if (!collision.colliding) {
            return `<div class="text-green-500">✓ no collision · clearance ${Number.isFinite(collision.clearance) ? `${(collision.clearance * 1000).toFixed(0)} mm` : '-'}</div>`;
        }
        const items = [
            ...collision.pairs.slice(0, 2).map(c => `${esc(linkLabel(c.a))} ↔ ${esc(linkLabel(c.b))} (${(c.depth * 1000).toFixed(0)} mm)`),
            ...collision.floor.slice(0, 2).map(f => `${esc(linkLabel(f.link))} ↔ floor (${(f.depth * 1000).toFixed(0)} mm)`),
        ];
        return `<div class="text-red-400 font-semibold">⚠ collision: ${items.join(', ')}</div>`;
    }

    function rebuildChecker() {
        if (!view || !description || !hierarchy?.ok) {
            checker = null;
            return;
        }
        try {
            checker = createCollisionChecker(description, hierarchy, view.colliders());
        } catch (err) {
            console.warn('collision model', err);
            checker = null;
        }
        if (workspaceOn) showWorkspace();
        applyPose();
    }

    function showWorkspace() {
        if (!view || !description) return;
        workspaceInfo = sampleWorkspace(description, hierarchy, tip || hierarchy.tip, { count: 3000 });
        view.setPointCloud(workspaceInfo.points);
        renderHud();
    }

    // ------------------------------------------------------------ side panels
    const unit = j => (j.type === 'prismatic' ? 'mm' : '°');
    const toUi = (j, v) => (j.type === 'prismatic' ? v * 1000 : v / DEG);
    const fromUi = (j, v) => (j.type === 'prismatic' ? v / 1000 : v * DEG);
    const range = j => (hasRange(j) ? [toUi(j, j.limit.lower), toUi(j, j.limit.upper)] : j.type === 'prismatic' ? [-500, 500] : [-180, 180]);

    function renderPanel() {
        root.querySelectorAll('[data-tab]').forEach(b => b.classList.toggle('active', b.dataset.tab === tab));
        const panel = $('#s2-panel');
        if (!description || !hierarchy?.ok) {
            panel.innerHTML = '<div class="text-sm text-muted">No robot yet.</div>';
            return;
        }
        if (tab === 'joints') panel.innerHTML = panelJoints();
        if (tab === 'ik') panel.innerHTML = panelIK();
        if (tab === 'program') panel.innerHTML = panelProgram();
        if (tab === 'charts') panel.innerHTML = panelCharts();
        if (tab === 'robot') panel.innerHTML = panelRobot();
        refreshIcons();
        if (tab === 'joints') updateJointInputs();
        if (tab === 'charts') drawCharts();
    }

    function panelJoints() {
        const rows = movable().map(j => {
            const [lo, hi] = range(j);
            const step = j.type === 'prismatic' ? 0.5 : 0.1;
            return `<div class="s2-joint" data-joint-row="${esc(j.name)}">
                <div class="flex items-center justify-between text-xs"><span class="font-semibold">${esc(j.label || j.name)}</span>
                    <span class="text-muted">${j.type}${hasRange(j) ? ` · ${lo.toFixed(0)}…${hi.toFixed(0)} ${unit(j)}` : ' · no limit'}</span></div>
                <div class="flex items-center gap-2 mt-1">
                    <input type="range" class="rm-slider" data-joint="${esc(j.name)}" min="${lo}" max="${hi}" step="${step}" ${mirror ? 'disabled' : ''}>
                    <input type="number" class="mini val" style="width:84px" data-joint-num="${esc(j.name)}" step="${step}" ${mirror ? 'disabled' : ''}>
                    <span class="text-[11px] text-muted w-6">${unit(j)}</span>
                </div></div>`;
        }).join('');
        return `
            ${source === 'model' ? `<label class="flex items-center gap-2 text-xs mb-3"><input type="checkbox" id="s2-mirror" ${mirror ? 'checked' : ''}> Mirror the Robot model panel (manual / demo / live encoders)</label>` : ''}
            <div class="flex flex-col gap-3">${rows}</div>
            <div class="flex gap-2 mt-4">
                <button class="btn btn-outline btn-sm" data-act="home" ${mirror ? 'disabled' : ''}><i data-lucide="home" class="w-4 h-4"></i> Home</button>
                <button class="btn btn-outline btn-sm" data-act="home-move" ${mirror ? 'disabled' : ''} title="Joint move to zero with the trajectory planner">Move home</button>
            </div>`;
    }

    function updateJointInputs() {
        for (const j of movable()) {
            const v = toUi(j, pose[j.name] ?? 0);
            const slider = root.querySelector(`[data-joint="${CSS.escape(j.name)}"]`);
            const num = root.querySelector(`[data-joint-num="${CSS.escape(j.name)}"]`);
            if (slider && document.activeElement !== slider) slider.value = v;
            if (num && document.activeElement !== num) num.value = v.toFixed(j.type === 'prismatic' ? 1 : 1);
            root.querySelector(`[data-joint-row="${CSS.escape(j.name)}"]`)?.classList.toggle('near', nearLimit(j, pose[j.name] ?? 0));
        }
    }

    function panelIK() {
        const T = toolPose();
        const p = T ? position(T).map(v => (v * 1000).toFixed(1)) : ['0', '0', '0'];
        const tips = hierarchy.tips.filter(name => hierarchy.chain(name).some(isMovable));
        return `
            <p class="text-xs text-muted">Inverse kinematics (damped least squares on the joint tree). Type a target, or drag the orange ball in the 3D view.</p>
            <label class="text-[11px] text-muted block mt-3">End effector (tip link)
                <select class="mini mt-0.5" id="s2-tip">${tips.map(name => `<option value="${esc(name)}" ${name === tip ? 'selected' : ''}>${esc(name)}</option>`).join('')}</select></label>
            <div class="grid grid-cols-3 gap-2 mt-3">
                ${['X', 'Y', 'Z'].map((a, k) => `<label class="text-[11px] text-muted">${a} mm<input class="mini val mt-0.5" type="number" step="1" id="s2-t${k}" value="${p[k]}"></label>`).join('')}
            </div>
            <label class="flex items-center gap-2 text-xs mt-3"><input type="checkbox" id="s2-keep" ${keepOrientation ? 'checked' : ''}> Keep the tool orientation</label>
            <label class="flex items-center gap-2 text-xs mt-1"><input type="checkbox" id="s2-drag" ${dragIK ? 'checked' : ''}> Drag the target in 3D (live IK)</label>
            <div class="flex flex-wrap gap-2 mt-4">
                <button class="btn btn-outline btn-sm" data-act="ik-here" title="Target = where the tool is now">Use tool position</button>
                <button class="btn btn-blue btn-sm" data-act="ik-jump">Solve</button>
                <button class="btn btn-outline btn-sm" data-act="ik-joint" title="Synchronised joint move">Move (joint)</button>
                <button class="btn btn-outline btn-sm" data-act="ik-linear" title="Straight line of the tool">Move (linear)</button>
            </div>
            <div id="s2-ik-status" class="mt-3 text-xs">${ikStatus()}</div>

            <div class="s2-jog mt-5">
                <div class="flex items-center justify-between gap-2">
                    <span class="text-xs font-bold">Jog the tool</span>
                    <div class="segmented" style="padding:2px">
                        <button class="seg-btn ${jog.frame === 'world' ? 'active' : ''}" style="padding:3px 10px;font-size:11px" data-jog-frame="world" title="Steps along the world axes">World</button>
                        <button class="seg-btn ${jog.frame === 'tool' ? 'active' : ''}" style="padding:3px 10px;font-size:11px" data-jog-frame="tool" title="Steps along the tool's own axes">Tool</button>
                    </div>
                </div>
                <div class="grid grid-cols-2 gap-2 mt-2">
                    <label class="text-[11px] text-muted">Step<select class="mini mt-0.5" id="s2-jog-step">${JOG_STEPS.map(v => `<option value="${v}" ${jog.step === v ? 'selected' : ''}>${v} mm</option>`).join('')}</select></label>
                    <label class="text-[11px] text-muted">Turn<select class="mini mt-0.5" id="s2-jog-angle">${JOG_ANGLES.map(v => `<option value="${v}" ${jog.angle === v ? 'selected' : ''}>${v}°</option>`).join('')}</select></label>
                </div>
                <div class="s2-jog-grid mt-2">
                    ${['x', 'y', 'z'].map((a, k) => `
                        <button class="s2-jog-btn" data-jog="${a}" data-dir="-1" style="--axis:${['#ef4444', '#22c55e', '#3b82f6'][k]}">${a.toUpperCase()}−</button>
                        <button class="s2-jog-btn" data-jog="${a}" data-dir="1" style="--axis:${['#ef4444', '#22c55e', '#3b82f6'][k]}">${a.toUpperCase()}+</button>`).join('')}
                    ${['x', 'y', 'z'].map((a, k) => `
                        <button class="s2-jog-btn" data-jog="r${a}" data-dir="-1" style="--axis:${['#ef4444', '#22c55e', '#3b82f6'][k]}">R${a}−</button>
                        <button class="s2-jog-btn" data-jog="r${a}" data-dir="1" style="--axis:${['#ef4444', '#22c55e', '#3b82f6'][k]}">R${a}+</button>`).join('')}
                </div>
                <p class="text-[11px] text-muted mt-1.5">Click for one step, hold to keep moving. Rotations keep the tool point in place (needs enough axes).</p>
                <div id="s2-jog-status" class="text-[11px] mt-1"></div>
            </div>`;
    }

    // One jog step: IK to the tool pose shifted / turned in the world or tool frame
    function jogStep(axis, dir) {
        const T = toolPose();
        if (!T || mirror) return false;
        stopMotion();
        const R = rot3(T);
        const p = position(T);
        const k = { x: 0, y: 1, z: 2 }[axis.slice(-1)];
        const unitAxis = [0, 0, 0];
        unitAxis[k] = 1;
        const world = jog.frame === 'tool' ? [R[0][k], R[1][k], R[2][k]] : unitAxis;
        let goal;
        if (axis.startsWith('r')) {
            const turn = axisAngle(world, dir * jog.angle * DEG);
            const R4 = multiply(turn, [[R[0][0], R[0][1], R[0][2], 0], [R[1][0], R[1][1], R[1][2], 0], [R[2][0], R[2][1], R[2][2], 0], [0, 0, 0, 1]]);
            goal = { position: p, rotation: rot3(R4) };
        } else {
            const d = (dir * jog.step) / 1000;
            goal = { position: p.map((v, i) => v + world[i] * d), rotation: keepOrientation ? R : null };
        }
        const r = solveIK(description, hierarchy, pose, goal, { tip, orientation: !!goal.rotation, maxIterations: 60, restarts: 0 });
        const status = $('#s2-jog-status');
        const ok = r.converged && (!goal.rotation || r.softOrientation || r.orientationError < 0.01);
        if (!ok) {
            if (status) status.innerHTML = '<span class="text-orange-400">✗ cannot go further that way (joint limit or workspace edge)</span>';
            return false;
        }
        pose = r.pose;
        lastIK = r;
        applyPose();
        if (status) {
            const q = position(toolPose()).map(v => (v * 1000).toFixed(1));
            status.innerHTML = `<span class="text-green-500">✓</span> tool at ${q.join(', ')} mm${r.softOrientation ? ' · orientation kept as close as possible' : ''}`;
        }
        [0, 1, 2].forEach(i => {
            const el = $(`#s2-t${i}`);
            if (el) el.value = (position(toolPose())[i] * 1000).toFixed(1);
        });
        return true;
    }

    function stopJog() {
        clearInterval(jogTimer);
        clearTimeout(jogTimer);
        jogTimer = null;
    }

    // ------------------------------------------------------------ charts of the last move
    function panelCharts() {
        if (!lastPlan) {
            return '<p class="text-xs text-muted">Run a move (IK joint / linear move, Move home or a program) and its joint positions, joint speeds and tool speed are plotted here.</p>';
        }
        const a = analysis();
        const maxTool = Math.max(...a.toolSpeed) * 1000;
        const hit = lastPlan.collision;
        return `
            <div class="flex items-center justify-between gap-2">
                <div><div class="text-xs font-bold">${esc(lastPlan.label)}</div>
                    <div class="text-[11px] text-muted">${a.duration.toFixed(2)} s · tool path ${(a.pathLength * 1000).toFixed(0)} mm · peak tool speed ${maxTool.toFixed(0)} mm/s</div></div>
                <button class="btn btn-outline btn-sm" data-act="csv" title="Time, joint values and tool position as CSV"><i data-lucide="download" class="w-4 h-4"></i> CSV</button>
            </div>
            ${hit ? `<div class="text-[11px] text-red-400 mt-2">⚠ collision at ${hit.t.toFixed(2)} s: ${hit.result.pairs.map(c => `${esc(linkLabel(c.a))} ↔ ${esc(linkLabel(c.b))}`).concat(hit.result.floor.map(f => `${esc(linkLabel(f.link))} ↔ floor`)).slice(0, 3).join(', ')}</div>`
                : checker ? '<div class="text-[11px] text-green-500 mt-2">✓ no collision along this move</div>' : ''}
            <div class="text-[11px] font-semibold mt-3">Joint positions (° / mm)</div>
            <canvas class="s2-chart" id="s2-chart-pos"></canvas>
            <div class="text-[11px] font-semibold mt-2">Joint speeds (°/s / mm/s)</div>
            <canvas class="s2-chart" id="s2-chart-vel"></canvas>
            <div class="text-[11px] font-semibold mt-2">Tool speed (mm/s)</div>
            <canvas class="s2-chart" id="s2-chart-tool"></canvas>`;
    }

    function analysis() {
        if (!lastPlan.analysis) {
            const joints = chainJoints().filter(j => !j.mimic);
            lastPlan.analysis = analyseMotion(lastPlan.plan, description, hierarchy, tip || hierarchy.tip, joints, { samples: 240 });
        }
        return lastPlan.analysis;
    }

    function drawCharts() {
        if (!lastPlan) return;
        const a = analysis();
        const scaleOf = j => (j.type === 'prismatic' ? 1000 : 1 / DEG);
        const series = data => a.joints.map((j, i) => ({ label: `${j.label || j.name}`, t: a.t, y: data[i].map(v => v * scaleOf(j)), color: CHART_COLORS[i % CHART_COLORS.length] }));
        const opts = { x0: 0, x1: a.duration };
        const pos = $('#s2-chart-pos');
        if (pos) drawTimeChart(pos, { ...opts, series: series(a.values) });
        const vel = $('#s2-chart-vel');
        if (vel) drawTimeChart(vel, { ...opts, series: series(a.velocities) });
        const tool = $('#s2-chart-tool');
        if (tool) drawTimeChart(tool, { ...opts, series: [{ label: 'tool', t: a.t, y: a.toolSpeed.map(v => v * 1000), color: '#f97316' }] });
    }

    function ikStatus() {
        if (!lastIK) return '';
        return lastIK.converged
            ? `<span class="text-green-500">✓ reached</span> · error ${(lastIK.positionError * 1000).toFixed(3)} mm${keepOrientation ? `, ${(lastIK.orientationError / DEG).toFixed(3)}°` : ''} · ${lastIK.iterations} iterations`
            : `<span class="text-orange-400">✗ not reachable</span> · closest ${(lastIK.positionError * 1000).toFixed(1)} mm away (outside the workspace or blocked by a joint limit)`;
    }

    function panelProgram() {
        const rows = waypoints.map((w, i) => `<tr>
            <td class="text-muted">${i + 1}</td>
            <td>${i === 0 ? '<span class="text-[11px] text-muted">start</span>' : `<select class="mini" style="width:84px" data-wp="${i}" data-wp-key="move">
                <option value="joint" ${w.move !== 'linear' ? 'selected' : ''}>joint</option><option value="linear" ${w.move === 'linear' ? 'selected' : ''}>linear</option></select>`}</td>
            <td>${i === 0 ? '' : `<input class="mini val" style="width:58px" type="number" min="5" max="100" step="5" data-wp="${i}" data-wp-key="speed" value="${Math.round((w.speed || 1) * 100)}">`}</td>
            <td><input class="mini val" style="width:56px" type="number" min="0" step="0.1" data-wp="${i}" data-wp-key="dwell" value="${w.dwell || 0}"></td>
            <td><div class="flex gap-1"><button class="icon-btn" style="width:28px;height:28px" data-wp-go="${i}" title="Go to this pose"><i data-lucide="locate-fixed" class="w-3.5 h-3.5"></i></button>
                <button class="icon-btn" style="width:28px;height:28px" data-wp-del="${i}" title="Delete"><i data-lucide="trash-2" class="w-3.5 h-3.5"></i></button></div></td>
        </tr>`).join('');
        return `
            <p class="text-xs text-muted">A program is a list of poses. Joint moves are synchronised (all joints arrive together); linear moves keep the tool on a straight line.</p>
            <div class="flex flex-wrap gap-2 mt-3">
                <button class="btn btn-blue btn-sm" data-act="wp-add" ${mirror ? 'disabled' : ''}><i data-lucide="plus" class="w-4 h-4"></i> Add current pose</button>
                <button class="btn btn-outline btn-sm" data-act="wp-clear">Clear</button>
                <button class="btn btn-outline btn-sm" data-act="wp-save" title="Save the program as JSON"><i data-lucide="download" class="w-4 h-4"></i></button>
                <label class="btn btn-outline btn-sm cursor-pointer" title="Load a program JSON"><i data-lucide="upload" class="w-4 h-4"></i><input id="s2-prog-file" type="file" accept=".json" class="hidden"></label>
            </div>
            <div class="mt-3 overflow-x-auto"><table class="hw-table"><thead><tr><th>#</th><th>Move</th><th>Speed %</th><th>Dwell s</th><th></th></tr></thead>
                <tbody>${rows || '<tr><td colspan="5" class="text-muted text-xs">Move the robot (Joints / IK tab), then add poses.</td></tr>'}</tbody></table></div>
            <div class="grid grid-cols-2 gap-2 mt-3">
                <label class="text-[11px] text-muted">Profile<select class="mini mt-0.5" id="s2-profile">
                    <option value="trapezoid" ${programSettings.profile === 'trapezoid' ? 'selected' : ''}>Trapezoid</option>
                    <option value="quintic" ${programSettings.profile === 'quintic' ? 'selected' : ''}>Quintic (smooth)</option></select></label>
                <label class="text-[11px] text-muted">Playback speed<select class="mini mt-0.5" id="s2-speed">
                    ${[0.25, 0.5, 1, 2].map(s => `<option value="${s}" ${programSettings.speed === s ? 'selected' : ''}>${s}x</option>`).join('')}</select></label>
            </div>
            <label class="flex items-center gap-2 text-xs mt-3"><input type="checkbox" id="s2-loop" ${programSettings.loop ? 'checked' : ''}> Loop</label>
            <label class="flex items-center gap-2 text-xs mt-1"><input type="checkbox" id="s2-trace" ${showTrace ? 'checked' : ''}> Show the tool path</label>
            <div class="flex gap-2 mt-3">
                <button class="btn btn-blue btn-sm" data-act="play" ${waypoints.length < 2 || mirror ? 'disabled' : ''}><i data-lucide="play" class="w-4 h-4"></i> Play</button>
                <button class="btn btn-outline btn-sm" data-act="stop"><i data-lucide="square" class="w-4 h-4"></i> Stop</button>
            </div>
            <div id="s2-prog-info" class="mt-3 text-xs">${programInfo()}</div>`;
    }

    function programInfo() {
        const lines = programErrors.map(e => `<div class="text-orange-400">${esc(e)}</div>`);
        if (motion?.kind === 'program') lines.unshift(`<div class="text-blue-400">Playing move ${motion.segment ?? 1} - ${motion.t.toFixed(2)} / ${motion.plan.duration.toFixed(2)} s</div>`);
        return lines.join('');
    }

    function panelRobot() {
        const rows = description.joints.map(j => `<tr><td class="font-semibold text-[11px]">${esc(j.label || j.name)}</td><td class="text-[11px]">${j.type}${j.mimic ? ` (mimic ${esc(j.mimic.joint)})` : ''}</td>
            <td class="text-[11px] text-muted">${esc(j.parent)} → ${esc(j.child)}</td>
            <td class="val text-[11px]">${hasRange(j) ? `${toUi(j, j.limit.lower).toFixed(0)}…${toUi(j, j.limit.upper).toFixed(0)} ${unit(j)}` : '-'}</td></tr>`).join('');
        const warnings = [...(hierarchy.warnings || []), ...(urdfInfo && source === 'urdf' ? urdfInfo.warnings : [])];
        const missing = source === 'urdf' && meshes?.missing?.size ? [...meshes.missing] : [];
        return `
            <div class="status-row"><span class="k">Name</span><span class="v">${esc(description.name)}</span></div>
            <div class="status-row"><span class="k">Source</span><span class="v">${description.source === 'dh' ? 'Robot model (D-H)' : `URDF${urdfInfo ? ` · ${esc(urdfInfo.fileName)}` : ''}`}</span></div>
            <div class="status-row"><span class="k">Links / joints / moving</span><span class="v">${description.links.length} / ${description.joints.length} / ${movable().length}</span></div>
            <div class="status-row"><span class="k">Root → end effector</span><span class="v">${esc(hierarchy.root)} → ${esc(tip || '')}</span></div>
            <div class="mt-3 overflow-x-auto"><table class="hw-table"><thead><tr><th>Joint</th><th>Type</th><th>Parent → child</th><th>Limits</th></tr></thead><tbody>${rows}</tbody></table></div>
            ${warnings.length ? `<div class="mt-3 text-xs text-orange-400">${warnings.map(esc).join('<br>')}</div>` : ''}
            ${missing.length ? `<div class="mt-3 text-xs text-orange-400">Missing meshes:<br>${missing.map(esc).join('<br>')}</div>` : ''}
            <p class="mt-3 text-[11px] text-muted">URDF: lengths in metres, angles in radians. Xacro files must be expanded first (<code>ros2 run xacro xacro robot.urdf.xacro &gt; robot.urdf</code>). Meshes: STL, OBJ, DAE, glTF/GLB.</p>`;
    }

    // ------------------------------------------------------------ IK and motion
    function readTarget() {
        const p = [0, 1, 2].map(k => Number($(`#s2-t${k}`)?.value) / 1000);
        if (p.some(v => !Number.isFinite(v))) throw new Error('type X, Y and Z in mm');
        return p;
    }

    function ikGoal(p) {
        const T = toolPose();
        return { position: p, rotation: keepOrientation && T ? rot3(T) : null };
    }

    function solveTo(p) {
        const r = solveIK(description, hierarchy, pose, ikGoal(p), { tip, orientation: keepOrientation });
        lastIK = r;
        return r;
    }

    function startMotion(plan, { label, kind = 'move', loop = false } = {}) {
        stopMotion();
        if (!plan.duration) {
            if (plan.end) pose = { ...plan.end };
            applyPose();
            return;
        }
        lastPlan = { plan, label, collision: checker && collide ? firstCollision(checker, plan, Math.max(0.01, plan.duration / 300)) : null };
        if (tab === 'charts') renderPanel();
        motion = { plan, t: 0, label, kind, loop, last: performance.now() };
        trace = [];
        requestAnimationFrame(stepMotion);
    }

    function stopMotion() {
        motion = null;
    }

    function stepMotion(now) {
        if (!motion) return;
        const dt = Math.min(0.1, (now - motion.last) / 1000) * (motion.kind === 'program' ? programSettings.speed : 1);
        motion.last = now;
        motion.t = Math.min(motion.plan.duration, motion.t + dt);
        const sample = motion.plan.sample(motion.t);
        if (sample.pose) {
            pose = sample.pose;
            motion.segment = sample.segment;
        } else {
            pose = sample;
        }
        applyPose();
        if (tab === 'program' && motion.kind === 'program') $('#s2-prog-info').innerHTML = programInfo();
        if (motion.t >= motion.plan.duration) {
            if (motion.loop) {
                motion.t = 0;
            } else {
                stopMotion();
                renderHud();
                if (tab === 'program') $('#s2-prog-info').innerHTML = programInfo();
                return;
            }
        }
        requestAnimationFrame(stepMotion);
    }

    // ------------------------------------------------------------ program storage
    const programKey = () => `${description?.source}:${description?.name}`;
    function loadProgram() {
        try {
            const all = JSON.parse(localStorage.getItem(PROGRAM_KEY)) || {};
            waypoints = (all[programKey()] || []).filter(w => w.pose && typeof w.pose === 'object');
        } catch {
            waypoints = [];
        }
    }
    function saveProgram() {
        try {
            const all = JSON.parse(localStorage.getItem(PROGRAM_KEY)) || {};
            all[programKey()] = waypoints;
            localStorage.setItem(PROGRAM_KEY, JSON.stringify(all));
        } catch {
            // storage unavailable
        }
    }

    // ------------------------------------------------------------ URDF import
    async function importFiles(fileList) {
        const files = [...fileList];
        const urdfFile = files.find(f => /\.(urdf|xml)$/i.test(f.name));
        if (!urdfFile) {
            showBanner('error', 'Pick the <b>.urdf</b> file (together with its mesh files, or choose the whole package folder).');
            return;
        }
        await loadUrdf(await urdfFile.text(), urdfFile.name, files.filter(f => meshFormat(f.name)));
    }

    async function loadUrdf(text, fileName, meshFiles) {
        let parsed;
        try {
            parsed = parseURDF(text);
        } catch (err) {
            showBanner('error', `${esc(fileName)}: ${esc(err.message)}`);
            return;
        }
        meshes = new MeshLibrary(meshFiles.map(f => (f.webkitRelativePath ? Object.assign(f, { path: f.webkitRelativePath }) : f)));
        urdfInfo = { fileName, warnings: parsed.warnings };
        source = 'urdf';
        mirror = false;
        tip = null;
        await setDescription(parsed.description, { keepPose: false, reframe: true });
        setTimeout(renderBanner, 1500);    // meshes load in the background; report missing ones
    }

    async function loadDemo() {
        const text = await (await fetch(DEMO_URDF, { cache: 'no-store' })).text();
        const base = DEMO_URDF.replace(/[^/]+$/, '');
        const meshFiles = await Promise.all(DEMO_MESHES.map(async rel => ({
            name: rel.split('/').pop(),
            path: `dclab_demo_arm/${rel}`,
            data: await (await fetch(base + rel, { cache: 'no-store' })).arrayBuffer(),
        })));
        await loadUrdf(text, 'dclab_demo_arm.urdf', meshFiles);
    }

    function download(name, blob) {
        const link = document.createElement('a');
        link.href = URL.createObjectURL(blob);
        link.download = name;
        link.click();
        URL.revokeObjectURL(link.href);
    }

    // ------------------------------------------------------------ events
    root.addEventListener('input', ev => {
        const el = ev.target;
        const name = el.dataset.joint || el.dataset.jointNum;
        if (name && hierarchy) {
            const j = hierarchy.joints.get(name);
            const v = Number(el.value);
            if (!Number.isFinite(v)) return;
            stopMotion();
            pose = { ...pose, [name]: clampJoint(j, fromUi(j, v)) };
            lastIK = null;
            applyPose();
        }
    });

    root.addEventListener('change', async ev => {
        const el = ev.target;
        if (el.id === 's2-files' || el.id === 's2-folder') {
            if (el.files?.length) await importFiles(el.files);
            el.value = '';
            return;
        }
        if (el.id === 's2-mirror') {
            mirror = el.checked;
            stopMotion();
            renderPanel();
            renderBanner();
            if (mirror) applyMirror(getPose());
            return;
        }
        if (el.id === 's2-tip') {
            tip = el.value;
            view?.hierarchy && (view.hierarchy.tip = tip);
            if (workspaceOn) showWorkspace();
            renderPanel();
            renderHud();
            return;
        }
        if (el.id === 's2-jog-step') jog.step = Number(el.value);
        if (el.id === 's2-jog-angle') jog.angle = Number(el.value);
        if (el.id === 's2-prog-file') {
            const file = el.files?.[0];
            el.value = '';
            if (!file) return;
            try {
                const data = JSON.parse(await file.text());
                const list = Array.isArray(data) ? data : data.waypoints;
                if (!Array.isArray(list) || !list.every(w => w && typeof w.pose === 'object')) throw new Error('no waypoints with poses');
                const known = new Set(movable().map(j => j.name));
                const missing = Object.keys(list[0].pose).filter(name => !known.has(name));
                waypoints = list.map(w => ({ pose: { ...w.pose }, move: w.move === 'linear' ? 'linear' : 'joint', speed: w.speed || 1, dwell: w.dwell || 0 }));
                if (data.settings) programSettings = { ...programSettings, ...data.settings };
                saveProgram();
                renderPanel();
                showBanner(missing.length ? 'warn' : 'ok', `Loaded ${waypoints.length} poses from <b>${esc(file.name)}</b>${missing.length ? ` - joints not in this robot are ignored: ${missing.map(esc).join(', ')}` : ''}.`);
            } catch (err) {
                showBanner('error', `${esc(file.name)}: ${esc(err.message)}`);
            }
            return;
        }
        if (el.id === 's2-keep') keepOrientation = el.checked;
        if (el.id === 's2-drag') {
            dragIK = el.checked;
            const T = toolPose();
            view?.showTarget(dragIK, T ? position(T) : null);
        }
        if (el.id === 's2-profile') programSettings.profile = el.value;
        if (el.id === 's2-speed') programSettings.speed = Number(el.value);
        if (el.id === 's2-loop') programSettings.loop = el.checked;
        if (el.id === 's2-trace') {
            showTrace = el.checked;
            if (!showTrace) view?.setTrace([]);
        }
        if (el.dataset.wp !== undefined) {
            const w = waypoints[Number(el.dataset.wp)];
            const key = el.dataset.wpKey;
            if (key === 'move') w.move = el.value;
            if (key === 'speed') w.speed = Math.min(1, Math.max(0.05, Number(el.value) / 100 || 1));
            if (key === 'dwell') w.dwell = Math.max(0, Number(el.value) || 0);
            saveProgram();
        }
    });

    root.addEventListener('click', async ev => {
        const button = ev.target.closest('button');
        if (!button || button.disabled) return;
        if (button.dataset.source) {
            if (button.dataset.source === 'model') {
                source = 'model';
                urdfInfo = null;
                tip = null;
                fromRobotModel({ reframe: true });
            } else if (source !== 'urdf') {
                showBanner('note', 'Import a URDF (with its meshes) or load the demo URDF.');
            }
            return;
        }
        if (button.dataset.tab) {
            tab = button.dataset.tab;
            renderPanel();
            return;
        }
        if (button.dataset.jogFrame) {
            jog.frame = button.dataset.jogFrame;
            renderPanel();
            return;
        }
        if (button.dataset.jog) return;          // handled on pointerdown (hold to repeat)
        if (button.dataset.view) {
            view?.setView(button.dataset.view);
            return;
        }
        if (button.dataset.flag) {
            const on = !button.classList.contains('active');
            button.classList.toggle('active', on);
            view?.setFlag(button.dataset.flag, on);
            return;
        }
        if (button.dataset.wpGo !== undefined) {
            const w = waypoints[Number(button.dataset.wpGo)];
            startMotion(planJointMove(description.joints, pose, w.pose, { profile: programSettings.profile }), { label: `Go to pose ${Number(button.dataset.wpGo) + 1}` });
            return;
        }
        if (button.dataset.wpDel !== undefined) {
            waypoints.splice(Number(button.dataset.wpDel), 1);
            saveProgram();
            renderPanel();
            return;
        }
        switch (button.id || button.dataset.act) {
            case 's2-demo':
                await loadDemo().catch(err => showBanner('error', `Demo URDF: ${esc(err.message)}`));
                return;
            case 's2-export': {
                if (!description) return;
                const xml = exportURDF(description);
                download(`${(description.name || 'robot').replace(/[^A-Za-z0-9_-]+/g, '_')}.urdf`, new Blob([xml], { type: 'application/xml' }));
                showBanner('ok', `Exported <b>${esc(description.name)}.urdf</b>${description.source === 'dh' ? ' (link shapes as simple cylinders; joints, limits and frames exact)' : ''}.`);
                return;
            }
            default:
                break;
        }
        const act = button.dataset.act;
        if (!description) return;
        try {
            switch (act) {
                case 'fit':
                    view?.fit(undefined, true);
                    break;
                case 'collide':
                    collide = !collide;
                    button.classList.toggle('active', collide);
                    if (!collide) view?.setAlertLinks([]);
                    applyPose();
                    break;
                case 'workspace':
                    workspaceOn = !workspaceOn;
                    button.classList.toggle('active', workspaceOn);
                    if (workspaceOn) showWorkspace();
                    else {
                        view?.setPointCloud(null);
                        renderHud();
                    }
                    break;
                case 'csv':
                    if (lastPlan) download(`${(lastPlan.label || 'motion').replace(/[^A-Za-z0-9_-]+/g, '_')}.csv`, new Blob([motionCsv(analysis())], { type: 'text/csv' }));
                    break;
                case 'wp-save':
                    download(`${(description.name || 'robot').replace(/[^A-Za-z0-9_-]+/g, '_')}_program.json`,
                        new Blob([JSON.stringify({ robot: description.name, settings: programSettings, waypoints }, null, 2)], { type: 'application/json' }));
                    break;
                case 'projection': {
                    const next = view.rig.projection === 'ortho' ? 'perspective' : 'ortho';
                    view.setProjection(next);
                    $('#s2-proj').textContent = next === 'ortho' ? 'Ortho' : 'Persp';
                    break;
                }
                case 'shot':
                    download(`${(description.name || 'robot').replace(/[^A-Za-z0-9_-]+/g, '_')}.png`, await (await fetch(view.screenshot())).blob());
                    break;
                case 'home':
                    stopMotion();
                    for (const j of movable()) pose[j.name] = clampJoint(j, 0);
                    applyPose();
                    break;
                case 'home-move': {
                    const home = {};
                    for (const j of movable()) home[j.name] = clampJoint(j, 0);
                    startMotion(planJointMove(description.joints, pose, home, { profile: programSettings.profile }), { label: 'Home' });
                    break;
                }
                case 'ik-here': {
                    const T = toolPose();
                    position(T).forEach((v, k) => {
                        $(`#s2-t${k}`).value = (v * 1000).toFixed(1);
                    });
                    break;
                }
                case 'ik-jump': {
                    const r = solveTo(readTarget());
                    stopMotion();
                    pose = r.pose;
                    applyPose();
                    $('#s2-ik-status').innerHTML = ikStatus();
                    break;
                }
                case 'ik-joint': {
                    const r = solveTo(readTarget());
                    $('#s2-ik-status').innerHTML = ikStatus();
                    if (r.converged) startMotion(planJointMove(description.joints, pose, r.pose, { profile: programSettings.profile }), { label: 'Joint move' });
                    break;
                }
                case 'ik-linear': {
                    const plan = planLinearMove(description, hierarchy, pose, ikGoal(readTarget()), { keepOrientation, tip });
                    if (!plan.ok) {
                        $('#s2-ik-status').innerHTML = `<span class="text-orange-400">✗ linear move not possible: ${esc(plan.error)}</span>`;
                        break;
                    }
                    lastIK = { converged: true, positionError: 0, orientationError: 0, iterations: 0 };
                    $('#s2-ik-status').innerHTML = `<span class="text-green-500">✓ straight line</span> · ${(plan.length * 1000).toFixed(0)} mm in ${plan.duration.toFixed(2)} s`;
                    startMotion(plan, { label: 'Linear move' });
                    break;
                }
                case 'wp-add':
                    waypoints.push({ pose: { ...pose }, move: waypoints.length ? 'joint' : 'joint', speed: 1, dwell: 0 });
                    saveProgram();
                    renderPanel();
                    break;
                case 'wp-clear':
                    waypoints = [];
                    programErrors = [];
                    saveProgram();
                    renderPanel();
                    break;
                case 'play': {
                    // first move from the current pose to waypoint 1, then the program
                    const program = buildProgram(description, hierarchy, [{ pose: { ...pose } }, ...waypoints], { profile: programSettings.profile });
                    programErrors = program.errors;
                    startMotion(program, { label: 'Program', kind: 'program', loop: programSettings.loop });
                    if (lastPlan?.collision) {
                        const c = lastPlan.collision;
                        const what = c.result.pairs.map(x => `${linkLabel(x.a)} ↔ ${linkLabel(x.b)}`).concat(c.result.floor.map(f => `${linkLabel(f.link)} ↔ floor`))[0];
                        programErrors = [...programErrors, `Collision at ${c.t.toFixed(2)} s: ${what} - see the Charts tab`];
                    }
                    $('#s2-prog-info').innerHTML = programInfo();
                    break;
                }
                case 'stop':
                    stopMotion();
                    renderHud();
                    break;
                default:
                    break;
            }
        } catch (err) {
            showBanner('error', esc(err.message));
        }
    });

    // Jog buttons: one step on press, then repeat while held
    root.addEventListener('pointerdown', ev => {
        const button = ev.target.closest('[data-jog]');
        if (!button || !description || ev.button !== 0) return;
        ev.preventDefault();
        stopJog();
        const axis = button.dataset.jog;
        const dir = Number(button.dataset.dir);
        if (!jogStep(axis, dir)) return;
        jogTimer = setTimeout(() => {
            jogTimer = setInterval(() => {
                if (!jogStep(axis, dir)) stopJog();
            }, 90);
        }, 350);
    });
    ['pointerup', 'pointerleave', 'pointercancel'].forEach(type => root.addEventListener(type, ev => {
        if (type !== 'pointerleave' || ev.target.closest?.('[data-jog]')) stopJog();
    }, true));

    // live IK while the target ball is dragged
    let dragPending = null;
    function onTargetMove(p) {
        if (!dragIK || !description) return;
        dragPending = p;
        requestAnimationFrame(() => {
            if (!dragPending) return;
            const target = dragPending;
            dragPending = null;
            const r = solveTo(target);
            pose = r.pose;
            applyPose();
            [0, 1, 2].forEach(k => {
                const el = $(`#s2-t${k}`);
                if (el) el.value = (target[k] * 1000).toFixed(1);
            });
            const status = $('#s2-ik-status');
            if (status) status.innerHTML = ikStatus();
        });
    }

    function applyMirror(q) {
        const model = getModel();
        if (!mirror || source !== 'model' || !q || !model || !description?.dh) return;
        if (q.length !== model.joints.length) return;
        pose = poseFromDH(model, q);
        applyPose();
    }

    onPose(q => {
        if (visible) applyMirror(q);
    });
    let modelSignature = '';
    onModel(model => {
        if (source !== 'model') return;
        clearTimeout(modelTimer);
        // a different robot (preset, joint count / types) is framed again; a length edit is not
        const signature = `${model?.kind}:${(model?.joints || []).map(j => j.type).join('')}`;
        const reframe = signature !== modelSignature;
        modelSignature = signature;
        modelTimer = setTimeout(() => fromRobotModel({ reframe }), 120);
    });

    // ------------------------------------------------------------ public
    async function ensureView() {
        if (view) return;
        try {
            view = await createRenderer($('#s2-viewport'), {
                screenshots: true,
                onGeometry: () => rebuildChecker(),
                onPick: name => {
                    if (!name) return;
                    view.setSelected(name);
                    tab = 'joints';
                    renderPanel();
                    root.querySelector(`[data-joint-row="${CSS.escape(name)}"]`)?.scrollIntoView({ block: 'nearest' });
                },
            });
            await view.enableTarget(onTargetMove);
            window.dclabSim2 = { view };          // for debugging from the browser console
            $('#s2-loading')?.remove();
            if (description) {
                await view.setRobot(description, { meshes, reframe: true });
                applyPose();
            }
        } catch (err) {
            $('#s2-loading').textContent = `3D view unavailable: ${err.message}`;
        }
    }

    function onShow() {
        visible = true;
        if (!description && source === 'model') fromRobotModel({ reframe: true });
        ensureView().then(() => view?.fit(undefined, false));
        renderBanner();
    }

    function onHide() {
        visible = false;
        stopMotion();
    }

    function update() {
        if (!description && source === 'model' && getModel()) fromRobotModel({ reframe: true });
    }

    renderPanel();
    return { onShow, onHide, update };
}
