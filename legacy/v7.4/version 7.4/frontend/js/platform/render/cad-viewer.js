// Adapter: the Robot model panel's viewer interface on top of the CAD rendering engine.
// The panel keeps talking in its own terms (D-H model, joint values in rad / mm, joint index);
// this converts to the platform's RobotDescription and pose.
//
//   const viewer = await createViewer(container, { onPick: index => ... });
//   viewer.setModel(dhModel, { reframe }); viewer.setPose(q); viewer.setSelected(index); ...

import { createRenderer } from './renderer.js';
import { descriptionFromDH, poseFromDH, jointNameFor } from '../model/description.js';
import { forwardKinematics, toolOf, baseOf } from '../../kinematics.js';

const REBUILD_DELAY_MS = 90;

const TOOL_LINKS = ['tool0', 'tcp', 'ee_finger_1', 'ee_finger_2', 'ee_finger_3'];

export async function createViewer(container, { onPick, onPickPart } = {}) {
    let model = null;
    let geometryKey = '';
    let topologyKey = '';
    let timer = null;
    let lastQ = [];
    let framedReach = 0;
    const reachOf = m => Math.max(...forwardKinematics(m, m.joints.map(() => 0)).frames.map(T => Math.hypot(T[0][3], T[1][3], T[2][3])));
    const indexOf = name => (name && model ? model.joints.findIndex((_, i) => jointNameFor(model, i) === name) : -1);
    const view = await createRenderer(container, {
        onPick: (name, link) => {
            if (onPickPart && (link === 'base_link' || link === 'world')) {
                onPickPart('base');
                return;
            }
            if (onPickPart && TOOL_LINKS.includes(link)) {
                onPickPart('tool');
                return;
            }
            // link_k is moved by joint k (fixed joints included, so a bracket can be picked too)
            const own = /^link_(\d+)$/.exec(link || '');
            const index = own && onPickPart ? Number(own[1]) - 1 : indexOf(name);
            if (index >= 0) onPick?.(index);
        },
    });

    async function rebuild(reframe) {
        // a length edit that changes the robot's size by more than 25 % frames it again
        const reach = reachOf(model);
        if (!framedReach || reach > framedReach * 1.25 || reach < framedReach / 1.25) reframe = true;
        if (reframe) framedReach = reach;
        await view.setRobot(descriptionFromDH(model), { reframe });
        if (lastQ.length) view.setPose(poseFromDH(model, lastQ));
    }

    return {
        renderer: view,
        setModel(next, { reframe = false } = {}) {
            model = next;
            const tool = toolOf(next);
            const base = baseOf(next);
            const topology = next.joints.map(j => j.type).join('') + `|${tool.type}|${base.mount}`;
            const key = JSON.stringify({
                joints: next.joints.map(j => [j.type, j.theta, j.d, j.a, j.alpha, j.min, j.max, j.style || null]),
                tool: [tool.type, tool.length],
                base,
                style: next.style || null,
                kind: next.kind,
            });
            if (key === geometryKey && !reframe) {
                // e.g. only the gripper opening changed: a pose update is enough
                if (view.description && lastQ.length) view.setPose(poseFromDH(model, lastQ));
                return;
            }
            const topologyChanged = topology !== topologyKey;
            geometryKey = key;
            topologyKey = topology;
            clearTimeout(timer);
            // typing a length rebuilds the parts once the value settles
            timer = setTimeout(() => rebuild(reframe || topologyChanged), reframe || topologyChanged ? 0 : REBUILD_DELAY_MS);
        },
        setPose(q) {
            lastQ = q.slice();
            if (model && view.description) view.setPose(poseFromDH(model, q));
        },
        setHighlight(part) {
            // part: 'base' | 'tool' | null (joints use setSelected)
            const links = part === 'base' ? ['world', 'base_link'] : part === 'tool' ? TOOL_LINKS : [];
            view.setHighlightLinks(links);
        },
        setAutoRotate(on) {
            view.setAutoRotate(on);
        },
        // {kind: 'joint', index} | {kind: 'base' | 'tool'} | null for a screen point
        pickAt(clientX, clientY) {
            const hit = view.pickAt(clientX, clientY);
            if (!hit || !model) return null;
            if (hit.link === 'base_link' || hit.link === 'world') return { kind: 'base' };
            if (TOOL_LINKS.includes(hit.link)) return { kind: 'tool', index: model.joints.length - 1 };
            const own = /^link_(\d+)$/.exec(hit.link);
            return own ? { kind: 'joint', index: Number(own[1]) - 1 } : null;
        },
        setView(name) {
            view.setView(name);
        },
        setCameraControls(enabled) {
            view.setCameraControls(enabled);
        },
        setSelected(index) {
            view.setSelected(model && index !== null && index !== undefined && index >= 0 ? jointNameFor(model, index) : null);
        },
        setShowFrames(show) {
            view.setFlag('frames', show);
        },
        setStatus(list) {
            if (!model) return;
            const map = {};
            (list || []).forEach((status, i) => {
                if (status) map[jointNameFor(model, i)] = status;
            });
            view.setStatus(map);
        },
        markAdded(index) {
            if (model) view.markAdded(jointNameFor(model, index));
        },
        frameRobot() {
            view.fit('iso', true);
        },
        dispose() {
            clearTimeout(timer);
            view.dispose();
        },
    };
}
