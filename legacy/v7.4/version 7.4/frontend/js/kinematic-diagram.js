// Kinematic diagram (SVG) of the current pose, projected on a view plane.
// Standard symbols:
//   revolute, axis toward the viewer   -> circle with a centre dot
//   revolute, axis in the drawing plane -> small rectangle along the axis (cylinder seen from the side)
//   prismatic                          -> open sleeve along the axis (square when seen end-on)
//   continuous                         -> revolute symbol with an endless-rotation arc arrow
//   fixed                              -> small filled square (welded bracket)
//   base                               -> hatched ground / wall / ceiling, links -> thick lines,
//   tool                               -> line from the flange to the TCP and the tool symbol
// D-H frames: x(i) red, z(i) blue; an axis pointing at the viewer is drawn as (.), away as (x).

import { forwardKinematics, column, baseOf, toolOf } from './kinematics.js';

export const VIEWS = {
    side: { label: 'Side (X-Z)', u: 0, v: 2, normal: [0, -1, 0] },
    front: { label: 'Front (Y-Z)', u: 1, v: 2, normal: [-1, 0, 0] },
    top: { label: 'Top (X-Y)', u: 0, v: 1, normal: [0, 0, 1] },
};

const W = 640;
const H = 400;
const PAD = 46;
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const fmt = n => Math.round(n * 10) / 10;

export function renderDiagram(model, q, { view = 'side', selected = null, showFrames = true, status = [] } = {}) {
    const spec = VIEWS[view] || VIEWS.side;
    const fk = forwardKinematics(model, q);
    const n = model.joints.length;
    const sign = view === 'front' ? -1 : 1;   // keep a right-handed picture when looking along -x
    const project = p => [sign * p[spec.u], p[spec.v]];

    // Fit every point of the chain into the drawing, same scale on both axes
    const origins = fk.frames.map(T => column(T, 3));
    const base0 = origins[0];
    const tcp = fk.tcpPosition;
    const pts = [[0, 0, 0], ...origins, ...fk.knees, tcp].map(project);
    let [minU, maxU, minV, maxV] = [Infinity, -Infinity, Infinity, -Infinity];
    for (const [u, v] of pts) {
        minU = Math.min(minU, u);
        maxU = Math.max(maxU, u);
        minV = Math.min(minV, v);
        maxV = Math.max(maxV, v);
    }
    const span = Math.max(maxU - minU, maxV - minV, 150);
    const scale = Math.min((W - 2 * PAD) / Math.max(maxU - minU, span * 0.35), (H - 2 * PAD) / Math.max(maxV - minV, span * 0.35));
    const cu = (minU + maxU) / 2;
    const cv = (minV + maxV) / 2;
    const toPx = p => {
        const [u, v] = project(p);
        return [W / 2 + (u - cu) * scale, H / 2 - (v - cv) * scale];
    };
    const dirPx = d => {
        const [u, v] = project(d);
        return [u, -v];
    };

    const out = [];
    out.push(`<defs>
        <pattern id="kd-hatch" width="8" height="8" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
            <line x1="0" y1="0" x2="0" y2="8" stroke="#64748b" stroke-width="2"/></pattern>
        <marker id="kd-ax" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse">
            <path d="M0,0 L10,5 L0,10 z" fill="context-stroke"/></marker>
        <filter id="kd-glow"><feGaussianBlur stdDeviation="3" result="b"/><feMerge><feMergeNode in="b"/><feMergeNode in="SourceGraphic"/></feMerge></filter>
    </defs>`);

    // Base / ground (floor), wall or ceiling, drawn behind the base frame
    const mount = baseOf(model).mount;
    const [bx, by] = toPx(base0);
    if (view === 'top' && mount !== 'wall') {
        out.push(`<rect x="${bx - 22}" y="${by - 22}" width="44" height="44" fill="url(#kd-hatch)" stroke="#64748b" stroke-width="1.5"/>`);
    } else {
        const [zu, zv] = dirPx(column(fk.frames[0], 2));
        const zl = Math.hypot(zu, zv) || 1;
        const angle = (Math.atan2(zv / zl, zu / zl) * 180) / Math.PI + 90;   // ground line across the base z axis
        out.push(`<g transform="translate(${fmt(bx)},${fmt(by)}) rotate(${fmt(angle)})"><rect x="-46" y="0" width="92" height="12" fill="url(#kd-hatch)"/><line x1="-46" y1="0" x2="46" y2="0" stroke="#94a3b8" stroke-width="2.5"/></g>`);
        if (mount !== 'floor') out.push(`<text x="${fmt(bx + 50)}" y="${fmt(by + 4)}" class="kd-frame">${mount}</text>`);
    }

    // Links: o(i-1) -> knee(i) -> o(i)
    const chain = [base0];
    for (let i = 0; i < n; i++) chain.push(fk.knees[i], origins[i + 1]);
    const path = chain.map(toPx).map(([x, y], k) => `${k ? 'L' : 'M'}${fmt(x)},${fmt(y)}`).join(' ');
    out.push(`<path d="${path}" fill="none" stroke="#94a3b8" stroke-width="5" stroke-linecap="round" stroke-linejoin="round"/>`);
    for (let i = 0; i < n; i++) {
        if (selected === i) {
            const seg = [origins[i], fk.knees[i], origins[i + 1]].map(toPx);
            out.push(`<path d="M${seg.map(p => p.map(fmt).join(',')).join(' L')}" fill="none" stroke="#f97316" stroke-width="7" stroke-linecap="round" opacity="0.55"/>`);
        }
    }

    // Frames
    if (showFrames) {
        for (let i = 0; i <= n; i++) {
            const T = fk.frames[i];
            const [ox, oy] = toPx(column(T, 3));
            for (const [c, color] of [[0, '#ef4444'], [2, '#3b82f6']]) {
                const axis = column(T, c);
                const [du, dv] = dirPx(axis);
                const inPlane = Math.hypot(du, dv);
                if (inPlane > 0.35) {
                    const L = 30 * inPlane;
                    out.push(`<line x1="${fmt(ox)}" y1="${fmt(oy)}" x2="${fmt(ox + (du / inPlane) * L)}" y2="${fmt(oy + (dv / inPlane) * L)}" stroke="${color}" stroke-width="2" marker-end="url(#kd-ax)"/>`);
                } else {
                    const toward = dot(axis, spec.normal) > 0;   // normal points at the viewer
                    const offset = c === 0 ? -12 : 12;
                    out.push(`<circle cx="${fmt(ox + offset)}" cy="${fmt(oy - 14)}" r="5" fill="none" stroke="${color}" stroke-width="1.6"/>`);
                    out.push(toward
                        ? `<circle cx="${fmt(ox + offset)}" cy="${fmt(oy - 14)}" r="1.6" fill="${color}"/>`
                        : `<path d="M${fmt(ox + offset - 3)},${fmt(oy - 17)} l6,6 m0,-6 l-6,6" stroke="${color}" stroke-width="1.4"/>`);
                }
            }
            out.push(`<text x="${fmt(ox + 8)}" y="${fmt(oy + 16)}" class="kd-frame">{${i}}</text>`);
        }
    }

    // Joints
    model.joints.forEach((joint, i) => {
        const T = fk.frames[i];
        const [x, y] = toPx(column(T, 3));
        const axis = column(T, 2);
        const [du, dv] = dirPx(axis);
        const inPlane = Math.hypot(du, dv);
        const angle = (Math.atan2(dv, du) * 180) / Math.PI;
        const isSel = selected === i;
        const stroke = isSel ? '#f97316' : status[i] === 'fault' ? '#ef4444' : status[i] === 'online' ? '#22c55e' : '#e2e8f0';
        const fill = isSel ? 'rgba(249,115,22,0.25)' : 'var(--kd-bg, #0b1018)';
        const attrs = `stroke="${stroke}" stroke-width="${isSel ? 3 : 2.2}" fill="${fill}" ${isSel ? 'filter="url(#kd-glow)"' : ''}`;
        let symbol;
        if (joint.type === 'F') {
            symbol = `<rect x="${fmt(x - 7)}" y="${fmt(y - 7)}" width="14" height="14" stroke="${stroke}" stroke-width="${isSel ? 3 : 2}" fill="${isSel ? '#f97316' : '#64748b'}" ${isSel ? 'filter="url(#kd-glow)"' : ''}/>`;
        } else if (joint.type === 'P') {
            symbol = inPlane > 0.35
                ? `<g transform="translate(${fmt(x)},${fmt(y)}) rotate(${fmt(angle)})"><rect x="-22" y="-10" width="44" height="20" rx="2" ${attrs}/><line x1="-30" y1="0" x2="30" y2="0" stroke="${stroke}" stroke-width="2"/></g>`
                : `<rect x="${fmt(x - 11)}" y="${fmt(y - 11)}" width="22" height="22" ${attrs}/>`;
        } else {
            symbol = inPlane > 0.7
                ? `<g transform="translate(${fmt(x)},${fmt(y)}) rotate(${fmt(angle)})"><rect x="-16" y="-9" width="32" height="18" rx="3" ${attrs}/><line x1="-22" y1="0" x2="22" y2="0" stroke="${stroke}" stroke-width="1.4" stroke-dasharray="3 2"/></g>`
                : `<circle cx="${fmt(x)}" cy="${fmt(y)}" r="11" ${attrs}/><circle cx="${fmt(x)}" cy="${fmt(y)}" r="2.6" fill="${stroke}"/>`;
        }
        if (joint.type === 'C') {
            // endless rotation: an open arc with an arrow head around the symbol
            symbol += `<path d="M${fmt(x + 15)},${fmt(y)} A15,15 0 1,1 ${fmt(x)},${fmt(y - 15)}" fill="none" stroke="${stroke}" stroke-width="1.6" marker-end="url(#kd-ax)"/>`;
        }
        out.push(`<g class="kd-joint" data-joint="${i}" style="cursor:pointer">${symbol}<circle cx="${fmt(x)}" cy="${fmt(y)}" r="20" fill="transparent"/></g>`);
        const suffix = joint.type === 'R' ? '' : ` (${joint.type})`;
        out.push(`<text x="${fmt(x - 14)}" y="${fmt(y - 18)}" class="kd-label ${isSel ? 'kd-sel' : ''}" data-joint="${i}">J${i + 1}${suffix}</text>`);
    });

    // Tool along z(n): a line from the flange to the TCP, then the tool symbol at the TCP
    const tool = toolOf(model);
    if (tool.length > 0) {
        const [fx, fy] = toPx(origins[n]);
        const [px, py] = toPx(tcp);
        out.push(`<line x1="${fmt(fx)}" y1="${fmt(fy)}" x2="${fmt(px)}" y2="${fmt(py)}" stroke="#22c55e" stroke-width="3" stroke-linecap="round" opacity="0.8"/>`);
    }
    const [tx, ty] = toPx(tool.length > 0 ? tcp : origins[n]);
    const [zu, zv] = dirPx(column(fk.tool, 2));
    const zl = Math.hypot(zu, zv);
    const toolAngle = zl > 0.3 ? (Math.atan2(zv, zu) * 180) / Math.PI : 0;
    out.push(zl > 0.3
        ? `<g transform="translate(${fmt(tx)},${fmt(ty)}) rotate(${fmt(toolAngle)})"><path d="M0,0 L10,0 M10,-10 L10,10 M10,-10 L24,-10 M10,10 L24,10" stroke="#22c55e" stroke-width="3" fill="none" stroke-linecap="round"/></g>`
        : `<circle cx="${fmt(tx)}" cy="${fmt(ty)}" r="8" fill="none" stroke="#22c55e" stroke-width="3"/><circle cx="${fmt(tx)}" cy="${fmt(ty)}" r="2.5" fill="#22c55e"/>`);

    const scaleBar = niceLength(120 / scale);
    out.push(`<g transform="translate(${W - PAD - scaleBar * scale},${H - 16})"><line x1="0" y1="0" x2="${fmt(scaleBar * scale)}" y2="0" stroke="#94a3b8" stroke-width="2"/><line x1="0" y1="-4" x2="0" y2="4" stroke="#94a3b8"/><line x1="${fmt(scaleBar * scale)}" y1="-4" x2="${fmt(scaleBar * scale)}" y2="4" stroke="#94a3b8"/><text x="${fmt((scaleBar * scale) / 2)}" y="-7" text-anchor="middle" class="kd-frame">${scaleBar} mm</text></g>`);
    out.push(`<text x="12" y="20" class="kd-frame">${spec.label} · ${n} joints</text>`);

    return `<svg viewBox="0 0 ${W} ${H}" xmlns="http://www.w3.org/2000/svg" class="kd-svg">${out.join('')}</svg>`;
}

function niceLength(target) {
    const pow = 10 ** Math.floor(Math.log10(target));
    for (const m of [1, 2, 5, 10]) {
        if (m * pow >= target) return m * pow;
    }
    return 10 * pow;
}
