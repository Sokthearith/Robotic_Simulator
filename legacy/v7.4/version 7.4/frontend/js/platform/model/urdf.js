// URDF parser and exporter.
//
//   const { description, warnings } = parseURDF(xmlText);
//   const xml = exportURDF(description);
//
// Supported: links with visual / collision (box, cylinder, sphere, mesh) and materials, joints
// revolute / continuous / prismatic / fixed with origin, axis, limit and mimic. Other joint types
// (floating, planar) load as fixed with a warning. Xacro must be expanded first
// (ros2 run xacro xacro robot.urdf.xacro > robot.urdf).
// A small XML reader is included so the parser also runs outside the browser (Node tests).

import { origin } from './description.js';

// ------------------------------------------------------------------ minimal XML reader
// Returns {name, attrs, children, text}. Handles comments, <?...?>, <!DOCTYPE>, CDATA and entities.
export function parseXml(text) {
    const root = { name: '#document', attrs: {}, children: [], text: '' };
    const stack = [root];
    let i = 0;
    const decode = s => s
        .replace(/&lt;/g, '<').replace(/&gt;/g, '>').replace(/&quot;/g, '"').replace(/&apos;/g, "'")
        .replace(/&#(\d+);/g, (_, n) => String.fromCharCode(Number(n))).replace(/&amp;/g, '&');
    while (i < text.length) {
        const lt = text.indexOf('<', i);
        if (lt < 0) {
            stack[stack.length - 1].text += decode(text.slice(i));
            break;
        }
        if (lt > i) stack[stack.length - 1].text += decode(text.slice(i, lt));
        if (text.startsWith('<!--', lt)) {
            const end = text.indexOf('-->', lt + 4);
            if (end < 0) throw new Error('XML: unterminated comment');
            i = end + 3;
            continue;
        }
        if (text.startsWith('<![CDATA[', lt)) {
            const end = text.indexOf(']]>', lt);
            if (end < 0) throw new Error('XML: unterminated CDATA');
            stack[stack.length - 1].text += text.slice(lt + 9, end);
            i = end + 3;
            continue;
        }
        if (text.startsWith('<?', lt) || text.startsWith('<!', lt)) {
            const end = text.indexOf('>', lt);
            i = end < 0 ? text.length : end + 1;
            continue;
        }
        const gt = findTagEnd(text, lt);
        if (gt < 0) throw new Error('XML: unterminated tag');
        const body = text.slice(lt + 1, gt);
        if (body.startsWith('/')) {
            const name = body.slice(1).trim();
            const open = stack.pop();
            if (!open || open.name !== name) throw new Error(`XML: </${name}> does not match <${open?.name}>`);
            i = gt + 1;
            continue;
        }
        const selfClosing = body.endsWith('/');
        const content = selfClosing ? body.slice(0, -1) : body;
        const nameMatch = /^([^\s/>]+)/.exec(content);
        if (!nameMatch) throw new Error('XML: tag without a name');
        const node = { name: nameMatch[1], attrs: {}, children: [], text: '' };
        const attrRe = /([^\s=]+)\s*=\s*("([^"]*)"|'([^']*)')/g;
        let m;
        while ((m = attrRe.exec(content.slice(nameMatch[1].length)))) {
            node.attrs[m[1]] = decode(m[3] ?? m[4] ?? '');
        }
        stack[stack.length - 1].children.push(node);
        if (!selfClosing) stack.push(node);
        i = gt + 1;
    }
    if (stack.length !== 1) throw new Error(`XML: <${stack[stack.length - 1].name}> is not closed`);
    return root;
}

function findTagEnd(text, start) {
    let quote = null;
    for (let k = start + 1; k < text.length; k++) {
        const ch = text[k];
        if (quote) {
            if (ch === quote) quote = null;
        } else if (ch === '"' || ch === "'") {
            quote = ch;
        } else if (ch === '>') {
            return k;
        }
    }
    return -1;
}

const kids = (node, name) => node.children.filter(c => c.name === name);
const kid = (node, name) => node.children.find(c => c.name === name) || null;

function numbers(value, count, fallback) {
    if (value === undefined || value === null || value === '') return fallback.slice();
    const parts = String(value).trim().split(/\s+/).map(Number);
    if (parts.length !== count || parts.some(v => !Number.isFinite(v))) throw new Error(`expected ${count} numbers, got "${value}"`);
    return parts;
}

function number(value, fallback = null) {
    if (value === undefined || value === null || value === '') return fallback;
    const v = Number(value);
    if (!Number.isFinite(v)) throw new Error(`"${value}" is not a number`);
    return v;
}

function readOrigin(node) {
    const o = node ? kid(node, 'origin') : null;
    return origin(numbers(o?.attrs.xyz, 3, [0, 0, 0]), numbers(o?.attrs.rpy, 3, [0, 0, 0]));
}

function readGeometry(node, where, warnings) {
    const g = kid(node, 'geometry');
    if (!g) {
        warnings.push(`${where}: no <geometry>`);
        return null;
    }
    const shape = g.children[0];
    if (!shape) return null;
    switch (shape.name) {
        case 'box':
            return { type: 'box', size: numbers(shape.attrs.size, 3, [0.1, 0.1, 0.1]) };
        case 'cylinder':
            return { type: 'cylinder', radius: number(shape.attrs.radius, 0.05), length: number(shape.attrs.length, 0.1) };
        case 'sphere':
            return { type: 'sphere', radius: number(shape.attrs.radius, 0.05) };
        case 'mesh':
            return { type: 'mesh', filename: shape.attrs.filename || '', scale: numbers(shape.attrs.scale, 3, [1, 1, 1]) };
        default:
            warnings.push(`${where}: geometry <${shape.name}> is not supported`);
            return null;
    }
}

function readMaterial(node, materials) {
    const m = kid(node, 'material');
    if (!m) return null;
    const color = kid(m, 'color');
    const rgba = color ? numbers(color.attrs.rgba, 4, [0.8, 0.8, 0.8, 1]) : null;
    if (m.attrs.name && rgba && !materials[m.attrs.name]) materials[m.attrs.name] = rgba;
    return { name: m.attrs.name || null, color: rgba || (m.attrs.name ? materials[m.attrs.name] || null : null) };
}

export function parseURDF(text) {
    const warnings = [];
    let doc;
    try {
        doc = parseXml(text);
    } catch (err) {
        throw new Error(`Not valid XML: ${err.message}`);
    }
    const robot = kid(doc, 'robot');
    if (!robot) throw new Error('No <robot> element: is this a URDF file?');
    const usesXacro = node => node.name.startsWith('xacro:') || node.children.some(usesXacro);
    if (usesXacro(robot)) {
        throw new Error('This is a xacro file: expand it first (ros2 run xacro xacro file.urdf.xacro > file.urdf).');
    }
    const materials = {};
    for (const m of kids(robot, 'material')) {
        const color = kid(m, 'color');
        if (m.attrs.name && color) materials[m.attrs.name] = numbers(color.attrs.rgba, 4, [0.8, 0.8, 0.8, 1]);
    }
    const links = kids(robot, 'link').map(l => {
        const name = l.attrs.name;
        if (!name) throw new Error('<link> without a name');
        const visuals = kids(l, 'visual').map((v, k) => ({
            name: v.attrs.name || null,
            origin: readOrigin(v),
            geometry: readGeometry(v, `link ${name} visual ${k + 1}`, warnings),
            material: readMaterial(v, materials),
        })).filter(v => v.geometry);
        const collisions = kids(l, 'collision').map((c, k) => ({
            origin: readOrigin(c),
            geometry: readGeometry(c, `link ${name} collision ${k + 1}`, warnings),
        })).filter(c => c.geometry);
        const inertial = kid(l, 'inertial');
        const mass = inertial ? number(kid(inertial, 'mass')?.attrs.value, null) : null;
        return { name, visuals, collisions, mass };
    });
    const joints = kids(robot, 'joint').map(j => {
        const name = j.attrs.name;
        if (!name) throw new Error('<joint> without a name');
        let type = j.attrs.type || 'fixed';
        if (!['revolute', 'continuous', 'prismatic', 'fixed'].includes(type)) {
            warnings.push(`joint ${name}: type "${type}" is loaded as fixed`);
            type = 'fixed';
        }
        const limitNode = kid(j, 'limit');
        const limit = limitNode ? {
            lower: number(limitNode.attrs.lower, 0),
            upper: number(limitNode.attrs.upper, 0),
            velocity: number(limitNode.attrs.velocity, 0),
            effort: number(limitNode.attrs.effort, 0),
        } : null;
        if ((type === 'revolute' || type === 'prismatic') && !limit) warnings.push(`joint ${name}: ${type} joint without <limit>`);
        const mimicNode = kid(j, 'mimic');
        return {
            name,
            type,
            parent: kid(j, 'parent')?.attrs.link,
            child: kid(j, 'child')?.attrs.link,
            origin: readOrigin(j),
            axis: numbers(kid(j, 'axis')?.attrs.xyz, 3, [1, 0, 0]),
            limit,
            mimic: mimicNode ? { joint: mimicNode.attrs.joint, multiplier: number(mimicNode.attrs.multiplier, 1), offset: number(mimicNode.attrs.offset, 0) } : null,
        };
    });
    for (const j of joints) {
        if (!j.parent || !j.child) throw new Error(`joint ${j.name}: <parent link> and <child link> are required`);
    }
    return {
        description: { name: robot.attrs.name || 'robot', source: 'urdf', links, joints, materials, root: null, tip: null, dh: null },
        warnings,
    };
}

// ------------------------------------------------------------------ export
const f = v => {
    const s = Number(v).toFixed(6).replace(/0+$/, '').replace(/\.$/, '');
    return s === '-0' ? '0' : s;
};
const vec = a => a.map(f).join(' ');
const esc = s => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/"/g, '&quot;');

function geometryXml(g) {
    switch (g.type) {
        case 'box':
            return `<box size="${vec(g.size)}"/>`;
        case 'cylinder':
            return `<cylinder radius="${f(g.radius)}" length="${f(g.length)}"/>`;
        case 'sphere':
            return `<sphere radius="${f(g.radius)}"/>`;
        default:
            return `<mesh filename="${esc(g.filename)}"${g.scale && g.scale.some(v => v !== 1) ? ` scale="${vec(g.scale)}"` : ''}/>`;
    }
}

const originXml = o => `<origin xyz="${vec(o?.xyz || [0, 0, 0])}" rpy="${vec(o?.rpy || [0, 0, 0])}"/>`;

export function exportURDF(description) {
    const lines = ['<?xml version="1.0"?>', `<!-- Exported by DC_LAB Robotic Studio (Simulation 2.0) -->`, `<robot name="${esc(description.name || 'robot')}">`];
    for (const [name, rgba] of Object.entries(description.materials || {})) {
        lines.push(`  <material name="${esc(name)}"><color rgba="${vec(rgba)}"/></material>`);
    }
    for (const link of description.links) {
        lines.push(`  <link name="${esc(link.name)}">`);
        for (const [k, v] of (link.visuals || []).entries()) {
            const material = v.material?.name && description.materials?.[v.material.name]
                ? `<material name="${esc(v.material.name)}"/>`
                : v.material?.color ? `<material name="${esc(`${link.name}_mat_${k + 1}`)}"><color rgba="${vec(v.material.color)}"/></material>` : '';
            lines.push(`    <visual>${originXml(v.origin)}<geometry>${geometryXml(v.geometry)}</geometry>${material}</visual>`);
        }
        for (const c of link.collisions || []) {
            lines.push(`    <collision>${originXml(c.origin)}<geometry>${geometryXml(c.geometry)}</geometry></collision>`);
        }
        lines.push('  </link>');
    }
    for (const j of description.joints) {
        lines.push(`  <joint name="${esc(j.name)}" type="${j.type}">`);
        lines.push(`    <parent link="${esc(j.parent)}"/>`);
        lines.push(`    <child link="${esc(j.child)}"/>`);
        lines.push(`    ${originXml(j.origin)}`);
        if (j.type !== 'fixed') lines.push(`    <axis xyz="${vec(j.axis)}"/>`);
        if (j.limit && j.type !== 'fixed') {
            lines.push(`    <limit lower="${f(j.limit.lower)}" upper="${f(j.limit.upper)}" velocity="${f(j.limit.velocity || 1)}" effort="${f(j.limit.effort || 0)}"/>`);
        }
        if (j.mimic) lines.push(`    <mimic joint="${esc(j.mimic.joint)}" multiplier="${f(j.mimic.multiplier)}" offset="${f(j.mimic.offset)}"/>`);
        lines.push('  </joint>');
    }
    lines.push('</robot>', '');
    return lines.join('\n');
}
