// Wiring diagram of one hardware joint (v7.4), generated from the catalog and the pin mapping.
//
//   const model = wiringModel(draft, jointIndex, board);   // nodes, ports, wires (pure data, testable)
//   container.innerHTML = renderWiring(model);             // SVG
//
// Wire kinds keep logic, power and motor connections visually apart:
//   signal / pwm   MCU GPIO -> driver input (blue)          can       CAN TX/RX, CANH/CANL (green)
//   feedback       encoder / hall -> MCU or driver (purple) logic     3.3 V / 5 V logic supply (amber)
//   motor          motor supply -> driver (red, thick)      phase     driver outputs -> motor (orange, thick)
//   ground         GND (grey)                               missing   a required pin is not mapped (red dashed)

import { ARCHITECTURES, MOTOR_TYPES, driverModel, ensureArch, rangeText } from './hw-arch.js';

const PORT_GAP = 20;
const HEAD = 40;

const pinText = pin => (pin === null || pin === undefined || pin === '' ? 'GPIO ?' : `GPIO ${pin}`);

function node(id, kind, title, sub, x, y, w) {
    return { id, kind, title, sub, x, y, w, ports: [], notes: [] };
}

function port(n, id, label, side) {
    n.ports.push({ id, label, side });
    return `${n.id}.${id}`;
}

// ------------------------------------------------------------------ model
export function wiringModel(draft, index, board) {
    const joint = ensureArch(draft.joints[index]);
    const model = driverModel(joint.driverModel);
    const nodes = [];
    const wires = [];
    const notes = [];
    const add = n => {
        nodes.push(n);
        return n;
    };
    const wire = (from, to, kind, label = '') => wires.push({ from, to, kind, label });
    const boardName = board?.label?.split(' (')[0] || 'MCU';
    const mcu = add(node('mcu', 'mcu', boardName, `${joint.name} · 3.3 V logic`, 20, 70, 190));

    // joint encoder (on the joint output) -> MCU, drawn under the MCU
    const jointEncoder = ['quadrature', 'as5047', 'as5600'].includes(joint.encoder);
    const encoderBox = (id, title, type, pins, x, y, target) => {
        const n = add(node(id, 'encoder', title, encoderSub(type), x, y, 170));
        const signals = encoderSignals(type, pins, draft);
        signals.forEach((s, k) => {
            const from = port(n, `s${k}`, s.label, 'left');
            const to = port(target, `${id}${k}`, `${s.mcu}`, 'bottom');
            wire(to, from, s.missing ? 'missing' : s.kind);
        });
        const v = port(n, 'vcc', '3V3', 'left');
        const g = port(n, 'gnd', 'GND', 'left');
        wire(port(target, `${id}v`, '3V3', 'bottom'), v, 'logic');
        wire(port(target, `${id}g`, 'GND', 'bottom'), g, 'ground');
        return n;
    };

    if (joint.arch === 'none' || !model) {
        if (jointEncoder) encoderBox('jenc', 'Joint encoder', joint.encoder, { a: joint.a, b: joint.b, cs: joint.cs }, 260, 0, mcu);
        notes.push(joint.arch === 'none' ? 'Encoder-only joint: no motor, no driver.' : 'Choose a driver to draw the wiring.');
        return layout({ nodes, wires, notes, arch: joint.arch, joint, model });
    }

    const supplyLabel = joint.supplyV ? `${joint.supplyV} V` : rangeText(model.motorSupply);
    const motorLabel = MOTOR_TYPES[joint.motorType]?.label || 'Motor';

    if (joint.arch === 'can') {
        const mcp = draft.can?.xcvr === 'MCP2515';
        const xcvr = add(node('xcvr', 'xcvr', mcp ? 'MCP2515 module' : draft.can?.xcvr || 'CAN transceiver', mcp ? 'SPI CAN controller' : 'CAN transceiver', 260, 70, 160));
        if (mcp) {
            [['sck', 'SCK', draft.spi?.sck], ['miso', 'SO (MISO)', draft.spi?.miso], ['mosi', 'SI (MOSI)', draft.spi?.mosi], ['cs', 'CS', draft.can?.cs]].forEach(([id, label, pin]) => {
                wire(port(mcu, `can_${id}`, `${pinText(pin)} · ${label}`, 'right'), port(xcvr, id, label, 'left'), pin === null || pin === undefined ? 'missing' : 'can');
            });
        } else {
            wire(port(mcu, 'can_tx', `${pinText(draft.can?.tx)} · CAN TX`, 'right'), port(xcvr, 'txd', 'TXD (CTX)', 'left'), draft.can?.tx == null ? 'missing' : 'can');
            wire(port(mcu, 'can_rx', `${pinText(draft.can?.rx)} · CAN RX`, 'right'), port(xcvr, 'rxd', 'RXD (CRX)', 'left'), draft.can?.rx == null ? 'missing' : 'can');
        }
        wire(port(mcu, 'v33', '3V3', 'right'), port(xcvr, 'vcc', 'VCC', 'left'), 'logic');
        wire(port(mcu, 'gnd', 'GND', 'right'), port(xcvr, 'gnd', 'GND', 'left'), 'ground');
        const bus = add(node('bus', 'bus', 'CAN bus', '120 Ω at both ends', 470, 70, 130));
        wire(port(xcvr, 'canh', 'CANH', 'right'), port(bus, 'h1', 'CANH', 'left'), 'can');
        wire(port(xcvr, 'canl', 'CANL', 'right'), port(bus, 'l1', 'CANL', 'left'), 'can');
        const drv = add(node('drv', 'driver', model.label.replace(' (CAN)', ''), `CAN ID ${joint.node ?? '?'}`, 650, 70, 190));
        wire(port(bus, 'h2', 'CANH', 'right'), port(drv, 'canh', 'CANH', 'left'), 'can');
        wire(port(bus, 'l2', 'CANL', 'right'), port(drv, 'canl', 'CANL', 'left'), 'can');
        wire(port(bus, 'g2', 'GND', 'right'), port(drv, 'cgnd', 'GND', 'left'), 'ground');
        const motor = add(node('motor', 'motor', `${motorLabel} motor`, '3 phases', 900, 70, 130));
        model.outputs.forEach((o, k) => wire(port(drv, `o${k}`, o, 'right'), port(motor, `i${k}`, o, 'left'), 'phase'));
        const psu = add(node('psu', 'psu', 'Motor supply', supplyLabel, 650, -110, 190));
        wire(port(psu, 'vp', '+V', 'bottom'), port(drv, 'vin', 'DC+', 'top'), 'motor', supplyLabel);
        wire(port(psu, 'gnd', 'GND', 'bottom'), port(drv, 'vgnd', 'DC-', 'top'), 'ground');
        const fb = model.motorFeedback?.[joint.motorFeedback] || model.motorFeedback?.abz;
        if (fb) {
            const enc = add(node('menc', 'encoder', joint.motorFeedback === 'hall' ? 'Hall sensors' : 'Motor encoder', fb.label.split(' →')[0], 650, 0, 190));
            fb.pins.forEach((label, k) => wire(port(drv, `f${k}`, label, 'bottom'), port(enc, `p${k}`, label, 'top'), /V$|3V3|GND/.test(label) ? (label === 'GND' ? 'ground' : 'logic') : 'feedback'));
            enc.notes.push('on the motor shaft, wired to the ODrive');
        }
        if (jointEncoder) encoderBox('jenc', 'Joint encoder', joint.encoder, { a: joint.a, b: joint.b, cs: joint.cs }, 260, 0, mcu);
        notes.push('MCU, transceiver and ODrive share GND. Keep CANH / CANL as a twisted pair.');
    } else if (joint.arch === 'mcu_driver') {
        const drv = add(node('drv', 'driver', model.label, model.vendor, 380, 70, 210));
        model.signals.filter(s => !s.feedback).forEach(s => {
            const pin = joint[s.field];
            const missing = (pin === null || pin === undefined) && s.required;
            if ((pin === null || pin === undefined) && !s.required) return;   // optional and not used
            wire(port(mcu, `sig_${s.id}`, `${pinText(pin)} · ${s.label.split(' (')[0]}`, 'right'), port(drv, s.id, s.driverPin, 'left'), missing ? 'missing' : s.kind === 'pwm' ? 'pwm' : 'signal');
        });
        if (model.logic?.fromMcu) {
            wire(port(mcu, 'v33', '3V3', 'right'), port(drv, 'vdd', model.logic.pin, 'left'), 'logic');
        }
        wire(port(mcu, 'gnd', 'GND', 'right'), port(drv, 'lgnd', 'GND', 'left'), 'ground');
        const psu = add(node('psu', 'psu', 'Motor supply', supplyLabel, 380, -120, 210));
        wire(port(psu, 'vp', '+V', 'bottom'), port(drv, 'vm', model.motorSupply?.pin || 'V motor', 'top'), 'motor', supplyLabel);
        wire(port(psu, 'gnd', 'GND', 'bottom'), port(drv, 'pgnd', 'GND', 'top'), 'ground');
        if (model.logic && !model.logic.fromMcu && model.logic.pin) {
            wire(port(psu, 'v5', '+5 V logic', 'bottom'), port(drv, 'vlogic', model.logic.pin, 'top'), 'logic', '5 V');
        }
        const motor = add(node('motor', 'motor', `${motorLabel} motor`, joint.motorType === 'stepper' ? '2 coils' : joint.motorType === 'bldc' ? '3 phases' : '2 terminals', 720, 70, 150));
        model.outputs.forEach((o, k) => wire(port(drv, `o${k}`, o, 'right'), port(motor, `i${k}`, o, 'left'), 'phase'));
        (model.tieOffs || []).forEach(t => drv.notes.push(`${t.pin} → ${t.to}`));
        // feedback read by the MCU: motor encoder (closes the PID) and hall sensors
        if (joint.mencType && joint.mencType !== 'none') {
            const enc = encoderBox('menc', 'Motor encoder', joint.mencType, { a: joint.mencA, b: joint.mencB, cs: joint.mencCs }, 480, 0, mcu);
            enc.notes.push('on the motor shaft (closes the PID)');
        }
        const halls = model.signals.filter(s => s.feedback && joint[s.field] !== null && joint[s.field] !== undefined);
        if (halls.length) {
            const hall = add(node('hall', 'encoder', 'Hall sensors', 'in the motor', 700, 0, 150));
            halls.forEach(s => wire(port(mcu, `h_${s.id}`, `${pinText(joint[s.field])} · ${s.label}`, 'bottom'), port(hall, s.id, s.label, 'left'), 'feedback'));
        }
        if (jointEncoder) encoderBox('jenc', 'Joint encoder', joint.encoder, { a: joint.a, b: joint.b, cs: joint.cs }, 260, 0, mcu);
        notes.push('Motor power goes only to the driver. The MCU and the driver share GND.');
        if (model.logic?.inputHighMin && model.logic.inputHighMin > 3.0) {
            notes.push(joint.levelShifter ? 'Logic signals go through a 3.3 → 5 V level shifter.' : `⚠ Needs ≥ ${model.logic.inputHighMin} V logic: add a 3.3 → 5 V level shifter on the signal lines.`);
        }
    } else if (joint.arch === 'direct') {
        const servo = add(node('servo', 'motor', model.label, 'driver built in', 420, 70, 200));
        const pin = joint.servoPin;
        wire(port(mcu, 'sig', `${pinText(pin)} · servo signal`, 'right'), port(servo, 'sig', model.signals[0].driverPin, 'left'), pin === null || pin === undefined ? 'missing' : 'pwm');
        wire(port(mcu, 'gnd', 'GND', 'right'), port(servo, 'gnd', 'GND (common)', 'left'), 'ground');
        const psu = add(node('psu', 'psu', 'Servo supply', supplyLabel, 420, -120, 200));
        wire(port(psu, 'vp', '+V', 'bottom'), port(servo, 'vp', model.motorSupply?.pin || 'V+', 'top'), 'motor', supplyLabel);
        wire(port(psu, 'gnd', 'GND', 'bottom'), port(servo, 'pgnd', 'GND', 'top'), 'ground');
        servo.notes.push(`${joint.servoMinUs ?? '?'}-${joint.servoMaxUs ?? '?'} µs = ${joint.servoRangeDeg ?? '?'}° travel`);
        if (jointEncoder) encoderBox('jenc', 'Joint encoder', joint.encoder, { a: joint.a, b: joint.b, cs: joint.cs }, 260, 0, mcu);
        notes.push('Never power the servo from the MCU pins: use a separate supply and connect the grounds.');
    }
    (model.notes || []).forEach(n => notes.push(n));
    return layout({ nodes, wires, notes, arch: joint.arch, joint, model });
}

function encoderSub(type) {
    return { quadrature: 'A/B quadrature', as5047: 'AS5047 (SPI)', as5600: 'AS5600 (I2C)' }[type] || type;
}

function encoderSignals(type, pins, draft) {
    if (type === 'quadrature') {
        return [
            { label: 'A', mcu: `${pinText(pins.a)} · A`, kind: 'feedback', missing: pins.a === null || pins.a === undefined },
            { label: 'B', mcu: `${pinText(pins.b)} · B`, kind: 'feedback', missing: pins.b === null || pins.b === undefined },
        ];
    }
    if (type === 'as5047') {
        return [
            { label: 'CSn', mcu: `${pinText(pins.cs)} · CS`, kind: 'feedback', missing: pins.cs === null || pins.cs === undefined },
            { label: 'CLK', mcu: `${pinText(draft.spi?.sck)} · SCK`, kind: 'feedback' },
            { label: 'MISO', mcu: `${pinText(draft.spi?.miso)} · MISO`, kind: 'feedback' },
            { label: 'MOSI', mcu: `${pinText(draft.spi?.mosi)} · MOSI`, kind: 'feedback' },
        ];
    }
    if (type === 'as5600') {
        return [
            { label: 'SDA', mcu: `${pinText(draft.i2c?.sda)} · SDA`, kind: 'feedback' },
            { label: 'SCL', mcu: `${pinText(draft.i2c?.scl)} · SCL`, kind: 'feedback' },
        ];
    }
    return [];
}

// Node sizes and port coordinates
function layout(result) {
    const byId = new Map(result.nodes.map(n => [n.id, n]));
    for (const n of result.nodes) {
        const left = n.ports.filter(p => p.side === 'left');
        const right = n.ports.filter(p => p.side === 'right');
        const rows = Math.max(left.length, right.length, 1);
        n.h = HEAD + rows * PORT_GAP + 8 + n.notes.length * 14;
        left.forEach((p, k) => Object.assign(p, { x: n.x, y: n.y + HEAD + k * PORT_GAP + 8 }));
        right.forEach((p, k) => Object.assign(p, { x: n.x + n.w, y: n.y + HEAD + k * PORT_GAP + 8 }));
        for (const side of ['top', 'bottom']) {
            const list = n.ports.filter(p => p.side === side);
            const gap = n.w / (list.length + 1);
            list.forEach((p, k) => Object.assign(p, { x: n.x + gap * (k + 1), y: side === 'top' ? n.y : null }));
        }
    }
    // bottom ports need the final height; boxes below a node are pushed down so nothing overlaps
    for (const n of result.nodes) {
        n.ports.filter(p => p.side === 'bottom').forEach(p => {
            p.y = n.y + n.h;
        });
    }
    // encoders / sensors sit in one row under everything else, so no wire crosses a box
    const others = result.nodes.filter(n => n.kind !== 'encoder');
    const floor = Math.max(...others.map(n => n.y + n.h)) + 90;
    for (const n of result.nodes.filter(x => x.kind === 'encoder')) {
        const dy = floor - n.y;
        n.y += dy;
        n.ports.forEach(p => {
            p.y += dy;
        });
    }
    const find = ref => {
        const [id, pid] = ref.split('.');
        return byId.get(id)?.ports.find(p => p.id === pid);
    };
    result.wires = result.wires.map(w => ({ ...w, a: find(w.from), b: find(w.to) })).filter(w => w.a && w.b);
    const xs = result.nodes.flatMap(n => [n.x, n.x + n.w]);
    const ys = result.nodes.flatMap(n => [n.y, n.y + n.h]);
    result.bounds = { x0: Math.min(...xs) - 20, y0: Math.min(...ys) - 30, x1: Math.max(...xs) + 20, y1: Math.max(...ys) + 30 };
    return result;
}

// ------------------------------------------------------------------ SVG
const COLORS = {
    signal: '#3b82f6', pwm: '#2563eb', can: '#22c55e', feedback: '#a855f7', logic: '#f59e0b',
    motor: '#ef4444', ground: '#64748b', phase: '#f97316', missing: '#ef4444',
};
const WIDTH = { motor: 3.2, phase: 3.2, ground: 1.6 };
const NODE_FILL = { mcu: '#1e3a5f', driver: '#3b2f1e', motor: '#3a2430', psu: '#3a1e1e', bus: '#1e3a2a', xcvr: '#1e3a2a', encoder: '#2f2547' };

const esc = s => String(s ?? '').replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
const f = v => Math.round(v * 10) / 10;

function path(a, b, lane) {
    const off = lane * 6;
    if (a.side === 'right' && b.side === 'left') {
        const mid = (a.x + b.x) / 2 + off;
        return `M${f(a.x)},${f(a.y)} H${f(mid)} V${f(b.y)} H${f(b.x)}`;
    }
    if ((a.side === 'bottom' && b.side === 'top') || (a.side === 'top' && b.side === 'bottom')) {
        const mid = (a.y + b.y) / 2 + off;
        return `M${f(a.x)},${f(a.y)} V${f(mid)} H${f(b.x)} V${f(b.y)}`;
    }
    if (a.side === 'bottom' && b.side === 'left') {
        return `M${f(a.x)},${f(a.y)} V${f(b.y)} H${f(b.x)}`;
    }
    return `M${f(a.x)},${f(a.y)} L${f(b.x)},${f(b.y)}`;
}

export function renderWiring(model, { dark = true } = {}) {
    const { x0, y0, x1, y1 } = model.bounds;
    const text = dark ? '#e2e8f0' : '#0f172a';
    const muted = dark ? '#94a3b8' : '#475569';
    const out = [];
    // wires first (under the boxes)
    model.wires.forEach((w, k) => {
        const color = COLORS[w.kind] || COLORS.signal;
        const dash = w.kind === 'missing' ? 'stroke-dasharray="6 4"' : w.kind === 'ground' ? 'stroke-dasharray="2 3"' : '';
        out.push(`<path d="${path(w.a, w.b, (k % 5) - 2)}" fill="none" stroke="${color}" stroke-width="${WIDTH[w.kind] || 2}" ${dash} stroke-linejoin="round" data-kind="${w.kind}"/>`);
        if (w.label) {
            const mx = (w.a.x + w.b.x) / 2 + 6;
            const my = (w.a.y + w.b.y) / 2;
            out.push(`<text x="${f(mx)}" y="${f(my)}" fill="${color}" font-size="11" font-weight="700">${esc(w.label)}</text>`);
        }
    });
    for (const n of model.nodes) {
        out.push(`<g data-node="${n.id}"><rect x="${f(n.x)}" y="${f(n.y)}" width="${n.w}" height="${f(n.h)}" rx="10" fill="${NODE_FILL[n.kind] || '#1f2937'}" fill-opacity="${dark ? 0.9 : 0.18}" stroke="${dark ? '#475569' : '#94a3b8'}"/>`);
        out.push(`<text x="${f(n.x + 10)}" y="${f(n.y + 17)}" fill="${text}" font-size="12.5" font-weight="800">${esc(n.title)}</text>`);
        out.push(`<text x="${f(n.x + 10)}" y="${f(n.y + 31)}" fill="${muted}" font-size="10.5">${esc(n.sub)}</text>`);
        for (const p of n.ports) {
            out.push(`<circle cx="${f(p.x)}" cy="${f(p.y)}" r="3" fill="${text}"/>`);
            if (p.side === 'left') out.push(`<text x="${f(p.x + 8)}" y="${f(p.y + 4)}" fill="${text}" font-size="10.5">${esc(p.label)}</text>`);
            if (p.side === 'right') out.push(`<text x="${f(p.x - 8)}" y="${f(p.y + 4)}" fill="${text}" font-size="10.5" text-anchor="end">${esc(p.label)}</text>`);
            if (p.side === 'top') out.push(`<text x="${f(p.x + 5)}" y="${f(p.y - 6)}" fill="${text}" font-size="10">${esc(p.label)}</text>`);
            if (p.side === 'bottom') out.push(`<text x="${f(p.x)}" y="${f(p.y - 6)}" fill="${text}" font-size="9.5" text-anchor="middle" transform="rotate(-35 ${f(p.x)} ${f(p.y - 6)})">${esc(p.label)}</text>`);
        }
        n.notes.forEach((note, k) => out.push(`<text x="${f(n.x + 10)}" y="${f(n.y + n.h - 10 - (n.notes.length - 1 - k) * 14)}" fill="${muted}" font-size="10" font-style="italic">${esc(note)}</text>`));
        out.push('</g>');
    }
    // legend
    const legend = [['pwm', 'PWM / step'], ['signal', 'logic'], ['can', 'CAN'], ['feedback', 'feedback'], ['logic', 'logic power'], ['motor', 'motor power'], ['phase', 'motor phases'], ['ground', 'GND'], ['missing', 'not mapped']];
    const lx = x0 + 10;
    const ly = y1 + 6;
    legend.forEach(([kind, label], k) => {
        const x = lx + k * 104;
        out.push(`<line x1="${x}" y1="${ly}" x2="${x + 22}" y2="${ly}" stroke="${COLORS[kind]}" stroke-width="${WIDTH[kind] || 2}" ${kind === 'missing' ? 'stroke-dasharray="6 4"' : kind === 'ground' ? 'stroke-dasharray="2 3"' : ''}/>`);
        out.push(`<text x="${x + 27}" y="${ly + 4}" fill="${muted}" font-size="10.5">${label}</text>`);
    });
    const width = Math.max(x1 - x0, legend.length * 104 + 20);
    return `<svg viewBox="${f(x0)} ${f(y0)} ${f(width)} ${f(y1 - y0 + 26)}" xmlns="http://www.w3.org/2000/svg" class="wd-svg" font-family="ui-sans-serif, system-ui, sans-serif">${out.join('')}</svg>`;
}

export function architectureChain(arch) {
    return ARCHITECTURES[arch]?.chain || [];
}
