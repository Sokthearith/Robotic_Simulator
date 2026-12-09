// "Joint hardware & wiring" panel of Hardware control (v7.4).
//
// For the selected hardware joint: 1 architecture -> 2 motor type -> 3 driver (compatible ones only,
// with verified limits and the source) -> 4 pin mapping (signals the driver needs, MCU pins filtered
// by capability) -> 5 power & settings (supply voltage, level shifter, servo pulse, ODrive feedback)
// -> checks for this joint and the generated wiring diagram.
//
// Pins and numbers use the same data-field inputs as the joints table (j<i>.<key>), so the existing
// Hardware control handlers edit, save and validate them. Cards (architecture / motor / driver) are
// handled here and call onChange() to save and re-render.

import { esc, refreshIcons } from '../util.js';
import {
    ARCHITECTURES, MOTOR_TYPES, SIGNAL_KINDS, DRIVER_MODELS, driverModel, compatibleDrivers, motorBlockedReason,
    ensureArch, setArchitecture, setMotorType, applyDriverModel, rangeText,
} from '../hw-arch.js';
import { wiringModel, renderWiring } from '../wiring-diagram.js';
import { TRANSCEIVERS, CAN_BITRATES, MCP2515_CRYSTALS } from '../hw-catalog.js';

const ARCH_ICONS = { can: 'network', mcu_driver: 'cpu', direct: 'zap', none: 'gauge' };
const MOTOR_ICONS = { bldc: 'fan', stepper: 'cog', dc: 'circle-dot', servo: 'rotate-cw' };

export function mountJointHardware(container, { getDraft, getBoard, validate, pinSelect, onChange }) {
    let index = 0;

    container.innerHTML = `
        <div class="flex flex-wrap items-center justify-between gap-3">
            <div>
                <h3 class="text-sm font-bold">Joint hardware &amp; wiring</h3>
                <p class="text-xs text-muted mt-0.5">Architecture, motor, driver and pins of one joint, checked against the driver's verified limits, with its wiring diagram.</p>
            </div>
            <div class="segmented flex-wrap" id="jh-joints"></div>
        </div>
        <div class="jh-diagram mt-3" id="jh-diagram"></div>
        <div class="jh-grid mt-2">
            <div class="min-w-0"><div id="jh-checks"></div><div id="jh-notes" class="mt-2"></div></div>
            <div id="jh-steps" class="min-w-0"></div>
        </div>`;

    const $ = sel => container.querySelector(sel);

    function joint() {
        const draft = getDraft();
        if (index >= draft.joints.length) index = Math.max(0, draft.joints.length - 1);
        const j = draft.joints[index];
        return j ? ensureArch(j) : null;
    }

    function card(attr, key, icon, title, blurb, { active = false, disabled = false, reason = '' } = {}) {
        return `<button class="jh-card ${active ? 'active' : ''}" ${attr}="${key}" ${disabled ? 'disabled' : ''} title="${esc(reason || blurb)}">
            <i data-lucide="${icon}" class="w-4 h-4"></i><span class="jh-card-title">${esc(title)}</span><small>${esc(disabled && reason ? reason : blurb)}</small>
        </button>`;
    }

    function driverCard(model, j) {
        const supply = model.motorSupply ? `motor ${rangeText(model.motorSupply)}` : model.supplyNote ? 'supply: see docs' : '';
        const logic = model.logic?.label || (model.usesCan ? 'CAN bus' : model.arch === 'direct' ? 'signal only' : '');
        const badge = model.firmware
            ? `<span class="jh-badge ok">DCLabRobot: ${esc(model.firmware.driver === 'pwm_dc' ? `DC ${model.firmware.dcMode === 'in_in' ? 'IN1/IN2' : 'PWM+DIR'}` : model.firmware.driver)}</span>`
            : '<span class="jh-badge warn">firmware: planned</span>';
        return `<button class="jh-driver ${j.driverModel === model.id ? 'active' : ''}" data-jh-driver="${model.id}">
            <div class="flex items-center justify-between gap-2"><span class="font-semibold text-[12.5px]">${esc(model.label)}</span>${badge}</div>
            <div class="text-[11px] text-muted">${esc(model.vendor)}</div>
            <div class="text-[11px] mt-1">${esc([logic, supply].filter(Boolean).join(' · '))}</div>
            ${model.source ? `<a class="text-[10.5px] text-blue-500" href="${esc(model.source)}" target="_blank" rel="noopener">source${model.verified ? `: ${esc(model.verified)}` : ''}</a>` : `<span class="text-[10.5px] text-muted">${model.verified ? esc(model.verified) : 'unverified generic entry'}</span>`}
        </button>`;
    }

    function signalRows(j, model, board) {
        const rows = model.signals.map(s => {
            const kind = SIGNAL_KINDS[s.kind];
            return `<tr>
                <td class="font-semibold">${esc(s.label)}${s.required ? '' : ' <span class="text-muted font-normal">(optional)</span>'}</td>
                <td>${esc(s.driverPin || 'MCU input')}</td>
                <td>${pinSelect(`j${index}.${s.field}`, j[s.field] ?? null, kind.output, board, s.required ? 'choose pin' : 'not used')}</td>
                <td class="text-[11px] text-muted">${esc(kind.label)}${s.note ? ` - ${esc(s.note)}` : ''}</td>
            </tr>`;
        });
        // feedback read by the MCU (edited in the joints table, shown here for the complete picture)
        const enc = (type, a, b, cs, what) => {
            if (type === 'quadrature') return [['A', a], ['B', b]].map(([n, v]) => `<tr><td class="font-semibold">${what} ${n}</td><td>encoder</td><td>${pinSelect(`j${index}.${what === 'Motor enc.' ? `menc${n}` : n.toLowerCase()}`, v ?? null, false, board)}</td><td class="text-[11px] text-muted">Feedback input</td></tr>`).join('');
            if (type === 'as5047') return `<tr><td class="font-semibold">${what} CS</td><td>AS5047 CSn</td><td>${pinSelect(`j${index}.${what === 'Motor enc.' ? 'mencCs' : 'cs'}`, cs ?? null, true, board)}</td><td class="text-[11px] text-muted">SPI bus shared (Buses above)</td></tr>`;
            if (type === 'as5600') return `<tr><td class="font-semibold">${what}</td><td>AS5600</td><td class="text-[11px]">I2C bus (Buses above)</td><td class="text-[11px] text-muted">address 0x36</td></tr>`;
            return '';
        };
        const motorEnc = j.arch === 'mcu_driver' ? enc(j.mencType, j.mencA, j.mencB, j.mencCs, 'Motor enc.') : '';
        const jointEnc = enc(j.encoder, j.a, j.b, j.cs, 'Joint enc.');
        const draft = getDraft();
        const mcp = draft.can?.xcvr === 'MCP2515';
        const can = j.arch === 'can'
            ? `<tr><td class="font-semibold">CAN hardware</td><td colspan="3"><select class="mini" style="max-width:340px" data-field="can.xcvr">${TRANSCEIVERS.map(t => `<option value="${t.key}" ${t.key === draft.can?.xcvr ? 'selected' : ''}>${esc(t.label)}</option>`).join('')}</select></td></tr>
               ${mcp
                ? `<tr><td class="font-semibold">MCP2515 CS</td><td>module CS</td><td>${pinSelect('can.cs', draft.can?.cs ?? null, true, board)}</td><td class="text-[11px] text-muted">SCK / MISO / MOSI: SPI bus card above</td></tr>
                   <tr><td class="font-semibold">Crystal</td><td>on the module</td><td><select class="mini" data-field="can.xtal">${MCP2515_CRYSTALS.map(x => `<option value="${x}" ${Number(draft.can?.xtal || 8) === x ? 'selected' : ''}>${x} MHz</option>`).join('')}</select></td><td class="text-[11px] text-muted">printed on its metal can</td></tr>`
                : `<tr><td class="font-semibold">CAN TX</td><td>transceiver TXD (CTX)</td><td>${pinSelect('can.tx', draft.can?.tx ?? null, true, board)}</td><td class="text-[11px] text-muted">ESP32 built-in CAN (TWAI)</td></tr>
                   <tr><td class="font-semibold">CAN RX</td><td>transceiver RXD (CRX)</td><td>${pinSelect('can.rx', draft.can?.rx ?? null, false, board)}</td><td class="text-[11px] text-muted">input</td></tr>`}
               <tr><td class="font-semibold">Bit rate</td><td>all nodes</td><td><select class="mini" data-field="can.bitrate">${CAN_BITRATES.map(r => `<option value="${r}" ${r === draft.can?.bitrate ? 'selected' : ''}>${r / 1000} kbit/s</option>`).join('')}</select></td><td class="text-[11px] text-muted">CAN ID ${esc(j.node ?? '?')} in the joints table</td></tr>`
            : '';
        const body = rows.join('') + can + motorEnc + jointEnc;
        return body
            ? `<table class="hw-table jh-pins"><thead><tr><th>Signal</th><th>Driver pin</th><th>MCU pin</th><th>Type</th></tr></thead><tbody>${body}</tbody></table>`
            : '<p class="text-xs text-muted">No signal pins for this joint.</p>';
    }

    function powerSection(j, model) {
        const parts = [];
        if (model.motorSupply || model.supplyNote) {
            parts.push(`<label class="text-[11px] text-muted">Motor supply (V)
                <input class="mini mt-0.5" style="width:110px" type="number" step="0.1" min="0" data-field="j${index}.supplyV" value="${j.supplyV ?? ''}" placeholder="${esc(rangeText(model.motorSupply))}">
                <span class="block mt-0.5">${esc(model.motorSupply ? `${model.label}: ${rangeText(model.motorSupply)} on ${model.motorSupply.pin}` : model.supplyNote)}</span></label>`);
        }
        if (model.logic?.inputHighMin && model.logic.inputHighMin > 3) {
            parts.push(`<label class="flex items-center gap-2 text-xs"><input type="checkbox" data-field="j${index}.levelShifter" ${j.levelShifter ? 'checked' : ''}> 3.3 → 5 V level shifter fitted on the signal lines</label>`);
        }
        if (model.motorFeedback) {
            parts.push(`<label class="text-[11px] text-muted">Motor feedback (wired to the ODrive)
                <select class="mini mt-0.5" data-field="j${index}.motorFeedback">${Object.entries(model.motorFeedback).map(([k, f]) => `<option value="${k}" ${j.motorFeedback === k ? 'selected' : ''}>${esc(f.label)}</option>`).join('')}</select></label>`);
        }
        if (j.motorType === 'servo') {
            const limits = model.servo ? `${model.servo.minUs}-${model.servo.maxUs} µs` : '';
            parts.push(`<div class="grid grid-cols-3 gap-2">
                <label class="text-[11px] text-muted">Min pulse (µs)<input class="mini mt-0.5" type="number" step="10" data-field="j${index}.servoMinUs" value="${j.servoMinUs ?? ''}"></label>
                <label class="text-[11px] text-muted">Max pulse (µs)<input class="mini mt-0.5" type="number" step="10" data-field="j${index}.servoMaxUs" value="${j.servoMaxUs ?? ''}"></label>
                <label class="text-[11px] text-muted">Travel (°)<input class="mini mt-0.5" type="number" step="1" data-field="j${index}.servoRangeDeg" value="${j.servoRangeDeg ?? ''}"></label>
            </div>
            <p class="text-[11px] text-muted">The pulse range maps to the travel, centred on 0. ${limits ? `Datasheet range ${limits}: ` : ''}widen it slowly - a servo pushed past its end stop draws stall current.</p>
            <label class="flex items-center gap-2 text-xs"><input type="checkbox" data-field="j${index}.motorRev" ${j.motorRev ? 'checked' : ''}> reverse servo direction</label>`);
        }
        if (model.tieOffs?.length) {
            parts.push(`<div class="text-[11px]"><div class="font-semibold mb-0.5">Driver pins not connected to the MCU</div>${model.tieOffs.map(t => `<div>• <b>${esc(t.pin)}</b> → ${esc(t.to)}</div>`).join('')}</div>`);
        }
        return parts.join('');
    }

    function render() {
        const draft = getDraft();
        const board = getBoard();
        $('#jh-joints').innerHTML = draft.joints.map((j, i) => `<button class="seg-btn ${i === index ? 'active' : ''}" data-jh-joint="${i}">J${i + 1} · ${esc(j.name)}</button>`).join('');
        const j = joint();
        if (!j) {
            $('#jh-steps').innerHTML = '<p class="text-sm text-muted">Add a joint first.</p>';
            $('#jh-diagram').innerHTML = '';
            return;
        }
        const model = driverModel(j.driverModel);
        const steps = [];
        steps.push(`<div class="jh-step"><div class="jh-step-title"><span>1</span> Architecture</div>
            <div class="jh-cards">${Object.entries(ARCHITECTURES).map(([key, a]) => card('data-jh-arch', key, ARCH_ICONS[key], a.label, a.chain.join(' → '), { active: j.arch === key })).join('')}</div>
            <p class="text-[11px] text-muted mt-1">${esc(ARCHITECTURES[j.arch]?.blurb || '')}</p></div>`);
        if (j.arch !== 'none') {
            steps.push(`<div class="jh-step"><div class="jh-step-title"><span>2</span> Motor type</div>
                <div class="jh-cards">${Object.entries(MOTOR_TYPES).map(([key, m]) => {
                    const reason = motorBlockedReason(j.arch, key);
                    return card('data-jh-motor', key, MOTOR_ICONS[key], m.label, m.blurb, { active: j.motorType === key, disabled: !!reason, reason });
                }).join('')}</div>
                <p class="text-[11px] text-muted mt-1">${MOTOR_TYPES[j.motorType]?.needsDriver ? 'This motor needs a driver: the MCU pins only carry signals.' : j.motorType === 'servo' ? 'An RC servo has its driver inside: only the signal comes from the MCU, power from a separate supply.' : ''}</p></div>`);
            const options = compatibleDrivers(j.arch, j.motorType);
            const shown = options.filter(d => !d.legacy || d.id === j.driverModel);
            steps.push(`<div class="jh-step"><div class="jh-step-title"><span>3</span> Driver</div>
                ${shown.length ? `<div class="jh-drivers">${shown.map(d => driverCard(d, j)).join('')}</div>` : `<p class="text-xs text-orange-400">${esc(motorBlockedReason(j.arch, j.motorType) || 'No compatible driver in the catalog.')}</p>`}
                ${model?.unsupported ? `<div class="banner-warn mt-2" style="align-items:flex-start"><i data-lucide="alert-triangle" class="w-4 h-4 mt-0.5 shrink-0"></i><span>${esc(model.unsupported)}</span></div>` : ''}</div>`);
            if (model) {
                steps.push(`<div class="jh-step"><div class="jh-step-title"><span>4</span> Pin mapping (${esc(board.label.split(' (')[0])}, 3.3 V)</div>${signalRows(j, model, board)}</div>`);
                const power = powerSection(j, model);
                if (power) steps.push(`<div class="jh-step"><div class="jh-step-title"><span>5</span> Power &amp; settings</div><div class="flex flex-col gap-2">${power}</div></div>`);
            }
        } else {
            steps.push('<div class="jh-step"><p class="text-xs text-muted">Encoder-only joint: choose its encoder and pins in the joints table above.</p></div>');
        }
        $('#jh-steps').innerHTML = steps.join('');
        refresh();
    }

    // Diagram, notes and checks only (keeps the focus while typing a number)
    function refresh() {
        const draft = getDraft();
        const j = joint();
        if (!j) return;
        const wiring = wiringModel(draft, index, getBoard());
        $('#jh-diagram').innerHTML = renderWiring(wiring, { dark: document.documentElement.classList.contains('dark') });
        $('#jh-notes').innerHTML = wiring.notes.length ? `<ul class="jh-notes">${wiring.notes.map(n => `<li>${esc(n)}</li>`).join('')}</ul>` : '';
        const result = validate();
        const mine = item => item.field && item.field.startsWith(`j${index}.`);
        const items = [
            ...result.errors.filter(mine).map(e => ['error', e.text]),
            ...result.warnings.filter(mine).map(e => ['warn', e.text]),
            ...(result.infos || []).filter(mine).map(e => ['info', e.text]),
        ];
        $('#jh-checks').innerHTML = items.length
            ? items.map(([level, text]) => `<div class="rb-warn rb-warn-${level === 'warn' ? 'warn' : level}"><span>${level === 'error' ? '✗' : level === 'warn' ? '⚠' : 'ℹ'}</span><span>${esc(text)}</span></div>`).join('')
            : '<div class="rb-warn rb-warn-ok"><span>✓</span><span>This joint\'s hardware is consistent: compatible parts, every required pin mapped, levels and supply in range.</span></div>';
        refreshIcons();
    }

    container.addEventListener('click', ev => {
        const el = ev.target.closest('button');
        if (!el || el.disabled || !container.contains(el)) return;
        const d = el.dataset;
        const j = joint();
        if (d.jhJoint !== undefined) {
            index = Number(d.jhJoint);
            render();
            return;
        }
        if (!j) return;
        if (d.jhArch) setArchitecture(j, d.jhArch);
        else if (d.jhMotor) setMotorType(j, d.jhMotor);
        else if (d.jhDriver) applyDriverModel(j, d.jhDriver);
        else return;
        ev.preventDefault();
        onChange();
    });

    return {
        render,
        refresh,
        select(i) {
            if (typeof i === 'number' && i >= 0) index = i;
            render();
        },
        get index() {
            return index;
        },
    };
}

export const CATALOG_SIZE = DRIVER_MODELS.length;
