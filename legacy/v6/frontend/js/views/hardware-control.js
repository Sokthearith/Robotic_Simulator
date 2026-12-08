// Hardware control: choose the microcontroller, link, modules, pins and the CAN ID of
// every joint, send that configuration to a board running the DCLabRobot library (or
// generate the Arduino sketch), then watch and command the joints live.

import { esc, refreshIcons } from '../util.js';
import {
    BOARDS, LINKS, BAUD_RATES, TRANSCEIVERS, CAN_BITRATES, DRIVERS, ENCODERS, ODRIVE_STATES, MCP2515_CRYSTALS, canInterface,
    boardByKey, defaultDraft, newJoint, toDeviceConfig, fromDeviceConfig, validateDraft,
    generateSketch, WEB_CONFIGURED_SKETCH, pinNote, sanitizeName,
} from '../hw-catalog.js';
import {
    selectJoint, onSelect, announceAdded, publishHardware, getModel, onModel, onApplyJoints, getSelection,
    onModelJointRemoved,
} from '../joint-bus.js';

const STORAGE_KEY = 'dclab-hw-draft-v1';
const RAD_TO_DEG = 180 / Math.PI;
const NUMERIC_KEYS = new Set(['model', 'xtal', 'node', 'cpr', 'gear', 'minDeg', 'maxDeg', 'vmaxDeg', 'a', 'b', 'cs',
    'tx', 'rx', 'sck', 'miso', 'mosi', 'sda', 'scl', 'bitrate', 'baud']);
const STRUCTURAL_KEYS = new Set(['board', 'driver', 'encoder']);
const TELEMETRY_RATES = [10, 20, 50, 100];
const JOG_STEP_DEG = 10;

function loadDraft() {
    try {
        const saved = JSON.parse(localStorage.getItem(STORAGE_KEY));
        if (saved && Array.isArray(saved.joints) && saved.can && saved.link) {
            const board = BOARDS.find(b => b.key === saved.board) || BOARDS[0];
            if (saved.can.cs === undefined) saved.can.cs = board.defaults?.can?.cs ?? 5;
            if (saved.can.xtal === undefined) saved.can.xtal = 8;
            saved.joints.forEach((j, i) => {
                if (j.model === undefined) j.model = i;
            });
            return saved;
        }
    } catch {
        // ignore a corrupt saved draft
    }
    return null;
}

const fmtNum = (v, digits = 1) => (typeof v === 'number' && Number.isFinite(v) ? v.toFixed(digits) : '-');

export function mountHardwareControl(root, store, socket) {
    let draft = loadDraft();
    let draftIsAuto = !draft;   // replaced by the robot model's joints until the user edits it
    let tab = 'setup';
    let state = store.get();
    let busy = null;
    let message = null;
    let scanResult = null;
    let sketchKind = null;      // null | 'generated' | 'web'
    let liveKey = '';
    let telemetry = null;
    let statusKey = null;
    let detectTimer = null;

    root.innerHTML = `
    <section class="panel p-6">
        <div class="flex flex-wrap items-start justify-between gap-4">
            <div>
                <h2 class="text-base font-bold">Hardware control</h2>
                <p class="mt-1 text-xs text-muted max-w-2xl">Choose your microcontroller, how it talks to this computer, the modules on it and their pins, and the CAN ID of every joint's motor driver. Send it to a board running the <b>DCLabRobot</b> Arduino library, or generate the sketch.</p>
            </div>
            <div class="flex items-center gap-3">
                <span id="hc-lib-pill" class="pill pill-warn"><span class="dot"></span>No board</span>
                <div class="segmented">
                    <button class="seg-btn active" data-tab="setup"><i data-lucide="settings-2" class="w-3.5 h-3.5"></i> Setup</button>
                    <button class="seg-btn" data-tab="live"><i data-lucide="activity" class="w-3.5 h-3.5"></i> Live joints</button>
                </div>
            </div>
        </div>

        <div id="hc-banner" class="mt-4"></div>

        <!-- ============================ SETUP ============================ -->
        <div id="hc-setup">
            <div class="grid md:grid-cols-3 gap-4 mt-5">
                <div>
                    <span class="field-label">Microcontroller</span>
                    <div class="select-wrap"><select data-field="board">
                        ${BOARDS.map(b => `<option value="${b.key}" ${b.supported ? '' : 'disabled'}>${esc(b.label)}</option>`).join('')}
                    </select><i data-lucide="chevron-down" class="chev w-4 h-4"></i></div>
                </div>
                <div>
                    <span class="field-label">Link to this computer</span>
                    <div class="flex gap-2">
                        <div class="select-wrap"><select data-field="link.type">
                            ${LINKS.map(l => `<option value="${l.key}" ${l.supported ? '' : 'disabled'}>${esc(l.label)}${l.supported ? '' : ' - planned'}</option>`).join('')}
                        </select><i data-lucide="chevron-down" class="chev w-4 h-4"></i></div>
                        <div class="select-wrap" style="max-width:130px"><select data-field="link.baud" title="Baud rate used in the generated sketch">
                            ${BAUD_RATES.map(b => `<option value="${b}">${b}</option>`).join('')}
                        </select><i data-lucide="chevron-down" class="chev w-4 h-4"></i></div>
                    </div>
                </div>
                <div>
                    <span class="field-label">Motor bus: CAN hardware</span>
                    <div class="select-wrap"><select data-field="can.xcvr">
                        ${TRANSCEIVERS.map(t => `<option value="${t.key}">${esc(t.label)}</option>`).join('')}
                    </select><i data-lucide="chevron-down" class="chev w-4 h-4"></i></div>
                </div>
            </div>

            <div id="hc-buses" class="grid md:grid-cols-3 gap-4 mt-4"></div>

            <div class="mt-6 flex items-center justify-between gap-3">
                <h3 class="text-sm font-bold">Joints</h3>
                <span class="text-xs text-muted">MKS ODrive Mini = 1 motor per board (axis0): board A = CAN ID 0, board B = 1. Park each board's unused axis1 on a free ID (62, 63)</span>
            </div>
            <div class="mt-2 overflow-x-auto"><table class="hw-table" id="hc-joints"></table></div>
            <div class="flex flex-wrap gap-2 mt-3">
                <button id="hc-add" class="btn btn-outline btn-sm"><i data-lucide="plus" class="w-4 h-4"></i> Add joint</button>
                <button id="hc-model" class="btn btn-outline btn-sm"><i data-lucide="box" class="w-4 h-4"></i> Use robot model joints</button>
                <button id="hc-scan-btn" class="btn btn-outline btn-sm"><i data-lucide="radar" class="w-4 h-4"></i> Scan CAN bus</button>
            </div>
            <div id="hc-scan" class="mt-3"></div>

            <div id="hc-issues" class="mt-4"></div>

            <div class="flex flex-wrap gap-2 mt-5">
                <button id="hc-send" class="btn btn-blue btn-sm"><i data-lucide="upload" class="w-4 h-4"></i> Send to board</button>
                <button id="hc-read" class="btn btn-outline btn-sm"><i data-lucide="download" class="w-4 h-4"></i> Read from board</button>
                <button id="hc-sketch-btn" class="btn btn-outline btn-sm"><i data-lucide="file-code" class="w-4 h-4"></i> Generate Arduino sketch</button>
                <a href="/downloads/DCLabRobot.zip" class="btn btn-outline btn-sm" download><i data-lucide="package" class="w-4 h-4"></i> Arduino library (.zip)</a>
                <button id="hc-clear" class="btn btn-danger btn-sm" title="Forget the configuration stored on the board"><i data-lucide="eraser" class="w-4 h-4"></i> Erase board config</button>
            </div>
            <p id="hc-send-why" class="mt-2 text-xs text-muted"></p>
            <div id="hc-message" class="mt-3"></div>

            <div id="hc-sketch" class="hidden mt-4">
                <div class="flex flex-wrap items-center justify-between gap-2">
                    <div class="segmented">
                        <button class="seg-btn" data-sketch="generated">Hardware in code</button>
                        <button class="seg-btn" data-sketch="web">Configured from website</button>
                    </div>
                    <div class="flex gap-2">
                        <button id="hc-copy" class="btn btn-outline btn-sm"><i data-lucide="copy" class="w-4 h-4"></i> Copy</button>
                        <button id="hc-save-ino" class="btn btn-outline btn-sm"><i data-lucide="save" class="w-4 h-4"></i> Download .ino</button>
                    </div>
                </div>
                <p id="hc-sketch-note" class="mt-2 text-xs text-muted"></p>
                <pre id="hc-code" class="log-box code-box mt-2"></pre>
            </div>
        </div>

        <!-- ============================ LIVE ============================ -->
        <div id="hc-live" class="hidden">
            <div class="flex flex-wrap items-center gap-2 mt-5">
                <button id="lv-enable" class="btn btn-blue btn-sm"><i data-lucide="power" class="w-4 h-4"></i> Enable all</button>
                <button id="lv-disable" class="btn btn-outline btn-sm"><i data-lucide="power-off" class="w-4 h-4"></i> Disable all</button>
                <button id="lv-clear" class="btn btn-outline btn-sm"><i data-lucide="rotate-ccw" class="w-4 h-4"></i> Clear faults</button>
                <div class="select-wrap" style="max-width:150px;flex:0 0 150px"><select id="lv-rate" class="mini" title="Telemetry rate">
                    ${TELEMETRY_RATES.map(r => `<option value="${r}" ${r === 20 ? 'selected' : ''}>${r} Hz updates</option>`).join('')}
                </select></div>
                <button id="lv-stop" class="btn btn-stop btn-sm ml-auto" title="Esc"><i data-lucide="octagon" class="w-4 h-4"></i> STOP ALL (Esc)</button>
            </div>
            <p class="mt-2 text-xs text-muted">STOP and the 500 ms link watchdog set every axis to IDLE (no torque) - a joint holding a load can drop. Positions are in degrees at the joint.</p>
            <div class="mt-3 overflow-x-auto"><table class="hw-table" id="lv-table"></table></div>
            <div id="lv-status" class="mt-4 flex flex-wrap gap-2"></div>
            <div class="mt-4">
                <h3 class="text-sm font-bold">Faults</h3>
                <div id="lv-faults" class="mt-2 text-xs"></div>
            </div>
            <div id="lv-message" class="mt-3"></div>
        </div>
    </section>`;

    const $ = sel => root.querySelector(sel);

    // ------------------------------------------------------------ draft helpers
    function robotJointNames() {
        const model = getModel();
        if (model?.joints?.length) return model.joints.map(j => j.name);
        const robot = (state.info?.robots || []).find(r => r.key === state.session?.robot_type);
        return robot ? robot.joints : [];
    }

    function ensureDraft() {
        const names = robotJointNames().map(sanitizeName);
        if (!draft) {
            draft = defaultDraft(names);
            return true;
        }
        if (draftIsAuto && names.length && draft.joints.map(j => j.name).join('|') !== names.join('|')) {
            draft = defaultDraft(names);
            return true;
        }
        return false;
    }

    function saveDraft() {
        draftIsAuto = false;
        try {
            localStorage.setItem(STORAGE_KEY, JSON.stringify(draft));
        } catch {
            // storage full or disabled: the draft still lives in memory
        }
        publishHardware(draft);
    }

    function parseValue(key, raw, el) {
        if (el?.type === 'checkbox') return el.checked;
        if (NUMERIC_KEYS.has(key)) {
            if (raw === '' || raw === null) return null;
            const n = Number(raw);
            return Number.isFinite(n) ? n : null;
        }
        return raw;
    }

    function setField(field, el, committed) {
        const raw = el.type === 'checkbox' ? el.checked : el.value;
        if (field === 'board') {
            const board = boardByKey(raw);
            draft.board = board.key;
            if (board.supported) {
                draft.can = { ...draft.can, ...board.defaults.can };
                draft.spi = { ...board.defaults.spi };
                draft.i2c = { ...board.defaults.i2c };
                draft.joints.forEach(j => {
                    if (j.a !== null && !board.gpios.includes(j.a)) j.a = null;
                    if (j.b !== null && !board.gpios.includes(j.b)) j.b = null;
                    if (j.cs !== null && !board.gpios.includes(j.cs)) j.cs = null;
                });
            }
            return true;
        }
        const [head, key] = field.split('.');
        if (['link', 'can', 'spi', 'i2c'].includes(head)) {
            draft[head][key] = parseValue(key, raw, el);
            return head === 'can' && key === 'xcvr';   // built-in CAN <-> MCP2515 changes the pin fields
        }
        const index = Number(head.slice(1));
        const joint = draft.joints[index];
        if (!joint) return false;
        let value = parseValue(key, raw, el);
        if (key === 'name' && committed) {
            value = sanitizeName(value);
            el.value = value;
        }
        joint[key] = value;
        if (key === 'model') {
            const row = el.closest('tr[data-row]');
            if (row) row.dataset.model = value ?? '';
            if (value !== null) {
                highlightRows(value);
                selectJoint(value, 'hardware');
            }
        }
        if (key === 'driver' && value === 'none' && ['driver', 'none'].includes(joint.encoder)) joint.encoder = 'quadrature';
        if (key === 'driver' && value === 'odrive_can' && joint.encoder === 'none') joint.encoder = 'driver';
        return STRUCTURAL_KEYS.has(key);
    }

    // ------------------------------------------------------------ setup render
    function pinSelect(field, value, output, board) {
        const options = board.gpios.map(pin => {
            const note = pinNote(board, pin);
            const blocked = note?.level === 'error' || (output && board.inputOnly.includes(pin));
            const tag = note?.level === 'error' ? ' (reserved)' : note?.level === 'warning' ? ' \u26A0' : note ? ' (input)' : '';
            const title = note ? ` title="GPIO ${pin}: ${esc(note.text)}"` : '';
            return `<option value="${pin}"${title} ${pin === value ? 'selected' : ''} ${blocked && pin !== value ? 'disabled' : ''}>GPIO ${pin}${tag}</option>`;
        });
        return `<select class="mini" data-field="${field}"><option value="">pin</option>${options.join('')}</select>`;
    }

    function renderBuses() {
        const board = boardByKey(draft.board);
        if (!board.supported) {
            $('#hc-buses').innerHTML = '';
            return;
        }
        const usesMotor = draft.joints.some(j => j.driver === 'odrive_can');
        const mcp = usesMotor && canInterface(draft) === 'mcp2515';
        const usesAs5047 = draft.joints.some(j => j.encoder === 'as5047');
        const usesSpi = mcp || usesAs5047;
        const usesI2c = draft.joints.some(j => j.encoder === 'as5600');
        const bitrateField = () => `<select class="mini" data-field="can.bitrate">${CAN_BITRATES.map(r => `<option value="${r}" ${r === draft.can.bitrate ? 'selected' : ''}>${r / 1000} kbit/s</option>`).join('')}</select>`;
        const card = (title, body, hint) => `
            <div class="subtle-box p-4">
                <div class="text-sm font-semibold">${title}</div>
                <div class="grid grid-cols-2 gap-2 mt-3">${body}</div>
                ${hint ? `<p class="mt-2 text-[11px] text-muted">${hint}</p>` : ''}
            </div>`;
        const field = (label, control) => `<label class="text-[11px] text-muted">${label}${control}</label>`;
        const cards = [];
        if (mcp) {
            cards.push(card('CAN bus (MCP2515 module on SPI)',
                field('CS pin &rarr; module CS', pinSelect('can.cs', draft.can.cs, true, board)) +
                field('Crystal on the module', `<select class="mini" data-field="can.xtal">${MCP2515_CRYSTALS.map(x => `<option value="${x}" ${Number(draft.can.xtal || 8) === x ? 'selected' : ''}>${x} MHz</option>`).join('')}</select>`) +
                field('Bit rate', bitrateField()),
                'No TX/RX pins: the module talks SPI. SCK/MISO/MOSI are in the SPI bus card. The crystal is printed on its metal can (8.000 = 8 MHz). Bit rate must match the ODrive (default 250 kbit/s).'));
        } else if (usesMotor) {
            cards.push(card('CAN bus (ESP32 built-in TWAI)',
                field('TX pin &rarr; transceiver CTX/TXD', pinSelect('can.tx', draft.can.tx, true, board)) +
                field('RX pin &larr; transceiver CRX/RXD', pinSelect('can.rx', draft.can.rx, false, board)) +
                field('Bit rate', `<select class="mini" data-field="can.bitrate">${CAN_BITRATES.map(r => `<option value="${r}" ${r === draft.can.bitrate ? 'selected' : ''}>${r / 1000} kbit/s</option>`).join('')}</select>`),
                '',
                'Must match <code>odrv0.can.config.baud_rate</code>. 120 &Omega; termination only at the two ends of the bus.'));
        }
        if (usesSpi) {
            cards.push(card(`SPI bus (${[mcp ? 'MCP2515' : '', usesAs5047 ? 'AS5047' : ''].filter(Boolean).join(' + ')})`,
                field('SCK', pinSelect('spi.sck', draft.spi.sck, true, board)) +
                field('MISO', pinSelect('spi.miso', draft.spi.miso, false, board)) +
                field('MOSI', pinSelect('spi.mosi', draft.spi.mosi, true, board)),
                mcp ? 'Module SCK/SO/SI go here (SO = MISO, SI = MOSI). Shared with AS5047 encoders; every device has its own CS.' : 'Each AS5047 gets its own CS pin in the joint table.'));
        }
        if (usesI2c) {
            cards.push(card('I2C bus (AS5600)',
                field('SDA', pinSelect('i2c.sda', draft.i2c.sda, true, board)) +
                field('SCL', pinSelect('i2c.scl', draft.i2c.scl, true, board)),
                'One AS5600 per bus (fixed address 0x36).'));
        }
        if (!cards.length) {
            cards.push('<div class="text-xs text-muted md:col-span-3">No shared bus needed yet: add a CAN motor driver or an SPI/I2C encoder to a joint.</div>');
        }
        $('#hc-buses').innerHTML = cards.join('');
    }

    function modelJointOptions(j) {
        const model = getModel();
        const count = model?.joints?.length || 0;
        let options = `<option value="" ${j.model === null || j.model === undefined ? 'selected' : ''}>- none -</option>`;
        for (let m = 0; m < count; m++) {
            options += `<option value="${m}" ${j.model === m ? 'selected' : ''}>J${m + 1} · ${esc(model.joints[m].name)}</option>`;
        }
        if (typeof j.model === 'number' && j.model >= count) {
            options += `<option value="${j.model}" selected>J${j.model + 1} (not in model)</option>`;
        }
        return options;
    }

    function renderJoints() {
        const board = boardByKey(draft.board);
        const rows = draft.joints.map((j, i) => {
            const hasMotor = j.driver === 'odrive_can';
            let pins = '<span class="text-muted">-</span>';
            if (j.encoder === 'driver') pins = '<span class="text-muted">from the ODrive over CAN</span>';
            if (j.encoder === 'quadrature') {
                pins = `<div class="flex gap-1">${pinSelect(`j${i}.a`, j.a, false, board)}${pinSelect(`j${i}.b`, j.b, false, board)}
                        <input class="mini" style="width:78px" type="number" min="1" data-field="j${i}.cpr" value="${j.cpr ?? ''}" title="Counts per revolution = 4 x lines"></div>`;
            }
            if (j.encoder === 'as5047') pins = `<div class="flex gap-1 items-center"><span class="text-[11px] text-muted">CS</span>${pinSelect(`j${i}.cs`, j.cs, true, board)}</div>`;
            if (j.encoder === 'as5600') pins = '<span class="text-muted">I2C bus (SDA/SCL above)</span>';
            const external = ['quadrature', 'as5047', 'as5600'].includes(j.encoder);
            return `
            <tr data-row="${i}" data-model="${j.model ?? ''}" class="${typeof j.model === 'number' && getSelection() === j.model ? 'row-sel' : ''}">
                <td class="text-muted">${i + 1}</td>
                <td><input class="mini" style="width:110px" maxlength="15" data-field="j${i}.name" value="${esc(j.name)}"></td>
                <td><select class="mini" style="width:130px" data-field="j${i}.model" title="Which Robot model joint this hardware joint drives">${modelJointOptions(j)}</select></td>
                <td><select class="mini" data-field="j${i}.driver">${DRIVERS.map(d => `<option value="${d.key}" ${d.key === j.driver ? 'selected' : ''} ${d.supported ? '' : 'disabled'}>${esc(d.label)}</option>`).join('')}</select></td>
                <td>${hasMotor ? `<input class="mini" style="width:64px" type="number" min="0" max="63" data-field="j${i}.node" value="${j.node ?? ''}">` : '<span class="text-muted">-</span>'}</td>
                <td><select class="mini" data-field="j${i}.encoder">${ENCODERS.map(e => `<option value="${e.key}" ${e.key === j.encoder ? 'selected' : ''} ${e.needsMotor && !hasMotor ? 'disabled' : ''}>${esc(e.label)}</option>`).join('')}</select></td>
                <td>${pins}${external ? `<label class="mt-1 flex items-center gap-1 text-[11px] text-muted"><input type="checkbox" data-field="j${i}.rev" ${j.rev ? 'checked' : ''}> reverse encoder</label>` : ''}</td>
                <td><input class="mini" style="width:70px" type="number" step="any" min="0" data-field="j${i}.gear" value="${j.gear ?? ''}" ${hasMotor ? '' : 'disabled'} title="Motor turns per joint turn"></td>
                <td class="text-center"><input type="checkbox" data-field="j${i}.reversed" ${j.reversed ? 'checked' : ''} ${hasMotor ? '' : 'disabled'} title="Reverse motor direction"></td>
                <td><div class="flex gap-1" data-limits="j${i}.limits">
                    <input class="mini" style="width:66px" type="number" step="any" placeholder="min" data-field="j${i}.minDeg" value="${j.minDeg ?? ''}" ${hasMotor ? '' : 'disabled'}>
                    <input class="mini" style="width:66px" type="number" step="any" placeholder="max" data-field="j${i}.maxDeg" value="${j.maxDeg ?? ''}" ${hasMotor ? '' : 'disabled'}>
                </div></td>
                <td><button class="icon-btn" style="width:32px;height:32px" data-remove="${i}" title="Remove joint"><i data-lucide="trash-2" class="w-3.5 h-3.5"></i></button></td>
            </tr>`;
        });
        $('#hc-joints').innerHTML = `
            <thead><tr><th>#</th><th>Name</th><th>Model joint</th><th>Motor driver</th><th>CAN ID</th><th>Encoder</th><th>Encoder pins</th><th>Gear</th><th>Rev</th><th>Limits (&deg;)</th><th></th></tr></thead>
            <tbody>${rows.join('') || '<tr><td colspan="11" class="text-muted">No joints yet.</td></tr>'}</tbody>`;
    }

    function renderSetup() {
        ensureDraft();
        root.querySelector('[data-field="board"]').value = draft.board;
        root.querySelector('[data-field="link.type"]').value = draft.link.type;
        root.querySelector('[data-field="link.baud"]').value = String(draft.link.baud);
        root.querySelector('[data-field="can.xcvr"]').value = draft.can.xcvr;
        renderBuses();
        renderJoints();
        renderIssues();
        refreshIcons();
        publishHardware(draft);
    }

    function renderIssues() {
        const result = validateDraft(draft);
        root.querySelectorAll('[data-field]').forEach(el => {
            const level = result.fields[el.dataset.field];
            el.classList.toggle('bad', level === 'error');
            el.classList.toggle('warn', level === 'warning');
        });
        root.querySelectorAll('[data-limits]').forEach(box => {
            const level = result.fields[box.dataset.limits];
            box.querySelectorAll('input').forEach(el => {
                el.classList.toggle('bad', level === 'error');
                el.classList.toggle('warn', level === 'warning');
            });
        });
        const list = items => `<ul class="list-disc pl-5 space-y-0.5">${items.map(i => `<li>${esc(i.text)}</li>`).join('')}</ul>`;
        let html = '';
        if (result.errors.length) html += `<div class="banner-err"><i data-lucide="x-circle" class="w-4 h-4 mt-0.5 shrink-0"></i><div>${list(result.errors)}</div></div>`;
        if (result.warnings.length) html += `<div class="banner-warn mt-2" style="align-items:flex-start"><i data-lucide="alert-triangle" class="w-4 h-4 mt-0.5 shrink-0"></i><div>${list(result.warnings)}</div></div>`;
        if (!result.errors.length) html = `<div class="banner-ok"><i data-lucide="check-circle-2" class="w-4 h-4 shrink-0"></i><span>Configuration is valid: pins exist, none is used twice, every CAN ID is unique.</span></div>` + html;
        $('#hc-issues').innerHTML = html;
        renderButtons(result);
        if (sketchKind) renderSketch(result);
        refreshIcons();
        return result;
    }

    // ------------------------------------------------------------ buttons
    function boardReady() {
        return state.device?.state === 'connected' && state.robot?.detected;
    }

    function renderButtons(result = validateDraft(draft)) {
        const ready = boardReady();
        const source = state.robot?.hello?.src;
        let why = '';
        if (busy) why = `${busy}…`;
        else if (state.device?.state !== 'connected') why = 'Connect the board in the panel above to send the configuration, or generate the sketch and upload it.';
        else if (!state.robot?.detected) why = state.robot?.restarting ? 'Board is restarting…' : 'The board is not running the DCLabRobot library yet.';
        else if (source === 'sketch') why = 'This board\'s sketch declares its hardware in code, so it cannot be changed from here. Upload the "Configured from website" sketch to use Send to board.';
        else if (result.errors.length) why = 'Fix the errors above before sending.';
        const canSend = ready && !busy && source !== 'sketch' && !result.errors.length;
        $('#hc-send').disabled = !canSend;
        $('#hc-read').disabled = !ready || !!busy || !state.robot?.config;
        $('#hc-scan-btn').disabled = !ready || !!busy;
        $('#hc-clear').disabled = !ready || !!busy || source !== 'web';
        $('#hc-send-why').textContent = canSend ? 'The board checks the configuration again, saves it in flash and restarts to apply it.' : why;

        const live = ready && !busy;
        ['#lv-enable', '#lv-disable', '#lv-clear', '#lv-rate'].forEach(sel => { $(sel).disabled = !live; });
        $('#lv-stop').disabled = !ready;
    }

    function showMessage(level, text, target = '#hc-message') {
        message = text ? { level, text } : null;
        const el = $(target);
        if (!message) {
            el.innerHTML = '';
            return;
        }
        const cls = level === 'error' ? 'banner-err' : level === 'ok' ? 'banner-ok' : 'banner-note';
        const icon = level === 'error' ? 'x-circle' : level === 'ok' ? 'check-circle-2' : 'info';
        el.innerHTML = `<div class="${cls}"><i data-lucide="${icon}" class="w-4 h-4 mt-0.5 shrink-0"></i><span>${esc(text)}</span></div>`;
        refreshIcons();
    }

    async function run(label, fn, target = '#hc-message') {
        busy = label;
        renderButtons();
        try {
            return await fn();
        } catch (err) {
            showMessage('error', err.message, target);
            return null;
        } finally {
            busy = null;
            renderButtons();
        }
    }

    // ------------------------------------------------------------ sketch box
    function renderSketch(result = validateDraft(draft)) {
        const box = $('#hc-sketch');
        box.classList.toggle('hidden', !sketchKind);
        if (!sketchKind) return;
        root.querySelectorAll('[data-sketch]').forEach(b => b.classList.toggle('active', b.dataset.sketch === sketchKind));
        const robot = (state.info?.robots || []).find(r => r.key === state.session?.robot_type);
        if (sketchKind === 'web') {
            $('#hc-code').textContent = WEB_CONFIGURED_SKETCH;
            $('#hc-sketch-note').textContent = 'Upload this once. Then connect, and use "Send to board" whenever you change pins or CAN IDs - no re-upload needed.';
        } else if (result.errors.length) {
            $('#hc-code').textContent = '// Fix the configuration errors above to generate the sketch.';
            $('#hc-sketch-note').textContent = '';
        } else {
            $('#hc-code').textContent = generateSketch(draft, robot?.name);
            $('#hc-sketch-note').textContent = 'Everything is written in the sketch. Changing hardware later means editing it and uploading again.';
        }
    }

    // ------------------------------------------------------------ live render
    // Board joint k (live table, commands) -> Robot model joint, through the hardware joint of the same name
    function liveModelIndex(k) {
        const name = liveJointNames()[k];
        let joint = draft?.joints.find(j => j.name === name);
        if (!joint) {
            // Names differ (e.g. the sketch uses its own names): match the ODrive CAN ID instead
            const node = state.robot?.config?.joints?.[k]?.drv?.node;
            if (typeof node === 'number') joint = draft?.joints.find(j => j.driver === 'odrive_can' && Number(j.node) === node);
        }
        return typeof joint?.model === 'number' ? joint.model : null;
    }

    function liveJointNames() {
        return state.robot?.hello?.joints || [];
    }

    function renderLiveTable() {
        const names = liveJointNames();
        const key = names.join('|');
        if (key === liveKey) return;
        liveKey = key;
        const rows = names.map((name, i) => `
            <tr data-row="${i}" data-model="${liveModelIndex(i) ?? ''}" class="${liveModelIndex(i) !== null && getSelection() === liveModelIndex(i) ? 'row-sel' : ''}">
                <td><span id="lv-dot-${i}" class="sys-dot"></span></td>
                <td class="font-semibold">${esc(name)}</td>
                <td id="lv-state-${i}" class="text-muted">-</td>
                <td class="val" id="lv-pos-${i}">-</td>
                <td class="val" id="lv-vel-${i}">-</td>
                <td class="val" id="lv-err-${i}">-</td>
                <td>
                    <div class="flex gap-1 items-center">
                        <input class="mini" style="width:80px" type="number" step="any" id="lv-target-${i}" placeholder="deg">
                        <button class="btn btn-outline btn-sm" data-go="${i}">Go</button>
                        <button class="btn btn-outline btn-sm" data-jog="${i}" data-step="-${JOG_STEP_DEG}">-${JOG_STEP_DEG}&deg;</button>
                        <button class="btn btn-outline btn-sm" data-jog="${i}" data-step="${JOG_STEP_DEG}">+${JOG_STEP_DEG}&deg;</button>
                    </div>
                </td>
                <td>
                    <div class="flex gap-1">
                        <button class="btn btn-outline btn-sm" data-joint-cmd="enable" data-joint="${i}" title="Closed loop">On</button>
                        <button class="btn btn-outline btn-sm" data-joint-cmd="disable" data-joint="${i}" title="Idle">Off</button>
                        <button class="btn btn-outline btn-sm" data-joint-cmd="zero" data-joint="${i}" title="Current position becomes 0 (until restart)">Zero</button>
                    </div>
                </td>
            </tr>`);
        $('#lv-table').innerHTML = `
            <thead><tr><th></th><th>Joint</th><th>State</th><th>Position (&deg;)</th><th>Velocity (&deg;/s)</th><th>Error</th><th>Move</th><th></th></tr></thead>
            <tbody>${rows.join('') || `<tr><td colspan="8" class="text-muted">${boardReady() ? 'The board has no joints configured yet - use Setup.' : 'Connect a board running the DCLabRobot library.'}</td></tr>`}</tbody>`;
        updateLiveValues();
    }

    function updateLiveValues() {
        const joints = telemetry?.joints || [];
        liveJointNames().forEach((_, i) => {
            const t = joints[i];
            const dot = $(`#lv-dot-${i}`);
            if (!dot) return;
            if (!t || !boardReady()) {
                dot.className = 'sys-dot';
                return;
            }
            dot.className = `sys-dot ${t.fault ? 'warn' : t.online ? 'ok' : 'wait'}`;
            $(`#lv-state-${i}`).textContent = t.motor ? (ODRIVE_STATES[t.state] || `state ${t.state}`) : (t.online ? 'encoder ok' : 'encoder fault');
            $(`#lv-pos-${i}`).textContent = typeof t.pos === 'number' ? fmtNum(t.pos * RAD_TO_DEG, 2) : '-';
            $(`#lv-vel-${i}`).textContent = typeof t.vel === 'number' ? fmtNum(t.vel * RAD_TO_DEG, 1) : '-';
            const err = $(`#lv-err-${i}`);
            err.textContent = t.error ? `0x${Number(t.error).toString(16).toUpperCase()}` : '0';
            err.classList.toggle('text-red-500', !!t.error);
        });
    }

    function renderLiveStatus() {
        const robot = state.robot || {};
        const status = robot.status || {};
        const key = JSON.stringify([status, robot.faults?.length, robot.faults?.[0]?.time, boardReady()]);
        if (key === statusKey) return;
        statusKey = key;
        const chips = [];
        if (boardReady()) {
            chips.push(`<span class="chip">${status.en ? 'Motors armed by studio' : 'Motors not armed'}</span>`);
            if (status.can) {
                const bad = status.can.st !== 'running';
                chips.push(`<span class="chip ${bad ? 'chip-err' : ''}">CAN ${esc(status.can.st)} · tx ${status.can.tx} · rx ${status.can.rx} · dropped ${status.can.drop} · bus-off ${status.can.boff}</span>`);
            }
            const names = liveJointNames();
            (status.vbus || []).forEach((v, i) => {
                if (typeof v === 'number') chips.push(`<span class="chip">${esc(names[i] || `joint ${i + 1}`)} bus ${v.toFixed(1)} V</span>`);
            });
            if (robot.bad_frames) chips.push(`<span class="chip chip-err">${robot.bad_frames} corrupted frames</span>`);
        }
        $('#lv-status').innerHTML = chips.join('');
        const faults = robot.faults || [];
        $('#lv-faults').innerHTML = faults.length
            ? faults.slice(0, 10).map(f => `<div class="py-1 border-t border-slate-500/20"><span class="text-muted">${new Date(f.time * 1000).toLocaleTimeString()}</span> · <b>${esc(f.joint_name || 'board')}</b> · <span class="text-red-500">${esc(f.code)}</span> · ${esc(f.message)}</div>`).join('')
            : '<span class="text-muted">No faults.</span>';
    }

    // ------------------------------------------------------------ banner + pill
    function renderBanner() {
        const robot = state.robot || {};
        const device = state.device || {};
        const pill = $('#hc-lib-pill');
        const banner = $('#hc-banner');
        clearTimeout(detectTimer);

        if (device.state !== 'connected' && device.state !== 'connecting') {
            pill.className = 'pill pill-warn';
            pill.innerHTML = '<span class="dot"></span>No board';
            banner.innerHTML = `<div class="banner-note"><i data-lucide="info" class="w-4 h-4 mt-0.5 shrink-0"></i><span>No board connected. You can still prepare the configuration and generate the Arduino sketch. To control motors, upload a DCLabRobot sketch and connect above.</span></div>`;
        } else if (robot.restarting || device.state === 'connecting') {
            pill.className = 'pill pill-wait';
            pill.innerHTML = '<span class="dot"></span>Board restarting';
            banner.innerHTML = '<div class="banner-note"><i data-lucide="loader" class="w-4 h-4 mt-0.5 shrink-0"></i><span>The board is restarting to apply its configuration…</span></div>';
        } else if (!robot.detected) {
            const age = Date.now() / 1000 - (device.since || 0);
            pill.className = 'pill pill-wait';
            pill.innerHTML = '<span class="dot"></span>Looking for library';
            if (age > 3.5) {
                banner.innerHTML = `<div class="banner-warn" style="align-items:flex-start"><i data-lucide="alert-triangle" class="w-4 h-4 mt-0.5 shrink-0"></i><span>Connected, but the board does not answer as a DCLabRobot device. Download the Arduino library (.zip button below), install it with <i>Sketch &gt; Include Library &gt; Add .ZIP Library</i>, upload a sketch (see "Generate Arduino sketch"), and check the baud rate matches.</span></div>`;
            } else {
                banner.innerHTML = '';
                detectTimer = setTimeout(renderBanner, 3700 - age * 1000);
            }
        } else {
            const hello = robot.hello || {};
            const source = { web: 'hardware from the website', sketch: 'hardware declared in the sketch', none: 'no hardware configured yet' }[hello.src] || '';
            pill.className = `pill ${hello.ok === false ? 'pill-err' : 'pill-ok'}`;
            pill.innerHTML = `<span class="dot"></span>DCLabRobot ${esc(hello.ver || '')}`;
            const parts = [`<b>${esc(hello.chip || 'board')}</b> running DCLabRobot ${esc(hello.ver || '')}`, source, `${(hello.joints || []).length} joint(s)`];
            let html = `<div class="banner-ok"><i data-lucide="cpu" class="w-4 h-4 shrink-0"></i><span>${parts.filter(Boolean).join(' · ')}</span></div>`;
            if (draft && hello.chip && hello.chip !== draft.board) {
                html += `<div class="banner-warn mt-2"><i data-lucide="alert-triangle" class="w-4 h-4 shrink-0"></i><span>The connected chip is <b>${esc(hello.chip)}</b> but the setup is for <b>${esc(boardByKey(draft.board).label)}</b>. Pins are checked for the selected microcontroller.</span></div>`;
            }
            if (hello.err) {
                html += `<div class="banner-err mt-2"><i data-lucide="x-circle" class="w-4 h-4 mt-0.5 shrink-0"></i><span>Board reports: ${esc(hello.err)}</span></div>`;
            }
            banner.innerHTML = html;
        }
        refreshIcons();
    }

    // ------------------------------------------------------------ events
    root.addEventListener('input', ev => {
        const field = ev.target.dataset?.field;
        if (!field || ev.target.tagName === 'SELECT' || ev.target.type === 'checkbox') return;
        setField(field, ev.target, false);
        saveDraft();
        renderIssues();
    });

    root.addEventListener('change', ev => {
        const field = ev.target.dataset?.field;
        if (!field) return;
        const structural = setField(field, ev.target, true);
        saveDraft();
        if (structural) renderSetup();
        else if (field === 'can.xcvr' || field.startsWith('can.')) renderIssues();
        else renderIssues();
        if (field === 'link.baud' && sketchKind) renderSketch();
    });

    root.addEventListener('click', async ev => {
        const button = ev.target.closest('button');
        if (!button || button.disabled) return;

        if (button.dataset.tab) {
            tab = button.dataset.tab;
            root.querySelectorAll('[data-tab]').forEach(b => b.classList.toggle('active', b.dataset.tab === tab));
            $('#hc-setup').classList.toggle('hidden', tab !== 'setup');
            $('#hc-live').classList.toggle('hidden', tab !== 'live');
            if (tab === 'live') {
                liveKey = '';
                statusKey = null;
                renderLiveTable();
                renderLiveStatus();
            }
            refreshIcons();
            return;
        }
        if (button.dataset.remove !== undefined) {
            draft.joints.splice(Number(button.dataset.remove), 1);
            saveDraft();
            renderSetup();
            return;
        }
        if (button.dataset.sketch) {
            sketchKind = button.dataset.sketch;
            renderSketch();
            return;
        }
        if (button.dataset.go !== undefined) {
            const index = Number(button.dataset.go);
            selectLive(index);
            const deg = parseFloat($(`#lv-target-${index}`).value);
            if (!Number.isFinite(deg)) {
                showMessage('error', 'Type a target angle in degrees first.', '#lv-message');
                return;
            }
            await run('Moving', () => socket.request('robot.command', { cmd: 'position', joint: index, value: deg / RAD_TO_DEG }), '#lv-message');
            return;
        }
        if (button.dataset.jog !== undefined) {
            const index = Number(button.dataset.jog);
            selectLive(index);
            const current = telemetry?.joints?.[index]?.pos;
            if (typeof current !== 'number') {
                showMessage('error', 'No position feedback from that joint yet.', '#lv-message');
                return;
            }
            const target = current * RAD_TO_DEG + Number(button.dataset.step);
            $(`#lv-target-${index}`).value = target.toFixed(1);
            await run('Moving', () => socket.request('robot.command', { cmd: 'position', joint: index, value: target / RAD_TO_DEG }), '#lv-message');
            return;
        }
        if (button.dataset.jointCmd) {
            const index = Number(button.dataset.joint);
            selectLive(index);
            const reply = await run('Sending', () => socket.request('robot.command', { cmd: button.dataset.jointCmd, joint: index }), '#lv-message');
            if (reply && button.dataset.jointCmd === 'zero') showMessage('ok', 'Joint zeroed (kept until the board restarts).', '#lv-message');
            return;
        }

        switch (button.id) {
            case 'hc-add': {
                const linked = new Set(draft.joints.map(j => j.model).filter(m => typeof m === 'number'));
                const usedNodes = new Set(draft.joints.filter(j => j.driver === 'odrive_can').map(j => Number(j.node)));
                const modelCount = getModel()?.joints?.length || 0;
                let free = null;
                for (let m = 0; m < modelCount && free === null; m++) {
                    if (!linked.has(m)) free = m;
                }
                const joint = newJoint(draft.joints.length);
                joint.model = free;
                joint.node = 0;
                while (usedNodes.has(joint.node) && joint.node < 63) joint.node += 1;
                draft.joints.push(joint);
                saveDraft();
                renderSetup();
                if (free !== null) {
                    announceAdded(free, 'hardware');
                    selectJoint(free, 'hardware');
                    highlightRows(free);
                } else {
                    showMessage('info', `Added "${joint.name}". Every model joint already has hardware - add a joint in Robot model, then pick it in the "Model joint" column.`);
                }
                break;
            }
            case 'hc-model': {
                const names = robotJointNames().map(sanitizeName);
                if (!names.length) {
                    showMessage('error', 'Set up the robot in the Robot model panel first.');
                    break;
                }
                draft.joints = names.map((name, i) => ({ ...(draft.joints.find(j => j.model === i) || newJoint(i)), name, model: i }));
                saveDraft();
                renderSetup();
                showMessage('info', `Joints named after the ${names.length} joints of the Robot model panel.`);
                break;
            }
            case 'hc-scan-btn': {
                const reply = await run('Scanning CAN bus', () => socket.request('robot.scan'));
                if (!reply) break;
                scanResult = reply;
                renderScan();
                break;
            }
            case 'hc-send': {
                const reply = await run('Sending configuration', () => socket.request('robot.config.apply', { config: toDeviceConfig(draft) }, 8000));
                if (reply) showMessage('ok', 'Sent. The board checked and saved the configuration and is restarting to apply it.');
                break;
            }
            case 'hc-read': {
                if (!state.robot?.config) break;
                draft = fromDeviceConfig(state.robot.config, draft);
                saveDraft();
                renderSetup();
                showMessage('ok', `Loaded the configuration stored on the board (${state.robot.config_source === 'sketch' ? 'from its sketch' : 'from the website'}).`);
                break;
            }
            case 'hc-clear': {
                if (!confirm('Erase the hardware configuration stored on the board? Motors stop and the board restarts.')) break;
                const reply = await run('Erasing', () => socket.request('robot.config.clear', {}, 8000));
                if (reply) showMessage('ok', 'Board configuration erased. The board is restarting.');
                break;
            }
            case 'hc-sketch-btn':
                sketchKind = sketchKind ? null : (state.robot?.hello?.src === 'web' ? 'web' : 'generated');
                renderSketch();
                break;
            case 'hc-copy':
                try {
                    await navigator.clipboard.writeText($('#hc-code').textContent);
                    showMessage('ok', 'Sketch copied. Paste it into a new Arduino IDE sketch.');
                } catch {
                    showMessage('error', 'Copy failed - select the code and press Ctrl+C.');
                }
                break;
            case 'hc-save-ino': {
                const blob = new Blob([$('#hc-code').textContent], { type: 'text/plain' });
                const link = document.createElement('a');
                link.href = URL.createObjectURL(blob);
                link.download = 'dclab_robot.ino';
                link.click();
                URL.revokeObjectURL(link.href);
                showMessage('info', 'Saved dclab_robot.ino - the Arduino IDE will offer to put it in a folder named dclab_robot.');
                break;
            }
            case 'lv-enable':
                await run('Enabling', () => socket.request('robot.command', { cmd: 'enable' }), '#lv-message');
                break;
            case 'lv-disable':
                await run('Disabling', () => socket.request('robot.command', { cmd: 'disable' }), '#lv-message');
                break;
            case 'lv-clear':
                await run('Clearing faults', () => socket.request('robot.command', { cmd: 'clear_fault' }), '#lv-message');
                break;
            case 'lv-stop':
                stopAll();
                break;
            default:
                break;
        }
    });

    // ------------------------------------------------------------ joint selection (shared with Robot model)
    // Selection is shared as the Robot model joint index; rows carry it in data-model
    function highlightRows(modelIndex) {
        root.querySelectorAll('tr[data-row]').forEach(tr => {
            tr.classList.toggle('row-sel', tr.dataset.model !== '' && tr.dataset.model !== undefined && Number(tr.dataset.model) === modelIndex);
        });
    }

    function selectLive(k) {
        const modelIndex = liveModelIndex(k);
        if (modelIndex === null) return;
        highlightRows(modelIndex);
        selectJoint(modelIndex, 'hardware');
    }

    function selectFromRow(ev) {
        const row = ev.target.closest('tr[data-row]');
        if (!row) return;
        if (row.dataset.model === '' || row.dataset.model === undefined) {
            root.querySelectorAll('tr[data-row]').forEach(tr => tr.classList.toggle('row-sel', tr === row));
            return;
        }
        const index = Number(row.dataset.model);
        if (row.classList.contains('row-sel') && index === getSelection()) return;
        highlightRows(index);
        selectJoint(index, 'hardware');
    }
    root.addEventListener('focusin', selectFromRow);
    root.addEventListener('pointerdown', selectFromRow);

    onSelect(({ index, source }) => {
        if (source !== 'hardware') highlightRows(index);
    });

    onApplyJoints(({ names }) => {
        ensureDraft();
        draft.joints = names.map((name, i) => ({ ...(draft.joints.find(j => j.model === i) || newJoint(i)), name: sanitizeName(name), model: i }));
        saveDraft();
        renderSetup();
        tab = 'setup';
        root.querySelectorAll('[data-tab]').forEach(b => b.classList.toggle('active', b.dataset.tab === tab));
        $('#hc-setup').classList.remove('hidden');
        $('#hc-live').classList.add('hidden');
        showMessage('ok', `Hardware control now has the ${names.length} joints of the robot model. Set each one's driver, CAN ID and encoder.`);
    });

    let modelKey = '';
    onModel(model => {
        if (draftIsAuto && ensureDraft()) {
            renderSetup();
            return;
        }
        const key = (model?.joints || []).map(j => j.name).join('|');
        if (key !== modelKey && draft) {
            modelKey = key;
            renderSetup();   // refresh the "Model joint" choices
        }
    });

    onModelJointRemoved(({ index }) => {
        if (!draft) return;
        draft.joints.forEach(j => {
            if (j.model === index) j.model = null;
            else if (typeof j.model === 'number' && j.model > index) j.model -= 1;
        });
        saveDraft();
        renderSetup();
    });

    $('#lv-rate').addEventListener('change', ev => {
        run('Setting rate', () => socket.request('robot.telemetry_rate', { hz: Number(ev.target.value) }), '#lv-message');
    });

    function stopAll() {
        socket.request('robot.command', { cmd: 'stop' })
            .then(() => showMessage('ok', 'STOP sent: all axes idle.', '#lv-message'))
            .catch(err => showMessage('error', `STOP failed: ${err.message}. Cut motor power if needed.`, '#lv-message'));
    }

    document.addEventListener('keydown', ev => {
        if (ev.key === 'Escape' && tab === 'live' && !root.closest('.hidden') && boardReady()) stopAll();
    });

    function renderScan() {
        if (!scanResult) {
            $('#hc-scan').innerHTML = '';
            return;
        }
        if (!scanResult.can) {
            $('#hc-scan').innerHTML = `<div class="banner-note"><i data-lucide="info" class="w-4 h-4 mt-0.5 shrink-0"></i><span>${esc(scanResult.msg || 'CAN is not running on the board.')} Send a configuration with at least one CAN motor first.</span></div>`;
        } else if (!scanResult.nodes?.length) {
            $('#hc-scan').innerHTML = '<div class="banner-warn"><i data-lucide="alert-triangle" class="w-4 h-4 shrink-0"></i><span>No ODrive heartbeat heard. Check power, CANH/CANL, 120 &Omega; termination and that the bit rate matches the ODrives.</span></div>';
        } else {
            const configured = new Set(draft.joints.filter(j => j.driver === 'odrive_can').map(j => Number(j.node)));
            const chips = scanResult.nodes.map(n => `<span class="chip ${configured.has(n.id) ? '' : 'chip-warn'}">ID ${n.id} · ${esc(ODRIVE_STATES[n.st] || `state ${n.st}`)}${n.err ? ` · error 0x${n.err.toString(16)}` : ''}${configured.has(n.id) ? '' : ' · not assigned'}</span>`);
            const heard = new Set(scanResult.nodes.map(n => n.id));
            const missing = [...configured].filter(id => !heard.has(id));
            $('#hc-scan').innerHTML = `<div class="flex flex-wrap gap-2 items-center"><span class="text-xs text-muted">Heard on the bus:</span>${chips.join('')}</div>` +
                (missing.length ? `<p class="mt-2 text-xs text-red-500">Configured but not heard: CAN ID ${missing.join(', ')}.</p>` : '');
        }
        refreshIcons();
    }

    socket.on('robot.telemetry', payload => {
        telemetry = payload;
        if (tab === 'live') updateLiveValues();
    });

    // ------------------------------------------------------------ public
    function update(next) {
        state = next;
        if (ensureDraft()) renderSetup();
        renderBanner();
        renderButtons();
        if (tab === 'live') {
            renderLiveTable();
            renderLiveStatus();
            updateLiveValues();
        }
    }

    renderSetup();
    renderBanner();
    return { update };
}
