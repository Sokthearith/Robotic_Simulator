// Hardware connection workspace: transport choice, port discovery, baud, connect.
// Nothing here is specific to a microcontroller family - the backend only reports
// a display hint (e.g. "STM32 USB Virtual COM Port") next to each port.

import { esc, deviceSummary, openSimulator, formatBytes, refreshIcons } from '../util.js';
import { mountHardwareControl } from './hardware-control.js';
import { mountRobotModel } from './robot-model.js';
import { makeCollapsible, setAllCollapsed, refreshSummaries } from '../collapsible.js';
import { getModel } from '../joint-bus.js';

const PANEL_KEYS = ['hw-connection', 'hw-log', 'hw-workspace', 'hw-control', 'hw-model'];

const BAUD_RATES = [9600, 19200, 38400, 57600, 115200, 230400, 250000, 460800, 500000, 921600, 1000000, 2000000];

export function mountHardwareView(root, store, socket) {
    root.innerHTML = `
    <div class="fade-in pt-8">
        <a href="#/start" class="inline-flex items-center gap-2 text-sm text-muted hover:text-blue-500 transition">
            <i data-lucide="arrow-left" class="w-4 h-4"></i> Back to start
        </a>
        <div class="flex flex-wrap items-end justify-between gap-3 mt-3">
            <div>
                <h1 class="text-3xl font-extrabold tracking-tight">Hardware connection</h1>
                <p class="mt-2 text-sm text-muted">Optional. Connect a controller now or later - your robot model and simulation stay the same. Click a panel title to open or close it.</p>
            </div>
            <div class="flex gap-2">
                <button id="hw-open-all" class="btn btn-outline btn-sm" title="Open every panel"><i data-lucide="chevrons-down" class="w-4 h-4"></i> Open all</button>
                <button id="hw-close-all" class="btn btn-outline btn-sm" title="Close every panel (titles stay)"><i data-lucide="chevrons-up" class="w-4 h-4"></i> Close all</button>
            </div>
        </div>

        <div class="grid lg:grid-cols-5 gap-5 mt-6">
            <!-- Connection panel -->
            <section class="panel p-6 lg:col-span-3" id="hw-conn-panel">
                <div class="flex items-center justify-between">
                    <h2 class="text-base font-bold">Hardware connection</h2>
                    <span id="hw-pill" class="pill pill-warn"><span class="dot"></span>Disconnected</span>
                </div>

                <div class="mt-5">
                    <span class="field-label">Connection type</span>
                    <div class="segmented">
                        <button class="seg-btn active" data-transport="serial"><i data-lucide="usb" class="w-3.5 h-3.5"></i> USB Serial</button>
                        <button class="seg-btn" data-transport="network" disabled title="Planned: TCP/UDP for networked controllers">
                            <i data-lucide="wifi" class="w-3.5 h-3.5"></i> Network <span class="soon">Soon</span>
                        </button>
                    </div>
                </div>

                <div id="serial-missing" class="hidden mt-5 banner-err">
                    <i data-lucide="alert-triangle" class="w-4 h-4 mt-0.5 shrink-0"></i>
                    <span>The serial driver is not installed. Run <code>pip install pyserial</code> and restart the studio. Simulation keeps working without it.</span>
                </div>

                <div class="mt-5">
                    <span class="field-label">Available serial ports</span>
                    <div class="flex gap-3">
                        <div class="select-wrap">
                            <select id="port-select"><option value="">Select a COM port</option></select>
                            <i data-lucide="chevron-down" class="chev w-4 h-4"></i>
                        </div>
                        <button id="btn-refresh" class="icon-btn" style="width:46px;height:46px" title="Refresh port list">
                            <span id="refresh-icon"><i data-lucide="refresh-cw" class="w-4 h-4"></i></span>
                        </button>
                    </div>
                    <p id="port-hint" class="mt-2 text-xs text-muted">Looking for serial ports…</p>
                </div>

                <div class="mt-5">
                    <span class="field-label">Baud rate</span>
                    <div class="flex gap-3">
                        <div class="select-wrap">
                            <select id="baud-select">
                                ${BAUD_RATES.map(b => `<option value="${b}" ${b === 115200 ? 'selected' : ''}>${b}</option>`).join('')}
                                <option value="custom">Custom…</option>
                            </select>
                            <i data-lucide="chevron-down" class="chev w-4 h-4"></i>
                        </div>
                        <input id="baud-custom" class="text-input hidden" style="max-width:160px" type="number" min="300" max="4000000" placeholder="e.g. 74880">
                    </div>
                </div>

                <div id="hw-error" class="hidden mt-5 banner-err">
                    <i data-lucide="x-circle" class="w-4 h-4 mt-0.5 shrink-0"></i><span id="hw-error-text"></span>
                </div>

                <div class="mt-6">
                    <button id="btn-connect" class="btn btn-blue" disabled>
                        <i data-lucide="plug" class="w-4 h-4"></i> <span id="btn-connect-label">Connect to robot</span>
                    </button>
                </div>

                <div class="mt-6 pt-4 border-t border-slate-500/20">
                    <div class="status-row"><span class="k">Device status</span><span id="st-state" class="v">Not connected</span></div>
                    <div class="status-row"><span class="k">Port</span><span id="st-port" class="v">-</span></div>
                    <div class="status-row"><span class="k">Baud rate</span><span id="st-baud" class="v">-</span></div>
                    <div class="status-row"><span class="k">Detected interface</span><span id="st-hint" class="v">-</span></div>
                    <div class="status-row"><span class="k">USB ID (VID:PID)</span><span id="st-usb" class="v">-</span></div>
                    <div class="status-row"><span class="k">Data received</span><span id="st-rx" class="v">0 B</span></div>
                </div>
            </section>

            <!-- Right column -->
            <section class="lg:col-span-2 flex flex-col gap-5">
                <div class="panel p-6" id="hw-log-panel">
                    <div class="flex items-center justify-between">
                        <h2 class="text-base font-bold">Incoming data</h2>
                        <button id="btn-clear-log" class="text-xs text-muted hover:text-blue-500">Clear</button>
                    </div>
                    <p class="mt-1 text-xs text-muted">Text from the device - confirms the link works. DCLabRobot protocol frames are handled in Hardware control below.</p>
                    <div id="log" class="log-box mt-3"></div>
                </div>

                <div class="panel p-6" id="hw-ws-panel">
                    <h2 class="text-base font-bold">Workspace</h2>
                    <p class="mt-1 text-sm text-muted">Open the simulator with <span id="ws-robot" class="font-semibold">your robot model</span>. The device link stays open in the backend while you work.</p>
                    <div class="mt-4 flex flex-col gap-3">
                        <button id="btn-workspace" class="btn btn-primary"><i data-lucide="box" class="w-4 h-4"></i> <span id="btn-workspace-label">Open simulator</span></button>
                    </div>
                    <div class="mt-4 banner-note">
                        <i data-lucide="info" class="w-4 h-4 mt-0.5 shrink-0"></i>
                        <span>Motors and encoders are set up in <b>Hardware control</b> below. Boards without the DCLabRobot library still work here as a serial monitor.</span>
                    </div>
                </div>
            </section>
        </div>

        <div class="hw-split mt-5">
            <div id="hw-control-root" class="min-w-0"></div>
            <div id="hw-model-root" class="min-w-0"></div>
        </div>
    </div>`;

    const $ = sel => root.querySelector(sel);
    const control = mountHardwareControl(root.querySelector('#hw-control-root'), store, socket);
    const robotModel = mountRobotModel(root.querySelector('#hw-model-root'), store, socket);

    // ------------------------------------------------------------ open / close panels
    makeCollapsible($('#hw-conn-panel'), 'hw-connection', { summary: () => deviceSummary(store.get().device).short });
    makeCollapsible($('#hw-log-panel'), 'hw-log', { summary: () => `${store.get().log.length} lines` });
    makeCollapsible($('#hw-ws-panel'), 'hw-workspace');
    makeCollapsible($('#hw-control-root > section.panel'), 'hw-control', { summary: () => $('#hc-lib-pill')?.textContent.trim() || '' });
    makeCollapsible($('#hw-model-root > section.panel'), 'hw-model', {
        summary: () => {
            const model = getModel();
            return model ? `${model.name} · ${model.joints.length} joints` : '';
        },
        onToggle: open => {
            if (open) robotModel.onShow();
        },
    });
    $('#hw-open-all').addEventListener('click', () => setAllCollapsed(PANEL_KEYS, false));
    $('#hw-close-all').addEventListener('click', () => setAllCollapsed(PANEL_KEYS, true));
    const portSelect = $('#port-select');
    const baudSelect = $('#baud-select');
    const baudCustom = $('#baud-custom');
    let selectedPort = '';
    let portsKey = null;
    let renderedLogLength = '';

    function chosenBaud() {
        return baudSelect.value === 'custom' ? parseInt(baudCustom.value, 10) : parseInt(baudSelect.value, 10);
    }

    async function refreshPorts() {
        store.set({ portsLoading: true });
        try {
            const res = await socket.request('ports.list');
            store.set({ ports: res.ports, portsLoaded: true });
        } catch (err) {
            store.set({ lastError: err.message });
        } finally {
            store.set({ portsLoading: false });
        }
    }

    portSelect.addEventListener('change', () => {
        selectedPort = portSelect.value;
        update(store.get());
    });
    baudSelect.addEventListener('change', () => {
        baudCustom.classList.toggle('hidden', baudSelect.value !== 'custom');
        if (baudSelect.value === 'custom') baudCustom.focus();
        update(store.get());
    });
    baudCustom.addEventListener('input', () => update(store.get()));
    $('#btn-refresh').addEventListener('click', refreshPorts);
    $('#btn-clear-log').addEventListener('click', () => store.set({ log: [] }));
    $('#btn-workspace').addEventListener('click', () => openSimulator(store.get()));

    $('#btn-connect').addEventListener('click', async () => {
        const state = store.get();
        store.set({ lastError: null });
        try {
            if (state.device.state === 'connected') {
                await socket.request('device.disconnect');
            } else {
                await socket.request('device.connect', { transport: 'serial', port: selectedPort, baud: chosenBaud() });
            }
        } catch (err) {
            store.set({ lastError: err.message });
        }
    });

    function renderPorts(state) {
        const key = JSON.stringify([state.ports.map(p => [p.port, p.description, p.hint]), state.device.state, state.device.port]);
        if (key === portsKey) return;
        portsKey = key;
        if (selectedPort && !state.ports.some(p => p.port === selectedPort) && state.device.port !== selectedPort) {
            selectedPort = '';
        }
        if (!selectedPort && state.device.port && ['connected', 'connecting'].includes(state.device.state)) {
            selectedPort = state.device.port;
        }
        if (!selectedPort) {
            const usb = state.ports.filter(p => p.usb);
            if (usb.length === 1) selectedPort = usb[0].port;   // one USB device plugged in: preselect it
        }
        const options = state.ports.map(p => {
            const label = p.description && p.description !== p.port ? `${p.port} - ${p.description}` : p.port;
            return `<option value="${esc(p.port)}">${esc(label)}</option>`;
        });
        if (selectedPort && !state.ports.some(p => p.port === selectedPort)) {
            options.unshift(`<option value="${esc(selectedPort)}">${esc(selectedPort)} (in use)</option>`);
        }
        portSelect.innerHTML = `<option value="">${state.ports.length ? 'Select a COM port' : 'No serial ports found'}</option>` + options.join('');
        portSelect.value = selectedPort;
    }

    function renderLog(state) {
        const logKey = `${state.log.length}|${state.device.state}`;
        if (logKey === renderedLogLength) return;
        renderedLogLength = logKey;
        const box = $('#log');
        const nearBottom = box.scrollTop + box.clientHeight >= box.scrollHeight - 20;
        box.textContent = state.log.length ? state.log.join('\n') : (state.device.state === 'connected' ? 'Waiting for data…' : 'Not connected.');
        if (nearBottom) box.scrollTop = box.scrollHeight;
    }

    function update(state) {
        const online = state.socket === 'open' && !!state.info;
        const serialOk = online && state.info.capabilities.serial;
        const dev = state.device || {};
        const busy = dev.state === 'connecting';
        const linked = dev.state === 'connected';

        $('#serial-missing').classList.toggle('hidden', !online || serialOk);
        renderPorts(state);

        const lock = !serialOk || busy || linked;
        portSelect.disabled = lock;
        baudSelect.disabled = lock;
        baudCustom.disabled = lock;
        $('#btn-refresh').disabled = !serialOk || state.portsLoading;
        $('#refresh-icon').classList.toggle('spin', !!state.portsLoading);

        const info = state.ports.find(p => p.port === selectedPort);
        const hint = $('#port-hint');
        if (!online) hint.textContent = 'Waiting for the studio backend…';
        else if (!serialOk) hint.textContent = 'Serial driver unavailable.';
        else if (!state.portsLoaded) hint.textContent = 'Looking for serial ports…';
        else if (!state.ports.length) hint.textContent = 'No serial ports detected. Plug in your controller - the list updates automatically.';
        else if (info) hint.textContent = [info.hint || 'Serial device', info.manufacturer, info.vid ? `USB ${info.vid}:${info.pid}` : null].filter(Boolean).join(' · ');
        else hint.textContent = `${state.ports.length} port${state.ports.length > 1 ? 's' : ''} found. Pick the one your controller is on.`;

        const baud = chosenBaud();
        const baudOk = Number.isFinite(baud) && baud >= 300 && baud <= 4000000;
        const btn = $('#btn-connect');
        btn.className = `btn ${linked ? 'btn-danger' : 'btn-blue'}`;
        btn.disabled = !online || !serialOk || busy || (!linked && (!selectedPort || !baudOk));
        $('#btn-connect-label').textContent = linked ? 'Disconnect' : busy ? 'Connecting…' : 'Connect to robot';

        const sum = deviceSummary(dev);
        const pill = $('#hw-pill');
        pill.className = `pill ${sum.pill}`;
        pill.innerHTML = `<span class="dot"></span>${esc(linked ? 'Connected' : sum.short)}`;

        const errText = state.lastError || (dev.state === 'error' ? dev.error : null);
        $('#hw-error').classList.toggle('hidden', !errText);
        $('#hw-error-text').textContent = errText || '';

        const active = ['connecting', 'connected', 'error'].includes(dev.state);
        const d = active ? (dev.device || {}) : {};
        $('#st-state').textContent = sum.long;
        $('#st-port').textContent = active && dev.port ? dev.port : '-';
        $('#st-baud').textContent = active && dev.baud ? dev.baud : '-';
        $('#st-hint').textContent = d.hint || d.description || '-';
        $('#st-usb').textContent = d.vid ? `${d.vid}:${d.pid}` : '-';
        $('#st-rx').textContent = active ? formatBytes(dev.bytes_rx || 0) : '-';

        const robot = (state.info?.robots || []).find(r => r.key === state.session.robot_type);
        $('#ws-robot').textContent = robot ? robot.name : 'your robot model';
        $('#btn-workspace').disabled = !online;
        $('#btn-workspace-label').textContent = linked ? 'Open workspace (device connected)' : 'Open simulator';

        renderLog(state);
        control.update(state);
        robotModel.update(state);
        refreshSummaries();
    }

    return {
        update,
        onShow() {
            robotModel.onShow();
            if (store.get().socket === 'open' && !store.get().portsLoaded) refreshPorts();
            refreshIcons();
        },
        refreshPorts,
    };
}
