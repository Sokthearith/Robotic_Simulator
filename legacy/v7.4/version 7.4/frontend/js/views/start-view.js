// Start screen: two independent workspaces (Simulation / Hardware) + system strip.

import { esc, deviceSummary, openSimulator } from '../util.js';

export function mountStartView(root, store, socket) {
    root.innerHTML = `
    <div class="fade-in">
        <div class="pt-10 pb-8">
            <h1 class="text-4xl md:text-5xl font-extrabold tracking-tight">DC_LAB Robotic Studio</h1>
            <p class="mt-3 text-base text-muted">Design, visualize, simulate and control your robots.</p>
        </div>

        <div class="grid md:grid-cols-2 gap-5">
            <!-- Simulation -->
            <article class="panel mode-card p-4 flex flex-col">
                <div class="card-art"><img src="/static/assets/sim-mode.svg" alt="Robot simulation workspace"></div>
                <div class="px-1 pt-4 flex flex-col flex-1">
                    <h2 class="text-lg font-bold">Simulation mode</h2>
                    <div class="mt-2"><span class="pill pill-ok">No hardware required</span></div>
                    <p class="mt-3 text-sm text-muted">Build and customise robots (joints, modules, end effectors, mounts, paint), test FK/IK and move the robot virtually.</p>

                    <div class="mt-4">
                        <span class="field-label">Robot model</span>
                        <div id="robot-choices" class="segmented flex-wrap"></div>
                    </div>

                    <div class="mt-auto pt-5 flex flex-col gap-2">
                        <a href="#/builder" id="btn-open-builder" class="btn btn-blue">
                            <i data-lucide="sparkles" class="w-4 h-4"></i> Robot Builder <span class="soon" style="background:rgba(255,255,255,.22)">new</span>
                        </a>
                        <a href="#/sim2" id="btn-open-sim2" class="btn btn-primary">
                            <i data-lucide="boxes" class="w-4 h-4"></i> Open Simulation 2.0
                        </a>
                        <button id="btn-open-sim" class="btn btn-outline">
                            <i data-lucide="box" class="w-4 h-4"></i> Classic simulator (v4)
                        </button>
                    </div>
                </div>
            </article>

            <!-- Hardware -->
            <article class="panel mode-card p-4 flex flex-col">
                <div class="card-art"><img src="/static/assets/hw-mode.svg" alt="Controller board connected over USB"></div>
                <div class="px-1 pt-4 flex flex-col flex-1">
                    <h2 class="text-lg font-bold">Hardware mode</h2>
                    <div class="mt-2"><span class="pill pill-info">Physical robot</span></div>
                    <p class="mt-3 text-sm text-muted">Connect to a microcontroller over USB Serial. Works with any controller that exposes a COM port - ESP32, STM32, Arduino, RP2040 or your own board.</p>

                    <div class="mt-4 subtle-box px-4 py-3 flex items-center justify-between gap-3">
                        <span class="text-sm text-muted">Device</span>
                        <span id="hw-card-status" class="pill pill-warn"><span class="dot"></span>Not connected</span>
                    </div>

                    <div class="mt-auto pt-5">
                        <button id="btn-hw" class="btn btn-outline">
                            <i data-lucide="usb" class="w-4 h-4"></i> <span id="btn-hw-label">Connect hardware</span>
                        </button>
                    </div>
                </div>
            </article>
        </div>

        <!-- System strip -->
        <div class="panel mt-5 px-5 py-4 flex flex-wrap items-center gap-x-8 gap-y-3">
            <div class="sys-item"><span id="sys-backend" class="sys-dot wait"></span><span>Studio backend</span></div>
            <div class="sys-item"><span id="sys-kin" class="sys-dot wait"></span><span>Kinematics engine</span></div>
            <div class="sys-item"><span id="sys-serial" class="sys-dot wait"></span><span id="sys-serial-text">Serial driver</span></div>
            <div class="sys-item text-muted ml-auto"><span id="sys-version">-</span></div>
        </div>
        <p class="mt-3 text-xs text-muted">
            Hardware is optional. Simulation never needs a device, and a connection made here stays open while you work in the simulator.
        </p>
    </div>`;

    const $ = sel => root.querySelector(sel);
    let robotsKey = '';

    $('#btn-open-sim').addEventListener('click', () => openSimulator(store.get()));
    $('#btn-hw').addEventListener('click', () => { window.location.hash = '#/hardware'; });

    function renderRobots(state) {
        const robots = state.info?.robots || [];
        const key = robots.map(r => r.key).join('|');
        if (key !== robotsKey) {
            robotsKey = key;
            const box = $('#robot-choices');
            box.innerHTML = robots.map(r => `
                <button class="seg-btn" data-robot="${esc(r.key)}" title="${esc(r.joints.join(', '))}">
                    ${esc(r.name)} <span class="text-[10px] opacity-70">${r.dof}-axis</span>
                </button>`).join('');
            box.querySelectorAll('[data-robot]').forEach(btn => {
                btn.addEventListener('click', () => {
                    store.set(s => ({ session: { ...s.session, robot_type: btn.dataset.robot } }));
                    socket.request('session.set', { robot_type: btn.dataset.robot }).catch(() => {});
                });
            });
        }
        root.querySelectorAll('[data-robot]').forEach(btn => {
            btn.classList.toggle('active', btn.dataset.robot === state.session.robot_type);
        });
    }

    function update(state) {
        renderRobots(state);
        const online = state.socket === 'open' && state.info;
        $('#btn-open-sim').disabled = !online;

        const dev = deviceSummary(state.device);
        const status = $('#hw-card-status');
        status.className = `pill ${dev.pill}`;
        status.innerHTML = `<span class="dot"></span>${esc(dev.short)}`;
        $('#btn-hw-label').textContent = state.device.state === 'connected' ? 'Manage connection' : 'Connect hardware';

        $('#sys-backend').className = `sys-dot ${state.socket === 'open' ? 'ok' : state.socket === 'closed' ? 'warn' : 'wait'}`;
        $('#sys-kin').className = `sys-dot ${online && state.info.capabilities.simulation ? 'ok' : online ? 'warn' : 'wait'}`;
        const serialOk = online && state.info.capabilities.serial;
        $('#sys-serial').className = `sys-dot ${!online ? 'wait' : serialOk ? 'ok' : 'warn'}`;
        $('#sys-serial-text').textContent = !online || serialOk ? 'Serial driver' : 'Serial driver missing (pip install pyserial)';
        $('#sys-version').textContent = state.info ? `v${state.info.version} · protocol ${state.info.protocol} · Python ${state.info.python}` : '-';
    }

    return { update };
}
