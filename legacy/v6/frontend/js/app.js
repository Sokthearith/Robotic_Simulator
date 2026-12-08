// DC_LAB Robotic Studio - start screen controller.
// Wires the WebSocket to the store and switches between #/start and #/hardware.

import { StudioSocket } from './ws-client.js';
import { createStore, initialState, LOG_LIMIT } from './session-store.js';
import { mountStartView } from './views/start-view.js';
import { mountHardwareView } from './views/hardware-view.js';
import { refreshIcons } from './util.js';

const store = createStore(initialState);
const wsUrl = `${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`;
const socket = new StudioSocket(wsUrl);

// ---------------------------------------------------------------- views
const views = {
    start: { el: document.getElementById('view-start') },
    hardware: { el: document.getElementById('view-hardware') },
};
views.start.api = mountStartView(views.start.el, store, socket);
views.hardware.api = mountHardwareView(views.hardware.el, store, socket);

function route() {
    const name = location.hash === '#/hardware' ? 'hardware' : 'start';
    for (const [key, view] of Object.entries(views)) {
        view.el.classList.toggle('hidden', key !== name);
    }
    // The hardware page holds two wide panels side by side
    document.querySelector('main').classList.toggle('main-wide', name === 'hardware');
    views[name].api.onShow?.();
    window.scrollTo({ top: 0 });
    refreshIcons();
}
window.addEventListener('hashchange', route);

// ------------------------------------------------------------- backend events
socket.on('socket.status', ({ status }) => {
    store.set({ socket: status });
    if (status !== 'open') store.set({ portsLoaded: false });
});
socket.on('server.info', info => store.set({ info }));
socket.on('session.state', session => store.set({ session }));
socket.on('ports.result', ({ ports }) => store.set({ ports, portsLoaded: true }));
socket.on('ports.changed', ({ ports }) => store.set({ ports, portsLoaded: true }));
socket.on('device.state', device => store.set(s => ({
    device,
    lastError: device.state === 'connecting' ? null : s.lastError,
})));
socket.on('device.log', ({ lines, history, bytes_rx }) => store.set(s => {
    const base = history ? [] : s.log;
    const device = bytes_rx != null ? { ...s.device, bytes_rx } : s.device;
    return { log: base.concat(lines).slice(-LOG_LIMIT), device };
}));
socket.on('robot.state', robot => store.set({ robot }));
socket.on('server.info', () => {
    if (location.hash === '#/hardware') views.hardware.api.refreshPorts();
});

// --------------------------------------------------------------- top bar
const backendPill = document.getElementById('backend-pill');
const backendText = document.getElementById('backend-pill-text');
const offlineBanner = document.getElementById('offline-banner');

store.subscribe(state => {
    const online = state.socket === 'open';
    backendPill.className = `pill ${online ? 'pill-ok' : state.socket === 'closed' ? 'pill-err' : 'pill-wait'}`;
    backendText.textContent = online ? 'Backend online' : state.socket === 'closed' ? 'Backend offline' : 'Connecting…';
    offlineBanner.classList.toggle('hidden', state.socket !== 'closed');
    views.start.api.update(state);
    views.hardware.api.update(state);
});

// ----------------------------------------------------------------- theme
const themeBtn = document.getElementById('btn-theme');
function applyTheme(dark) {
    document.documentElement.classList.toggle('dark', dark);
    document.documentElement.classList.toggle('light', !dark);
    document.getElementById('theme-icon').innerHTML = dark
        ? '<i data-lucide="sun" class="w-4 h-4 text-amber-500"></i>'
        : '<i data-lucide="moon" class="w-4 h-4 text-indigo-600"></i>';
    localStorage.setItem('dclab-theme', dark ? 'dark' : 'light');
    refreshIcons();
}
themeBtn.addEventListener('click', () => applyTheme(!document.documentElement.classList.contains('dark')));
applyTheme(localStorage.getItem('dclab-theme') !== 'light');

// ----------------------------------------------------------------- start
socket.connect();
route();
