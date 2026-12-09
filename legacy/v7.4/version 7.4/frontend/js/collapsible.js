// Open / close panels: the panel header (the child holding its <h2>) stays visible, everything
// else hides. The state of each panel is remembered (localStorage).
//
//   makeCollapsible(panelElement, 'hw-connection', { summary: () => 'Connected · COM5' });
//   setAllCollapsed(['hw-connection', ...], true);

import { refreshIcons } from './util.js';

const STORAGE_KEY = 'dclab-collapsed-v1';
const registry = new Map();      // key -> {panel, update}

function load() {
    try {
        return JSON.parse(localStorage.getItem(STORAGE_KEY)) || {};
    } catch {
        return {};
    }
}

function save(state) {
    try {
        localStorage.setItem(STORAGE_KEY, JSON.stringify(state));
    } catch {
        // storage unavailable
    }
}

export function isCollapsed(key) {
    return !!load()[key];
}

export function setCollapsed(key, collapsed) {
    const entry = registry.get(key);
    const state = load();
    state[key] = !!collapsed;
    save(state);
    if (!entry) return;
    entry.panel.classList.toggle('is-collapsed', !!collapsed);
    entry.button.setAttribute('aria-expanded', String(!collapsed));
    entry.button.title = collapsed ? 'Open this panel' : 'Close this panel';
    entry.update();
    entry.onToggle?.(!collapsed);
    // a reopened panel may hold a 3D view or charts that need their size again
    if (!collapsed) window.dispatchEvent(new Event('resize'));
}

export function setAllCollapsed(keys, collapsed) {
    keys.forEach(key => setCollapsed(key, collapsed));
}

export function makeCollapsible(panel, key, { summary = null, onToggle = null } = {}) {
    if (!panel) return null;
    const head = [...panel.children].find(child => child.matches('h2') || child.querySelector('h2'));
    if (!head) return null;
    head.classList.add('panel-head');
    const title = head.matches('h2') ? head : head.querySelector('h2');
    title.classList.add('collapse-title');
    const button = document.createElement('button');
    button.type = 'button';
    button.className = 'collapse-btn';
    button.innerHTML = '<i data-lucide="chevron-down" class="w-3.5 h-3.5"></i>';
    title.prepend(button);
    const note = document.createElement('span');
    note.className = 'collapse-summary';
    title.append(note);
    const update = () => {
        note.textContent = summary ? summary() || '' : '';
    };
    title.addEventListener('click', ev => {
        // only the title text / chevron toggles; links and buttons inside the header keep working
        if (ev.target.closest('a, input, select') || (ev.target.closest('button') && ev.target.closest('button') !== button)) return;
        setCollapsed(key, !panel.classList.contains('is-collapsed'));
    });
    registry.set(key, { panel, button, update, onToggle });
    setCollapsed(key, isCollapsed(key));
    refreshIcons();
    return { update };
}

export function refreshSummaries() {
    registry.forEach(entry => entry.update());
}
