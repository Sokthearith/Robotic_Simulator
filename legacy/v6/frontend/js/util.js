// Shared helpers for the start-screen views.

export function esc(value) {
    return String(value ?? '').replace(/[&<>"']/g, ch => ({
        '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;',
    }[ch]));
}

// Human-readable device status, independent of the controller type.
export function deviceSummary(device) {
    const d = device || {};
    switch (d.state) {
        case 'connected':
            return { pill: 'pill-ok', short: 'Connected', long: `Connected · ${d.port} @ ${d.baud}` };
        case 'connecting':
            return { pill: 'pill-wait', short: 'Connecting…', long: `Connecting to ${d.port}…` };
        case 'error':
            return { pill: 'pill-err', short: 'Error', long: d.error || 'Connection error' };
        default:
            return { pill: 'pill-warn', short: 'Disconnected', long: 'Not connected' };
    }
}

// The visualizer is served unchanged at /simulator; it already accepts ?robot=<key>.
export function openSimulator(state) {
    const robot = state.session?.robot_type;
    window.location.href = robot ? `/simulator?robot=${encodeURIComponent(robot)}` : '/simulator';
}

export function formatBytes(n) {
    if (!n) return '0 B';
    if (n < 1024) return `${n} B`;
    if (n < 1024 * 1024) return `${(n / 1024).toFixed(1)} KB`;
    return `${(n / 1024 / 1024).toFixed(2)} MB`;
}

export function refreshIcons() {
    if (window.lucide) window.lucide.createIcons();
}
