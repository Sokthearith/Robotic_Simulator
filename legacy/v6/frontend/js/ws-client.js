// Auto-reconnecting WebSocket client for the studio backend.
// Messages: {type, id, payload}. request() resolves with the reply carrying the same id.

export class StudioSocket {
    constructor(url) {
        this.url = url;
        this.ws = null;
        this.status = 'connecting';   // connecting | open | closed
        this.nextId = 1;
        this.pending = new Map();
        this.listeners = new Map();
        this.retryMs = 500;
    }

    connect() {
        this._setStatus('connecting');
        const ws = new WebSocket(this.url);
        this.ws = ws;

        ws.addEventListener('open', () => {
            this.retryMs = 500;
            this._setStatus('open');
            this.request('hello', { client: 'start-screen' }).catch(() => {});
        });

        ws.addEventListener('message', ev => {
            let msg;
            try {
                msg = JSON.parse(ev.data);
            } catch {
                return;
            }
            if (msg.id != null && this.pending.has(msg.id)) {
                const { resolve, reject, timer } = this.pending.get(msg.id);
                clearTimeout(timer);
                this.pending.delete(msg.id);
                if (msg.type === 'error') {
                    reject(new Error(msg.payload?.message || 'Request failed'));
                } else {
                    resolve(msg.payload);
                }
            }
            this._emit(msg.type, msg.payload || {}, msg);
        });

        ws.addEventListener('close', () => {
            for (const { reject, timer } of this.pending.values()) {
                clearTimeout(timer);
                reject(new Error('Backend connection closed'));
            }
            this.pending.clear();
            this._setStatus('closed');
            setTimeout(() => this.connect(), this.retryMs);
            this.retryMs = Math.min(this.retryMs * 2, 5000);
        });
    }

    request(type, payload = {}, timeoutMs = 10000) {
        if (!this.ws || this.ws.readyState !== WebSocket.OPEN) {
            return Promise.reject(new Error('Backend is not connected'));
        }
        const id = this.nextId++;
        return new Promise((resolve, reject) => {
            const timer = setTimeout(() => {
                this.pending.delete(id);
                reject(new Error(`No reply to ${type}`));
            }, timeoutMs);
            this.pending.set(id, { resolve, reject, timer });
            this.ws.send(JSON.stringify({ type, id, payload }));
        });
    }

    on(type, callback) {
        if (!this.listeners.has(type)) this.listeners.set(type, new Set());
        this.listeners.get(type).add(callback);
        return () => this.listeners.get(type).delete(callback);
    }

    _emit(type, payload, raw) {
        for (const cb of this.listeners.get(type) || []) cb(payload, raw);
        for (const cb of this.listeners.get('*') || []) cb(payload, raw);
    }

    _setStatus(status) {
        this.status = status;
        this._emit('socket.status', { status });
    }
}
