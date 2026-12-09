/**
 * WebSocket client for `/ws` (docs/WEBSOCKET_API.md).
 *
 * - `request()` sends a message with an `id` and resolves with the matching
 *   reply (or rejects with the server's `error`).
 * - `send()` is fire-and-forget, for commands answered by `state` messages.
 * - `on(type, handler)` subscribes to server messages, e.g. the `state` stream.
 *
 * When the connection drops, the client reconnects with exponential backoff,
 * says hello again and reloads the robot it had loaded (the server's session
 * is per connection, so it starts fresh). Commands are never replayed into a
 * new connection: a `send()` while disconnected is dropped, and requests that
 * were waiting for a reply are rejected with `DISCONNECTED`. Requests made
 * while (re)connecting wait for the connection, up to the request timeout.
 *
 * Hardware (`hw.*`, docs/WEBSOCKET_API.md §5) is never restored after a
 * reconnect: the old session was stopped and its devices released (SAFETY.md
 * rules 1 and 5), so the new session starts in simulation mode, with no
 * mapping and no control. The server sends `hw.device` for every connected
 * device after `session.hello`, so the UI can show them and offer to take
 * control again. `hw.stop` works at once from any tab, controlling or not.
 */
import {
  API_VERSION,
  detailLines,
  isServerMessage,
  type ClientMessage,
  type ErrorCode,
  type ErrorDetails,
  type ReplyMap,
  type RequestType,
  type ServerMessage,
  type SessionRobotLoaded,
} from './messages';

export type ConnectionStatus = 'connecting' | 'open' | 'closed';

/** The part of the browser `WebSocket` this client uses (tests pass a fake). */
export interface WebSocketLike {
  readonly readyState: number;
  send(data: string): void;
  close(code?: number, reason?: string): void;
  onopen: ((ev: unknown) => void) | null;
  onclose: ((ev: unknown) => void) | null;
  onmessage: ((ev: { data: unknown }) => void) | null;
  onerror: ((ev: unknown) => void) | null;
}

const OPEN = 1; // WebSocket.OPEN

type DistributiveOmit<T, K extends PropertyKey> = T extends unknown ? Omit<T, K> : never;
/** A client message as the caller writes it: the client adds `v` and `id`. */
export type Outgoing = DistributiveOmit<ClientMessage, 'v' | 'id'>;
type OutgoingRequest<T extends RequestType> = Extract<Outgoing, { type: T }>;
type Handler<T extends ServerMessage['type']> = (msg: Extract<ServerMessage, { type: T }>) => void;

export class WsRequestError extends Error {
  constructor(
    readonly code: ErrorCode | 'TIMEOUT' | 'DISCONNECTED' | 'CLOSED',
    message: string,
    readonly hint?: string,
    /** The server's `details` as plain lines (`detailLines`). */
    readonly details?: string[],
    /** The server's `details` as sent: a list, or structure (`{pairs, at}` for `COLLISION`). */
    readonly detailData?: ErrorDetails,
  ) {
    super(message);
    this.name = 'WsRequestError';
  }
}

export interface WsClientOptions {
  /** Defaults to `/ws` on the page's host (`ws:` or `wss:`). */
  url?: string;
  createSocket?: (url: string) => WebSocketLike;
  /** Reconnect delays: `initialMs · factor^attempt`, capped at `maxMs`. */
  reconnect?: { initialMs?: number; maxMs?: number; factor?: number };
  requestTimeoutMs?: number;
  /** Sent in `session.hello`. */
  client?: string;
  version?: string;
}

interface Pending {
  resolve: (msg: ServerMessage) => void;
  reject: (err: WsRequestError) => void;
  timer: ReturnType<typeof setTimeout>;
  /** The JSON to send, while waiting for a connection; null once sent. */
  queued: string | null;
}

function defaultUrl(): string {
  const url = new URL('/ws', window.location.href);
  url.protocol = url.protocol === 'https:' ? 'wss:' : 'ws:';
  return url.toString();
}

export class WsClient {
  status: ConnectionStatus = 'closed';
  /** The server's id for the current connection's session. */
  sessionId: string | null = null;

  private socket: WebSocketLike | null = null;
  private readonly pending = new Map<string, Pending>();
  private readonly handlers = new Map<string, Set<(msg: ServerMessage) => void>>();
  private readonly statusHandlers = new Set<(status: ConnectionStatus) => void>();
  private nextId = 1;
  private attempt = 0;
  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  private stopped = true;
  private robot: string | null = null;

  constructor(private readonly opts: WsClientOptions = {}) {}

  /** Open the connection (and keep it open until `close()`). */
  connect(): void {
    this.stopped = false;
    if (this.socket || this.reconnectTimer) return;
    this.open();
  }

  /** Close for good: no reconnect; waiting requests are rejected. */
  close(): void {
    this.stopped = true;
    if (this.reconnectTimer) clearTimeout(this.reconnectTimer);
    this.reconnectTimer = null;
    const socket = this.socket;
    this.socket = null;
    if (socket) {
      socket.onopen = socket.onclose = socket.onmessage = socket.onerror = null;
      socket.close(1000, 'client closed');
    }
    this.failPending('CLOSED', 'the client was closed', true);
    this.setStatus('closed');
  }

  /** Send a command that has no direct reply. Returns false (and drops it) when not connected. */
  send(msg: Outgoing): boolean {
    if (this.status !== 'open' || !this.socket) return false;
    this.socket.send(JSON.stringify({ v: API_VERSION, ...msg }));
    return true;
  }

  /**
   * Send a request and wait for its reply. `timeoutMs` overrides the client's
   * timeout for a request that runs long on purpose (a calibration step, auto-tune).
   */
  request<T extends RequestType>(msg: OutgoingRequest<T>, opts: { timeoutMs?: number } = {}): Promise<ReplyMap[T]> {
    if (this.stopped) {
      return Promise.reject(new WsRequestError('CLOSED', 'not connected: call connect() first'));
    }
    const id = `c-${this.nextId++}`;
    const type = (msg as Outgoing).type;
    const json = JSON.stringify({ v: API_VERSION, ...msg, id });
    return new Promise<ReplyMap[T]>((resolve, reject) => {
      const timeoutMs = opts.timeoutMs ?? this.opts.requestTimeoutMs ?? 10_000;
      const timer = setTimeout(() => {
        this.pending.delete(id);
        reject(new WsRequestError('TIMEOUT', `no reply to '${type}' within ${timeoutMs} ms`));
      }, timeoutMs);
      const entry: Pending = {
        resolve: resolve as (m: ServerMessage) => void,
        reject,
        timer,
        queued: json,
      };
      this.pending.set(id, entry);
      if (this.status === 'open') this.flush(entry);
    });
  }

  /** Load a robot. It is loaded again automatically after a reconnect. */
  async loadRobot(name: string): Promise<SessionRobotLoaded> {
    const loaded = await this.request({ type: 'session.load_robot', name });
    this.robot = loaded.name;
    return loaded;
  }

  /** Subscribe to one server message type. Returns the unsubscribe function. */
  on<T extends ServerMessage['type']>(type: T, handler: Handler<T>): () => void {
    let set = this.handlers.get(type);
    if (!set) this.handlers.set(type, (set = new Set()));
    const h = handler as (msg: ServerMessage) => void;
    set.add(h);
    return () => set.delete(h);
  }

  onStatus(handler: (status: ConnectionStatus) => void): () => void {
    this.statusHandlers.add(handler);
    return () => this.statusHandlers.delete(handler);
  }

  // ---- internals ---------------------------------------------------------

  private open(): void {
    this.setStatus('connecting');
    const create = this.opts.createSocket ?? ((url: string) => new WebSocket(url) as WebSocketLike);
    const socket = create(this.opts.url ?? defaultUrl());
    this.socket = socket;
    socket.onopen = () => this.handleOpen(socket);
    socket.onmessage = (ev) => this.handleMessage(ev.data);
    socket.onclose = () => this.handleClose(socket);
    socket.onerror = () => {
      /* followed by onclose, which does the work */
    };
  }

  private handleOpen(socket: WebSocketLike): void {
    this.attempt = 0;
    this.sessionId = null;
    const hello = { type: 'session.hello', client: this.opts.client ?? 'web', version: this.opts.version ?? '0' };
    socket.send(JSON.stringify({ v: API_VERSION, id: `c-${this.nextId++}`, ...hello }));
    if (this.robot) {
      // A new connection is a new session: put the robot back first.
      socket.send(JSON.stringify({ v: API_VERSION, type: 'session.load_robot', name: this.robot }));
    }
    this.setStatus('open');
    for (const entry of this.pending.values()) this.flush(entry);
  }

  private flush(entry: Pending): void {
    if (entry.queued === null || !this.socket || this.socket.readyState !== OPEN) return;
    this.socket.send(entry.queued);
    entry.queued = null;
  }

  private handleMessage(raw: unknown): void {
    let data: unknown;
    try {
      data = JSON.parse(String(raw));
    } catch {
      console.warn('[ws] ignoring a message that is not JSON');
      return;
    }
    if (!isServerMessage(data)) {
      console.warn('[ws] ignoring an unknown message', data);
      return;
    }
    if (data.type === 'session.welcome') this.sessionId = data.session_id;
    const entry = data.re !== undefined ? this.pending.get(data.re) : undefined;
    if (entry && data.re !== undefined) {
      this.pending.delete(data.re);
      clearTimeout(entry.timer);
      if (data.type === 'error') {
        const lines = data.details === undefined ? undefined : detailLines(data.details);
        entry.reject(new WsRequestError(data.code, data.message, data.hint, lines, data.details));
        return; // the caller handles it
      }
      entry.resolve(data);
    }
    for (const handler of this.handlers.get(data.type) ?? []) handler(data);
  }

  private handleClose(socket: WebSocketLike): void {
    if (socket !== this.socket) return;
    this.socket = null;
    this.sessionId = null;
    this.failPending('DISCONNECTED', 'the connection to the backend was lost', false);
    this.setStatus('closed');
    if (this.stopped) return;
    const { initialMs = 250, maxMs = 5_000, factor = 2 } = this.opts.reconnect ?? {};
    const delay = Math.min(maxMs, initialMs * factor ** this.attempt++);
    this.reconnectTimer = setTimeout(() => {
      this.reconnectTimer = null;
      if (!this.stopped) this.open();
    }, delay);
  }

  /** Reject requests already sent (their replies are lost); keep queued ones unless `all`. */
  private failPending(code: 'DISCONNECTED' | 'CLOSED', message: string, all: boolean): void {
    for (const [id, entry] of this.pending) {
      if (!all && entry.queued !== null) continue;
      this.pending.delete(id);
      clearTimeout(entry.timer);
      entry.reject(new WsRequestError(code, message));
    }
  }

  private setStatus(status: ConnectionStatus): void {
    if (status === this.status) return;
    this.status = status;
    for (const handler of this.statusHandlers) handler(status);
  }
}
