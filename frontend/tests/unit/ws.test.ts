import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import type { ServerMessage } from '../../src/api/messages';
import { WsClient, WsRequestError, type WebSocketLike } from '../../src/api/ws';

/** An in-memory WebSocket: the test plays the server. */
class FakeSocket implements WebSocketLike {
  readyState = 0;
  sent: Record<string, unknown>[] = [];
  closed = false;
  onopen: ((ev: unknown) => void) | null = null;
  onclose: ((ev: unknown) => void) | null = null;
  onmessage: ((ev: { data: unknown }) => void) | null = null;
  onerror: ((ev: unknown) => void) | null = null;

  constructor(readonly url: string) {}

  send(data: string): void {
    if (this.readyState !== 1) throw new Error('send on a socket that is not open');
    this.sent.push(JSON.parse(data));
  }
  close(): void {
    this.closed = true;
    this.readyState = 3;
  }

  // ---- server side ----
  accept(): void {
    this.readyState = 1;
    this.onopen?.({});
  }
  reply(msg: Omit<ServerMessage, 'v'> & Record<string, unknown>): void {
    this.onmessage?.({ data: JSON.stringify({ v: 1, ...msg }) });
  }
  drop(): void {
    this.readyState = 3;
    this.onclose?.({});
  }
  last(): Record<string, unknown> {
    return this.sent.at(-1)!;
  }
}

let sockets: FakeSocket[];
const current = () => sockets.at(-1)!;

function makeClient(opts: Partial<ConstructorParameters<typeof WsClient>[0]> = {}): WsClient {
  return new WsClient({
    url: 'ws://test/ws',
    createSocket: (url) => {
      const s = new FakeSocket(url);
      sockets.push(s);
      return s;
    },
    reconnect: { initialMs: 100, maxMs: 1000, factor: 2 },
    requestTimeoutMs: 2000,
    client: 'test',
    version: '1.2.3',
    ...opts,
  });
}

beforeEach(() => {
  sockets = [];
  vi.useFakeTimers();
});
afterEach(() => {
  vi.useRealTimers();
});

describe('WsClient', () => {
  it('says hello when the connection opens', () => {
    const client = makeClient();
    const statuses: string[] = [];
    client.onStatus((s) => statuses.push(s));
    client.connect();
    expect(current().url).toBe('ws://test/ws');
    current().accept();
    expect(current().sent).toEqual([
      { v: 1, id: 'c-1', type: 'session.hello', client: 'test', version: '1.2.3' },
    ]);
    current().reply({ type: 'session.welcome', re: 'c-1', session_id: 'abc', api_versions: [1] });
    expect(client.sessionId).toBe('abc');
    expect(statuses).toEqual(['connecting', 'open']);
  });

  it('matches replies to requests by id', async () => {
    const client = makeClient();
    client.connect();
    current().accept();
    const fk = client.request({ type: 'fk.compute', q: [0, 1] });
    const sent = current().last();
    expect(sent).toMatchObject({ v: 1, type: 'fk.compute', q: [0, 1] });
    current().reply({ type: 'fk.result', re: 'other', links: {}, ee: {} }); // not ours
    current().reply({ type: 'fk.result', re: sent.id as string, links: { base: [1] }, ee: {} });
    await expect(fk).resolves.toMatchObject({ type: 'fk.result', links: { base: [1] } });
  });

  it('rejects a request with the server error', async () => {
    const client = makeClient();
    const errors: unknown[] = [];
    client.on('error', (e) => errors.push(e));
    client.connect();
    current().accept();
    const load = client.loadRobot('scra');
    current().reply({
      type: 'error',
      re: current().last().id as string,
      code: 'ROBOT_NOT_FOUND',
      message: "no robot named 'scra'",
      hint: 'Robot files live in robots/<name>.yaml',
      details: ['scara'],
    });
    const err = await load.catch((e: unknown) => e);
    expect(err).toBeInstanceOf(WsRequestError);
    expect(err).toMatchObject({ code: 'ROBOT_NOT_FOUND', details: ['scara'] });
    expect(errors).toEqual([]); // handled by the caller, not broadcast
  });

  it('broadcasts the state stream and unmatched errors', () => {
    const client = makeClient();
    const seen: string[] = [];
    const off = client.on('state', (s) => seen.push(`state ${s.q.join(',')}`));
    client.on('error', (e) => seen.push(`error ${e.code}`));
    client.connect();
    current().accept();
    const state = { type: 'state', t: 1, mode: 'simulation', source: 'simulated', q: [1, 2], qd: [0, 0], q_cmd: [1, 2], ee: {} } as const;
    current().reply(state);
    current().reply({ type: 'error', code: 'BAD_MESSAGE', message: 'x' });
    off();
    current().reply(state);
    expect(seen).toEqual(['state 1,2', 'error BAD_MESSAGE']);
  });

  it('ignores junk from the server', () => {
    const warn = vi.spyOn(console, 'warn').mockImplementation(() => {});
    const client = makeClient();
    const seen: unknown[] = [];
    client.on('state', (s) => seen.push(s));
    client.connect();
    current().accept();
    current().onmessage?.({ data: '{not json' });
    current().onmessage?.({ data: JSON.stringify({ v: 2, type: 'state' }) });
    current().onmessage?.({ data: JSON.stringify({ v: 1, type: 'robot.fly' }) });
    expect(seen).toEqual([]);
    expect(warn).toHaveBeenCalledTimes(3);
    warn.mockRestore();
  });

  it('send() is fire-and-forget and dropped while disconnected', () => {
    const client = makeClient();
    expect(client.send({ type: 'joints.home' })).toBe(false);
    client.connect();
    expect(client.send({ type: 'joints.home' })).toBe(false); // still connecting
    current().accept();
    expect(client.send({ type: 'joints.command', q: [0.1, 0.2] })).toBe(true);
    expect(current().last()).toEqual({ v: 1, type: 'joints.command', q: [0.1, 0.2] });
  });

  it('requests made while connecting wait for the connection', async () => {
    const client = makeClient();
    client.connect();
    const mode = client.request({ type: 'session.set_mode', mode: 'simulation' });
    expect(current().sent).toEqual([]);
    current().accept();
    const sent = current().last();
    expect(sent).toMatchObject({ type: 'session.set_mode', mode: 'simulation' });
    current().reply({ type: 'session.mode', re: sent.id as string, mode: 'simulation' });
    await expect(mode).resolves.toMatchObject({ mode: 'simulation' });
  });

  it('times out requests without a reply', async () => {
    const client = makeClient();
    client.connect();
    current().accept();
    const ik = client.request({ type: 'ik.solve', target: { xyz: [0.3, 0, 0.1] } });
    vi.advanceTimersByTime(2000);
    await expect(ik).rejects.toMatchObject({ code: 'TIMEOUT' });
  });

  it('reconnects with backoff and reloads the robot', async () => {
    const client = makeClient();
    const loadedEvents: string[] = [];
    client.on('session.robot_loaded', (m) => loadedEvents.push(m.name));
    client.connect();
    current().accept();
    const load = client.loadRobot('scara');
    current().reply({ type: 'session.robot_loaded', re: current().last().id as string, name: 'scara', joint_order: ['a'], home: [0], end_effectors: ['tool'] });
    await load;

    // Lose the connection with a request in flight.
    const fk = client.request({ type: 'fk.compute', q: [0] });
    current().drop();
    await expect(fk).rejects.toMatchObject({ code: 'DISCONNECTED' });
    expect(client.status).toBe('closed');

    // 100 ms, then 200 ms, ... between attempts.
    vi.advanceTimersByTime(99);
    expect(sockets).toHaveLength(1);
    vi.advanceTimersByTime(1);
    expect(sockets).toHaveLength(2);
    current().drop(); // the server is still down
    vi.advanceTimersByTime(199);
    expect(sockets).toHaveLength(2);
    vi.advanceTimersByTime(1);
    expect(sockets).toHaveLength(3);

    current().accept();
    expect(client.status).toBe('open');
    const sent = current().sent.map((m) => m.type);
    expect(sent).toEqual(['session.hello', 'session.load_robot']);
    expect(current().last()).toEqual({ v: 1, type: 'session.load_robot', name: 'scara' });
    current().reply({ type: 'session.robot_loaded', name: 'scara', joint_order: ['a'], home: [0], end_effectors: ['tool'] });
    expect(loadedEvents).toEqual(['scara', 'scara']);

    // A successful connection resets the backoff.
    current().drop();
    vi.advanceTimersByTime(100);
    expect(sockets).toHaveLength(4);
  });

  it('caps the backoff', () => {
    const client = makeClient();
    client.connect();
    for (let i = 0; i < 6; i++) {
      current().drop();
      vi.advanceTimersByTime(1000);
    }
    expect(sockets).toHaveLength(7);
  });

  it('close() stops reconnecting and rejects waiting requests', async () => {
    const client = makeClient();
    client.connect();
    const waiting = client.request({ type: 'fk.compute', q: [0] });
    client.close();
    await expect(waiting).rejects.toMatchObject({ code: 'CLOSED' });
    expect(sockets[0]!.closed).toBe(true);
    vi.advanceTimersByTime(10_000);
    expect(sockets).toHaveLength(1);
    await expect(client.request({ type: 'fk.compute', q: [0] })).rejects.toMatchObject({ code: 'CLOSED' });
  });
});
