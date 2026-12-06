import { describe, expect, it } from 'vitest';
import type { HwDevice, ServerMessage } from '../../src/api/messages';
import { WsRequestError, type ConnectionStatus, type Outgoing } from '../../src/api/ws';
import { HardwareShell, faultKey, faultWords, type ShellClient } from '../../src/app/hardware';

// ---- a fake WebSocket client: the test plays the backend ------------------

class FakeClient {
  readonly requests: Outgoing[] = [];
  readonly sent: Outgoing[] = [];
  open = true;
  answer: (msg: Outgoing) => ServerMessage | WsRequestError = (msg) => {
    if (msg.type === 'session.set_mode') return { v: 1, type: 'session.mode', mode: msg.mode };
    if (msg.type === 'hw.clear_fault') return device('dev1');
    throw new Error(`unexpected ${msg.type}`);
  };
  private readonly handlers = new Map<string, Set<(m: ServerMessage) => void>>();
  private readonly statusHandlers = new Set<(s: ConnectionStatus) => void>();

  readonly api: ShellClient = {
    request: (async (msg: Outgoing) => {
      this.requests.push(msg);
      await Promise.resolve();
      const reply = this.answer(msg);
      if (reply instanceof WsRequestError) throw reply;
      this.emit(reply);
      return reply;
    }) as ShellClient['request'],
    send: (msg: Outgoing) => {
      this.sent.push(msg);
      return this.open;
    },
    on: ((type: string, handler: (m: ServerMessage) => void) => {
      let set = this.handlers.get(type);
      if (!set) this.handlers.set(type, (set = new Set()));
      set.add(handler);
      return () => set.delete(handler);
    }) as ShellClient['on'],
    onStatus: (handler) => {
      this.statusHandlers.add(handler);
      return () => this.statusHandlers.delete(handler);
    },
  };

  emit(msg: ServerMessage): void {
    for (const h of this.handlers.get(msg.type) ?? []) h(msg);
  }

  status(s: ConnectionStatus): void {
    for (const h of this.statusHandlers) h(s);
  }
}

function device(id: string, over: Partial<HwDevice> = {}): HwDevice {
  return {
    v: 1,
    type: 'hw.device',
    device: id,
    status: 'connected',
    transport: { kind: 'loopback', name: 'host' },
    info: {
      device: `fake-${id}`,
      board: 'fake',
      fw: '0.0.0',
      protocol: 0,
      uid: id,
      channels: 2,
    },
    control: 'you',
    faults: [],
    telemetry: ['pos', 'vel'],
    ...over,
  };
}

function setup(): { fake: FakeClient; shell: HardwareShell; clock: { t: number } } {
  const fake = new FakeClient();
  const clock = { t: 0 };
  const shell = new HardwareShell(fake.api, () => clock.t);
  fake.status('open');
  return { fake, shell, clock };
}

// ---- devices, links and faults ----------------------------------------------

describe('HardwareShell: devices', () => {
  it('follows hw.device: connected devices are listed in order, disconnected ones dropped', () => {
    const { fake, shell } = setup();
    expect(shell.anyDevice).toBe(false);
    fake.emit(device('dev1', { control: 'other' }));
    fake.emit(device('dev2'));
    expect(shell.state.devices.map((d) => d.device.device)).toEqual(['dev1', 'dev2']);
    expect(shell.anyDevice).toBe(true);
    // The device this tab controls comes first for the device button.
    expect(shell.primary?.device.device).toBe('dev2');

    fake.emit(device('dev1', { status: 'disconnected', reason: 'unplugged' }));
    expect(shell.state.devices.map((d) => d.device.device)).toEqual(['dev2']);
    expect(shell.primary?.device.device).toBe('dev2');
  });

  it('keeps link health and RTT per device, and ignores devices it does not know', () => {
    const { fake, shell } = setup();
    fake.emit(device('dev1'));
    fake.emit({ v: 1, type: 'hw.status', device: 'dev1', link: 'degraded', rtt_ms: 12.5 });
    fake.emit({ v: 1, type: 'hw.status', device: 'ghost', link: 'lost' });
    expect(shell.state.devices).toHaveLength(1);
    expect(shell.state.devices[0]).toMatchObject({ link: 'degraded', rttMs: 12.5 });
    // A new hw.device (e.g. control changed) keeps the link.
    fake.emit(device('dev1', { control: 'none' }));
    expect(shell.state.devices[0]).toMatchObject({ link: 'degraded', rttMs: 12.5 });
    expect(shell.control('dev1')).toBe('none');
  });

  it('latches hw.fault and keeps its words while hw.device still lists the fault', () => {
    const { fake, shell } = setup();
    fake.emit(device('dev1', { faults: [{ code: 'WATCHDOG' }] }));
    expect(shell.faults).toEqual([{ device: 'dev1', channel: null, code: 'WATCHDOG', message: null }]);

    fake.emit({ v: 1, type: 'hw.fault', device: 'dev1', channel: 1, code: 'ENCODER', message: 'magnet missing' });
    fake.emit({ v: 1, type: 'hw.fault', device: 'ghost', channel: 0, code: 'LIMIT', message: '' });
    expect(shell.faults.map(faultKey)).toEqual(['dev1/*', 'dev1/1']);
    expect(shell.faults[1]!.message).toBe('magnet missing');

    // The same channel faulting again replaces its entry.
    fake.emit({ v: 1, type: 'hw.fault', device: 'dev1', channel: 1, code: 'ENCODER', message: 'jump' });
    expect(shell.faults).toHaveLength(2);
    expect(shell.faults[1]!.message).toBe('jump');

    // After a clear, hw.device lists what is still latched; the device's words stay with it.
    fake.emit(device('dev1', { faults: [{ channel: 1, code: 'ENCODER' }] }));
    expect(shell.faults).toEqual([{ device: 'dev1', channel: 1, code: 'ENCODER', message: 'jump' }]);
    fake.emit(device('dev1', { faults: [] }));
    expect(shell.faults).toEqual([]);
  });

  it('names the joint a faulty channel drives, from this tab’s mapping', () => {
    const { fake, shell } = setup();
    fake.emit(device('dev1'));
    fake.emit({
      v: 1,
      type: 'hw.mapping',
      joints: [{ joint: 'elbow', device: 'dev1', channel: 1, gear_ratio: 1, direction: 1, zero_offset: 0 }],
    });
    expect(shell.jointFor('dev1', 1)).toBe('elbow');
    expect(shell.jointFor('dev1', 0)).toBeNull();
    expect(shell.jointFor('dev1', null)).toBeNull();
  });

  it('counts telemetry frames over the last second, per device', () => {
    const { fake, shell, clock } = setup();
    fake.emit(device('dev1'));
    const frame = (t: number) => {
      clock.t = t;
      fake.emit({ v: 1, type: 'hw.telemetry', device: 'dev1', t: t / 1000, channels: [{ pos: 0 }, { pos: 0 }] });
    };
    for (let t = 0; t < 1000; t += 20) frame(t); // 50 Hz for one second
    clock.t = 999;
    expect(shell.telemetryHz('dev1')).toBe(50);
    expect(shell.telemetryHz('dev2')).toBe(0);
    clock.t = 1500; // telemetry stopped half a second ago
    expect(shell.telemetryHz('dev1')).toBe(24);
    clock.t = 2100;
    expect(shell.telemetryHz('dev1')).toBe(0);
  });

  it('starts over when the WebSocket (re)opens: a new session, in simulation, no devices', async () => {
    const { fake, shell } = setup();
    fake.emit(device('dev1'));
    await shell.setMode('hardware');
    expect(shell.state.mode).toBe('hardware');
    fake.status('connecting');
    expect(shell.state.connection).toBe('connecting');
    fake.status('open');
    expect(shell.state).toMatchObject({ connection: 'open', mode: 'simulation', devices: [], mapping: [] });
  });
});

// ---- actions -----------------------------------------------------------------

describe('HardwareShell: STOP, mode and clear fault', () => {
  it('STOP is sent at once (never a queued request) and reports whether it left', () => {
    const { fake, shell, clock } = setup();
    clock.t = 42;
    expect(shell.stop()).toBe(true);
    expect(fake.sent).toEqual([{ type: 'hw.stop' }]);
    expect(fake.requests).toEqual([]);
    expect(shell.state.lastStop).toEqual({ at: 42, sent: true, acked: null });
    fake.emit({ v: 1, type: 'hw.stopped', devices: ['dev1'] });
    expect(shell.state.lastStop?.acked).toEqual(['dev1']);

    fake.open = false;
    expect(shell.stop()).toBe(false);
    expect(shell.state.lastStop).toMatchObject({ sent: false, acked: null });
  });

  it('switches mode through the backend, and shows its refusal in plain words', async () => {
    const { fake, shell } = setup();
    fake.answer = () =>
      new WsRequestError(
        'HW_BUSY',
        'every connected device is controlled from another window or tab',
        'You can watch the devices and press STOP here',
      );
    expect(await shell.setMode('hardware')).toBe(false);
    expect(fake.requests).toEqual([{ type: 'session.set_mode', mode: 'hardware' }]);
    expect(shell.state.mode).toBe('simulation');
    expect(shell.state.error).toEqual({
      code: 'HW_BUSY',
      message: 'every connected device is controlled from another window or tab',
      hint: 'You can watch the devices and press STOP here',
    });
    shell.dismissError();
    expect(shell.state.error).toBeNull();
  });

  it('follows the unsolicited session.mode when control is lost', async () => {
    const { fake, shell } = setup();
    fake.emit(device('dev1'));
    expect(await shell.setMode('hardware')).toBe(true);
    expect(shell.state.mode).toBe('hardware');
    fake.emit({ v: 1, type: 'session.mode', mode: 'simulation' });
    expect(shell.state.mode).toBe('simulation');
  });

  it('is busy during a request and refuses a second one meanwhile', async () => {
    const { fake, shell } = setup();
    const seen: (string | null)[] = [];
    shell.subscribe((s) => seen.push(s.busy));
    const first = shell.setMode('hardware');
    expect(shell.state.busy).toBe('mode');
    expect(await shell.clearFault({ device: 'dev1', channel: 0 })).toBe(false);
    await first;
    expect(shell.state.busy).toBeNull();
    expect(fake.requests.map((r) => r.type)).toEqual(['session.set_mode']);
    expect(seen).toContain('mode');
  });

  it('clears one channel, or the whole device without a channel', async () => {
    const { fake, shell } = setup();
    fake.emit(device('dev1', { faults: [{ channel: 0, code: 'LIMIT' }] }));
    const clearing = shell.clearFault({ device: 'dev1', channel: 0 });
    expect(shell.state.busy).toBe('dev1/0');
    expect(await clearing).toBe(true);
    // The reply (the device's new hw.device) also goes to the hw.device handler.
    expect(shell.faults).toEqual([]);
    await shell.clearFault({ device: 'dev1', channel: null });
    expect(fake.requests).toEqual([
      { type: 'hw.clear_fault', device: 'dev1', channel: 0 },
      { type: 'hw.clear_fault', device: 'dev1' },
    ]);
  });

  it('shows a refused clear (another tab controls the device)', async () => {
    const { fake, shell } = setup();
    fake.answer = () => new WsRequestError('HW_BUSY', "device 'dev1' is controlled from another window or tab");
    expect(await shell.clearFault({ device: 'dev1', channel: 0 })).toBe(false);
    expect(shell.state.error?.code).toBe('HW_BUSY');
    expect(shell.state.busy).toBeNull();
  });

  it('explains every protocol fault code in plain words', () => {
    for (const code of ['WATCHDOG', 'LIMIT', 'FOLLOWING_ERROR', 'ENCODER', 'OVERCURRENT', 'OVERTEMP', 'UNDERVOLTAGE', 'ESTOP']) {
      expect(faultWords(code)).not.toBe(faultWords('SOMETHING_NEW'));
      expect(faultWords(code)).toMatch(/\.$/);
    }
    expect(faultWords('SOMETHING_NEW')).toBe('The device reported a problem and stopped.');
  });
});
