import { afterEach, describe, expect, it, vi } from 'vitest';
import type {
  ErrorCode,
  HwDevice,
  HwMapping,
  HwMotion,
  JointJson,
  JointMapping,
  Mode,
  PortEntry,
  ServerMessage,
  StateMessage,
} from '../../src/api/messages';
import { WsRequestError, type Outgoing } from '../../src/api/ws';
import {
  browserMemory,
  ConnectWizard,
  ConnectWizardView,
  DEFAULT_TCP_PORT,
  deviceWhere,
  formatAddress,
  formatValue,
  MAX_RECENT,
  NETWORK_NOTICE,
  parseNetAddress,
  type WizardMemory,
  JOG_ANGLE,
  SETTLE_TIMEOUT_MS,
  type WizardClient,
} from '../../src/ui/connectWizard';

// ---- a fake WebSocket client: the test plays the backend ------------------

type Reply = ServerMessage | WsRequestError;

class FakeClient {
  readonly requests: Outgoing[] = [];
  readonly sent: Outgoing[] = [];
  open = true;
  private readonly handlers = new Map<string, Set<(m: ServerMessage) => void>>();
  /** Answers each request; the default plays a small backend. */
  answer: (msg: Outgoing) => Reply = (msg) => this.backend(msg);
  ports: PortEntry[] = [PORT_A, PORT_B];
  mapping: JointMapping[] = [];
  /** What the next connected device can do (default: FakeDevice's full set). */
  deviceCaps: Pick<NonNullable<Parameters<typeof device>[1]>, 'features' | 'support'> = {};
  // Step ④: the session's mode and motors, and the joints q1, q2, q3 (SI).
  mode: Mode = 'simulation';
  enabled = false;
  q = [0, 0, 0];
  qCmd = [0, 0, 0];
  /** Joints whose channel was zeroed since the device connected (the board's `homed`). */
  homed = new Set<string>();

  readonly api: WizardClient = {
    request: (async (msg: Outgoing) => {
      this.requests.push(msg);
      await Promise.resolve();
      const reply = this.answer(msg);
      if (reply instanceof WsRequestError) throw reply;
      this.emit(reply);
      return reply;
    }) as WizardClient['request'],
    send: (msg: Outgoing) => {
      this.sent.push(msg);
      return this.open;
    },
    on: ((type: string, handler: (m: ServerMessage) => void) => {
      let set = this.handlers.get(type);
      if (!set) this.handlers.set(type, (set = new Set()));
      set.add(handler);
      return () => set.delete(handler);
    }) as WizardClient['on'],
  };

  emit(msg: ServerMessage): void {
    for (const h of this.handlers.get(msg.type) ?? []) h(msg);
  }

  types(): string[] {
    return this.requests.map((r) => r.type);
  }

  /** A `state` message as the backend streams it. */
  state(): StateMessage {
    const hw = this.mode === 'hardware';
    return {
      v: 1,
      type: 'state',
      t: 0,
      mode: this.mode,
      source: hw ? 'hardware' : 'simulated',
      q: [...this.q],
      qd: [0, 0, 0],
      q_cmd: [...this.qCmd],
      ee: {},
      ...(hw ? { enabled: this.enabled, speed: 0.25 } : {}),
    };
  }

  /** The motors reach their commanded positions; the next `state` says so. */
  arrive(): void {
    this.q = [...this.qCmd];
    this.emit(this.state());
  }

  private motion(): HwMotion {
    return { v: 1, type: 'hw.motion', enabled: this.enabled, speed: 0.25 };
  }

  private backend(msg: Outgoing): Reply {
    switch (msg.type) {
      case 'hw.ports.list':
        return { v: 1, type: 'hw.ports', ports: this.ports };
      case 'hw.connect':
        this.homed.clear(); // a device starts unhomed
        return msg.transport === 'fake'
          ? device('dev1', {
              ...this.deviceCaps,
              channels: msg.channels ?? 2,
              transport: { kind: 'loopback', name: 'host' },
            })
          : msg.transport === 'tcp'
            ? device('dev1', { transport: { kind: 'tcp', host: msg.host, port: msg.port ?? 5757 } })
            : device('dev1', {
                transport: { kind: 'serial', port: msg.port, baud: msg.baud },
              });
      case 'hw.map': {
        this.mapping = this.mapping.filter((m) => m.joint !== msg.joint);
        if (msg.device !== undefined && msg.channel !== undefined) {
          this.mapping.push({
            joint: msg.joint,
            device: msg.device,
            channel: msg.channel,
            gear_ratio: msg.gear_ratio ?? 1,
            direction: msg.direction ?? 1,
            zero_offset: msg.zero_offset ?? 0,
          });
        }
        return {
          v: 1,
          type: 'hw.mapping',
          joints: [...this.mapping],
        } satisfies HwMapping;
      }
      case 'hw.disconnect':
        return device(msg.device, {
          status: 'disconnected',
          reason: 'disconnected by the user',
        });
      case 'session.set_mode':
        this.mode = msg.mode;
        if (msg.mode === 'simulation') this.enabled = false;
        return { v: 1, type: 'session.mode', mode: msg.mode };
      case 'hw.enable':
        if (this.mode !== 'hardware') return new WsRequestError('HW_NOT_READY', 'switch to hardware mode first');
        if ((this.deviceCaps.features ?? ['set_zero']).includes('set_zero')) {
          // SAFETY.md rule 8: every mapped joint homed first.
          const missing = this.mapping.map((m) => m.joint).filter((j) => !this.homed.has(j));
          if (missing.length)
            return new WsRequestError(
              'HW_NOT_HOMED',
              `${missing.join(', ')} ${missing.length === 1 ? "isn't" : "aren't"} homed: the motors can't be enabled until every joint is`,
              'Move each joint to its zero with the motors off, then press Set zero here (hw.set_zero)',
              missing,
            );
        }
        if (!this.enabled) this.qCmd = [...this.q]; // the command starts at the measured pose
        this.enabled = true;
        return this.motion();
      case 'hw.disable':
        this.enabled = false;
        return this.motion();
      case 'hw.jog': {
        if (!this.enabled) return new WsRequestError('HW_NOT_READY', 'motors not enabled');
        const i = ['q1', 'q2', 'q3'].indexOf(msg.joint);
        this.qCmd[i]! += msg.delta;
        return this.state();
      }
      case 'hw.set_zero': {
        if (this.enabled) return new WsRequestError('HW_NOT_READY', 'a zero can only be set with the motors disabled');
        const i = ['q1', 'q2', 'q3'].indexOf(msg.joint);
        this.q[i] = this.qCmd[i] = msg.value ?? 0;
        this.homed.add(msg.joint);
        const m = this.mapping.find((x) => x.joint === msg.joint)!;
        return {
          v: 1,
          type: 'hw.zeroed',
          joint: msg.joint,
          device: m.device,
          channel: m.channel,
          value: msg.value ?? 0,
          actuator: 0,
        };
      }
      default:
        return new WsRequestError('BAD_MESSAGE', `unexpected ${msg.type}`);
    }
  }
}

const PORT_A: PortEntry = {
  port: '/dev/ttyUSB0',
  description: 'CP2102 USB to UART',
  vid_pid: '10C4:EA60',
  hint: 'CP2102/CP2104 USB-UART bridge',
};
const PORT_B: PortEntry = {
  port: '/dev/ttyACM0',
  description: 'USB JTAG/serial debug unit',
};

function device(
  id: string,
  opts: {
    channels?: number;
    control?: HwDevice['control'];
    status?: HwDevice['status'];
    reason?: string;
    transport?: Record<string, unknown>;
    /** Default `['set_zero']`, like FakeDevice. */
    features?: string[];
    /** Per channel: its `control` and `telemetry` (default position and velocity, pos and vel). */
    support?: Record<number, { control?: string[]; telemetry?: string[] }>;
  } = {},
): HwDevice {
  const channels = opts.channels ?? 2;
  return {
    v: 1,
    type: 'hw.device',
    device: id,
    status: opts.status ?? 'connected',
    transport: opts.transport ?? { kind: 'loopback', name: 'host' },
    info: {
      device: 'fake-device',
      board: 'fake',
      fw: '0.1.0',
      protocol: 0,
      uid: 'FAKE0001',
      channels,
    },
    capabilities: {
      watchdog_ms: 250,
      max_telemetry_hz: 500,
      features: opts.features ?? ['set_zero'],
      channels: Array.from({ length: channels }, (_, ch) => ({
        ch,
        motor: ['stepper_closed_loop'],
        encoder: ['quadrature'],
        control: opts.support?.[ch]?.control ?? ['position', 'velocity'],
        telemetry: opts.support?.[ch]?.telemetry ?? ['pos', 'vel'],
        max_rate_hz: 1000,
      })),
    },
    control: opts.control ?? 'you',
    faults: [],
    telemetry: ['pos', 'vel'],
    ...(opts.reason ? { reason: opts.reason } : {}),
  };
}

function joint(name: string, hardware: unknown = null, type: JointJson['type'] = 'revolute'): JointJson {
  return {
    name,
    type,
    parent: 'a',
    child: 'b',
    origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] },
    axis: [0, 0, 1],
    limits: { lower: -1, upper: 1, velocity: 1, acceleration: null },
    label: name.toUpperCase(),
    display_unit: null,
    hardware,
  } as JointJson;
}

const JOINTS = [joint('q1'), joint('q2'), joint('q3', null, 'prismatic')];

/** Let queued promise callbacks run. */
const settle = () => new Promise((r) => setTimeout(r, 0));

async function connectedWizard(
  channels = 2,
  joints = JOINTS,
  setup: (fake: FakeClient) => void = () => undefined,
): Promise<{ wizard: ConnectWizard; fake: FakeClient }> {
  const fake = new FakeClient();
  setup(fake);
  const wizard = new ConnectWizard(fake.api);
  wizard.setJoints(joints);
  wizard.open();
  await settle();
  wizard.setFakeChannels(channels);
  wizard.choose({ kind: 'fake' });
  expect(await wizard.connect()).toBe(true);
  return { wizard, fake };
}

// ---- ① ports and connecting ----------------------------------------------

describe('step ①: ports and connecting', () => {
  it('opens on the port step and lists the ports', async () => {
    const fake = new FakeClient();
    const wizard = new ConnectWizard(fake.api);
    wizard.open();
    expect(wizard.state).toMatchObject({
      open: true,
      step: 'port',
      busy: 'ports',
    });
    await settle();
    expect(fake.types()).toEqual(['hw.ports.list']);
    expect(wizard.state.ports).toEqual([PORT_A, PORT_B]);
    expect(wizard.state).toMatchObject({ portsListed: true, busy: null });
  });

  it('connects a simulated device with the chosen channel count', async () => {
    const { wizard, fake } = await connectedWizard(3);
    expect(fake.requests.at(-1)).toEqual({
      type: 'hw.connect',
      transport: 'fake',
      channels: 3,
    });
    expect(wizard.state).toMatchObject({
      step: 'identify',
      busy: null,
      error: null,
      choice: null,
    });
    expect(wizard.state.device?.device).toBe('dev1');
    expect(deviceWhere(wizard.state.device!)).toBe('Simulated, inside the backend');
  });

  it('connects a serial port at the chosen speed', async () => {
    const fake = new FakeClient();
    const wizard = new ConnectWizard(fake.api);
    wizard.open();
    await settle();
    wizard.choose({ kind: 'serial', port: '/dev/ttyUSB0' });
    wizard.setBaud(115_200);
    await wizard.next(); // the primary action on ① is Connect
    expect(fake.requests.at(-1)).toEqual({
      type: 'hw.connect',
      transport: 'serial',
      port: '/dev/ttyUSB0',
      baud: 115_200,
    });
    expect(deviceWhere(wizard.state.device!)).toBe('/dev/ttyUSB0 · 115,200 baud');
  });

  it('shows a refused connection with its code and hint, and stays on ①', async () => {
    const fake = new FakeClient();
    fake.answer = (msg) =>
      msg.type === 'hw.connect'
        ? new WsRequestError('HW_TIMEOUT', "/dev/ttyUSB0 didn't answer the handshake.", 'Is the firmware running?')
        : { v: 1, type: 'hw.ports', ports: [PORT_A] };
    const wizard = new ConnectWizard(fake.api);
    wizard.open();
    await settle();
    wizard.choose({ kind: 'serial', port: '/dev/ttyUSB0' });
    expect(await wizard.connect()).toBe(false);
    expect(wizard.state).toMatchObject({
      step: 'port',
      busy: null,
      device: null,
      error: {
        code: 'HW_TIMEOUT',
        message: "/dev/ttyUSB0 didn't answer the handshake.",
        hint: 'Is the firmware running?',
      },
    });
    expect(wizard.state.choice).toEqual({
      kind: 'serial',
      port: '/dev/ttyUSB0',
    }); // try again in one click
  });

  it('does nothing without a choice, and refuses a port that is already connected', async () => {
    const { wizard, fake } = await connectedWizard();
    expect(await wizard.connect()).toBe(false);
    fake.emit(
      device('dev2', {
        transport: { kind: 'serial', port: '/dev/ttyUSB0', baud: 921600 },
      }),
    );
    expect(wizard.portInUse('/dev/ttyUSB0')).toBe('dev2');
    wizard.choose({ kind: 'serial', port: '/dev/ttyUSB0' });
    expect(wizard.state.choice).toBeNull();
  });

  it('forgets a chosen port that disappears on refresh', async () => {
    const fake = new FakeClient();
    const wizard = new ConnectWizard(fake.api);
    wizard.open();
    await settle();
    wizard.choose({ kind: 'serial', port: '/dev/ttyACM0' });
    fake.ports = [PORT_A]; // unplugged
    await wizard.refreshPorts();
    expect(wizard.state.choice).toBeNull();
    wizard.choose({ kind: 'fake' });
    await wizard.refreshPorts();
    expect(wizard.state.choice).toEqual({ kind: 'fake' });
  });

  it('takes a typed port path, trims it, and keeps it over a refresh', async () => {
    const fake = new FakeClient();
    const wizard = new ConnectWizard(fake.api);
    wizard.open();
    await settle();
    wizard.choose({ kind: 'serial', port: '   ', typed: true });
    expect(wizard.state.choice).toBeNull();
    wizard.choose({ kind: 'serial', port: ' /dev/pts/7 ', typed: true });
    await wizard.refreshPorts(); // ptys aren't listed
    expect(wizard.state.choice).toEqual({ kind: 'serial', port: '/dev/pts/7', typed: true });
    await wizard.connect();
    expect(fake.requests.at(-1)).toEqual({
      type: 'hw.connect',
      transport: 'serial',
      port: '/dev/pts/7',
      baud: 921_600,
    });
  });

  it('keeps the simulated channel count between 1 and 7', () => {
    const wizard = new ConnectWizard(new FakeClient().api);
    wizard.setFakeChannels(12);
    expect(wizard.state.fakeChannels).toBe(7);
    wizard.setFakeChannels(0);
    expect(wizard.state.fakeChannels).toBe(1);
  });

  it('a list error is shown, not thrown', async () => {
    const fake = new FakeClient();
    fake.answer = () => new WsRequestError('DISCONNECTED', 'the connection to the backend was lost');
    const wizard = new ConnectWizard(fake.api);
    wizard.open();
    await settle();
    expect(wizard.state.error?.code).toBe('DISCONNECTED');
    expect(wizard.state.busy).toBeNull();
  });
});

// ---- devices that are already there, and devices that go away -----------

describe('devices connected elsewhere', () => {
  it('opens on ② when a device is already connected (e.g. after a reload)', async () => {
    const fake = new FakeClient();
    const wizard = new ConnectWizard(fake.api);
    fake.emit(device('dev7', { control: 'other' }));
    wizard.open();
    expect(wizard.state.step).toBe('identify');
    expect(wizard.state.device).toMatchObject({
      device: 'dev7',
      control: 'other',
    });
    expect(fake.requests).toEqual([]); // no port list needed
  });

  it('can switch to a device from the "already connected" list', async () => {
    const { wizard, fake } = await connectedWizard();
    fake.emit(device('dev2', { channels: 4, control: 'none' }));
    wizard.goTo('port');
    wizard.useDevice('dev2');
    expect(wizard.state).toMatchObject({ step: 'identify' });
    expect(wizard.state.device?.device).toBe('dev2');
    expect(wizard.channels()).toEqual([0, 1, 2, 3]);
  });

  it('goes back to ① with a notice when its device disconnects', async () => {
    const { wizard, fake } = await connectedWizard();
    fake.emit(
      device('dev1', {
        status: 'disconnected',
        reason: 'the link was lost (unplugged?)',
      }),
    );
    expect(wizard.state).toMatchObject({
      step: 'port',
      device: null,
      notice: 'fake-device was disconnected: the link was lost (unplugged?).',
    });
    expect(wizard.state.devices).toEqual([]);
  });

  it('ignores other devices going away', async () => {
    const { wizard, fake } = await connectedWizard();
    fake.emit(device('dev2'));
    fake.emit(device('dev2', { status: 'disconnected' }));
    expect(wizard.state).toMatchObject({ step: 'identify', notice: null });
    expect(wizard.state.devices.map((d) => d.device)).toEqual(['dev1']);
  });

  it('follows control and fault changes of its device', async () => {
    const { wizard, fake } = await connectedWizard();
    fake.emit({
      ...device('dev1', { control: 'other' }),
      faults: [{ channel: 0, code: 'OVERCURRENT' }],
    });
    expect(wizard.state.device).toMatchObject({
      control: 'other',
      faults: [{ channel: 0, code: 'OVERCURRENT' }],
    });
  });

  it('tracks the link of its own device only', async () => {
    const { wizard, fake } = await connectedWizard();
    fake.emit({ v: 1, type: 'hw.status', device: 'dev9', link: 'lost' });
    expect(wizard.state.link).toBeNull();
    fake.emit({
      v: 1,
      type: 'hw.status',
      device: 'dev1',
      link: 'ok',
      rtt_ms: 3.2,
    });
    expect(wizard.state.link).toMatchObject({ link: 'ok', rtt_ms: 3.2 });
  });

  it('disconnects on request; an observer sees why it may not', async () => {
    const { wizard, fake } = await connectedWizard();
    await wizard.disconnect();
    expect(fake.requests.at(-1)).toEqual({
      type: 'hw.disconnect',
      device: 'dev1',
    });
    expect(wizard.state).toMatchObject({ step: 'port', device: null });

    fake.emit(device('dev3', { control: 'other' }));
    wizard.useDevice('dev3');
    fake.answer = () => new WsRequestError('HW_BUSY', "device 'dev3' is controlled from another window or tab.");
    await wizard.disconnect();
    expect(wizard.state.error?.code).toBe('HW_BUSY');
    expect(wizard.state.device?.device).toBe('dev3');
  });
});

// ---- STOP ------------------------------------------------------------------

describe('STOP', () => {
  it('sends hw.stop right away, from any tab', async () => {
    const fake = new FakeClient();
    const wizard = new ConnectWizard(fake.api);
    fake.emit(device('dev1', { control: 'other' }));
    expect(wizard.stop()).toBe(true);
    expect(fake.sent).toEqual([{ type: 'hw.stop' }]);
    expect(fake.requests).toEqual([]); // not queued behind a request
  });

  it('reports when it could not be sent', () => {
    const fake = new FakeClient();
    fake.open = false;
    expect(new ConnectWizard(fake.api).stop()).toBe(false);
  });
});

// ---- ③ mapping -------------------------------------------------------------

describe('step ③: mapping joints to channels', () => {
  it('suggests joint i on channel i, as far as the channels go', async () => {
    const { wizard } = await connectedWizard(2);
    wizard.goTo('map');
    expect(wizard.state.step).toBe('map');
    expect(wizard.state.rows.map((r) => [r.joint, r.channel, r.unit])).toEqual([
      ['q1', 0, 'deg'],
      ['q2', 1, 'deg'],
      ['q3', null, 'mm'],
    ]);
  });

  it("prefills from the robot file's hardware blocks", async () => {
    const joints = [
      joint('q1', {
        device: 'arm',
        channel: 1,
        gear_ratio: 5.18,
        direction: -1,
        zero_offset: 0.2,
      }),
      joint('q2'),
      joint('q3', { channel: 9 }),
    ];
    const { wizard } = await connectedWizard(3, joints);
    expect(
      wizard.state.rows.map((r) => [r.channel, r.gear_ratio, r.direction, r.zero_offset, r.fromRobotFile]),
    ).toEqual([
      [1, 5.18, -1, 0.2, true],
      [null, 1, 1, 0, false], // no suggestion once the file says anything
      [null, 1, 1, 0, true], // channel 9 doesn't exist on this device
    ]);
  });

  it('prefers the mapping the backend already holds', async () => {
    const fake = new FakeClient();
    const wizard = new ConnectWizard(fake.api); // e.g. after a reload: mapping and device arrive first
    fake.emit({
      v: 1,
      type: 'hw.mapping',
      joints: [
        {
          joint: 'q2',
          device: 'dev1',
          channel: 2,
          gear_ratio: 3,
          direction: -1,
          zero_offset: 0,
        },
      ],
    });
    fake.emit(device('dev1', { channels: 3 }));
    wizard.setJoints(JOINTS);
    wizard.open();
    expect(wizard.state.rows.map((r) => r.channel)).toEqual([null, 2, null]);
  });

  it('checks the rows before sending anything', async () => {
    const { wizard, fake } = await connectedWizard(3);
    wizard.goTo('map');
    wizard.setRow('q2', { channel: 0 });
    wizard.setRow('q3', { channel: 2, gear_ratio: 0 });
    const sent = fake.requests.length;
    expect(await wizard.saveMapping()).toBe(false);
    expect(fake.requests.length).toBe(sent);
    expect(wizard.state.rows.map((r) => r.error)).toEqual([
      null,
      'Channel 0 is already used by Q1.',
      'The gear ratio must be a number other than 0.',
    ]);
    wizard.setRow('q2', { channel: 1 }); // editing a row clears its error
    expect(wizard.state.rows[1]!.error).toBeNull();
  });

  it('saves every mapped joint, then goes to ④', async () => {
    const { wizard, fake } = await connectedWizard(3);
    wizard.goTo('map');
    wizard.setRow('q1', { gear_ratio: 5, direction: -1, zero_offset: 0.1 });
    await wizard.next();
    expect(fake.requests.filter((r) => r.type === 'hw.map')).toEqual([
      {
        type: 'hw.map',
        joint: 'q1',
        device: 'dev1',
        channel: 0,
        gear_ratio: 5,
        direction: -1,
        zero_offset: 0.1,
      },
      {
        type: 'hw.map',
        joint: 'q2',
        device: 'dev1',
        channel: 1,
        gear_ratio: 1,
        direction: 1,
        zero_offset: 0,
      },
      {
        type: 'hw.map',
        joint: 'q3',
        device: 'dev1',
        channel: 2,
        gear_ratio: 1,
        direction: 1,
        zero_offset: 0,
      },
    ]);
    expect(wizard.state.step).toBe('test');
    expect(wizard.state.mapped.map((m) => m.joint)).toEqual(['q1', 'q2', 'q3']);
  });

  it('frees channels before reusing them, and skips joints that did not change', async () => {
    const { wizard, fake } = await connectedWizard(2);
    wizard.goTo('map');
    await wizard.saveMapping(); // q1 → 0, q2 → 1
    const before = fake.requests.length;
    wizard.setRow('q1', { channel: 1 }); // swap
    wizard.setRow('q2', { channel: 0 });
    expect(await wizard.saveMapping()).toBe(true);
    expect(fake.requests.slice(before)).toEqual([
      { type: 'hw.map', joint: 'q1' },
      { type: 'hw.map', joint: 'q2' },
      {
        type: 'hw.map',
        joint: 'q1',
        device: 'dev1',
        channel: 1,
        gear_ratio: 1,
        direction: 1,
        zero_offset: 0,
      },
      {
        type: 'hw.map',
        joint: 'q2',
        device: 'dev1',
        channel: 0,
        gear_ratio: 1,
        direction: 1,
        zero_offset: 0,
      },
    ]);
    const again = fake.requests.length;
    expect(await wizard.saveMapping()).toBe(true);
    expect(fake.requests.length).toBe(again); // nothing changed, nothing sent
  });

  it('puts a refusal from the backend on its row and stays on ③', async () => {
    const { wizard, fake } = await connectedWizard(2);
    wizard.goTo('map');
    fake.answer = (msg) =>
      msg.type === 'hw.map' && msg.joint === 'q2'
        ? new WsRequestError('BAD_MESSAGE', "device 'dev1' has 2 channel(s): 0 to 1")
        : { v: 1, type: 'hw.mapping', joints: [] };
    await wizard.next();
    expect(wizard.state.step).toBe('map');
    expect(wizard.state.rows.map((r) => r.error)).toEqual([null, "device 'dev1' has 2 channel(s): 0 to 1", null]);
    expect(wizard.state.busy).toBeNull();
  });

  it('a new robot gets new rows; a cleared backend mapping is followed', async () => {
    const { wizard, fake } = await connectedWizard(2);
    wizard.goTo('map');
    await wizard.saveMapping();
    fake.emit({ v: 1, type: 'hw.mapping', joints: [] }); // the backend dropped it (new robot)
    wizard.setJoints([joint('shoulder')]);
    expect(wizard.state.mapped).toEqual([]);
    expect(wizard.state.rows.map((r) => [r.joint, r.channel])).toEqual([['shoulder', 0]]);
  });
});

// ---- moving between steps ---------------------------------------------------

describe('several devices and reconnects', () => {
  it("leaves another device's joints alone and doesn't suggest moving them", async () => {
    const { wizard, fake } = await connectedWizard(3); // dev1
    wizard.goTo('map');
    wizard.setRow('q2', { channel: null });
    wizard.setRow('q3', { channel: null });
    await wizard.saveMapping(); // q1 on dev1
    fake.mapping.push({ joint: 'q2', device: 'board-a', channel: 0, gear_ratio: 1, direction: 1, zero_offset: 0 });
    fake.emit({ v: 1, type: 'hw.mapping', joints: [...fake.mapping] });
    fake.emit(device('board-a', { control: 'you' }));
    wizard.goTo('port');
    wizard.useDevice('board-a');
    wizard.goTo('port');
    wizard.useDevice('dev1');
    wizard.goTo('map');
    expect(wizard.state.rows.map((r) => [r.joint, r.channel, r.otherDevice])).toEqual([
      ['q1', 0, null],
      ['q2', null, 'board-a'],
      ['q3', null, null],
    ]);
    const before = fake.requests.length;
    wizard.setRow('q1', { gear_ratio: 2 });
    expect(await wizard.saveMapping()).toBe(true);
    const sent = fake.requests.slice(before);
    expect(sent.some((r) => r.type === 'hw.map' && r.joint === 'q2')).toBe(false);
    expect(fake.mapping.find((m) => m.joint === 'q2')?.device).toBe('board-a');
  });

  it('moves a joint from another device when asked to', async () => {
    const { wizard, fake } = await connectedWizard(3);
    fake.mapping = [{ joint: 'q1', device: 'board-a', channel: 0, gear_ratio: 1, direction: 1, zero_offset: 0 }];
    fake.emit({ v: 1, type: 'hw.mapping', joints: [...fake.mapping] });
    wizard.goTo('map');
    expect(wizard.state.rows.map((r) => r.channel)).toEqual([null, 1, 2]); // q1 isn't suggested away
    wizard.setRow('q3', { channel: null });
    wizard.setRow('q1', { channel: 2 });
    const before = fake.requests.length;
    expect(await wizard.saveMapping()).toBe(true);
    expect(fake.requests.slice(before, before + 1)).toEqual([{ type: 'hw.map', joint: 'q1' }]);
    expect(fake.mapping.find((m) => m.joint === 'q1')).toMatchObject({ device: 'dev1', channel: 2 });
  });

  it('reset() forgets the old session and starts over on ①', async () => {
    const { wizard, fake } = await connectedWizard(2);
    wizard.goTo('map');
    await wizard.saveMapping();
    fake.emit({ v: 1, type: 'hw.status', device: 'dev1', link: 'ok' });
    const before = fake.requests.length;
    wizard.reset();
    expect(wizard.state).toMatchObject({
      step: 'port',
      device: null,
      devices: [],
      link: null,
      mapped: [],
      rows: [],
      busy: 'ports', // open, so it lists the ports again
      notice: 'The connection to the backend restarted. Pick your device again.',
    });
    await settle();
    expect(fake.requests.slice(before).map((r) => r.type)).toEqual(['hw.ports.list']);
    // The new session tells us the device is still there (another tab kept it).
    fake.emit(device('dev1', { control: 'other' }));
    wizard.useDevice('dev1');
    expect(wizard.state.device).toMatchObject({ device: 'dev1', control: 'other' });
  });
});

describe('navigation', () => {
  it('only goes where it makes sense', async () => {
    const fake = new FakeClient();
    const wizard = new ConnectWizard(fake.api);
    expect(['port', 'identify', 'map', 'test'].map((s) => wizard.canGoTo(s as never))).toEqual([
      true,
      false,
      false,
      false,
    ]);
    wizard.goTo('map');
    expect(wizard.state.step).toBe('port');
  });

  it('skips ③ when no robot is loaded', async () => {
    const { wizard } = await connectedWizard(2, []);
    expect(wizard.canGoTo('map')).toBe(false);
    await wizard.next(); // ② → ④
    expect(wizard.state.step).toBe('test');
    wizard.back(); // ④ → ②
    expect(wizard.state.step).toBe('identify');
    wizard.back();
    expect(wizard.state.step).toBe('port');
    await wizard.next(); // ① with a device and no new choice: continue with it
    expect(wizard.state.step).toBe('identify');
  });

  it('Done closes the wizard; the device stays connected', async () => {
    const { wizard } = await connectedWizard(2);
    wizard.goTo('test');
    await wizard.next();
    expect(wizard.state.open).toBe(false);
    expect(wizard.state.device?.device).toBe('dev1');
  });

  it('notifies subscribers and stops after dispose', async () => {
    const fake = new FakeClient();
    const wizard = new ConnectWizard(fake.api);
    const seen: string[] = [];
    const off = wizard.subscribe((s) => seen.push(s.step));
    wizard.close();
    expect(seen.length).toBe(1);
    off();
    wizard.dispose();
    fake.emit(device('dev1'));
    expect(wizard.state.devices).toEqual([]);
  });
});

// ---- ④ test and enable --------------------------------------------------

const DEG = Math.PI / 180;

/**
 * Connected, q1..q3 mapped on channels 0..2, at step ④. With `zeroed`, every joint the
 * device can zero has had *Set zero here* (the motors can't go on before, SAFETY.md rule 8).
 */
async function atTest(
  setup?: (fake: FakeClient) => void,
  { zeroed = false } = {},
): Promise<{ wizard: ConnectWizard; fake: FakeClient }> {
  const { wizard, fake } = await connectedWizard(3, JOINTS, setup);
  wizard.goTo('map');
  await wizard.next(); // Save mapping → ④
  expect(wizard.state.step).toBe('test');
  if (zeroed) await zeroAll(wizard);
  return { wizard, fake };
}

/** *Set zero here* on every row whose device can set a zero (motors off). */
async function zeroAll(wizard: ConnectWizard): Promise<void> {
  for (const r of wizard.state.test.rows) {
    if (wizard.canSetZero(r.joint)) expect(await wizard.setZero(r.joint)).toBe(true);
  }
}

/** At step ④ with every joint zeroed and the motors on. */
async function motorsOn(setup?: (fake: FakeClient) => void): Promise<{ wizard: ConnectWizard; fake: FakeClient }> {
  const { wizard, fake } = await atTest(setup, { zeroed: true });
  expect(await wizard.motorsOn()).toBe(true);
  return { wizard, fake };
}

const after = (fake: FakeClient, n: number) => fake.requests.slice(n);
const row = (wizard: ConnectWizard, joint: string) => wizard.state.test.rows.find((r) => r.joint === joint)!;

describe('step ④: test and enable', () => {
  afterEach(() => {
    vi.useRealTimers();
  });

  it('has one row per mapped joint, in joint order, all unchecked', async () => {
    const { wizard } = await atTest();
    expect(wizard.state.test.rows.map((r) => [r.joint, r.label, r.unit, r.prismatic, r.checked])).toEqual([
      ['q1', 'Q1', 'deg', false, false],
      ['q2', 'Q2', 'deg', false, false],
      ['q3', 'Q3', 'mm', true, false],
    ]);
    expect(wizard.state.test).toMatchObject({ mode: 'simulation', enabled: false, busy: null, error: null });
    expect(wizard.allChecked()).toBe(false);
  });

  it('turns the motors on: hardware mode first, then hw.enable', async () => {
    const { wizard, fake } = await atTest(undefined, { zeroed: true });
    const n = fake.requests.length;
    expect(await wizard.motorsOn()).toBe(true);
    expect(after(fake, n)).toEqual([{ type: 'session.set_mode', mode: 'hardware' }, { type: 'hw.enable' }]);
    expect(wizard.state.test).toMatchObject({ mode: 'hardware', enabled: true, busy: null });
    expect(wizard.state.test.announce).toContain('Motors on');
    // Already in hardware mode: only hw.enable.
    await wizard.motorsOff();
    const m = fake.requests.length;
    await wizard.motorsOn();
    expect(after(fake, m).map((r) => r.type)).toEqual(['hw.enable']);
  });

  it('jog sends hw.jog with ±5° (0.0873 rad), or ±5 mm for a prismatic joint', async () => {
    const { wizard, fake } = await motorsOn();
    const n = fake.requests.length;
    await wizard.jog('q1', 1);
    await wizard.jog('q1', -1);
    await wizard.jog('q3', 1);
    const jogs = after(fake, n) as { type: string; joint: string; delta: number }[];
    expect(jogs.map((j) => [j.type, j.joint])).toEqual([
      ['hw.jog', 'q1'],
      ['hw.jog', 'q1'],
      ['hw.jog', 'q3'],
    ]);
    expect(jogs[0]!.delta).toBeCloseTo(0.0873, 4);
    expect(jogs[1]!.delta).toBeCloseTo(-0.0873, 4);
    expect(jogs[2]!.delta).toBe(0.005);
    expect(JOG_ANGLE).toBeLessThanOrEqual(5 * DEG); // never more than the backend allows
  });

  it('does not jog with the motors off', async () => {
    const { wizard, fake } = await atTest();
    const n = fake.requests.length;
    expect(await wizard.jog('q1', 1)).toBe(false);
    expect(after(fake, n)).toEqual([]);
  });

  it('shows the measured position before and after, and the change in degrees', async () => {
    const { wizard, fake } = await motorsOn();
    fake.q = [10 * DEG, 0, 0];
    fake.qCmd = [...fake.q];
    fake.emit(fake.state());
    await wizard.jog('q1', 1);
    let jog = row(wizard, 'q1').jog!;
    expect(jog.settled).toBe(false);
    expect(formatValue(jog.before, 'deg')).toBe('10.0°');
    expect(formatValue(jog.target, 'deg')).toBe('15.0°');
    // Half-way: still moving, the change shows what it did so far.
    fake.q = [12.5 * DEG, 0, 0];
    fake.emit(fake.state());
    const now = () => wizard.state.test.measured![0]!;
    expect(formatValue(now() - jog.before, 'deg', true)).toBe('+2.5°');
    expect(row(wizard, 'q1').jog!.settled).toBe(false);
    fake.arrive();
    jog = row(wizard, 'q1').jog!;
    expect(jog.settled).toBe(true);
    expect(formatValue(now() - jog.before, 'deg', true)).toBe('+5.0°');
    expect(wizard.state.test.announce).toBe('Q1 moved +5.0°, from 10.0° to 15.0°. Did it move the right way?');
  });

  it('shows the result after a while even if the target is never reached', async () => {
    const { wizard, fake } = await motorsOn();
    vi.useFakeTimers({ toFake: ['setTimeout', 'clearTimeout'] });
    await wizard.jog('q2', -1);
    fake.q = [0, -1 * DEG, 0]; // stalled after 1°
    fake.emit(fake.state());
    expect(row(wizard, 'q2').jog!.settled).toBe(false);
    vi.advanceTimersByTime(SETTLE_TIMEOUT_MS);
    expect(row(wizard, 'q2').jog!.settled).toBe(true);
    expect(wizard.state.test.announce).toBe(
      "Q2 moved −1.0°, from 0.0° to −1.0°. Did it move the right way? It didn't reach its target.",
    );
  });

  it('Yes checks the row; every row checked unlocks Enable motors', async () => {
    const { wizard, fake } = await motorsOn();
    wizard.confirm('q1'); // not jogged yet: nothing to confirm
    expect(row(wizard, 'q1').checked).toBe(false);
    for (const j of ['q1', 'q2', 'q3']) {
      await wizard.jog(j, 1);
      fake.arrive();
      wizard.confirm(j);
    }
    expect(wizard.state.test.rows.every((r) => r.checked)).toBe(true);
    expect(wizard.allChecked()).toBe(true);
    expect(wizard.state.test.announce).toContain('Every joint is checked');
  });

  it('flip = hw.disable, then hw.map with the direction reversed, and no automatic enable', async () => {
    const { wizard, fake } = await motorsOn();
    await wizard.jog('q1', 1);
    fake.arrive();
    const n = fake.requests.length;
    expect(await wizard.flip('q1')).toBe(true);
    expect(after(fake, n)).toEqual([
      { type: 'hw.disable' },
      { type: 'hw.map', joint: 'q1', device: 'dev1', channel: 0, gear_ratio: 1, direction: -1, zero_offset: 0 },
    ]);
    expect(wizard.state.test.enabled).toBe(false);
    expect(wizard.state.mapped.find((m) => m.joint === 'q1')!.direction).toBe(-1);
    expect(row(wizard, 'q1')).toMatchObject({ direction: -1, checked: false, jog: null });
    expect(row(wizard, 'q1').note).toContain('Turn the motors on again');
    expect(wizard.state.test.notice).toBeNull(); // our own disable isn't a surprise
    // Flipping back restores direction 1.
    await wizard.flip('q1');
    expect(fake.requests.at(-1)).toMatchObject({ type: 'hw.map', joint: 'q1', direction: 1 });
    expect(fake.types().filter((t) => t === 'hw.enable')).toHaveLength(1); // only the first, by the user
  });

  it('set zero is refused while enabled, with the hint; with the motors off it sends hw.set_zero', async () => {
    const { wizard, fake } = await motorsOn();
    const n = fake.requests.length;
    expect(await wizard.setZero('q1')).toBe(false);
    expect(after(fake, n)).toEqual([]); // nothing sent
    expect(row(wizard, 'q1')).toMatchObject({
      zeroNeedsOff: true,
      error: {
        code: 'HW_NOT_READY',
        message: 'A zero can only be set with the motors off.',
        hint: 'Turn the motors off, then press Set zero here again.',
      },
    });
    await wizard.motorsOff(); // the row's "Turn motors off"
    expect(row(wizard, 'q1')).toMatchObject({ zeroNeedsOff: false, error: null });
    expect(await wizard.setZero('q1')).toBe(true);
    expect(fake.requests.at(-1)).toEqual({ type: 'hw.set_zero', joint: 'q1' });
    expect(row(wizard, 'q1').note).toBe('Zero set: Q1 reads 0.0° at this position.');
  });

  it("set zero: the backend's refusal is shown in plain words too", async () => {
    const { wizard, fake } = await atTest();
    fake.answer = (msg) =>
      msg.type === 'hw.set_zero'
        ? new WsRequestError('HW_BUSY', "device 'dev1' is controlled from another window or tab")
        : new WsRequestError('BAD_MESSAGE', 'unexpected');
    expect(await wizard.setZero('q2')).toBe(false);
    expect(row(wizard, 'q2').error).toMatchObject({
      code: 'HW_BUSY',
      message: 'Another window or tab controls this device.',
      details: ["device 'dev1' is controlled from another window or tab"],
    });
    expect(row(wizard, 'q2').zeroNeedsOff).toBe(false);
  });

  it.each<[ErrorCode, string, string[], string, string]>([
    [
      'HW_NOT_READY',
      'no position telemetry for q2',
      ['q2'],
      "The motors can't be turned on yet.",
      'Every joint needs a channel',
    ],
    [
      'HW_FAULT',
      'a fault is latched (dev1 channel 1: ENCODER)',
      ['dev1 channel 1: ENCODER'],
      'The board reports a fault, so the motors stay off.',
      'Clear fault',
    ],
    ['HW_BUSY', 'controlled elsewhere', [], 'Another window or tab controls this device.', 'STOP'],
    ['HW_NOT_CONNECTED', 'no device dev1', [], "The device isn't connected anymore.", 'connect it again'],
  ])('enable refused with %s: plain words, with the details', async (code, message, details, words, hint) => {
    const { wizard, fake } = await atTest(undefined, { zeroed: true });
    const backend = fake.answer;
    fake.answer = (msg) =>
      msg.type === 'hw.enable' ? new WsRequestError(code, message, 'a technical hint', details) : backend(msg);
    expect(await wizard.motorsOn()).toBe(false);
    const error = wizard.state.test.error!;
    expect(error).toMatchObject({ code, message: words, details: [message, ...details] });
    expect(error.hint).toContain(hint);
    expect(wizard.state.test).toMatchObject({ enabled: false, busy: null });
    // Enable motors at the end shows them the same way, and the wizard stays open.
    expect(await wizard.finish()).toBe(false);
    expect(wizard.state.test.error!.message).toBe(words);
    expect(wizard.state.open).toBe(true);
  });

  it('Enable motors closes the wizard with the motors on', async () => {
    const { wizard, fake } = await motorsOn();
    for (const j of ['q1', 'q2', 'q3']) {
      await wizard.jog(j, 1);
      fake.arrive();
      wizard.confirm(j);
    }
    const n = fake.requests.length;
    await wizard.next(); // the primary button: Enable motors
    expect(after(fake, n)).toEqual([{ type: 'hw.enable' }]); // already on: the same reply, nothing else
    expect(wizard.state.open).toBe(false);
    expect(wizard.state.test.enabled).toBe(true);
  });

  it('Skip tests warns first, then enables without testing', async () => {
    const { wizard, fake } = await atTest(undefined, { zeroed: true });
    wizard.skipTests();
    expect(wizard.state.test.confirmSkip).toBe(true);
    wizard.cancelSkip();
    expect(wizard.state.test.confirmSkip).toBe(false);
    wizard.skipTests();
    const n = fake.requests.length;
    expect(await wizard.finish()).toBe(true);
    expect(after(fake, n).map((r) => r.type)).toEqual(['session.set_mode', 'hw.enable']);
    expect(wizard.state).toMatchObject({ open: false, test: { enabled: true, confirmSkip: false } });
  });

  it('Done before every joint is checked closes with the motors off', async () => {
    const { wizard, fake } = await motorsOn();
    const n = fake.requests.length;
    await wizard.next();
    expect(after(fake, n)).toEqual([{ type: 'hw.disable' }]);
    expect(wizard.state.open).toBe(false);
    expect(wizard.state.test.enabled).toBe(false);
  });

  it('Back to ③ turns the motors off: a mapping change needs them off', async () => {
    const { wizard, fake } = await motorsOn();
    wizard.back();
    await settle();
    expect(wizard.state.step).toBe('map');
    expect(fake.types().at(-1)).toBe('hw.disable');
    expect(wizard.state.test.enabled).toBe(false);
  });

  it('STOP (or a fault) from anywhere turns the motors off with a notice', async () => {
    const { wizard, fake } = await motorsOn();
    fake.enabled = false;
    fake.emit({ v: 1, type: 'hw.motion', enabled: false, speed: 0.25 });
    expect(wizard.state.test.enabled).toBe(false);
    expect(wizard.state.test.notice).toContain('The motors turned off');
    const n = fake.requests.length;
    expect(await wizard.jog('q1', 1)).toBe(false);
    expect(after(fake, n)).toEqual([]);
    // Turning them on again clears the notice.
    await wizard.motorsOn();
    expect(wizard.state.test.notice).toBeNull();
  });

  it('follows the mode: leaving hardware mode means motors off, no readings', async () => {
    const { wizard, fake } = await motorsOn();
    fake.emit(fake.state());
    expect(wizard.state.test.measured).toEqual([0, 0, 0]);
    fake.emit({ v: 1, type: 'session.mode', mode: 'simulation' });
    expect(wizard.state.test).toMatchObject({ mode: 'simulation', enabled: false, measured: null });
  });

  it('redraws for the state stream only when something shown changes', async () => {
    const { wizard, fake } = await motorsOn();
    fake.emit(fake.state());
    let redraws = 0;
    wizard.subscribe(() => redraws++);
    for (let k = 0; k < 30; k++) fake.emit(fake.state()); // a second of an idle robot
    expect(redraws).toBe(0);
    fake.q = [0.01 * DEG, 0, 0]; // below the 0.1° shown
    fake.emit(fake.state());
    expect(redraws).toBe(0);
    fake.q = [1 * DEG, 0, 0];
    fake.emit(fake.state());
    expect(redraws).toBe(1);
    expect(wizard.state.test.measured).toEqual([1 * DEG, 0, 0]);
  });

  it('Turn on motors waits until every joint has its zero: it says why and sends nothing', async () => {
    const { wizard, fake } = await atTest();
    expect(wizard.zeros()).toEqual({ pending: ['q1', 'q2', 'q3'], total: 3 });
    const n = fake.requests.length;
    expect(await wizard.motorsOn()).toBe(false);
    expect(await wizard.finish()).toBe(false); // nor Enable motors / Enable without testing
    expect(after(fake, n)).toEqual([]);
    expect(wizard.state.test.error).toMatchObject({
      code: 'HW_NOT_HOMED',
      message: 'Set zero on every joint first (0 of 3 done).',
      hint: expect.stringMatching(/move each joint by hand to its zero position, then press Set zero here/),
    });
    expect(wizard.state.test.announce).toBe('Set zero on every joint first (0 of 3 done).');

    expect(await wizard.setZero('q2')).toBe(true);
    expect(wizard.isZeroed('q2')).toBe(true);
    expect(wizard.isZeroed('q1')).toBe(false);
    expect(wizard.zeros()).toEqual({ pending: ['q1', 'q3'], total: 3 });
    expect(await wizard.motorsOn()).toBe(false);
    expect(wizard.state.test.error!.message).toBe('Set zero on every joint first (1 of 3 done).');

    await wizard.setZero('q1');
    await wizard.setZero('q3');
    expect(wizard.zeros().pending).toEqual([]);
    expect(await wizard.motorsOn()).toBe(true);
    expect(wizard.state.test.error).toBeNull();
  });

  it("HW_NOT_HOMED (the board restarted and lost its zeros): the backend's words, and those joints need a zero again", async () => {
    const { wizard, fake } = await atTest(undefined, { zeroed: true });
    fake.homed.delete('q1'); // the board restarted between Set zero and Enable
    fake.homed.delete('q3');
    expect(await wizard.motorsOn()).toBe(false);
    expect(wizard.state.test.error).toEqual({
      code: 'HW_NOT_HOMED',
      message: "Q1, q3 aren't homed: the motors can't be enabled until every joint is.",
      hint: 'Move each joint to its zero with the motors off, then press Set zero here (hw.set_zero).',
    });
    expect(wizard.zeros()).toEqual({ pending: ['q1', 'q3'], total: 3 });
    expect(wizard.isZeroed('q2')).toBe(true);
    // Pressing it again sends nothing until they are zeroed.
    const n = fake.requests.length;
    expect(await wizard.motorsOn()).toBe(false);
    expect(after(fake, n)).toEqual([]);
    await wizard.setZero('q1');
    await wizard.setZero('q3');
    expect(await wizard.motorsOn()).toBe(true);
  });

  it('forgets the zeros when the device disconnects, a robot is loaded, or a joint moves to another channel', async () => {
    const { wizard, fake } = await atTest(undefined, { zeroed: true });
    expect(wizard.zeros().pending).toEqual([]);
    // Another channel for q3: its zero was for the old one.
    fake.mapping = fake.mapping.map((m) => (m.joint === 'q3' ? { ...m, channel: 1 } : m));
    fake.emit({ v: 1, type: 'hw.mapping', joints: [...fake.mapping] });
    expect(wizard.zeros().pending).toEqual(['q3']);
    // A robot load starts over.
    wizard.setJoints(JOINTS);
    expect(wizard.state.zeroed).toEqual([]);

    const again = await atTest(undefined, { zeroed: true });
    again.fake.emit(device('dev1', { status: 'disconnected', reason: 'unplugged' }));
    expect(again.wizard.state.zeroed).toEqual([]);
    // Connected again (a fresh board): still none.
    again.fake.emit(device('dev1'));
    expect(again.wizard.state.zeroed).toEqual([]);
    // A plain update of a connected device (control, faults) keeps them.
    const kept = await atTest(undefined, { zeroed: true });
    kept.fake.emit(device('dev1', { control: 'you' }));
    expect(kept.wizard.state.zeroed.map((z) => z.joint)).toEqual(['q1', 'q2', 'q3']);
    kept.wizard.reset(); // a new backend session
    expect(kept.wizard.state.zeroed).toEqual([]);
  });

  it('a board without set_zero needs no zeros: its joints count as fine', async () => {
    const { wizard, fake } = await atTest((f) => (f.deviceCaps = { features: [] }));
    expect(wizard.zeros()).toEqual({ pending: [], total: 0 });
    expect(await wizard.motorsOn()).toBe(true);
    expect(fake.types().filter((t) => t === 'hw.set_zero')).toEqual([]);
  });

  it('reset() clears step ④', async () => {
    const { wizard, fake } = await motorsOn();
    await wizard.jog('q1', 1);
    fake.arrive();
    wizard.confirm('q1');
    wizard.skipTests();
    wizard.reset();
    expect(wizard.state.test).toEqual({
      mode: 'simulation',
      enabled: false,
      measured: null,
      rows: [],
      busy: null,
      error: null,
      notice: null,
      announce: '',
      confirmSkip: false,
    });
    expect(wizard.state.step).toBe('port');
  });

  it('a device that goes away clears the rows and the motors', async () => {
    const { wizard, fake } = await motorsOn();
    fake.emit(device('dev1', { status: 'disconnected', reason: 'unplugged' }));
    expect(wizard.state.test).toMatchObject({ enabled: false, rows: [], measured: null });
  });
});

// ---- the view: a small DOM, just enough for the dialog ---------------------
// (The unit tests run in Node; this stands in for the browser's DOM.)

class FakeNode {
  parentNode: FakeElement | null = null;
  remove(): void {
    if (!this.parentNode) return;
    const kids = this.parentNode.childNodes;
    kids.splice(kids.indexOf(this), 1);
    this.parentNode = null;
  }
  get textContent(): string {
    return '';
  }
}

class FakeText extends FakeNode {
  constructor(public data: string) {
    super();
  }
  override get textContent(): string {
    return this.data;
  }
}

class FakeElement extends FakeNode {
  readonly childNodes: FakeNode[] = [];
  readonly attrs = new Map<string, string>();
  private readonly listeners = new Map<string, ((ev: unknown) => void)[]>();
  constructor(
    readonly doc: FakeDocument,
    readonly tagName: string,
  ) {
    super();
  }
  get id(): string {
    return this.attrs.get('id') ?? '';
  }
  set className(v: string) {
    this.attrs.set('class', v);
  }
  get className(): string {
    return this.attrs.get('class') ?? '';
  }
  readonly classList = { add: (c: string) => (this.className = `${this.className} ${c}`.trim()) };
  setAttribute(k: string, v: string): void {
    this.attrs.set(k, v);
  }
  getAttribute(k: string): string | null {
    return this.attrs.get(k) ?? null;
  }
  removeAttribute(k: string): void {
    this.attrs.delete(k);
  }
  append(...nodes: (FakeNode | string)[]): void {
    for (const n of nodes) this.appendChild(typeof n === 'string' ? new FakeText(n) : n);
  }
  appendChild(n: FakeNode): FakeNode {
    n.remove();
    n.parentNode = this;
    this.childNodes.push(n);
    return n;
  }
  before(...nodes: FakeNode[]): void {
    const parent = this.parentNode!;
    for (const n of nodes) {
      n.remove();
      n.parentNode = parent;
      parent.childNodes.splice(parent.childNodes.indexOf(this), 0, n);
    }
  }
  contains(n: unknown): boolean {
    for (let x = n as FakeNode | null; x; x = x.parentNode) if (x === this) return true;
    return false;
  }
  override get textContent(): string {
    return this.childNodes.map((n) => n.textContent).join('');
  }
  override set textContent(v: string) {
    for (const n of [...this.childNodes]) n.remove();
    this.append(v);
  }
  addEventListener(type: string, fn: (ev: unknown) => void): void {
    this.listeners.set(type, [...(this.listeners.get(type) ?? []), fn]);
  }
  click(): void {
    for (const fn of this.listeners.get('click') ?? []) fn({ type: 'click', target: this });
  }
  focus(): void {
    this.doc.activeElement = this;
  }
  matches(selector: string): boolean {
    if (selector !== ':disabled') throw new Error(`FakeElement.matches(${selector})`);
    return this.attrs.has('disabled');
  }
  querySelector(selector: string): FakeElement | null {
    if (!selector.startsWith('#')) throw new Error(`FakeElement.querySelector(${selector})`);
    return this.find((e) => e.id === selector.slice(1));
  }
  find(test: (e: FakeElement) => boolean): FakeElement | null {
    for (const n of this.childNodes) {
      if (!(n instanceof FakeElement)) continue;
      if (test(n)) return n;
      const found = n.find(test);
      if (found) return found;
    }
    return null;
  }
}

class FakeDialog extends FakeElement {
  open = false;
  showModal(): void {
    this.open = true;
  }
  close(): void {
    this.open = false;
  }
}
class FakeDetails extends FakeElement {}
class FakeInput extends FakeElement {}

class FakeDocument {
  activeElement: FakeElement | null = null;
  readonly body = new FakeElement(this, 'body');
  createElement(tag: string): FakeElement {
    if (tag === 'dialog') return new FakeDialog(this, tag);
    if (tag === 'details') return new FakeDetails(this, tag);
    if (tag === 'input') return new FakeInput(this, tag);
    return new FakeElement(this, tag);
  }
  createElementNS(_ns: string, tag: string): FakeElement {
    return new FakeElement(this, tag);
  }
  getElementById(id: string): FakeElement | null {
    return this.body.find((e) => e.id === id);
  }
}

/** A wizard at step ④ and its dialog, drawn on a `FakeDocument`: motors on, unless `motorsOff`. */
async function viewAtTest(
  setup?: (fake: FakeClient) => void,
  { motorsOff = false } = {},
): Promise<{ wizard: ConnectWizard; fake: FakeClient; doc: FakeDocument }> {
  const doc = new FakeDocument();
  vi.stubGlobal('document', doc);
  vi.stubGlobal('HTMLElement', FakeElement);
  vi.stubGlobal('HTMLDetailsElement', FakeDetails);
  vi.stubGlobal('HTMLInputElement', FakeInput);
  vi.stubGlobal('requestAnimationFrame', (cb: () => void) => setTimeout(cb, 0));
  const { wizard, fake } = motorsOff ? await atTest(setup) : await motorsOn(setup);
  new ConnectWizardView(wizard, doc.body as unknown as HTMLElement);
  fake.emit(fake.state()); // the first measured positions
  await frame();
  return { wizard, fake, doc };
}

/** Let the view draw its next frame. */
const frame = () => new Promise((r) => setTimeout(r, 1));

describe('step ④ view: telemetry does not rebuild the dialog', () => {
  afterEach(() => {
    vi.unstubAllGlobals();
  });

  const BUTTONS = ['cw-motors', 'cw-jog-plus-q1', 'cw-jog-minus-q1', 'cw-zero-q2', 'cw-next', 'cw-back', 'cw-stop'];
  const nodes = (doc: FakeDocument) => BUTTONS.map((id) => doc.getElementById(id));

  it('keeps every button (the same nodes) through 30 state messages that change nothing shown', async () => {
    const { fake, doc } = await viewAtTest();
    const before = nodes(doc);
    expect(before.every((b) => b !== null)).toBe(true);
    expect(doc.getElementById('cw-jog-now-q1')!.textContent).toBe('0.0°');
    for (let k = 0; k < 30; k++) {
      // Below the 0.1° shown, and flipping sign: −0.0° and 0.0° are the same text.
      fake.q = [(k % 2 ? -1 : 1) * 0.0004 * k * DEG, (k % 2 ? 1e-9 : -1e-9) * k, 0.00001 * (k % 3)];
      fake.emit(fake.state());
      // The link's round trip changes every second, and step ④ doesn't show it.
      fake.emit({ v: 1, type: 'hw.status', device: 'dev1', link: 'ok', rtt_ms: 1 + k / 10 });
      await frame();
    }
    expect(nodes(doc)).toEqual(before);
    for (const [i, b] of nodes(doc).entries()) expect(b).toBe(before[i]); // identity, not just equal
    expect(doc.getElementById('cw-jog-now-q1')!.textContent).toBe('0.0°');
  });

  it('updates a shown value in place: the buttons and focus survive', async () => {
    const { fake, doc } = await viewAtTest();
    const before = nodes(doc);
    const jog = doc.getElementById('cw-jog-plus-q1')!;
    jog.focus();
    const now = doc.getElementById('cw-jog-now-q1')!;
    for (let k = 1; k <= 30; k++) {
      fake.q = [k * DEG, 0, (k / 10) * 0.001];
      fake.emit(fake.state());
      await frame();
    }
    expect(now.textContent).toBe('30.0°');
    expect(doc.getElementById('cw-jog-now-q1')).toBe(now);
    expect(doc.getElementById('cw-jog-now-q3')!.textContent).toBe('3.0 mm');
    for (const [i, b] of nodes(doc).entries()) expect(b).toBe(before[i]);
    expect(doc.activeElement).toBe(jog);
  });

  it("shows a jog's change in place while the joint moves, and rebuilds once the question appears", async () => {
    const { wizard, fake, doc } = await viewAtTest();
    await wizard.jog('q1', 1);
    await frame();
    const before = nodes(doc);
    fake.q = [2.5 * DEG, 0, 0];
    fake.emit(fake.state());
    await frame();
    expect(doc.getElementById('cw-jog-change-q1')!.textContent).toBe('+2.5°');
    for (const [i, b] of nodes(doc).entries()) expect(b).toBe(before[i]);
    expect(doc.getElementById('cw-yes-q1')).toBeNull();
    fake.arrive(); // settled: something new is shown, so the dialog is rebuilt
    await frame();
    expect(doc.getElementById('cw-yes-q1')).not.toBeNull();
    expect(doc.getElementById('cw-jog-change-q1')!.textContent).toBe('+5.0°');
  });

  it('still rebuilds when something it shows changes (motors off)', async () => {
    const { wizard, doc } = await viewAtTest();
    const motors = doc.getElementById('cw-motors')!;
    expect(motors.textContent).toBe('Turn motors off');
    await wizard.motorsOff();
    await frame();
    const after = doc.getElementById('cw-motors')!;
    expect(after).not.toBe(motors); // a new dialog was built
    expect(after.textContent).toBe('Turn on motors for testing');
  });
});

describe('step ④ view: zeros before the motors (SAFETY.md rule 8)', () => {
  afterEach(() => {
    vi.unstubAllGlobals();
  });

  it("Turn on motors can't be pressed until every joint is zeroed, and says why", async () => {
    const { wizard, doc } = await viewAtTest(undefined, { motorsOff: true });
    const motors = doc.getElementById('cw-motors')!;
    expect(motors.matches(':disabled')).toBe(true);
    expect(motors.getAttribute('aria-describedby')).toBe('cw-motors-reason');
    expect(doc.getElementById('cw-motors-reason')!.textContent).toMatch(
      /^Set zero on every joint first \(0 of 3 done\)\. With the motors off, move each joint by hand to its zero position/,
    );
    expect(doc.getElementById('cw-zeroed-q1')!.textContent).toBe('Zero not set');
    expect(doc.getElementById('cw-zero-help-q1')!.textContent).toMatch(/Move the joint by hand to where it should read 0\.0°/);

    await wizard.setZero('q1');
    await frame();
    expect(doc.getElementById('cw-zeroed-q1')!.textContent).toBe('Zero set');
    expect(doc.getElementById('cw-motors-reason')!.textContent).toMatch(/\(1 of 3 done\)/);

    await wizard.setZero('q2');
    await wizard.setZero('q3');
    await frame();
    expect(doc.getElementById('cw-motors-reason')).toBeNull();
    const ready = doc.getElementById('cw-motors')!;
    expect(ready.matches(':disabled')).toBe(false);
    expect(ready.getAttribute('aria-describedby')).toBeNull();
  });

  it('Enable without testing waits for the zeros too', async () => {
    const { wizard, doc } = await viewAtTest(undefined, { motorsOff: true });
    wizard.skipTests();
    await frame();
    expect(doc.getElementById('cw-skip-confirm')!.matches(':disabled')).toBe(true);
    await zeroAll(wizard);
    await frame();
    expect(doc.getElementById('cw-skip-confirm')!.matches(':disabled')).toBe(false);
  });

  it('a board without set_zero: no zero badge, and the motors can go on', async () => {
    const { doc } = await viewAtTest((f) => (f.deviceCaps = { features: [] }), { motorsOff: true });
    expect(doc.getElementById('cw-zeroed-q1')).toBeNull();
    expect(doc.getElementById('cw-motors-reason')).toBeNull();
    expect(doc.getElementById('cw-motors')!.matches(':disabled')).toBe(false);
  });
});

describe('formatValue', () => {
  it('shows SI values in display units, with a real minus and no -0', () => {
    expect(formatValue(5 * DEG, 'deg')).toBe('5.0°');
    expect(formatValue(JOG_ANGLE, 'deg', true)).toBe('+5.0°');
    expect(formatValue(-JOG_ANGLE, 'deg', true)).toBe('−5.0°');
    expect(formatValue(-0.00001, 'deg', true)).toBe('0.0°');
    expect(formatValue(0.005, 'mm', true)).toBe('+5.0 mm');
    expect(formatValue(-0.0125, 'mm')).toBe('−12.5 mm');
    expect(formatValue(0.5, 'rad')).toBe('0.500 rad');
    expect(formatValue(0.25, 'm')).toBe('0.2500 m');
  });
});

// ---- P4-T9: a board on the network, and what the device can do ------------

/** A browser's localStorage, as a map. */
class MapMemory implements WizardMemory {
  readonly data = new Map<string, string>();
  get(key: string): string | null {
    return this.data.get(key) ?? null;
  }
  set(key: string, value: string): void {
    this.data.set(key, value);
  }
}

async function openWizard(
  memory: WizardMemory = new MapMemory(),
): Promise<{ wizard: ConnectWizard; fake: FakeClient }> {
  const fake = new FakeClient();
  const wizard = new ConnectWizard(fake.api, memory);
  wizard.setJoints(JOINTS);
  wizard.open();
  await settle();
  return { wizard, fake };
}

describe('parseNetAddress', () => {
  it.each([
    ['robot.local', '', { host: 'robot.local', port: 5757 }],
    ['192.168.1.40', '6000', { host: '192.168.1.40', port: 6000 }],
    [' robot.local ', ' 5757 ', { host: 'robot.local', port: 5757 }],
    ['robot.local:5800', '', { host: 'robot.local', port: 5800 }],
    ['fe80::1', '', { host: 'fe80::1', port: 5757 }],
    ['[fe80::1]', '', { host: 'fe80::1', port: 5757 }],
    ['[fe80::1]:5800', '', { host: 'fe80::1', port: 5800 }],
    ['[fe80::1]:5800', '5800', { host: 'fe80::1', port: 5800 }],
    ['fe80::1%eth0', '', { host: 'fe80::1%eth0', port: 5757 }],
    ['::', '', { host: '::', port: 5757 }],
    ['::ffff:1.2.3.4', '', { host: '::ffff:1.2.3.4', port: 5757 }],
    ['my-robot-1.local', '', { host: 'my-robot-1.local', port: 5757 }],
    ['robot.local.', '', { host: 'robot.local.', port: 5757 }],
    ['ROBOT', '', { host: 'ROBOT', port: 5757 }],
  ])('%j port %j is %j', (host, port, address) => {
    expect(parseNetAddress(host, port)).toEqual({ address, error: null });
  });

  it('is nothing yet when the address is empty', () => {
    expect(parseNetAddress('  ', '5757')).toEqual({ address: null, error: null });
  });

  it.each([
    ['http://robot.local', '', /without http/],
    ['robot.local/api', '', /no spaces, slashes/],
    ['my robot', '', /no spaces, slashes/],
    ['robot.local', '0', /1 to 65535/],
    ['robot.local', '70000', /1 to 65535/],
    ['robot.local', '57.5', /1 to 65535/],
    ['robot.local', 'abc', /1 to 65535/],
    ['x'.repeat(254), '', /too long/],
    ['robot:local:x', '', /isn't an IPv6 address/],
    ['a:b', '', /isn't an IPv6 address/],
    ['fe80::1%', '', /isn't an IPv6 address/],
    ['fe80::zz', '', /isn't an IPv6 address/],
    ['::1]\\', '', /isn't an IPv6 address/],
    ['::1]:80\\x', '', /isn't an IPv6 address/],
    // Names the backend refuses (api/schemas.py _check_host): refused here, before the notice.
    ['robot_1.local', '', /letters, digits, hyphens/],
    ['a..b', '', /letters, digits, hyphens/],
    ['-robot.local', '', /letters, digits, hyphens/],
    ['robot-.local', '', /letters, digits, hyphens/],
    ['robot!', '', /letters, digits, hyphens/],
    ['rob\u00f6t.local', '', /letters, digits, hyphens/],
    [`${'a'.repeat(64)}.local`, '', /letters, digits, hyphens/],
    ['robot.local:5800', '5757', /give the port once/],
  ])('refuses %j port %j in plain words', (host, port, error) => {
    const r = parseNetAddress(host, port);
    expect(r.address).toBeNull();
    expect(r.error).toMatch(error);
  });

  it('formats an address back, with brackets for IPv6', () => {
    expect(formatAddress({ host: 'robot.local', port: 5757 })).toBe('robot.local:5757');
    expect(formatAddress({ host: 'fe80::1', port: 5757 })).toBe('[fe80::1]:5757');
  });
});

describe('step ①: a board on the network (ADR-0010)', () => {
  it('shows the notice before the first network connect, and sends nothing until it is read', async () => {
    const memory = new MapMemory();
    const { wizard, fake } = await openWizard(memory);
    wizard.setNetAddress('robot.local', '');
    expect(wizard.state.choice).toEqual({ kind: 'tcp', host: 'robot.local', port: DEFAULT_TCP_PORT });
    const before = fake.requests.length;
    expect(await wizard.connect()).toBe(false);
    expect(wizard.state.netNotice).toBe(true);
    expect(fake.requests.length).toBe(before); // nothing sent
    expect(NETWORK_NOTICE).toBe(
      'Anyone on this network could connect to this device. Use it only on a network you trust, and keep the E-stop within reach.',
    );

    expect(await wizard.acceptNetworkNotice()).toBe(true);
    expect(fake.requests.at(-1)).toEqual({ type: 'hw.connect', transport: 'tcp', host: 'robot.local', port: 5757 });
    expect(wizard.state).toMatchObject({ step: 'identify', netNotice: false, netNoticeRead: true, error: null });
    expect(deviceWhere(wizard.state.device!)).toBe('Network · robot.local:5757');
    expect(memory.get('robosim.wizard.networkNoticeRead')).toBe('yes');
  });

  it("doesn't show the notice again in the same browser, and offers the recent address", async () => {
    const memory = new MapMemory();
    const first = await openWizard(memory);
    first.wizard.setNetAddress('192.168.1.40', '6000');
    await first.wizard.connect();
    await first.wizard.acceptNetworkNotice();

    const { wizard, fake } = await openWizard(memory);
    expect(wizard.state.recent).toEqual([{ host: '192.168.1.40', port: 6000 }]);
    wizard.useRecent(wizard.state.recent[0]!);
    expect(await wizard.connect()).toBe(true);
    expect(wizard.state.netNotice).toBe(false);
    expect(fake.requests.at(-1)).toMatchObject({ transport: 'tcp', host: '192.168.1.40', port: 6000 });
  });

  it('Cancel on the notice connects nothing and keeps the address', async () => {
    const { wizard, fake } = await openWizard();
    wizard.setNetAddress('robot.local', '');
    await wizard.connect();
    const before = fake.requests.length;
    wizard.dismissNetworkNotice();
    expect(wizard.state).toMatchObject({ netNotice: false, netNoticeRead: false, step: 'port' });
    expect(wizard.state.choice).toEqual({ kind: 'tcp', host: 'robot.local', port: 5757 });
    expect(fake.requests.length).toBe(before);
  });

  it(`keeps the ${MAX_RECENT} most recent addresses, newest first, without repeats`, async () => {
    const memory = new MapMemory();
    memory.set('robosim.wizard.networkNoticeRead', 'yes');
    const { wizard } = await openWizard(memory);
    for (const host of ['a.local', 'b.local', 'c.local', 'd.local', 'e.local', 'f.local', 'B.LOCAL']) {
      wizard.setNetAddress(host, '');
      expect(await wizard.connect()).toBe(true);
      await wizard.disconnect();
    }
    expect(wizard.state.recent.map((a) => a.host)).toEqual(['B.LOCAL', 'f.local', 'e.local', 'd.local', 'c.local']);
    expect(JSON.parse(memory.get('robosim.wizard.recentAddresses')!)).toHaveLength(MAX_RECENT);
  });

  it('ignores remembered addresses it cannot read', async () => {
    for (const junk of ['not json', '{"a":1}', '[{"host":3,"port":1},{"host":"ok.local","port":5757},null]']) {
      const memory = new MapMemory();
      memory.set('robosim.wizard.recentAddresses', junk);
      const { wizard } = await openWizard(memory);
      expect(wizard.state.recent).toEqual(junk.startsWith('[') ? [{ host: 'ok.local', port: 5757 }] : []);
    }
  });

  it('works when the browser blocks storage: nothing is remembered, nothing breaks', async () => {
    vi.stubGlobal('window', {
      get localStorage(): Storage {
        throw new Error('SecurityError: storage is disabled');
      },
    });
    try {
      const memory = browserMemory();
      expect(memory.get('x')).toBeNull();
      expect(() => memory.set('x', 'y')).not.toThrow();
      const { wizard } = await openWizard(memory);
      wizard.setNetAddress('robot.local', '');
      await wizard.connect();
      expect(await wizard.acceptNetworkNotice()).toBe(true);
      expect(wizard.state.recent).toEqual([{ host: 'robot.local', port: 5757 }]); // for this page only
    } finally {
      vi.unstubAllGlobals();
    }
  });

  it('says why a typed address is unusable, and drops a network choice it replaced', async () => {
    const { wizard } = await openWizard();
    wizard.setNetAddress('robot.local', '');
    expect(wizard.state.choice?.kind).toBe('tcp');
    wizard.setNetAddress('http://robot.local', '');
    expect(wizard.state.netError).toMatch(/without http/);
    expect(wizard.state.choice).toBeNull();
    // A serial choice is left alone by a half-typed address.
    wizard.choose({ kind: 'serial', port: '/dev/ttyUSB0' });
    wizard.setNetAddress('robot.local', '99999');
    expect(wizard.state.choice).toEqual({ kind: 'serial', port: '/dev/ttyUSB0' });
  });

  it("won't connect an address that is already connected", async () => {
    const memory = new MapMemory();
    memory.set('robosim.wizard.networkNoticeRead', 'yes');
    const { wizard } = await openWizard(memory);
    wizard.setNetAddress('robot.local', '');
    await wizard.connect();
    wizard.goTo('port');
    wizard.setNetAddress('ROBOT.local', '5757');
    expect(wizard.state.netError).toBe('This address is already connected, as dev1.');
    expect(wizard.state.choice).toBeNull();
  });

  it.each([
    [
      'HW_BUSY',
      'another computer is connected to this device',
      /Another computer is connected to the device at robot\.local:5757/,
    ],
    ['HW_TIMEOUT', 'no answer in 2 s', /No answer from robot\.local:5757 within 2 seconds/],
    ['HW_NOT_CONNECTED', 'connection refused', /Couldn't connect to robot\.local:5757/],
  ] as const)(
    'says %s over the network in plain words, with the server text in the details',
    async (code, raw, words) => {
      const memory = new MapMemory();
      memory.set('robosim.wizard.networkNoticeRead', 'yes');
      const { wizard, fake } = await openWizard(memory);
      fake.answer = () => new WsRequestError(code, raw);
      wizard.setNetAddress('robot.local', '');
      expect(await wizard.connect()).toBe(false);
      expect(wizard.state.error?.code).toBe(code);
      expect(wizard.state.error?.message).toMatch(words);
      expect(wizard.state.error?.hint).toBeTruthy();
      expect(wizard.state.error?.details).toContain(raw);
      expect(wizard.state.recent).toEqual([]); // only a connect that worked is remembered
    },
  );
});

describe('what the device can do (CAPABILITIES)', () => {
  it('offers Set zero here only on a device with set_zero, and sends nothing without it', async () => {
    const { wizard, fake } = await atTest((f) => (f.deviceCaps = { features: [] }));
    expect(wizard.canSetZero('q1')).toBe(false);
    const before = fake.requests.length;
    expect(await wizard.setZero('q1')).toBe(false);
    expect(fake.requests.length).toBe(before);
    expect(row(wizard, 'q1').error).toMatchObject({
      code: 'NOT_SUPPORTED',
      message: expect.stringMatching(/Zero offset/),
    });

    const full = await atTest();
    expect(full.wizard.canSetZero('q1')).toBe(true);
  });

  it("says a NOT_SUPPORTED Set zero in plain words (the device's features changed under us)", async () => {
    const { wizard, fake } = await atTest();
    fake.answer = (msg) =>
      msg.type === 'hw.set_zero'
        ? new WsRequestError('NOT_SUPPORTED', "dev1 can't set a zero (no set_zero in its features)", 'use zero_offset')
        : new WsRequestError('BAD_MESSAGE', 'unexpected');
    expect(await wizard.setZero('q1')).toBe(false);
    expect(row(wizard, 'q1').error).toMatchObject({
      code: 'NOT_SUPPORTED',
      message: expect.stringMatching(/can't set its zero itself/),
    });
  });

  it("won't map a joint to a channel that can't hold a position, and says why", async () => {
    const { wizard, fake } = await connectedWizard(2, JOINTS, (f) => {
      f.deviceCaps = { support: { 1: { control: ['velocity'] } } };
    });
    wizard.goTo('map');
    wizard.setRow('q2', { channel: 1 });
    const before = fake.requests.length;
    expect(await wizard.saveMapping()).toBe(false);
    expect(fake.requests.length).toBe(before);
    expect(wizard.state.rows.find((r) => r.joint === 'q2')!.error).toBe(
      "Channel 1 can't hold a position (it only does speed control).",
    );
  });

  it("won't map a joint to a channel that doesn't report its position", async () => {
    const { wizard } = await connectedWizard(2, JOINTS, (f) => {
      f.deviceCaps = { support: { 0: { telemetry: ['vel'] } } };
    });
    wizard.goTo('map');
    wizard.setRow('q1', { channel: 0 });
    expect(await wizard.saveMapping()).toBe(false);
    expect(wizard.state.rows.find((r) => r.joint === 'q1')!.error).toBe("Channel 0 doesn't report its position.");
  });
});

describe('step ④ view: a device without set_zero', () => {
  afterEach(() => {
    vi.unstubAllGlobals();
  });

  it('shows the reason instead of the Set zero here button', async () => {
    const { doc } = await viewAtTest((f) => (f.deviceCaps = { features: [] }));
    expect(doc.getElementById('cw-zero-q2')).toBeNull();
    expect(doc.getElementById('cw-zero-none-q2')!.textContent).toMatch(/can't set its zero itself/);
  });
});
