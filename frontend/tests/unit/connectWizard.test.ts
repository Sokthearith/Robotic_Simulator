import { describe, expect, it } from 'vitest';
import type { HwDevice, HwMapping, JointJson, JointMapping, PortEntry, ServerMessage } from '../../src/api/messages';
import { WsRequestError, type Outgoing } from '../../src/api/ws';
import { ConnectWizard, deviceWhere, type WizardClient } from '../../src/ui/connectWizard';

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

  private backend(msg: Outgoing): Reply {
    switch (msg.type) {
      case 'hw.ports.list':
        return { v: 1, type: 'hw.ports', ports: this.ports };
      case 'hw.connect':
        return msg.transport === 'fake'
          ? device('dev1', {
              channels: msg.channels ?? 2,
              transport: { kind: 'loopback', name: 'host' },
            })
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
      features: [],
      channels: Array.from({ length: channels }, (_, ch) => ({
        ch,
        motor: ['stepper_closed_loop'],
        encoder: ['quadrature'],
        control: ['position', 'velocity'],
        telemetry: ['pos', 'vel'],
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

async function connectedWizard(channels = 2, joints = JOINTS): Promise<{ wizard: ConnectWizard; fake: FakeClient }> {
  const fake = new FakeClient();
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
