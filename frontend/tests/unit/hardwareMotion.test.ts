/**
 * Phase 3 P3-T9: moving the robot on hardware, without a DOM.
 *
 * - *Enable motors*: when it shows, when it can't be pressed and why, and that
 *   every STOP, mode change, reconnect and `hw.motion {enabled: false}` needs a
 *   new enable;
 * - the speed messages (`hw.speed`, 5-100 %, 25 % after every enable);
 * - the ghost robot: only in hardware mode with the motors on, at `q_cmd`;
 * - refusals (`OUT_OF_LIMITS`, `COLLISION`, `HW_NOT_READY`, `HW_FAULT`) in plain words.
 *
 * The test plays the backend with a fake client, as in hardwareShell.test.ts.
 */
import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import type { HwDevice, JointMapping, ServerMessage, StateMessage } from '../../src/api/messages';
import { WsRequestError, type ConnectionStatus, type Outgoing } from '../../src/api/ws';
import { HardwareShell, type ShellClient } from '../../src/app/hardware';
import {
  FIRST_SPEED,
  clampSpeed,
  enableButtonView,
  ghostPose,
  refusalWords,
  speedPercent,
} from '../../src/app/motion';
import type { RobotModelJson } from '../../src/robots/description';
import { GHOST_COLOURS, GHOST_OPACITY, GhostRobot } from '../../src/viewer/ghost';

// ---- a fake WebSocket client: the test plays the backend ------------------

class FakeClient {
  readonly requests: Outgoing[] = [];
  readonly sent: Outgoing[] = [];
  speed = FIRST_SPEED;
  enabled = false;
  answer: (msg: Outgoing) => ServerMessage | WsRequestError = (msg) => {
    switch (msg.type) {
      case 'session.set_mode':
        return { v: 1, type: 'session.mode', mode: msg.mode };
      case 'hw.enable':
        this.enabled = true;
        this.speed = FIRST_SPEED;
        return this.motion();
      case 'hw.disable':
        this.enabled = false;
        return this.motion();
      case 'hw.speed':
        if (!this.enabled) return new WsRequestError('HW_NOT_READY', 'hw.speed needs the motors enabled');
        this.speed = msg.fraction;
        return this.motion();
      default:
        throw new Error(`unexpected ${msg.type}`);
    }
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
      return true;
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

  motion(): ServerMessage {
    return { v: 1, type: 'hw.motion', enabled: this.enabled, speed: this.speed };
  }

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
    info: { device: `fake-${id}`, board: 'fake', fw: '0.0.0', protocol: 0, uid: id, channels: 2 },
    control: 'you',
    faults: [],
    telemetry: ['pos', 'vel'],
    ...over,
  };
}

const map = (joint: string, channel: number, dev = 'dev1'): JointMapping => ({
  joint,
  device: dev,
  channel,
  gear_ratio: 1,
  direction: 1,
  zero_offset: 0,
});

function state(over: Partial<StateMessage> = {}): StateMessage {
  return {
    v: 1,
    type: 'state',
    t: 1,
    mode: 'hardware',
    source: 'hardware',
    q: [0.1, 0.7],
    qd: [0, 0],
    q_cmd: [0.2, 0.8],
    ee: {},
    enabled: true,
    speed: 0.25,
    stale: false,
    ...over,
  };
}

/** A tab in hardware mode with dev1 connected and the two-link arm fully mapped. */
async function ready(): Promise<{ fake: FakeClient; shell: HardwareShell }> {
  const fake = new FakeClient();
  const shell = new HardwareShell(fake.api, () => 0);
  fake.status('open');
  shell.setJoints(['shoulder', 'elbow']);
  fake.emit(device('dev1'));
  fake.emit({ v: 1, type: 'hw.mapping', joints: [map('shoulder', 0), map('elbow', 1)] });
  await shell.setMode('hardware');
  return { fake, shell };
}

const view = (shell: HardwareShell) => enableButtonView(shell.state);

// ---- Enable motors --------------------------------------------------------

describe('Enable motors: when it shows', () => {
  it('is hidden in simulation, without a device, and until every moving joint is mapped', async () => {
    const fake = new FakeClient();
    const shell = new HardwareShell(fake.api, () => 0);
    fake.status('open');
    shell.setJoints(['shoulder', 'elbow']);
    expect(view(shell).shown).toBe(false); // simulation, no device

    fake.emit(device('dev1'));
    expect(view(shell).shown).toBe(false); // still simulation
    await shell.setMode('hardware');
    expect(view(shell).shown).toBe(false); // nothing mapped
    fake.emit({ v: 1, type: 'hw.mapping', joints: [map('shoulder', 0)] });
    expect(view(shell).shown).toBe(false); // elbow unmapped
    fake.emit({ v: 1, type: 'hw.mapping', joints: [map('shoulder', 0), map('elbow', 1)] });
    expect(view(shell)).toEqual({ shown: true, on: false, blocked: null, label: 'Enable motors' });

    await shell.setMode('simulation');
    expect(view(shell).shown).toBe(false);
  });

  it('is hidden when the mapped device goes away or the backend connection drops', async () => {
    const { fake, shell } = await ready();
    fake.emit(device('dev1', { status: 'disconnected', reason: 'unplugged' }));
    expect(view(shell).shown).toBe(false);

    const again = await ready();
    again.fake.status('closed');
    expect(view(again.shell).shown).toBe(false);
  });

  it('is hidden until the robot is known (no joints yet)', async () => {
    const { shell } = await ready();
    shell.setJoints([]);
    expect(view(shell).shown).toBe(false);
  });
});

describe('Enable motors: when it can be pressed', () => {
  it('is blocked, with the reason, while a fault is latched on a mapped channel or the whole device', async () => {
    const { fake, shell } = await ready();
    fake.emit({ v: 1, type: 'hw.fault', device: 'dev1', channel: 0, code: 'FOLLOWING_ERROR', message: 'stall' });
    const v = view(shell);
    expect(v.shown).toBe(true);
    expect(v.blocked).toMatch(/fault is latched/);
    expect(v.blocked).toMatch(/clear the fault in the red banner/);

    // Pressing it sends nothing and says why.
    expect(await shell.enable()).toBe(false);
    expect(fake.requests.some((r) => r.type === 'hw.enable')).toBe(false);
    expect(shell.state.refusal).toMatch(/fault is latched/);

    fake.emit(device('dev1', { faults: [] })); // cleared
    expect(view(shell).blocked).toBeNull();
    fake.emit(device('dev1', { faults: [{ code: 'ESTOP' }] })); // device-wide
    expect(view(shell).blocked).toMatch(/fault is latched/);
  });

  it('ignores a fault on a channel no joint uses (the backend does too)', async () => {
    const { fake, shell } = await ready();
    fake.emit({ v: 1, type: 'hw.mapping', joints: [map('shoulder', 0), map('elbow', 1)] });
    fake.emit(device('dev1', { faults: [{ channel: 5, code: 'ENCODER' }] }));
    expect(view(shell).blocked).toBeNull();
  });

  it('is blocked while another tab controls the mapped device', async () => {
    const { fake, shell } = await ready();
    fake.emit(device('dev1', { control: 'other' }));
    expect(view(shell).blocked).toMatch(/Another window or tab controls this device/);
  });
});

describe('Enable motors: on, off, and enabled again only on request', () => {
  it('sends hw.enable, shows "Disable motors" and the 25 % cap, and hw.disable turns it off', async () => {
    const { fake, shell } = await ready();
    expect(await shell.enable()).toBe(true);
    expect(fake.requests.filter((r) => r.type === 'hw.enable')).toHaveLength(1);
    expect(shell.state.motion).toEqual({ enabled: true, speed: 0.25 });
    expect(view(shell)).toMatchObject({ shown: true, on: true, blocked: null, label: 'Disable motors' });

    expect(await shell.disable()).toBe(true);
    expect(fake.requests.at(-1)).toEqual({ type: 'hw.disable' });
    expect(view(shell)).toMatchObject({ on: false, label: 'Enable motors' });
  });

  it('a STOP ends "enabled" at once (the backend confirms with hw.motion)', async () => {
    const { fake, shell } = await ready();
    await shell.enable();
    shell.stop();
    expect(fake.sent).toEqual([{ type: 'hw.stop' }]);
    expect(view(shell)).toMatchObject({ shown: true, on: false, label: 'Enable motors' });
    fake.emit({ v: 1, type: 'hw.motion', enabled: false, speed: 0.25 });
    expect(shell.state.motion.enabled).toBe(false);
  });

  it('an unsolicited hw.motion {enabled: false} (a fault, a STOP from another tab) needs a new enable', async () => {
    const { fake, shell } = await ready();
    await shell.enable();
    fake.emit({ v: 1, type: 'hw.fault', device: 'dev1', channel: 1, code: 'ENCODER', message: 'jump' });
    fake.emit({ v: 1, type: 'hw.motion', enabled: false, speed: 0.25 });
    expect(view(shell)).toMatchObject({ on: false, label: 'Enable motors' });
    expect(view(shell).blocked).toMatch(/fault/);
    fake.emit(device('dev1', { faults: [] })); // cleared: still off until pressed
    expect(view(shell)).toMatchObject({ on: false, blocked: null, label: 'Enable motors' });
  });

  it('leaving hardware mode and reconnecting turn it off', async () => {
    const { fake, shell } = await ready();
    await shell.enable();
    fake.emit({ v: 1, type: 'session.mode', mode: 'simulation' });
    expect(shell.state.motion.enabled).toBe(false);

    await shell.setMode('hardware');
    await shell.enable();
    fake.status('closed');
    expect(shell.state.motion.enabled).toBe(false);
    fake.status('open');
    expect(shell.state.motion).toEqual({ enabled: false, speed: 0.25 });
  });

  it('a refused enable stays off and says why in plain words', async () => {
    const { fake, shell } = await ready();
    fake.answer = () =>
      new WsRequestError('HW_NOT_READY', 'no position telemetry for elbow: the motors can’t be enabled', undefined, [
        'elbow',
      ]);
    expect(await shell.enable()).toBe(false);
    expect(shell.state.motion.enabled).toBe(false);
    expect(shell.state.refusal).toMatch(/^The motors stay off: No position telemetry for elbow/);
    shell.dismissRefusal();
    expect(shell.state.refusal).toBeNull();
  });
});

// ---- speed ------------------------------------------------------------------

describe('Speed limit', () => {
  it('sends hw.speed with the fraction, only while enabled, and shows the reply', async () => {
    const { fake, shell } = await ready();
    expect(await shell.setSpeed(0.5)).toBe(false); // motors off: nothing sent
    expect(fake.requests.some((r) => r.type === 'hw.speed')).toBe(false);

    await shell.enable();
    expect(speedPercent(shell.state.motion.speed)).toBe(25);
    expect(await shell.setSpeed(0.5)).toBe(true);
    expect(fake.requests.at(-1)).toEqual({ type: 'hw.speed', fraction: 0.5 });
    expect(shell.state.motion).toEqual({ enabled: true, speed: 0.5 });

    // Out of range is clamped to 5-100 % before it is sent.
    await shell.setSpeed(2);
    expect(fake.requests.at(-1)).toEqual({ type: 'hw.speed', fraction: 1 });
    await shell.setSpeed(0.01);
    expect(fake.requests.at(-1)).toEqual({ type: 'hw.speed', fraction: 0.05 });
  });

  it('every enable starts at 25 % again', async () => {
    const { shell } = await ready();
    await shell.enable();
    await shell.setSpeed(0.8);
    shell.stop();
    await shell.enable();
    expect(shell.state.motion).toEqual({ enabled: true, speed: 0.25 });
  });

  it('clampSpeed and speedPercent', () => {
    expect(clampSpeed(0.333)).toBe(0.33);
    expect(clampSpeed(0)).toBe(0.05);
    expect(clampSpeed(1.5)).toBe(1);
    expect(clampSpeed(Number.NaN)).toBe(0.25);
    expect(speedPercent(0.05)).toBe(5);
    expect(speedPercent(1)).toBe(100);
  });
});

// ---- stale telemetry --------------------------------------------------------

describe('Stale telemetry', () => {
  it('follows state.stale in hardware mode, and forgets it in simulation', async () => {
    const { fake, shell } = await ready();
    fake.emit(state({ stale: true }));
    expect(shell.state.stale).toBe(true);
    fake.emit(state({ stale: false }));
    expect(shell.state.stale).toBe(false);
    fake.emit(state({ stale: true }));
    fake.emit({ v: 1, type: 'session.mode', mode: 'simulation' });
    expect(shell.state.stale).toBe(false);
    fake.emit(state({ mode: 'simulation', source: 'simulated', stale: true }));
    expect(shell.state.stale).toBe(false);
  });
});

// ---- ghost robot -----------------------------------------------------------

describe('Ghost robot', () => {
  it('is drawn at q_cmd only in hardware mode with the motors on', () => {
    const s = state({ q_cmd: [0.3, -0.4] });
    expect(ghostPose(true, true, s)).toEqual([0.3, -0.4]);
    expect(ghostPose(false, true, s)).toBeNull(); // simulation
    expect(ghostPose(true, false, s)).toBeNull(); // motors off (after a STOP q_cmd is the abandoned target)
    expect(ghostPose(true, true, state({ enabled: false }))).toBeNull();
    expect(ghostPose(true, true, state({ mode: 'simulation', enabled: undefined }))).toBeNull();
    expect(ghostPose(true, true, null)).toBeNull();
  });

  it('is a translucent --primary copy of the robot: 25 %, no shadows, never picked, not collision-checked', () => {
    const model = JSON.parse(
      readFileSync(new URL('../fixtures/robots/two_link_arm.json', import.meta.url), 'utf-8'),
    ) as RobotModelJson;
    const ghost = new GhostRobot(model, true);
    expect(ghost.visible).toBe(false);
    expect(ghost.q).toBeNull();
    expect(ghost.material.opacity).toBe(GHOST_OPACITY);
    expect(GHOST_OPACITY).toBe(0.25);
    expect(ghost.material.transparent).toBe(true);
    expect(ghost.material.color.getHex()).toBe(GHOST_COLOURS.dark);
    ghost.setTheme(false);
    expect(ghost.material.color.getHex()).toBe(GHOST_COLOURS.light);

    let meshes = 0;
    ghost.root.traverse((o) => {
      const mesh = o as import('three').Mesh;
      if (!mesh.isMesh) return;
      meshes++;
      expect(mesh.material).toBe(ghost.material);
      expect(mesh.castShadow).toBe(false);
      expect(mesh.receiveShadow).toBe(false);
      expect((mesh.userData as { shape?: unknown }).shape).toBeUndefined();
      const hits: unknown[] = [];
      mesh.raycast({} as never, hits as never);
      expect(hits).toEqual([]);
    });
    expect(meshes).toBeGreaterThan(0);

    ghost.show([0.5, -0.25]);
    expect(ghost.visible).toBe(true);
    expect(ghost.q).toEqual([0.5, -0.25]);
    // The elbow's child link turns by q_cmd[1] about the joint axis (Z).
    const fore = ghost.rig.links['fore_link']!;
    expect(2 * Math.atan2(fore.quaternion.z, fore.quaternion.w)).toBeCloseTo(-0.25, 12);
    ghost.show(null);
    expect(ghost.visible).toBe(false);
    expect(ghost.q).toBeNull();
    ghost.show([1]); // wrong joint count: hidden, never half-drawn
    expect(ghost.visible).toBe(false);
    ghost.dispose();
  });
});

// ---- refusals ----------------------------------------------------------------

describe('Refusals in plain words', () => {
  it('OUT_OF_LIMITS and COLLISION say nothing was sent, with the details', () => {
    expect(
      refusalWords({
        code: 'COLLISION',
        message: 'refused: the robot would collide at the target, so nothing was sent',
        details: ['upper_arm and floor'],
      }),
    ).toBe('Refused: the arm would hit the floor (upper_arm and floor). Nothing was sent to the robot.');
    expect(refusalWords({ code: 'COLLISION', message: 'x', details: ['upper_link and fore_link'] })).toBe(
      'Refused: the arm would hit itself (upper_link and fore_link). Nothing was sent to the robot.',
    );
    expect(
      refusalWords({
        code: 'OUT_OF_LIMITS',
        message: 'refused: the target is outside the joint limits, so nothing was sent',
        details: ['shoulder: 3 is outside [-2.61799, 2.61799] rad'],
      }),
    ).toBe(
      'Refused: that position is past a joint limit (shoulder: 3 is outside [-2.61799, 2.61799] rad). ' +
        'Nothing was sent to the robot.',
    );
  });

  it('HW_NOT_READY and HW_FAULT say what to do next', () => {
    expect(refusalWords({ code: 'HW_NOT_READY', message: 'motion needs the motors enabled, so nothing was sent' })).toBe(
      'Not moved: Motion needs the motors enabled, so nothing was sent. Press Enable motors first.',
    );
    expect(
      refusalWords(
        { code: 'HW_FAULT', message: 'a fault is latched', details: ['dev1 channel 1: ENCODER'] },
        'enable',
      ),
    ).toMatch(/^The motors stay off: a fault is latched \(dev1 channel 1: ENCODER\)\. .*clear it in the red banner/);
    expect(refusalWords({ code: 'HW_FAULT', message: 'refused setpoint' })).toMatch(/^Refused: the device reported a fault/);
  });

  it('a refused joints.command (an error without re) reaches the toast; other errors do not', async () => {
    const { fake, shell } = await ready();
    fake.emit({
      v: 1,
      type: 'error',
      code: 'OUT_OF_LIMITS',
      message: 'refused',
      details: ['shoulder: 3 is outside [-2.61799, 2.61799] rad'],
    });
    expect(shell.state.refusal).toMatch(/^Refused: that position is past a joint limit \(shoulder: 3/);
    shell.dismissRefusal();
    fake.emit({ v: 1, type: 'error', re: 'c-9', code: 'COLLISION', message: 'answered to its request' });
    fake.emit({ v: 1, type: 'error', code: 'BAD_MESSAGE', message: 'not a motion refusal' });
    expect(shell.state.refusal).toBeNull();
  });

  it('a refused ik.solve the app reports is shown the same way', async () => {
    const { shell } = await ready();
    shell.reportRefusal(new WsRequestError('COLLISION', 'refused', undefined, ['upper_arm and floor']));
    expect(shell.state.refusal).toBe(
      'Refused: the arm would hit the floor (upper_arm and floor). Nothing was sent to the robot.',
    );
    shell.dismissRefusal();
    shell.reportRefusal(new WsRequestError('TIMEOUT', 'no reply'));
    expect(shell.state.refusal).toBeNull();
  });
});
