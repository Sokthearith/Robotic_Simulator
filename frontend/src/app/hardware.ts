/**
 * What the app shell knows about hardware (Phase 2 plan P2-T9).
 *
 * `HardwareShell` follows the `hw.*` and `session.mode` messages of one tab
 * and keeps what the status bar, the STOP button and the fault banner show:
 * the connected devices, their link and telemetry rate, the latched faults
 * and this tab's mode. It has no DOM, so it is unit-tested with a fake client
 * (`tests/unit/hardwareShell.test.ts`); `ui/hardwareShell.ts` draws it.
 *
 * Phase 3 (P3-T9) adds motion: whether the motors are enabled and the speed
 * cap (`hw.motion`), *Enable motors* / *Disable motors* (`hw.enable`,
 * `hw.disable`), the speed (`hw.speed`), the stale-telemetry flag of the
 * `state` stream, and refusals in plain words (`app/motion.ts`).
 *
 * It also remembers which joints were zeroed (`hw.zeroed`): *Enable motors*
 * waits until every joint that can be zeroed is (SAFETY.md rule 8). Zeros are
 * forgotten when their device disconnects or connects again, the joint is
 * mapped elsewhere, a robot is loaded, or the backend refuses with
 * `HW_NOT_HOMED` (the device restarted).
 *
 * It knows capabilities and protocol fault codes only, never board types
 * (CLAUDE.md). STOP is `send`, never a queued request, and is never refused
 * by the backend, whichever tab controls the device (SAFETY.md rule 10).
 */
import type {
  DeviceControl,
  HwDevice,
  JointMapping,
  LinkHealth,
  Mode,
} from '../api/messages';
import { WsRequestError, type ConnectionStatus, type WsClient } from '../api/ws';
import { enableWithServos, type ServoAsk } from './servos';
import {
  FIRST_SPEED,
  MOTION_REFUSALS,
  addZeroed,
  clampSpeed,
  enableButtonView,
  keepMapped,
  refusalWords,
  type ZeroedChannel,
} from './motion';

export type ShellClient = Pick<WsClient, 'request' | 'send' | 'on' | 'onStatus'>;

/** Telemetry rates are counted over this window. */
export const RATE_WINDOW_MS = 1000;

export interface LatchedFault {
  device: string;
  /** null: the whole device. */
  channel: number | null;
  code: string;
  /** The device's own words, when a `hw.fault` brought them. */
  message: string | null;
}

export interface DeviceEntry {
  device: HwDevice;
  link: LinkHealth | null;
  rttMs: number | null;
  faults: LatchedFault[];
}

export interface ShellError {
  code: string;
  message: string;
  hint?: string;
  details?: string[];
}

/** Motion on hardware (`hw.motion`): the motors are enabled, and the speed cap (0.05-1). */
export interface MotionState {
  enabled: boolean;
  speed: number;
  /** Phase 7 (ADR-0026): encoder-only joints the enable left out: measured, never moved. */
  measuredOnly?: string[];
}

export interface ShellState {
  connection: ConnectionStatus;
  /** This tab's session mode. */
  mode: Mode;
  /** Connected devices, in the order they connected. */
  devices: DeviceEntry[];
  /** This tab's joint-to-channel mapping (`hw.mapping`). */
  mapping: JointMapping[];
  /** A request in flight: switching mode, or clearing a fault (`faultKey`). */
  busy: 'mode' | string | null;
  /** The last refused request (mode switch, clear fault), in plain words. */
  error: ShellError | null;
  /** The last STOP: when it was sent, whether it left, and who acknowledged it. */
  lastStop: { at: number; sent: boolean; acked: string[] | null } | null;
  /** This tab may move the hardware (`hw.motion`), and its speed cap. */
  motion: MotionState;
  /** A motion request in flight. */
  motionBusy: 'enable' | 'disable' | 'speed' | null;
  /** The loaded robot's moving joints, in `joint_order`: all must be mapped to enable. */
  joints: string[];
  /** `state.stale` in hardware mode: no recent telemetry, the pose shown is the last known. */
  stale: boolean;
  /** The last refused motion request, in plain words (shown once, then dismissed). */
  refusal: string | null;
  /** Joints zeroed with *Set zero here* (`hw.zeroed`) since their device connected. */
  zeroed: ZeroedChannel[];
}

const MOTORS_OFF: MotionState = { enabled: false, speed: FIRST_SPEED };

type Listener = (state: Readonly<ShellState>) => void;

/** A fault's key, e.g. `dev1/0` or `dev1/*` (the whole device). */
export function faultKey(f: Pick<LatchedFault, 'device' | 'channel'>): string {
  return `${f.device}/${f.channel ?? '*'}`;
}

/** What each protocol fault code means (DEVICE_PROTOCOL.md §6), for people. */
const FAULT_WORDS: Record<string, string> = {
  WATCHDOG: 'The link to the device went quiet for too long, so the device stopped its motors.',
  LIMIT: 'A motor went past a position or speed limit, so the device stopped it.',
  FOLLOWING_ERROR: "A motor couldn't keep up with its target (stalled or blocked), so the device turned it off.",
  ENCODER: 'A position sensor (encoder) stopped giving sensible readings, so the device turned the motor off.',
  OVERCURRENT: 'The motor driver drew too much current and turned the motor off.',
  OVERTEMP: 'The motor driver got too hot and turned the motor off.',
  UNDERVOLTAGE: 'The motor supply voltage dropped too low, so the driver turned the motor off.',
  ESTOP: 'The emergency stop is pressed. Release it first, then clear the fault.',
};

export function faultWords(code: string): string {
  return FAULT_WORDS[code] ?? 'The device reported a problem and stopped.';
}

export class HardwareShell {
  private s: ShellState = {
    connection: 'closed',
    mode: 'simulation',
    devices: [],
    mapping: [],
    busy: null,
    error: null,
    lastStop: null,
    motion: MOTORS_OFF,
    motionBusy: null,
    joints: [],
    stale: false,
    refusal: null,
    zeroed: [],
  };
  private readonly listeners = new Set<Listener>();
  private readonly unsubscribe: (() => void)[];
  /** Arrival times of `hw.telemetry`, per device (ms, `now()`). */
  private readonly frames = new Map<string, number[]>();

  constructor(
    private readonly client: ShellClient,
    private readonly now: () => number = () => performance.now(),
  ) {
    this.unsubscribe = [
      client.onStatus((status) => this.onStatus(status)),
      client.on('hw.device', (msg) => this.onDevice(msg)),
      client.on('hw.status', (msg) =>
        this.update(msg.device, () => ({ link: msg.link, rttMs: msg.rtt_ms ?? null })),
      ),
      client.on('hw.fault', (msg) =>
        this.update(msg.device, (e) => ({
          faults: upsertFault(e.faults, {
            device: msg.device,
            channel: msg.channel ?? null,
            code: msg.code,
            message: msg.message,
          }),
        })),
      ),
      client.on('hw.telemetry', (msg) => this.onTelemetry(msg.device)),
      client.on('hw.mapping', (msg) => this.patch({ mapping: msg.joints, zeroed: keepMapped(this.s.zeroed, msg.joints) })),
      client.on('hw.zeroed', (msg) => this.patch({ zeroed: addZeroed(this.s.zeroed, msg) })),
      client.on('hw.stopped', (msg) => {
        if (this.s.lastStop) this.patch({ lastStop: { ...this.s.lastStop, acked: msg.devices } });
      }),
      client.on('session.mode', (msg) =>
        this.patch(msg.mode === 'hardware' ? { mode: msg.mode } : { mode: msg.mode, motion: MOTORS_OFF, stale: false }),
      ),
      client.on('hw.motion', (msg) =>
        this.patch({ motion: motionOf(msg) }),
      ),
      client.on('state', (msg) => {
        const stale = msg.mode === 'hardware' && msg.source === 'hardware' && msg.stale === true;
        if (stale !== this.s.stale) this.patch({ stale });
      }),
      // A refused `joints.command` (sent without an id) comes back as an error of its own.
      client.on('error', (msg) => {
        if (msg.re === undefined && MOTION_REFUSALS.has(msg.code)) {
          this.patch({ refusal: refusalWords(msg) });
        }
      }),
    ];
  }

  get state(): Readonly<ShellState> {
    return this.s;
  }

  subscribe(listener: Listener): () => void {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  dispose(): void {
    for (const off of this.unsubscribe) off();
    this.listeners.clear();
  }

  // ---- what the shell shows ----------------------------------------------

  /** True while any device is connected: STOP is shown and `Space` stops. */
  get anyDevice(): boolean {
    return this.s.devices.length > 0;
  }

  /** The device this tab controls, else the first one. */
  get primary(): DeviceEntry | null {
    return this.s.devices.find((d) => d.device.control === 'you') ?? this.s.devices[0] ?? null;
  }

  /** Every latched fault, device by device. */
  get faults(): LatchedFault[] {
    return this.s.devices.flatMap((d) => d.faults);
  }

  control(device: string): DeviceControl | null {
    return this.entry(device)?.device.control ?? null;
  }

  /** `hw.telemetry` messages per second over the last second. */
  telemetryHz(device: string): number {
    const times = this.frames.get(device);
    if (!times) return 0;
    this.prune(times);
    return times.length * (1000 / RATE_WINDOW_MS);
  }

  /** The joint a channel drives in this tab's mapping. */
  jointFor(device: string, channel: number | null): string | null {
    if (channel === null) return null;
    return this.s.mapping.find((m) => m.device === device && m.channel === channel)?.joint ?? null;
  }

  // ---- actions -----------------------------------------------------------

  /** STOP every device, now. Returns false when the backend is unreachable. */
  stop(): boolean {
    const sent = this.client.send({ type: 'hw.stop' });
    // A STOP ends motion (SAFETY.md rule 10): the backend confirms with `hw.motion`.
    this.patch({ lastStop: { at: this.now(), sent, acked: null }, motion: { ...this.s.motion, enabled: false } });
    return sent;
  }

  /** The robot's moving joints (`joint_order`), each time a robot is loaded. */
  setJoints(joints: readonly string[]): void {
    // A robot load starts over: its joints are zeroed again before the motors go on.
    this.patch({ joints: [...joints], zeroed: [] });
  }

  /**
   * *Enable motors*. True when the motors are on. A refusal goes to `refusal`, in plain words.
   * With RC servos (ADR-0026), `askServos` shows each servo's park angle first (`app/servos.ts`).
   */
  async enable(askServos?: ServoAsk | null): Promise<boolean> {
    const view = enableButtonView(this.s);
    if (this.s.motionBusy || !view.shown) return false;
    if (view.on) return true;
    if (view.blocked) {
      this.patch({ refusal: view.blocked });
      return false;
    }
    return this.motionRequest('enable', () => enableWithServos(this.client, askServos));
  }

  /** *Disable motors*: the robot stops where it is and holds no more. */
  async disable(): Promise<boolean> {
    if (this.s.motionBusy) return false;
    return this.motionRequest('disable', () => this.client.request({ type: 'hw.disable' }));
  }

  /** The speed cap, 0.05-1 of each joint's velocity limit (motors on only). */
  async setSpeed(fraction: number): Promise<boolean> {
    if (!this.s.motion.enabled) return false;
    const speed = clampSpeed(fraction);
    return this.motionRequest('speed', () => this.client.request({ type: 'hw.speed', fraction: speed }));
  }

  /** A refusal of a request the app made (e.g. `ik.solve` with `apply`), for the toast. */
  reportRefusal(err: unknown): void {
    const e = toShellError(err);
    if (MOTION_REFUSALS.has(e.code)) this.patch({ refusal: refusalWords(e) });
  }

  dismissRefusal(): void {
    this.patch({ refusal: null });
  }

  /** Ask the backend to switch this tab's mode. True when it agreed. */
  async setMode(mode: Mode): Promise<boolean> {
    if (this.s.busy) return false;
    this.patch({ busy: 'mode', error: null });
    try {
      const reply = await this.client.request({ type: 'session.set_mode', mode });
      this.patch({ mode: reply.mode });
      return true;
    } catch (err) {
      this.patch({ error: toShellError(err) });
      return false;
    } finally {
      this.patch({ busy: null });
    }
  }

  async clearFault(fault: Pick<LatchedFault, 'device' | 'channel'>): Promise<boolean> {
    if (this.s.busy) return false;
    this.patch({ busy: faultKey(fault), error: null });
    try {
      // The reply is the device's new `hw.device`, with the faults still latched.
      await this.client.request({
        type: 'hw.clear_fault',
        device: fault.device,
        ...(fault.channel === null ? {} : { channel: fault.channel }),
      });
      return true;
    } catch (err) {
      this.patch({ error: toShellError(err) });
      return false;
    } finally {
      this.patch({ busy: null });
    }
  }

  dismissError(): void {
    this.patch({ error: null });
  }

  private async motionRequest(
    what: 'enable' | 'disable' | 'speed',
    send: () => Promise<{ enabled: boolean; speed: number; measured_only?: string[] }>,
  ): Promise<boolean> {
    this.patch({ motionBusy: what, refusal: null });
    try {
      const reply = await send();
      this.patch({ motion: motionOf(reply) });
      return what === 'disable' ? !reply.enabled : reply.enabled;
    } catch (err) {
      const e = toShellError(err);
      // HW_NOT_HOMED names the joints that lost their zero (e.g. the device restarted).
      const lost = e.code === 'HW_NOT_HOMED' ? new Set(e.details ?? []) : null;
      this.patch({
        refusal: refusalWords(e, what === 'disable' ? 'move' : what),
        ...(lost ? { zeroed: this.s.zeroed.filter((z) => !lost.has(z.joint)) } : {}),
      });
      return false;
    } finally {
      this.patch({ motionBusy: null });
    }
  }

  // ---- internals ---------------------------------------------------------

  private onStatus(connection: ConnectionStatus): void {
    if (connection === 'open') {
      // A new server session: it starts in simulation, with no mapping, and sends
      // `hw.device` for every device still connected (WEBSOCKET_API.md §5).
      this.frames.clear();
      this.patch({
        connection,
        mode: 'simulation',
        devices: [],
        mapping: [],
        busy: null,
        error: null,
        motion: MOTORS_OFF,
        motionBusy: null,
        stale: false,
        zeroed: [],
      });
    } else {
      // The session is gone, and with it the enable (SAFETY.md rules 1 and 5).
      this.patch({ connection, motion: MOTORS_OFF, stale: false });
    }
  }

  private onDevice(msg: HwDevice): void {
    if (msg.status === 'disconnected') {
      this.frames.delete(msg.device);
      this.patch({
        devices: this.s.devices.filter((d) => d.device.device !== msg.device),
        zeroed: this.s.zeroed.filter((z) => z.device !== msg.device),
      });
      return;
    }
    const old = this.entry(msg.device);
    // `hw.device` carries what is latched now; keep the device's words for faults still there.
    const faults = msg.faults.map((f) => {
      const fault = { device: msg.device, channel: f.channel ?? null, code: f.code };
      const known = old?.faults.find((o) => faultKey(o) === faultKey(fault) && o.code === f.code);
      return { ...fault, message: known?.message ?? null };
    });
    const entry: DeviceEntry = old
      ? { ...old, device: msg, faults }
      : { device: msg, link: null, rttMs: null, faults };
    this.patch({
      devices: old
        ? this.s.devices.map((d) => (d.device.device === msg.device ? entry : d))
        : [...this.s.devices, entry],
      // A device that (re)connects has lost its zeros.
      ...(old ? {} : { zeroed: this.s.zeroed.filter((z) => z.device !== msg.device) }),
    });
  }

  private onTelemetry(device: string): void {
    let times = this.frames.get(device);
    if (!times) this.frames.set(device, (times = []));
    times.push(this.now());
    this.prune(times);
  }

  private prune(times: number[]): void {
    const since = this.now() - RATE_WINDOW_MS;
    let drop = 0;
    while (drop < times.length && times[drop]! <= since) drop++;
    if (drop) times.splice(0, drop);
  }

  private entry(device: string): DeviceEntry | undefined {
    return this.s.devices.find((d) => d.device.device === device);
  }

  private update(device: string, change: (e: DeviceEntry) => Partial<DeviceEntry>): void {
    const old = this.entry(device);
    if (!old) return;
    const entry = { ...old, ...change(old) };
    this.patch({ devices: this.s.devices.map((d) => (d === old ? entry : d)) });
  }

  private patch(change: Partial<ShellState>): void {
    this.s = { ...this.s, ...change };
    for (const listener of this.listeners) listener(this.s);
  }
}

/** `hw.motion` as the shell keeps it; `measuredOnly` only when some joint is. */
function motionOf(m: { enabled: boolean; speed: number; measured_only?: string[] }): MotionState {
  return { enabled: m.enabled, speed: m.speed, ...(m.measured_only?.length ? { measuredOnly: [...m.measured_only] } : {}) };
}

function upsertFault(faults: LatchedFault[], fault: LatchedFault): LatchedFault[] {
  const key = faultKey(fault);
  return faults.some((f) => faultKey(f) === key)
    ? faults.map((f) => (faultKey(f) === key ? fault : f))
    : [...faults, fault].sort((a, b) => (a.channel ?? -1) - (b.channel ?? -1));
}

function toShellError(err: unknown): ShellError {
  if (err instanceof WsRequestError) {
    return {
      code: err.code,
      message: err.message,
      ...(err.hint ? { hint: err.hint } : {}),
      ...(err.details?.length ? { details: err.details } : {}),
    };
  }
  return { code: 'ERROR', message: err instanceof Error ? err.message : String(err) };
}
