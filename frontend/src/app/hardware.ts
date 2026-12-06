/**
 * What the app shell knows about hardware (docs/PLAN-phase-2.md P2-T9).
 *
 * `HardwareShell` follows the `hw.*` and `session.mode` messages of one tab
 * and keeps what the status bar, the STOP button and the fault banner show:
 * the connected devices, their link and telemetry rate, the latched faults
 * and this tab's mode. It has no DOM, so it is unit-tested with a fake client
 * (`tests/unit/hardwareShell.test.ts`); `ui/hardwareShell.ts` draws it.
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
}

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
      client.on('hw.mapping', (msg) => this.patch({ mapping: msg.joints })),
      client.on('hw.stopped', (msg) => {
        if (this.s.lastStop) this.patch({ lastStop: { ...this.s.lastStop, acked: msg.devices } });
      }),
      client.on('session.mode', (msg) => this.patch({ mode: msg.mode })),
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
    this.patch({ lastStop: { at: this.now(), sent, acked: null } });
    return sent;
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

  // ---- internals ---------------------------------------------------------

  private onStatus(connection: ConnectionStatus): void {
    if (connection === 'open') {
      // A new server session: it starts in simulation, with no mapping, and sends
      // `hw.device` for every device still connected (WEBSOCKET_API.md §5).
      this.frames.clear();
      this.patch({ connection, mode: 'simulation', devices: [], mapping: [], busy: null, error: null });
    } else {
      this.patch({ connection });
    }
  }

  private onDevice(msg: HwDevice): void {
    if (msg.status === 'disconnected') {
      this.frames.delete(msg.device);
      this.patch({ devices: this.s.devices.filter((d) => d.device.device !== msg.device) });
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

function upsertFault(faults: LatchedFault[], fault: LatchedFault): LatchedFault[] {
  const key = faultKey(fault);
  return faults.some((f) => faultKey(f) === key)
    ? faults.map((f) => (faultKey(f) === key ? fault : f))
    : [...faults, fault].sort((a, b) => (a.channel ?? -1) - (b.channel ?? -1));
}

function toShellError(err: unknown): ShellError {
  if (err instanceof WsRequestError) {
    return { code: err.code, message: err.message, ...(err.hint ? { hint: err.hint } : {}) };
  }
  return { code: 'ERROR', message: err instanceof Error ? err.message : String(err) };
}
