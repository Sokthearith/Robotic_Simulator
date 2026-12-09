/**
 * The Connect wizard (UI_DESIGN.md §5): ① choose a port → ② identify the
 * board → ③ map joints to channels → ④ test and enable (Phase 3).
 *
 * Two parts:
 * - `ConnectWizard`: the state machine. It talks to the backend only through
 *   the WebSocket client (`hw.ports.list`, `hw.connect`, `hw.map`,
 *   `hw.disconnect`, `hw.stop`; in step ④ `session.set_mode`, `hw.enable`,
 *   `hw.disable`, `hw.jog`, `hw.set_zero`) and is unit-tested with a fake client.
 * - Step ④ hands over to the app shell through backend events only: the
 *   `session.mode` and `hw.motion` replies reach every listener of the client,
 *   so the shell sees hardware mode and enabled motors like any other change.
 * - `ConnectWizardView`: a modal dialog that renders that state. A modal
 *   makes the rest of the page inert, so the dialog has its **own STOP
 *   button** whenever a device is connected (SAFETY.md rule 10).
 *
 * The wizard knows capabilities, never board types (CLAUDE.md): a port's
 * `hint` is shown as a guess, and nothing depends on it.
 */
import {
  ArrowLeftRight,
  Cable,
  Check,
  ChevronLeft,
  ChevronRight,
  CircleAlert,
  CircleCheck,
  CircleHelp,
  Cpu,
  createElement,
  Crosshair,
  Eye,
  FlaskConical,
  Minus,
  OctagonX,
  Plus,
  Power,
  PowerOff,
  RefreshCw,
  ShieldAlert,
  TriangleAlert,
  Unplug,
  Usb,
  Wifi,
  X,
  type IconNode,
} from 'lucide';
import type {
  DisplayUnit,
  HwDevice,
  HwStatus,
  JointJson,
  JointMapping,
  Mode,
  PortEntry,
  StateMessage,
} from '../api/messages';
import { WsRequestError, type WsClient } from '../api/ws';
import { enableWithServos, type ServoAsk } from '../app/servos';
import { displayUnit } from '../robots/description';
import {
  addZeroed,
  keepMapped,
  sentence,
  zeroStatus,
  zeroWords,
  type ZeroStatus,
  type ZeroedChannel,
} from '../app/motion';
import {
  channelNote,
  channelProblem,
  channelWords,
  featureWords,
  hasFeature,
  listWords,
  NO_SET_ZERO,
} from './capabilities';
import './connectWizard.css';

// ===========================================================================
// State machine
// ===========================================================================

/** The part of `WsClient` the wizard uses (tests pass a fake). */
export type WizardClient = Pick<WsClient, 'request' | 'send' | 'on'>;

export type WizardStep = 'port' | 'identify' | 'map' | 'test';

export const STEPS: readonly { id: WizardStep; title: string }[] = [
  { id: 'port', title: 'Choose a port' },
  { id: 'identify', title: 'Identify' },
  { id: 'map', title: 'Map joints' },
  { id: 'test', title: 'Test & enable' },
];

/** Serial speeds offered; the protocol default is 921600 (ADR-0007). */
export const BAUD_RATES = [115_200, 230_400, 460_800, 921_600] as const;
export const DEFAULT_BAUD = 921_600;
/** A simulated device has 1 to 7 channels (one TELEMETRY line must hold them). */
export const MAX_FAKE_CHANNELS = 7;

/**
 * What to connect to. `serial`: a port (`typed`: a path the user entered, e.g. a
 * pseudo-terminal, kept even when the port list doesn't show it). `tcp`: a board
 * on the network (ADR-0010). `fake`: the simulated device.
 */
export type PortChoice =
  { kind: 'serial'; port: string; typed?: boolean } | { kind: 'tcp'; host: string; port: number } | { kind: 'fake' };

/** A network device's address (ADR-0010). */
export interface NetAddress {
  host: string;
  port: number;
}

/** The port a network board listens on unless its config says otherwise (ADR-0010). */
export const DEFAULT_TCP_PORT = 5757;
/** Recent network addresses kept. */
export const MAX_RECENT = 5;

/**
 * Where the wizard keeps what it remembers in this browser: recent network
 * addresses and that the network notice was read. By default `browserMemory()`
 * (localStorage); tests pass a map. Nothing in it is needed: it can be empty,
 * or fail.
 */
export interface WizardMemory {
  get(key: string): string | null;
  set(key: string, value: string): void;
}

const RECENT_KEY = 'robosim.wizard.recentAddresses';
const NOTICE_KEY = 'robosim.wizard.networkNoticeRead';

/** localStorage, when the browser allows it; otherwise nothing is remembered. */
export function browserMemory(): WizardMemory {
  return {
    get(key) {
      try {
        return window.localStorage.getItem(key);
      } catch {
        return null;
      }
    },
    set(key, value) {
      try {
        window.localStorage.setItem(key, value);
      } catch {
        // private window, blocked storage: just don't remember
      }
    },
  };
}

/** Remembers nothing. */
export const NO_MEMORY: WizardMemory = {
  get: () => null,
  set: () => undefined,
};

/** ADR-0010: said before the first network connect. */
export const NETWORK_NOTICE =
  'Anyone on this network could connect to this device. Use it only on a network you trust, and keep the E-stop within reach.';

/**
 * The address fields as typed → an address, or why not (null error and null
 * address: nothing typed yet). `host` may carry the port (`robot.local:5757`,
 * `[fe80::1]:5757`); an empty port means 5757.
 */
export function parseNetAddress(
  hostText: string,
  portText: string,
): { address: NetAddress | null; error: string | null } {
  let host = hostText.trim();
  let portPart = portText.trim();
  if (!host) return { address: null, error: null };
  if (/^[a-z][a-z0-9+.-]*:\/\//i.test(host))
    return {
      address: null,
      error: 'Type only the address, without http:// (for example 192.168.1.40).',
    };
  if (/[\s/?#@]/.test(host))
    return {
      address: null,
      error: 'An address has no spaces, slashes or paths: a name like robot.local or an IP address.',
    };
  const withPort = /^(?:\[([^\]]+)\]|([^:]+)):(\d+)$/.exec(host);
  if (withPort) {
    if (portPart !== '' && portPart !== withPort[3])
      return {
        address: null,
        error: `The address says port ${withPort[3]!} and the Port field ${portPart}: give the port once.`,
      };
    host = (withPort[1] ?? withPort[2])!;
    portPart = withPort[3]!;
  } else if (host.startsWith('[') && host.endsWith(']')) {
    host = host.slice(1, -1);
  }
  if (!host || host.length > 253) return { address: null, error: 'That address is too long.' };
  // What the backend accepts (api/schemas.py `_check_host`): an IP address, or a name of
  // dot-separated labels made of letters, digits and inner hyphens.
  if (host.includes(':') ? !isIpv6(host) : !isHostName(host))
    return {
      address: null,
      error: host.includes(':')
        ? "That isn't an IPv6 address. Put a port in the Port field, not after a name."
        : 'A name uses only letters, digits, hyphens and dots between its parts, like robot.local or my-robot-1.local.',
    };
  const port = portPart === '' ? DEFAULT_TCP_PORT : Number(portPart);
  if (!/^\d+$/.test(portPart === '' ? '0' : portPart) || !Number.isInteger(port) || port < 1 || port > 65535)
    return {
      address: null,
      error: 'The port is a whole number from 1 to 65535 (5757 unless your board says otherwise).',
    };
  return { address: { host, port }, error: null };
}

const HOST_LABEL = /^(?!-)[A-Za-z0-9-]{1,63}(?<!-)$/;

/** A host name (or an IPv4 address, which has the same shape): `robot.local`, `192.168.1.40`. */
function isHostName(host: string): boolean {
  return host
    .replace(/\.$/, '')
    .split('.')
    .every((label) => HOST_LABEL.test(label));
}

/** An IPv6 address, with an optional zone (`fe80::1%eth0`), as the URL parser reads one. */
function isIpv6(host: string): boolean {
  const [addr, zone, ...rest] = host.split('%');
  if (rest.length || zone === '' || (zone !== undefined && !/^[A-Za-z0-9_.-]+$/.test(zone))) return false;
  // Only hex digits, colons and dots: the URL parser alone would take `::1]\` (a backslash ends its host).
  if (!/^[0-9A-Fa-f:.]+$/.test(addr!)) return false;
  try {
    return new URL(`http://[${addr!}]/`).hostname.startsWith('[');
  } catch {
    return false;
  }
}

/** `robot.local:5757`, `[fe80::1]:5757`. */
export function formatAddress(a: NetAddress): string {
  return a.host.includes(':') ? `[${a.host}]:${a.port}` : `${a.host}:${a.port}`;
}

function sameAddress(a: NetAddress, b: NetAddress): boolean {
  return a.host.toLowerCase() === b.host.toLowerCase() && a.port === b.port;
}

function loadRecent(memory: WizardMemory): NetAddress[] {
  try {
    const data: unknown = JSON.parse(memory.get(RECENT_KEY) ?? '[]');
    if (!Array.isArray(data)) return [];
    return data
      .filter(
        (a): a is NetAddress =>
          typeof a === 'object' && a !== null && typeof a.host === 'string' && Number.isInteger(a.port),
      )
      .map((a) => ({ host: a.host, port: a.port }))
      .slice(0, MAX_RECENT);
  } catch {
    return [];
  }
}

export interface WizardError {
  code: string;
  message: string;
  hint?: string;
  /** What the backend said, for the curious and for bug reports. */
  details?: string[];
}

/** One jog step: 5° for a revolute joint, 5 mm for a prismatic one (SI). */
export const JOG_ANGLE = (5 * Math.PI) / 180;
export const JOG_LENGTH = 0.005;
/** A jog counts as finished once the measured position is this close to its target (SI). */
const SETTLE_ANGLE = (0.25 * Math.PI) / 180;
const SETTLE_LENGTH = 0.00025;
/** After this long the result is shown even if the target wasn't reached. */
export const SETTLE_TIMEOUT_MS = 3000;

/** The last jog of a joint in step ④. Positions are SI and measured. */
export interface JogResult {
  delta: number;
  /** Measured just before the jog. */
  before: number;
  /** The commanded position after the jog. */
  target: number;
  /** The measured position reached the target (or stopped trying). */
  settled: boolean;
}

/** One mapped joint in step ④. */
export interface TestRow {
  joint: string;
  label: string;
  unit: DisplayUnit;
  prismatic: boolean;
  direction: 1 | -1;
  jog: JogResult | null;
  /** The user saw it move the right way. */
  checked: boolean;
  /** What just happened on this row, in plain words. */
  note: string | null;
  error: WizardError | null;
  /** Set zero was asked for with the motors on: offer to turn them off. */
  zeroNeedsOff: boolean;
}

export type TestBusy = 'motors-on' | 'motors-off' | 'jog' | 'flip' | 'zero' | 'finish';

export interface TestState {
  /** The session's mode, from `session.mode` and `state`. */
  mode: Mode;
  /** The motors are enabled (`hw.motion`, `state`). */
  enabled: boolean;
  /** Measured joint positions in `joints` order (SI), from `state` in hardware mode. */
  measured: number[] | null;
  rows: TestRow[];
  busy: null | TestBusy;
  error: WizardError | null;
  /** Something that happened without the user asking, e.g. STOP turned the motors off. */
  notice: string | null;
  /** The latest result, read out by screen readers. */
  announce: string;
  /** Skip tests was pressed: the warning and its confirm button are shown. */
  confirmSkip: boolean;
}

function initialTest(): TestState {
  return {
    mode: 'simulation',
    enabled: false,
    measured: null,
    rows: [],
    busy: null,
    error: null,
    notice: null,
    announce: '',
    confirmSkip: false,
  };
}

/** One joint in step ③. Values are SI (rad or m); the view converts for display. */
export interface MapRow {
  joint: string;
  label: string;
  unit: DisplayUnit;
  /** `null`: not connected to any channel. */
  channel: number | null;
  gear_ratio: number;
  direction: 1 | -1;
  zero_offset: number;
  /** Prefilled from the robot file's `hardware` block. */
  fromRobotFile: boolean;
  /** The joint is mapped on another device; saving with no channel here leaves that mapping alone. */
  otherDevice: string | null;
  error: string | null;
}

export interface WizardState {
  open: boolean;
  step: WizardStep;
  ports: PortEntry[];
  /** True once `hw.ports.list` has answered at least once. */
  portsListed: boolean;
  choice: PortChoice | null;
  baud: number;
  fakeChannels: number;
  /** Network: the address fields as typed. */
  netHost: string;
  netPort: string;
  /** Why the typed address can't be used, in plain words; null when it can (or nothing is typed). */
  netError: string | null;
  /** Network addresses connected to before, most recent first. */
  recent: NetAddress[];
  /** The network notice (ADR-0010) was read in this browser. */
  netNoticeRead: boolean;
  /** The notice is showing: Connect waits until it is read. */
  netNotice: boolean;
  busy: null | 'ports' | 'connecting' | 'mapping' | 'disconnecting';
  error: WizardError | null;
  /** Something that happened without the user asking, e.g. the device went away. */
  notice: string | null;
  /** The device the wizard works with. */
  device: HwDevice | null;
  /** Every connected device this tab knows about (for "use a connected device"). */
  devices: HwDevice[];
  link: HwStatus | null;
  joints: JointJson[];
  rows: MapRow[];
  /** The mapping the backend holds for this tab (`hw.mapping`). */
  mapped: JointMapping[];
  /** Step ④: test and enable. */
  test: TestState;
  /**
   * Joints zeroed with *Set zero here* (`hw.zeroed`) since their device connected. The motors can't
   * be enabled until every joint whose device can set a zero is (SAFETY.md rule 8).
   */
  zeroed: ZeroedChannel[];
}

type Listener = (state: Readonly<WizardState>) => void;

export class ConnectWizard {
  private s: WizardState;
  private readonly listeners = new Set<Listener>();
  private readonly unsubscribe: (() => void)[];
  /** Per joint: shows a jog's result if the target is never reached. */
  private readonly settleTimers = new Map<string, ReturnType<typeof setTimeout>>();
  /** RC servos (ADR-0026): shows each servo's park angle before an enable; set with `setServoAsk`. */
  private askServos: ServoAsk | null = null;

  constructor(
    private readonly client: WizardClient,
    private readonly memory: WizardMemory = browserMemory(),
  ) {
    this.s = {
      open: false,
      step: 'port',
      ports: [],
      portsListed: false,
      choice: null,
      baud: DEFAULT_BAUD,
      fakeChannels: 2,
      netHost: '',
      netPort: '',
      netError: null,
      recent: loadRecent(memory),
      netNoticeRead: memory.get(NOTICE_KEY) === 'yes',
      netNotice: false,
      busy: null,
      error: null,
      notice: null,
      device: null,
      devices: [],
      link: null,
      joints: [],
      rows: [],
      mapped: [],
      test: initialTest(),
      zeroed: [],
    };
    this.unsubscribe = [
      client.on('hw.device', (msg) => this.onDevice(msg)),
      client.on('hw.status', (msg) => {
        if (msg.device === this.s.device?.device) this.patch({ link: msg });
      }),
      client.on('hw.mapping', (msg) => {
        this.patch({ mapped: msg.joints, zeroed: keepMapped(this.s.zeroed, msg.joints) });
        // Follow changes made elsewhere, but never overwrite rows the user is editing or saving.
        if (this.s.step !== 'map' && this.s.busy !== 'mapping') this.patch({ rows: this.buildRows() });
        this.patchTest({ rows: this.buildTestRows() });
      }),
      client.on('hw.zeroed', (msg) => this.patch({ zeroed: addZeroed(this.s.zeroed, msg) })),
      client.on('session.mode', (msg) => this.onMode(msg.mode)),
      client.on('hw.motion', (msg) => this.onMotion(msg.enabled)),
      client.on('state', (msg) => this.onState(msg)),
    ];
  }

  get state(): Readonly<WizardState> {
    return this.s;
  }

  /** Called with the new state after every change. Returns the unsubscribe function. */
  subscribe(listener: Listener): () => void {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  dispose(): void {
    for (const off of this.unsubscribe) off();
    this.clearSettleTimers();
    this.listeners.clear();
  }

  /**
   * Forget every device and mapping. Call it when the WebSocket (re)opens: the new server
   * session sends the devices and mapping it knows again, and whatever the old session had
   * may be gone (the backend stops and closes a device when its last session leaves).
   */
  reset(): void {
    const hadDevice = this.s.device !== null;
    this.clearSettleTimers();
    this.patch({
      device: null,
      devices: [],
      link: null,
      mapped: [],
      rows: [],
      busy: null,
      // A new session starts in simulation mode with the motors off (rule 1).
      test: initialTest(),
      zeroed: [],
      step: 'port',
      notice: hadDevice ? 'The connection to the backend restarted. Pick your device again.' : this.s.notice,
    });
    if (this.s.open) void this.refreshPorts();
  }

  // ---- opening and moving between steps ----------------------------------

  /** Open the wizard: at ② if a device is connected, else at ① with a fresh port list. */
  open(): void {
    const device = this.s.device ?? this.s.devices[0] ?? null;
    this.patch({ open: true, error: null, notice: null });
    if (device) {
      this.useDevice(device.device);
    } else {
      this.patch({ step: 'port' });
      void this.refreshPorts();
    }
  }

  close(): void {
    this.patch({ open: false, error: null });
  }

  /** The robot's moving joints, in joint order (when a robot is loaded). */
  setJoints(joints: readonly JointJson[]): void {
    // A robot load starts over: its joints are zeroed again before the motors go on.
    this.patch({ joints: [...joints], zeroed: [] });
    this.patch({ rows: this.buildRows() });
    this.patchTest({ rows: this.buildTestRows(), measured: null });
  }

  canGoTo(step: WizardStep): boolean {
    switch (step) {
      case 'port':
        return true;
      case 'identify':
      case 'test':
        return this.s.device !== null;
      case 'map':
        return this.s.device !== null && this.s.joints.length > 0;
    }
  }

  goTo(step: WizardStep): void {
    if (!this.canGoTo(step) || this.s.busy || this.s.test.busy) return;
    if (step === 'map' && this.s.rows.length === 0) this.patch({ rows: this.buildRows() });
    // A mapping change needs the motors off (hw.map is refused while enabled).
    if (this.s.step === 'test' && step !== 'test' && this.s.test.enabled) void this.motorsOff();
    if (step === 'test') this.patchTest({ rows: this.buildTestRows(), error: null, confirmSkip: false });
    this.patch({ step, error: null });
  }

  /** The primary action of each step: connect, next, save the mapping, done. */
  async next(): Promise<void> {
    switch (this.s.step) {
      case 'port':
        if (this.s.device && this.s.choice === null) this.goTo('identify');
        else await this.connect();
        return;
      case 'identify':
        if (this.canGoTo('map')) this.goTo('map');
        else this.goTo('test');
        return;
      case 'map':
        if (await this.saveMapping()) this.goTo('test');
        return;
      case 'test':
        if (this.allChecked()) await this.finish();
        else await this.done();
    }
  }

  back(): void {
    const i = STEPS.findIndex((st) => st.id === this.s.step);
    const prev = STEPS[i - 1];
    if (!prev) return;
    // ③ is skipped going back from ④ when there is nothing to map.
    if (prev.id === 'map' && !this.canGoTo('map')) this.goTo('identify');
    else this.goTo(prev.id);
  }

  // ---- step ①: ports and connecting -------------------------------------

  async refreshPorts(): Promise<void> {
    if (this.s.busy) return;
    this.patch({ busy: 'ports', error: null });
    try {
      const reply = await this.client.request({ type: 'hw.ports.list' });
      const choice = this.s.choice;
      const stillThere = choice?.kind !== 'serial' || choice.typed || reply.ports.some((p) => p.port === choice.port);
      this.patch({
        ports: reply.ports,
        portsListed: true,
        choice: stillThere ? choice : null,
      });
    } catch (err) {
      this.patch({ error: toWizardError(err) });
    } finally {
      this.patch({ busy: null });
    }
  }

  choose(choice: PortChoice | null): void {
    if (choice?.kind === 'serial') {
      const port = choice.port.trim();
      if (!port || this.portInUse(port)) return;
      choice = { ...choice, port };
    }
    if (choice?.kind === 'tcp' && this.addressInUse(choice)) return;
    this.patch({ choice, error: null, netNotice: false });
  }

  /**
   * The network address fields as typed (step ①, "Network (Wi-Fi)"). A usable
   * address becomes the choice; otherwise `netError` says why, in plain words.
   */
  setNetAddress(host: string, port: string): void {
    const { address, error } = parseNetAddress(host, port);
    const inUse = address ? this.addressInUse(address) : null;
    const wasNet = this.s.choice?.kind === 'tcp';
    this.patch({
      netHost: host,
      netPort: port,
      netError: error ?? (inUse ? `This address is already connected, as ${inUse}.` : null),
      netNotice: false,
      error: null,
      choice: address && !inUse ? { kind: 'tcp', ...address } : wasNet ? null : this.s.choice,
    });
  }

  /** Fill in a recent address. */
  useRecent(address: NetAddress): void {
    this.setNetAddress(address.host, String(address.port));
  }

  /** The id of the connected device at this network address, if any. */
  addressInUse(address: NetAddress): string | null {
    const found = this.s.devices.find((d) => {
      const t = d.transport;
      return (
        t['kind'] === 'tcp' &&
        typeof t['host'] === 'string' &&
        sameAddress({ host: t['host'], port: Number(t['port']) }, address)
      );
    });
    return found?.device ?? null;
  }

  /** The network notice was read: remember that in this browser, then connect. */
  async acceptNetworkNotice(): Promise<boolean> {
    this.memory.set(NOTICE_KEY, 'yes');
    this.patch({ netNoticeRead: true, netNotice: false });
    return this.connect();
  }

  dismissNetworkNotice(): void {
    this.patch({ netNotice: false });
  }

  private rememberAddress(address: NetAddress): void {
    const recent = [
      { host: address.host, port: address.port },
      ...this.s.recent.filter((a) => !sameAddress(a, address)),
    ].slice(0, MAX_RECENT);
    this.memory.set(RECENT_KEY, JSON.stringify(recent));
    this.patch({ recent });
  }

  setBaud(baud: number): void {
    if (Number.isInteger(baud) && baud > 0) this.patch({ baud });
  }

  setFakeChannels(n: number): void {
    if (Number.isInteger(n)) this.patch({ fakeChannels: Math.min(MAX_FAKE_CHANNELS, Math.max(1, n)) });
  }

  /** The id of the connected device using this serial port, if any. */
  portInUse(port: string): string | null {
    return this.s.devices.find((d) => d.transport['port'] === port)?.device ?? null;
  }

  /** Open the chosen port (or start a simulated device) and identify the board. */
  async connect(): Promise<boolean> {
    const choice = this.s.choice;
    if (!choice || this.s.busy) return false;
    // ADR-0010: the first network connect in this browser waits for the notice to be read.
    if (choice.kind === 'tcp' && !this.s.netNoticeRead) {
      this.patch({ netNotice: true, error: null });
      return false;
    }
    this.patch({
      busy: 'connecting',
      error: null,
      notice: null,
      netNotice: false,
    });
    try {
      const device =
        choice.kind === 'fake'
          ? await this.client.request({
              type: 'hw.connect',
              transport: 'fake',
              channels: this.s.fakeChannels,
            })
          : choice.kind === 'tcp'
            ? await this.client.request({
                type: 'hw.connect',
                transport: 'tcp',
                host: choice.host,
                port: choice.port,
              })
            : await this.client.request({
                type: 'hw.connect',
                transport: 'serial',
                port: choice.port,
                baud: this.s.baud,
              });
      if (choice.kind === 'tcp') this.rememberAddress(choice);
      this.remember(device);
      this.patch({ device, link: null, choice: null, step: 'identify' });
      this.patch({ rows: this.buildRows() });
      return true;
    } catch (err) {
      this.patch({ error: connectError(err, choice) });
      return false;
    } finally {
      this.patch({ busy: null });
    }
  }

  /** Work with a device that is already connected (from this tab or another). */
  useDevice(id: string): void {
    const device = this.s.devices.find((d) => d.device === id);
    if (!device) return;
    const changed = device.device !== this.s.device?.device;
    this.patch({
      device,
      step: 'identify',
      choice: null,
      error: null,
      ...(changed ? { link: null } : {}),
    });
    if (changed || this.s.rows.length === 0) this.patch({ rows: this.buildRows() });
  }

  async disconnect(): Promise<void> {
    const device = this.s.device;
    if (!device || this.s.busy) return;
    this.patch({ busy: 'disconnecting', error: null });
    try {
      await this.client.request({
        type: 'hw.disconnect',
        device: device.device,
      });
      // The hw.device "disconnected" message does the rest (onDevice).
    } catch (err) {
      this.patch({ error: toWizardError(err) });
    } finally {
      this.patch({ busy: null });
    }
  }

  /**
   * Disconnect one device from outside the wizard (the Hardware place's device
   * panel, Phase 8 S3). The backend sends STOP on disconnect (SAFETY.md rule 5).
   * Resolves to the refusal in plain words, or null when it went.
   */
  async disconnectDevice(id: string): Promise<string | null> {
    try {
      await this.client.request({ type: 'hw.disconnect', device: id });
      return null; // the hw.device "disconnected" message does the rest (onDevice)
    } catch (err) {
      return toWizardError(err).message;
    }
  }

  /** STOP every device. Never refused, whichever tab controls the device. */
  stop(): boolean {
    return this.client.send({ type: 'hw.stop' });
  }

  // ---- step ③: mapping ---------------------------------------------------

  setRow(joint: string, change: Partial<Pick<MapRow, 'channel' | 'gear_ratio' | 'direction' | 'zero_offset'>>): void {
    this.patch({
      rows: this.s.rows.map((r) => (r.joint === joint ? { ...r, ...change, error: null } : r)),
      error: null,
    });
  }

  /** Check the rows, then send `hw.map` for every change. True when the backend has it all. */
  async saveMapping(): Promise<boolean> {
    const device = this.s.device;
    if (!device || this.s.busy) return false;
    const rows = this.validate(this.s.rows);
    if (rows.some((r) => r.error)) {
      this.patch({ rows });
      return false;
    }
    this.patch({ rows, busy: 'mapping', error: null });
    const current = new Map(this.s.mapped.map((m) => [m.joint, m]));
    try {
      // Free channels first, so moving a channel from one joint to another never clashes.
      for (const row of rows) {
        const was = current.get(row.joint);
        if (row.channel === null && was?.device !== device.device) continue; // another device's joint: leave it
        if (was && (row.channel === null || was.device !== device.device || was.channel !== row.channel)) {
          await this.mapOne(row, { type: 'hw.map', joint: row.joint });
        }
      }
      for (const row of rows) {
        if (row.channel === null) continue;
        const was = current.get(row.joint);
        const same =
          was !== undefined &&
          was.device === device.device &&
          was.channel === row.channel &&
          was.gear_ratio === row.gear_ratio &&
          was.direction === row.direction &&
          was.zero_offset === row.zero_offset;
        if (same) continue;
        await this.mapOne(row, {
          type: 'hw.map',
          joint: row.joint,
          device: device.device,
          channel: row.channel,
          gear_ratio: row.gear_ratio,
          direction: row.direction,
          zero_offset: row.zero_offset,
        });
      }
      return true;
    } catch (err) {
      if (!(err instanceof RowError)) this.patch({ error: toWizardError(err) });
      return false;
    } finally {
      this.patch({ busy: null });
    }
  }

  /** The channels a joint can use on the current device. */
  channels(): number[] {
    return Array.from({ length: channelCount(this.s.device) }, (_, i) => i);
  }

  // ---- step ④: test and enable -------------------------------------------

  /** Every mapped joint has been jogged and the user saw it move the right way. */
  allChecked(): boolean {
    const rows = this.s.test.rows;
    return rows.length > 0 && rows.every((r) => r.checked);
  }

  /**
   * Which mapped joints still need *Set zero here* before the motors can go on
   * (SAFETY.md rule 8). Joints on a board without `set_zero` count as done.
   */
  zeros(): ZeroStatus {
    return zeroStatus(
      this.s.joints.map((j) => j.name),
      this.s.mapped,
      this.s.devices,
      this.s.zeroed,
    );
  }

  /** The joint has been zeroed since its device connected. */
  isZeroed(joint: string): boolean {
    return !this.zeros().pending.includes(joint) && this.s.zeroed.some((z) => z.joint === joint);
  }

  /** Phase 7 (P7-T20): the servo dialog, asked before every enable of a robot with RC servos. */
  setServoAsk(ask: ServoAsk | null): void {
    this.askServos = ask;
  }

  /** "Turn on motors for testing": hardware mode (if needed), then `hw.enable`. */
  async motorsOn(): Promise<boolean> {
    if (this.s.busy || this.s.test.busy) return false;
    if (this.zerosMissing()) return false;
    this.patchTest({ busy: 'motors-on', error: null, notice: null, confirmSkip: false });
    try {
      await this.enable();
      this.patchTest({ announce: 'Motors on at 25 % speed. Jog each joint to test it.' });
      return true;
    } catch (err) {
      this.patchTest({ error: plainError(err, 'enable') });
      return false;
    } finally {
      this.patchTest({ busy: null });
    }
  }

  /** `hw.disable`. The joints stay mapped. */
  async motorsOff(): Promise<boolean> {
    if (this.s.test.busy) return false;
    this.patchTest({ busy: 'motors-off', error: null, notice: null });
    try {
      await this.disable();
      this.patchTest({
        rows: this.s.test.rows.map((r) => (r.zeroNeedsOff ? { ...r, zeroNeedsOff: false, error: null } : r)),
        announce: 'Motors off.',
      });
      return true;
    } catch (err) {
      this.patchTest({ error: plainError(err, 'disable') });
      return false;
    } finally {
      this.patchTest({ busy: null });
    }
  }

  /** Move one joint by 5° (or 5 mm) up (`+1`) or down (`-1`). Motors on only. */
  async jog(joint: string, sign: 1 | -1): Promise<boolean> {
    const row = this.testRow(joint);
    const i = this.jointIndex(joint);
    if (!row || i < 0 || this.s.busy || this.s.test.busy || !this.s.test.enabled) return false;
    const delta = sign * (row.prismatic ? JOG_LENGTH : JOG_ANGLE);
    const known = this.s.test.measured?.[i];
    const before = known ?? 0;
    this.clearSettleTimer(joint);
    this.setTestRow(joint, {
      jog: { delta, before, target: before + delta, settled: false },
      note: null,
      error: null,
      zeroNeedsOff: false,
    });
    this.patchTest({ busy: 'jog', error: null, notice: null });
    try {
      const reply = await this.client.request({ type: 'hw.jog', joint, delta });
      const from = known ?? reply.q[i] ?? before; // no reading yet: the reply's is the closest
      const target = reply.q_cmd[i] ?? from + delta;
      this.setTestRow(joint, { jog: { delta, before: from, target, settled: false } });
      this.onState(reply);
      if (!this.testRow(joint)?.jog?.settled) {
        this.settleTimers.set(
          joint,
          setTimeout(() => this.settle(joint), SETTLE_TIMEOUT_MS),
        );
      }
      return true;
    } catch (err) {
      this.setTestRow(joint, { jog: null, error: plainError(err, 'jog') });
      return false;
    } finally {
      this.patchTest({ busy: null });
    }
  }

  /** "Yes": the joint moved the right way. */
  confirm(joint: string): void {
    const row = this.testRow(joint);
    if (!row?.jog) return;
    this.setTestRow(joint, { checked: true, note: null, error: null });
    const left = this.s.test.rows.filter((r) => !r.checked).length;
    this.patchTest({
      announce:
        `${row.label} checked. ` +
        (left === 0 ? 'Every joint is checked: you can enable the motors.' : `${left} to go.`),
    });
  }

  /**
   * "No, flip it": motors off, then the same mapping with the direction reversed
   * (`hw.map` is refused while enabled). The motors stay off until the user turns them on again.
   */
  async flip(joint: string): Promise<boolean> {
    const entry = this.s.mapped.find((m) => m.joint === joint);
    const row = this.testRow(joint);
    if (!entry || !row || this.s.busy || this.s.test.busy) return false;
    this.clearSettleTimer(joint);
    this.patchTest({ busy: 'flip', error: null, notice: null, confirmSkip: false });
    try {
      if (this.s.test.enabled) await this.disable();
      const reply = await this.client.request({
        type: 'hw.map',
        joint,
        device: entry.device,
        channel: entry.channel,
        gear_ratio: entry.gear_ratio,
        direction: entry.direction === 1 ? -1 : 1,
        zero_offset: entry.zero_offset,
      });
      this.patch({ mapped: reply.joints });
      const note = `Direction flipped for ${row.label}. Turn the motors on again, then jog it to check.`;
      this.patchTest({ rows: this.buildTestRows(), announce: note });
      this.setTestRow(joint, { jog: null, checked: false, note, error: null });
      return true;
    } catch (err) {
      this.setTestRow(joint, { error: plainError(err, 'flip') });
      return false;
    } finally {
      this.patchTest({ busy: null });
    }
  }

  /**
   * "Set zero here": the joint reads 0 at its current position (`hw.set_zero`).
   * Motors off only (SAFETY.md rule 8): with them on, nothing is sent and the row
   * offers to turn them off.
   */
  async setZero(joint: string): Promise<boolean> {
    const row = this.testRow(joint);
    if (!row || this.s.busy || this.s.test.busy) return false;
    if (!this.canSetZero(joint)) {
      // The button isn't shown for such a device; nothing is sent either way.
      this.setTestRow(joint, {
        error: { code: 'NOT_SUPPORTED', message: NO_SET_ZERO },
        note: null,
      });
      return false;
    }
    if (this.s.test.enabled) {
      this.setTestRow(joint, { error: ZERO_NEEDS_OFF, zeroNeedsOff: true, note: null });
      this.patchTest({ announce: ZERO_NEEDS_OFF.message });
      return false;
    }
    this.clearSettleTimer(joint);
    this.patchTest({ busy: 'zero', error: null, notice: null });
    try {
      const reply = await this.client.request({ type: 'hw.set_zero', joint });
      const note = `Zero set: ${row.label} reads ${formatValue(reply.value, row.unit)} at this position.`;
      this.setTestRow(joint, { jog: null, note, error: null, zeroNeedsOff: false });
      this.patchTest({ announce: note });
      return true;
    } catch (err) {
      const e = plainError(err, 'zero');
      this.setTestRow(joint, { error: e, zeroNeedsOff: e.code === 'HW_NOT_READY' && this.s.test.enabled });
      return false;
    } finally {
      this.patchTest({ busy: null });
    }
  }

  /** The device driving this joint lists `set_zero` in its features (else *Set zero here* isn't offered). */
  canSetZero(joint: string): boolean {
    return hasFeature(this.jointDevice(joint), 'set_zero');
  }

  /** The device a joint is mapped to (else the wizard's device). */
  jointDevice(joint: string): HwDevice | null {
    const id = this.s.mapped.find((m) => m.joint === joint)?.device;
    return (id === undefined ? null : this.s.devices.find((d) => d.device === id)) ?? this.s.device;
  }

  /** "Skip tests": show the warning first. */
  skipTests(): void {
    this.patchTest({ confirmSkip: true });
  }

  cancelSkip(): void {
    this.patchTest({ confirmSkip: false });
  }

  /**
   * "Enable motors": hardware mode, `hw.enable` (the same reply if the motors are
   * already on), then close. The shell sees `session.mode` and `hw.motion` itself.
   */
  async finish(): Promise<boolean> {
    if (this.s.busy || this.s.test.busy) return false;
    if (!this.s.test.enabled && this.zerosMissing()) return false;
    this.patchTest({ busy: 'finish', error: null, notice: null });
    try {
      await this.enable();
      this.patchTest({ confirmSkip: false });
      this.close();
      return true;
    } catch (err) {
      this.patchTest({ error: plainError(err, 'enable') });
      return false;
    } finally {
      this.patchTest({ busy: null });
    }
  }

  /** "Done" before every joint is checked: close, with the motors off. */
  async done(): Promise<void> {
    if (this.s.test.enabled && !(await this.motorsOff())) return;
    this.close();
  }

  private async enable(): Promise<void> {
    if (this.s.test.mode !== 'hardware') {
      const reply = await this.client.request({ type: 'session.set_mode', mode: 'hardware' });
      this.onMode(reply.mode);
    }
    try {
      // RC servos (ADR-0026): the servo dialog names each park angle first.
      const motion = await enableWithServos(this.client, this.askServos);
      this.patchTest({ enabled: motion.enabled });
    } catch (err) {
      // The backend asks the device itself: a restart forgets its zeros (HW_NOT_HOMED names the joints).
      if (err instanceof WsRequestError && err.code === 'HW_NOT_HOMED') {
        const lost = new Set(err.details ?? []);
        this.patch({ zeroed: this.s.zeroed.filter((z) => !lost.has(z.joint)) });
      }
      throw err;
    }
  }

  /** Some joint still needs its zero: say so on step ④ and send nothing. */
  private zerosMissing(): boolean {
    const words = zeroWords(this.zeros());
    if (!words) return false;
    this.patchTest({ error: { code: 'HW_NOT_HOMED', message: words, hint: ZERO_FIRST_HINT }, announce: words });
    return true;
  }

  private async disable(): Promise<void> {
    const motion = await this.client.request({ type: 'hw.disable' });
    this.patchTest({ enabled: motion.enabled });
  }

  private onMode(mode: Mode): void {
    if (mode === this.s.test.mode) return;
    this.patchTest({ mode, ...(mode === 'simulation' ? { enabled: false, measured: null } : {}) });
  }

  /** `hw.motion`: also pushed when motion ends without being asked (STOP, a fault...). */
  private onMotion(enabled: boolean): void {
    const t = this.s.test;
    if (enabled === t.enabled) return;
    this.patchTest({ enabled, ...(!enabled && !turningOff(t) ? { notice: this.offNotice() } : {}) });
  }

  /**
   * The `state` stream (30 Hz in hardware mode). It only notifies listeners when
   * something step ④ shows has changed, so the dialog isn't redrawn 30 times a second.
   */
  private onState(msg: StateMessage): void {
    const t = this.s.test;
    const hardware = msg.mode === 'hardware';
    const measured = !hardware ? null : msg.source === 'hardware' ? [...msg.q] : t.measured;
    const settled: string[] = [];
    const rows = t.rows.map((r) => {
      const q = measured?.[this.jointIndex(r.joint)];
      if (!r.jog || r.jog.settled || q === undefined) return r;
      if (Math.abs(q - r.jog.target) > (r.prismatic ? SETTLE_LENGTH : SETTLE_ANGLE)) return r;
      settled.push(r.joint);
      return { ...r, jog: { ...r.jog, settled: true } };
    });
    const next: TestState = { ...t, mode: msg.mode, enabled: hardware && msg.enabled === true, measured, rows };
    if (
      settled.length === 0 &&
      next.enabled === t.enabled &&
      next.mode === t.mode &&
      this.shown(next) === this.shown(t)
    ) {
      this.s = { ...this.s, test: next }; // nothing step ④ shows has changed: no redraw
      return;
    }
    for (const joint of settled) this.clearSettleTimer(joint);
    if (settled.length > 0) {
      next.announce = next.rows
        .filter((r) => settled.includes(r.joint))
        .map((r) => this.jogWords(r, measured))
        .join(' ');
    }
    if (t.enabled && !next.enabled && !turningOff(t)) next.notice = this.offNotice();
    this.patch({ test: next });
  }

  private offNotice(): string | null {
    return this.s.step === 'test'
      ? 'The motors turned off (STOP, a fault or a mode change). Turn them on again to keep testing.'
      : null;
  }

  /**
   * The live numbers step ④ shows (Now and Change, formatted: 0.1 of a display unit),
   * while it is shown. Compared as text, so `−0.0°` and `0.0°` are the same.
   */
  private shown(t: TestState): string {
    if (!t.measured || !this.s.open || this.s.step !== 'test') return '';
    return t.rows
      .map((r) => {
        const { now, change } = readoutText(r, t.measured?.[this.jointIndex(r.joint)]);
        return `${now} ${change}`;
      })
      .join('|');
  }

  /** The timeout ran out: show what the joint did, even though it didn't reach the target. */
  private settle(joint: string): void {
    this.settleTimers.delete(joint);
    const row = this.testRow(joint);
    if (!row?.jog || row.jog.settled) return;
    const done = { ...row, jog: { ...row.jog, settled: true } };
    this.setTestRow(joint, { jog: done.jog });
    this.patchTest({ announce: `${this.jogWords(done, this.s.test.measured)} It didn't reach its target.` });
  }

  private jogWords(row: TestRow, measured: number[] | null): string {
    const jog = row.jog;
    const now = measured?.[this.jointIndex(row.joint)];
    if (!jog || now === undefined) return '';
    return (
      `${row.label} moved ${formatValue(now - jog.before, row.unit, true)}, ` +
      `from ${formatValue(jog.before, row.unit)} to ${formatValue(now, row.unit)}. Did it move the right way?`
    );
  }

  private clearSettleTimer(joint: string): void {
    const timer = this.settleTimers.get(joint);
    if (timer !== undefined) clearTimeout(timer);
    this.settleTimers.delete(joint);
  }

  private clearSettleTimers(): void {
    for (const timer of this.settleTimers.values()) clearTimeout(timer);
    this.settleTimers.clear();
  }

  private jointIndex(joint: string): number {
    return this.s.joints.findIndex((j) => j.name === joint);
  }

  private testRow(joint: string): TestRow | undefined {
    return this.s.test.rows.find((r) => r.joint === joint);
  }

  private setTestRow(joint: string, change: Partial<TestRow>): void {
    this.patchTest({ rows: this.s.test.rows.map((r) => (r.joint === joint ? { ...r, ...change } : r)) });
  }

  /** One row per mapped joint, in joint order; a row keeps its results while its direction is unchanged. */
  private buildTestRows(): TestRow[] {
    const old = new Map(this.s.test.rows.map((r) => [r.joint, r]));
    const mapped = new Map(this.s.mapped.map((m) => [m.joint, m]));
    return this.s.joints.flatMap((j): TestRow[] => {
      const m = mapped.get(j.name);
      if (!m) return [];
      const was = old.get(j.name);
      if (was && was.direction === m.direction) return [was];
      return [
        {
          joint: j.name,
          label: j.label || j.name,
          unit: displayUnit(j),
          prismatic: j.type === 'prismatic',
          direction: m.direction,
          jog: null,
          checked: false,
          note: null,
          error: null,
          zeroNeedsOff: false,
        },
      ];
    });
  }

  private patchTest(change: Partial<TestState>): void {
    this.patch({ test: { ...this.s.test, ...change } });
  }

  // ---- internals ---------------------------------------------------------

  private async mapOne(row: MapRow, msg: Parameters<WizardClient['request']>[0] & { type: 'hw.map' }): Promise<void> {
    try {
      const reply = await this.client.request(msg);
      this.patch({ mapped: reply.joints });
    } catch (err) {
      const e = toWizardError(err);
      this.patch({
        rows: this.s.rows.map((r) => (r.joint === row.joint ? { ...r, error: e.message } : r)),
        error: e,
      });
      throw new RowError();
    }
  }

  private validate(rows: MapRow[]): MapRow[] {
    const used = new Map<number, string>();
    return rows.map((row) => {
      let error: string | null = null;
      if (row.channel !== null) {
        const other = used.get(row.channel);
        if (other !== undefined) error = `Channel ${row.channel} is already used by ${other}.`;
        else used.set(row.channel, row.label);
        if (row.channel >= channelCount(this.s.device)) error = `This device has no channel ${row.channel}.`;
        else error = channelProblem(this.s.device, row.channel) ?? error;
        if (!Number.isFinite(row.gear_ratio) || row.gear_ratio === 0)
          error = 'The gear ratio must be a number other than 0.';
        else if (!Number.isFinite(row.zero_offset)) error = 'The zero offset must be a number.';
      }
      return { ...row, error };
    });
  }

  /**
   * Rows for step ③: the backend's mapping for this device if there is one,
   * else the robot file's `hardware` blocks, else a suggestion (joint i →
   * channel i) for the user to check against the wiring.
   */
  private buildRows(): MapRow[] {
    const device = this.s.device;
    const joints = this.s.joints;
    if (!device || joints.length === 0) return [];
    const count = channelCount(device);
    const mapped = new Map(this.s.mapped.filter((m) => m.device === device.device).map((m) => [m.joint, m]));
    const elsewhere = new Map(this.s.mapped.filter((m) => m.device !== device.device).map((m) => [m.joint, m.device]));
    const fromFile = joints.map((j) => robotFileMapping(j.hardware));
    const anyFromFile = fromFile.some((m) => m !== null);
    return joints.map((joint, i) => {
      const base = {
        joint: joint.name,
        label: joint.label || joint.name,
        unit: displayUnit(joint),
        fromRobotFile: false,
        otherDevice: elsewhere.get(joint.name) ?? null,
        error: null,
      };
      const m = mapped.get(joint.name);
      if (m)
        return {
          ...base,
          channel: m.channel,
          gear_ratio: m.gear_ratio,
          direction: m.direction,
          zero_offset: m.zero_offset,
        };
      const f = fromFile[i];
      if (f)
        return {
          ...base,
          ...f,
          channel: f.channel < count ? f.channel : null,
          fromRobotFile: true,
        };
      // Suggest joint i on channel i, but never move a joint that another device drives.
      const channel = !anyFromFile && mapped.size === 0 && !base.otherDevice && i < count ? i : null;
      return {
        ...base,
        channel,
        gear_ratio: 1,
        direction: 1 as const,
        zero_offset: 0,
      };
    });
  }

  private onDevice(msg: HwDevice): void {
    this.remember(msg);
    const current = this.s.device;
    if (current?.device !== msg.device) return;
    if (msg.status === 'disconnected') {
      const why = msg.reason ? `: ${msg.reason}` : '';
      this.clearSettleTimers();
      this.patch({
        device: null,
        link: null,
        rows: [],
        test: { ...initialTest(), mode: this.s.test.mode },
        step: 'port',
        notice: `${deviceName(current)} was disconnected${why}.`,
      });
      if (this.s.open && !this.s.portsListed) void this.refreshPorts();
    } else {
      this.patch({ device: msg });
    }
  }

  private remember(msg: HwDevice): void {
    const others = this.s.devices.filter((d) => d.device !== msg.device);
    // A device that disconnects, or connects again, has lost its zeros.
    const fresh = msg.status === 'disconnected' || others.length === this.s.devices.length;
    this.patch({
      devices: msg.status === 'connected' ? [...others, msg] : others,
      ...(fresh ? { zeroed: this.s.zeroed.filter((z) => z.device !== msg.device) } : {}),
    });
  }

  private patch(change: Partial<WizardState>): void {
    this.s = { ...this.s, ...change };
    for (const listener of this.listeners) listener(this.s);
  }
}

class RowError extends Error {}

/** A device's name for people: the board's own name, else its id. */
export function deviceName(device: HwDevice): string {
  return device.info?.device ?? device.device;
}

/** Where a device is connected, in words. */
export function deviceWhere(device: HwDevice): string {
  const t = device.transport;
  if (t['kind'] === 'serial') return `${String(t['port'])} · ${Number(t['baud']).toLocaleString('en')} baud`;
  if (t['kind'] === 'loopback') return 'Simulated, inside the backend';
  if (t['kind'] === 'tcp') return `Network · ${formatAddress({ host: String(t['host']), port: Number(t['port']) })}`;
  return String(t['kind'] ?? 'unknown link');
}

function channelCount(device: HwDevice | null): number {
  return device?.info?.channels ?? device?.capabilities?.channels.length ?? 0;
}

/** The robot file's `hardware` block of a joint (SI), or null. */
function robotFileMapping(hw: unknown): {
  channel: number;
  gear_ratio: number;
  direction: 1 | -1;
  zero_offset: number;
} | null {
  if (!hw || typeof hw !== 'object') return null;
  const h = hw as Record<string, unknown>;
  if (typeof h['channel'] !== 'number' || !Number.isInteger(h['channel'])) return null;
  return {
    channel: h['channel'],
    gear_ratio: typeof h['gear_ratio'] === 'number' && h['gear_ratio'] !== 0 ? h['gear_ratio'] : 1,
    direction: h['direction'] === -1 ? -1 : 1,
    zero_offset: typeof h['zero_offset'] === 'number' ? h['zero_offset'] : 0,
  };
}

function toWizardError(err: unknown): WizardError {
  if (err instanceof WsRequestError) {
    return {
      code: err.code,
      message: err.message,
      ...(err.hint ? { hint: err.hint } : {}),
      ...(err.details?.length ? { details: err.details } : {}),
    };
  }
  return {
    code: 'ERROR',
    message: err instanceof Error ? err.message : String(err),
  };
}

/**
 * A failed connect in plain words. Over the network the usual causes are a
 * wrong address, a board that is off or on another network, and another
 * computer already connected (ADR-0010: one client at a time).
 */
function connectError(err: unknown, choice: PortChoice): WizardError {
  const e = toWizardError(err);
  if (choice.kind !== 'tcp') return e;
  const where = formatAddress(choice);
  const words = (message: string, hint: string): WizardError => ({
    code: e.code,
    message,
    hint,
    details: [e.message, ...(e.details ?? [])],
  });
  switch (e.code) {
    case 'HW_BUSY':
      return words(
        `Another computer is connected to the device at ${where}.`,
        'A network board serves one computer at a time. Disconnect it there, or restart the board, then try again.',
      );
    case 'HW_TIMEOUT':
      return words(
        `No answer from ${where} within 2 seconds.`,
        'Check the address, that the board is powered, and that it is on the same network as this computer.',
      );
    case 'HW_NOT_CONNECTED':
      return words(
        `Couldn't connect to ${where}.`,
        `Check the address and the port (${DEFAULT_TCP_PORT} unless your board says otherwise). The details say what went wrong.`,
      );
    default:
      return e;
  }
}

type TestAction = 'enable' | 'disable' | 'jog' | 'flip' | 'zero';

/** Step ④ is turning the motors off itself, so their going off is no surprise. */
function turningOff(t: TestState): boolean {
  return t.busy === 'motors-off' || t.busy === 'flip';
}

/** How to zero the joints, for the motors that wait for it (SAFETY.md rule 8). */
const ZERO_FIRST_HINT =
  'With the motors off, move each joint by hand to its zero position, then press Set zero here on its row below.';

const ZERO_NEEDS_OFF: WizardError = {
  code: 'HW_NOT_READY',
  message: 'A zero can only be set with the motors off.',
  hint: 'Turn the motors off, then press Set zero here again.',
};

/** Plain words first; what the backend said goes in the details (UI_DESIGN.md: beginner-first). */
function plainError(err: unknown, action: TestAction): WizardError {
  const e = toWizardError(err);
  const words = (message: string, hint?: string): WizardError => ({
    code: e.code,
    message,
    ...(hint ? { hint } : {}),
    details: [e.message, ...(e.details ?? [])],
  });
  switch (e.code) {
    case 'HW_NOT_READY':
      if (action === 'enable')
        return words(
          "The motors can't be turned on yet.",
          'Every joint needs a channel, and a position reading inside its limits. The details say what is missing.',
        );
      if (action === 'jog') return words("The joint can't move: the motors are off.", 'Turn the motors on first.');
      if (action === 'zero') return words(ZERO_NEEDS_OFF.message, ZERO_NEEDS_OFF.hint);
      return words("That isn't possible right now.");
    case 'HW_NOT_HOMED':
      // The backend's words name the joints; it asks the board, so a restart that lost a zero shows here.
      return {
        code: e.code,
        message: sentence(e.message),
        hint: e.hint ? sentence(e.hint) : ZERO_FIRST_HINT,
      };
    case 'HW_FAULT':
      return words(
        'The board reports a fault, so the motors stay off.',
        'Close this window, check the robot, then press Clear fault in the red banner and try again.',
      );
    case 'HW_BUSY':
      return words(
        'Another window or tab controls this device.',
        'Test it from that tab. You can still press STOP here.',
      );
    case 'HW_NOT_CONNECTED':
      return words("The device isn't connected anymore.", 'Go back to step 1 and connect it again.');
    case 'OUT_OF_LIMITS':
      return action === 'zero'
        ? words("That zero is outside the joint's limits.")
        : words('That move would go past the joint limit, so nothing moved.', 'Jog the other way.');
    case 'COLLISION':
      return words('That move would make the robot hit itself or the floor, so nothing moved.', 'Jog the other way.');
    case 'HW_TIMEOUT':
      return words("The board didn't answer in time.", 'Check the cable and the link, then try again.');
    case 'NOT_SUPPORTED':
      return action === 'zero' ? words(NO_SET_ZERO) : words("This board can't do that, so nothing was sent.", e.hint);
    case 'DISCONNECTED':
      return words('The connection to the backend was lost.', 'Wait for it to reconnect, then try again.');
    default:
      return e;
  }
}

/** An SI value in its display unit: `5.0°`, `+5.0°` (`signed`), `12.5 mm`. */
export function formatValue(si: number, unit: DisplayUnit, signed = false): string {
  const digits = unit === 'rad' ? 3 : unit === 'm' ? 4 : 1;
  const v = si / UNIT[unit].scale;
  const rounded = Number(v.toFixed(digits));
  const text = (rounded === 0 ? 0 : rounded).toFixed(digits); // never "-0.0"
  const sign = signed && rounded > 0 ? '+' : '';
  const symbol = UNIT[unit].symbol;
  return `${sign}${text.replace('-', '−')}${symbol === '°' ? '°' : ` ${symbol}`}`;
}

/** A step ④ row's live numbers as shown: the measured position now and its change since the jog. */
export function readoutText(row: TestRow, now: number | undefined): { now: string; change: string } {
  const jog = row.jog;
  return {
    now: now === undefined ? '—' : formatValue(now, row.unit),
    change: jog && now !== undefined ? formatValue(now - jog.before, row.unit, true) : '—',
  };
}

// ===========================================================================
// View
// ===========================================================================

type Child = Node | string | null | false | undefined;
type Attrs = Record<string, string | number | boolean | null | undefined | ((ev: Event) => void)>;

/** A tiny element builder: `on*` attributes become listeners, `false`/`null` are left out. */
function h<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  attrs: Attrs = {},
  ...children: Child[]
): HTMLElementTagNameMap[K] {
  const el = document.createElement(tag);
  for (const [key, value] of Object.entries(attrs)) {
    if (value === null || value === undefined || value === false) continue;
    if (typeof value === 'function') el.addEventListener(key.slice(2), value);
    else if (key === 'class') el.className = String(value);
    else el.setAttribute(key, value === true ? '' : String(value));
  }
  for (const child of children) if (child !== null && child !== false && child !== undefined) el.append(child);
  return el;
}

function icon(node: IconNode, size = 18): SVGElement {
  const svg = createElement(node);
  svg.setAttribute('width', String(size));
  svg.setAttribute('height', String(size));
  svg.setAttribute('aria-hidden', 'true');
  svg.classList.add('cw-icon');
  return svg;
}

/** SI → display units (degrees, millimetres...) and back, for the zero offset. */
const UNIT: Record<DisplayUnit, { scale: number; symbol: string; step: number }> = {
  deg: { scale: Math.PI / 180, symbol: '°', step: 0.1 },
  rad: { scale: 1, symbol: 'rad', step: 0.001 },
  mm: { scale: 0.001, symbol: 'mm', step: 0.1 },
  m: { scale: 1, symbol: 'm', step: 0.0001 },
};

const BOARD_HELP = [
  'Use a USB cable that carries data. Some cables only charge.',
  'Close other programs that use the port, like a serial monitor or the Arduino IDE.',
  'Windows and macOS may need a driver for the USB chip (CP210x or CH340).',
  "On Linux, add yourself to the 'dialout' group, then log out and back in.",
  'Try another USB port, then press Refresh.',
];

/** The wizard as a modal dialog. Call `wizard.open()` to show it. */
export class ConnectWizardView {
  readonly dialog: HTMLDialogElement;
  private frame = 0;
  /** The last control that had focus: a button that was disabled while busy gets it back. */
  private lastFocus = '';
  /** Which <details> are open, so a re-render keeps them open. */
  private readonly openDetails = new Set<string>();
  /** Step ④'s results for screen readers. It is never redrawn, so each new text is read once. */
  private readonly live = h('p', { id: 'cw-live', class: 'cw-sr', role: 'status', 'aria-live': 'polite' });
  private shownConfirmSkip = false;
  private shownNetNotice = false;
  /** What the dialog was last built from (`structure`): the same again means nothing to rebuild. */
  private drawn = '';

  constructor(
    private readonly wizard: ConnectWizard,
    parent: HTMLElement = document.body,
  ) {
    this.dialog = h('dialog', { class: 'cw', 'aria-labelledby': 'cw-title' });
    // Esc closes the wizard; the device stays connected.
    this.dialog.addEventListener('cancel', (ev) => {
      ev.preventDefault();
      wizard.close();
    });
    this.dialog.addEventListener('focusin', (ev) => {
      if (ev.target instanceof HTMLElement && ev.target.id) this.lastFocus = ev.target.id;
    });
    this.dialog.addEventListener(
      'toggle',
      (ev) => {
        const d = ev.target;
        if (!(d instanceof HTMLDetailsElement) || !d.id) return;
        if (d.open) this.openDetails.add(d.id);
        else this.openDetails.delete(d.id);
      },
      true, // toggle doesn't bubble
    );
    this.dialog.append(this.live);
    parent.append(this.dialog);
    wizard.subscribe(() => this.schedule());
    this.render();
  }

  /** One render per frame. Focus has moved by then (e.g. Tab after a change), so it is kept. */
  private schedule(): void {
    if (this.frame) return;
    this.frame = requestAnimationFrame(() => {
      this.frame = 0;
      this.render();
    });
  }

  /**
   * Rebuild the dialog when something it shows has changed. Telemetry alone (the
   * 30 Hz `state` stream, the 1 Hz `hw.status`) never rebuilds it: step ④'s live
   * numbers are updated in place, so buttons, focus and clicks survive.
   */
  render(): void {
    const s = this.wizard.state;
    const structure = this.structure(s);
    if (structure === this.drawn && this.dialog.open === s.open) {
      this.updateLive(s);
      return;
    }
    this.drawn = structure;
    const active = document.activeElement;
    const inside = active instanceof HTMLElement && this.dialog.contains(active) && active !== this.dialog;
    const focusId = inside ? active.id : this.lastFocus;
    // A rebuild while typing (an edit dropped a stale choice) keeps the caret where it was.
    const caret =
      inside && active instanceof HTMLInputElement && typeof active.selectionStart === 'number'
        ? [active.selectionStart, active.selectionEnd ?? active.selectionStart]
        : null;

    for (const child of [...this.dialog.childNodes]) if (child !== this.live) child.remove();
    this.live.before(this.header(s), this.stepper(s), this.alerts(s), this.body(s), this.footer(s));
    this.dialog.setAttribute('aria-busy', String(s.busy !== null || s.test.busy !== null));
    this.updateLive(s);

    if (s.open && !this.dialog.open) this.dialog.showModal();
    if (!s.open && this.dialog.open) this.dialog.close();
    if (!this.dialog.open) return;
    // Skip tests: the warning gets focus on its safe choice.
    const skipShown = s.step === 'test' && s.test.confirmSkip && !this.shownConfirmSkip;
    this.shownConfirmSkip = s.step === 'test' && s.test.confirmSkip;
    const noticeShown = s.netNotice && !this.shownNetNotice;
    this.shownNetNotice = s.netNotice;
    // The network notice: focus on its safe choice too, so a second Enter doesn't connect unread.
    const wanted = skipShown ? 'cw-skip-cancel' : noticeShown ? 'cw-net-cancel' : focusId;
    const found = wanted ? document.getElementById(wanted) : null;
    const target = found && this.dialog.contains(found) ? found : this.fallbackFocus(wanted, s);
    if (target && this.dialog.contains(target) && !target.matches(':disabled')) {
      target.focus();
      if (caret && target.id === focusId && target instanceof HTMLInputElement && target.setSelectionRange)
        target.setSelectionRange(caret[0]!, caret[1]!);
    } else if (!this.dialog.contains(document.activeElement) || document.activeElement === this.dialog) {
      // The focused control is gone (e.g. a new step): start at the primary action.
      const next = document.getElementById('cw-next');
      if (next && !next.matches(':disabled')) next.focus();
    }
  }

  /**
   * Everything the dialog is built from, except what `updateLive` changes in place: the
   * measured positions (step ④'s Now and Change), the link's round trip (step ②) and
   * the screen-reader text. The link counts only on the step that shows it.
   */
  private structure(s: Readonly<WizardState>): string {
    return JSON.stringify({
      ...s,
      link: s.step === 'identify' ? (s.link?.link ?? 'checking') : null,
      test: { ...s.test, measured: null, announce: '' },
      typedPath: this.typedPath,
      net: [this.netHostText, this.netPortText],
    });
  }

  /** What changes without a rebuild, where the text differs: the live numbers and the announcement. */
  private updateLive(s: Readonly<WizardState>): void {
    const announce = s.step === 'test' ? s.test.announce : '';
    if (this.live.textContent !== announce) this.live.textContent = announce;
    if (s.step === 'identify') setText(this.dialog.querySelector('#cw-link-rtt'), rttText(s.link));
    if (s.step !== 'test') return;
    for (const row of s.test.rows) {
      const id = domId(row.joint);
      const { now, change } = readoutText(row, s.test.measured?.[this.jointIndexIn(s, row.joint)]);
      setText(this.dialog.querySelector(`#cw-jog-now-${id}`), now);
      setText(this.dialog.querySelector(`#cw-jog-change-${id}`), change);
    }
  }

  private jointIndexIn(s: Readonly<WizardState>, joint: string): number {
    return s.joints.findIndex((j) => j.name === joint);
  }

  /** Where focus goes when the focused control went away, so keyboard users keep their place in step ④. */
  private fallbackFocus(id: string, s: Readonly<WizardState>): HTMLElement | null {
    const byId = (x: string): HTMLElement | null => document.getElementById(x);
    const m = /^cw-(yes|no|zero-off)-(.+)$/.exec(id);
    if (m) {
      const [, kind, row] = m;
      if (kind === 'no') return byId('cw-motors'); // flipped: the motors are off, turn them on again
      if (kind === 'zero-off') return byId(`cw-zero-${row}`); // motors off: now set the zero
      const next = s.test.rows.find((r) => !r.checked);
      return next ? byId(`cw-jog-plus-${domId(next.joint)}`) : byId('cw-next');
    }
    if (id === 'cw-skip-cancel' || id === 'cw-skip-confirm') return byId('cw-skip');
    if (id === 'cw-skip') return byId('cw-skip-cancel');
    return null;
  }

  private details(id: string, summary: Child[], ...content: Child[]): HTMLDetailsElement {
    return h(
      'details',
      { id, class: 'cw-details', open: this.openDetails.has(id) },
      h('summary', { id: `${id}-summary` }, ...summary),
      ...content,
    );
  }

  // ---- frame -------------------------------------------------------------

  private header(s: Readonly<WizardState>): HTMLElement {
    const connected = s.devices.length > 0;
    return h(
      'header',
      { class: 'cw-header' },
      h('span', { class: 'cw-header-icon' }, icon(Cpu, 20)),
      h('h2', { id: 'cw-title' }, 'Connect hardware'),
      connected &&
        h(
          'button',
          {
            id: 'cw-stop',
            type: 'button',
            class: 'cw-stop',
            'aria-keyshortcuts': 'Space',
            title: 'Stop every motor now (Space)',
            onclick: () => this.wizard.stop(),
          },
          icon(OctagonX, 20),
          'STOP',
        ),
      h(
        'button',
        {
          id: 'cw-close',
          type: 'button',
          class: 'cw-icon-button',
          'aria-label': 'Close',
          onclick: () => this.wizard.close(),
        },
        icon(X, 20),
      ),
    );
  }

  private stepper(s: Readonly<WizardState>): HTMLElement {
    const current = STEPS.findIndex((st) => st.id === s.step);
    return h(
      'nav',
      { class: 'cw-stepper', 'aria-label': 'Progress' },
      h('p', { class: 'cw-sr' }, `Step ${current + 1} of ${STEPS.length}: ${STEPS[current]?.title ?? ''}`),
      h(
        'ol',
        {},
        ...STEPS.map((st, i) => {
          const state = i < current ? 'done' : i === current ? 'current' : 'todo';
          const reachable = i !== current && this.wizard.canGoTo(st.id) && s.busy === null && i < current;
          const content = [
            h(
              'span',
              { class: 'cw-step-dot', 'aria-hidden': 'true' },
              state === 'done' ? icon(CircleCheck, 16) : String(i + 1),
            ),
            h('span', { class: 'cw-step-title' }, st.title),
          ];
          return h(
            'li',
            {
              class: `cw-step cw-step-${state}`,
              'aria-current': state === 'current' ? 'step' : null,
            },
            reachable
              ? h(
                  'button',
                  {
                    id: `cw-goto-${st.id}`,
                    type: 'button',
                    onclick: () => this.wizard.goTo(st.id),
                  },
                  ...content,
                )
              : h('span', {}, ...content),
          );
        }),
      ),
    );
  }

  private alerts(s: Readonly<WizardState>): HTMLElement {
    return h(
      'div',
      { class: 'cw-alerts' },
      s.notice && h('div', { class: 'cw-callout cw-callout-info', role: 'status' }, icon(Unplug), h('p', {}, s.notice)),
      s.error &&
        h(
          'div',
          { class: 'cw-callout cw-callout-danger', role: 'alert' },
          icon(CircleAlert),
          h(
            'div',
            {},
            h('p', {}, s.error.message),
            s.error.hint && h('p', { class: 'cw-muted' }, s.error.hint),
            h('p', { class: 'cw-code' }, s.error.code),
          ),
        ),
    );
  }

  private body(s: Readonly<WizardState>): HTMLElement {
    const main = h('div', { class: 'cw-body' });
    switch (s.step) {
      case 'port':
        main.append(...this.portStep(s));
        break;
      case 'identify':
        main.append(...this.identifyStep(s));
        break;
      case 'map':
        main.append(...this.mapStep(s));
        break;
      case 'test':
        main.append(...this.testStep(s));
        break;
    }
    return main;
  }

  private footer(s: Readonly<WizardState>): HTMLElement {
    const busyLabel = {
      ports: 'Looking for ports…',
      connecting: 'Connecting…',
      mapping: 'Saving…',
      disconnecting: 'Disconnecting…',
    } as const;
    let primary: string;
    let enabled = s.busy === null && s.test.busy === null;
    let primaryIcon: IconNode | null = ChevronRight;
    // In ④ "Done" is not the main thing to do (testing is), so it is a plain button until "Enable motors".
    const plain = s.step === 'test' && !this.wizard.allChecked();
    switch (s.step) {
      case 'port':
        if (s.device && s.choice === null) primary = `Continue with ${deviceName(s.device)}`;
        else {
          primary = 'Connect';
          enabled &&= s.choice !== null && !s.netNotice;
        }
        break;
      case 'identify':
        primary = this.wizard.canGoTo('map') ? 'Next: map joints' : 'Next';
        break;
      case 'map':
        primary = 'Save mapping';
        break;
      case 'test':
        // Every joint checked: finish by enabling. Before that, Done closes with the motors off.
        if (this.wizard.allChecked()) {
          primary = s.test.busy === 'finish' ? 'Enabling…' : 'Enable motors';
          primaryIcon = Power;
        } else {
          primary = s.test.enabled ? 'Done, motors off' : 'Done';
          primaryIcon = null;
        }
        enabled &&= s.device?.control !== 'other' || !this.wizard.allChecked();
        // Every joint needs its zero before the motors go on (SAFETY.md rule 8).
        if (this.wizard.allChecked() && !s.test.enabled) enabled &&= this.wizard.zeros().pending.length === 0;
    }
    const label = s.busy && s.busy !== 'ports' ? busyLabel[s.busy] : primary;
    const spinning = (s.busy !== null && s.busy !== 'ports') || s.test.busy === 'finish';
    const skip =
      s.step === 'test' &&
      s.test.rows.length > 0 &&
      !this.wizard.allChecked() &&
      !s.test.confirmSkip &&
      s.device?.control !== 'other';
    return h(
      'footer',
      { class: 'cw-footer' },
      s.step !== 'port' &&
        h(
          'button',
          {
            id: 'cw-back',
            type: 'button',
            class: 'cw-button',
            disabled: s.busy !== null || s.test.busy !== null,
            onclick: () => this.wizard.back(),
          },
          icon(ChevronLeft),
          'Back',
        ),
      h('span', { class: 'cw-spacer' }),
      skip &&
        h(
          'button',
          {
            id: 'cw-skip',
            type: 'button',
            class: 'cw-button',
            disabled: s.test.busy !== null,
            onclick: () => this.wizard.skipTests(),
          },
          'Skip tests',
        ),
      s.step === 'identify' &&
        s.device?.control !== 'other' &&
        h(
          'button',
          {
            id: 'cw-disconnect',
            type: 'button',
            class: 'cw-button',
            disabled: s.busy !== null,
            onclick: () => void this.wizard.disconnect(),
          },
          icon(Unplug),
          'Disconnect',
        ),
      h(
        'button',
        {
          id: 'cw-next',
          type: 'button',
          class: plain ? 'cw-button' : 'cw-button cw-button-primary',
          disabled: !enabled,
          'aria-busy': spinning ? 'true' : null,
          onclick: () => void this.wizard.next(),
        },
        spinning ? h('span', { class: 'cw-spinner', 'aria-hidden': 'true' }) : null,
        !spinning && primaryIcon === Power ? icon(Power) : null,
        label,
        !spinning && primaryIcon === ChevronRight ? icon(ChevronRight) : null,
      ),
    );
  }

  // ---- ① port --------------------------------------------------------------

  private portStep(s: Readonly<WizardState>): Node[] {
    const out: Node[] = [
      h(
        'p',
        { class: 'cw-lead' },
        'Pick the USB port your board is plugged into, or type its address if it is on Wi-Fi. No board yet? Try the simulated device: everything works the same.',
      ),
    ];
    if (s.devices.length > 0) {
      out.push(
        h(
          'section',
          { class: 'cw-section', 'aria-labelledby': 'cw-connected-title' },
          h('h3', { id: 'cw-connected-title' }, 'Already connected'),
          ...s.devices.map((d) =>
            h(
              'div',
              { class: 'cw-card cw-card-row' },
              icon(Cpu),
              h(
                'div',
                { class: 'cw-grow' },
                h('strong', {}, deviceName(d)),
                h('p', { class: 'cw-muted' }, deviceWhere(d)),
              ),
              controlBadge(d),
              h(
                'button',
                {
                  id: `cw-use-${d.device}`,
                  type: 'button',
                  class: 'cw-button',
                  onclick: () => this.wizard.useDevice(d.device),
                },
                'Use this device',
              ),
            ),
          ),
        ),
      );
    }

    const choice = s.choice;
    const portOption = (p: PortEntry, i: number): HTMLElement => {
      const inUse = this.wizard.portInUse(p.port);
      const usb = Boolean(p.vid_pid);
      return h(
        'label',
        {
          class: `cw-option${inUse ? ' cw-option-disabled' : ''}`,
          for: `cw-port-${i}`,
        },
        h('input', {
          id: `cw-port-${i}`,
          type: 'radio',
          name: 'cw-port',
          value: p.port,
          checked: choice?.kind === 'serial' && choice.port === p.port,
          disabled: inUse !== null,
          onchange: () => this.wizard.choose({ kind: 'serial', port: p.port }),
        }),
        icon(usb ? Usb : Cable, 20),
        h(
          'span',
          { class: 'cw-option-text' },
          h(
            'span',
            { class: 'cw-option-title' },
            h('span', { class: 'cw-mono' }, p.port),
            inUse && h('span', { class: 'cw-badge' }, 'connected'),
          ),
          p.description && p.description !== p.port && h('span', { class: 'cw-muted' }, p.description),
          (p.hint || p.vid_pid) &&
            h(
              'span',
              { class: 'cw-small' },
              p.hint ? `Looks like: ${p.hint}` : '',
              p.hint && p.vid_pid ? ' · ' : '',
              p.vid_pid ? h('span', { class: 'cw-mono' }, p.vid_pid) : '',
            ),
        ),
      );
    };
    // USB adapters first. Ports without USB ids (on Linux often dozens of built-in /dev/ttyS*)
    // are rarely a board, so they wait behind a disclosure.
    const indexed = s.ports.map((p, i) => ({ p, i }));
    const usbPorts = indexed.filter(({ p }) => p.vid_pid);
    const otherPorts = indexed.filter(({ p }) => !p.vid_pid);
    const radios: Node[] = usbPorts.map(({ p, i }) => portOption(p, i));
    const fakeChosen = choice?.kind === 'fake';
    radios.push(
      h(
        'label',
        { class: 'cw-option cw-option-sim', for: 'cw-port-fake' },
        h('input', {
          id: 'cw-port-fake',
          type: 'radio',
          name: 'cw-port',
          value: 'fake',
          checked: fakeChosen,
          onchange: () => this.wizard.choose({ kind: 'fake' }),
        }),
        icon(FlaskConical, 20),
        h(
          'span',
          { class: 'cw-option-text' },
          h('span', { class: 'cw-option-title' }, 'Simulated device'),
          h(
            'span',
            { class: 'cw-muted' },
            'A virtual board inside the backend. Practise connecting, mapping and STOP without hardware.',
          ),
        ),
        h(
          'span',
          { class: 'cw-inline-field' },
          h('span', { id: 'cw-fake-channels-label', class: 'cw-small' }, 'Channels'),
          h(
            'select',
            {
              id: 'cw-fake-channels',
              'aria-labelledby': 'cw-fake-channels-label',
              onchange: (ev: Event) => {
                this.wizard.setFakeChannels(Number((ev.target as HTMLSelectElement).value));
                this.wizard.choose({ kind: 'fake' });
              },
            },
            ...Array.from({ length: MAX_FAKE_CHANNELS }, (_, i) =>
              h('option', { value: i + 1, selected: s.fakeChannels === i + 1 }, String(i + 1)),
            ),
          ),
        ),
      ),
    );

    const listing = s.busy === 'ports' && !s.portsListed;
    if (choice?.kind === 'serial' && otherPorts.some(({ p }) => p.port === choice.port))
      this.openDetails.add('cw-other-ports');
    out.push(
      h(
        'section',
        {
          class: 'cw-section',
          'aria-labelledby': 'cw-ports-title',
          'aria-busy': s.busy === 'ports' ? 'true' : null,
        },
        h(
          'div',
          { class: 'cw-section-head' },
          h('h3', { id: 'cw-ports-title' }, 'Your board'),
          h(
            'button',
            {
              id: 'cw-refresh',
              type: 'button',
              class: 'cw-button cw-button-small',
              disabled: s.busy !== null,
              onclick: () => void this.wizard.refreshPorts(),
            },
            icon(RefreshCw, 16),
            s.busy === 'ports' ? 'Looking…' : 'Refresh',
          ),
        ),
        listing && h('p', { class: 'cw-muted', role: 'status' }, 'Looking for ports…'),
        s.portsListed &&
          usbPorts.length === 0 &&
          h(
            'p',
            { class: 'cw-empty' },
            'No USB board found. Plug in your board and press Refresh, or try the simulated device.',
          ),
        // The radios are the group, not the section (which also holds Refresh): axe aria-allowed-role.
        h('div', { class: 'cw-options', role: 'radiogroup', 'aria-labelledby': 'cw-ports-title' }, ...radios),
        otherPorts.length > 0 &&
          this.details(
            'cw-other-ports',
            [`Other serial ports (${otherPorts.length})`],
            h(
              'p',
              { class: 'cw-small cw-details-note' },
              "These aren't USB adapters. Built-in serial ports are rarely a board, but yours might use one.",
            ),
            h('div', { class: 'cw-options cw-details-body' }, ...otherPorts.map(({ p, i }) => portOption(p, i))),
          ),
        this.typedPortField(s),
      ),
      this.networkSection(s),
      this.details(
        'cw-settings',
        ['Connection settings'],
        h(
          'div',
          { class: 'cw-field' },
          h('label', { for: 'cw-baud' }, 'Speed (baud)'),
          h(
            'select',
            {
              id: 'cw-baud',
              'aria-describedby': 'cw-baud-help',
              onchange: (ev: Event) => this.wizard.setBaud(Number((ev.target as HTMLSelectElement).value)),
            },
            ...BAUD_RATES.map((b) => h('option', { value: b, selected: s.baud === b }, b.toLocaleString('en'))),
          ),
          h(
            'p',
            { id: 'cw-baud-help', class: 'cw-small' },
            '921,600 is the speed Robotic Simulator firmware uses. Change it only if your board was set up differently.',
          ),
        ),
      ),
      this.details(
        'cw-help',
        [icon(CircleHelp, 16), "Don't see your board?"],
        h('ul', { class: 'cw-tips' }, ...BOARD_HELP.map((tip) => h('li', {}, tip))),
      ),
    );
    return out;
  }

  // ---- ② identify ----------------------------------------------------------

  private identifyStep(s: Readonly<WizardState>): Node[] {
    const d = s.device;
    if (!d) return [h('p', { class: 'cw-empty' }, 'No device. Go back and connect one.')];
    const info = d.info;
    const caps = d.capabilities;
    const out: Node[] = [];
    if (d.control === 'other') {
      out.push(
        h(
          'div',
          { class: 'cw-callout cw-callout-info' },
          icon(Eye),
          h(
            'p',
            {},
            'Watching only: another window or tab controls this board. You can follow it here and press STOP at any time.',
          ),
        ),
      );
    }
    out.push(
      h(
        'section',
        { class: 'cw-card cw-device' },
        h(
          'div',
          { class: 'cw-device-head' },
          h(
            'div',
            {},
            h('h3', { class: 'cw-device-name' }, deviceName(d)),
            h('p', { class: 'cw-muted' }, deviceWhere(d)),
          ),
          linkPill(s.link),
        ),
        info &&
          h(
            'dl',
            { class: 'cw-facts' },
            ...fact('Board', info.board),
            ...fact('Firmware', info.fw, true),
            ...fact('Channels', String(info.channels)),
            ...fact('Protocol', `v${info.protocol}`),
            ...(caps ? fact('Watchdog', `${caps.watchdog_ms} ms`, true) : []),
            ...(caps ? fact('Also can', featureList(caps)) : []),
            ...fact('Serial number', info.uid, true),
          ),
      ),
    );
    if (d.faults.length > 0) {
      out.push(
        h(
          'div',
          { class: 'cw-callout cw-callout-danger' },
          icon(CircleAlert),
          h(
            'div',
            {},
            h(
              'p',
              {},
              'The board has a latched fault. It stays until you clear it: close this window, check the robot, then press Clear fault in the red banner.',
            ),
            h(
              'ul',
              { class: 'cw-small' },
              ...d.faults.map((f) =>
                h('li', {}, f.channel === undefined ? `${f.code} (whole board)` : `${f.code} on channel ${f.channel}`),
              ),
            ),
          ),
        ),
      );
    }
    if (caps && caps.channels.length > 0) {
      out.push(
        h(
          'section',
          { class: 'cw-section', 'aria-labelledby': 'cw-caps-title' },
          h('h3', { id: 'cw-caps-title' }, 'What each channel can do'),
          h(
            'div',
            { class: 'cw-table-wrap' },
            h(
              'table',
              { class: 'cw-table' },
              h(
                'thead',
                {},
                h(
                  'tr',
                  {},
                  ...['Channel', 'Motor', 'Encoder', 'Can control', 'Reports', 'For a joint'].map((t) =>
                    h('th', { scope: 'col' }, t),
                  ),
                ),
              ),
              h(
                'tbody',
                {},
                ...caps.channels.map((c) => {
                  const w = channelWords(c);
                  const problem = channelProblem(d, c.ch);
                  return h(
                    'tr',
                    { id: `cw-caps-ch-${c.ch}` },
                    h('th', { scope: 'row', class: 'cw-mono' }, String(c.ch)),
                    h('td', {}, w.motor),
                    h('td', {}, w.encoder),
                    h('td', {}, w.control),
                    h('td', {}, w.telemetry, h('span', { class: 'cw-small cw-block' }, w.rate)),
                    h('td', { class: problem ? 'cw-warn-text' : '' }, problem ?? 'Yes'),
                  );
                }),
              ),
            ),
          ),
        ),
      );
    }
    if (s.joints.length === 0)
      out.push(h('p', { class: 'cw-muted' }, 'Load a robot to map its joints to these channels.'));
    return out;
  }

  // ---- ③ map ---------------------------------------------------------------

  private mapStep(s: Readonly<WizardState>): Node[] {
    const channels = this.wizard.channels();
    const fromFile = s.rows.some((r) => r.fromRobotFile);
    const fromBackend = s.mapped.length > 0;
    const note = fromBackend
      ? 'This is the mapping you saved before.'
      : fromFile
        ? "Prefilled from the robot file's hardware settings."
        : 'Suggested: the joints in order on channels 0, 1, 2… Check that it matches your wiring.';
    const out: Node[] = [
      h(
        'p',
        { class: 'cw-lead' },
        'Tell the simulator which motor channel drives each joint. Nothing moves: this only records the wiring.',
      ),
      h('p', { class: 'cw-muted' }, note),
    ];
    const rowsWithErrors = s.rows.filter((r) => r.error);
    if (rowsWithErrors.length > 0 && !s.error) {
      out.push(
        h(
          'div',
          { class: 'cw-callout cw-callout-danger', role: 'alert' },
          icon(CircleAlert),
          h(
            'p',
            {},
            `Fix ${rowsWithErrors.length === 1 ? 'the joint' : `${rowsWithErrors.length} joints`} marked below, then save again.`,
          ),
        ),
      );
    }
    out.push(
      h(
        'div',
        { class: 'cw-table-wrap' },
        h(
          'table',
          { class: 'cw-table cw-map' },
          h(
            'thead',
            {},
            h(
              'tr',
              {},
              h('th', { scope: 'col' }, 'Joint'),
              h('th', { scope: 'col' }, 'Channel'),
              h('th', { scope: 'col' }, 'Gear ratio'),
              h('th', { scope: 'col' }, 'Direction'),
              h('th', { scope: 'col' }, 'Zero offset'),
            ),
          ),
          h('tbody', {}, ...s.rows.flatMap((row) => this.mapRow(row, channels, s.busy !== null))),
        ),
      ),
    );
    return out;
  }

  private mapRow(row: MapRow, channels: number[], busy: boolean): Node[] {
    const id = row.joint.replace(/[^A-Za-z0-9_-]/g, '_');
    const errId = `cw-err-${id}`;
    const unmapped = row.channel === null;
    const unit = UNIT[row.unit];
    const described = row.error ? errId : null;
    const tr = h(
      'tr',
      { class: row.error ? 'cw-row-error' : '' },
      h(
        'th',
        { scope: 'row' },
        h('span', { class: 'cw-joint' }, row.label),
        row.label !== row.joint && h('span', { class: 'cw-mono cw-small' }, row.joint),
        row.fromRobotFile && h('span', { class: 'cw-badge' }, 'robot file'),
        row.otherDevice &&
          row.channel === null &&
          h('span', { class: 'cw-badge' }, `on ${this.otherDeviceName(row.otherDevice)}`),
      ),
      h(
        'td',
        {},
        h(
          'select',
          {
            id: `cw-ch-${id}`,
            'aria-label': `Channel for ${row.label}`,
            'aria-invalid': row.error ? 'true' : null,
            'aria-describedby': described,
            disabled: busy,
            onchange: (ev: Event) => {
              const v = (ev.target as HTMLSelectElement).value;
              this.wizard.setRow(row.joint, {
                channel: v === '' ? null : Number(v),
              });
            },
          },
          h('option', { value: '', selected: unmapped }, 'Not connected'),
          ...channels.map((c) =>
            h(
              'option',
              { value: c, selected: row.channel === c },
              channelNote(this.wizard.state.device, c)
                ? `Channel ${c} (${channelNote(this.wizard.state.device, c)!})`
                : `Channel ${c}`,
            ),
          ),
        ),
      ),
      h(
        'td',
        {},
        h('input', {
          id: `cw-gear-${id}`,
          type: 'number',
          inputmode: 'decimal',
          step: 0.01,
          value: row.gear_ratio,
          'aria-label': `Gear ratio for ${row.label}`,
          'aria-describedby': described,
          disabled: busy || unmapped,
          onchange: (ev: Event) =>
            this.wizard.setRow(row.joint, {
              gear_ratio: (ev.target as HTMLInputElement).valueAsNumber,
            }),
        }),
      ),
      h(
        'td',
        {},
        h(
          'select',
          {
            id: `cw-dir-${id}`,
            'aria-label': `Direction for ${row.label}`,
            disabled: busy || unmapped,
            onchange: (ev: Event) =>
              this.wizard.setRow(row.joint, {
                direction: (ev.target as HTMLSelectElement).value === '-1' ? -1 : 1,
              }),
          },
          h('option', { value: 1, selected: row.direction === 1 }, 'Normal'),
          h('option', { value: -1, selected: row.direction === -1 }, 'Reversed'),
        ),
      ),
      h(
        'td',
        {},
        h(
          'span',
          { class: 'cw-unit-input' },
          h('input', {
            id: `cw-zero-${id}`,
            type: 'number',
            inputmode: 'decimal',
            step: unit.step,
            value: +(row.zero_offset / unit.scale).toFixed(6),
            'aria-label': `Zero offset for ${row.label}, in ${unit.symbol}`,
            'aria-describedby': described,
            disabled: busy || unmapped,
            onchange: (ev: Event) =>
              this.wizard.setRow(row.joint, {
                zero_offset: (ev.target as HTMLInputElement).valueAsNumber * unit.scale,
              }),
          }),
          h('span', { class: 'cw-muted', 'aria-hidden': 'true' }, unit.symbol),
        ),
      ),
    );
    if (!row.error) return [tr];
    return [
      tr,
      h(
        'tr',
        { class: 'cw-row-error-text' },
        h('td', { colspan: 5 }, h('p', { id: errId }, icon(CircleAlert, 16), row.error)),
      ),
    ];
  }

  private typedPath = '';
  /** The network fields as typed; the wizard checks them on "Use this address" or Enter. */
  private netHostText = '';
  private netPortText = '';

  /** Connect must never go to an address other than the one in the fields: an edit drops the old choice. */
  private dropStaleNetChoice(): void {
    const c = this.wizard.state.choice;
    if (c?.kind !== 'tcp') return;
    const { address } = parseNetAddress(this.netHostText, this.netPortText);
    if (!address || address.host !== c.host || address.port !== c.port) this.wizard.choose(null);
  }

  /** What last opened "Network (Wi-Fi)" by itself; a user who closes it keeps it closed until that changes. */
  private netOpenedFor = '';

  /**
   * A board on Wi-Fi (ADR-0010): its address and port, the recent addresses, and
   * before the first network connect in this browser, the notice that anyone on
   * the network could connect.
   */
  private networkSection(s: Readonly<WizardState>): HTMLElement {
    const chosen = s.choice?.kind === 'tcp' ? s.choice : null;
    const reason = JSON.stringify([chosen, s.netNotice, s.netError, s.recent.length > 0]);
    if ((chosen || s.netNotice || s.netError || s.recent.length > 0) && reason !== this.netOpenedFor)
      this.openDetails.add('cw-network');
    this.netOpenedFor = reason;
    const use = (): void => {
      const host = document.getElementById('cw-net-host');
      const port = document.getElementById('cw-net-port');
      if (host instanceof HTMLInputElement) this.netHostText = host.value;
      if (port instanceof HTMLInputElement) this.netPortText = port.value;
      this.wizard.setNetAddress(this.netHostText, this.netPortText);
    };
    const onEnter = (ev: Event): void => {
      if ((ev as KeyboardEvent).key === 'Enter') {
        ev.preventDefault();
        use();
      }
    };
    const help = s.netError
      ? h(
          'p',
          {
            id: 'cw-net-help',
            class: 'cw-small cw-field-error',
            role: 'alert',
          },
          s.netError,
        )
      : h(
          'p',
          { id: 'cw-net-help', class: 'cw-small' },
          chosen
            ? h('span', {}, 'Chosen: ', h('span', { class: 'cw-mono' }, formatAddress(chosen)), '. Press Connect.')
            : `A name like robot.local or an IP address like 192.168.1.40. The port is ${DEFAULT_TCP_PORT} unless your board says otherwise.`,
        );
    return this.details(
      'cw-network',
      [icon(Wifi, 16), 'Network (Wi-Fi)'],
      h(
        'div',
        { class: 'cw-details-body' },
        h(
          'div',
          { class: 'cw-net-row' },
          h(
            'div',
            { class: 'cw-field cw-grow' },
            h('label', { for: 'cw-net-host' }, 'Address'),
            h('input', {
              id: 'cw-net-host',
              type: 'text',
              class: 'cw-mono',
              spellcheck: 'false',
              autocomplete: 'off',
              inputmode: 'url',
              placeholder: 'robot.local or 192.168.1.40',
              value: this.netHostText,
              'aria-describedby': 'cw-net-help',
              'aria-invalid': s.netError ? 'true' : null,
              oninput: (ev: Event) => {
                this.netHostText = (ev.target as HTMLInputElement).value;
                this.dropStaleNetChoice();
              },
              onkeydown: onEnter,
            }),
          ),
          h(
            'div',
            { class: 'cw-field cw-net-port' },
            h('label', { for: 'cw-net-port' }, 'Port'),
            h('input', {
              id: 'cw-net-port',
              type: 'text',
              class: 'cw-mono',
              inputmode: 'numeric',
              autocomplete: 'off',
              placeholder: String(DEFAULT_TCP_PORT),
              value: this.netPortText,
              oninput: (ev: Event) => {
                this.netPortText = (ev.target as HTMLInputElement).value;
                this.dropStaleNetChoice();
              },
              onkeydown: onEnter,
            }),
          ),
          h(
            'button',
            {
              id: 'cw-net-use',
              type: 'button',
              class: 'cw-button cw-button-small',
              onclick: use,
            },
            'Use this address',
          ),
        ),
        help,
        s.recent.length > 0 &&
          h(
            'div',
            { class: 'cw-recent' },
            h('span', { id: 'cw-recent-label', class: 'cw-small' }, 'Recent:'),
            h(
              'ul',
              { class: 'cw-recent-list', 'aria-labelledby': 'cw-recent-label' },
              ...s.recent.map((a, i) =>
                h(
                  'li',
                  {},
                  h(
                    'button',
                    {
                      id: `cw-recent-${i}`,
                      type: 'button',
                      class: 'cw-button cw-button-small cw-mono',
                      onclick: () => {
                        this.netHostText = a.host;
                        this.netPortText = String(a.port);
                        this.wizard.useRecent(a);
                      },
                    },
                    formatAddress(a),
                  ),
                ),
              ),
            ),
          ),
        s.netNotice &&
          h(
            'div',
            {
              id: 'cw-net-notice',
              class: 'cw-callout cw-callout-warn',
              role: 'alertdialog',
              'aria-labelledby': 'cw-net-notice-title',
              'aria-describedby': 'cw-net-notice-text',
            },
            icon(TriangleAlert),
            h(
              'div',
              {},
              h('p', { id: 'cw-net-notice-title' }, h('strong', {}, 'Before you connect over the network')),
              h('p', { id: 'cw-net-notice-text' }, NETWORK_NOTICE),
              h(
                'div',
                { class: 'cw-actions' },
                h(
                  'button',
                  {
                    id: 'cw-net-accept',
                    type: 'button',
                    class: 'cw-button cw-button-primary',
                    onclick: () => void this.wizard.acceptNetworkNotice(),
                  },
                  'I understand, connect',
                ),
                h(
                  'button',
                  {
                    id: 'cw-net-cancel',
                    type: 'button',
                    class: 'cw-button',
                    onclick: () => this.wizard.dismissNetworkNotice(),
                  },
                  'Cancel',
                ),
              ),
            ),
          ),
      ),
    );
  }

  /** A port the list doesn't show: a pseudo-terminal, a /dev/serial/by-id/… link, COM10… */
  private typedPortField(s: Readonly<WizardState>): HTMLElement {
    const chosen = s.choice?.kind === 'serial' && s.choice.typed ? s.choice.port : null;
    if (chosen) this.openDetails.add('cw-typed-port');
    const use = (): void => {
      const input = document.getElementById('cw-port-path');
      if (input instanceof HTMLInputElement) this.typedPath = input.value;
      this.wizard.choose({ kind: 'serial', port: this.typedPath, typed: true });
    };
    return this.details(
      'cw-typed-port',
      ['Enter a port path'],
      h(
        'div',
        { class: 'cw-field' },
        h('label', { for: 'cw-port-path' }, 'Port path'),
        h(
          'span',
          { class: 'cw-path-row' },
          h('input', {
            id: 'cw-port-path',
            type: 'text',
            class: 'cw-mono',
            spellcheck: 'false',
            autocomplete: 'off',
            placeholder: '/dev/ttyUSB0 or COM3',
            value: this.typedPath,
            'aria-describedby': 'cw-port-path-help',
            oninput: (ev: Event) => {
              this.typedPath = (ev.target as HTMLInputElement).value;
              // Connect must never go to a path other than the one in the field.
              const c = this.wizard.state.choice;
              if (c?.kind === 'serial' && c.typed && c.port !== this.typedPath.trim()) this.wizard.choose(null);
            },
            onkeydown: (ev: Event) => {
              if ((ev as KeyboardEvent).key === 'Enter') {
                ev.preventDefault();
                use();
              }
            },
          }),
          h(
            'button',
            { id: 'cw-port-path-use', type: 'button', class: 'cw-button cw-button-small', onclick: use },
            'Use this path',
          ),
        ),
        h(
          'p',
          { id: 'cw-port-path-help', class: 'cw-small' },
          chosen
            ? h('span', {}, 'Chosen: ', h('span', { class: 'cw-mono' }, chosen), '. Press Connect.')
            : "For a port that isn't listed, like a /dev/serial/by-id/… link or a simulator's pseudo-terminal.",
        ),
      ),
    );
  }

  private otherDeviceName(id: string): string {
    const d = this.wizard.state.devices.find((x) => x.device === id);
    return d ? deviceName(d) : id;
  }

  // ---- ④ test --------------------------------------------------------------

  private testStep(s: Readonly<WizardState>): Node[] {
    const t = s.test;
    const d = s.device;
    const watching = d?.control === 'other';
    const zeros = this.wizard.zeros();
    const out: Node[] = [
      h(
        'p',
        { class: 'cw-lead' },
        zeros.total > 0
          ? 'First give each joint its zero: with the motors off, move it by hand to its zero position and press ' +
              "Set zero here. Then turn the motors on and check each motor turns the right way. Keep hands clear: each test moves a joint by 5° at slow speed."
          : "Let's check each motor turns the right way. Keep hands clear. Each test moves a joint by 5° at slow speed.",
      ),
      h(
        'div',
        { class: 'cw-callout cw-callout-warn' },
        icon(ShieldAlert),
        h(
          'p',
          {},
          'Keep a physical emergency stop (E-stop) within reach: it is recommended. ',
          h('strong', {}, 'STOP'),
          ' at the top of this window, or the ',
          h('kbd', {}, 'Space'),
          ' key, always stops every motor.',
        ),
      ),
    ];
    if (watching) {
      out.push(
        h(
          'div',
          { class: 'cw-callout cw-callout-info' },
          icon(Eye),
          h('p', {}, 'Watching only: another window or tab controls this board, so testing happens there.'),
        ),
      );
    }
    if (t.rows.length === 0) {
      out.push(
        h(
          'p',
          { class: 'cw-empty' },
          s.joints.length === 0
            ? 'Load a robot, map its joints to channels, then test them here.'
            : 'No joints are mapped yet. Go back to map them to channels, then test them here.',
        ),
      );
      return out;
    }
    out.push(this.motorsCard(s, watching));
    if (t.notice) {
      out.push(h('div', { class: 'cw-callout cw-callout-info', role: 'status' }, icon(PowerOff), h('p', {}, t.notice)));
    }
    if (t.error) out.push(errorCallout(t.error));
    out.push(
      h(
        'section',
        { class: 'cw-section', 'aria-labelledby': 'cw-joints-title' },
        h('h3', { id: 'cw-joints-title' }, 'Test each joint'),
        ...t.rows.map((row) => this.jogRow(s, row, watching)),
      ),
    );
    const left = t.rows.filter((r) => !r.checked).length;
    if (t.confirmSkip) {
      out.push(
        h(
          'div',
          { class: 'cw-callout cw-callout-warn', role: 'alert' },
          icon(TriangleAlert),
          h(
            'div',
            { class: 'cw-grow' },
            h('p', {}, h('strong', {}, 'Enable without testing?')),
            h(
              'p',
              {},
              `${left === 1 ? 'One joint is' : `${left} joints are`} not checked. A motor that turns the wrong way ` +
                'moves the robot away from where the screen shows it, and it can hit something.',
            ),
            h(
              'div',
              { class: 'cw-actions' },
              h(
                'button',
                {
                  id: 'cw-skip-cancel',
                  type: 'button',
                  class: 'cw-button',
                  disabled: t.busy !== null,
                  onclick: () => this.wizard.cancelSkip(),
                },
                'Keep testing',
              ),
              h(
                'button',
                {
                  id: 'cw-skip-confirm',
                  type: 'button',
                  class: 'cw-button cw-button-danger',
                  disabled: t.busy !== null || watching || (!t.enabled && zeros.pending.length > 0),
                  'aria-describedby': !t.enabled && zeros.pending.length > 0 ? 'cw-motors-reason' : null,
                  onclick: () => void this.wizard.finish(),
                },
                icon(Power),
                'Enable without testing',
              ),
            ),
          ),
        ),
      );
    } else if (left > 0) {
      out.push(
        h(
          'p',
          { class: 'cw-small' },
          `Enable motors unlocks when every joint is checked (${t.rows.length - left} of ${t.rows.length} so far).`,
        ),
      );
    }
    return out;
  }

  private motorsCard(s: Readonly<WizardState>, watching: boolean): HTMLElement {
    const t = s.test;
    const on = t.enabled;
    const busy = t.busy !== null || s.busy !== null;
    // The motors wait until every joint has its zero (SAFETY.md rule 8).
    const waiting = on ? null : zeroWords(this.wizard.zeros());
    const label =
      t.busy === 'motors-on'
        ? 'Turning on…'
        : t.busy === 'motors-off'
          ? 'Turning off…'
          : on
            ? 'Turn motors off'
            : 'Turn on motors for testing';
    return h(
      'section',
      { class: `cw-card cw-motors${on ? ' cw-motors-on' : ''}`, 'aria-labelledby': 'cw-motors-title' },
      h('span', { class: 'cw-motors-icon' }, icon(on ? Power : PowerOff, 20)),
      h(
        'div',
        { class: 'cw-grow' },
        h('h3', { id: 'cw-motors-title', class: 'cw-motors-title' }, on ? 'Motors on' : 'Motors off'),
        h(
          'p',
          { class: 'cw-small' },
          on
            ? 'Slow speed (25 %). Jog a joint below, and watch the real robot.'
            : t.mode === 'hardware'
              ? 'Nothing moves until you turn them on.'
              : 'Nothing moves until you turn them on. This also switches the app to Hardware mode.',
        ),
        waiting &&
          h(
            'p',
            { id: 'cw-motors-reason', class: 'cw-small cw-motors-reason' },
            h('strong', {}, waiting),
            ` ${ZERO_FIRST_HINT}`,
          ),
      ),
      h(
        'button',
        {
          id: 'cw-motors',
          type: 'button',
          class: on ? 'cw-button' : 'cw-button cw-button-primary',
          disabled: busy || watching || waiting !== null,
          'aria-describedby': waiting ? 'cw-motors-reason' : null,
          'aria-busy': t.busy === 'motors-on' || t.busy === 'motors-off' ? 'true' : null,
          onclick: () => void (on ? this.wizard.motorsOff() : this.wizard.motorsOn()),
        },
        t.busy === 'motors-on' || t.busy === 'motors-off'
          ? h('span', { class: 'cw-spinner', 'aria-hidden': 'true' })
          : icon(on ? PowerOff : Power),
        label,
      ),
    );
  }

  private jogRow(s: Readonly<WizardState>, row: TestRow, watching: boolean): HTMLElement {
    const t = s.test;
    const id = domId(row.joint);
    const busy = t.busy !== null || s.busy !== null || watching;
    const step = row.prismatic ? '5 mm' : '5°';
    const live = readoutText(row, t.measured?.[this.jointIndexIn(s, row.joint)]);
    const jog = row.jog;
    const moving = jog !== null && !jog.settled;
    const jogButton = (sign: 1 | -1): HTMLElement =>
      h(
        'button',
        {
          id: `cw-jog-${sign > 0 ? 'plus' : 'minus'}-${id}`,
          type: 'button',
          class: 'cw-button cw-jog-button',
          disabled: busy || !t.enabled,
          title: t.enabled ? null : 'Turn the motors on first',
          'aria-label': `Jog ${row.label} by ${sign > 0 ? '+' : '−'}${step}`,
          onclick: () => void this.wizard.jog(row.joint, sign),
        },
        icon(sign > 0 ? Plus : Minus, 16),
        step,
      );
    const value = (text: string, ddId: string): HTMLElement => h('dd', { id: ddId, class: 'cw-mono' }, text);
    const readout = h(
      'dl',
      { class: 'cw-readout' },
      h('div', {}, h('dt', {}, 'Now'), value(live.now, `cw-jog-now-${id}`)),
      h('div', {}, h('dt', {}, 'Before'), value(jog ? formatValue(jog.before, row.unit) : '—', `cw-jog-before-${id}`)),
      h('div', {}, h('dt', {}, 'Change'), value(live.change, `cw-jog-change-${id}`)),
    );
    return h(
      'article',
      {
        id: `cw-row-${id}`,
        class: `cw-card cw-jog${row.checked ? ' cw-jog-checked' : ''}${row.error ? ' cw-jog-error' : ''}`,
        'aria-labelledby': `cw-row-title-${id}`,
      },
      h(
        'div',
        { class: 'cw-jog-head' },
        h(
          'h4',
          { id: `cw-row-title-${id}`, class: 'cw-jog-title' },
          row.label,
          row.label !== row.joint && h('span', { class: 'cw-mono cw-small' }, row.joint),
        ),
        row.direction === -1 && h('span', { class: 'cw-badge' }, 'reversed'),
        h('span', { class: 'cw-spacer' }),
        this.wizard.canSetZero(row.joint) &&
          (this.wizard.isZeroed(row.joint)
            ? h('span', { class: 'cw-badge cw-badge-you', id: `cw-zeroed-${id}` }, icon(Crosshair, 14), 'Zero set')
            : h('span', { class: 'cw-badge', id: `cw-zeroed-${id}` }, 'Zero not set')),
        row.checked
          ? h('span', { class: 'cw-badge cw-badge-you', id: `cw-checked-${id}` }, icon(CircleCheck, 14), 'Checked')
          : h('span', { class: 'cw-badge' }, 'Not checked yet'),
      ),
      h(
        'div',
        { class: 'cw-jog-main' },
        h(
          'div',
          { class: 'cw-jog-buttons', role: 'group', 'aria-label': `Jog ${row.label}` },
          jogButton(-1),
          jogButton(1),
        ),
        readout,
        moving &&
          h(
            'span',
            { class: 'cw-small cw-moving' },
            h('span', { class: 'cw-spinner', 'aria-hidden': 'true' }),
            'Moving…',
          ),
      ),
      jog?.settled &&
        !row.checked &&
        h(
          'div',
          { class: 'cw-question', role: 'group', 'aria-labelledby': `cw-q-${id}` },
          h(
            'div',
            { class: 'cw-grow' },
            h('p', { id: `cw-q-${id}` }, h('strong', {}, 'Did it move the right way?')),
            h(
              'p',
              { class: 'cw-small' },
              `A + jog should turn it the same way the robot on screen turns when the ${row.label} value goes up.`,
            ),
          ),
          h(
            'button',
            {
              id: `cw-yes-${id}`,
              type: 'button',
              class: 'cw-button',
              disabled: busy,
              onclick: () => this.wizard.confirm(row.joint),
            },
            icon(Check),
            'Yes',
          ),
          h(
            'button',
            {
              id: `cw-no-${id}`,
              type: 'button',
              class: 'cw-button',
              disabled: busy,
              onclick: () => void this.wizard.flip(row.joint),
            },
            icon(ArrowLeftRight),
            t.busy === 'flip' ? 'Flipping…' : 'No, flip it',
          ),
        ),
      row.note && h('p', { class: 'cw-small cw-jog-note' }, icon(CircleCheck, 14), row.note),
      row.error &&
        errorCallout(
          row.error,
          row.zeroNeedsOff &&
            h(
              'button',
              {
                id: `cw-zero-off-${id}`,
                type: 'button',
                class: 'cw-button cw-button-small',
                disabled: busy,
                onclick: () => void this.wizard.motorsOff(),
              },
              icon(PowerOff, 16),
              'Turn motors off',
            ),
        ),
      // A board without `set_zero` gets no button, and the reason instead (CAPABILITIES `features`).
      !this.wizard.canSetZero(row.joint)
        ? h(
            'div',
            { class: 'cw-jog-zero' },
            h('p', { id: `cw-zero-none-${id}`, class: 'cw-small cw-muted' }, NO_SET_ZERO),
          )
        : h(
            'div',
            { class: 'cw-jog-zero' },
            h(
              'button',
              {
                id: `cw-zero-${id}`,
                type: 'button',
                class: 'cw-button cw-button-small',
                disabled: busy,
                'aria-describedby': `cw-zero-help-${id}`,
                onclick: () => void this.wizard.setZero(row.joint),
              },
              icon(Crosshair, 16),
              t.busy === 'zero' ? 'Setting zero…' : 'Set zero here',
            ),
            h(
              'span',
              { id: `cw-zero-help-${id}`, class: 'cw-small' },
              `Move the joint by hand to where it should read ${formatValue(0, row.unit)}, then press this. Only with the motors off.`,
            ),
          ),
    );
  }
}

/** The device's optional features, for the facts list: `set zero here and PID tuning`, `nothing extra`. */
function featureList(caps: NonNullable<HwDevice['capabilities']>): string {
  const words = featureWords(caps);
  return words.length ? listWords(words) : 'nothing extra';
}

/** An id-safe form of a joint name. */
function domId(name: string): string {
  return name.replace(/[^A-Za-z0-9_-]/g, '_');
}

function errorCallout(e: WizardError, action?: Child): HTMLElement {
  return h(
    'div',
    { class: 'cw-callout cw-callout-danger', role: 'alert' },
    icon(CircleAlert),
    h(
      'div',
      { class: 'cw-grow' },
      h('p', {}, e.message),
      e.hint && h('p', { class: 'cw-muted' }, e.hint),
      e.details &&
        e.details.length > 0 &&
        h('ul', { class: 'cw-small cw-details-list' }, ...e.details.map((x) => h('li', {}, x))),
      h('p', { class: 'cw-code' }, e.code),
      action && h('div', { class: 'cw-actions' }, action),
    ),
  );
}

function fact(term: string, value: string, mono = false): Node[] {
  return [h('dt', {}, term), h('dd', { class: mono ? 'cw-mono' : '' }, value)];
}

function controlBadge(d: HwDevice): HTMLElement {
  const text = { you: 'yours', other: 'another tab', none: 'free' }[d.control];
  return h('span', { class: `cw-badge cw-badge-${d.control}` }, d.control === 'other' ? icon(Eye, 14) : null, text);
}

/** The round trip after the link pill's words (" · 1.2 ms"). It changes every second, so it is updated in place. */
function rttText(link: HwStatus | null): string {
  return link?.rtt_ms !== undefined ? ` · ${link.rtt_ms.toFixed(1)} ms` : '';
}

/**
 * "Link OK · 1.2 ms". Only the words are a status for screen readers: the round
 * trip is updated in place every second and would be read out each time.
 */
function linkPill(link: HwStatus | null): HTMLElement {
  if (!link)
    return h('span', { class: 'cw-pill' }, h('span', { class: 'cw-spinner', 'aria-hidden': 'true' }), 'Checking link…');
  const glyph = link.link === 'ok' ? CircleCheck : CircleAlert;
  const words = { ok: 'Link OK', degraded: 'Link unsteady', lost: 'Link lost' }[link.link];
  return h(
    'span',
    { class: `cw-pill cw-pill-${link.link}` },
    icon(glyph, 16),
    h('span', {}, h('span', { role: 'status' }, words), h('span', { id: 'cw-link-rtt' }, rttText(link))),
  );
}

/** Change an element's text only when it differs, so an unchanged value is not touched (or re-read). */
function setText(el: Element | null, text: string): void {
  if (el && el.textContent !== text) el.textContent = text;
}
