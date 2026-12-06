/**
 * The Connect wizard (UI_DESIGN.md §5): ① choose a port → ② identify the
 * board → ③ map joints to channels → ④ test and enable (Phase 3).
 *
 * Two parts:
 * - `ConnectWizard`: the state machine. It talks to the backend only through
 *   the WebSocket client (`hw.ports.list`, `hw.connect`, `hw.map`,
 *   `hw.disconnect`, `hw.stop`) and is unit-tested with a fake client.
 * - `ConnectWizardView`: a modal dialog that renders that state. A modal
 *   makes the rest of the page inert, so the dialog has its **own STOP
 *   button** whenever a device is connected (SAFETY.md rule 10).
 *
 * The wizard knows capabilities, never board types (CLAUDE.md): a port's
 * `hint` is shown as a guess, and nothing depends on it.
 */
import {
  Cable,
  ChevronLeft,
  ChevronRight,
  CircleAlert,
  CircleCheck,
  CircleHelp,
  Cpu,
  createElement,
  Eye,
  FlaskConical,
  Lock,
  OctagonX,
  RefreshCw,
  Unplug,
  Usb,
  X,
  type IconNode,
} from 'lucide';
import type { DisplayUnit, HwDevice, HwStatus, JointJson, JointMapping, PortEntry } from '../api/messages';
import { WsRequestError, type WsClient } from '../api/ws';
import { displayUnit } from '../robots/description';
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

/** `typed`: a path the user entered (e.g. a pseudo-terminal), kept even when the port list doesn't show it. */
export type PortChoice = { kind: 'serial'; port: string; typed?: boolean } | { kind: 'fake' };

export interface WizardError {
  code: string;
  message: string;
  hint?: string;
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
}

type Listener = (state: Readonly<WizardState>) => void;

export class ConnectWizard {
  private s: WizardState;
  private readonly listeners = new Set<Listener>();
  private readonly unsubscribe: (() => void)[];

  constructor(private readonly client: WizardClient) {
    this.s = {
      open: false,
      step: 'port',
      ports: [],
      portsListed: false,
      choice: null,
      baud: DEFAULT_BAUD,
      fakeChannels: 2,
      busy: null,
      error: null,
      notice: null,
      device: null,
      devices: [],
      link: null,
      joints: [],
      rows: [],
      mapped: [],
    };
    this.unsubscribe = [
      client.on('hw.device', (msg) => this.onDevice(msg)),
      client.on('hw.status', (msg) => {
        if (msg.device === this.s.device?.device) this.patch({ link: msg });
      }),
      client.on('hw.mapping', (msg) => {
        this.patch({ mapped: msg.joints });
        // Follow changes made elsewhere, but never overwrite rows the user is editing or saving.
        if (this.s.step !== 'map' && this.s.busy !== 'mapping') this.patch({ rows: this.buildRows() });
      }),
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
    this.listeners.clear();
  }

  /**
   * Forget every device and mapping. Call it when the WebSocket (re)opens: the new server
   * session sends the devices and mapping it knows again, and whatever the old session had
   * may be gone (the backend stops and closes a device when its last session leaves).
   */
  reset(): void {
    const hadDevice = this.s.device !== null;
    this.patch({
      device: null,
      devices: [],
      link: null,
      mapped: [],
      rows: [],
      busy: null,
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
    this.patch({ joints: [...joints] });
    this.patch({ rows: this.buildRows() });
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
    if (!this.canGoTo(step) || this.s.busy) return;
    if (step === 'map' && this.s.rows.length === 0) this.patch({ rows: this.buildRows() });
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
        this.close();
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
    this.patch({ choice, error: null });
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
    this.patch({ busy: 'connecting', error: null, notice: null });
    try {
      const device =
        choice.kind === 'fake'
          ? await this.client.request({
              type: 'hw.connect',
              transport: 'fake',
              channels: this.s.fakeChannels,
            })
          : await this.client.request({
              type: 'hw.connect',
              transport: 'serial',
              port: choice.port,
              baud: this.s.baud,
            });
      this.remember(device);
      this.patch({ device, link: null, choice: null, step: 'identify' });
      this.patch({ rows: this.buildRows() });
      return true;
    } catch (err) {
      this.patch({ error: toWizardError(err) });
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
      this.patch({
        device: null,
        link: null,
        rows: [],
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
    this.patch({
      devices: msg.status === 'connected' ? [...others, msg] : others,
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
    };
  }
  return {
    code: 'ERROR',
    message: err instanceof Error ? err.message : String(err),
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

  render(): void {
    const s = this.wizard.state;
    const active = document.activeElement;
    const inside = active instanceof HTMLElement && this.dialog.contains(active) && active !== this.dialog;
    const focusId = inside ? active.id : this.lastFocus;

    this.dialog.replaceChildren(this.header(s), this.stepper(s), this.alerts(s), this.body(s), this.footer(s));
    this.dialog.setAttribute('aria-busy', String(s.busy !== null));

    if (s.open && !this.dialog.open) this.dialog.showModal();
    if (!s.open && this.dialog.open) this.dialog.close();
    if (!this.dialog.open) return;
    const target = focusId ? document.getElementById(focusId) : null;
    if (target && this.dialog.contains(target) && !target.matches(':disabled')) target.focus();
    else if (!this.dialog.contains(document.activeElement) || document.activeElement === this.dialog) {
      // The focused control is gone (e.g. a new step): start at the primary action.
      const next = document.getElementById('cw-next');
      if (next && !next.matches(':disabled')) next.focus();
    }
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
    let enabled = s.busy === null;
    switch (s.step) {
      case 'port':
        if (s.device && s.choice === null) primary = `Continue with ${deviceName(s.device)}`;
        else {
          primary = 'Connect';
          enabled &&= s.choice !== null;
        }
        break;
      case 'identify':
        primary = this.wizard.canGoTo('map') ? 'Next: map joints' : 'Next';
        break;
      case 'map':
        primary = 'Save mapping';
        break;
      case 'test':
        primary = 'Done';
    }
    const label = s.busy && s.busy !== 'ports' ? busyLabel[s.busy] : primary;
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
            disabled: s.busy !== null,
            onclick: () => this.wizard.back(),
          },
          icon(ChevronLeft),
          'Back',
        ),
      h('span', { class: 'cw-spacer' }),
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
          class: 'cw-button cw-button-primary',
          disabled: !enabled,
          'aria-busy': s.busy !== null && s.busy !== 'ports' ? 'true' : null,
          onclick: () => void this.wizard.next(),
        },
        s.busy && s.busy !== 'ports' ? h('span', { class: 'cw-spinner', 'aria-hidden': 'true' }) : null,
        label,
        s.step !== 'test' && !s.busy ? icon(ChevronRight) : null,
      ),
    );
  }

  // ---- ① port --------------------------------------------------------------

  private portStep(s: Readonly<WizardState>): Node[] {
    const out: Node[] = [
      h(
        'p',
        { class: 'cw-lead' },
        'Pick the USB port your board is plugged into. No board yet? Try the simulated device: everything works the same.',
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
                  ...['Channel', 'Motor', 'Encoder', 'Control', 'Telemetry'].map((t) => h('th', { scope: 'col' }, t)),
                ),
              ),
              h(
                'tbody',
                {},
                ...caps.channels.map((c) =>
                  h(
                    'tr',
                    {},
                    h('th', { scope: 'row', class: 'cw-mono' }, String(c.ch)),
                    h('td', {}, c.motor.join(', ') || '—'),
                    h('td', {}, c.encoder.join(', ') || '—'),
                    h('td', {}, c.control.join(', ') || '—'),
                    h('td', {}, c.telemetry.join(', ') || '—'),
                  ),
                ),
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
          ...channels.map((c) => h('option', { value: c, selected: row.channel === c }, `Channel ${c}`)),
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
            oninput: (ev: Event) => (this.typedPath = (ev.target as HTMLInputElement).value),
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
    const d = s.device;
    const mapped = s.mapped.filter((m) => m.device === d?.device).length;
    return [
      h(
        'div',
        { class: 'cw-phase' },
        h('span', { class: 'cw-badge cw-badge-phase' }, icon(Lock, 14), 'Arrives in Phase 3'),
        h(
          'p',
          { class: 'cw-lead' },
          "Next you'll nudge each channel a little to check it turns the right way, then press Enable motors. " +
            'Moving real motors arrives in Phase 3.',
        ),
        h(
          'p',
          { class: 'cw-muted' },
          'Everything else works now: watch the link and telemetry, see faults, and press STOP.',
        ),
      ),
      h(
        'ul',
        { class: 'cw-checklist' },
        d && h('li', {}, icon(CircleCheck), `Connected to ${deviceName(d)} (${deviceWhere(d)})`),
        h(
          'li',
          { class: mapped ? '' : 'cw-muted' },
          icon(mapped ? CircleCheck : CircleHelp),
          mapped ? `${mapped} of ${s.joints.length} joints mapped` : 'No joints mapped yet',
        ),
      ),
      h(
        'div',
        { class: 'cw-phase-actions' },
        h(
          'button',
          {
            id: 'cw-test',
            type: 'button',
            class: 'cw-button',
            disabled: true,
            title: 'Arrives in Phase 3',
          },
          'Test each channel',
        ),
        h(
          'button',
          {
            id: 'cw-enable',
            type: 'button',
            class: 'cw-button',
            disabled: true,
            title: 'Arrives in Phase 3',
          },
          'Enable motors',
        ),
      ),
    ];
  }
}

function fact(term: string, value: string, mono = false): Node[] {
  return [h('dt', {}, term), h('dd', { class: mono ? 'cw-mono' : '' }, value)];
}

function controlBadge(d: HwDevice): HTMLElement {
  const text = { you: 'yours', other: 'another tab', none: 'free' }[d.control];
  return h('span', { class: `cw-badge cw-badge-${d.control}` }, d.control === 'other' ? icon(Eye, 14) : null, text);
}

function linkPill(link: HwStatus | null): HTMLElement {
  if (!link)
    return h('span', { class: 'cw-pill' }, h('span', { class: 'cw-spinner', 'aria-hidden': 'true' }), 'Checking link…');
  const rtt = link.rtt_ms !== undefined ? ` · ${link.rtt_ms.toFixed(1)} ms` : '';
  const text = { ok: 'Link OK', degraded: 'Link unsteady', lost: 'Link lost' }[link.link];
  const glyph = link.link === 'ok' ? CircleCheck : CircleAlert;
  return h('span', { class: `cw-pill cw-pill-${link.link}`, role: 'status' }, icon(glyph, 16), `${text}${rtt}`);
}
