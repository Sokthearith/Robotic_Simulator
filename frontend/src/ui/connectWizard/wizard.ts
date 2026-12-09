/**
 * `ConnectWizard`: the wizard's state machine (see `index.ts`). No DOM here: it
 * talks to the backend through the WebSocket client and is unit-tested with a
 * fake one (`tests/unit/connectWizard.test.ts`).
 */
import type { HwDevice, JointJson, Mode, StateMessage } from '../../api/messages';
import { WsRequestError } from '../../api/ws';
import { type ZeroStatus, addZeroed, keepMapped, zeroStatus, zeroWords } from '../../app/motion';
import { type ServoAsk, enableWithServos } from '../../app/servos';
import { displayUnit } from '../../robots/description';
import { NO_SET_ZERO, channelProblem, hasFeature } from '../capabilities';
import {
  MAX_RECENT,
  NOTICE_KEY,
  type NetAddress,
  RECENT_KEY,
  type WizardMemory,
  browserMemory,
  loadRecent,
  parseNetAddress,
  sameAddress,
} from './address';
import { channelCount, deviceName, robotFileMapping } from './device';
import { ZERO_FIRST_HINT, ZERO_NEEDS_OFF, connectError, plainError, toWizardError, turningOff } from './errors';
import { formatValue, readoutText } from './format';
import {
  DEFAULT_BAUD,
  JOG_ANGLE,
  JOG_LENGTH,
  MAX_FAKE_CHANNELS,
  type MapRow,
  type PortChoice,
  SETTLE_ANGLE,
  SETTLE_LENGTH,
  SETTLE_TIMEOUT_MS,
  STEPS,
  type TestRow,
  type TestState,
  type WizardClient,
  type WizardState,
  type WizardStep,
  initialTest,
} from './types';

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
