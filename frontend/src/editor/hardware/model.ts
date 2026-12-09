/**
 * The hardware setup's data, without the DOM (P6-T10; ADR-0019,
 * docs/HARDWARE_SETUP.md): what the user picked, the options they may pick
 * from, and the hardware profile it all becomes.
 *
 * - **Options** come from the catalog the backend sends (`GET
 *   /api/editor/hardware/catalog`), narrowed to what a connected device's
 *   `CAPABILITIES` say a channel can do when a board is linked to one. No
 *   board, driver or pin is named here: every choice is catalog data.
 * - **The profile** (`buildProfile`) is a `hardware-profile/0.1` document with
 *   a `board` block per device, in the key order the backend writes.
 * - **Problems** (`POST …/check`) carry a path into that profile;
 *   `routeProblem` finds the card and field they belong to.
 *
 * **Phase 7 (area E):** each joint also has an architecture, a motor kind and
 * a driver model (the catalog's `models`; blocked pairs come with the
 * reason, `pairs`), a motor supply, a level shifter, the drive's motor
 * feedback and an RC servo's pulse range and park angle. Choosing a model
 * picks the firmware driver it runs on; choosing a firmware driver picks its
 * default model. A model that is its driver's default isn't written, so a
 * profile that uses no Phase 7 field stays `hardware-profile/0.1`, byte for
 * byte what Phase 6 wrote.
 *
 * The functions are pure (the state is plain data), so the unit tests run
 * them as they are (`tests/unit/hwsetup*.test.ts`).
 */
import type {
  CapabilitiesJson,
  CatalogBoardJson,
  CatalogCanBackendJson,
  CatalogDriverJson,
  CatalogEncoderJson,
  HardwareCatalogJson,
  JointType,
  PinProblem,
  PinRoleJson,
} from '../../api/messages';
import type {
  ArchitectureJson,
  DriverModelJson,
  HardwareCatalogV2Json,
  MotorKindJson,
  ProfileJson,
  SignalJson,
} from '../../api/rest';

/** The serial link's default speed (the protocol's, docs/DEVICE_PROTOCOL.md). */
export const DEFAULT_BAUD = 921600;
/** How many channels a board offers when no connected device says. */
export const CATALOG_CHANNELS = 8;
/** The bit rate picked first when the catalog has it (the usual CAN motor driver default). */
const PREFERRED_BITRATE = 250000;
/** Profile and device names (the backend's rule, `[a-z0-9_-]{1,64}`). */
export const NAME_RULE = /^[a-z0-9_-]{1,64}$/;

/** A pin choice: a GPIO number, or none. */
export type Pin = number | null;

/** How the computer reaches the board, as the profile's `transport` says. */
export type TransportSetup = { type: 'serial'; port: string; vidPid: string; baud: string } | { type: 'fake' };

export interface CanSetup {
  /** A catalog CAN back end id, or null: no CAN bus. */
  backend: string | null;
  bitrate: number;
  /** The module's crystal (Hz), when the back end has one. */
  crystal: number | null;
  /** A catalog transceiver id, or `""`: not given. */
  transceiver: string;
  /** Pin role → GPIO, for the back end's roles that aren't fixed. */
  pins: Record<string, Pin>;
}

/** One board: a device of the profile. */
export interface BoardSetup {
  /** Stable id for the page (`b1`); never sent. */
  key: string;
  /** The device's name in the profile (`mapping.<joint>.device`). */
  name: string;
  /** A catalog board id. */
  boardId: string;
  /** A catalog link id. */
  link: string;
  /** The connected device whose `CAPABILITIES` narrow the options, or null: the catalog. */
  live: string | null;
  transport: TransportSetup;
  can: CanSetup;
}

/** One joint: which board channel drives it, and with what. */
export interface JointSetup {
  joint: string;
  type: JointType;
  /** The `BoardSetup.key` it is wired to, or null: not wired (`mapping.<joint>: null`). */
  board: string | null;
  channel: number;
  /** A catalog driver id, or `""` when the channel offers none. */
  driver: string;
  /** A catalog encoder id. */
  encoder: string;
  /** The driver's settings (`node_id`, ...) as typed; go into `motor`. */
  motor: Record<string, string>;
  /** The encoder's settings (`cpr`) as typed; go into `encoder`. */
  encoderSettings: Record<string, string>;
  /** Pin role → GPIO for the driver's and the encoder's roles. */
  pins: Record<string, Pin>;
  /** As typed: actuator turns per joint turn. */
  gear: string;
  direction: 1 | -1;
  /** Phase 7: a catalog architecture id (`""` when the catalog has none). */
  arch: string;
  /** Phase 7: a catalog motor kind id (`""`: none, e.g. encoder only). */
  kind: string;
  /** Phase 7: a catalog driver model id (`""`: none fits). */
  model: string;
  /** As typed: the motor supply, V. */
  supply: string;
  /** A level shifter is fitted between the board and a 5 V-logic driver. */
  levelShifter: boolean;
  /** The drive's own motor feedback (a key of the model's `motor_feedback`), or `""`. */
  feedback: string;
  /** An RC servo's pulse range (µs), travel and park angle (degrees), as typed. */
  servo: ServoSetup;
}

export interface ServoSetup {
  minUs: string;
  maxUs: string;
  rangeDeg: string;
  parkDeg: string;
}

export interface SetupState {
  robot: string;
  boards: BoardSetup[];
  joints: JointSetup[];
}

/** What a robot file says about a joint, as far as the setup needs it. */
export interface JointInfo {
  name: string;
  type: JointType;
  /** The robot file's default mapping (ROBOT_DESCRIPTION.md §7), if any. */
  hardware?: unknown;
}

/** The connected devices by id: their `CAPABILITIES` (from `hw.device`). */
export type LiveDevices = ReadonlyMap<string, LiveDevice>;

export interface LiveDevice {
  id: string;
  /** The board name the device gives in `HELLO_ACK`. */
  board: string | null;
  fw: string | null;
  transport: Record<string, unknown>;
  capabilities: CapabilitiesJson | null;
}

// ---------------------------------------------------------------------------
// Catalog lookups

export function boardOf(catalog: HardwareCatalogJson, id: string): CatalogBoardJson | undefined {
  return catalog.boards.find((b) => b.id === id);
}

export function canBackendOf(catalog: HardwareCatalogJson, id: string | null): CatalogCanBackendJson | undefined {
  return id === null ? undefined : catalog.can_backends.find((c) => c.id === id);
}

export function driverOf(catalog: HardwareCatalogJson, id: string): CatalogDriverJson | undefined {
  return catalog.drivers.find((d) => d.id === id);
}

export function encoderOf(catalog: HardwareCatalogJson, id: string): CatalogEncoderJson | undefined {
  return catalog.encoders.find((e) => e.id === id);
}

/** What one channel of a connected device can do, or null when its options come from the catalog. */
export interface ChannelCaps {
  motor: readonly string[];
  encoder: readonly string[];
}

/** The capabilities a board's channel has, when the board is linked to a connected device. */
export function channelCaps(board: BoardSetup | undefined, channel: number, live: LiveDevices): ChannelCaps | null {
  const caps = board?.live ? live.get(board.live)?.capabilities : null;
  if (!caps) return null;
  return caps.channels.find((c) => c.ch === channel) ?? { motor: [], encoder: [] };
}

const allowed = (caps: ChannelCaps | null, motor: string, encoder: string): boolean =>
  caps === null || (caps.motor.includes(motor) && caps.encoder.includes(encoder));

/** The drivers a channel may use: the catalog's, those the device reports when one is linked. */
export function driverChoices(catalog: HardwareCatalogJson, caps: ChannelCaps | null): CatalogDriverJson[] {
  return catalog.drivers.filter((d) => d.variants.some((v) => allowed(caps, v.motor, v.encoder)));
}

/** The encoders a driver works with on that channel. */
export function encoderChoices(
  catalog: HardwareCatalogJson,
  driverId: string,
  caps: ChannelCaps | null,
): CatalogEncoderJson[] {
  const driver = driverOf(catalog, driverId);
  if (!driver) return [];
  const ids = driver.variants.filter((v) => allowed(caps, v.motor, v.encoder)).map((v) => v.encoder);
  return catalog.encoders.filter((e) => ids.includes(e.id));
}

/** The `motor.type` a driver reports with that encoder. */
export function motorType(catalog: HardwareCatalogJson, driverId: string, encoderId: string): string | null {
  const variant = driverOf(catalog, driverId)?.variants.find((v) => v.encoder === encoderId);
  return variant?.motor ?? null;
}

/** The channel numbers a board offers: the connected device's, else 0 to 7. */
export function channelChoices(board: BoardSetup | undefined, live: LiveDevices): number[] {
  const caps = board?.live ? live.get(board.live)?.capabilities : null;
  if (caps) return caps.channels.map((c) => c.ch);
  return Array.from({ length: CATALOG_CHANNELS }, (_, i) => i);
}

/** The pins a joint needs for its driver (its model's signals, when the catalog has models), then its encoder. */
export function jointPinRoles(catalog: HardwareCatalogJson, joint: JointSetup): (PinRoleJson & Partial<SignalJson>)[] {
  const model = modelOf(catalog, joint.model);
  const roles: (PinRoleJson & Partial<SignalJson>)[] = [...(model ? model.signals : (driverOf(catalog, joint.driver)?.pin_roles ?? []))];
  for (const role of encoderOf(catalog, joint.encoder)?.pin_roles ?? []) {
    if (!roles.some((r) => r.role === role.role)) roles.push(role);
  }
  return roles;
}

/** Does any joint wired to this board drive a motor over CAN? */
export function boardNeedsCan(catalog: HardwareCatalogJson, state: SetupState, key: string): boolean {
  return state.joints.some((j) => j.board === key && driverOf(catalog, j.driver)?.needs_can === true);
}

/** A pin's label in a list: its name, and why to think twice. */
export function pinLabel(board: CatalogBoardJson | undefined, pin: number): string {
  const entry = board?.pins.find((p) => p.pin === pin);
  if (!entry) return `GPIO ${pin}`;
  if (entry.reserved) return `${entry.name} (${entry.reserved})`;
  if (entry.roles.includes('input_only')) return `${entry.name} (input only)`;
  if (entry.roles.includes('strapping')) return `${entry.name} (strapping pin)`;
  return entry.name;
}

// ---------------------------------------------------------------------------
// Making and changing the state

function defaultCanPins(board: CatalogBoardJson | undefined, backend: CatalogCanBackendJson | undefined): Record<string, Pin> {
  const pins: Record<string, Pin> = {};
  if (!backend) return pins;
  const defaults = board?.defaults[backend.id] ?? {};
  for (const role of backend.pin_roles) {
    if (role.fixed === null) pins[role.role] = defaults[role.role] ?? null;
  }
  return pins;
}

/** The CAN settings for a back end on a board: its default pins, bit rate and first crystal. */
export function canFor(catalog: HardwareCatalogJson, boardId: string, backendId: string | null, keep?: CanSetup): CanSetup {
  const backend = canBackendOf(catalog, backendId);
  const bitrate =
    keep?.bitrate && catalog.bitrates.includes(keep.bitrate)
      ? keep.bitrate
      : catalog.bitrates.includes(PREFERRED_BITRATE)
        ? PREFERRED_BITRATE
        : (catalog.bitrates[0] ?? PREFERRED_BITRATE);
  return {
    backend: backend ? backend.id : null,
    bitrate,
    crystal: backend?.crystals_hz[0] ?? null,
    transceiver: '',
    pins: defaultCanPins(boardOf(catalog, boardId), backend),
  };
}

/** A new board: the catalog's first, on its first link, with no CAN bus yet. */
export function newBoard(catalog: HardwareCatalogJson, state: Pick<SetupState, 'boards'>): BoardSetup {
  let n = state.boards.length + 1;
  const keys = new Set(state.boards.map((b) => b.key));
  const names = new Set(state.boards.map((b) => b.name));
  while (keys.has(`b${n}`) || names.has(n === 1 ? 'board' : `board${n}`)) n += 1;
  const board = catalog.boards[0];
  const boardId = board?.id ?? '';
  return {
    key: `b${n}`,
    name: n === 1 ? 'board' : `board${n}`,
    boardId,
    link: board?.links[0] ?? 'usb',
    live: null,
    transport: { type: 'serial', port: 'auto', vidPid: '', baud: String(DEFAULT_BAUD) },
    can: canFor(catalog, boardId, null),
  };
}

function hardwareDefaults(info: JointInfo): { gear: string; direction: 1 | -1 } {
  const hw = info.hardware;
  if (hw && typeof hw === 'object') {
    const { gear_ratio: gear, direction } = hw as { gear_ratio?: unknown; direction?: unknown };
    return {
      gear: typeof gear === 'number' && gear !== 0 ? String(gear) : '1',
      direction: direction === -1 ? -1 : 1,
    };
  }
  return { gear: '1', direction: 1 };
}

// ---------------------------------------------------------------------------
// Phase 7: architectures, motor kinds and driver models (catalog data)

type AnyCatalog = HardwareCatalogJson | HardwareCatalogV2Json;
const v2 = (catalog: AnyCatalog): HardwareCatalogV2Json => catalog as HardwareCatalogV2Json;

export function architectures(catalog: AnyCatalog): ArchitectureJson[] {
  return v2(catalog).architectures ?? [];
}

export function motorKinds(catalog: AnyCatalog): MotorKindJson[] {
  return v2(catalog).motor_kinds ?? [];
}

export function models(catalog: AnyCatalog): DriverModelJson[] {
  return v2(catalog).models ?? [];
}

export function modelOf(catalog: AnyCatalog, id: string): DriverModelJson | undefined {
  return models(catalog).find((m) => m.id === id);
}

export function architectureOf(catalog: AnyCatalog, id: string): ArchitectureJson | undefined {
  return architectures(catalog).find((a) => a.id === id);
}

/** The model a channel on this firmware driver means when it names none. */
export function defaultModel(catalog: AnyCatalog, driverId: string): DriverModelJson | undefined {
  return models(catalog).find((m) => m.default && m.firmware === driverId);
}

/** Why a motor kind can't go with an architecture (the catalog's table); null: it can. */
export function pairReason(catalog: AnyCatalog, arch: string, kind: string): string | null {
  return v2(catalog).pairs?.find((p) => p.architecture === arch && p.motor_kind === kind)?.reason ?? null;
}

/** A model the channel can use: planned ones always (to plan and wire), others when the channel runs their firmware driver. */
function usable(catalog: AnyCatalog, model: DriverModelJson, caps: ChannelCaps | null): boolean {
  return model.firmware === null || driverChoices(catalog, caps).some((d) => d.id === model.firmware);
}

/** The models for an architecture and a motor kind (`""` for encoder only), those the channel can use. */
export function modelChoices(catalog: AnyCatalog, arch: string, kind: string, caps: ChannelCaps | null): DriverModelJson[] {
  return models(catalog).filter((m) => m.architecture === arch && (m.motor_kind ?? '') === kind && usable(catalog, m, caps));
}

/** Each motor kind for an architecture: blocked (with the reason) or not. */
export function kindChoices(
  catalog: AnyCatalog,
  arch: string,
  caps: ChannelCaps | null,
): { kind: MotorKindJson; reason: string | null }[] {
  return motorKinds(catalog).map((kind) => {
    const reason = pairReason(catalog, arch, kind.id);
    if (reason !== null) return { kind, reason };
    if (modelChoices(catalog, arch, kind.id, caps).length === 0) {
      return { kind, reason: 'This board’s channel can’t run any driver for it (the connected board says what it can do).' };
    }
    return { kind, reason: null };
  });
}

/** The architecture's motor (none, a module, a driver), or null without a catalog entry. */
export function archMotor(catalog: AnyCatalog, arch: string): ArchitectureJson['motor'] | null {
  return architectureOf(catalog, arch)?.motor ?? null;
}

/** A 5 V-logic driver on this board needs a level shifter (its input-high level is above the board's logic). */
export function needsLevelShifter(catalog: AnyCatalog, model: DriverModelJson | undefined, boardId: string): boolean {
  const high = model?.logic?.input_high_min;
  if (high === null || high === undefined) return false;
  const logic = v2(catalog).boards.find((b) => b.id === boardId)?.logic_v ?? 3.3;
  return high > logic * 0.9;
}

/** `8 to 35 V`, `up to 46 V`, or `see the datasheet` (the backend's `volts_text`). */
export function voltsText(volts: { min: number | null; max: number | null } | null | undefined): string {
  if (!volts) return 'see the datasheet';
  if (volts.min !== null && volts.max !== null) return `${volts.min} to ${volts.max} V`;
  if (volts.max !== null) return `up to ${volts.max} V`;
  if (volts.min !== null) return `from ${volts.min} V`;
  return 'see the datasheet';
}

const servoDefaults = (model: DriverModelJson | undefined): ServoSetup => ({
  minUs: String(model?.servo?.min_us ?? 1000),
  maxUs: String(model?.servo?.max_us ?? 2000),
  rangeDeg: String(model?.servo?.range_deg ?? 90),
  parkDeg: '0',
});

/** The joint with its model following its firmware driver: kept when it still runs on it (or is planned), else the driver's default. */
export function syncModel(catalog: AnyCatalog, joint: JointSetup): JointSetup {
  const current = modelOf(catalog, joint.model);
  const model = current && (current.firmware === joint.driver || current.firmware === null) ? current : defaultModel(catalog, joint.driver);
  if (!model) return { ...joint, model: '', arch: joint.arch, kind: joint.kind };
  const changed = model.id !== joint.model;
  return {
    ...joint,
    model: model.id,
    arch: model.architecture,
    kind: model.motor_kind ?? '',
    ...(changed ? { servo: servoDefaults(model), feedback: '' } : {}),
  };
}

/** Pick a driver model: its firmware driver (and that driver's first encoder) when it runs on another. */
export function setJointModel(
  catalog: HardwareCatalogJson,
  state: SetupState,
  name: string,
  modelId: string,
  live: LiveDevices,
): SetupState {
  const joint = state.joints.find((j) => j.joint === name);
  const model = modelOf(catalog, modelId);
  if (!joint || !model) return state;
  let next = state;
  if (model.firmware !== null && model.firmware !== joint.driver) next = setJointDriver(catalog, next, name, model.firmware, live);
  const servo = servoDefaults(model);
  return updateJoint(next, name, { model: model.id, arch: model.architecture, kind: model.motor_kind ?? '', servo, feedback: '' });
}

/** Pick a motor kind: keep the model when it fits, else the first one the channel can use (a planned one last). */
export function setJointKind(
  catalog: HardwareCatalogJson,
  state: SetupState,
  name: string,
  kind: string,
  live: LiveDevices,
): SetupState {
  const joint = state.joints.find((j) => j.joint === name);
  if (!joint) return state;
  const caps = channelCaps(
    state.boards.find((b) => b.key === joint.board),
    joint.channel,
    live,
  );
  const choices = modelChoices(catalog, joint.arch, kind, caps);
  const keep = choices.find((m) => m.id === joint.model);
  const pick = keep ?? choices.find((m) => m.firmware !== null && !m.default) ?? choices.find((m) => m.firmware !== null) ?? choices[0];
  if (!pick) return updateJoint(state, name, { kind, model: '' });
  return setJointModel(catalog, state, name, pick.id, live);
}

/** Pick an architecture: keep the motor kind when it is still possible, else the first one that is. */
export function setJointArch(
  catalog: HardwareCatalogJson,
  state: SetupState,
  name: string,
  arch: string,
  live: LiveDevices,
): SetupState {
  const joint = state.joints.find((j) => j.joint === name);
  if (!joint) return state;
  const caps = channelCaps(
    state.boards.find((b) => b.key === joint.board),
    joint.channel,
    live,
  );
  const next = updateJoint(state, name, { arch });
  if (archMotor(catalog, arch) === 'none') {
    const only = modelChoices(catalog, arch, '', caps)[0];
    return only ? setJointModel(catalog, next, name, only.id, live) : updateJoint(next, name, { kind: '', model: '' });
  }
  const kinds = kindChoices(catalog, arch, caps).filter((k) => k.reason === null);
  const kind = kinds.find((k) => k.kind.id === joint.kind)?.kind.id ?? kinds[0]?.kind.id ?? '';
  return setJointKind(catalog, next, name, kind, live);
}

/** Pick a driver (and its first encoder) the channel offers, keeping the current ones when they still fit. */
export function fitDriver(
  catalog: HardwareCatalogJson,
  joint: JointSetup,
  caps: ChannelCaps | null,
): Pick<JointSetup, 'driver' | 'encoder'> {
  const drivers = driverChoices(catalog, caps);
  const driver = drivers.some((d) => d.id === joint.driver) ? joint.driver : (drivers[0]?.id ?? '');
  const encoders = encoderChoices(catalog, driver, caps);
  const encoder = encoders.some((e) => e.id === joint.encoder) ? joint.encoder : (encoders[0]?.id ?? '');
  return { driver, encoder };
}

/** The setup for a robot: one board, every joint wired to the next channel. */
export function initialState(
  catalog: HardwareCatalogJson,
  robot: string,
  joints: readonly JointInfo[],
  live: LiveDevices = new Map(),
): SetupState {
  const board = newBoard(catalog, { boards: [] });
  let state: SetupState = { robot, boards: [board], joints: [] };
  const channels = channelChoices(board, live);
  state.joints = joints.map((info, i) => {
    const joint: JointSetup = {
      joint: info.name,
      type: info.type,
      board: i < channels.length ? board.key : null,
      channel: channels[i] ?? 0,
      driver: '',
      encoder: '',
      motor: {},
      encoderSettings: {},
      pins: {},
      ...hardwareDefaults(info),
      arch: '',
      kind: '',
      model: '',
      supply: '',
      levelShifter: false,
      feedback: '',
      servo: servoDefaults(undefined),
    };
    return syncModel(catalog, { ...joint, ...fitDriver(catalog, joint, channelCaps(board, joint.channel, live)) });
  });
  state = ensureCan(catalog, state, board.key);
  return state;
}

/** Give a board a CAN bus when one of its joints needs it and it has none (its first back end). */
export function ensureCan(catalog: HardwareCatalogJson, state: SetupState, key: string): SetupState {
  const board = state.boards.find((b) => b.key === key);
  if (!board || board.can.backend !== null || !boardNeedsCan(catalog, state, key)) return state;
  const first = boardOf(catalog, board.boardId)?.can_backends[0] ?? null;
  if (first === null) return state; // the check says why
  return updateBoard(state, key, { can: canFor(catalog, board.boardId, first, board.can) });
}

export function updateBoard(state: SetupState, key: string, patch: Partial<BoardSetup>): SetupState {
  return { ...state, boards: state.boards.map((b) => (b.key === key ? { ...b, ...patch } : b)) };
}

export function updateJoint(state: SetupState, name: string, patch: Partial<JointSetup>): SetupState {
  return { ...state, joints: state.joints.map((j) => (j.joint === name ? { ...j, ...patch } : j)) };
}

/** Pick another catalog board: its link and CAN back end are kept when it offers them. */
export function setBoardId(catalog: HardwareCatalogJson, state: SetupState, key: string, boardId: string): SetupState {
  const board = state.boards.find((b) => b.key === key);
  const entry = boardOf(catalog, boardId);
  if (!board || !entry) return state;
  const link = entry.links.includes(board.link) ? board.link : (entry.links[0] ?? board.link);
  const backend = board.can.backend !== null && entry.can_backends.includes(board.can.backend) ? board.can.backend : null;
  const can = canFor(catalog, boardId, backend, board.can);
  if (backend !== null && backend === board.can.backend) {
    can.crystal = board.can.crystal;
    can.transceiver = board.can.transceiver;
  }
  return ensureCan(catalog, updateBoard(state, key, { boardId, link, can }), key);
}

/** Pick a CAN back end (or none): its default pins on this board, its first crystal. */
export function setCanBackend(catalog: HardwareCatalogJson, state: SetupState, key: string, backend: string | null): SetupState {
  const board = state.boards.find((b) => b.key === key);
  if (!board) return state;
  return updateBoard(state, key, { can: canFor(catalog, board.boardId, backend, board.can) });
}

/** The lowest channel of a board no other joint uses (the first one when all are taken). */
export function freeChannel(state: SetupState, key: string, live: LiveDevices, except?: string): number {
  const used = new Set(state.joints.filter((j) => j.board === key && j.joint !== except).map((j) => j.channel));
  const choices = channelChoices(
    state.boards.find((b) => b.key === key),
    live,
  );
  return choices.find((c) => !used.has(c)) ?? choices[0] ?? 0;
}

/** Wire a joint to a board (on its lowest free channel), or unwire it (`null`). */
export function setJointBoard(
  catalog: HardwareCatalogJson,
  state: SetupState,
  name: string,
  key: string | null,
  live: LiveDevices,
): SetupState {
  const joint = state.joints.find((j) => j.joint === name);
  if (!joint) return state;
  if (key === null) return updateJoint(state, name, { board: null });
  const channel = joint.board === key ? joint.channel : freeChannel(state, key, live, name);
  return setJointChannel(catalog, updateJoint(state, name, { board: key }), name, channel, live);
}

/** Move a joint to another channel of its board: the driver follows what that channel can do. */
export function setJointChannel(
  catalog: HardwareCatalogJson,
  state: SetupState,
  name: string,
  channel: number,
  live: LiveDevices,
): SetupState {
  const joint = state.joints.find((j) => j.joint === name);
  if (!joint || joint.board === null) return state;
  const board = state.boards.find((b) => b.key === joint.board);
  const fit = fitDriver(catalog, { ...joint, channel }, channelCaps(board, channel, live));
  const synced = syncModel(catalog, { ...joint, channel, ...fit });
  return ensureCan(catalog, updateJoint(state, name, synced), joint.board);
}

/** Pick a driver: its first encoder on that channel; the board gets a CAN bus if it needs one. */
export function setJointDriver(
  catalog: HardwareCatalogJson,
  state: SetupState,
  name: string,
  driver: string,
  live: LiveDevices,
): SetupState {
  const joint = state.joints.find((j) => j.joint === name);
  if (!joint) return state;
  const board = state.boards.find((b) => b.key === joint.board);
  const fit = fitDriver(catalog, { ...joint, driver, encoder: '' }, channelCaps(board, joint.channel, live));
  const next = updateJoint(state, name, syncModel(catalog, { ...joint, ...fit, motor: {} }));
  return joint.board === null ? next : ensureCan(catalog, next, joint.board);
}

/** Add a board (on the catalog's first entry). */
export function addBoard(catalog: HardwareCatalogJson, state: SetupState): SetupState {
  return { ...state, boards: [...state.boards, newBoard(catalog, state)] };
}

/** Remove a board; its joints become not wired. The last board stays. */
export function removeBoard(state: SetupState, key: string): SetupState {
  if (state.boards.length <= 1) return state;
  return {
    ...state,
    boards: state.boards.filter((b) => b.key !== key),
    joints: state.joints.map((j) => (j.board === key ? { ...j, board: null } : j)),
  };
}

/** The profile transport for a connected device's `hw.device` transport, when the profile can say it. */
export function transportOf(transport: Record<string, unknown>): TransportSetup | null {
  if (transport['kind'] === 'fake') return { type: 'fake' };
  if (transport['kind'] === 'serial' && typeof transport['port'] === 'string') {
    const baud = typeof transport['baud'] === 'number' ? transport['baud'] : DEFAULT_BAUD;
    return { type: 'serial', port: transport['port'], vidPid: '', baud: String(baud) };
  }
  return null; // TCP: a profile has no network transport yet
}

/**
 * Take a board's options from a connected device (`id`), or from the catalog
 * again (`null`). Its channels' drivers and encoders are narrowed to what the
 * device reports; the transport follows the device's when a profile can say it;
 * a board name the device gives that is a catalog id picks that catalog board.
 */
export function linkDevice(
  catalog: HardwareCatalogJson,
  state: SetupState,
  key: string,
  id: string | null,
  live: LiveDevices,
): SetupState {
  const device = id === null ? undefined : live.get(id);
  let next = updateBoard(state, key, { live: device ? device.id : null });
  if (device) {
    const transport = transportOf(device.transport);
    if (transport) next = updateBoard(next, key, { transport });
    if (device.board && boardOf(catalog, device.board)) next = setBoardId(catalog, next, key, device.board);
  }
  const channels = channelChoices(
    next.boards.find((b) => b.key === key),
    live,
  );
  for (const joint of next.joints.filter((j) => j.board === key)) {
    if (channels.includes(joint.channel)) {
      next = setJointChannel(catalog, next, joint.joint, joint.channel, live);
      continue;
    }
    const used = new Set(next.joints.filter((j) => j.board === key && j.joint !== joint.joint).map((j) => j.channel));
    const free = channels.find((c) => !used.has(c));
    // A device with fewer channels than joints: the rest stay unwired (as in initialState),
    // never two joints on one channel (the profile wouldn't load).
    next =
      free === undefined
        ? updateJoint(next, joint.joint, { board: null })
        : setJointChannel(catalog, next, joint.joint, free, live);
  }
  return next;
}

/**
 * Follow the connected devices: a board linked to one that went away goes back
 * to the catalog; a new device is linked to the first board that has none
 * (unless the user picked the catalog for it: `optedOut`).
 */
export function followDevices(
  catalog: HardwareCatalogJson,
  state: SetupState,
  live: LiveDevices,
  optedOut: ReadonlySet<string> = new Set(),
): SetupState {
  let next = state;
  for (const board of state.boards) {
    if (board.live !== null && !live.get(board.live)?.capabilities) next = linkDevice(catalog, next, board.key, null, live);
  }
  for (const device of live.values()) {
    if (!device.capabilities || next.boards.some((b) => b.live === device.id)) continue;
    const free = next.boards.find((b) => b.live === null && !optedOut.has(b.key));
    if (free) next = linkDevice(catalog, next, free.key, device.id, live);
  }
  return next;
}

// ---------------------------------------------------------------------------
// The profile

/** A typed number, or the text itself (so the backend says what is wrong with it); `undefined` when empty. */
export function numberOrText(text: string): number | string | undefined {
  const trimmed = text.trim();
  if (trimmed === '') return undefined;
  const value = Number(trimmed);
  return Number.isFinite(value) ? value : trimmed;
}

function settings(defs: readonly { name: string }[], typed: Record<string, string>): Record<string, number | string> {
  const out: Record<string, number | string> = {};
  for (const def of defs) {
    const value = numberOrText(typed[def.name] ?? '');
    if (value !== undefined) out[def.name] = value;
  }
  return out;
}

function pins(roles: readonly PinRoleJson[], chosen: Record<string, Pin>): Record<string, number> {
  const out: Record<string, number> = {};
  for (const role of roles) {
    const pin = role.fixed ?? chosen[role.role] ?? null;
    if (pin !== null) out[role.role] = pin;
  }
  return out;
}

/**
 * A channel's Phase 7 fields (`hardware-profile/0.2`), only those in use: the
 * driver model unless it is its firmware driver's default, the supply, a
 * fitted level shifter, the drive's motor feedback and an RC servo's block.
 */
export function channelExtras(catalog: AnyCatalog, joint: JointSetup, boardId: string): Record<string, unknown> {
  const out: Record<string, unknown> = {};
  const model = modelOf(catalog, joint.model);
  if (!model) return out;
  if (!model.default) out['driver_model'] = model.id;
  const supply = numberOrText(joint.supply);
  if (supply !== undefined && archMotor(catalog, model.architecture) !== 'none') out['supply_v'] = supply;
  if (joint.levelShifter && needsLevelShifter(catalog, model, boardId)) out['level_shifter'] = true;
  if (joint.feedback && Object.keys(model.motor_feedback).length > 0) out['motor_feedback'] = joint.feedback;
  if (archMotor(catalog, model.architecture) === 'module') {
    const deg = (text: string): number | string => {
      const value = numberOrText(text);
      return typeof value === 'number' ? `${value}deg` : (value ?? '');
    };
    out['servo'] = {
      min_us: numberOrText(joint.servo.minUs) ?? '',
      max_us: numberOrText(joint.servo.maxUs) ?? '',
      range: deg(joint.servo.rangeDeg),
      park: deg(joint.servo.parkDeg),
    };
  }
  return out;
}

/** Where each part of the profile came from, to put the backend's problems back on the page. */
export interface ProfileIndex {
  /** `devices[i]` → the board's key. */
  devices: string[];
  /** `devices[i].channels[k]` (and `board.channels[k]`) → the joint. */
  channels: string[][];
}

/** The hardware profile the setup describes (`hardware-profile/0.1`), and where each part came from. */
export function buildProfile(catalog: HardwareCatalogJson, state: SetupState): { profile: ProfileJson; index: ProfileIndex } {
  const index: ProfileIndex = { devices: [], channels: [] };
  const devices: ProfileJson[] = [];
  let v02 = false;
  for (const board of state.boards) {
    const joints = state.joints.filter((j) => j.board === board.key).sort((a, b) => a.channel - b.channel);
    if (joints.length === 0) continue; // a device needs a channel: the page says so on the card
    index.devices.push(board.key);
    index.channels.push(joints.map((j) => j.joint));
    const transport =
      board.transport.type === 'fake'
        ? { type: 'fake' }
        : {
            type: 'serial',
            port: board.transport.port.trim() || 'auto',
            ...(board.transport.vidPid.trim() ? { match_vid_pid: board.transport.vidPid.trim().toUpperCase() } : {}),
            baud: numberOrText(board.transport.baud) ?? DEFAULT_BAUD,
          };
    const channels = joints.map((j) => {
      const driver = driverOf(catalog, j.driver);
      const encoder = encoderOf(catalog, j.encoder);
      const extra = channelExtras(catalog, j, board.boardId);
      if (Object.keys(extra).length > 0) v02 = true;
      return {
        ch: j.channel,
        motor: { type: motorType(catalog, j.driver, j.encoder) ?? j.driver, ...settings(driver?.settings ?? [], j.motor) },
        encoder: { type: j.encoder, ...settings(encoder?.settings ?? [], j.encoderSettings) },
        ...extra,
      };
    });
    const backend = canBackendOf(catalog, board.can.backend);
    const can = backend
      ? {
          backend: backend.id,
          bitrate: board.can.bitrate,
          ...(backend.crystals_hz.length > 0 && board.can.crystal !== null ? { crystal_hz: board.can.crystal } : {}),
          ...(board.can.transceiver ? { transceiver: board.can.transceiver } : {}),
          pins: pins(backend.pin_roles, board.can.pins),
        }
      : null;
    devices.push({
      name: board.name.trim(),
      transport,
      channels,
      board: {
        id: board.boardId,
        link: board.link,
        ...(can ? { can } : {}),
        channels: joints.map((j) => ({ ch: j.channel, pins: pins(jointPinRoles(catalog, j), j.pins) })),
      },
    });
  }
  const names = new Map(state.boards.map((b) => [b.key, b.name.trim()]));
  const mapping: Record<string, unknown> = {};
  for (const j of state.joints) {
    mapping[j.joint] =
      j.board === null
        ? null
        : {
            device: names.get(j.board) ?? '',
            channel: j.channel,
            gear_ratio: numberOrText(j.gear) ?? 1,
            direction: j.direction,
            zero_offset: j.type === 'prismatic' ? '0mm' : '0deg',
          };
  }
  const schema = v02 ? 'hardware-profile/0.2' : 'hardware-profile/0.1';
  return { profile: { schema, robot: state.robot, devices, mapping }, index };
}

// ---------------------------------------------------------------------------
// Problems

/** Where a problem goes on the page: a board's field, a joint's field, the robot picker, or the top. */
export type ProblemPlace =
  | { scope: 'board'; key: string; field: string }
  | { scope: 'joint'; joint: string; field: string }
  | { scope: 'robot' }
  | { scope: 'general' };

/** The page's name for a Phase 7 channel field (`driver_model` → `model`, `servo.min_us` → `servo.min_us`). */
function extraField(name: string, sub: string | undefined): string {
  const fields: Record<string, string> = {
    driver_model: 'model',
    supply_v: 'supply',
    level_shifter: 'shifter',
    motor_feedback: 'feedback',
    pid_source: '',
    encoder2: '',
  };
  if (name === 'servo') return sub ? `servo.${sub}` : 'servo';
  return fields[name] ?? '';
}

function partField(rest: string | undefined, part: 'motor' | 'encoder'): string {
  if (!rest || rest === 'type') return part === 'motor' ? 'driver' : 'encoder';
  return `${part}.${rest}`;
}

/**
 * The card and field a problem belongs to. Fields are named as the page names
 * them: board `name`, `transport`, `board`, `link`, `can.backend`,
 * `can.bitrate`, `can.crystal_hz`, `can.transceiver`, `can.pins.<role>`;
 * joint `board`, `channel`, `driver`, `encoder`, `motor.<setting>`,
 * `encoder.<setting>`, `pins.<role>`, `gear_ratio`, `direction`. `""`: the
 * card itself.
 */
export function routeProblem(problem: PinProblem, index: ProfileIndex): ProblemPlace {
  const path = problem.path;
  if (path === 'robot') return { scope: 'robot' };
  let m = /^mapping\.([a-z0-9_]+)(?:\.(.+))?$/i.exec(path);
  if (m) {
    const field = m[2] === 'device' ? 'board' : (m[2] ?? '');
    return { scope: 'joint', joint: m[1]!, field };
  }
  m = /^devices\[(\d+)\](?:\.(.+))?$/.exec(path);
  if (!m) return { scope: 'general' };
  const device = Number(m[1]);
  const key = index.devices[device];
  if (key === undefined) return { scope: 'general' };
  const rest = m[2] ?? '';
  const joint = (k: string): string | undefined => index.channels[device]?.[Number(k)];
  let c = /^channels\[(\d+)\](?:\.(motor|encoder)(?:\.(.+))?|\.(ch)|\.([a-z_0-9]+)(?:\.([a-z_0-9]+))?)?/.exec(rest);
  if (c) {
    const name = joint(c[1]!);
    if (name === undefined) return { scope: 'board', key, field: '' };
    const field = c[4] ? 'channel' : c[2] ? partField(c[3], c[2] as 'motor' | 'encoder') : c[5] ? extraField(c[5], c[6]) : '';
    return { scope: 'joint', joint: name, field };
  }
  c = /^board\.channels\[(\d+)\](?:\.pins\.([a-z0-9_]+))?/.exec(rest);
  if (c) {
    const name = joint(c[1]!);
    if (name === undefined) return { scope: 'board', key, field: '' };
    return { scope: 'joint', joint: name, field: c[2] ? `pins.${c[2]}` : '' };
  }
  c = /^board\.can(?:\.(.+))?$/.exec(rest);
  if (c) return { scope: 'board', key, field: c[1] ? `can.${c[1]}` : 'can.backend' };
  if (rest === 'board.id') return { scope: 'board', key, field: 'board' };
  if (rest === 'board.link') return { scope: 'board', key, field: 'link' };
  if (rest.startsWith('transport')) return { scope: 'board', key, field: 'transport' };
  if (rest === 'name') return { scope: 'board', key, field: 'name' };
  return { scope: 'board', key, field: '' };
}

/** Counts for the summary line. */
export function tally(problems: readonly PinProblem[]): { errors: number; warnings: number; notes: number } {
  return {
    errors: problems.filter((p) => p.level === 'error').length,
    warnings: problems.filter((p) => p.level === 'warning').length,
    notes: problems.filter((p) => p.level === 'info').length,
  };
}

/** Problems the page finds itself, before asking the backend: names that break the rules, a board with no joint. */
export function localProblems(state: SetupState): { place: ProblemPlace; problem: PinProblem }[] {
  const out: { place: ProblemPlace; problem: PinProblem }[] = [];
  const seen = new Map<string, string>();
  for (const board of state.boards) {
    const name = board.name.trim();
    const say = (message: string, level: PinProblem['level'] = 'error'): void => {
      out.push({ place: { scope: 'board', key: board.key, field: 'name' }, problem: { level, path: '', pin: null, message } });
    };
    if (!NAME_RULE.test(name)) {
      say(`'${name}' can't be a board name: use 1 to 64 lower-case letters, digits, '_' or '-'`);
    } else if (seen.has(name)) {
      say(`Another board is already called '${name}': give each board its own name`);
    }
    seen.set(name, board.key);
    if (!state.joints.some((j) => j.board === board.key)) {
      out.push({
        place: { scope: 'board', key: board.key, field: '' },
        problem: {
          level: 'info',
          path: '',
          pin: null,
          message: 'No joint is wired to this board yet, so it isn’t in the profile: pick it on a joint below',
        },
      });
    }
  }
  return out;
}
