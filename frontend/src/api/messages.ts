/**
 * Message types shared with the backend. This is the only place they are
 * defined on the frontend (CLAUDE.md conventions). SI units, Z-up.
 *
 * - The robot model served by `GET /api/robots/{name}` (docs/ROBOT_DESCRIPTION.md §10),
 *   mirroring `RobotModel.to_json()` in backend/src/robotic_simulator/model/robot.py.
 * - The WebSocket messages (docs/WEBSOCKET_API.md), mirroring
 *   backend/src/robotic_simulator/api/schemas.py.
 */

// ---------------------------------------------------------------------------
// Robot model (GET /api/robots/{name})
// ---------------------------------------------------------------------------

export type Vec3Tuple = [number, number, number];

export interface OriginJson {
  xyz: Vec3Tuple;
  /** Roll, pitch, yaw about fixed X, Y, Z (URDF): R = Rz(yaw) Ry(pitch) Rx(roll). */
  rpy: Vec3Tuple;
}

export interface MaterialJson {
  color: string;
  metalness: number;
  roughness: number;
}

export interface BoxParams {
  size: Vec3Tuple;
}

export interface CylinderParams {
  radius_top: number;
  radius_bottom: number;
  length: number;
  radius_inner: number;
  segments: number | null;
}

export interface SphereParams {
  radius: number;
}

export interface HullParams {
  r1: number;
  r2: number;
  length: number;
  thickness: number;
  holes: { center: [number, number]; radius: number }[];
}

interface ShapeBase {
  origin: OriginJson;
  name: string | null;
  material: string | null;
  collide: boolean;
}

export type ShapeJson =
  | (ShapeBase & { shape: 'box'; params: BoxParams })
  | (ShapeBase & { shape: 'cylinder'; params: CylinderParams })
  | (ShapeBase & { shape: 'sphere'; params: SphereParams })
  | (ShapeBase & { shape: 'hull'; params: HullParams })
  | (ShapeBase & { shape: 'mesh'; params: MeshParams });

/**
 * A GLB mesh (Phase 6, ADR-0018): `uri` relative to the robot file (or
 * `robots/meshes/...`), `scale` per axis. Until P6-T2 the backend refuses it.
 */
export interface MeshParams {
  uri: string;
  scale: Vec3Tuple;
}

export interface LinkJson {
  name: string;
  visuals: ShapeJson[];
  collisions: ShapeJson[];
  mass: number | null;
  com: Vec3Tuple | null;
}

export type JointType = 'revolute' | 'continuous' | 'prismatic' | 'fixed';
export type DisplayUnit = 'deg' | 'rad' | 'mm' | 'm';

export interface JointJson {
  name: string;
  type: JointType;
  parent: string;
  child: string;
  origin: OriginJson;
  /** Unit vector in the joint frame. */
  axis: Vec3Tuple;
  limits: { lower: number | null; upper: number | null; velocity: number | null; acceleration: number | null };
  label: string;
  display_unit: DisplayUnit | null;
  hardware: unknown;
  /** The joint's Denavit-Hartenberg row, when the file gives one (Phase 6, ADR-0017; from P6-T2). */
  dh?: DhRow | null;
}

/** Classic D-H parameters (SI: m and rad). */
export interface DhRow {
  theta: number;
  d: number;
  a: number;
  alpha: number;
}

export interface EndEffectorJson {
  name: string;
  parent: string;
  origin: OriginJson;
}

export interface CollisionJson {
  ignore_adjacent: boolean;
  ignore_pairs: [string, string][];
  floor: boolean;
  /**
   * Joint values the self-test's interference sweep tries, one list per
   * moving joint in `joint_order` (SI). The sweep is their product.
   */
  sweep: number[][];
}

export interface RobotModelJson {
  schema: 'robot-description/0.1';
  name: string;
  title: string;
  description: string | null;
  base_link: string;
  materials: Record<string, MaterialJson>;
  links: LinkJson[];
  joints: JointJson[];
  end_effectors: EndEffectorJson[];
  /** In `joint_order`, SI. */
  home: number[];
  ik: Record<string, unknown>;
  collision: CollisionJson;
  display: {
    target_range: TargetRange | null;
    default_target: Vec3Tuple | null;
    paths: DisplayPathsJson;
  };
  joint_order: string[];
}

export interface TargetRange {
  x: [number, number];
  y: [number, number];
  z: [number, number];
}

/** Demo trajectories (docs/ROBOT_DESCRIPTION.md §8a); `null` when the file has none. */
export interface DisplayPathsJson {
  /** `center_i + amplitude_i · sin(frequency_i · t)`. */
  lissajous: { center: Vec3Tuple; amplitude: Vec3Tuple; frequency: [number, number, number] } | null;
  /** A horizontal circle: `center + radius · (cos t, -sin t, 0)`. */
  circle: { center: Vec3Tuple; radius: number } | null;
  /** Pick and place between the spots `a` and `b` (x, y). */
  box: { a: [number, number]; b: [number, number]; z_high: number; z_low: number } | null;
}

/** One entry of `GET /api/robots`. A file that doesn't load has `joints: null` and `problems`. */
export interface RobotSummary {
  name: string;
  title: string;
  description: string | null;
  joints: number | null;
  problems: string[];
  /** Shipped with the app, or made in the robot editor (Phase 6, ADR-0019). */
  source: 'builtin' | 'user';
}

// ---------------------------------------------------------------------------
// Robot editor REST bodies (Phase 6, docs/PLAN-phase-6.md; ADR-0016..0019).
// The routes live under backend/src/robotic_simulator/api/editor/; each type
// below mirrors the JSON its route builds.

/** A robot file as JSON: the YAML's structure, human units still as strings ("90deg"). */
export type EditorDraft = Record<string, unknown>;

/** One problem in a draft. `path` points into it: `joints[1].limits.lower`. */
export interface EditorProblem {
  path: string;
  message: string;
}

/** A named frame: a 4x4 transform in the base frame, row-major (16 numbers). */
export interface EditorFrame {
  name: string;
  matrix: number[];
}

/**
 * What the editor's preview shows for a draft (`POST /api/editor/preview`),
 * in the base frame. A draft with problems gets its problems and empty lists.
 */
export interface EditorPreview {
  /** Each link's frame, in the file's link order. */
  frames: EditorFrame[];
  /** Each moving joint, in `joint_order`: its type, world origin and unit axis. */
  joints: { name: string; type: 'revolute' | 'continuous' | 'prismatic'; origin: Vec3Tuple; axis: Vec3Tuple }[];
  /** Each D-H joint's textbook frame *i*, in D-H row order (empty for a robot without D-H rows). */
  dh_frames: EditorFrame[];
  problems: EditorProblem[];
  /** The loader's notes on a draft that loads. */
  warnings: string[];
}

/** A robot file as a draft (`GET /api/editor/robots/{name}/draft`): to start from or to edit again. */
export interface OpenedDraft {
  name: string;
  source: 'builtin' | 'user';
  robot: EditorDraft;
}

/** A robot as URDF text, and what URDF can't say exactly (the `X-Urdf-Warnings` header). */
export interface UrdfExport {
  text: string;
  warnings: string[];
}

/** The reply to a URDF import: the robot as a draft, and what didn't carry over. */
export interface UrdfImportResult {
  robot: EditorDraft;
  warnings: string[];
}

/** One pin of a board in the hardware catalog. */
export interface BoardPinJson {
  pin: number;
  /** As the board calls it: `"GPIO 5"`, `"pin 2"`. */
  name: string;
  /** What it can do or is: `"spi_sck"`, `"twai_tx"`, `"input_only"`, `"strapping"`, `"reserved"`, ... */
  roles: string[];
  /** Why it can't be used (flash chip, USB serial): picking it is an error. */
  reserved?: string;
  /** Why to avoid it, when it is a strapping, flash or input-only pin. */
  warning?: string;
}

/** A pin a CAN back end, driver or encoder needs (`cs`, `step`, `enc_a`, ...). */
export interface PinRoleJson {
  role: string;
  /** For people: `"MCP2515 CS"`, `"STEP"`. */
  title: string;
  direction: 'in' | 'out';
  required: boolean;
  /** The one GPIO the simple Arduino API uses for it, or null when any pin will do. */
  fixed: number | null;
}

/** A number a driver or encoder needs (`node_id`, `steps_per_rev`, `cpr`). */
export interface CatalogSettingJson {
  name: string;
  title: string;
  min: number;
  max: number;
  required: boolean;
}

/** A board of the hardware catalog (`hardware/catalog/boards.yaml`). */
export interface CatalogBoardJson {
  id: string;
  title: string;
  family: 'esp32' | 'esp32s3' | 'esp32c3' | 'avr' | 'rp2040' | 'stm32';
  /** The simple Arduino API on it: tested in CI, untested, or not at all (its own firmware build). */
  simple_api: 'tested' | 'untested' | 'no';
  /** The hardware setup can write its sketch. */
  sketch: boolean;
  arduino_board: string;
  links: string[];
  can_backends: string[];
  /** False: its pins aren't in the catalog, so they aren't checked (`pins` is empty). */
  pin_checks: boolean;
  /** Default pins per bus: `{spi: {sck, miso, mosi}, twai: {tx, rx}, mcp2515: {cs}}`. */
  defaults: Record<string, Record<string, number>>;
  doc: string | null;
  notes: string | null;
  pins: BoardPinJson[];
}

/** How the computer reaches the board (`usb`, `wifi`). */
export interface CatalogLinkJson {
  id: string;
  title: string;
  notes: string | null;
}

/** A way for the board to drive a CAN bus (`twai`, `mcp2515`). */
export interface CatalogCanBackendJson {
  id: string;
  title: string;
  pins: string[];
  /** The crystals a module may have (MCP2515); empty when there is none. */
  crystals_hz: number[];
  warning: string | null;
  notes: string | null;
  pin_roles: PinRoleJson[];
}

/** A CAN transceiver chip, for its warnings. */
export interface CatalogTransceiverJson {
  id: string;
  title: string;
  /** The CAN back end it goes with. */
  backend: string;
  warning: string | null;
}

/** A motor driver (`odrive_can`, `step_dir`, `pwm_hbridge`). */
export interface CatalogDriverJson {
  id: string;
  title: string;
  /** Its line in the sketch, for people. */
  sketch: string;
  needs_can: boolean;
  /** The `motor.type` + `encoder.type` pairs it reports. */
  variants: { motor: string; encoder: string }[];
  pins: string[];
  settings: CatalogSettingJson[];
  notes: string | null;
  pin_roles: PinRoleJson[];
}

/** An encoder (`odrive`, `step_count`, `quadrature`). */
export interface CatalogEncoderJson {
  id: string;
  title: string;
  sketch: string | null;
  pins: string[];
  settings: CatalogSettingJson[];
  pin_roles: PinRoleJson[];
}

/** The boards, links, CAN back ends, drivers and encoders the hardware setup offers (P6-T9). */
export interface HardwareCatalogJson {
  boards: CatalogBoardJson[];
  links: CatalogLinkJson[];
  can_backends: CatalogCanBackendJson[];
  /** CAN bit rates, bit/s. */
  bitrates: number[];
  transceivers: CatalogTransceiverJson[];
  drivers: CatalogDriverJson[];
  encoders: CatalogEncoderJson[];
}

/** A problem of a hardware profile: a pin used twice, one that can't do the job, a missing setting. */
export interface PinProblem {
  /** `error` stops saving and the sketch; `warning` and `info` don't. */
  level: 'error' | 'warning' | 'info';
  /** Where in the profile: `devices[0].board.can.pins.cs`, `mapping.shoulder.gear_ratio`; `""`: the whole profile. */
  path: string;
  pin: number | null;
  message: string;
}

/** A generated Arduino sketch (ADR-0015), ready to save, and the profile's warnings. */
export interface SketchJson {
  filename: string;
  text: string;
  problems: PinProblem[];
}

/** The reply to saving a hardware profile (`PUT /api/editor/profiles/{name}`). */
export interface SavedProfileJson {
  name: string;
  /** Where it was written, on the computer running the backend. */
  file: string;
  /** Warnings and notes only (a profile with an error isn't saved). */
  problems: PinProblem[];
}

// ---------------------------------------------------------------------------
// WebSocket API (docs/WEBSOCKET_API.md): Phase 1.5 Step 5, hardware in Phase 2 (P2-T6),
// motion on hardware in Phase 3 (P3-T8).
//
// Mirrors backend/src/robotic_simulator/api/schemas.py. Both sides are tested
// against backend/tests/contract/ws_examples.json, so change them together.
// SI units (m, rad, s), Z-up; joint vectors follow the robot's `joint_order`.
// ---------------------------------------------------------------------------

export const API_VERSION = 1;

export type Vec3 = Vec3Tuple;
export type Mode = 'simulation' | 'hardware';
export type ErrorCode =
  | 'BAD_MESSAGE'
  | 'UNSUPPORTED_VERSION'
  | 'NO_ROBOT'
  | 'ROBOT_NOT_FOUND'
  | 'ROBOT_INVALID'
  | 'IK_UNAVAILABLE'
  | 'OUT_OF_LIMITS'
  | 'COLLISION'
  | 'HW_NOT_CONNECTED'
  | 'HW_BUSY'
  | 'HW_FAULT'
  | 'HW_TIMEOUT'
  | 'HW_NOT_READY'
  /** `hw.enable`: a mapped joint isn't homed yet (`details`: the joints); press *Set zero here*. */
  | 'HW_NOT_HOMED'
  /** The device can't do it (its `CAPABILITIES`); nothing was sent to it. */
  | 'NOT_SUPPORTED'
  /** Not available in this version yet (a request whose handler hasn't landed). */
  | 'NOT_AVAILABLE'
  /** `hw.gains`: a gain over 10x its current value; send it again with `confirm: true`. */
  | 'CONFIRM_NEEDED'
  | 'INTERNAL_ERROR';

interface WsRequestBase {
  v: typeof API_VERSION;
  /** Set it to get a reply carrying the same value in `re`. */
  id?: string;
}

interface WsReplyBase {
  v: typeof API_VERSION;
  /** The `id` of the request this answers. */
  re?: string;
}

// ---- Client -> server -----------------------------------------------------

export interface SessionHello extends WsRequestBase {
  type: 'session.hello';
  client: string;
  version: string;
}

export interface SessionLoadRobot extends WsRequestBase {
  type: 'session.load_robot';
  name: string;
}

export interface SessionSetMode extends WsRequestBase {
  type: 'session.set_mode';
  mode: Mode;
}

/**
 * Move to `q`; clamped to the joint limits in simulation. Answered by `state`.
 * In hardware mode the motors must be enabled, and a target outside the limits
 * (`OUT_OF_LIMITS`) or that collides (`COLLISION`) is refused: nothing is sent.
 */
export interface JointsCommand extends WsRequestBase {
  type: 'joints.command';
  q: number[];
}

export interface JointsHome extends WsRequestBase {
  type: 'joints.home';
}

export interface IkSolve extends WsRequestBase {
  type: 'ik.solve';
  /** End effector; the robot's first one when absent. */
  ee?: string;
  /** `rpy`: tool orientation, only for robots with `ik.orientation: full`. */
  target: { xyz: Vec3; rpy?: Vec3 };
  /** Also move the robot to the solution (default true). */
  apply?: boolean;
}

/** Forward kinematics at `q`, without moving the robot. */
export interface FkCompute extends WsRequestBase {
  type: 'fk.compute';
  q: number[];
}

// ---- Client -> server: hardware (WEBSOCKET_API.md §5) ---------------------

export interface HwPortsList extends WsRequestBase {
  type: 'hw.ports.list';
}

export interface HwConnect extends WsRequestBase {
  type: 'hw.connect';
  transport: 'serial' | 'tcp' | 'fake';
  /** `serial`: the port to open, from `hw.ports` (a string). `tcp`: the TCP port, 1-65535 (default 5757). */
  port?: string | number;
  /** `serial`: default 921600. */
  baud?: number;
  /** `tcp` (required): the device's name or IP address (IPv4 or IPv6), no `http://`, port or path. */
  host?: string;
  /** `fake`: simulated channels, 1-7 (default 2). */
  channels?: number;
}

export interface HwDisconnect extends WsRequestBase {
  type: 'hw.disconnect';
  device: string;
}

/** Map a joint to a device channel; leave out `device` and `channel` to unmap it. */
export interface HwMap extends WsRequestBase {
  type: 'hw.map';
  joint: string;
  device?: string;
  channel?: number;
  /** Actuator turns per joint turn (m per m for prismatic joints). Default 1. */
  gear_ratio?: number;
  direction?: 1 | -1;
  /** rad (m): `actuator = (joint + zero_offset) · direction · gear_ratio`. Default 0. */
  zero_offset?: number;
}

/**
 * Configure and enable every mapped channel (hardware mode). Answered by
 * `hw.motion` with the speed cap at 25 %; refused with `HW_NOT_READY`
 * (unmapped joints, no position telemetry, ...) or `HW_FAULT` (a latched fault).
 */
export interface HwEnable extends WsRequestBase {
  type: 'hw.enable';
}

/** Disable every mapped channel. Answered by `hw.motion`. */
export interface HwDisable extends WsRequestBase {
  type: 'hw.disable';
}

/** The speed cap, a fraction of each joint's velocity limit: 0.05-1. Enabled only. */
export interface HwSpeed extends WsRequestBase {
  type: 'hw.speed';
  fraction: number;
}

/** The joint's current position reads `value` from now on (rad or m, default 0). Motors disabled. */
export interface HwSetZero extends WsRequestBase {
  type: 'hw.set_zero';
  joint: string;
  value?: number;
}

// ---- Control and analysis (Phase 5, docs/WEBSOCKET_API.md §5) ----

/** A telemetry field, or `target` (`pos + err`, the device's setpoint). */
export type SeriesName = 'pos' | 'vel' | 'cur' | 'err' | 'out' | 'target';
export type FilterKind = 'low_pass' | 'kalman';
export type ModelKind = 'fopdt' | 'dc_motor';

/** Set a device's telemetry rate (≤ its `max_telemetry_hz`); answered by `hw.device`. The browser still gets ≤ 100 Hz. */
export interface HwTelemetryRate extends WsRequestBase {
  type: 'hw.telemetry_rate';
  device: string;
  hz: number;
}

/**
 * Change a mapped joint's gains, motors on or off (ADR-0011). Names from its
 * channel's `gains`; values ≥ 0. Over 10x the current value needs `confirm`.
 */
export interface HwGains extends WsRequestBase {
  type: 'hw.gains';
  joint: string;
  gains: Record<string, number>;
  confirm?: boolean;
}

/** Record every mapped joint's telemetry (ADR-0012); stops by itself after `seconds` (≤ 60, default 60). */
export interface HwRecordStart extends WsRequestBase {
  type: 'hw.record.start';
  seconds?: number;
}

export interface HwRecordStop extends WsRequestBase {
  type: 'hw.record.stop';
}

/** A step test (ADR-0013): `hw.jog` by `delta` (same checks), recorded until it settles, then measured. */
export interface HwStep extends WsRequestBase {
  type: 'hw.step';
  joint: string;
  delta: number;
}

/** `low_pass`: params `{cutoff_hz, zero_phase?}`; `kalman`: `{q, r?}`. */
export interface AnalysisFilter extends WsRequestBase {
  type: 'analysis.filter';
  recording: string;
  joint: string;
  field: SeriesName;
  kind: FilterKind;
  params?: Record<string, number | boolean>;
}

/** Fit a plant model (ADR-0012): `fopdt` on velocity, `dc_motor` on position. */
export interface AnalysisSysid extends WsRequestBase {
  type: 'analysis.sysid';
  recording: string;
  joint: string;
  model: ModelKind;
}

/** Safe stop: accepted from every tab, handled ahead of anything queued. */
export interface HwStop extends WsRequestBase {
  type: 'hw.stop';
  /** Default: every connected device. */
  device?: string;
}

export interface HwClearFault extends WsRequestBase {
  type: 'hw.clear_fault';
  device: string;
  /** Default: every channel. */
  channel?: number;
}

/**
 * Move one joint by `delta` from its last command: at most 5° (0.0873 rad) or
 * 5 mm (0.005 m), else `BAD_MESSAGE`. Hardware mode, motors enabled. Answered
 * by `state` (with `re`).
 */
export interface HwJog extends WsRequestBase {
  type: 'hw.jog';
  joint: string;
  delta: number;
}

export type ClientMessage =
  | SessionHello
  | SessionLoadRobot
  | SessionSetMode
  | JointsCommand
  | JointsHome
  | IkSolve
  | FkCompute
  | HwPortsList
  | HwConnect
  | HwDisconnect
  | HwMap
  | HwEnable
  | HwDisable
  | HwStop
  | HwClearFault
  | HwJog
  | HwSpeed
  | HwSetZero
  | HwTelemetryRate
  | HwGains
  | HwRecordStart
  | HwRecordStop
  | HwStep
  | AnalysisFilter
  | AnalysisSysid;

// ---- Server -> client -----------------------------------------------------

export interface SessionWelcome extends WsReplyBase {
  type: 'session.welcome';
  session_id: string;
  api_versions: number[];
}

export interface SessionRobotLoaded extends WsReplyBase {
  type: 'session.robot_loaded';
  name: string;
  joint_order: string[];
  home: number[];
  end_effectors: string[];
}

export interface SessionModeMessage extends WsReplyBase {
  type: 'session.mode';
  mode: Mode;
}

/** Sent on every change, at 60 Hz while the joints move, and at 30 Hz all the time in hardware mode. */
export interface StateMessage extends WsReplyBase {
  type: 'state';
  /** Seconds since the session started. */
  t: number;
  mode: Mode;
  source: 'simulated' | 'hardware';
  /** Current position (measured, in hardware mode). */
  q: number[];
  qd: number[];
  /** Last commanded position (the ghost robot, in hardware mode). */
  q_cmd: number[];
  /** World position of each end effector at `q`. */
  ee: Record<string, Vec3>;
  /** The backend interference check at `q`: part names, `"floor"` for the floor. */
  collision?: { ok: boolean; pairs: [string, string][] };
  /** Hardware mode only: the motors are enabled and motion is accepted. */
  enabled?: boolean;
  /** Hardware mode only: the speed cap, a fraction of the joint velocity limits. */
  speed?: number;
  /** `source: 'hardware'` only: no recent telemetry, so `q` is the last known. */
  stale?: boolean;
}

export interface IkResult extends WsReplyBase {
  type: 'ik.result';
  /** False when no solution is within tolerance; `q` is then the closest pose. */
  ok: boolean;
  ee: string;
  q: number[];
  requested: Vec3;
  /** `requested` after workspace projection. */
  target: Vec3;
  clamped: boolean;
  error_m: number;
  tilt_rad: number;
  iterations: number;
  solver: string;
  ms: number;
}

export interface FkResult extends WsReplyBase {
  type: 'fk.result';
  /** Link name -> world transform: 16 numbers, row-major 4x4. */
  links: Record<string, number[]>;
  /** End effector name -> world transform: 16 numbers, row-major 4x4. */
  ee: Record<string, number[]>;
}

/** `COLLISION` on the way to a target (WEBSOCKET_API.md §6). */
export interface CollisionDetails {
  /** The parts that would touch; `"floor"` for the floor. */
  pairs: [string, string][];
  /** How far along the move the first contact is, 0 (start) to 1 (target). */
  at: number;
}

/**
 * `CONFIRM_NEEDED` (WEBSOCKET_API.md §6): each gain held back, its value now
 * and the one asked for. `current` is null when the backend doesn't know it
 * (the device's own default, never sent by the backend).
 */
export interface ConfirmDetails {
  gains: Record<string, { current: number | null; requested: number }>;
}

/** Usually plain lines; some codes carry structure instead (WEBSOCKET_API.md §6). */
export type ErrorDetails = string[] | CollisionDetails | ConfirmDetails | Record<string, unknown>;

export interface ErrorMessage extends WsReplyBase {
  type: 'error';
  code: ErrorCode;
  message: string;
  hint?: string;
  details?: ErrorDetails;
}

/**
 * `details` as plain lines, whatever their shape: a list stays as it is;
 * `{pairs, at}` reads `"upper_arm and floor"`, `"at 0.42"`; `{gains}` reads
 * `"kp: 2.5 → 40"` (`"kp: unknown → 40"`); other keys read `"key: value"`.
 */
export function detailLines(details: ErrorDetails | undefined): string[] {
  if (details === undefined) return [];
  if (Array.isArray(details)) return [...details];
  const lines: string[] = [];
  for (const [key, value] of Object.entries(details)) {
    if (key === 'pairs' && Array.isArray(value)) {
      for (const pair of value) lines.push(Array.isArray(pair) ? pair.join(' and ') : String(pair));
    } else if (key === 'at' && typeof value === 'number') {
      lines.push(`at ${Number(value.toPrecision(4))}`);
    } else if (key === 'gains' && typeof value === 'object' && value !== null && !Array.isArray(value)) {
      for (const [name, change] of Object.entries(value as ConfirmDetails['gains'])) {
        lines.push(`${name}: ${change.current ?? 'unknown'} → ${change.requested}`);
      }
    } else {
      lines.push(`${key}: ${typeof value === 'string' ? value : JSON.stringify(value)}`);
    }
  }
  return lines;
}

// ---- Server -> client: hardware (WEBSOCKET_API.md §5) ---------------------

export interface PortEntry {
  port: string;
  description: string;
  vid_pid?: string;
  manufacturer?: string;
  serial_number?: string;
  /** A board guess from the USB ID, for display only. */
  hint?: string;
}

export interface HwPorts extends WsReplyBase {
  type: 'hw.ports';
  ports: PortEntry[];
}

/** From the device's `HELLO_ACK`. */
export interface DeviceInfoJson {
  device: string;
  board: string;
  fw: string;
  protocol: number;
  uid: string;
  channels: number;
}

/** From the device's `CAPABILITIES`. */
export interface CapabilitiesJson {
  watchdog_ms: number;
  max_telemetry_hz: number;
  features: string[];
  channels: {
    ch: number;
    motor: string[];
    encoder: string[];
    control: string[];
    telemetry: string[];
    max_rate_hz: number;
    /** The names `hw.gains` takes for this channel; absent: not tunable while it runs. */
    gains?: string[];
  }[];
}

/** Who controls a device, seen from this tab. Every tab can STOP it. */
export type DeviceControl = 'you' | 'other' | 'none';

/** A device's state: sent on connect, disconnect and every change of control or faults. */
export interface HwDevice extends WsReplyBase {
  type: 'hw.device';
  device: string;
  status: 'connected' | 'disconnected';
  /** E.g. `{kind: 'serial', port, baud}`. */
  transport: Record<string, unknown>;
  info?: DeviceInfoJson;
  capabilities?: CapabilitiesJson;
  control: DeviceControl;
  /** Latched until `hw.clear_fault`; no `channel` means the whole device. */
  faults: { channel?: number; code: string }[];
  /** The fields in each `hw.telemetry` channel; empty when telemetry is off. */
  telemetry: string[];
  /** The device's telemetry rate (Phase 5; the reply to `hw.telemetry_rate`). */
  telemetry_hz?: number;
  /** Why it disconnected. */
  reason?: string;
}

export interface JointMapping {
  joint: string;
  device: string;
  channel: number;
  gear_ratio: number;
  direction: 1 | -1;
  zero_offset: number;
}

/** This tab's joint-to-channel mapping, after every change. */
export interface HwMapping extends WsReplyBase {
  type: 'hw.mapping';
  joints: JointMapping[];
}

/**
 * Whether this tab may move the hardware, and its speed cap: the reply to
 * `hw.enable`, `hw.disable` and `hw.speed`, and sent on its own when motion
 * ends (a fault, leaving hardware mode, the device going away).
 */
export interface HwMotion extends WsReplyBase {
  type: 'hw.motion';
  enabled: boolean;
  /** Fraction of each joint's velocity limit, 0.05-1. */
  speed: number;
}

/** The reply to `hw.set_zero`: the channel now reads `actuator` (the joint reads `value`). */
export interface HwZeroed extends WsReplyBase {
  type: 'hw.zeroed';
  joint: string;
  device: string;
  channel: number;
  /** rad or m. */
  value: number;
  /** The `SET_ZERO` position sent to the channel, actuator units. */
  actuator: number;
}

/** The reply to `hw.stop`: the devices that acknowledged it. */
export interface HwStopped extends WsReplyBase {
  type: 'hw.stopped';
  devices: string[];
}

export type LinkHealth = 'ok' | 'degraded' | 'lost';

/** Link health: on every change and every second. */
export interface HwStatus extends WsReplyBase {
  type: 'hw.status';
  device: string;
  link: LinkHealth;
  rtt_ms?: number;
}

export interface HwFault extends WsReplyBase {
  type: 'hw.fault';
  device: string;
  /** Absent: the whole device. */
  channel?: number;
  code: string;
  message: string;
}

export interface TelemetryChannel {
  pos?: number;
  vel?: number;
  cur?: number;
  err?: number;
  /** Controller output. */
  out?: number;
}

/** One telemetry frame. At most 100 per second per device reach the browser (newest wins). */
export interface HwTelemetry extends WsReplyBase {
  type: 'hw.telemetry';
  device: string;
  /** Device clock, seconds. */
  t: number;
  /** One per channel, in channel order, with the fields `hw.device` lists. */
  channels: TelemetryChannel[];
}

// ---- Control and analysis replies (Phase 5) ----

/** One signal over time, at most 2,000 points. */
export interface SeriesJson {
  name: string;
  unit: string;
  /** Seconds, recording time. */
  t: number[];
  y: number[];
}

/** Times in s from the step's start, values SI. Absent: didn't happen (never settled, ...). */
export interface StepMetricsJson {
  initial: number;
  target: number;
  rise_time?: number;
  /** % of the step size. */
  overshoot: number;
  peak_time?: number;
  settling_time?: number;
  steady_state_error: number;
  band: number;
}

export interface TrackingErrorJson {
  rms: number;
  max_abs: number;
  mean_abs: number;
  samples: number;
}

export interface RecordingJson {
  id: string;
  joints: string[];
  fields: string[];
  /** Length so far, s. */
  seconds: number;
  frames: number;
  /** True while it is still recording. */
  recording: boolean;
  /** `/api/recordings/{id}.csv`. */
  csv: string;
}

/** The reply to `hw.gains`: every gain of the channel whose value the backend knows (it sent it), after the change. */
export interface HwGainsApplied extends WsReplyBase {
  type: 'hw.gains';
  joint: string;
  device: string;
  channel: number;
  gains: Record<string, number>;
}

/** The reply to `hw.record.start` / `hw.record.stop`; also sent when a recording stops by itself. */
export interface HwRecording extends WsReplyBase {
  type: 'hw.recording';
  recording: RecordingJson;
}

export interface HwStepResult extends WsReplyBase {
  type: 'hw.step_result';
  joint: string;
  recording: RecordingJson;
  metrics: StepMetricsJson;
  tracking: TrackingErrorJson;
  /** `target` (the commanded ramp), `pos`, and `err` when streamed. */
  series: SeriesJson[];
}

export interface AnalysisSeries extends WsReplyBase {
  type: 'analysis.series';
  recording: string;
  joint: string;
  field: SeriesName;
  kind: FilterKind;
  /** The filtered signal; for `kalman` also its velocity estimate. */
  series: SeriesJson[];
}

export interface AnalysisModel extends WsReplyBase {
  type: 'analysis.model';
  recording: string;
  joint: string;
  model: ModelKind;
  params: Record<string, number>;
  units: Record<string, string>;
  r2: number;
  /** The data and the model's response, for an overlay. */
  series: SeriesJson[];
}

export type ServerMessage =
  | SessionWelcome
  | SessionRobotLoaded
  | SessionModeMessage
  | StateMessage
  | IkResult
  | FkResult
  | ErrorMessage
  | HwPorts
  | HwDevice
  | HwMapping
  | HwMotion
  | HwZeroed
  | HwStopped
  | HwStatus
  | HwFault
  | HwTelemetry
  | HwGainsApplied
  | HwRecording
  | HwStepResult
  | AnalysisSeries
  | AnalysisModel;

/** The reply each request type expects (others are answered by `state`). */
export interface ReplyMap {
  'session.hello': SessionWelcome;
  'session.load_robot': SessionRobotLoaded;
  'session.set_mode': SessionModeMessage;
  'ik.solve': IkResult;
  'fk.compute': FkResult;
  'hw.ports.list': HwPorts;
  'hw.connect': HwDevice;
  'hw.disconnect': HwDevice;
  'hw.clear_fault': HwDevice;
  'hw.map': HwMapping;
  'hw.stop': HwStopped;
  'hw.enable': HwMotion;
  'hw.disable': HwMotion;
  'hw.speed': HwMotion;
  'hw.jog': StateMessage;
  'hw.set_zero': HwZeroed;
  'hw.telemetry_rate': HwDevice;
  'hw.gains': HwGainsApplied;
  'hw.record.start': HwRecording;
  'hw.record.stop': HwRecording;
  'hw.step': HwStepResult;
  'analysis.filter': AnalysisSeries;
  'analysis.sysid': AnalysisModel;
}
export type RequestType = keyof ReplyMap;

// A Record over the union makes the compiler check that these lists are
// complete and have no extras.
const CLIENT_TYPES: Record<ClientMessage['type'], true> = {
  'session.hello': true,
  'session.load_robot': true,
  'session.set_mode': true,
  'joints.command': true,
  'joints.home': true,
  'ik.solve': true,
  'fk.compute': true,
  'hw.ports.list': true,
  'hw.connect': true,
  'hw.disconnect': true,
  'hw.map': true,
  'hw.enable': true,
  'hw.disable': true,
  'hw.stop': true,
  'hw.clear_fault': true,
  'hw.jog': true,
  'hw.speed': true,
  'hw.set_zero': true,
  'hw.telemetry_rate': true,
  'hw.gains': true,
  'hw.record.start': true,
  'hw.record.stop': true,
  'hw.step': true,
  'analysis.filter': true,
  'analysis.sysid': true,
};
const SERVER_TYPES: Record<ServerMessage['type'], true> = {
  'session.welcome': true,
  'session.robot_loaded': true,
  'session.mode': true,
  state: true,
  'ik.result': true,
  'fk.result': true,
  error: true,
  'hw.ports': true,
  'hw.device': true,
  'hw.mapping': true,
  'hw.motion': true,
  'hw.zeroed': true,
  'hw.stopped': true,
  'hw.status': true,
  'hw.fault': true,
  'hw.telemetry': true,
  'hw.gains': true,
  'hw.recording': true,
  'hw.step_result': true,
  'analysis.series': true,
  'analysis.model': true,
};
export const CLIENT_MESSAGE_TYPES = Object.keys(CLIENT_TYPES) as ClientMessage['type'][];
export const SERVER_MESSAGE_TYPES = Object.keys(SERVER_TYPES) as ServerMessage['type'][];

/** Envelope check for incoming data: an object with `v: 1` and a known server `type`. */
export function isServerMessage(data: unknown): data is ServerMessage {
  if (typeof data !== 'object' || data === null) return false;
  const { v, type } = data as { v?: unknown; type?: unknown };
  return v === API_VERSION && typeof type === 'string' && Object.hasOwn(SERVER_TYPES, type);
}
