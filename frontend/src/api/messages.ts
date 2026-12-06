/**
 * Message types shared with the backend. This is the only place they are
 * defined on the frontend (CLAUDE.md conventions).
 *
 * The first part mirrors the v4 REST API unchanged (Phase 1.5 Step 1), including its
 * Y-up frame and mixed UI units (`q_ui` in degrees / mm). Step 2 moves to the
 * robot description and SI units; the WebSocket types at the end (Step 5) replace
 * the REST ones once the app has moved over (docs/WEBSOCKET_API.md).
 */

export interface JointLimit {
  name: string;
  min: number;
  max: number;
  /** Display unit of `min` / `max` / `q_ui`: "°" or "mm". */
  unit: string;
}

export interface LegacyRobotConfigBase {
  name: string;
  joints: JointLimit[];
  /** Home pose in UI units (degrees / mm). */
  home: number[];
  /** IK target slider ranges, metres, v4 Y-up world. */
  workspace: { x: [number, number]; y: [number, number]; z: [number, number] };
  default_target: [number, number, number];
}

export interface ArticulatedConfig extends LegacyRobotConfigBase {
  L_base: number;
  L_boom: number;
  L_forearm: number;
  L_tool: number;
  keepout_radius: number;
  keepout_height: number;
  floor_clearance: number;
}

export interface ScaraConfig extends LegacyRobotConfigBase {
  L1: number;
  L2: number;
  column_top: number;
  link1_y: number;
  link1_t: number;
  link2_y: number;
  link2_t: number;
  nut_bottom: number;
  nut_top: number;
  shaft_len: number;
  flange_y0: number;
  tool_len: number;
}

/** `GET /api/config` */
export interface LegacyConfig {
  articulated: ArticulatedConfig;
  scara: ScaraConfig;
}

export type RobotType = keyof LegacyConfig;
export const ROBOT_TYPES: readonly RobotType[] = ['articulated', 'scara'];

export interface Vec3Json {
  x: number;
  y: number;
  z: number;
}

/** `POST /api/ik` request body. */
export interface IkRequest extends Vec3Json {
  robot_type: RobotType;
}

/** `POST /api/fk` request body; `q` in UI units (degrees / mm). */
export interface FkRequest {
  robot_type: RobotType;
  q: number[];
}

/** Response of both `POST /api/ik` and `POST /api/fk`. */
export interface SolverResult {
  robot_type: RobotType;
  q_ui: number[];
  q_deg: number[];
  q_raw: number[];
  ee_pos: Vec3Json;
  target_pos: Vec3Json;
  requested_pos: Vec3Json;
  clamped: boolean;
  offset_mm: number;
  nodes: Vec3Json[];
  error_mm: number;
  tool_tilt_deg: number;
}

// ---------------------------------------------------------------------------
// WebSocket API (docs/WEBSOCKET_API.md), Phase 1.5 Step 5.
//
// Mirrors backend/src/robotic_simulator/api/schemas.py. Both sides are tested
// against backend/tests/contract/ws_examples.json, so change them together.
// SI units (m, rad, s), Z-up; joint vectors follow the robot's `joint_order`.
// ---------------------------------------------------------------------------

export const API_VERSION = 1;

export type Vec3 = [number, number, number];
export type Mode = 'simulation' | 'hardware';
export type ErrorCode =
  | 'BAD_MESSAGE'
  | 'UNSUPPORTED_VERSION'
  | 'NO_ROBOT'
  | 'ROBOT_NOT_FOUND'
  | 'ROBOT_INVALID'
  | 'IK_UNAVAILABLE'
  | 'LIMIT_VIOLATION'
  | 'COLLISION'
  | 'HW_NOT_CONNECTED'
  | 'HW_BUSY'
  | 'HW_FAULT'
  | 'HW_TIMEOUT'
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

/** Move to `q`; clamped to the joint limits in simulation. Answered by `state`. */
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

export type ClientMessage =
  | SessionHello
  | SessionLoadRobot
  | SessionSetMode
  | JointsCommand
  | JointsHome
  | IkSolve
  | FkCompute;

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

/** Sent on every change, and at 60 Hz while the joints move. */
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
  /** 📋 Phase 2: backend collision checks. Absent until then. */
  collision?: { ok: boolean; pairs: [string, string][] };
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

export interface ErrorMessage extends WsReplyBase {
  type: 'error';
  code: ErrorCode;
  message: string;
  hint?: string;
  details?: string[];
}

export type ServerMessage =
  | SessionWelcome
  | SessionRobotLoaded
  | SessionModeMessage
  | StateMessage
  | IkResult
  | FkResult
  | ErrorMessage;

/** The reply each request type expects (others are answered by `state`). */
export interface ReplyMap {
  'session.hello': SessionWelcome;
  'session.load_robot': SessionRobotLoaded;
  'session.set_mode': SessionModeMessage;
  'ik.solve': IkResult;
  'fk.compute': FkResult;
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
};
const SERVER_TYPES: Record<ServerMessage['type'], true> = {
  'session.welcome': true,
  'session.robot_loaded': true,
  'session.mode': true,
  state: true,
  'ik.result': true,
  'fk.result': true,
  error: true,
};
export const CLIENT_MESSAGE_TYPES = Object.keys(CLIENT_TYPES) as ClientMessage['type'][];
export const SERVER_MESSAGE_TYPES = Object.keys(SERVER_TYPES) as ServerMessage['type'][];

/** Envelope check for incoming data: an object with `v: 1` and a known server `type`. */
export function isServerMessage(data: unknown): data is ServerMessage {
  if (typeof data !== 'object' || data === null) return false;
  const { v, type } = data as { v?: unknown; type?: unknown };
  return v === API_VERSION && typeof type === 'string' && Object.hasOwn(SERVER_TYPES, type);
}
