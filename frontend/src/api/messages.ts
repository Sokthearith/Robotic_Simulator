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
  | (ShapeBase & { shape: 'mesh'; params: Record<string, unknown> });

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
}

// ---------------------------------------------------------------------------
// WebSocket API (docs/WEBSOCKET_API.md), Phase 1.5 Step 5.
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
