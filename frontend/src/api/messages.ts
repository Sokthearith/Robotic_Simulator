/**
 * Message types shared with the backend. This is the only place they are
 * defined on the frontend (CLAUDE.md conventions).
 *
 * Phase 1.5 Step 1: these mirror the v4 REST API unchanged, including its
 * Y-up frame and mixed UI units (`q_ui` in degrees / mm). Step 2 moves to the
 * robot description and SI units; Step 5 replaces REST with the WebSocket
 * messages in docs/WEBSOCKET_API.md.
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
