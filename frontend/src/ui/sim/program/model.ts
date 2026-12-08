/**
 * A motion program as the panel edits it (`program/0.1`, ADR-0030): a list of
 * waypoints, each a joint pose (SI, the robot's `joint_order`) and how to get
 * there. Pure functions, no DOM (tests/unit/program.test.ts). The backend
 * plans, checks and plays it (`program.check`, `program.run`).
 */
import type { MotionProfile, MoveKind, ProgramJson, WaypointJson } from '../../../api/messages';

export const PROGRAM_SCHEMA = 'program/0.1';
export const MOVES: readonly MoveKind[] = ['joint', 'linear'];
export const PROFILES: readonly MotionProfile[] = ['trapezoid', 'quintic'];
/** Dwell limits, s (the schema's). */
export const DWELL_MAX = 60;
/** Speed, percent of the joints' limits. */
export const SPEED_MIN_PCT = 1;
export const SPEED_MAX_PCT = 100;

/** A waypoint with every field filled in. */
export interface Waypoint {
  name: string;
  q: number[];
  move: MoveKind;
  /** Fraction of the velocity and acceleration limits, (0, 1]. */
  speed: number;
  /** s, 0-60. */
  dwell: number;
  profile: MotionProfile;
}

export const DEFAULTS = { move: 'joint', speed: 0.5, dwell: 0, profile: 'trapezoid' } as const satisfies Omit<
  Waypoint,
  'name' | 'q'
>;

/** The next free name `P<n>`. */
export function nextName(list: readonly Waypoint[]): string {
  let n = 0;
  for (const w of list) {
    const m = /^P(\d+)$/.exec(w.name);
    if (m) n = Math.max(n, Number(m[1]));
  }
  return `P${Math.max(n, list.length) + 1}`;
}

/** `list` with a waypoint at `q` added at the end, its settings copied from the last one. */
export function addWaypoint(list: readonly Waypoint[], q: readonly number[]): Waypoint[] {
  const last = list[list.length - 1];
  const base = last ? { move: last.move, speed: last.speed, dwell: last.dwell, profile: last.profile } : DEFAULTS;
  return [...list, { ...base, name: nextName(list), q: [...q] }];
}

/** `list` with waypoint `i` moved by `by` (−1 up, +1 down); unchanged at either end. */
export function moveWaypoint(list: readonly Waypoint[], i: number, by: -1 | 1): Waypoint[] {
  const j = i + by;
  if (i < 0 || i >= list.length || j < 0 || j >= list.length) return [...list];
  const out = [...list];
  [out[i], out[j]] = [out[j]!, out[i]!];
  return out;
}

export function removeWaypoint(list: readonly Waypoint[], i: number): Waypoint[] {
  return list.filter((_, k) => k !== i);
}

/** `list` with waypoint `i` changed; values out of range are brought in. */
export function updateWaypoint(list: readonly Waypoint[], i: number, patch: Partial<Waypoint>): Waypoint[] {
  return list.map((w, k) => {
    if (k !== i) return w;
    const next = { ...w, ...patch };
    next.speed = clampSpeed(next.speed);
    next.dwell = clampDwell(next.dwell);
    return next;
  });
}

export function clampSpeed(speed: number): number {
  if (!Number.isFinite(speed)) return DEFAULTS.speed;
  return Math.min(SPEED_MAX_PCT, Math.max(SPEED_MIN_PCT, Math.round(speed * 100))) / 100;
}

export function clampDwell(dwell: number): number {
  if (!Number.isFinite(dwell)) return 0;
  return Math.min(DWELL_MAX, Math.max(0, Math.round(dwell * 10) / 10));
}

/** The program as `program/0.1` JSON. */
export function toProgram(
  list: readonly Waypoint[],
  robot: string,
  jointOrder: readonly string[],
  name?: string,
): ProgramJson {
  return {
    schema: PROGRAM_SCHEMA,
    ...(name ? { name } : {}),
    robot,
    joint_order: [...jointOrder],
    waypoints: list.map((w) => ({
      name: w.name,
      q: [...w.q],
      move: w.move,
      speed: w.speed,
      dwell: w.dwell,
      profile: w.profile,
    })),
  };
}

export type ParseResult = { ok: true; name: string | null; waypoints: Waypoint[] } | { ok: false; error: string };

const isNum = (v: unknown): v is number => typeof v === 'number' && Number.isFinite(v);

/**
 * Read a saved program for robot `robot` with joints `jointOrder`. A file for
 * another robot, or with other joints, is refused with a sentence that says why.
 */
export function parseProgram(text: string, robot: string, jointOrder: readonly string[]): ParseResult {
  let data: unknown;
  try {
    data = JSON.parse(text);
  } catch {
    return { ok: false, error: 'This file is not JSON.' };
  }
  if (!data || typeof data !== 'object' || Array.isArray(data)) {
    return { ok: false, error: 'This file is not a program.' };
  }
  const p = data as Partial<Record<keyof ProgramJson, unknown>>;
  if (p.schema !== PROGRAM_SCHEMA) {
    return { ok: false, error: `This file is not a ${PROGRAM_SCHEMA} program (schema: ${String(p.schema)}).` };
  }
  if (p.robot !== robot) {
    return { ok: false, error: `This program is for the robot "${String(p.robot)}". Pick that robot first.` };
  }
  const order = p.joint_order;
  if (!Array.isArray(order) || order.join(',') !== jointOrder.join(',')) {
    return {
      ok: false,
      error: `This program's joints (${Array.isArray(order) ? order.join(', ') : '?'}) are not this robot's (${jointOrder.join(', ')}).`,
    };
  }
  if (!Array.isArray(p.waypoints)) return { ok: false, error: 'This program has no waypoints list.' };
  const waypoints: Waypoint[] = [];
  for (const [i, raw] of (p.waypoints as unknown[]).entries()) {
    const at = `Waypoint ${i + 1}`;
    if (!raw || typeof raw !== 'object') return { ok: false, error: `${at} is not an object.` };
    const w = raw as Partial<Record<keyof WaypointJson, unknown>>;
    if (!Array.isArray(w.q) || w.q.length !== jointOrder.length || !w.q.every(isNum)) {
      return { ok: false, error: `${at} needs ${jointOrder.length} joint values (q).` };
    }
    const move = w.move ?? DEFAULTS.move;
    if (!MOVES.includes(move as MoveKind)) return { ok: false, error: `${at}: unknown move "${String(move)}".` };
    const profile = w.profile ?? DEFAULTS.profile;
    if (!PROFILES.includes(profile as MotionProfile)) {
      return { ok: false, error: `${at}: unknown profile "${String(profile)}".` };
    }
    const speed = w.speed ?? DEFAULTS.speed;
    if (!isNum(speed) || speed <= 0 || speed > 1) return { ok: false, error: `${at}: speed must be above 0 and at most 1.` };
    const dwell = w.dwell ?? DEFAULTS.dwell;
    if (!isNum(dwell) || dwell < 0 || dwell > DWELL_MAX) {
      return { ok: false, error: `${at}: dwell must be 0 to ${DWELL_MAX} s.` };
    }
    waypoints.push({
      name: typeof w.name === 'string' && w.name ? w.name : `P${i + 1}`,
      q: [...(w.q as number[])],
      move: move as MoveKind,
      speed,
      dwell,
      profile: profile as MotionProfile,
    });
  }
  return { ok: true, name: typeof p.name === 'string' ? p.name : null, waypoints };
}

/** `program-<robot>.json`. */
export function programFileName(robot: string): string {
  return `program-${robot.replace(/[^A-Za-z0-9_-]+/g, '_') || 'robot'}.json`;
}
