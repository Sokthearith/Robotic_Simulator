/**
 * Joint units for the tuning panel (P5-T8): the step size typed in the joint's
 * display unit (degrees or mm, ADR-0002) turned into SI, the step limit, and
 * series values in display units. Pure, no DOM (tests/unit/tuningStep.test.ts).
 */
import type { JointJson } from '../../api/messages';
import { displayUnit, fromSi } from '../../robots/description';

/** How one joint's values are shown. */
export interface JointUnits {
  name: string;
  label: string;
  /** SI → display units (e.g. 180/π for degrees). */
  scale: number;
  /** Appended to a number: `°`, `mm`, ` rad`, ` m`. */
  symbol: string;
  /** The unit in words, for labels: `degrees`, `mm`. */
  word: string;
  /** Moves in metres (prismatic) rather than radians. */
  linear: boolean;
}

const SYMBOL: Record<string, string> = { deg: '°', rad: ' rad', mm: 'mm', m: ' m' };
const WORD: Record<string, string> = { deg: 'degrees', rad: 'radians', mm: 'mm', m: 'metres' };

export function jointUnits(joint: JointJson): JointUnits {
  const unit = displayUnit(joint);
  return {
    name: joint.name,
    label: joint.label || joint.name,
    scale: fromSi([joint], [1])[0]!,
    symbol: SYMBOL[unit]!,
    word: WORD[unit]!,
    linear: joint.type === 'prismatic',
  };
}

/** A joint the robot file didn't describe (yet): SI, radians. */
export function fallbackUnits(name: string): JointUnits {
  return { name, label: name, scale: 1, symbol: SYMBOL.rad!, word: WORD.rad!, linear: false };
}

/** The largest step `hw.step` takes, as `hw.jog` (WEBSOCKET_API.md §5): 5° or 5 mm, in SI. */
export const STEP_LIMIT_SI = { angular: 0.0873, linear: 0.005 } as const;

/** The step limit in the joint's display unit (5 for degrees and mm). */
export function stepLimit(u: JointUnits): number {
  const si = u.linear ? STEP_LIMIT_SI.linear : STEP_LIMIT_SI.angular;
  return Number((si * u.scale).toPrecision(3));
}

/** A number for people: at most `digits` decimals, no trailing zeros. */
export function fmtNumber(v: number, digits = 2): string {
  const n = Number(v.toFixed(digits));
  return String(Object.is(n, -0) ? 0 : n);
}

/** A display-unit amount with its symbol: `0.6°`, `1.25mm`. */
export function fmtAmount(display: number, u: JointUnits, digits = 2): string {
  return `${fmtNumber(display, digits)}${u.symbol}`;
}

export type DeltaCheck = { ok: true; si: number; display: number } | { ok: false; error: string };

/** The step size as typed (display units) → SI, or why it can't be used. */
export function parseDelta(text: string, u: JointUnits): DeltaCheck {
  const trimmed = text.trim();
  if (trimmed === '') return { ok: false, error: 'Type a step size first, like 2.' };
  const value = Number(trimmed);
  if (!Number.isFinite(value)) return { ok: false, error: 'The step size must be a number, like 2 or -1.5.' };
  if (value === 0) return { ok: false, error: "A step of 0 doesn't move the joint: type a size like 2." };
  const limit = stepLimit(u);
  if (Math.abs(value) > limit + 1e-9) {
    return {
      ok: false,
      error: `A step test moves at most ${fmtAmount(limit, u)} (like a jog), so nothing was sent. Type a smaller size.`,
    };
  }
  const si = value / u.scale;
  // Rounding a typed 5° can land a hair over the backend's 0.0873 rad: keep it inside.
  const max = u.linear ? STEP_LIMIT_SI.linear : STEP_LIMIT_SI.angular;
  return { ok: true, si: Math.sign(si) * Math.min(Math.abs(si), max), display: value };
}

/**
 * How to draw a series (`{name, unit, t, y}`, SI) for this joint: positions
 * and speeds in display units (`rad` → `°`, `m/s` → `mm/s`); other units
 * (`A`, `1`) as sent.
 */
export function seriesScale(unit: string, u: JointUnits): { scale: number; unit: string } {
  const base = u.linear ? 'm' : 'rad';
  const shown = u.symbol.trim();
  if (unit === base) return { scale: u.scale, unit: shown };
  if (unit === `${base}/s`) return { scale: u.scale, unit: `${shown}/s` };
  return { scale: 1, unit: unit === '1' ? '' : unit };
}
