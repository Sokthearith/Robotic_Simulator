/**
 * Telemetry values, from the channel side to the joint side, and which
 * signals a device's telemetry lets the dock offer (P5-T7). Pure: no DOM.
 *
 * `hw.telemetry` carries what the device measures on each channel, in
 * actuator units (WEBSOCKET_API.md). The dock plots joints, so every value
 * goes through the session's mapping exactly as the backend does it
 * (`hardware/mapping.py`, HARDWARE_ABSTRACTION.md §4):
 *
 *     joint    = actuator / (direction × gear_ratio) − zero_offset   (pos)
 *     joint_d  = actuator_d / (direction × gear_ratio)                (vel, err)
 *
 * `cur` (A) and `out` (the controller output) stay as the device sends them,
 * like the backend's recordings (`analysis/types.py` JointTrace). The target
 * is `pos + err` on the joint side (ADR-0012).
 */
import type { JointMapping, TelemetryChannel } from '../../api/messages';

/** The fields a device can stream, in CSV column order (ADR-0012). */
export const FIELDS = ['pos', 'vel', 'cur', 'err', 'out'] as const;
export type Field = (typeof FIELDS)[number];

/** One telemetry sample of a joint: SI on the joint side; NaN for a field not streamed. */
export interface JointSample {
  pos: number;
  vel: number;
  cur: number;
  err: number;
  out: number;
  /** `pos + err`; NaN unless both are streamed. */
  target: number;
}

type Scaling = Pick<JointMapping, 'gear_ratio' | 'direction' | 'zero_offset'>;

/** `direction × gear_ratio`, as `ChannelMapping.scale` in mapping.py. */
export function mappingScale(m: Scaling): number {
  return m.direction * m.gear_ratio;
}

/** A channel position (actuator units) as the joint position (rad or m). */
export function positionToJoint(actuator: number, m: Scaling): number {
  return actuator / mappingScale(m) - m.zero_offset;
}

/** A channel rate or difference (velocity, following error) on the joint side: no offset. */
export function differenceToJoint(actuator: number, m: Scaling): number {
  return actuator / mappingScale(m);
}

function num(v: number | undefined): number {
  return typeof v === 'number' && Number.isFinite(v) ? v : Number.NaN;
}

/** A `hw.telemetry` channel entry as a joint sample (SI, joint side). */
export function channelToJoint(ch: TelemetryChannel, m: Scaling): JointSample {
  const pos = Number.isNaN(num(ch.pos)) ? Number.NaN : positionToJoint(num(ch.pos), m);
  const vel = Number.isNaN(num(ch.vel)) ? Number.NaN : differenceToJoint(num(ch.vel), m);
  const err = Number.isNaN(num(ch.err)) ? Number.NaN : differenceToJoint(num(ch.err), m);
  return { pos, vel, cur: num(ch.cur), err, out: num(ch.out), target: pos + err };
}

/** A signal the dock can draw. `target` and `err` come from the streamed `err`. */
export type Signal = 'pos' | 'target' | 'err' | 'vel' | 'cur' | 'out';

/** Signals drawn on their own small chart, chosen by the user (`pos`, `target` and `err` always show). */
export const EXTRA_SIGNALS = ['vel', 'cur', 'out'] as const;
export type ExtraSignal = (typeof EXTRA_SIGNALS)[number];

export interface Offer {
  /** What can be drawn, in drawing order. */
  signals: Signal[];
  /** Why something is missing, in plain words (shown under the controls). */
  notes: string[];
}

/** What the dock offers for a device that streams `streamed` (`hw.device` `telemetry`). */
export function offeredSignals(streamed: readonly string[]): Offer {
  const has = (f: Field) => streamed.includes(f);
  const signals: Signal[] = [];
  const notes: string[] = [];
  if (has('pos')) signals.push('pos');
  else notes.push("This device doesn't send its position, so there is no position line.");
  if (has('err')) {
    if (has('pos')) signals.push('target');
    signals.push('err');
  } else {
    notes.push("This device doesn't send the tracking error, so there is no target line and no error chart.");
  }
  for (const f of EXTRA_SIGNALS) if (has(f)) signals.push(f);
  return { signals, notes };
}
