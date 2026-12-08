/**
 * The PID part of the tuning panel, without the DOM (P5-T8, ADR-0011):
 * which mapped joints can be tuned, the gain fields from the channel's
 * `gains` capability, local validation, and the `CONFIRM_NEEDED` dialog text.
 *
 * Gain names always come from `CAPABILITIES` (a channel's `gains`); this
 * file names no gain, board or driver (CLAUDE.md, Phase 5 plan Step 5).
 */
import type { ConfirmDetails, DeviceControl, ErrorDetails, HwDevice, JointMapping } from '../../api/messages';
import { fmtNumber } from './units';

/** A mapped joint on a connected device: what the panel can do with it. */
export interface TuneTarget {
  joint: string;
  device: string;
  channel: number;
  control: DeviceControl;
  /** The device lists `pid_tuning` in its `features`. */
  pidTuning: boolean;
  /** The channel's `gains` (the names `hw.gains` takes); empty when it lists none. */
  gains: string[];
  /** The device streams `pos` (a step test and recordings need it). */
  streamsPos: boolean;
}

/** Every mapped joint whose device is connected, in the robot's joint order. */
export function tuneTargets(
  devices: readonly { device: HwDevice }[],
  mapping: readonly JointMapping[],
  order: readonly string[] = [],
): TuneTarget[] {
  const targets: TuneTarget[] = [];
  for (const m of mapping) {
    const dev = devices.find((d) => d.device.device === m.device)?.device;
    if (!dev || dev.status !== 'connected') continue;
    const caps = dev.capabilities;
    const channel = caps?.channels.find((c) => c.ch === m.channel);
    targets.push({
      joint: m.joint,
      device: m.device,
      channel: m.channel,
      control: dev.control,
      pidTuning: caps?.features.includes('pid_tuning') ?? false,
      gains: [...(channel?.gains ?? [])],
      streamsPos: dev.telemetry.includes('pos'),
    });
  }
  const rank = (j: string) => {
    const i = order.indexOf(j);
    return i < 0 ? order.length : i;
  };
  return targets.sort((a, b) => rank(a.joint) - rank(b.joint));
}

export type PidAvailability = { ok: true; names: string[] } | { ok: false; reason: string };

/** Whether the PID gains of this joint can be changed, and their names. */
export function pidAvailability(t: TuneTarget): PidAvailability {
  if (!t.pidTuning) {
    return {
      ok: false,
      reason:
        "This board can't change its controller's gains while it runs (it doesn't offer PID tuning), so there are no gains to set here. The step test and recordings still work.",
    };
  }
  if (t.gains.length === 0) {
    return {
      ok: false,
      reason: `Channel ${t.channel} lists no gains, so its controller can't be tuned from here. The step test and recordings still work.`,
    };
  }
  return { ok: true, names: t.gains };
}

/** One gain input: its name (from the capability) and the value to start with. */
export interface GainField {
  name: string;
  /** The last applied value, or empty when the backend doesn't know it (the board's default). */
  value: string;
}

/** The gain inputs for a channel, in the order the device lists them, filled with the last applied values. */
export function gainFields(names: readonly string[], applied?: Readonly<Record<string, number>>): GainField[] {
  return names.map((name) => {
    const v = applied?.[name];
    return { name, value: v === undefined ? '' : String(v) };
  });
}

export type GainCheck =
  { ok: true; gains: Record<string, number> } | { ok: false; errors: { name: string | null; message: string }[] };

/**
 * The typed gains, checked like the backend does (finite, ≥ 0). An empty
 * field is left out: a gain not sent keeps its value (ADR-0011).
 */
export function validateGains(values: Readonly<Record<string, string>>, names: readonly string[]): GainCheck {
  const gains: Record<string, number> = {};
  const errors: { name: string | null; message: string }[] = [];
  for (const name of names) {
    const text = (values[name] ?? '').trim();
    if (text === '') continue;
    const v = Number(text);
    if (!Number.isFinite(v)) errors.push({ name, message: `${name}: type a number, like 2.5.` });
    else if (v < 0) errors.push({ name, message: `${name}: a gain can't be negative; use 0 or more.` });
    else gains[name] = v;
  }
  if (errors.length) return { ok: false, errors };
  if (Object.keys(gains).length === 0) {
    return { ok: false, errors: [{ name: null, message: 'Type at least one gain to send.' }] };
  }
  return { ok: true, gains };
}

/** `details` of a `CONFIRM_NEEDED` error, when it has the documented shape. */
export function isConfirmDetails(details: ErrorDetails | undefined): details is ConfirmDetails {
  if (typeof details !== 'object' || details === null || Array.isArray(details)) return false;
  const gains = (details as { gains?: unknown }).gains;
  if (typeof gains !== 'object' || gains === null || Array.isArray(gains)) return false;
  return Object.values(gains).every(
    (g) =>
      typeof g === 'object' &&
      g !== null &&
      typeof (g as { requested?: unknown }).requested === 'number' &&
      (typeof (g as { current?: unknown }).current === 'number' || (g as { current?: unknown }).current === null),
  );
}

/** What unknown means for a gain the backend never sent (WEBSOCKET_API.md §6). */
export const UNKNOWN_CURRENT = "unknown, the board's default";

/** One line per held-back gain, for the confirm dialog: its old and new value. */
export function confirmLines(details: ConfirmDetails): string[] {
  return Object.entries(details.gains).map(([name, { current, requested }]) => {
    if (current === null) return `${name}: from ${UNKNOWN_CURRENT}, to ${fmtGain(requested)}`;
    const times = current > 0 ? ` (${fmtNumber(requested / current, 1)} times as much)` : '';
    return `${name}: from ${fmtGain(current)} to ${fmtGain(requested)}${times}`;
  });
}

/** The confirm dialog's question. */
export function confirmQuestion(details: ConfirmDetails, joint: string): string {
  const n = Object.keys(details.gains).length;
  return n === 1
    ? `This is a big change to ${joint}'s gain, so nothing was sent yet. Send it anyway?`
    : `These are big changes to ${joint}'s gains, so nothing was sent yet. Send them anyway?`;
}

/** A gain value: up to 6 significant digits, no exponent for ordinary values. */
export function fmtGain(v: number): string {
  return String(Number(v.toPrecision(6)));
}

/** The last applied gains in words, in the channel's order: `a 2.7 · b 2`. */
export function appliedWords(applied: Readonly<Record<string, number>>, names: readonly string[]): string {
  const keys = [...names.filter((n) => n in applied), ...Object.keys(applied).filter((n) => !names.includes(n))];
  if (!keys.length) return '';
  return keys.map((n) => `${n} ${fmtGain(applied[n]!)}`).join(' · ');
}

/** Two sets of gains hold the same values. */
export function sameGains(a: Readonly<Record<string, number>>, b: Readonly<Record<string, number>>): boolean {
  const ka = Object.keys(a);
  return ka.length === Object.keys(b).length && ka.every((k) => k in b && a[k] === b[k]);
}

/** What one click on *Restore* sends: the gains before the last change, and the ones it can't put back. */
export interface RestorePlan {
  /** The earlier value of every gain that changed since (what `hw.gains` sends). */
  gains: Record<string, number>;
  /** Gains first sent in the last change: before it they had the board's own value, which nobody can read back. */
  unknown: string[];
  /** The earlier set in words, in the channel's order. */
  words: string;
}

/**
 * Undo the last change of gains (UI_DESIGN.md §7a): `previous` is the reply
 * before the last one, `current` the last one. Null when there is nothing to
 * put back. A gain that `previous` doesn't know was at the board's default,
 * which protocol v0 can't read, so it is listed in `unknown` and left as is.
 */
export function restorePlan(
  previous: Readonly<Record<string, number>> | undefined,
  current: Readonly<Record<string, number>> | undefined,
  names: readonly string[],
): RestorePlan | null {
  if (!previous || !current) return null;
  const gains: Record<string, number> = {};
  for (const [name, v] of Object.entries(previous)) if (current[name] !== v) gains[name] = v;
  if (!Object.keys(gains).length) return null;
  const unknown = names.filter((n) => n in current && !(n in previous));
  return { gains, unknown, words: appliedWords(previous, names) };
}

/** Where gains live: one channel of one device (a joint can be remapped; the gains stay with the channel). */
export function channelKey(device: string, channel: number): string {
  return `${device}#${channel}`;
}

/**
 * The remembered gains still worth keeping: those of a channel that is still
 * mapped on a connected device (`targets`). A device that went away forgets
 * them (the backend's client starts again from nothing, and a real board
 * usually reboots), so the panel must not show or prefill them any more.
 */
export function liveChannelKeys(targets: readonly Pick<TuneTarget, 'device' | 'channel'>[]): Set<string> {
  return new Set(targets.map((t) => channelKey(t.device, t.channel)));
}

/** Delete every entry whose key isn't live; true when one went. */
export function forgetStale(map: Map<string, unknown>, live: ReadonlySet<string>): boolean {
  let changed = false;
  for (const key of [...map.keys()]) {
    if (!live.has(key)) {
      map.delete(key);
      changed = true;
    }
  }
  return changed;
}

/** A confirm asked for one joint on one channel: still the same target? (Else Send anyway must not send.) */
export function sameTarget(
  pending: { joint: string; device: string; channel: number },
  target: Pick<TuneTarget, 'joint' | 'device' | 'channel'> | null,
): boolean {
  return (
    target !== null &&
    target.joint === pending.joint &&
    target.device === pending.device &&
    target.channel === pending.channel
  );
}

/** A confirm waiting for the user: the joint and the channel the backend checked. */
export interface ConfirmTarget {
  joint: string;
  device: string;
  channel: number;
}

/** What the panel knows when it decides whether a confirm may still be sent. */
export interface ConfirmContext {
  /** The joint's target now (null: not mapped on a connected device any more). */
  target: Pick<TuneTarget, 'joint' | 'device' | 'channel'> | null;
  /** The joint selected in the panel. */
  selected: string | null;
  /** The WebSocket is open (a request sent while it isn't would go to the next session). */
  wsOpen: boolean;
  /** The joint's label, for the reason. */
  label: string;
}

export type ConfirmVerdict = { keep: true } | { keep: false; reason: string };

/**
 * Whether *Send anyway* may still send `confirm: true` (P5-H2, P5-H4): only to
 * the joint and channel the backend checked, on the same open connection, for
 * the joint shown. Else the dialog closes, sending nothing, with the reason.
 * The checks go from the most to the least serious.
 */
export function confirmVerdict(pending: ConfirmTarget, ctx: ConfirmContext): ConfirmVerdict {
  if (!ctx.wsOpen) return { keep: false, reason: 'the connection to the backend was lost' };
  if (ctx.target === null) {
    return { keep: false, reason: `${ctx.label} is no longer mapped to a channel of a connected device` };
  }
  if (!sameTarget(pending, ctx.target)) return { keep: false, reason: `${ctx.label}'s device or channel changed` };
  if (ctx.selected !== pending.joint) {
    return { keep: false, reason: `another joint is selected now; select ${ctx.label} to apply its gains` };
  }
  return { keep: true };
}
