/**
 * Moving the robot on hardware (docs/PLAN-phase-3.md P3-T9): the rules the
 * shell and the viewer follow, as pure functions, so they are unit-tested
 * without a DOM (`tests/unit/hardwareMotion.test.ts`).
 *
 * - **Enable motors**: when the button shows, and why it can't be pressed.
 * - **Zeros**: which joints still need *Set zero here* before the motors may
 *   be enabled (SAFETY.md rule 8).
 * - **Speed**: the cap, a fraction of each joint's velocity limit (0.05-1),
 *   25 % after every enable (SAFETY.md rule 9).
 * - **Ghost robot**: drawn at `q_cmd` only in hardware mode with the motors on.
 * - **Refusals**: the backend's error codes in plain words.
 *
 * Only capabilities and error codes, never board types (CLAUDE.md).
 */
import { detailLines, type ErrorDetails, type HwDevice, type JointMapping, type StateMessage } from '../api/messages';
import type { ShellState } from './hardware';

/** Every `hw.enable` starts at this speed cap (SAFETY.md rule 9). */
export const FIRST_SPEED = 0.25;
export const MIN_SPEED = 0.05;
export const MAX_SPEED = 1;

/** A speed cap the backend accepts: 0.05-1, in whole percent. */
export function clampSpeed(fraction: number): number {
  if (!Number.isFinite(fraction)) return FIRST_SPEED;
  return Math.round(Math.min(MAX_SPEED, Math.max(MIN_SPEED, fraction)) * 100) / 100;
}

export function speedPercent(fraction: number): number {
  return Math.round(fraction * 100);
}

export interface EnableButtonView {
  /** In the header at all: hardware mode, a device, and every moving joint mapped. */
  shown: boolean;
  /** The motors are on: the button turns them off. */
  on: boolean;
  /** Why it can't be pressed now, in plain words; null when it can. */
  blocked: string | null;
  label: string;
}

/** The robot's moving joints that have no channel on a connected device. */
export function unmappedJoints(s: Readonly<ShellState>): string[] {
  const connected = new Set(s.devices.map((d) => d.device.device));
  return s.joints.filter((j) => !s.mapping.some((m) => m.joint === j && connected.has(m.device)));
}

/**
 * Latched faults that stop an enable: device-wide ones on a mapped device, and
 * those on a mapped channel (what the backend checks, SAFETY.md rule 4).
 */
export function blockingFaults(s: Readonly<ShellState>): { device: string; channel: number | null; code: string }[] {
  const mappedDevices = new Set(s.mapping.map((m) => m.device));
  return s.devices
    .filter((d) => mappedDevices.has(d.device.device))
    .flatMap((d) => d.faults)
    .filter((f) => f.channel === null || s.mapping.some((m) => m.device === f.device && m.channel === f.channel));
}

// ---- zeros (SAFETY.md rule 8: no enable until every joint is homed) ----------

/** A joint whose channel was zeroed (`hw.zeroed`): it counts while the joint stays on that channel. */
export interface ZeroedChannel {
  joint: string;
  device: string;
  channel: number;
}

export interface ZeroStatus {
  /** Mapped joints whose device can set a zero (`set_zero` in its features) but that aren't zeroed yet, in joint order. */
  pending: string[];
  /** Mapped joints whose device can set a zero. A device without `set_zero` can't home, so its joints count as fine. */
  total: number;
}

/** The device lists `set_zero` in its CAPABILITIES `features`. */
export function canSetZero(device: HwDevice | null | undefined): boolean {
  return device?.capabilities?.features.includes('set_zero') ?? false;
}

/** Which mapped joints still need *Set zero here* (what the backend checks on `hw.enable`). */
export function zeroStatus(
  joints: readonly string[],
  mapping: readonly JointMapping[],
  devices: readonly HwDevice[],
  zeroed: readonly ZeroedChannel[],
): ZeroStatus {
  const homing = new Set(devices.filter((d) => d.status === 'connected' && canSetZero(d)).map((d) => d.device));
  const need = joints.flatMap((j) => {
    const m = mapping.find((x) => x.joint === j);
    return m && homing.has(m.device) ? [m] : [];
  });
  const pending = need
    .filter((m) => !zeroed.some((z) => z.joint === m.joint && z.device === m.device && z.channel === m.channel))
    .map((m) => m.joint);
  return { pending, total: need.length };
}

/** "Set zero on every joint first (1 of 3 done)."; null when nothing is left to zero. */
export function zeroWords(z: ZeroStatus): string | null {
  if (z.pending.length === 0) return null;
  const done = z.total - z.pending.length;
  return `Set zero on every joint first (${done} of ${z.total} done).`;
}

/** Remember a `hw.zeroed` reply (replacing an older zero of the same joint). */
export function addZeroed(zeroed: readonly ZeroedChannel[], z: ZeroedChannel): ZeroedChannel[] {
  return [...zeroed.filter((x) => x.joint !== z.joint), { joint: z.joint, device: z.device, channel: z.channel }];
}

/** Keep only the zeros whose joint is still mapped to the same channel. */
export function keepMapped(zeroed: readonly ZeroedChannel[], mapping: readonly JointMapping[]): ZeroedChannel[] {
  const kept = zeroed.filter((z) => mapping.some((m) => m.joint === z.joint && m.device === z.device && m.channel === z.channel));
  return kept.length === zeroed.length ? (zeroed as ZeroedChannel[]) : kept;
}

/** What the *Enable motors* button shows (UI_DESIGN.md §2, "Hardware mode additions"). */
export function enableButtonView(s: Readonly<ShellState>): EnableButtonView {
  const on = s.motion.enabled;
  const live = s.mode === 'hardware' && s.connection === 'open';
  const ready = live && s.devices.length > 0 && s.joints.length > 0 && unmappedJoints(s).length === 0;
  const shown = live && (on || ready);
  if (on) {
    return {
      shown,
      on,
      blocked: s.motionBusy === 'disable' ? 'Turning the motors off…' : null,
      label: 'Disable motors',
    };
  }
  const mappedDevices = new Set(s.mapping.map((m) => m.device));
  let blocked: string | null = null;
  if (blockingFaults(s).length) {
    blocked = "Can't enable while a fault is latched: find the cause, clear the fault in the red banner, then enable.";
  } else if (s.devices.some((d) => mappedDevices.has(d.device.device) && d.device.control !== 'you')) {
    blocked = 'Another window or tab controls this device: enable the motors there.';
  } else if (s.motionBusy === 'enable') {
    blocked = 'Turning the motors on…';
  } else {
    const zeros = zeroWords(zeroStatus(s.joints, s.mapping, s.devices.map((d) => d.device), s.zeroed));
    if (zeros) {
      blocked =
        `${zeros} With the motors off, move each joint by hand to its zero position, ` +
        'then press Set zero here in the connect wizard (step 4).';
    }
  }
  return { shown, on, blocked, label: s.motionBusy === 'enable' ? 'Enabling…' : 'Enable motors' };
}

/**
 * Where the ghost robot is drawn: at `q_cmd` in hardware mode while the motors
 * are on, else nowhere (null). After a STOP the backend keeps the abandoned
 * target in `q_cmd`, so the ghost hides as soon as motion ends.
 */
export function ghostPose(
  hardware: boolean,
  motorsOn: boolean,
  state: Pick<StateMessage, 'mode' | 'enabled' | 'q_cmd'> | null,
): number[] | null {
  if (!hardware || !motorsOn || !state) return null;
  if (state.mode !== 'hardware' || state.enabled !== true) return null;
  return [...state.q_cmd];
}

export interface Refusal {
  code: string;
  message: string;
  /** What to do about it, when the backend says. */
  hint?: string;
  /** Plain lines, or the structure some codes send (`{pairs, at}` for `COLLISION`). */
  details?: ErrorDetails;
}

/** The codes a motion request (or an enable) is refused with. */
export const MOTION_REFUSALS: ReadonlySet<string> = new Set([
  'OUT_OF_LIMITS',
  'COLLISION',
  'HW_NOT_READY',
  'HW_FAULT',
  'HW_NOT_CONNECTED',
  'HW_BUSY',
  'HW_TIMEOUT',
  'NO_ROBOT',
]);

/** Capital first letter, full stop at the end. */
export function sentence(text: string): string {
  const t = text.trim();
  if (!t) return t;
  const s = t[0]!.toUpperCase() + t.slice(1);
  return /[.!?…]$/.test(s) ? s : `${s}.`;
}

/**
 * A refusal in plain words, with the backend's details, e.g.
 * "Refused: the arm would hit the floor (upper_arm and floor). Nothing was sent to the robot."
 * `what` says which request was refused.
 */
export function refusalWords(e: Refusal, what: 'move' | 'enable' | 'speed' = 'move'): string {
  const lines = detailLines(e.details);
  const details = lines.length ? ` (${lines.join('; ')})` : '';
  const nothing = ' Nothing was sent to the robot.';
  switch (e.code) {
    case 'OUT_OF_LIMITS':
      return `Refused: that position is past a joint limit${details}.${nothing}`;
    case 'COLLISION': {
      const floor = lines.some((p) => /\bfloor\b/.test(p));
      return `Refused: the arm would hit ${floor ? 'the floor' : 'itself'}${details}.${nothing}`;
    }
    case 'HW_FAULT':
      return what === 'enable'
        ? `The motors stay off: a fault is latched${details}. Find the cause, clear it in the red banner, then enable the motors.`
        : `Refused: the device reported a fault${details}. Clear it in the red banner, then enable the motors again.`;
    case 'HW_NOT_READY':
      return what === 'enable'
        ? `The motors stay off: ${sentence(e.message)}`
        : `Not moved: ${sentence(e.message)} Press Enable motors first.`;
    case 'HW_NOT_HOMED':
      // The backend's own words: they name the joints (a device restart forgets its zeros).
      return `${sentence(e.message)}${e.hint ? ` ${sentence(e.hint)}` : ''}`;
    case 'HW_NOT_CONNECTED':
      return `The device isn't connected: ${sentence(e.message)} Reconnect it with the connect wizard.`;
    case 'HW_TIMEOUT':
      return `The device didn't answer in time${details}. Press STOP, check the cable and the power, then enable the motors again.`;
    default:
      return sentence(`${e.message}${details}`);
  }
}
