/**
 * What a device can do, from its `CAPABILITIES` (DEVICE_PROTOCOL.md §4,
 * WEBSOCKET_API.md §5 "What the device can do"), in plain words, and which
 * controls that allows.
 *
 * The UI follows capabilities, never board names (CLAUDE.md): a motor or
 * encoder *type* is a capability string the device lists, shown in words
 * when we know it and as it is otherwise.
 */
import type { CapabilitiesJson, HwDevice } from '../api/messages';

/** One channel of `CAPABILITIES`. */
export type ChannelCaps = CapabilitiesJson['channels'][number];

/** Each type in words; an unknown type is shown as the device sent it. */
const MOTOR_WORDS: Record<string, string> = {
  stepper_closed_loop: 'closed-loop stepper',
  stepper: 'stepper',
  dc: 'DC motor',
  bldc: 'brushless motor',
  servo: 'hobby servo',
  odrive: 'ODrive motor driver',
  sim: 'simulated motor',
};

const ENCODER_WORDS: Record<string, string> = {
  quadrature: 'quadrature (A/B)',
  as5047_spi: 'AS5047 magnetic (SPI)',
  odrive: "the driver's own encoder",
  sim: 'simulated encoder',
  none: 'none',
};

const CONTROL_WORDS: Record<string, string> = {
  position: 'position',
  velocity: 'speed',
  current: 'current',
  torque: 'torque',
};

const TELEMETRY_WORDS: Record<string, string> = {
  pos: 'position',
  vel: 'speed',
  cur: 'current',
  err: 'following error',
  out: 'output',
};

const FEATURE_WORDS: Record<string, string> = {
  set_zero: 'set zero here',
  pid_tuning: 'PID tuning',
  step_test: 'step test',
};

function words(map: Record<string, string>, values: readonly string[]): string[] {
  return values.map((v) => map[v] ?? v.replace(/_/g, ' '));
}

/** A list in words: `a`, `a and b`, `a, b and c`; `none` when empty. */
export function listWords(items: readonly string[]): string {
  if (items.length === 0) return 'none';
  if (items.length === 1) return items[0]!;
  return `${items.slice(0, -1).join(', ')} and ${items[items.length - 1]!}`;
}

/** One channel in plain words, a line per fact. */
export interface ChannelWords {
  motor: string;
  encoder: string;
  control: string;
  telemetry: string;
  /** `up to 500 Hz`, or `—` when the device gives no rate. */
  rate: string;
}

export function channelWords(c: ChannelCaps): ChannelWords {
  return {
    motor: listWords(words(MOTOR_WORDS, c.motor)),
    encoder: listWords(words(ENCODER_WORDS, c.encoder)),
    control: listWords(words(CONTROL_WORDS, c.control)),
    telemetry: listWords(words(TELEMETRY_WORDS, c.telemetry)),
    rate: c.max_rate_hz > 0 ? `up to ${c.max_rate_hz} Hz` : '—',
  };
}

/** The device's optional features in words (`set zero here`, `PID tuning`…). */
export function featureWords(caps: CapabilitiesJson | undefined): string[] {
  return words(FEATURE_WORDS, caps?.features ?? []);
}

/**
 * The device lists `feature` in its `CAPABILITIES`. A device without
 * capabilities (it hasn't finished its handshake) can't be shown to have it.
 */
export function hasFeature(device: HwDevice | null | undefined, feature: string): boolean {
  return device?.capabilities?.features.includes(feature) ?? false;
}

type Limit = 'no-control' | 'no-position-control' | 'no-position-reading';

function channelLimit(device: HwDevice | null | undefined, ch: number): { limit: Limit; c: ChannelCaps } | null {
  // Not listed (or no capabilities yet): the backend can't judge it either, and lets it through.
  const c = device?.capabilities?.channels.find((x) => x.ch === ch);
  if (!c) return null;
  if (!c.control.includes('position')) return { limit: c.control.length ? 'no-position-control' : 'no-control', c };
  if (!c.telemetry.includes('pos')) return { limit: 'no-position-reading', c };
  return null;
}

/**
 * Why a channel can't drive a joint, in plain words; null when it can. A joint
 * needs position control and a position reading (`hw.map` refuses the rest
 * with `NOT_SUPPORTED`). A channel the capabilities don't list can't be judged: null.
 */
export function channelProblem(device: HwDevice | null | undefined, ch: number): string | null {
  const found = channelLimit(device, ch);
  if (!found) return null;
  switch (found.limit) {
    case 'no-control':
      return `Channel ${ch} can't be controlled.`;
    case 'no-position-control':
      return `Channel ${ch} can't hold a position (it only does ${listWords(words(CONTROL_WORDS, found.c.control))} control).`;
    case 'no-position-reading':
      return `Channel ${ch} doesn't report its position.`;
  }
}

/** The same, short, for a channel list: `can't hold a position`, `no position reading`; null when it can. */
export function channelNote(device: HwDevice | null | undefined, ch: number): string | null {
  const found = channelLimit(device, ch);
  if (!found) return null;
  return found.limit === 'no-position-reading' ? 'no position reading' : "can't hold a position";
}

/** Why "Set zero here" isn't offered on this device, or null when it is. */
export const NO_SET_ZERO =
  "This board can't set its zero itself. Use Zero offset in step 3 (Map joints) to say where zero is.";
