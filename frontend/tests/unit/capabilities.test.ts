import { describe, expect, it } from 'vitest';
import type { HwDevice } from '../../src/api/messages';
import {
  channelNote,
  channelProblem,
  channelWords,
  featureWords,
  hasFeature,
  listWords,
  type ChannelCaps,
} from '../../src/ui/capabilities';

const CH: ChannelCaps = {
  ch: 0,
  motor: ['stepper_closed_loop'],
  encoder: ['quadrature', 'as5047_spi'],
  control: ['position', 'velocity'],
  telemetry: ['pos', 'vel', 'cur'],
  max_rate_hz: 500,
};

function dev(channels: ChannelCaps[], features: string[] = ['set_zero']): HwDevice {
  return {
    v: 1,
    type: 'hw.device',
    device: 'dev1',
    status: 'connected',
    transport: { kind: 'tcp', host: 'robot.local', port: 5757 },
    capabilities: { watchdog_ms: 250, max_telemetry_hz: 500, features, channels },
    control: 'you',
    faults: [],
    telemetry: ['pos'],
  } as HwDevice;
}

describe('capabilities in plain words', () => {
  it('lists in words', () => {
    expect(listWords([])).toBe('none');
    expect(listWords(['a'])).toBe('a');
    expect(listWords(['a', 'b'])).toBe('a and b');
    expect(listWords(['a', 'b', 'c'])).toBe('a, b and c');
  });

  it('describes a channel', () => {
    expect(channelWords(CH)).toEqual({
      motor: 'closed-loop stepper',
      encoder: 'quadrature (A/B) and AS5047 magnetic (SPI)',
      control: 'position and speed',
      telemetry: 'position, speed and current',
      rate: 'up to 500 Hz',
    });
  });

  it("shows a type it doesn't know as the device sent it, never hiding it", () => {
    const w = channelWords({ ...CH, motor: ['cool_new_driver'], encoder: [], max_rate_hz: 0 });
    expect(w.motor).toBe('cool new driver');
    expect(w.encoder).toBe('none');
    expect(w.rate).toBe('—');
  });

  it('names the features', () => {
    expect(featureWords(dev([CH], ['set_zero', 'pid_tuning', 'odd_one']).capabilities)).toEqual([
      'set zero here',
      'PID tuning',
      'odd one',
    ]);
    expect(featureWords(undefined)).toEqual([]);
  });

  it('knows a feature only when the device lists it', () => {
    expect(hasFeature(dev([CH]), 'set_zero')).toBe(true);
    expect(hasFeature(dev([CH], []), 'set_zero')).toBe(false);
    expect(hasFeature({ ...dev([CH]), capabilities: undefined } as HwDevice, 'set_zero')).toBe(false);
    expect(hasFeature(null, 'set_zero')).toBe(false);
  });

  it('says why a channel cannot drive a joint (what hw.map refuses with NOT_SUPPORTED)', () => {
    const d = dev([
      CH,
      { ...CH, ch: 1, control: ['velocity'] },
      { ...CH, ch: 2, telemetry: ['vel'] },
      { ...CH, ch: 3, control: [] },
    ]);
    expect(channelProblem(d, 0)).toBeNull();
    expect(channelProblem(d, 1)).toBe("Channel 1 can't hold a position (it only does speed control).");
    expect(channelProblem(d, 2)).toBe("Channel 2 doesn't report its position.");
    expect(channelProblem(d, 3)).toBe("Channel 3 can't be controlled.");
    expect(channelProblem(d, 7)).toBeNull(); // not listed: the backend can't judge it either
    expect([0, 1, 2, 3, 7].map((ch) => channelNote(d, ch))).toEqual([
      null,
      "can't hold a position",
      'no position reading',
      "can't hold a position",
      null,
    ]);
    expect(channelProblem({ ...d, capabilities: undefined } as HwDevice, 1)).toBeNull();
  });
});
