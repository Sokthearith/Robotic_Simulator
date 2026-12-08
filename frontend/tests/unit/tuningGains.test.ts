/** P5-T8: the PID part of the tuning panel, without the DOM (ui/tuning/gains.ts, errors.ts). */
import { describe, expect, it } from 'vitest';
import type { HwDevice, JointMapping } from '../../src/api/messages';
import { tuningErrorWords } from '../../src/ui/tuning/errors';
import {
  appliedWords,
  channelKey,
  confirmLines,
  confirmQuestion,
  confirmVerdict,
  forgetStale,
  gainFields,
  isConfirmDetails,
  liveChannelKeys,
  pidAvailability,
  restorePlan,
  sameGains,
  sameTarget,
  tuneTargets,
  UNKNOWN_CURRENT,
  validateGains,
} from '../../src/ui/tuning/gains';

function device(
  over: Partial<HwDevice> = {},
  gains: (string[] | undefined)[] = [
    ['p', 'i'],
    ['p', 'i'],
  ],
): HwDevice {
  return {
    type: 'hw.device',
    v: 1,
    device: 'dev1',
    status: 'connected',
    transport: { kind: 'fake' },
    control: 'you',
    faults: [],
    telemetry: ['pos', 'vel', 'err'],
    capabilities: {
      watchdog_ms: 250,
      max_telemetry_hz: 500,
      features: ['set_zero', 'pid_tuning'],
      channels: gains.map((g, ch) => ({
        ch,
        motor: ['sim'],
        encoder: ['sim'],
        control: ['position'],
        telemetry: ['pos'],
        max_rate_hz: 500,
        ...(g ? { gains: g } : {}),
      })),
    },
    ...over,
  };
}

function map(joint: string, channel: number, dev = 'dev1'): JointMapping {
  return { joint, device: dev, channel, gear_ratio: 1, direction: 1, zero_offset: 0 };
}

describe('tuneTargets', () => {
  it('mapped joints on connected devices, in joint order, with the gain names from capabilities', () => {
    const targets = tuneTargets(
      [{ device: device({}, [['alpha', 'beta'], ['gamma']]) }],
      [map('elbow', 1), map('shoulder', 0), map('wrist', 0, 'gone')],
      ['shoulder', 'elbow', 'wrist'],
    );
    expect(targets.map((t) => t.joint)).toEqual(['shoulder', 'elbow']);
    expect(targets[0]).toMatchObject({ device: 'dev1', channel: 0, gains: ['alpha', 'beta'], pidTuning: true });
    expect(targets[1]!.gains).toEqual(['gamma']);
    expect(targets[0]!.streamsPos).toBe(true);
  });

  it('a device without capabilities, or not streaming pos', () => {
    const [t] = tuneTargets([{ device: device({ capabilities: undefined, telemetry: [] }) }], [map('q1', 0)]);
    expect(t).toMatchObject({ pidTuning: false, gains: [], streamsPos: false });
  });
});

describe('pidAvailability', () => {
  it('hidden, with a plain sentence, without pid_tuning', () => {
    const dev = device();
    dev.capabilities!.features = ['set_zero'];
    const [t] = tuneTargets([{ device: dev }], [map('q1', 0)]);
    const a = pidAvailability(t!);
    expect(a.ok).toBe(false);
    if (!a.ok) expect(a.reason).toMatch(/doesn't offer PID tuning/);
  });

  it('a channel that lists no gains', () => {
    const [t] = tuneTargets([{ device: device({}, [undefined]) }], [map('q1', 0)]);
    const a = pidAvailability(t!);
    expect(a.ok).toBe(false);
    if (!a.ok) expect(a.reason).toMatch(/Channel 0 lists no gains/);
  });

  it('the names, as the channel lists them', () => {
    const [t] = tuneTargets([{ device: device({}, [['x1', 'x2', 'x3']]) }], [map('q1', 0)]);
    expect(pidAvailability(t!)).toEqual({ ok: true, names: ['x1', 'x2', 'x3'] });
  });
});

describe('gainFields', () => {
  it('one field per capability name, in order, filled with the last applied value', () => {
    expect(gainFields(['a', 'b', 'c'], { b: 2.5, z: 9 })).toEqual([
      { name: 'a', value: '' },
      { name: 'b', value: '2.5' },
      { name: 'c', value: '' },
    ]);
    expect(gainFields(['a'])).toEqual([{ name: 'a', value: '' }]);
  });
});

describe('validateGains', () => {
  it('finite and ≥ 0; empty fields are left out', () => {
    expect(validateGains({ a: ' 2.5 ', b: '', c: '0' }, ['a', 'b', 'c'])).toEqual({
      ok: true,
      gains: { a: 2.5, c: 0 },
    });
  });

  it('refuses negatives, words, Infinity and NaN, naming the gain', () => {
    const r = validateGains({ a: '-1', b: 'abc', c: 'Infinity', d: 'NaN' }, ['a', 'b', 'c', 'd']);
    expect(r.ok).toBe(false);
    if (!r.ok) {
      expect(r.errors.map((e) => e.name)).toEqual(['a', 'b', 'c', 'd']);
      expect(r.errors[0]!.message).toBe("a: a gain can't be negative; use 0 or more.");
      expect(r.errors[1]!.message).toBe('b: type a number, like 2.5.');
    }
  });

  it('nothing typed', () => {
    expect(validateGains({ a: '  ' }, ['a'])).toEqual({
      ok: false,
      errors: [{ name: null, message: 'Type at least one gain to send.' }],
    });
  });

  it('ignores values for names the channel does not list', () => {
    expect(validateGains({ a: '1', other: '5' }, ['a'])).toEqual({ ok: true, gains: { a: 1 } });
  });
});

describe('the CONFIRM_NEEDED dialog', () => {
  it('names each held-back gain with its old and new value', () => {
    const details = { gains: { a: { current: 2.5, requested: 40 }, b: { current: null, requested: 0.2 } } };
    expect(isConfirmDetails(details)).toBe(true);
    expect(confirmLines(details)).toEqual([
      'a: from 2.5 to 40 (16 times as much)',
      `b: from ${UNKNOWN_CURRENT}, to 0.2`,
    ]);
    expect(UNKNOWN_CURRENT).toBe("unknown, the board's default");
    expect(confirmQuestion(details, 'Shoulder')).toMatch(/^These are big changes to Shoulder's gains/);
    expect(confirmQuestion({ gains: { a: details.gains.a } }, 'Shoulder')).toMatch(/^This is a big change/);
  });

  it('from 0: no ratio', () => {
    expect(confirmLines({ gains: { a: { current: 0, requested: 1 } } })).toEqual(['a: from 0 to 1']);
  });

  it('other details are not confirm details', () => {
    expect(isConfirmDetails(['x'])).toBe(false);
    expect(isConfirmDetails(undefined)).toBe(false);
    expect(isConfirmDetails({ pairs: [], at: 0 })).toBe(false);
    expect(isConfirmDetails({ gains: { a: { current: 'x', requested: 1 } } })).toBe(false);
  });
});

describe('appliedWords', () => {
  it("the channel's order first, then anything else", () => {
    expect(appliedWords({ c: 3, a: 1.23456789, x: 0 }, ['a', 'b', 'c'])).toBe('a 1.23457 · c 3 · x 0');
    expect(appliedWords({}, ['a'])).toBe('');
  });
});

describe('tuningErrorWords', () => {
  const e = (code: string, message = 'msg', extra: object = {}) => ({ code, message, ...extra });
  it('plain words for each refusal', () => {
    expect(tuningErrorWords(e('NOT_AVAILABLE'), 'gains')).toMatch(/^This version of the backend can't do that yet\./);
    expect(tuningErrorWords(e('HW_BUSY'), 'gains')).toMatch(/^Another tab or computer controls this device/);
    expect(tuningErrorWords(e('NOT_SUPPORTED', "channel 0 has no gain 'zz'"), 'gains')).toBe(
      "This board can't do that: Channel 0 has no gain 'zz'. Nothing was sent.",
    );
    expect(tuningErrorWords(e('HW_NOT_READY', 'joint q1 is not mapped'), 'gains')).toBe(
      'Not sent: Joint q1 is not mapped. Map the joint to a channel in the connect wizard first.',
    );
    expect(tuningErrorWords(e('HW_NOT_READY', 'motors are not enabled'), 'step')).toBe(
      'Not moved: Motors are not enabled. Press Enable motors first.',
    );
    expect(tuningErrorWords(e('BAD_MESSAGE', 'the data is too flat'), 'fit')).toBe(
      "Couldn't fit a model: The data is too flat.",
    );
    expect(tuningErrorWords(e('OUT_OF_LIMITS', 'past', { details: ['q1: 3 outside'] }), 'step')).toMatch(
      /^Refused: that position is past a joint limit \(q1: 3 outside\)/,
    );
    expect(tuningErrorWords(e('TIMEOUT'), 'record')).toMatch(/didn't answer in time/);
  });
});

describe('restorePlan (one click back to the gains before the last change)', () => {
  const names = ['p', 'i', 'd'];

  it('nothing to put back before a second change', () => {
    expect(restorePlan(undefined, { p: 2 }, names)).toBeNull();
    expect(restorePlan(undefined, undefined, names)).toBeNull();
    expect(restorePlan({ p: 2 }, { p: 2 }, names)).toBeNull();
  });

  it('sends the earlier value of every gain that changed, nothing else', () => {
    const plan = restorePlan({ p: 2, i: 1, d: 0.1 }, { p: 8, i: 1, d: 0.1 }, names);
    expect(plan).toEqual({ gains: { p: 2 }, unknown: [], words: 'p 2 · i 1 · d 0.1' });
  });

  it("names the gains that had the board's own value before (they can't be read back)", () => {
    const plan = restorePlan({ p: 2 }, { p: 8, i: 1, d: 0.1 }, names);
    expect(plan).toEqual({ gains: { p: 2 }, unknown: ['i', 'd'], words: 'p 2' });
  });

  it('a change that only set unknown gains leaves nothing to send', () => {
    expect(restorePlan({ p: 2 }, { p: 2, i: 1 }, names)).toBeNull();
  });
});

describe('sameGains', () => {
  it('same names and values, in any order', () => {
    expect(sameGains({ a: 1, b: 2 }, { b: 2, a: 1 })).toBe(true);
    expect(sameGains({ a: 1 }, { a: 1, b: 2 })).toBe(false);
    expect(sameGains({ a: 1, b: 2 }, { a: 1, c: 2 })).toBe(false);
    expect(sameGains({ a: 1 }, { a: 1.5 })).toBe(false);
  });
});

describe('remembered gains follow the channel and its connection (P5-H2)', () => {
  const map = (joint: string, ch: number, dev = 'dev1'): JointMapping =>
    ({ joint, device: dev, channel: ch, gear_ratio: 1, direction: 1, zero_offset: 0 }) as JointMapping;

  it('keys gains by device and channel, not by joint', () => {
    expect(channelKey('dev1', 1)).toBe('dev1#1');
    expect(channelKey('dev1', 1)).not.toBe(channelKey('dev2', 1));
  });

  it('a device that disconnects (or is gone) forgets its gains', () => {
    const applied = new Map<string, unknown>([
      [channelKey('dev1', 0), { p: 2 }],
      [channelKey('dev1', 1), { p: 20 }],
    ]);
    const connected = tuneTargets([{ device: device() }], [map('a', 0), map('b', 1)]);
    expect(forgetStale(applied, liveChannelKeys(connected))).toBe(false);
    expect(applied.size).toBe(2);

    const gone = tuneTargets([{ device: device({ status: 'disconnected' }) }], [map('a', 0), map('b', 1)]);
    expect(forgetStale(applied, liveChannelKeys(gone))).toBe(true);
    expect(applied.size).toBe(0);
  });

  it('a reconnect drops the mapping first, so the fresh board starts with nothing remembered', () => {
    const applied = new Map<string, unknown>([[channelKey('dev1', 1), { p: 20 }]]);
    // The backend drops the mapping when the device goes away: no targets, then the new mapping.
    forgetStale(applied, liveChannelKeys(tuneTargets([{ device: device() }], [])));
    forgetStale(applied, liveChannelKeys(tuneTargets([{ device: device() }], [map('b', 1)])));
    expect(applied.has(channelKey('dev1', 1))).toBe(false);
  });

  it('an unmapped channel forgets its gains; a joint moved to another channel does not take them along', () => {
    const applied = new Map<string, unknown>([[channelKey('dev1', 0), { p: 2 }]]);
    const moved = tuneTargets([{ device: device() }], [map('a', 1)]);
    forgetStale(applied, liveChannelKeys(moved));
    expect(applied.has(channelKey('dev1', 0))).toBe(false);
    expect(applied.has(channelKey('dev1', 1))).toBe(false);
  });

  it('Send anyway only goes to the joint and channel the backend checked', () => {
    const pending = { joint: 'b', device: 'dev1', channel: 1 };
    expect(sameTarget(pending, { joint: 'b', device: 'dev1', channel: 1 })).toBe(true);
    expect(sameTarget(pending, { joint: 'b', device: 'dev1', channel: 0 })).toBe(false); // remapped
    expect(sameTarget(pending, { joint: 'b', device: 'dev2', channel: 1 })).toBe(false);
    expect(sameTarget(pending, { joint: 'a', device: 'dev1', channel: 1 })).toBe(false);
    expect(sameTarget(pending, null)).toBe(false); // gone
  });
});

describe('confirmVerdict: when the confirm dialog closes, sending nothing (P5-H4)', () => {
  const pending = { joint: 'elbow', device: 'dev1', channel: 1 };
  const ok = {
    target: { joint: 'elbow', device: 'dev1', channel: 1 },
    selected: 'elbow',
    wsOpen: true,
    label: 'Elbow',
  };

  it('kept while the joint, its channel and the connection stay the same', () => {
    expect(confirmVerdict(pending, ok)).toEqual({ keep: true });
  });

  it('closed when the WebSocket is not open (a send would go to the next session)', () => {
    expect(confirmVerdict(pending, { ...ok, wsOpen: false })).toEqual({
      keep: false,
      reason: 'the connection to the backend was lost',
    });
  });

  it('closed when the device disconnects or the joint is unmapped', () => {
    const v = confirmVerdict(pending, { ...ok, target: null });
    expect(v.keep).toBe(false);
    expect(!v.keep && v.reason).toContain('Elbow is no longer mapped');
  });

  it('closed when the joint is remapped to another channel or device', () => {
    for (const target of [
      { joint: 'elbow', device: 'dev1', channel: 0 },
      { joint: 'elbow', device: 'dev2', channel: 1 },
    ]) {
      const v = confirmVerdict(pending, { ...ok, target });
      expect(!v.keep && v.reason).toBe("Elbow's device or channel changed");
    }
  });

  it('another joint selected while the backend answered: that reason, not a channel change', () => {
    const v = confirmVerdict(pending, { ...ok, selected: 'shoulder' });
    expect(!v.keep && v.reason).toBe('another joint is selected now; select Elbow to apply its gains');
  });

  it('the most serious reason wins', () => {
    const v = confirmVerdict(pending, { target: null, selected: 'shoulder', wsOpen: false, label: 'Elbow' });
    expect(!v.keep && v.reason).toBe('the connection to the backend was lost');
  });
});
