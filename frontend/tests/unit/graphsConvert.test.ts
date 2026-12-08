/**
 * P5-T7: telemetry values from the channel side to the joint side, exactly
 * as `hardware/mapping.py` does it, and the signals the dock offers.
 */
import { describe, expect, it } from 'vitest';
import type { JointMapping } from '../../src/api/messages';
import {
  channelToJoint,
  differenceToJoint,
  mappingScale,
  offeredSignals,
  positionToJoint,
} from '../../src/ui/graphs/convert';

const MAP: JointMapping = { joint: 'q1', device: 'dev1', channel: 0, gear_ratio: 2.5, direction: -1, zero_offset: 0.1 };

describe('channel → joint (mapping.py)', () => {
  it('scale is direction × gear_ratio', () => {
    expect(mappingScale(MAP)).toBe(-2.5);
  });

  it('matches JointMapping.to_joint and velocity_to_joint bit for bit', () => {
    // Python: JointMapping(gear_ratio=2.5, direction=-1, zero_offset=0.1)
    expect(positionToJoint(1.0, MAP)).toBe(-0.5); // to_joint(1.0)
    expect(positionToJoint(-0.75, MAP)).toBe(0.19999999999999998); // to_joint(-0.75)
    expect(differenceToJoint(0.5, MAP)).toBe(-0.2); // velocity_to_joint(0.5)
    expect(differenceToJoint(0.02, MAP)).toBe(-0.008); // velocity_to_joint(0.02)
  });

  it('identity mapping leaves values alone', () => {
    const id = { gear_ratio: 1, direction: 1 as const, zero_offset: 0 };
    expect(channelToJoint({ pos: 0.3, vel: -1, err: 0.01 }, id)).toMatchObject({ pos: 0.3, vel: -1, err: 0.01 });
  });

  it('converts pos with the offset, vel and err by the scale only; cur and out as sent; target = pos + err', () => {
    const s = channelToJoint({ pos: -0.75, vel: 0.5, cur: 1.25, err: 0.02, out: -0.4 }, MAP);
    expect(s.pos).toBe(0.19999999999999998);
    expect(s.vel).toBe(-0.2);
    expect(s.err).toBe(-0.008);
    expect(s.cur).toBe(1.25);
    expect(s.out).toBe(-0.4);
    expect(s.target).toBe(0.19199999999999998); // to_joint(-0.75) + velocity_to_joint(0.02)
  });

  it('a field not streamed is NaN, and so is the target without err', () => {
    const s = channelToJoint({ pos: 1 }, MAP);
    expect(s.pos).toBe(-0.5);
    for (const f of ['vel', 'cur', 'err', 'out', 'target'] as const) expect(s[f]).toBeNaN();
  });

  it('a non-finite value counts as missing', () => {
    expect(channelToJoint({ pos: Number.POSITIVE_INFINITY, err: 0 }, MAP).pos).toBeNaN();
  });
});

describe('offeredSignals: only what the device streams', () => {
  it('everything streamed: position, target, error and the extras', () => {
    expect(offeredSignals(['pos', 'vel', 'cur', 'err', 'out'])).toEqual({
      signals: ['pos', 'target', 'err', 'vel', 'cur', 'out'],
      notes: [],
    });
  });

  it('no err: no target and no error chart, and it says so', () => {
    const offer = offeredSignals(['pos', 'vel']);
    expect(offer.signals).toEqual(['pos', 'vel']);
    expect(offer.notes).toEqual([
      "This device doesn't send the tracking error, so there is no target line and no error chart.",
    ]);
  });

  it('cur only if listed', () => {
    expect(offeredSignals(['pos', 'err']).signals).not.toContain('cur');
    expect(offeredSignals(['pos', 'err', 'cur']).signals).toContain('cur');
  });

  it('err without pos: an error chart but no target', () => {
    const offer = offeredSignals(['err']);
    expect(offer.signals).toEqual(['err']);
    expect(offer.notes[0]).toMatch(/doesn't send its position/);
  });

  it('unknown field names are ignored', () => {
    expect(offeredSignals(['pos', 'temp']).signals).toEqual(['pos']);
  });
});
