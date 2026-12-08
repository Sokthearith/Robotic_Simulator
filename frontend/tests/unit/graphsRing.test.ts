/** P5-T7: the dock's ring buffer and its time window. */
import { describe, expect, it } from 'vitest';
import type { JointSample } from '../../src/ui/graphs/convert';
import { CLOCK_RESET_S, SampleRing, slice, span } from '../../src/ui/graphs/ring';

function sample(pos: number, err = Number.NaN): JointSample {
  return { pos, vel: pos * 10, cur: Number.NaN, err, out: Number.NaN, target: pos + err };
}

/** `n` samples at `hz` from `t0`, pos = their index. */
function filled(ring: SampleRing, n: number, hz = 100, t0 = 0): void {
  for (let i = 0; i < n; i++) ring.push(t0 + i / hz, sample(i, 0.5));
}

describe('SampleRing', () => {
  it('starts empty', () => {
    const r = new SampleRing(8);
    expect(r.length).toBe(0);
    expect(r.latest).toBeNull();
    expect(r.window(10).t).toEqual([]);
  });

  it('rejects a bad capacity', () => {
    expect(() => new SampleRing(0)).toThrow();
    expect(() => new SampleRing(2.5)).toThrow();
  });

  it('keeps samples in time order, with every field and the target', () => {
    const r = new SampleRing(8);
    filled(r, 3);
    const w = r.window(10);
    expect(w.t).toEqual([0, 0.01, 0.02]);
    expect(w.pos).toEqual([0, 1, 2]);
    expect(w.vel).toEqual([0, 10, 20]);
    expect(w.err).toEqual([0.5, 0.5, 0.5]);
    expect(w.target).toEqual([0.5, 1.5, 2.5]);
    expect(w.cur.every(Number.isNaN)).toBe(true);
  });

  it('the window is the last N seconds up to the newest sample', () => {
    const r = new SampleRing(4096);
    filled(r, 2000, 100); // 0 .. 19.99 s
    const w = r.window(10);
    expect(w.t[0]).toBeCloseTo(9.99, 9);
    expect(w.t.at(-1)).toBeCloseTo(19.99, 9);
    expect(w.t).toHaveLength(1001);
    expect(span(w)).toBeCloseTo(10, 9);
  });

  it('wraps around: the oldest samples go first, order stays', () => {
    const r = new SampleRing(5);
    filled(r, 12);
    expect(r.length).toBe(5);
    const w = r.window(100);
    expect(w.pos).toEqual([7, 8, 9, 10, 11]);
    expect(w.t).toEqual([0.07, 0.08, 0.09, 0.1, 0.11]);
  });

  it('drops a repeated or slightly older time', () => {
    const r = new SampleRing(8);
    r.push(1, sample(1));
    r.push(1, sample(2));
    r.push(1 - CLOCK_RESET_S / 2, sample(3));
    expect(r.window(10).pos).toEqual([1]);
  });

  it('a clock that jumps back (a new device session) starts again', () => {
    const r = new SampleRing(8);
    filled(r, 5, 1, 100);
    r.push(0.2, sample(42));
    expect(r.window(1000).pos).toEqual([42]);
  });

  it('ignores a non-finite time; clear empties it', () => {
    const r = new SampleRing(8);
    r.push(Number.NaN, sample(1));
    expect(r.length).toBe(0);
    filled(r, 3);
    r.clear();
    expect(r.length).toBe(0);
    expect(r.latest).toBeNull();
  });

  it('slice keeps from ≤ t ≤ to (the zoomed span)', () => {
    const r = new SampleRing(64);
    filled(r, 10, 10); // 0 .. 0.9 s
    const s = slice(r.window(10), 0.3, 0.5);
    expect(s.pos).toEqual([3, 4, 5]);
    expect(s.target).toEqual([3.5, 4.5, 5.5]);
    expect(span(slice(r.window(10), 5, 6))).toBe(0);
  });
});
