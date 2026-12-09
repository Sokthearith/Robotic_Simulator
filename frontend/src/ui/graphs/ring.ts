/**
 * A fixed-size ring of joint samples for the telemetry dock (P5-T7). Pure:
 * no DOM. `push` is O(1); `window` copies the newest `seconds` out in time
 * order, as plain arrays uPlot and the CSV builder can use.
 *
 * The browser gets at most 100 `hw.telemetry` per second per device
 * (ADR-0012), so the default 8,192 samples hold 80 s: the longest window
 * (60 s, Phase 7), plus whatever arrives while the chart is paused.
 */
import { FIELDS, type Field, type JointSample } from './convert';

export const DEFAULT_CAPACITY = 8192;

/** A device clock that goes back by more than this (s) means a new device session: start again. */
export const CLOCK_RESET_S = 0.5;

/** Samples in time order: `t` in seconds (device clock), each field SI on the joint side, NaN when not streamed. */
export interface Series {
  t: number[];
  pos: number[];
  vel: number[];
  cur: number[];
  err: number[];
  out: number[];
  /** `pos + err` (NaN where either is missing). */
  target: number[];
}

export function emptySeries(): Series {
  return { t: [], pos: [], vel: [], cur: [], err: [], out: [], target: [] };
}

export class SampleRing {
  private readonly t: Float64Array;
  private readonly data: Record<Field, Float64Array>;
  private head = 0;
  private count = 0;

  constructor(readonly capacity = DEFAULT_CAPACITY) {
    if (!Number.isInteger(capacity) || capacity < 1) throw new Error('capacity must be a positive integer');
    this.t = new Float64Array(capacity);
    this.data = {
      pos: new Float64Array(capacity),
      vel: new Float64Array(capacity),
      cur: new Float64Array(capacity),
      err: new Float64Array(capacity),
      out: new Float64Array(capacity),
    };
  }

  get length(): number {
    return this.count;
  }

  /** The newest sample's time, or null when empty. */
  get latest(): number | null {
    return this.count ? this.t[(this.head - 1 + this.capacity) % this.capacity]! : null;
  }

  /**
   * Add a sample. A time that goes back by more than `CLOCK_RESET_S` (a
   * reconnected device) clears the ring first; a repeated or slightly older
   * time is dropped, so the times always increase.
   */
  push(t: number, sample: JointSample): void {
    if (!Number.isFinite(t)) return;
    const last = this.latest;
    if (last !== null) {
      if (t < last - CLOCK_RESET_S) this.clear();
      else if (t <= last) return;
    }
    const i = this.head;
    this.t[i] = t;
    for (const f of FIELDS) this.data[f][i] = sample[f];
    this.head = (i + 1) % this.capacity;
    if (this.count < this.capacity) this.count++;
  }

  clear(): void {
    this.head = 0;
    this.count = 0;
  }

  /** The samples with `t ≥ latest − seconds`, oldest first. */
  window(seconds: number): Series {
    const out = emptySeries();
    const last = this.latest;
    if (last === null) return out;
    const from = last - seconds;
    const start = (this.head - this.count + this.capacity) % this.capacity;
    // Find the first sample in the window: walk back from the newest (the window is the recent end).
    let n = 0;
    while (n < this.count && this.t[(this.head - 1 - n + 2 * this.capacity) % this.capacity]! >= from) n++;
    for (let k = this.count - n; k < this.count; k++) {
      const i = (start + k) % this.capacity;
      out.t.push(this.t[i]!);
      const pos = this.data.pos[i]!;
      const err = this.data.err[i]!;
      out.pos.push(pos);
      out.vel.push(this.data.vel[i]!);
      out.cur.push(this.data.cur[i]!);
      out.err.push(err);
      out.out.push(this.data.out[i]!);
      out.target.push(pos + err);
    }
    return out;
  }
}

/** The part of a series with `from ≤ t ≤ to` (the zoomed, visible stretch). */
export function slice(series: Series, from: number, to: number): Series {
  const out = emptySeries();
  for (let i = 0; i < series.t.length; i++) {
    const t = series.t[i]!;
    if (t < from || t > to) continue;
    out.t.push(t);
    out.pos.push(series.pos[i]!);
    out.vel.push(series.vel[i]!);
    out.cur.push(series.cur[i]!);
    out.err.push(series.err[i]!);
    out.out.push(series.out[i]!);
    out.target.push(series.target[i]!);
  }
  return out;
}

/** Seconds of data in a series: newest minus oldest time (0 with fewer than 2 samples). */
export function span(series: Series): number {
  return series.t.length < 2 ? 0 : series.t[series.t.length - 1]! - series.t[0]!;
}
