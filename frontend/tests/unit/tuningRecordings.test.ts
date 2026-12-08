/** P5-T8: this tab's recordings list, a reducer over `hw.recording` (ui/tuning/recordings.ts). */
import { describe, expect, it } from 'vitest';
import type { RecordingJson } from '../../src/api/messages';
import {
  fitChoices,
  MAX_KEPT,
  NO_RECORDINGS,
  parseSeconds,
  recordingWords,
  reduceRecordings,
  safeCsvHref,
  type RecordingsState,
} from '../../src/ui/tuning/recordings';

function rec(id: string, over: Partial<RecordingJson> = {}): RecordingJson {
  return {
    id,
    joints: ['shoulder', 'elbow'],
    fields: ['pos', 'vel'],
    seconds: 0,
    frames: 0,
    recording: true,
    csv: `/api/recordings/${id}.csv`,
    ...over,
  };
}

const start = (s: RecordingsState, r: RecordingJson, origin: 'record' | 'step' = 'record') =>
  reduceRecordings(s, { type: 'recording', recording: r, origin });

describe('reduceRecordings', () => {
  it('a start, then the unsolicited auto-stop updates the same entry', () => {
    let s = start(NO_RECORDINGS, rec('r1'));
    expect(s.active).toBe('r1');
    expect(s.items).toHaveLength(1);
    s = start(s, rec('r1', { recording: false, seconds: 2, frames: 1000 }));
    expect(s.active).toBeNull();
    expect(s.items).toHaveLength(1);
    expect(s.items[0]).toMatchObject({
      n: 1,
      origin: 'record',
      recording: { seconds: 2, frames: 1000, recording: false },
    });
  });

  it('newest first; a step adds its recording; numbers stay', () => {
    let s = start(NO_RECORDINGS, rec('r1', { recording: false }));
    s = start(s, rec('s1', { recording: false, joints: ['shoulder'] }), 'step');
    expect(s.items.map((i) => [i.recording.id, i.n, i.origin])).toEqual([
      ['s1', 2, 'step'],
      ['r1', 1, 'record'],
    ]);
    expect(s.active).toBeNull();
  });

  it('a new start stops the last one (one at a time)', () => {
    let s = start(NO_RECORDINGS, rec('r1'));
    s = start(s, rec('r2'));
    expect(s.active).toBe('r2');
    expect(s.items.find((i) => i.recording.id === 'r1')!.recording.recording).toBe(false);
  });

  it('a stop for another id leaves the active one alone', () => {
    let s = start(NO_RECORDINGS, rec('r2'));
    s = start(s, rec('old', { recording: false }));
    expect(s.active).toBe('r2');
  });

  it('a new server session: nothing records any more', () => {
    let s = start(NO_RECORDINGS, rec('r1'));
    s = reduceRecordings(s, { type: 'session' });
    expect(s.active).toBeNull();
    expect(s.items[0]!.recording.recording).toBe(false);
  });

  it(`keeps the last ${MAX_KEPT}, like the backend`, () => {
    let s = NO_RECORDINGS;
    for (let i = 1; i <= MAX_KEPT + 3; i++) s = start(s, rec(`r${i}`, { recording: false }));
    expect(s.items).toHaveLength(MAX_KEPT);
    expect(s.items[0]!.recording.id).toBe(`r${MAX_KEPT + 3}`);
    expect(s.items.at(-1)!.recording.id).toBe('r4');
  });
});

describe('words and choices', () => {
  it('a recording in words', () => {
    let s = start(NO_RECORDINGS, rec('r1', { recording: false, seconds: 2.04, frames: 1020 }));
    expect(recordingWords(s.items[0]!, (j) => j.toUpperCase())).toBe(
      'Recording 1 · 2 s · 1020 frames · SHOULDER and ELBOW',
    );
    s = start(s, rec('s', { recording: false, seconds: 0.8, frames: 400, joints: ['shoulder'] }), 'step');
    expect(recordingWords(s.items[0]!)).toBe('Recording 2 · 0.8 s · 400 frames · shoulder (step test)');
    s = start(s, rec('live', { seconds: 1 }));
    expect(recordingWords(s.items[0]!)).toMatch(/\(recording…\)$/);
  });

  it('a model is fitted to finished recordings with the joint in them', () => {
    let s = start(NO_RECORDINGS, rec('a', { recording: false, joints: ['elbow'] }));
    s = start(s, rec('b', { recording: false }));
    s = start(s, rec('c'));
    expect(fitChoices(s, 'shoulder').map((c) => c.recording.id)).toEqual(['b']);
    expect(fitChoices(s, 'elbow').map((c) => c.recording.id)).toEqual(['b', 'a']);
  });

  it('the optional length', () => {
    expect(parseSeconds('')).toEqual({ ok: true, seconds: undefined });
    expect(parseSeconds(' 2 ')).toEqual({ ok: true, seconds: 2 });
    for (const bad of ['0', '-1', '61', 'x']) expect(parseSeconds(bad).ok).toBe(false);
  });
});

describe('safeCsvHref (P5-H2)', () => {
  const ORIGIN = 'http://localhost:5173';
  it('a recordings path on this origin', () => {
    expect(safeCsvHref('/api/recordings/rec-3.csv', ORIGIN)).toBe('/api/recordings/rec-3.csv');
    expect(safeCsvHref('http://localhost:5173/api/recordings/rec-3.csv', ORIGIN)).toBe('/api/recordings/rec-3.csv');
  });
  it('anything else gives no link', () => {
    expect(safeCsvHref('https://evil.example/api/recordings/x.csv', ORIGIN)).toBeNull();
    expect(safeCsvHref('//evil.example/api/recordings/x.csv', ORIGIN)).toBeNull();
    expect(safeCsvHref('javascript:alert(1)', ORIGIN)).toBeNull();
    expect(safeCsvHref('/api/robots', ORIGIN)).toBeNull();
    expect(safeCsvHref('/api/recordings/../robots', ORIGIN)).toBeNull();
    expect(safeCsvHref('data:text/csv,1', ORIGIN)).toBeNull();
  });
});
