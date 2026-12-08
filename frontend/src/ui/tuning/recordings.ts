/**
 * This session's recordings (P5-T8, ADR-0012), without the DOM: a reducer
 * over the `hw.recording` messages (replies to `hw.record.start` / `stop`,
 * and the unsolicited one when a recording stops by itself) and the
 * recordings `hw.step_result` makes. The backend has no list endpoint, so
 * this list is what the browser has seen (tests/unit/tuningRecordings.test.ts).
 */
import type { RecordingJson } from '../../api/messages';
import { listWords } from '../capabilities';
import { fmtNumber } from './units';

/** The backend keeps the last 20 recordings (ADR-0012); older ids are gone. */
export const MAX_KEPT = 20;

export type RecordingOrigin = 'record' | 'step';

export interface RecordingEntry {
  recording: RecordingJson;
  /** What made it: Record / Stop, or a step test. */
  origin: RecordingOrigin;
  /** 1, 2, 3 … in the order this tab first saw them. */
  n: number;
}

export interface RecordingsState {
  /** Newest first, at most `MAX_KEPT`. */
  items: RecordingEntry[];
  /** The id still recording, else null. */
  active: string | null;
  next: number;
}

export type RecordingsEvent =
  | { type: 'recording'; recording: RecordingJson; origin: RecordingOrigin }
  /** A new server session: nothing of ours is recording any more. */
  | { type: 'session' };

export const NO_RECORDINGS: RecordingsState = { items: [], active: null, next: 1 };

export function reduceRecordings(s: RecordingsState, e: RecordingsEvent): RecordingsState {
  if (e.type === 'session') {
    return {
      ...s,
      active: null,
      items: s.items.map((it) =>
        it.recording.recording ? { ...it, recording: { ...it.recording, recording: false } } : it,
      ),
    };
  }
  const rec = e.recording;
  const old = s.items.find((it) => it.recording.id === rec.id);
  let items: RecordingEntry[];
  let next = s.next;
  if (old) {
    // An update of one we know (stopped, by request or by itself): it keeps its place and number.
    items = s.items.map((it) => (it === old ? { ...it, recording: rec } : it));
  } else {
    items = [{ recording: rec, origin: e.origin, n: next++ }, ...s.items].slice(0, MAX_KEPT);
  }
  let active = s.active;
  if (rec.recording) {
    // One at a time: a new start stops the last (WEBSOCKET_API.md §5).
    items = items.map((it) =>
      it.recording.id !== rec.id && it.recording.recording
        ? { ...it, recording: { ...it.recording, recording: false } }
        : it,
    );
    active = rec.id;
  } else if (active === rec.id) {
    active = null;
  }
  return { items, active, next };
}

/** One recording in words: `Recording 2 · 2 s · 1000 frames · shoulder and elbow (step test)`. */
export function recordingWords(e: RecordingEntry, labelOf: (joint: string) => string = (j) => j): string {
  const r = e.recording;
  const parts = [`Recording ${e.n}`, `${fmtNumber(r.seconds, 1)} s`, `${r.frames} frames`];
  if (r.joints.length) parts.push(listWords(r.joints.map(labelOf)));
  const tail = r.recording ? ' (recording…)' : e.origin === 'step' ? ' (step test)' : '';
  return `${parts.join(' · ')}${tail}`;
}

/** Finished recordings with this joint in them, newest first: what a model can be fitted to. */
export function fitChoices(s: RecordingsState, joint: string): RecordingEntry[] {
  return s.items.filter((it) => !it.recording.recording && it.recording.joints.includes(joint));
}

export type SecondsCheck = { ok: true; seconds: number | undefined } | { ok: false; error: string };

/** The optional length typed for Record: empty means the backend's 60 s. */
export function parseSeconds(text: string): SecondsCheck {
  const trimmed = text.trim();
  if (trimmed === '') return { ok: true, seconds: undefined };
  const v = Number(trimmed);
  if (!Number.isFinite(v) || v <= 0 || v > 60) {
    return { ok: false, error: 'The length must be a number of seconds from 0.1 to 60 (or empty for 60).' };
  }
  return { ok: true, seconds: v };
}

/** The recordings route: the only place a Download CSV link may point to. */
export const RECORDINGS_PATH = '/api/recordings/';

/**
 * `recording.csv` as a link, only when it is a path of this app's recordings
 * route on this origin (defence in depth: the backend sends
 * `/api/recordings/{id}.csv`). Null: don't offer a link.
 */
export function safeCsvHref(csv: string, origin: string): string | null {
  let url: URL;
  try {
    url = new URL(csv, origin);
  } catch {
    return null;
  }
  if (url.origin !== new URL(origin).origin) return null;
  if (!url.pathname.startsWith(RECORDINGS_PATH) || url.pathname.includes('..')) return null;
  return `${url.pathname}${url.search}`;
}
