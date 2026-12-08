/**
 * Keyboard rules of the telemetry dock (P5-T7), apart from the DOM so they
 * are unit-tested: the `P` key (Pause / Resume) and the resize separator's
 * arrow keys.
 */

/** Input types where a key press isn't typing: `P` still pauses there. */
const NOT_TYPING = new Set(['checkbox', 'radio', 'range', 'button', 'submit', 'reset', 'color', 'file', 'image']);

interface TargetLike {
  tagName?: string;
  type?: string;
  isContentEditable?: boolean;
  closest?: (selector: string) => unknown;
}

/** True when a key press goes into a text field (input, textarea, select, contenteditable). */
export function isTyping(target: unknown): boolean {
  if (!target || typeof target !== 'object') return false;
  const t = target as TargetLike;
  if (t.isContentEditable) return true;
  const tag = (t.tagName ?? '').toUpperCase();
  if (tag === 'TEXTAREA' || tag === 'SELECT') return true;
  return tag === 'INPUT' && !NOT_TYPING.has((t.type ?? 'text').toLowerCase());
}

export interface KeyLike {
  key: string;
  ctrlKey: boolean;
  metaKey: boolean;
  altKey: boolean;
  repeat?: boolean;
  target: unknown;
}

/**
 * `P` toggles Pause / Resume while the dock's charts are showing, unless the
 * user is typing, holds a modifier, or is inside a dialog (the connect wizard).
 */
export function isPauseKey(ev: KeyLike, chartsShowing: boolean): boolean {
  if (!chartsShowing || ev.repeat || ev.ctrlKey || ev.metaKey || ev.altKey) return false;
  if (ev.key !== 'p' && ev.key !== 'P') return false;
  if (isTyping(ev.target)) return false;
  const t = ev.target as TargetLike | null;
  return !(t && typeof t.closest === 'function' && t.closest('dialog'));
}

export const RESIZE_STEP = 20;
export const RESIZE_BIG_STEP = 80;

/**
 * The dock's height after a key on the resize separator (px), or null for a
 * key it doesn't use. Up makes it taller (the dock grows upwards), Down
 * shorter, Shift for bigger steps, Home / End for the smallest and largest.
 */
export function resizeByKey(height: number, key: string, shift: boolean, min: number, max: number): number | null {
  const step = shift ? RESIZE_BIG_STEP : RESIZE_STEP;
  let next: number;
  switch (key) {
    case 'ArrowUp':
    case 'ArrowRight':
      next = height + step;
      break;
    case 'ArrowDown':
    case 'ArrowLeft':
      next = height - step;
      break;
    case 'Home':
      next = min;
      break;
    case 'End':
      next = max;
      break;
    default:
      return null;
  }
  return clampHeight(next, min, max);
}

export function clampHeight(height: number, min: number, max: number): number {
  return Math.round(Math.min(Math.max(height, min), Math.max(min, max)));
}

/** The median of some numbers (NaN for none): the dock's `setData` time. */
export function median(values: readonly number[]): number {
  if (!values.length) return Number.NaN;
  const s = [...values].sort((a, b) => a - b);
  const mid = s.length >> 1;
  return s.length % 2 ? s[mid]! : (s[mid - 1]! + s[mid]!) / 2;
}
