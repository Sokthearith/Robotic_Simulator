/**
 * P5-T7: the dock's keyboard rules (`P`, the resize separator), its empty
 * states, the median, and the Basic / Advanced store (`ui/viewMode.ts`).
 */
import { describe, expect, it, vi } from 'vitest';
import { emptyState } from '../../src/ui/graphs/empty';
import {
  clampHeight,
  isPauseKey,
  isTyping,
  median,
  RESIZE_BIG_STEP,
  RESIZE_STEP,
  resizeByKey,
} from '../../src/ui/graphs/keys';
import { VIEW_STORAGE_KEY, ViewMode, type ViewStorage } from '../../src/ui/viewMode';

function key(
  k: string,
  target: unknown = { tagName: 'BODY' },
  mods: Partial<{ ctrlKey: boolean; metaKey: boolean; altKey: boolean; repeat: boolean }> = {},
) {
  return { key: k, ctrlKey: false, metaKey: false, altKey: false, repeat: false, target, ...mods };
}

describe('the P key', () => {
  it('toggles while the charts show', () => {
    expect(isPauseKey(key('p'), true)).toBe(true);
    expect(isPauseKey(key('P'), true)).toBe(true);
  });

  it('does nothing while the dock is closed or in Basic mode', () => {
    expect(isPauseKey(key('p'), false)).toBe(false);
  });

  it('other keys, modifiers and auto-repeat are ignored', () => {
    expect(isPauseKey(key('o'), true)).toBe(false);
    expect(isPauseKey(key('p', undefined, { ctrlKey: true }), true)).toBe(false);
    expect(isPauseKey(key('p', undefined, { metaKey: true }), true)).toBe(false);
    expect(isPauseKey(key('p', undefined, { altKey: true }), true)).toBe(false);
    expect(isPauseKey(key('p', undefined, { repeat: true }), true)).toBe(false);
  });

  it('is ignored while typing in an input', () => {
    expect(isPauseKey(key('p', { tagName: 'INPUT', type: 'text' }), true)).toBe(false);
    expect(isPauseKey(key('p', { tagName: 'INPUT', type: 'number' }), true)).toBe(false);
    expect(isPauseKey(key('p', { tagName: 'TEXTAREA' }), true)).toBe(false);
    expect(isPauseKey(key('p', { tagName: 'SELECT' }), true)).toBe(false);
    expect(isPauseKey(key('p', { tagName: 'DIV', isContentEditable: true }), true)).toBe(false);
  });

  it('works on a checkbox, a slider or a button (not typing)', () => {
    expect(isPauseKey(key('p', { tagName: 'INPUT', type: 'checkbox' }), true)).toBe(true);
    expect(isPauseKey(key('p', { tagName: 'INPUT', type: 'range' }), true)).toBe(true);
    expect(isPauseKey(key('p', { tagName: 'BUTTON' }), true)).toBe(true);
    expect(isTyping(null)).toBe(false);
  });

  it('is ignored inside a dialog (the connect wizard)', () => {
    const inDialog = { tagName: 'BUTTON', closest: (sel: string) => (sel === 'dialog' ? {} : null) };
    expect(isPauseKey(key('p', inDialog), true)).toBe(false);
    const outside = { tagName: 'BUTTON', closest: () => null };
    expect(isPauseKey(key('p', outside), true)).toBe(true);
  });
});

describe('the resize separator', () => {
  it('arrow keys step, Shift steps more, Home/End go to the ends', () => {
    expect(resizeByKey(300, 'ArrowUp', false, 180, 600)).toBe(300 + RESIZE_STEP);
    expect(resizeByKey(300, 'ArrowDown', false, 180, 600)).toBe(300 - RESIZE_STEP);
    expect(resizeByKey(300, 'ArrowUp', true, 180, 600)).toBe(300 + RESIZE_BIG_STEP);
    expect(resizeByKey(300, 'Home', false, 180, 600)).toBe(180);
    expect(resizeByKey(300, 'End', false, 180, 600)).toBe(600);
  });

  it('stays within min and max; other keys are not its', () => {
    expect(resizeByKey(590, 'ArrowUp', true, 180, 600)).toBe(600);
    expect(resizeByKey(190, 'ArrowDown', true, 180, 600)).toBe(180);
    expect(resizeByKey(300, 'Enter', false, 180, 600)).toBeNull();
    expect(clampHeight(100, 180, 120)).toBe(180); // a tiny window: min wins
  });
});

describe('median', () => {
  it('odd, even, empty', () => {
    expect(median([5, 1, 3])).toBe(3);
    expect(median([4, 1, 3, 2])).toBe(2.5);
    expect(median([])).toBeNaN();
  });
});

describe('empty states: each offers its next action', () => {
  const dev = { device: 'dev1', telemetry: ['pos', 'err'] };
  it('no device: connect one', () => {
    expect(emptyState({ devices: [], mapped: [], selected: [], withData: [] })).toMatchObject({
      title: 'No telemetry yet.',
      action: 'connect',
    });
  });
  it('connected, nothing mapped: the wizard', () => {
    expect(emptyState({ devices: [dev], mapped: [], selected: [], withData: [] })?.action).toBe('map');
  });
  it('mapped, nothing chosen: tick a joint', () => {
    const s = emptyState({ devices: [dev], mapped: [{ joint: 'q1', device: 'dev1' }], selected: [], withData: [] });
    expect(s?.text).toMatch(/Tick a joint/);
  });
  it('chosen, no frame yet: waiting', () => {
    const s = emptyState({ devices: [dev], mapped: [{ joint: 'q1', device: 'dev1' }], selected: ['q1'], withData: [] });
    expect(s?.title).toBe('Waiting for telemetry…');
  });
  it('a device that streams nothing says so', () => {
    const s = emptyState({
      devices: [{ device: 'dev1', telemetry: [] }],
      mapped: [{ joint: 'q1', device: 'dev1' }],
      selected: ['q1'],
      withData: [],
    });
    expect(s?.text).toMatch(/dev1 sends no telemetry/);
  });
  it('data: no empty state', () => {
    expect(
      emptyState({ devices: [dev], mapped: [{ joint: 'q1', device: 'dev1' }], selected: ['q1'], withData: ['q1'] }),
    ).toBeNull();
  });
});

describe('Basic / Advanced (viewMode)', () => {
  function memory(initial: Record<string, string> = {}): ViewStorage & { data: Record<string, string> } {
    const data = { ...initial };
    return { data, getItem: (k) => data[k] ?? null, setItem: (k, v) => void (data[k] = v) };
  }

  it('Basic by default, on <html data-view>', () => {
    const root = { dataset: {} as Record<string, string | undefined> };
    const v = new ViewMode(memory(), root);
    expect(v.advanced).toBe(false);
    expect(root.dataset.view).toBe('basic');
  });

  it('remembers Advanced in localStorage', () => {
    const store = memory();
    const root = { dataset: {} as Record<string, string | undefined> };
    new ViewMode(store, root).set(true);
    expect(store.data[VIEW_STORAGE_KEY]).toBe('true');
    expect(root.dataset.view).toBe('advanced');
    expect(new ViewMode(store, null).advanced).toBe(true);
  });

  it('subscribers hear the value now and every change; unsubscribe stops it', () => {
    const v = new ViewMode(memory(), null);
    const seen = vi.fn();
    const off = v.subscribe(seen);
    v.toggle();
    v.set(true); // no change: no call
    off();
    v.toggle();
    expect(seen.mock.calls).toEqual([[false], [true]]);
  });

  it('a browser that refuses storage still works (Basic, then in memory)', () => {
    const broken: ViewStorage = {
      getItem: () => {
        throw new Error('SecurityError');
      },
      setItem: () => {
        throw new Error('QuotaExceededError');
      },
    };
    const v = new ViewMode(broken, null);
    expect(v.advanced).toBe(false);
    v.set(true);
    expect(v.advanced).toBe(true);
    expect(new ViewMode(null, null).advanced).toBe(false);
  });
});
