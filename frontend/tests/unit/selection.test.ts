import { describe, expect, it } from 'vitest';
import { Store, createEditorState } from '../../src/editor/selection';

describe('Store', () => {
  it('tells every listener about a change, once, with the old value', () => {
    const store = new Store<number>(1);
    const seen: [number, number][] = [];
    store.subscribe((value, previous) => seen.push([value, previous]));
    store.set(2);
    store.set(2); // no change: nobody is told
    store.set(3);
    expect(store.get()).toBe(3);
    expect(seen).toEqual([
      [2, 1],
      [3, 2],
    ]);
  });

  it('stops telling a listener once it unsubscribes', () => {
    const store = new Store<string | null>(null);
    const seen: (string | null)[] = [];
    const stop = store.subscribe((value) => seen.push(value));
    store.set('shoulder');
    stop();
    store.set('elbow');
    expect(seen).toEqual(['shoulder']);
  });

  it('a failing listener does not keep the change from the others', () => {
    const store = new Store(0);
    const seen: number[] = [];
    store.subscribe(() => {
      throw new Error('view broke');
    });
    store.subscribe((value) => seen.push(value));
    expect(() => store.set(1)).toThrow('view broke');
    expect(store.get()).toBe(1);
    expect(seen).toEqual([1]);
  });

  it('a listener may unsubscribe while it is being called', () => {
    const store = new Store(0);
    const seen: number[] = [];
    const stop = store.subscribe(() => stop());
    store.subscribe((value) => seen.push(value));
    store.set(1);
    store.set(2);
    expect(seen).toEqual([1, 2]);
  });
});

describe('createEditorState', () => {
  it('starts empty, and each page gets its own state', () => {
    const a = createEditorState();
    const b = createEditorState();
    expect([a.selection.get(), a.draft.get(), a.preview.get()]).toEqual([null, null, null]);
    a.selection.set({ name: 'shoulder', source: 'table' });
    expect(b.selection.get()).toBeNull();
  });

  it('a new selection object of the same joint still notifies (another view picked it)', () => {
    const { selection } = createEditorState();
    const sources: string[] = [];
    selection.subscribe((s) => sources.push(s?.source ?? 'none'));
    selection.set({ name: 'elbow', source: 'table' });
    selection.set({ name: 'elbow', source: 'diagram' });
    selection.set(null);
    expect(sources).toEqual(['table', 'diagram', 'none']);
  });
});
