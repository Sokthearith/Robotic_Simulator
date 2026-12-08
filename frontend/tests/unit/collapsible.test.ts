/**
 * Phase 7 (area E): the collapsible panels' memory (`src/ui/collapsible.ts`).
 * The panels themselves are native `<details>`; the e2e test
 * (`hardware-setup-v2.spec.ts`) opens and closes them in a browser.
 */
import { describe, expect, it } from 'vitest';
import { PanelMemory, type StateStore } from '../../src/ui/collapsible';

function store(initial: Record<string, string> = {}): StateStore & { data: Record<string, string> } {
  const data = { ...initial };
  return {
    data,
    getItem: (key) => data[key] ?? null,
    setItem: (key, value) => {
      data[key] = value;
    },
  };
}

describe('the panel memory', () => {
  it('falls back to the default until a panel is toggled, then remembers it', () => {
    const s = store();
    const memory = new PanelMemory('page', s);
    expect(memory.isOpen('a', true)).toBe(true);
    expect(memory.isOpen('a', false)).toBe(false);
    memory.remember('a', false);
    memory.remember('b', true);
    expect(new PanelMemory('page', s).isOpen('a', true)).toBe(false);
    expect(new PanelMemory('page', s).isOpen('b', false)).toBe(true);
    expect(JSON.parse(s.data['page']!)).toEqual({ a: false, b: true });
  });

  it('keeps sections apart', () => {
    const s = store();
    new PanelMemory('one', s).remember('a', false);
    expect(new PanelMemory('two', s).isOpen('a', true)).toBe(true);
  });

  it('shrugs off broken or blocked storage', () => {
    expect(new PanelMemory('page', store({ page: '{not json' })).isOpen('a', true)).toBe(true);
    expect(new PanelMemory('page', store({ page: '{"a":"yes"}' })).isOpen('a', false)).toBe(false);
    const full: StateStore = {
      getItem: () => null,
      setItem: () => {
        throw new Error('QuotaExceededError');
      },
    };
    expect(() => new PanelMemory('page', full).remember('a', true)).not.toThrow();
    const none = new PanelMemory('page', null);
    none.remember('a', false);
    expect(none.isOpen('a', true)).toBe(true);
  });
});
