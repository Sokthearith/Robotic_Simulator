import { describe, expect, it } from 'vitest';
import { DEFAULT_PLACE, isCanonical, parseRoute, routeHash } from '../../src/shell/router';

describe('shell router (Phase 8, ADR-0031)', () => {
  it('reads the four places and their sub-paths', () => {
    expect(parseRoute('#/build')).toEqual({ place: 'build', sub: '' });
    expect(parseRoute('#/build/hardware')).toEqual({ place: 'build', sub: 'hardware' });
    expect(parseRoute('#/lab/')).toEqual({ place: 'lab', sub: '' });
    expect(parseRoute('#/Hardware')).toEqual({ place: 'hardware', sub: '' });
    expect(parseRoute('#/simulate/a/b')).toEqual({ place: 'simulate', sub: 'a/b' });
  });

  it('sends anything else to the default place', () => {
    expect(DEFAULT_PLACE).toBe('simulate');
    for (const hash of ['', '#', '#/', '#diagram', '#/nowhere', '#/editor']) {
      expect(parseRoute(hash)).toEqual({ place: 'simulate', sub: '' });
    }
  });

  it('writes routes back, and knows a canonical hash', () => {
    expect(routeHash({ place: 'build', sub: 'diagram' })).toBe('#/build/diagram');
    expect(routeHash({ place: 'lab', sub: '' })).toBe('#/lab');
    expect(isCanonical('#/build/diagram')).toBe(true);
    expect(isCanonical('#/simulate')).toBe(true);
    expect(isCanonical('')).toBe(false);
    expect(isCanonical('#diagram')).toBe(false);
    expect(isCanonical('#/lab/')).toBe(false);
  });
});
