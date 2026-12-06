import { describe, expect, it } from 'vitest';
import type { PartShape } from '../../src/collision/shapes';
import { insideShape, makeHull, sampleShape } from '../../src/collision/shapes';

describe('insideShape', () => {
  it('box', () => {
    const s: PartShape = { type: 'box', hx: 0.1, hy: 0.2, hz: 0.3 };
    expect(insideShape(s, 0, 0, 0, 0)).toBe(true);
    expect(insideShape(s, 0.099, 0, 0, 0)).toBe(true);
    expect(insideShape(s, 0.099, 0, 0, 0.002)).toBe(false);
    expect(insideShape(s, 0.11, 0, 0, 0)).toBe(false);
  });

  it('tapered hollow cylinder', () => {
    const s: PartShape = { type: 'cyl', rTop: 0.05, rBot: 0.1, hy: 0.1, rInner: 0.02 };
    expect(insideShape(s, 0.09, -0.09, 0, 0)).toBe(true); // wide at the bottom
    expect(insideShape(s, 0.09, 0.09, 0, 0)).toBe(false); // narrow at the top
    expect(insideShape(s, 0.01, 0, 0, 0)).toBe(false); // in the bore
    expect(insideShape(s, 0.05, 0.11, 0, 0)).toBe(false); // above
  });

  it('hull with a hole', () => {
    const s = makeHull(0.07, 0.055, 0.3, 0.07, [{ x: 0, y: 0.3, r: 0.02 }]);
    expect(insideShape(s, 0, 0.15, 0, 0)).toBe(true);
    expect(insideShape(s, 0, 0.3, 0, 0)).toBe(false); // hole
    expect(insideShape(s, 0, 0.15, 0.04, 0)).toBe(false); // beyond the thickness
    expect(insideShape(s, 0.08, 0.15, 0, 0)).toBe(false); // outside the outline
  });
});

describe('sampleShape', () => {
  const shapes: PartShape[] = [
    { type: 'box', hx: 0.05, hy: 0.1, hz: 0.02 },
    { type: 'cyl', rTop: 0.03, rBot: 0.04, hy: 0.06, rInner: 0.01 },
    makeHull(0.06, 0.05, 0.38, 0.025, null),
  ];

  it.each(shapes.map((s) => [s.type, s] as const))('%s samples lie on the surface', (_, s) => {
    const pts = sampleShape(s);
    expect(pts.length).toBeGreaterThan(30);
    expect(pts.length % 3).toBe(0);
    for (let i = 0; i < pts.length; i += 3) {
      // A surface point is never strictly inside, even with a tiny tolerance.
      expect(insideShape(s, pts[i]!, pts[i + 1]!, pts[i + 2]!, 1e-6)).toBe(false);
    }
  });
});
