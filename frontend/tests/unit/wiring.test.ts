/**
 * Phase 7 (area E): the wiring diagram's layout and its text version
 * (`src/editor/hardware/wiring.ts`), on wirings the backend made
 * (`backend/tests/data/sketch/frontend_wiring_*.json`, kept in step by
 * `backend/tests/test_wiring.py`). The SVG itself is drawn in a browser by
 * the e2e test (`hardware-setup-v2.spec.ts`).
 */
import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import type { WiringV2Json } from '../../src/api/rest';
import { WIRE_STYLE, describeWiring, layoutWiring } from '../../src/editor/hardware/wiring';

const repo = new URL('../../../', import.meta.url);
const load = (name: string): WiringV2Json =>
  JSON.parse(readFileSync(new URL(`backend/tests/data/sketch/frontend_wiring_${name}.json`, repo), 'utf-8')) as WiringV2Json;
const STEPPER = load('tmc2209');
const BENCH = load('bench');

const overlap = (a: { x: number; y: number; w: number; h: number }, b: typeof a): boolean =>
  a.x < b.x + b.w && b.x < a.x + a.w && a.y < b.y + b.h && b.y < a.y + a.h;

describe('the layout', () => {
  for (const [name, model] of [
    ['a stepper with a joint encoder', STEPPER],
    ["the owner's bench", BENCH],
  ] as const) {
    it(`places every box of ${name} without overlaps, inside the drawing`, () => {
      const layout = layoutWiring(model);
      expect(layout.nodes).toHaveLength(model.nodes.length);
      for (const [i, a] of layout.nodes.entries()) {
        expect(a.x).toBeGreaterThanOrEqual(0);
        expect(a.y).toBeGreaterThanOrEqual(0);
        expect(a.x + a.w).toBeLessThanOrEqual(layout.width);
        expect(a.y + a.h).toBeLessThanOrEqual(layout.height);
        for (const b of layout.nodes.slice(i + 1)) expect(overlap(a, b), `${a.id} and ${b.id}`).toBe(false);
      }
    });

    it(`routes every wire of ${name} as a path`, () => {
      const layout = layoutWiring(model);
      expect(layout.wires).toHaveLength(model.wires.length);
      for (const w of layout.wires) expect(w.d).toMatch(/^M[\d.-]+,[\d.-]+ H[\d.-]+ V[\d.-]+ H[\d.-]+$/);
    });
  }

  it('keeps columns in order left to right (the board first)', () => {
    const layout = layoutWiring(BENCH);
    const x = (kind: string) => layout.nodes.find((n) => n.kind === kind)!.x;
    expect(x('mcu')).toBeLessThan(x('driver'));
    expect(x('driver')).toBeLessThan(x('motor'));
  });
});

describe('the text version', () => {
  it('says every wire, and which are not mapped yet', () => {
    const lines = describeWiring(STEPPER);
    expect(lines.length).toBe(STEPPER.wires.length + STEPPER.notes.length);
    const missing = STEPPER.wires.filter((w) => w.missing).length;
    expect(missing).toBeGreaterThan(0);
    expect(lines.filter((l) => l.includes('not mapped yet'))).toHaveLength(missing);
    expect(lines.some((l) => l.includes(WIRE_STYLE.motor_power.label))).toBe(true);
  });

  it('has a style and a legend label for every kind of wire the backend sends', () => {
    for (const model of [STEPPER, BENCH]) for (const w of model.wires) expect(WIRE_STYLE[w.kind]?.label).toBeTruthy();
  });

  it('draws a missing wire dashed and red, unlike every other kind', () => {
    const { missing, ...rest } = WIRE_STYLE;
    expect(missing.dash).not.toBe('');
    for (const s of Object.values(rest)) expect(s.colour).not.toBe(missing.colour);
  });
});
