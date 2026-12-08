/** P7-T11: dragging the IK target sends `ik.solve` at most 30 times a second (viewer/drag.ts). */
import { describe, expect, it } from 'vitest';
import { DRAG_IK_HZ, RateGate } from '../../src/viewer/drag';

describe('RateGate', () => {
  it('lets the first one through, then one per interval', () => {
    const gate = new RateGate(DRAG_IK_HZ);
    expect(gate.intervalMs).toBeCloseTo(1000 / 30, 9);
    expect(gate.ready(0)).toBe(true);
    gate.mark(0);
    expect(gate.ready(10)).toBe(false);
    expect(gate.ready(33)).toBe(false);
    expect(gate.ready(34)).toBe(true);
  });

  it('never more than 30 a second however often the gizmo moves (a 240 Hz mouse)', () => {
    const gate = new RateGate(DRAG_IK_HZ);
    let sent = 0;
    for (let t = 0; t < 1000; t += 1000 / 240) {
      if (gate.ready(t)) {
        gate.mark(t);
        sent++;
      }
    }
    expect(sent).toBeLessThanOrEqual(30);
    expect(sent).toBeGreaterThanOrEqual(24);
  });
});
