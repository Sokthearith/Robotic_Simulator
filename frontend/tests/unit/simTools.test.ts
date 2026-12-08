/** P7-T11: the jog pad's requests, the workspace cloud and the collision list (ui/sim/, viewer/cloud.ts). */
import { describe, expect, it } from 'vitest';
import type { IkResult, WorkspaceJson } from '../../src/api/messages';
import { touchingPairs } from '../../src/ui/sim/collisionHud';
import { canTurn, effectiveStep, jogRequest, jogWords, type JogSettings } from '../../src/ui/sim/jog';
import { workspaceWords } from '../../src/ui/sim/workspace';
import { createCloud, heightColor } from '../../src/viewer/cloud';

const sim: JogSettings = { frame: 'world', stepMm: 10, stepDeg: 15, hardware: false };

describe('jog', () => {
  it('a step along an axis in metres, a turn in radians, in the chosen frame', () => {
    expect(jogRequest('x', 1, sim)).toEqual({ type: 'ik.jog', frame: 'world', dxyz: [0.01, 0, 0] });
    expect(jogRequest('z', -1, { ...sim, frame: 'tool', stepMm: 50 })).toEqual({ type: 'ik.jog', frame: 'tool', dxyz: [0, 0, -0.05] });
    const turn = jogRequest('ry', 1, sim, 'tcp');
    expect(turn).toMatchObject({ type: 'ik.jog', frame: 'world', ee: 'tcp' });
    expect(turn.drpy![1]).toBeCloseTo((15 * Math.PI) / 180, 12);
    expect(turn.dxyz).toBeUndefined();
  });

  it('never asks hardware for more than 5 mm or 5°', () => {
    const hw = { ...sim, hardware: true, stepMm: 50 };
    expect(effectiveStep('y', hw)).toBe(5);
    expect(effectiveStep('rz', hw)).toBe(5);
    expect(effectiveStep('y', { ...hw, stepMm: 2 })).toBe(2);
    expect(jogRequest('y', -1, hw).dxyz).toEqual([0, -0.005, 0]);
    expect(effectiveStep('y', sim)).toBe(10);
  });

  it('turning needs ik.orientation: full', () => {
    expect(canTurn({ ik: { orientation: 'full' } })).toBe(true);
    expect(canTurn({ ik: { orientation: 'tool_down' } })).toBe(false);
    expect(canTurn({ ik: {} })).toBe(false);
  });

  it('says where the tool went, or how far short it stopped', () => {
    const res: IkResult = {
      v: 1,
      type: 'ik.result',
      ok: true,
      ee: 'tcp',
      q: [],
      requested: [0.3, 0, 0.2],
      target: [0.3, -0.01, 0.2],
      clamped: false,
      error_m: 0,
      tilt_rad: 0,
      iterations: 1,
      solver: 'x',
      ms: 1,
    };
    expect(jogWords(res)).toBe('Tool at +300.0, -10.0, +200.0 mm.');
    expect(jogWords({ ...res, ok: false, error_m: 0.0042 })).toContain('4.2 mm short');
  });
});

describe('workspace cloud', () => {
  const w: WorkspaceJson = {
    points: [
      [0.1, 0, -0.1],
      [0.2, 0.1, 0.2],
      [0, 0.3, 0.5],
    ],
    reach: 0.62,
    horizontal_reach: 0.42,
    z_range: [-0.1, 0.5],
  };

  it('colours low points blue and high points red', () => {
    const [lr, , lb] = heightColor(-0.1, -0.1, 0.5);
    const [hr, , hb] = heightColor(0.5, -0.1, 0.5);
    expect(lb).toBeGreaterThan(lr);
    expect(hr).toBeGreaterThan(hb);
    // Out of range is clamped; a flat cloud gets the middle colour.
    expect(heightColor(9, -0.1, 0.5)).toEqual(heightColor(0.5, -0.1, 0.5));
    expect(heightColor(0, 0, 0)).toEqual(heightColor(0.2, -0.1, 0.5));
  });

  it('builds one point per sample, Z-up, with a colour each', () => {
    const cloud = createCloud(w.points, w.z_range);
    const pos = cloud.geometry.getAttribute('position');
    expect(pos.count).toBe(3);
    expect([pos.getX(2), pos.getY(2), pos.getZ(2)].map((v) => Number(v.toFixed(6)))).toEqual([0, 0.3, 0.5]);
    expect(cloud.geometry.getAttribute('color').count).toBe(3);
  });

  it('says the reach and the height range in mm', () => {
    expect(workspaceWords(w)).toBe(
      '3 reachable points. Reach 620 mm (420 mm across the floor), height −100 to +500 mm. Low points are blue, high ones red.',
    );
    expect(workspaceWords({ ...w, z_range: [0.15, 0.15] })).toBe(
      '3 reachable points. Reach 620 mm (420 mm across the floor), all at height +150 mm.',
    );
  });
});

describe('collision list', () => {
  it('lists each touching pair once, in a stable order', () => {
    expect(
      touchingPairs([
        { a: 'upper_arm', b: 'floor' },
        { a: 'floor', b: 'upper_arm' },
        { a: 'base', b: 'forearm' },
      ]),
    ).toEqual(['base ↔ forearm', 'floor ↔ upper_arm']);
    expect(touchingPairs([])).toEqual([]);
  });
});
