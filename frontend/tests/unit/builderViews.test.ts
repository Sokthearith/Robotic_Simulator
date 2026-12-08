import { describe, expect, it } from 'vitest';
import type { EditorDraft, EditorPreview } from '../../src/api/messages';
import { statRows, statScale } from '../../src/editor/builder/stats';
import { LatestSync } from '../../src/editor/builder/sync';
import { buildParts, multiply, originMatrix } from '../../src/editor/preview/parts';
import { sortUrdfPick } from '../../src/editor/table/files';

const stats = (reach: number, z: [number, number], dof = 3) => ({ dof, reach, horizontal_reach: reach * 0.9, z_range: z });

describe('stat bars', () => {
  it('shows mm and a count, with ▲/▼ against the last stats', () => {
    const before = stats(0.5, [0, 0.4]);
    const rows = statRows(stats(0.62, [0, 0.4], 4), before, 1000);
    const by = Object.fromEntries(rows.map((r) => [r.key, r]));
    expect(by['dof']).toMatchObject({ text: '4', change: 'up', delta: '+1' });
    expect(by['reach']).toMatchObject({ text: '620 mm', change: 'up', delta: '+120 mm', fraction: 0.62 });
    expect(by['vertical']).toMatchObject({ text: '400 mm', change: null, delta: '' });
    const down = statRows(before, stats(0.62, [0, 0.4], 4), 1000);
    expect(down.find((r) => r.key === 'reach')).toMatchObject({ change: 'down', delta: '−120 mm' });
  });

  it('has no arrows without earlier stats; the scale fits the reach', () => {
    expect(statRows(stats(0.5, [0, 1]), null, 500).every((r) => r.change === null)).toBe(true);
    expect(statScale(stats(0.1, [0, 0]))).toBe(500);
    expect(statScale(stats(0.73, [0, 0]))).toBe(1000);
  });
});

describe('LatestSync', () => {
  it('keeps one request out and only the newest waiting', async () => {
    const seen: number[] = [];
    const replies: number[] = [];
    let release: (() => void)[] = [];
    const sync = new LatestSync<number, number>(
      (n) =>
        new Promise((resolve) => {
          seen.push(n);
          release.push(() => resolve(n * 10));
        }),
      (reply) => replies.push(reply),
      () => undefined,
    );
    sync.request(1);
    sync.request(2);
    sync.request(3);
    expect(seen).toEqual([1]);
    release.shift()!();
    await new Promise((r) => setTimeout(r, 0));
    expect(seen).toEqual([1, 3]);
    sync.cancel(); // the reply to 3 is dropped
    release.shift()!();
    await new Promise((r) => setTimeout(r, 0));
    expect(replies).toEqual([10]);
    expect(sync.idle).toBe(true);
    release = [];
  });
});

describe('preview parts', () => {
  it('turns an origin into a matrix (URDF rpy) and composes matrices', () => {
    const m = originMatrix({ xyz: ['100mm', 0, 0], rpy: [0, 0, '90deg'] });
    expect(m[3]).toBeCloseTo(0.1);
    expect(m[0]).toBeCloseTo(0);
    expect(m[4]).toBeCloseTo(1); // x turns onto y
    const shifted = multiply(m, originMatrix({ xyz: [0.1, 0, 0] }));
    expect(shifted[3]).toBeCloseTo(0.1);
    expect(shifted[7]).toBeCloseTo(0.1);
  });

  it('places each part in its link frame, with its material colour', () => {
    const draft: EditorDraft = {
      materials: { m: { color: '#123456' } },
      links: [
        {
          name: 'link_1',
          visuals: [
            { name: 'build housing', shape: 'part', kind: 'housing', params: { radius: 0.04, length: 0.1 }, material: 'm', origin: { xyz: [0, 0, 0.05] } },
            { name: 'plain', shape: 'box', size: [1, 1, 1] },
          ],
        },
        { name: 'missing', visuals: [{ shape: 'part', kind: 'plate' }] },
      ],
    };
    const frame = [1, 0, 0, 0.2, 0, 1, 0, 0, 0, 0, 1, 0.3, 0, 0, 0, 1];
    const reply = { frames: [{ name: 'link_1', matrix: frame }] } as unknown as EditorPreview;
    const parts = buildParts(draft, reply);
    expect(parts).toHaveLength(1);
    expect(parts[0]).toMatchObject({ kind: 'housing', radius: 0.04, length: 0.1, color: '#123456' });
    expect(parts[0]!.matrix[3]).toBeCloseTo(0.2);
    expect(parts[0]!.matrix[11]).toBeCloseTo(0.35);
    expect(buildParts(draft, null)).toEqual([]);
  });
});

describe('URDF import with meshes', () => {
  const file = (name: string, size = 10) => new File([new Uint8Array(size)], name);

  it('takes one URDF and its STL, OBJ or GLB meshes', () => {
    const pick = sortUrdfPick([file('a.stl'), file('robot.urdf'), file('b.OBJ')]);
    expect(typeof pick).toBe('object');
    if (typeof pick === 'object') {
      expect(pick.urdf.name).toBe('robot.urdf');
      expect(pick.meshes.map((f) => f.name)).toEqual(['a.stl', 'b.OBJ']);
    }
  });

  it('says why a pick is refused', () => {
    expect(sortUrdfPick([file('a.stl')])).toMatch(/Pick a \.urdf/);
    expect(sortUrdfPick([file('a.urdf'), file('b.urdf')])).toMatch(/one URDF/);
    expect(sortUrdfPick([file('a.urdf'), file('notes.txt')])).toMatch(/STL, OBJ or GLB/);
    expect(sortUrdfPick([file('a.urdf'), file('big.stl', 6 * 1024 * 1024)])).toMatch(/5 MB/);
  });
});
