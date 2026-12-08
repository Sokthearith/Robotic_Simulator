import { describe, expect, it } from 'vitest';
import type { EditorDraft, EditorPreview } from '../../src/api/messages';
import { buildSkeleton, reach, transformPoint } from '../../src/editor/preview/skeleton';
import { PreviewSync, sweepPose } from '../../src/editor/preview/sync';
import { customTemplate } from '../../src/editor/table/draft';
import { EditorSession } from '../../src/editor/table/session';

/** A row-major translation. */
const at = (x: number, y: number, z: number): number[] => [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1];

/** The backend's reply for `customTemplate()` at home (P6-T6, recorded). */
function templateReply(): EditorPreview {
  return {
    frames: [
      { name: 'base', matrix: at(0, 0, 0) },
      { name: 'link_1', matrix: at(0, 0, 0.12) },
      { name: 'link_2', matrix: at(0.2, 0, 0.12) },
      { name: 'link_3', matrix: at(0.35, 0, 0.12) },
    ],
    joints: [
      { name: 'joint_1', type: 'revolute', origin: [0, 0, 0.12], axis: [0, 0, 1] },
      { name: 'joint_2', type: 'revolute', origin: [0.2, 0, 0.12], axis: [0, 0, 1] },
      { name: 'joint_3', type: 'revolute', origin: [0.35, 0, 0.12], axis: [0, 0, 1] },
    ],
    dh_frames: [
      { name: 'joint_1', matrix: at(0.2, 0, 0.12) },
      { name: 'joint_2', matrix: at(0.35, 0, 0.12) },
      { name: 'joint_3', matrix: at(0.43, 0, 0.12) },
    ],
    problems: [],
    warnings: [],
  };
}

describe('the preview stick figure', () => {
  it('joins the base, the joint origins and the D-H frames, and hangs the tool on the last frame', () => {
    const s = buildSkeleton(customTemplate(), templateReply())!;
    expect(s.bones).toEqual([
      [
        [0, 0, 0],
        [0, 0, 0.12],
      ],
      [
        [0, 0, 0.12],
        [0.2, 0, 0.12],
      ],
      [
        [0.2, 0, 0.12],
        [0.35, 0, 0.12],
      ],
      [
        [0.35, 0, 0.12],
        [0.43, 0, 0.12],
      ],
    ]);
    expect(s.tools).toEqual([{ name: 'tool', position: [0.43, 0, 0.12] }]);
    expect(s.joints.map((j) => [j.tag, j.type, j.origin])).toEqual([
      ['J1', 'revolute', [0, 0, 0.12]],
      ['J2', 'revolute', [0.2, 0, 0.12]],
      ['J3', 'revolute', [0.35, 0, 0.12]],
    ]);
    expect(s.frames.map((f) => f.label)).toEqual(['{0}', '{1}', '{2}', '{3}']);
    expect(reach(s)).toBeCloseTo(Math.hypot(0.43, 0.12), 12);
  });

  it('draws link frames for a robot without D-H rows, and an origin chain link to link', () => {
    const draft: EditorDraft = {
      base_link: 'base',
      joints: [
        { name: 'q1', type: 'revolute', parent: 'base', child: 'l1', origin: { xyz: [0, 0, 0.1] }, axis: [0, 0, 1] },
        { name: 'q2', type: 'prismatic', parent: 'l1', child: 'l2', origin: { xyz: [0.3, 0, 0] }, axis: [0, 0, -1] },
      ],
      end_effectors: [{ name: 'tip', parent: 'l2', origin: { xyz: [0, 0, '-50mm'] } }],
    };
    const turned = [0, -1, 0, 0.3, 1, 0, 0, 0, 0, 0, 1, 0.1, 0, 0, 0, 1]; // l2: 90° about z
    const s = buildSkeleton(draft, {
      frames: [
        { name: 'base', matrix: at(0, 0, 0) },
        { name: 'l1', matrix: at(0, 0, 0.1) },
        { name: 'l2', matrix: turned },
      ],
      joints: [
        { name: 'q1', type: 'revolute', origin: [0, 0, 0.1], axis: [0, 0, 1] },
        { name: 'q2', type: 'prismatic', origin: [0.3, 0, 0.1], axis: [0, 0, -1] },
      ],
      dh_frames: [],
      problems: [],
      warnings: [],
    })!;
    expect(s.frames.map((f) => f.label)).toEqual(['base', 'l1', 'l2']);
    expect(s.bones).toHaveLength(3);
    expect(s.tools[0]!.position[2]).toBeCloseTo(0.05, 12);
    expect(s.joints[1]!.type).toBe('prismatic');
  });

  it('has nothing to draw while the draft has problems', () => {
    expect(buildSkeleton(customTemplate(), { frames: [], joints: [], dh_frames: [], problems: [{ path: 'x', message: 'y' }], warnings: [] })).toBeNull();
    expect(buildSkeleton(customTemplate(), null)).toBeNull();
  });

  it('moves a point by a row-major transform', () => {
    expect(transformPoint([0, -1, 0, 1, 1, 0, 0, 2, 0, 0, 1, 3, 0, 0, 0, 1], [1, 0, 0])).toEqual([1, 3, 3]);
  });
});

describe('PreviewSync', () => {
  it('sends one request at a time and only the newest waiting one', async () => {
    const sent: (readonly number[] | undefined)[] = [];
    const answers: (() => void)[] = [];
    const replies: (readonly number[] | undefined)[] = [];
    const sync = new PreviewSync(
      (_draft, q) => {
        sent.push(q);
        return new Promise((resolve) => answers.push(() => resolve(templateReply())));
      },
      (_reply, request) => replies.push(request.q),
      () => {},
    );
    const draft = customTemplate();
    sync.request(draft, [1]);
    sync.request(draft, [2]);
    sync.request(draft, [3]);
    expect(sent).toEqual([[1]]);
    expect(sync.idle).toBe(false);
    answers.shift()!();
    await new Promise((r) => setTimeout(r, 0));
    expect(sent).toEqual([[1], [3]]);
    answers.shift()!();
    await new Promise((r) => setTimeout(r, 0));
    expect(replies).toEqual([[1], [3]]);
    expect(sync.replies).toBe(2);
    expect(sync.idle).toBe(true);
  });

  it('reports a failed request and goes on', async () => {
    const errors: unknown[] = [];
    let calls = 0;
    const sync = new PreviewSync(
      () => (++calls === 1 ? Promise.reject(new Error('backend down')) : Promise.resolve(templateReply())),
      () => {},
      (err) => errors.push(err),
    );
    sync.request(customTemplate());
    await new Promise((r) => setTimeout(r, 0));
    sync.request(customTemplate());
    await new Promise((r) => setTimeout(r, 0));
    expect(errors).toHaveLength(1);
    expect(sync.replies).toBe(1);
  });

  it('sweeps every joint inside 80 % of its range', () => {
    const ranges: [number, number][] = [
      [-1, 1],
      [0, 0.2],
    ];
    for (let t = 0; t < 12; t += 0.37) {
      const q = sweepPose(ranges, t);
      expect(Math.abs(q[0]!)).toBeLessThanOrEqual(0.8 + 1e-12);
      expect(q[1]!).toBeGreaterThanOrEqual(0.02 - 1e-12);
      expect(q[1]!).toBeLessThanOrEqual(0.18 + 1e-12);
    }
    expect(sweepPose(ranges, 0)[0]).toBe(0);
  });
});

describe('EditorSession', () => {
  it('tracks unsaved changes, what Save overwrites and what Export downloads', () => {
    const draft = customTemplate();
    const s = new EditorSession(draft, { kind: 'new' });
    expect(s.dirty(draft)).toBe(false);
    expect(s.saveTarget(draft)).toBeNull();
    expect(s.exportName(draft)).toBeNull();
    const edited = { ...draft, title: 'x' };
    expect(s.dirty(edited)).toBe(true);
    s.saved({ ...edited, name: 'mine' }, 'mine');
    expect(s.dirty({ ...edited, name: 'mine' })).toBe(false);
    expect(s.saveTarget({ ...edited, name: 'mine' })).toBe('mine');
    expect(s.exportName({ ...edited, name: 'mine' })).toBe('mine');
    expect(s.exportName({ ...edited, name: 'mine', title: 'y' })).toBeNull();
    s.open(draft, { kind: 'builtin', name: 'scara' });
    expect(s.saveTarget(draft)).toBeNull(); // a built-in is never overwritten: Save asks for a name
    expect(s.exportName(draft)).toBe('scara');
    s.open(draft, { kind: 'urdf', file: 'arm.urdf' }, false);
    expect(s.dirty(draft)).toBe(true);
    expect(s.describe()).toMatch(/arm\.urdf/);
  });
});
