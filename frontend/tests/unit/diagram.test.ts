/**
 * The kinematic diagram's projection and layout (P6-T8): the joint positions
 * drawn equal the backend's frames projected (1e-9), the views share one
 * scale, and each joint gets the textbook symbol for its type and axis.
 *
 * The previews below are what `POST /api/editor/preview` answered for the
 * built-in `scara` and `articulated` robots at their home pose (frames and
 * joints only), with the tree of links from their robot files.
 */
import { describe, expect, it } from 'vitest';
import type { EditorDraft, EditorPreview, Vec3Tuple } from '../../src/api/messages';
import { R, buildModel, fitModel, layoutView, type ViewLayout } from '../../src/editor/diagram/layout';
import {
  END_ON,
  MIN_EXTENT,
  VIEWS,
  VIEW_ORDER,
  dot,
  fitPoints,
  isEndOn,
  project,
  toScreen,
  translation,
} from '../../src/editor/diagram/project';
import { fmtAxis, fmtMm } from '../../src/editor/diagram/render';

const I = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
const at = (x: number, y: number, z: number): number[] => [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1];

const SCARA: EditorPreview = {
  frames: [
    { name: 'base', matrix: I },
    { name: 'link1', matrix: I },
    { name: 'link2', matrix: at(0, -0.35, 0) },
    { name: 'quill', matrix: at(0, -0.6499999999999999, 0.27) },
    { name: 'tool', matrix: at(0, -0.6499999999999999, 0.27) },
  ],
  joints: [
    { name: 'base_yaw', type: 'revolute', origin: [0, 0, 0], axis: [0, 0, 1] },
    { name: 'elbow_yaw', type: 'revolute', origin: [0, -0.35, 0], axis: [0, 0, 1] },
    { name: 'z_stroke', type: 'prismatic', origin: [0, -0.6499999999999999, 0.42], axis: [0, 0, -1] },
    { name: 'tool_roll', type: 'revolute', origin: [0, -0.6499999999999999, 0.27], axis: [0, 0, 1] },
  ],
  dh_frames: [],
  problems: [],
  warnings: [],
};

const SCARA_DRAFT: EditorDraft = {
  name: 'scara',
  base_link: 'base',
  joints: [
    { name: 'base_yaw', type: 'revolute', parent: 'base', child: 'link1' },
    { name: 'elbow_yaw', type: 'revolute', parent: 'link1', child: 'link2' },
    { name: 'z_stroke', type: 'prismatic', parent: 'link2', child: 'quill' },
    { name: 'tool_roll', type: 'revolute', parent: 'quill', child: 'tool' },
  ],
};

const ARTICULATED: EditorPreview = {
  frames: [
    { name: 'base', matrix: I },
    { name: 'turret', matrix: at(0, 0, 0.22) },
    {
      name: 'upper_arm',
      matrix: [0.984807753012208, 0, 0.17364817766693033, 0, 0, 1, 0, 0, -0.17364817766693033, 0, 0.984807753012208, 0.22, 0, 0, 0, 1],
    },
    {
      name: 'elbow',
      matrix: [
        -0.34202014332566866, 0, 0.9396926207859083, 0.06598630751343353, 0, 1, 0, 0, -0.9396926207859083, 0, -0.34202014332566866,
        0.594226946144639, 0, 0, 0, 1,
      ],
    },
    {
      name: 'forearm',
      matrix: [
        -0.34202014332566866, 0, 0.9396926207859083, 0.06598630751343353, 0, 1, 0, 0, -0.9396926207859083, 0, -0.34202014332566866,
        0.594226946144639, 0, 0, 0, 1,
      ],
    },
    {
      name: 'wrist',
      matrix: [
        -0.9999999999999999, 0, 1.5515547370995214e-16, 0.36668794616492423, 0, 1, 0, 0, -1.6786823753385204e-16, 0, -0.9999999999999998,
        0.484780500280425, 0, 0, 0, 1,
      ],
    },
    {
      name: 'tool',
      matrix: [
        -0.9999999999999999, 0, 1.5515547370995214e-16, 0.36668794616492423, 0, 1, 0, 0, -1.6786823753385204e-16, 0, -0.9999999999999998,
        0.484780500280425, 0, 0, 0, 1,
      ],
    },
  ],
  joints: [
    { name: 'base_yaw', type: 'revolute', origin: [0, 0, 0.22], axis: [0, 0, 1] },
    { name: 'shoulder_pitch', type: 'revolute', origin: [0, 0, 0.22], axis: [0, -1, 0] },
    { name: 'elbow_pitch', type: 'revolute', origin: [0.06598630751343353, 0, 0.594226946144639], axis: [0, -1, 0] },
    { name: 'forearm_roll', type: 'revolute', origin: [0.06598630751343353, 0, 0.594226946144639], axis: [0.9396926207859083, 0, -0.34202014332566866] },
    { name: 'wrist_pitch', type: 'revolute', origin: [0.36668794616492423, 0, 0.484780500280425], axis: [0, -1, 0] },
    { name: 'tool_roll', type: 'revolute', origin: [0.36668794616492423, 0, 0.484780500280425], axis: [1.5515547370995214e-16, 0, -0.9999999999999998] },
  ],
  dh_frames: [],
  problems: [],
  warnings: [],
};

const ARTICULATED_DRAFT: EditorDraft = {
  name: 'articulated',
  base_link: 'base',
  joints: [
    { name: 'base_yaw', type: 'revolute', parent: 'base', child: 'turret' },
    { name: 'shoulder_pitch', type: 'revolute', parent: 'turret', child: 'upper_arm' },
    { name: 'elbow_pitch', type: 'revolute', parent: 'upper_arm', child: 'elbow' },
    { name: 'forearm_roll', type: 'revolute', parent: 'elbow', child: 'forearm' },
    { name: 'wrist_pitch', type: 'revolute', parent: 'forearm', child: 'wrist' },
    { name: 'tool_roll', type: 'revolute', parent: 'wrist', child: 'tool' },
  ],
};

/** A small seeded generator, so a failure repeats. */
function rng(seed: number): () => number {
  let s = seed >>> 0;
  return () => {
    s = (Math.imul(s, 1664525) + 1013904223) >>> 0;
    return s / 2 ** 32;
  };
}

const cross = (a: Vec3Tuple, b: Vec3Tuple): Vec3Tuple => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];

function views(preview: EditorPreview, draft: EditorDraft | null): Record<string, ViewLayout> {
  const model = buildModel(preview, draft);
  const fit = fitModel(model);
  return Object.fromEntries(VIEW_ORDER.map((v) => [v, layoutView(model, VIEWS[v], fit)]));
}

const mark = (layout: ViewLayout, joint: string) => layout.joints.find((j) => j.joint === joint)!;

describe('projection', () => {
  it('each view is right-handed and orthonormal: u × v = n', () => {
    for (const name of VIEW_ORDER) {
      const { u, v, n } = VIEWS[name];
      expect(cross(u, v)).toEqual(n);
      expect([dot(u, u), dot(v, v), dot(n, n), dot(u, v)]).toEqual([1, 1, 1, 0]);
    }
  });

  it('side shows x right and z up, front y and z, top x and y (1e-9, 1,000 points)', () => {
    const r = rng(7);
    for (let i = 0; i < 1000; i++) {
      const p: Vec3Tuple = [r() * 4 - 2, r() * 4 - 2, r() * 4 - 2];
      const side = project(p, VIEWS.side);
      const front = project(p, VIEWS.front);
      const top = project(p, VIEWS.top);
      expect(side.u).toBeCloseTo(p[0], 9);
      expect(side.v).toBeCloseTo(p[2], 9);
      expect(side.depth).toBeCloseTo(-p[1], 9);
      expect(front.u).toBeCloseTo(p[1], 9);
      expect(front.v).toBeCloseTo(p[2], 9);
      expect(front.depth).toBeCloseTo(p[0], 9);
      expect(top.u).toBeCloseTo(p[0], 9);
      expect(top.v).toBeCloseTo(p[1], 9);
      expect(top.depth).toBeCloseTo(p[2], 9);
    }
  });

  it('reads the translation of a row-major 4x4 matrix', () => {
    expect(translation(at(0.1, -0.2, 0.3))).toEqual([0.1, -0.2, 0.3]);
    expect(translation(ARTICULATED.frames[3]!.matrix)).toEqual([0.06598630751343353, 0, 0.594226946144639]);
  });

  it('maps a point to the screen with y down, the fit centre in the middle', () => {
    const fit = fitPoints([
      [0, 0, 0],
      [0.4, 0.2, 0.6],
    ]);
    expect(fit.center).toEqual([0.2, 0.1, 0.3]);
    expect(fit.scale).toBeCloseTo((320 - 88) / 0.6, 9);
    const mid = toScreen(fit.center, VIEWS.side, fit);
    expect(mid.x).toBeCloseTo(160, 9);
    expect(mid.y).toBeCloseTo(160, 9);
    const up = toScreen([0.2, 0.1, 0.4], VIEWS.side, fit);
    expect(up.x).toBeCloseTo(160, 9);
    expect(up.y).toBeCloseTo(160 - 0.1 * fit.scale, 9); // higher is further up the screen
    const right = toScreen([0.2, 0.3, 0.3], VIEWS.front, fit);
    expect(right.x).toBeCloseTo(160 + 0.2 * fit.scale, 9);
  });

  it('fits every point inside the padding, and a single point still gets a scale', () => {
    const r = rng(11);
    const points: Vec3Tuple[] = Array.from({ length: 50 }, () => [r() - 0.5, r() * 2, r() * 0.3] as Vec3Tuple);
    const fit = fitPoints(points, 320, 44);
    for (const name of VIEW_ORDER) {
      for (const p of points) {
        const s = toScreen(p, VIEWS[name], fit);
        expect(s.x).toBeGreaterThanOrEqual(44 - 1e-9);
        expect(s.x).toBeLessThanOrEqual(276 + 1e-9);
        expect(s.y).toBeGreaterThanOrEqual(44 - 1e-9);
        expect(s.y).toBeLessThanOrEqual(276 + 1e-9);
      }
    }
    expect(fitPoints([[1, 2, 3]]).scale).toBeCloseTo((320 - 88) / MIN_EXTENT, 9);
    expect(fitPoints([]).center).toEqual([0, 0, 0]);
  });

  it('calls an axis end-on from 45° toward or away from the viewer', () => {
    expect(isEndOn([0, -1, 0], VIEWS.side)).toBe(true);
    expect(isEndOn([0, 1, 0], VIEWS.side)).toBe(true);
    expect(isEndOn([1, 0, 0], VIEWS.side)).toBe(false);
    const c = END_ON + 1e-6;
    const s = Math.sqrt(1 - c * c);
    expect(isEndOn([s, 0, c], VIEWS.top)).toBe(true);
    expect(isEndOn([c, 0, s], VIEWS.top)).toBe(false);
  });
});

describe('layout: positions are the backend frames projected (1e-9)', () => {
  for (const [name, preview, draft] of [
    ['scara', SCARA, SCARA_DRAFT],
    ['articulated', ARTICULATED, ARTICULATED_DRAFT],
  ] as const) {
    it(`${name}: every joint mark sits on its projected origin, in each view`, () => {
      const model = buildModel(preview, draft);
      const fit = fitModel(model);
      for (const v of VIEW_ORDER) {
        const view = VIEWS[v];
        const layout = layoutView(model, view, fit);
        const c = project(fit.center, view);
        expect(layout.joints).toHaveLength(preview.joints.length);
        for (const j of preview.joints) {
          const m = mark(layout, j.name);
          const q = project(j.origin, view);
          expect(Math.abs(m.x - (fit.size / 2 + (q.u - c.u) * fit.scale))).toBeLessThan(1e-9);
          expect(Math.abs(m.y - (fit.size / 2 - (q.v - c.v) * fit.scale))).toBeLessThan(1e-9);
        }
      }
    });

    it(`${name}: the links run through every frame origin`, () => {
      const model = buildModel(preview, draft);
      const fit = fitModel(model);
      for (const v of VIEW_ORDER) {
        const layout = layoutView(model, VIEWS[v], fit);
        const ends = layout.links.flatMap((l) => [
          [l.x1, l.y1],
          [l.x2, l.y2],
        ]);
        for (const f of preview.frames) {
          const s = toScreen(translation(f.matrix), VIEWS[v], fit);
          const near = ends.some(([x, y]) => Math.hypot(x! - s.x, y! - s.y) < 1e-9);
          // The base and a frame on the base (no link drawn yet) may have no line of their own.
          if (!near) expect(Math.hypot(s.x - layout.base.x, s.y - layout.base.y)).toBeLessThan(1e-9);
        }
      }
    });
  }

  it('all three views share one scale: a link is as long in each view it lies in', () => {
    const v = views(SCARA, SCARA_DRAFT);
    // elbow_yaw -> z_stroke runs 0.30 m along -y: the front and top views show it whole.
    const fit = fitModel(buildModel(SCARA, SCARA_DRAFT));
    const across = (l: ViewLayout): number => Math.abs(mark(l, 'z_stroke').x - mark(l, 'elbow_yaw').x);
    const upDown = (l: ViewLayout): number => Math.abs(mark(l, 'z_stroke').y - mark(l, 'elbow_yaw').y);
    expect(across(v['front']!)).toBeCloseTo(0.3 * fit.scale, 9); // y is across the front view
    expect(upDown(v['top']!)).toBeCloseTo(0.3 * fit.scale, 9); // and up the top view
    // The side and front views agree on heights, the side and top views on x.
    for (const j of SCARA.joints) {
      expect(mark(v['side']!, j.name).y).toBeCloseTo(mark(v['front']!, j.name).y, 9);
      expect(mark(v['side']!, j.name).x).toBeCloseTo(mark(v['top']!, j.name).x, 9);
    }
  });
});

describe('layout: symbols', () => {
  it('a revolute joint is a circle with a dot end-on and a cylinder along its axis in the plane', () => {
    const v = views(ARTICULATED, ARTICULATED_DRAFT);
    expect(mark(v['side']!, 'base_yaw').symbol).toBe('cylinder');
    expect(mark(v['side']!, 'base_yaw').angle).toBeCloseTo(-90, 9); // +z: straight up the screen
    expect(mark(v['side']!, 'shoulder_pitch').symbol).toBe('circle-dot');
    expect(mark(v['side']!, 'forearm_roll').symbol).toBe('cylinder');
    expect(mark(v['top']!, 'base_yaw').symbol).toBe('circle-dot');
    expect(mark(v['top']!, 'shoulder_pitch').symbol).toBe('cylinder');
    expect(mark(v['top']!, 'shoulder_pitch').angle).toBeCloseTo(90, 9); // -y: down the screen
    expect(mark(v['front']!, 'shoulder_pitch').symbol).toBe('cylinder');
    expect(mark(v['front']!, 'elbow_pitch').kind).toBe('revolute');
  });

  it('a prismatic joint is a sleeve along its axis, a square box end-on', () => {
    const v = views(SCARA, SCARA_DRAFT);
    expect(mark(v['side']!, 'z_stroke').symbol).toBe('sleeve');
    expect(mark(v['side']!, 'z_stroke').angle).toBeCloseTo(90, 9); // -z: down the screen
    expect(mark(v['front']!, 'z_stroke').symbol).toBe('sleeve');
    expect(mark(v['top']!, 'z_stroke').symbol).toBe('sleeve-end');
    expect(mark(v['top']!, 'base_yaw').symbol).toBe('circle-dot');
    expect(mark(v['side']!, 'base_yaw').symbol).toBe('cylinder');
  });

  it('labels each joint with its textbook variable, θ for revolute and d for prismatic', () => {
    const model = buildModel(SCARA, SCARA_DRAFT);
    expect(model.joints.map((j) => j.label)).toEqual(['θ1', 'θ2', 'd3', 'θ4']);
    expect(model.joints.map((j) => j.kind)).toEqual(['revolute', 'revolute', 'prismatic', 'revolute']);
  });

  it('places the labels without overlaps, even for joints at one point', () => {
    for (const layout of Object.values(views(ARTICULATED, ARTICULATED_DRAFT))) {
      expect(layout.labels).toHaveLength(6);
      const boxes = layout.labels.map((l) => {
        const w = 7 * [...l.text].length + 2;
        const x0 = l.anchor === 'start' ? l.x : l.x - w;
        return { x0, x1: x0 + w, y0: l.y - 10, y1: l.y + 2 };
      });
      for (let a = 0; a < boxes.length; a++) {
        for (let b = a + 1; b < boxes.length; b++) {
          const p = boxes[a]!;
          const q = boxes[b]!;
          expect(p.x0 < q.x1 && q.x0 < p.x1 && p.y0 < q.y1 && q.y0 < p.y1, `${layout.view.name}: labels ${a} and ${b}`).toBe(false);
        }
      }
    }
  });

  it('draws nearer joints last, so they are on top', () => {
    const side = views(ARTICULATED, ARTICULATED_DRAFT)['side']!;
    const depths = side.joints.map((j) => j.depth);
    expect([...depths].sort((a, b) => a - b)).toEqual(depths);
  });

  it('hatches the base: a ground line under a stem from the side, a plate from the top', () => {
    const v = views(SCARA, SCARA_DRAFT);
    const fit = fitModel(buildModel(SCARA, SCARA_DRAFT));
    for (const name of ['side', 'front'] as const) {
      const base = v[name]!.base;
      expect(base.style).toBe('ground');
      const s = toScreen([0, 0, 0], VIEWS[name], fit);
      expect(base.x).toBeCloseTo(s.x, 9);
      expect(base.y).toBeCloseTo(s.y, 9);
      expect(base.hatch.length).toBeGreaterThanOrEqual(4);
      expect(Math.max(...base.outline.map((l) => Math.max(l.y1, l.y2)))).toBeGreaterThan(base.y + R); // under the base point
    }
    expect(v['top']!.base.style).toBe('plate');
    expect(v['top']!.base.outline).toHaveLength(4);
    expect(v['top']!.base.hatch.length).toBeGreaterThanOrEqual(4);
  });

  it('puts a gripper on each free end, pointing away from the chain', () => {
    const v = views(SCARA, SCARA_DRAFT);
    for (const name of VIEW_ORDER) expect(v[name]!.tools.map((t) => t.link)).toEqual(['tool']);
    expect(v['side']!.tools[0]!.angle).toBeCloseTo(90, 9); // the quill comes down: the gripper points down
    expect(v['front']!.tools[0]!.angle).toBeCloseTo(90, 9);
    expect(v['top']!.tools[0]!.angle).toBeCloseTo(90, 9); // seen from above it continues the arm along -y
    const arm = views(ARTICULATED, ARTICULATED_DRAFT);
    expect(arm['side']!.tools[0]!.angle).toBeCloseTo((Math.atan2(0.594226946144639 - 0.484780500280425, 0.36668794616492423 - 0.06598630751343353) * 180) / Math.PI, 9);
    expect(arm['front']!.tools[0]!.angle).toBeCloseTo(90, 9); // seen from the front the wrist is below the elbow: down the screen
  });

  it('a chain pointing straight at the viewer gets an end-on gripper', () => {
    const preview: EditorPreview = {
      frames: [
        { name: 'base', matrix: I },
        { name: 'slider', matrix: at(0, 0, 0.3) },
      ],
      joints: [{ name: 'lift', type: 'prismatic', origin: [0, 0, 0], axis: [0, 0, 1] }],
      dh_frames: [],
      problems: [],
      warnings: [],
    };
    const draft: EditorDraft = { base_link: 'base', joints: [{ name: 'lift', type: 'prismatic', parent: 'base', child: 'slider' }] };
    const v = views(preview, draft);
    expect(v['top']!.tools[0]!.angle).toBeNull();
    expect(v['top']!.joints[0]!.symbol).toBe('sleeve-end');
    expect(v['side']!.tools[0]!.angle).toBeCloseTo(-90, 9);
  });

  it('without a draft, draws the frames in order as one chain, with the joint types the preview gives', () => {
    const model = buildModel(SCARA, null);
    expect(model.joints.map((j) => j.kind)).toEqual(['revolute', 'revolute', 'prismatic', 'revolute']);
    expect(model.segments).toHaveLength(2); // base = link1, link2, quill = tool
    expect(model.tools.map((t) => t.link)).toEqual(['tool']);
  });

  it('ignores draft joints without a parent or child, and frames it lacks', () => {
    const draft: EditorDraft = { joints: [{ name: 'base_yaw', type: 'revolute' }, 'junk', { name: 'x', parent: 'nowhere', child: 'none' }] };
    const model = buildModel(SCARA, draft);
    expect(model.joints).toHaveLength(4);
    expect(model.segments).toHaveLength(0);
    expect(model.tools).toEqual([]);
  });
});

describe('table formatting', () => {
  it('shows millimetres with one decimal, never "-0.0"', () => {
    expect(fmtMm(0.6499999999999999)).toBe('650.0');
    expect(fmtMm(-0.35)).toBe('-350.0');
    expect(fmtMm(-1e-7)).toBe('0.0');
  });

  it('names world axes and prints the others', () => {
    expect(fmtAxis([0, 0, 1])).toBe('+z');
    expect(fmtAxis([0, -1, 0])).toBe('−y');
    expect(fmtAxis([1.5515547370995214e-16, 0, -0.9999999999999998])).toBe('−z');
    expect(fmtAxis([0.9396926207859083, 0, -0.34202014332566866])).toBe('(0.940, 0, -0.342)');
  });
});
