/**
 * The builder's procedural parts (P7-T9, ADR-0023, ROBOT_DESCRIPTION.md §14d),
 * one function per `kind`, each drawn from its `params` in the part's frame:
 *
 * - **round kinds** (housing, flange, tube, telescopic, quill, pedestal,
 *   riser, tool) run along local Z, centred on the origin, `radius` ×
 *   `length`;
 * - **block kinds** (plate, tslot_beam, rail, carriage, base_plate) fill
 *   `size` = [x, y, z] (or `length` × `width` × `height`), centred;
 * - **u_yoke**: the joint axis along Z through both cheeks, the bridge on +X.
 *
 * Unknown params are ignored; a missing or bad one gets its default, so any
 * robot file with `part` shapes draws. The geometry stays inside the part's
 * size, apart from small details (bolt heads, a cable boss) noted per kind.
 */
import * as THREE from 'three';
import { Kit, circlePath, roundedRect, segmentsFor, type PartGeometry, type ProfilePoint } from './kit';

export type PartParamValue = number | string | boolean | number[];
export type PartParams = Readonly<Record<string, PartParamValue>>;

/** Kinds drawn round, along local Z; the rest fill a box `size`. */
export const ROUND_KINDS: ReadonlySet<string> = new Set([
  'housing',
  'flange',
  'tube',
  'quill',
  'pedestal',
  'riser',
  'telescopic',
  'tool',
]);

// ---------------------------------------------------------------- params

/** A positive finite number, else `fallback`. */
export function num(p: PartParams, key: string, fallback: number): number {
  const v = p[key];
  return typeof v === 'number' && Number.isFinite(v) && v > 0 ? v : fallback;
}

/** A whole count in [lo, hi], else `fallback`. */
export function count(p: PartParams, key: string, fallback: number, lo: number, hi: number): number {
  const v = p[key];
  return typeof v === 'number' && Number.isFinite(v) ? Math.min(hi, Math.max(lo, Math.round(v))) : fallback;
}

export function flag(p: PartParams, key: string, fallback: boolean): boolean {
  const v = p[key];
  return typeof v === 'boolean' ? v : fallback;
}

export function text(p: PartParams, key: string): string | null {
  const v = p[key];
  return typeof v === 'string' ? v : null;
}

/** Radius and length of a round kind. */
export function roundSize(p: PartParams): { r: number; length: number } {
  return { r: num(p, 'radius', num(p, 'diameter', 0.06) / 2), length: num(p, 'length', num(p, 'height', 0.05)) };
}

/** [x, y, z] of a block kind: `size`, else `length` × `width` × `height` (or `thickness`). */
export function boxSize(p: PartParams): [number, number, number] {
  const size = p['size'];
  if (Array.isArray(size) && size.length === 3 && size.every((v) => Number.isFinite(v) && v > 0)) {
    return [size[0]!, size[1]!, size[2]!];
  }
  return [num(p, 'length', 0.1), num(p, 'width', 0.04), num(p, 'height', num(p, 'thickness', 0.02))];
}

const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v));

// ---------------------------------------------------------------- round kinds

/**
 * A motor housing: chamfered body, rear end cap with a bolt circle (`bolts`,
 * default 6), a front bearing ring, an accent ring (a wider slip-ring band if
 * `continuous`), optional cooling `ribs` and a cable boss on -X (`cable`,
 * default true; it stands out to 1.2 r).
 */
function housing(p: PartParams): PartGeometry {
  const { r, length } = roundSize(p);
  const h = length / 2;
  const k = new Kit(segmentsFor(r));
  const c = Math.min(0.06 * r, 0.1 * length);
  const bh = Math.min(0.035 * r, 0.06 * length);
  const ct = Math.min(0.08 * r, 0.12 * length);
  const ft = Math.min(0.1 * r, 0.14 * length);
  const z0 = -h + bh;
  const z1 = z0 + ct;
  const z2 = h - ft;
  k.disc(0.86 * r, 0.86 * r, z0, z1, 'trim', 0.4 * c); // rear end cap
  k.disc(r, r, z1, z2, 'main', c); // body
  k.disc(0.84 * r, 0.84 * r, z2, h, 'trim', 0.5 * c); // bearing ring
  const n = count(p, 'bolts', 6, 0, 24);
  if (n > 0) k.bolts(n, 0.6 * r, 0.065 * r, bh, z0, -1, Math.PI / n, 6);
  const span = z2 - z1;
  const continuous = flag(p, 'continuous', false);
  const band = (continuous ? 0.14 : 0.05) * r;
  if (span > 3 * band) {
    const zb = z2 - Math.min(0.18 * r, 0.25 * span);
    k.ring(0.97 * r, 1.015 * r, zb - band, zb, 'accent', 0.2 * band);
  }
  const ribs = count(p, 'ribs', 0, 0, 12);
  for (let i = 0; i < ribs; i++) {
    const z = z1 + 0.08 * r + i * 0.075 * r;
    if (z + 0.03 * r > z1 + 0.6 * span) break;
    k.ring(0.97 * r, 1.035 * r, z, z + 0.03 * r, 'trim');
  }
  if (span > 0.35 * r) k.ring(0.97 * r, 1.012 * r, z1 + 0.06 * r, z1 + 0.11 * r, 'trim'); // parting line
  if (flag(p, 'cable', true) && span > 0.5 * r) {
    const zc = z1 + 0.35 * span;
    const rc = clamp(0.13 * r, 0.002, 0.4 * span);
    k.rod('x', rc, rc, -1.1 * r, -0.8 * r, 'main', [0, zc], 20); // boss on -X
    k.rod('x', 0.75 * rc, 0.85 * rc, -1.2 * r, -1.1 * r, 'rubber', [0, zc], 16); // gland
  }
  return k.build();
}

/** An output flange: a disc with a centre bore and pilot recess, `bolts` (default 6) socket heads on its face (+Z). */
function flange(p: PartParams): PartGeometry {
  const { r, length } = roundSize(p);
  const h = length / 2;
  const k = new Kit(segmentsFor(r));
  const n = count(p, 'bolts', 6, 0, 24);
  const bh = n > 0 ? Math.min(0.06 * r, 0.3 * length) : 0;
  const top = h - bh;
  const t = top + h;
  const c = Math.min(0.06 * r, 0.25 * t);
  const rb = flag(p, 'bore', true) ? 0.18 * r : 0;
  const recess = Math.min(0.25 * t, 0.06 * r);
  const profile: ProfilePoint[] = [
    [rb, -h],
    [r - c, -h],
    [r, -h + c],
    [r, top - c],
    [r - c, top],
    [0.42 * r, top],
    [0.42 * r, top - recess],
    [rb, top - recess],
  ];
  if (rb > 0) profile.push([rb, -h]);
  k.revolve(profile, 'main');
  if (n > 0) k.bolts(n, 0.7 * r, 0.06 * r, bh, top, 1, 0, 12, 'steel');
  return k.build();
}

/** A hollow tube (`wall`, default 0.14 r) with dark collars at both ends (`collars`, default true; out to 1.07 r). */
function tube(p: PartParams): PartGeometry {
  const { r, length } = roundSize(p);
  const h = length / 2;
  const k = new Kit(segmentsFor(r));
  const wall = clamp(num(p, 'wall', 0.14 * r), 0.02 * r, 0.9 * r);
  const ri = r - wall;
  const c = Math.min(0.3 * wall, 0.05 * length);
  k.revolve(
    [
      [ri, -h],
      [r - c, -h],
      [r, -h + c],
      [r, h - c],
      [r - c, h],
      [ri, h],
      [ri, -h],
    ],
    'main',
  );
  if (flag(p, 'collars', true) && length > 0.5 * r) {
    const w = Math.min(0.14 * r, 0.12 * length);
    k.ring(0.985 * r, 1.07 * r, -h, -h + w, 'trim', 0.15 * w);
    k.ring(0.985 * r, 1.07 * r, h - w, h, 'trim', 0.15 * w);
  }
  return k.build();
}

/** Nested tubes: `stages` (default 2) sections stepping down toward +Z, a collar at each step, an end cap. */
function telescopic(p: PartParams): PartGeometry {
  const { r, length } = roundSize(p);
  const h = length / 2;
  const k = new Kit(segmentsFor(r));
  const n = count(p, 'stages', 2, 1, 5);
  const step = length / n;
  for (let i = 0; i < n; i++) {
    const ri = r * (1 - 0.15 * i);
    const z0 = -h + i * step;
    const z1 = z0 + step;
    k.disc(ri, ri, z0, z1, 'main', Math.min(0.05 * ri, 0.1 * step));
    const w = Math.min(0.12 * r, 0.2 * step);
    if (i < n - 1) k.ring(0.9 * ri, 1.06 * ri, z1 - w, z1, 'trim', 0.15 * w);
    else k.disc(0.7 * ri, 0.7 * ri, z1 - Math.min(0.06 * r, 0.1 * step), z1 + 1e-5, 'trim', 0);
  }
  k.ring(0.9 * r, 1.06 * r, -h, -h + Math.min(0.12 * r, 0.15 * step), 'trim', 0.02 * r); // base collar
  return k.build();
}

/** A spline quill: a ground shaft with `splines` (default 6) keys, a stop collar at -Z (out to 1.35 r) and a chamfered nose. */
function quill(p: PartParams): PartGeometry {
  const { r, length } = roundSize(p);
  const h = length / 2;
  const k = new Kit(segmentsFor(r));
  const c = Math.min(0.15 * r, 0.05 * length);
  k.revolve(
    [
      [0, -h],
      [r, -h],
      [r, h - c],
      [r - c, h],
      [0, h],
    ],
    'main',
  );
  const n = count(p, 'splines', 6, 0, 16);
  const keyLen = 0.86 * length;
  for (let i = 0; i < n; i++) {
    const t = (2 * Math.PI * i) / n;
    const g = new THREE.BoxGeometry(0.03 * r, 0.16 * r, keyLen);
    g.translate(0.995 * r, 0, -h + 0.07 * length + keyLen / 2);
    g.rotateZ(t);
    k.add(g, 'trim');
  }
  const w = Math.min(0.16 * r, 0.08 * length);
  k.ring(0.9 * r, 1.35 * r, -h, -h + w, 'trim', 0.2 * w);
  return k.build();
}

/** A cast, flared base: a foot flange with `bolts` (default 8) on top, a waisted neck, a dark top ring, a cable gland on -X. */
function pedestal(p: PartParams): PartGeometry {
  const { r: R, length: H } = roundSize(p);
  const z = (f: number) => -H / 2 + f * H;
  const k = new Kit(segmentsFor(R));
  const foot = clamp(0.12 * H, 0.004, 0.25 * R);
  const zf = -H / 2 + foot;
  k.revolve(
    [
      [0, z(0)],
      [R - 0.02 * R, z(0)],
      [R, z(0) + 0.02 * R],
      [R, zf - 0.025 * R],
      [R - 0.025 * R, zf],
      [0.83 * R, zf],
      [0.77 * R, zf + 0.08 * H, 's'],
      [0.73 * R, zf + 0.22 * H, 's'],
      [0.71 * R, zf + 0.42 * H, 's'],
      [0.7 * R, z(0.9)],
      [0, z(0.9)],
    ],
    'main',
  );
  k.disc(0.74 * R, 0.74 * R, z(0.9), z(1), 'trim', 0.02 * R);
  const n = count(p, 'bolts', 8, 0, 24);
  if (n > 0) k.bolts(n, 0.91 * R, 0.045 * R, Math.min(0.035 * R, 0.5 * foot), zf, 1, Math.PI / n);
  const zc = zf + 0.35 * (z(0.9) - zf);
  const rc = 0.07 * R;
  k.rod('x', rc, rc, -0.8 * R, -0.66 * R, 'rubber', [0, zc], 16);
  return k.build();
}

/** A riser column: a body between two flanges, `ribs` (default 4) gussets at the foot, `bolts` (default 6) on each flange. */
function riser(p: PartParams): PartGeometry {
  const { r: R, length: L } = roundSize(p);
  const h = L / 2;
  const k = new Kit(segmentsFor(R));
  const ft = clamp(0.08 * L, 0.003, 0.18 * R);
  const c = 0.25 * ft;
  k.disc(R, R, -h, -h + ft, 'trim', c);
  k.disc(0.92 * R, 0.92 * R, h - ft, h, 'trim', c);
  k.disc(0.74 * R, 0.74 * R, -h + ft, h - ft, 'main', 0);
  const n = count(p, 'bolts', 6, 0, 24);
  const bh = Math.min(0.04 * R, 0.6 * ft);
  const ribs = count(p, 'ribs', 4, 0, 12);
  if (n > 0) {
    k.bolts(n, 0.87 * R, 0.05 * R, bh, -h + ft, 1, Math.PI / Math.max(1, ribs) / 2 + Math.PI / n);
    k.bolts(n, 0.83 * R, 0.045 * R, bh, h - ft, -1, Math.PI / n);
  }
  const ribH = Math.min(0.6 * R, 0.35 * L);
  for (let i = 0; i < ribs; i++) {
    const s = new THREE.Shape();
    s.moveTo(0, 0);
    s.lineTo(0.22 * R, 0);
    s.lineTo(0, ribH);
    s.closePath();
    const m = new THREE.Matrix4()
      .makeRotationZ((2 * Math.PI * i) / ribs)
      .multiply(new THREE.Matrix4().makeTranslation(0.73 * R, 0, -h + ft))
      .multiply(new THREE.Matrix4().makeRotationX(Math.PI / 2));
    k.slab(s, 0.08 * R, 0.01 * R, 'main', m, 1);
  }
  return k.build();
}

/** The ISO flange disc every tool starts with, at z0 (the attach side), `t` thick. */
function isoFlange(k: Kit, r: number, z0: number, t: number): void {
  k.disc(0.62 * r, 0.62 * r, z0, z0 + t, 'steel', 0.15 * t);
}

/**
 * A tool body by `type` (v7.4's end effectors): the ISO flange at -Z, the
 * body toward +Z, details in the accent colour (a pen's barrel, a magnet's
 * band, a camera's lens ring, a torch tip). Unknown types get a plain body.
 */
function tool(p: PartParams): PartGeometry {
  const { r, length: L } = roundSize(p);
  const z = (f: number) => -L / 2 + f * L;
  const k = new Kit(segmentsFor(r));
  const type = text(p, 'type') ?? 'flange';
  const ft = Math.min(0.1 * r, 0.2 * L);
  const y0 = z(0);
  const base = Math.max(y0 + ft + 0.12 * r, z(0.5));
  const cyl = (r0: number, r1: number, a: number, b: number, slot: Parameters<Kit['disc']>[4], c = 0) =>
    b > a + 1e-5 && k.disc(r0, r1, a, Math.min(b, z(1)), slot, c);
  if (type !== 'flange') isoFlange(k, r, y0, ft);
  switch (type) {
    case 'flange':
      k.disc(r, r, y0, z(1), 'steel', Math.min(0.06 * r, 0.2 * L));
      k.bolts(6, 0.7 * r, 0.06 * r, Math.min(0.04 * r, 0.3 * L), z(1), -1, 0, 12, 'trim');
      break;
    case 'gripper2': {
      const d = base - (y0 + ft);
      k.block(1.9 * r, 0.9 * r, d, 'main', [0, 0, y0 + ft + d / 2], 0.08 * r);
      const g = Math.min(0.12 * r, 0.5 * d);
      k.block(2.1 * r, 0.5 * r, g, 'steel', [0, 0, base - g / 2], 0.02 * r);
      break;
    }
    case 'gripper3':
      cyl(0.95 * r, 0.95 * r, y0 + ft, base, 'main', 0.06 * r);
      cyl(1.05 * r, 1.05 * r, base - Math.min(0.1 * r, 0.3 * (base - y0)), base, 'steel', 0.02 * r);
      break;
    case 'vacuum':
      cyl(0.42 * r, 0.42 * r, y0 + ft, z(0.25), 'main', 0.04 * r);
      cyl(0.16 * r, 0.16 * r, z(0.25), z(0.62), 'steel');
      for (let i = 0; i < 3; i++) cyl(0.34 * r, 0.42 * r, z(0.62 + 0.07 * i), z(0.67 + 0.07 * i), 'rubber');
      k.revolve(
        [
          [0, z(0.83)],
          [0.3 * r, z(0.83)],
          [0.78 * r, z(1)],
          [0.66 * r, z(1)],
          [0, z(0.97)],
        ],
        'rubber',
      );
      break;
    case 'magnet':
      cyl(0.32 * r, 0.32 * r, y0 + ft, z(0.42), 'steel');
      cyl(1.15 * r, 1.15 * r, z(0.42), z(1), 'main', 0.05 * r);
      cyl(1.17 * r, 1.17 * r, z(0.6), z(0.72), 'accent');
      break;
    case 'torch':
      cyl(0.5 * r, 0.5 * r, y0 + ft, z(0.45), 'rubber', 0.05 * r);
      cyl(0.34 * r, 0.24 * r, z(0.45), z(0.82), 'steel');
      cyl(0.24 * r, 0.1 * r, z(0.82), z(1), 'accent');
      break;
    case 'spindle':
      cyl(0.92 * r, 0.92 * r, y0 + ft, z(0.55), 'main', 0.06 * r);
      cyl(0.94 * r, 0.94 * r, z(0.42), z(0.47), 'accent');
      cyl(0.42 * r, 0.16 * r, z(0.55), z(0.7), 'steel');
      cyl(0.06 * r, 0.06 * r, z(0.7), z(0.97), 'steel');
      cyl(0.06 * r, 0.005 * r, z(0.97), z(1), 'steel');
      break;
    case 'pen':
      cyl(0.55 * r, 0.55 * r, y0 + ft, z(0.32), 'main', 0.05 * r);
      cyl(0.17 * r, 0.17 * r, z(0.32), z(0.88), 'accent');
      cyl(0.17 * r, 0.03 * r, z(0.88), z(1), 'rubber');
      break;
    case 'camera': {
      const a = z(0.22);
      const b = z(0.72);
      k.block(0.9 * r, 0.9 * r, a - (y0 + ft), 'steel', [0, 0, (a + y0 + ft) / 2], 0.03 * r);
      k.block(1.7 * r, 1.15 * r, b - a, 'main', [0, 0, (a + b) / 2], 0.1 * r);
      cyl(0.42 * r, 0.42 * r, b, z(0.97), 'rubber');
      cyl(0.32 * r, 0.32 * r, z(0.97), z(1), 'accent');
      break;
    }
    default:
      cyl(0.8 * r, 0.8 * r, y0 + ft, z(1), 'main', 0.06 * r);
      break;
  }
  return k.build();
}

// ---------------------------------------------------------------- block kinds

/** Rotation taking a slab built in XY (thickness along Z) so its thickness runs along `axis`. */
function slabTurn(axis: 0 | 1 | 2): THREE.Matrix4 {
  if (axis === 0) return new THREE.Matrix4().makeRotationY(Math.PI / 2); // z -> x, x -> -z
  if (axis === 1) return new THREE.Matrix4().makeRotationX(-Math.PI / 2); // z -> y, y -> -z
  return new THREE.Matrix4();
}

/**
 * A machined plate filling `size`: its thinnest side is the thickness, the
 * outline rounded (`corner`, default: round ends on a long plate) with
 * bevelled edges and, on a long plate, a recessed dark cover on both faces
 * (`cover`, default true).
 */
function plate(p: PartParams): PartGeometry {
  const size = boxSize(p);
  const k = new Kit(24);
  const t = Math.min(...size);
  const axis = size.indexOf(t) as 0 | 1 | 2;
  // the outline's two sides, in the order the turned slab's X and Y land on
  const [ua, va]: [number, number] = axis === 0 ? [2, 1] : axis === 1 ? [0, 2] : [0, 1];
  const w = size[ua]!;
  const h = size[va]!;
  const short = Math.min(w, h);
  const long = Math.max(w, h);
  const corner = num(p, 'corner', long >= 1.6 * short ? 0.5 * short : 0.18 * short);
  const bevel = Math.min(0.12 * t, 0.06 * short, 0.004);
  const turn = slabTurn(axis);
  k.slab(roundedRect(w - 2 * bevel, h - 2 * bevel, corner - bevel), t, bevel, 'main', turn, 10);
  if (flag(p, 'cover', true) && long > 2.6 * short) {
    const inset = 0.2 * short;
    const cw = w > h ? w - 2 * inset - 0.4 * short : 0.55 * w;
    const chh = h > w ? h - 2 * inset - 0.4 * short : 0.55 * h;
    const ct = Math.min(0.06 * t, 0.002);
    for (const side of [1, -1]) {
      const m = turn.clone().multiply(new THREE.Matrix4().makeTranslation(0, 0, side * (t / 2 - ct / 2 + 0.0004)));
      k.slab(roundedRect(cw, chh, 0.5 * Math.min(cw, chh)), ct, 0, 'trim', m, 10);
    }
  }
  return k.build();
}

/** One side of a profile outline from corner a to corner b; `features` are dents along it. */
type Dent = readonly (readonly [number, number])[];

/**
 * A profile outline (w × h, corners chamfered by `cc`) with dents cut into
 * each side: `dents(side length)` gives [centre, dent] pairs, a dent as
 * (along, depth) offsets from its centre.
 */
function profileShape(w: number, h: number, cc: number, dents: (side: number, sideIndex: number) => [number, Dent][]): THREE.Shape {
  const x = w / 2;
  const y = h / 2;
  const corners: [number, number][] = [
    [-x, -y],
    [x, -y],
    [x, y],
    [-x, y],
  ];
  const pts: [number, number][] = [];
  for (let s = 0; s < 4; s++) {
    const [ax, ay] = corners[s]!;
    const [bx, by] = corners[(s + 1) % 4]!;
    const len = Math.hypot(bx - ax, by - ay);
    const ex = (bx - ax) / len;
    const ey = (by - ay) / len;
    const nx = ey; // outward normal of a counter-clockwise outline
    const ny = -ex;
    const at = (along: number, depth: number): [number, number] => [ax + ex * along - nx * depth, ay + ey * along - ny * depth];
    pts.push(at(cc, 0));
    for (const [centre, dent] of dents(len, s)) for (const [u, d] of dent) pts.push(at(centre + u, d));
    pts.push(at(len - cc, 0));
  }
  const shape = new THREE.Shape();
  shape.moveTo(pts[0]![0], pts[0]![1]);
  for (const q of pts.slice(1)) shape.lineTo(q[0], q[1]);
  shape.closePath();
  return shape;
}

/** A T-slot opening (narrow lip, wide cavity) for a profile of unit side `u`. */
function tslotDent(u: number): Dent {
  const so = 0.13 * u;
  const sc = 0.29 * u;
  const ld = 0.07 * u;
  const cd = 0.25 * u;
  return [
    [-so, 0],
    [-so, ld],
    [-sc, ld],
    [-so, cd],
    [so, cd],
    [sc, ld],
    [so, ld],
    [so, 0],
  ];
}

/** An aluminium T-slot extrusion filling `size` (length along Z): slots on every side, centre bores, black end caps. */
function tslotBeam(p: PartParams): PartGeometry {
  const [w, d, L] = boxSize(p);
  const k = new Kit(24);
  const u = Math.min(w, d);
  const cells = (side: number) => Math.max(1, Math.round(side / u));
  const shape = profileShape(w, d, 0.06 * u, (len) => {
    const n = cells(len);
    return Array.from({ length: n }, (_, i): [number, Dent] => [((i + 0.5) * len) / n, tslotDent(u)]);
  });
  const nx = cells(w);
  const ny = cells(d);
  for (let i = 0; i < nx; i++)
    for (let j = 0; j < ny; j++) shape.holes.push(circlePath(-w / 2 + ((i + 0.5) * w) / nx, -d / 2 + ((j + 0.5) * d) / ny, 0.1 * u));
  const cap = Math.min(0.04 * u, 0.05 * L);
  k.slab(shape, L - 2 * cap, 0, 'main', undefined, 8);
  k.block(w, d, cap, 'rubber', [0, 0, -L / 2 + cap / 2], 0.3 * cap);
  k.block(w, d, cap, 'rubber', [0, 0, L / 2 - cap / 2], 0.3 * cap);
  return k.build();
}

/**
 * A profile guide rail filling `size` (length along Z): ball-race grooves on
 * ±X, dark counterbored screws on ±Y every `pitch` (default 60 mm), end stops.
 */
function rail(p: PartParams): PartGeometry {
  const [w, d, L] = boxSize(p);
  const k = new Kit(24);
  const u = Math.min(w, d);
  const gw = 0.24 * d;
  const gd = 0.1 * w;
  const groove: Dent = [
    [-gw / 2, 0],
    [-gw / 4, gd],
    [gw / 4, gd],
    [gw / 2, 0],
  ];
  const shape = profileShape(w, d, 0.06 * u, (len, s) => (s === 1 || s === 3 ? [[len / 2, groove]] : []));
  const stop = Math.min(0.3 * u, 0.06 * L);
  k.slab(shape, L - 2 * stop, 0, 'main', undefined, 8);
  for (const sz of [-1, 1]) k.block(w, d, stop, 'trim', [0, 0, sz * (L / 2 - stop / 2)], 0.08 * u);
  const pitch = num(p, 'pitch', 0.06);
  const n = Math.min(40, Math.max(1, Math.floor((L - 2 * stop) / pitch)));
  const rh = 0.22 * u;
  for (let i = 0; i < n; i++) {
    const zc = -L / 2 + stop + ((i + 0.5) * (L - 2 * stop)) / n;
    for (const sy of [-1, 1]) {
      k.rod('y', rh, rh, sy > 0 ? d / 2 - 0.0005 : -d / 2 - 0.0003, sy > 0 ? d / 2 + 0.0003 : -d / 2 + 0.0005, 'trim', [0, zc], 16);
    }
  }
  return k.build();
}

/** A carriage block filling `size`: rounded body, rubber end seals at ±Z, a machined top plate with 4 cap screws on +X. */
function carriage(p: PartParams): PartGeometry {
  const [w, d, l] = boxSize(p);
  const k = new Kit(24);
  const u = Math.min(w, d, l);
  const seal = Math.min(0.08 * l, 0.1 * u);
  const top = Math.min(0.03 * w, 0.003);
  const body = w - top;
  k.block(body, d, l - 2 * seal, 'main', [-top / 2, 0, 0], 0.08 * u);
  for (const s of [-1, 1]) k.block(0.92 * body, 0.92 * d, seal, 'rubber', [-top / 2, 0, s * (l / 2 - seal / 2)], 0.3 * seal);
  k.block(top * 2, 0.84 * d, 0.84 * (l - 2 * seal), 'steel', [w / 2 - top, 0, 0], 0.4 * top);
  const head = 0.07 * u;
  for (const sy of [-1, 1])
    for (const sz of [-1, 1]) k.rod('x', head, head, w / 2, w / 2 + 0.5 * head, 'trim', [sy * 0.3 * d, sz * 0.3 * (l - 2 * seal)], 12);
  return k.build();
}

/**
 * A floor or mount plate filling `size` (thickness along Z): rounded,
 * chamfered outline, `holes` (default 4) counterbored corner holes with cap
 * screws sunk in them (`hole` radius, default 3.5 % of the short side).
 */
function basePlate(p: PartParams): PartGeometry {
  const [w, d, t] = boxSize(p);
  const k = new Kit(24);
  const short = Math.min(w, d);
  const bevel = Math.min(0.25 * t, 0.03 * short, 0.003);
  const corner = num(p, 'corner', 0.1 * short);
  const shape = roundedRect(w - 2 * bevel, d - 2 * bevel, corner - bevel);
  const n = count(p, 'holes', 4, 0, 4);
  const hr = clamp(num(p, 'hole', 0.035 * short), 0.0008, 0.12 * short);
  const inset = Math.max(0.11 * short, 2.2 * hr);
  const at: [number, number][] = [
    [1, 1],
    [-1, -1],
    [1, -1],
    [-1, 1],
  ];
  for (const [sx, sy] of at.slice(0, n)) shape.holes.push(circlePath(sx * (w / 2 - inset), sy * (d / 2 - inset), hr + bevel));
  k.slab(shape, t, bevel, 'main', undefined, 12);
  for (const [sx, sy] of at.slice(0, n)) {
    k.rod('z', 0.82 * hr, 0.82 * hr, -t / 2 + 0.3 * t, t / 2 - 0.12 * t, 'steel', [sx * (w / 2 - inset), sy * (d / 2 - inset)], 16);
  }
  return k.build();
}

/**
 * A U bracket for a tilt joint: two cheeks across the joint axis (Z),
 * `gap` apart (default 1.6 r), each a round end of `radius` running `drop`
 * (default 1.3 r) to a bridge on +X; `thickness` default 0.22 r; bearing
 * bosses on the cheeks' outer faces.
 */
function uYoke(p: PartParams): PartGeometry {
  const r = num(p, 'radius', 0.03);
  const gap = num(p, 'gap', 1.6 * r);
  const drop = num(p, 'drop', 1.3 * r);
  const t = num(p, 'thickness', 0.22 * r);
  const k = new Kit(segmentsFor(r));
  const bevel = Math.min(0.15 * t, 0.003);
  const cheek = new THREE.Shape();
  const rr = r - bevel;
  cheek.moveTo(0, -rr);
  cheek.lineTo(drop, -rr);
  cheek.lineTo(drop, rr);
  cheek.lineTo(0, rr);
  cheek.absarc(0, 0, rr, Math.PI / 2, (3 * Math.PI) / 2, false);
  for (const s of [-1, 1]) {
    const zc = s * (gap / 2 + t / 2);
    k.slab(cheek, t, bevel, 'main', new THREE.Matrix4().makeTranslation(0, 0, zc), 24);
    const z0 = s * (gap / 2 + t);
    k.ring(0.2 * r, 0.42 * r, Math.min(z0, z0 + s * 0.15 * t), Math.max(z0, z0 + s * 0.15 * t), 'trim', 0.03 * t);
  }
  const bt = 0.3 * r;
  k.block(bt, 2 * r, gap + 2 * t, 'main', [drop + bt / 2, 0, 0], bevel);
  for (const sy of [-1, 1]) k.rod('x', 0.07 * r, 0.07 * r, drop + bt, drop + bt + 0.05 * r, 'steel', [sy * 0.5 * r, 0], 6);
  return k.build();
}

// ---------------------------------------------------------------- entry

const BUILDERS: Record<string, (p: PartParams) => PartGeometry> = {
  housing,
  flange,
  tube,
  telescopic,
  quill,
  pedestal,
  riser,
  tool,
  plate,
  tslot_beam: tslotBeam,
  rail,
  carriage,
  base_plate: basePlate,
  u_yoke: uYoke,
};

/**
 * The geometry of one part, in its robot-file frame (round kinds along Z).
 * An unknown kind is drawn as a plain bevelled block of its `size`.
 */
export function partGeometry(kind: string, params: PartParams): PartGeometry {
  const build = BUILDERS[kind];
  if (build) return build(params);
  const [x, y, z] = boxSize(params);
  return new Kit(16).block(x, y, z, 'main', [0, 0, 0], 0.08 * Math.min(x, y, z)).build();
}

/** The accent colour a kind uses when its params give none (a tool's by its type). */
export function defaultAccent(kind: string, params: PartParams): string {
  if (kind !== 'tool') return '#f59e0b';
  const accents: Record<string, string> = {
    magnet: '#dc2626',
    torch: '#f97316',
    spindle: '#f59e0b',
    pen: '#2563eb',
    camera: '#14b8a6',
  };
  return accents[text(params, 'type') ?? ''] ?? '#f59e0b';
}
