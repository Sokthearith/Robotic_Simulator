/**
 * A small kit for procedural CAD parts (P7-T9, ADR-0023): revolved profiles
 * with crisp edges, bevelled extrusions, rounded blocks and bolt circles,
 * each tagged with a material slot, merged into **one** geometry per part
 * (one group per slot), so a part costs one mesh and a few draw calls.
 *
 * Everything is authored in the part's own frame of the robot file (Z-up,
 * metres): round parts run along local Z, centred on the origin.
 */
import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

/** What a piece of a part is made of: the part's own paint, or a fixed detail material. */
export type Slot = 'main' | 'trim' | 'steel' | 'rubber' | 'accent';
/** Slot order in the merged geometry's groups. */
export const SLOTS: readonly Slot[] = ['main', 'trim', 'steel', 'rubber', 'accent'];

/** A profile point (r, z) for `revolve`; a third entry `'s'` smooths the normal there. */
export type ProfilePoint = readonly [number, number] | readonly [number, number, 's'];

/** A merged part: one geometry whose groups follow `slots`. */
export interface PartGeometry {
  geometry: THREE.BufferGeometry;
  slots: Slot[];
}

/** Segments around a circle of radius `r` (m): round enough, never wasteful. */
export function segmentsFor(r: number): number {
  if (r < 0.012) return 24;
  if (r < 0.03) return 36;
  if (r < 0.07) return 48;
  return 64;
}

/** Keep position and normal only, and give every geometry an index, so they all merge. */
function normalize(g: THREE.BufferGeometry): THREE.BufferGeometry {
  for (const name of Object.keys(g.attributes)) if (name !== 'position' && name !== 'normal') g.deleteAttribute(name);
  if (!g.getAttribute('normal')) g.computeVertexNormals();
  if (!g.index) g.setIndex([...Array(g.getAttribute('position').count).keys()]);
  g.clearGroups();
  g.morphAttributes = {};
  return g;
}

/**
 * A surface of revolution about Z from a closed or open profile, traversed
 * counter-clockwise in the (r, z) half plane (outward normal on the left of
 * travel when r points right). Each profile segment gets its own vertices,
 * so edges stay crisp; a point marked `'s'` shares one normal (smooth).
 */
export function revolve(profile: readonly ProfilePoint[], segments: number): THREE.BufferGeometry {
  const n = profile.length;
  const segNormals: [number, number][] = [];
  for (let i = 0; i < n - 1; i++) {
    const [r0, z0] = profile[i]!;
    const [r1, z1] = profile[i + 1]!;
    const dr = r1 - r0;
    const dz = z1 - z0;
    const len = Math.hypot(dr, dz) || 1;
    segNormals.push([dz / len, -dr / len]); // (n_r, n_z)
  }
  const normalAt = (i: number, seg: number): [number, number] => {
    const p = profile[i]!;
    if (p[2] !== 's') return segNormals[seg]!;
    const a = segNormals[i - 1] ?? segNormals[i]!;
    const b = segNormals[i] ?? segNormals[i - 1]!;
    const nr = a[0] + b[0];
    const nz = a[1] + b[1];
    const len = Math.hypot(nr, nz) || 1;
    return [nr / len, nz / len];
  };
  const pos: number[] = [];
  const nor: number[] = [];
  const idx: number[] = [];
  const cos: number[] = [];
  const sin: number[] = [];
  for (let j = 0; j <= segments; j++) {
    const t = (j / segments) * Math.PI * 2;
    cos.push(Math.cos(t));
    sin.push(Math.sin(t));
  }
  for (let s = 0; s < n - 1; s++) {
    const [r0, z0] = profile[s]!;
    const [r1, z1] = profile[s + 1]!;
    if (Math.abs(r1 - r0) < 1e-12 && Math.abs(z1 - z0) < 1e-12) continue;
    if (r0 < 1e-12 && r1 < 1e-12) continue; // on the axis: no surface
    const n0 = normalAt(s, s);
    const n1 = normalAt(s + 1, s);
    const base = pos.length / 3;
    for (let j = 0; j <= segments; j++) {
      const c = cos[j]!;
      const si = sin[j]!;
      pos.push(r0 * c, r0 * si, z0, r1 * c, r1 * si, z1);
      nor.push(n0[0] * c, n0[0] * si, n0[1], n1[0] * c, n1[0] * si, n1[1]);
    }
    for (let j = 0; j < segments; j++) {
      const a = base + 2 * j;
      const b = a + 1;
      const c = a + 3;
      const d = a + 2;
      idx.push(a, c, b, a, d, c);
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3));
  g.setIndex(idx);
  return g;
}

/** A rounded rectangle (w × h, corner radius `rc`) centred on the origin, for extrusions. */
export function roundedRect(w: number, h: number, rc: number): THREE.Shape {
  const r = Math.max(0, Math.min(rc, w / 2, h / 2));
  const x = w / 2;
  const y = h / 2;
  const s = new THREE.Shape();
  s.moveTo(-x + r, -y);
  s.lineTo(x - r, -y);
  if (r > 0) s.absarc(x - r, -y + r, r, -Math.PI / 2, 0, false);
  s.lineTo(x, y - r);
  if (r > 0) s.absarc(x - r, y - r, r, 0, Math.PI / 2, false);
  s.lineTo(-x + r, y);
  if (r > 0) s.absarc(-x + r, y - r, r, Math.PI / 2, Math.PI, false);
  s.lineTo(-x, -y + r);
  if (r > 0) s.absarc(-x + r, -y + r, r, Math.PI, (3 * Math.PI) / 2, false);
  return s;
}

/** A circular hole for `Shape.holes`. */
export function circlePath(x: number, y: number, r: number): THREE.Path {
  const p = new THREE.Path();
  p.absarc(x, y, r, 0, Math.PI * 2, true);
  return p;
}

/**
 * Collects the pieces of one part, then merges them. Pieces are added in the
 * part frame; `build` returns one geometry with a group per slot used.
 */
export class Kit {
  private readonly pieces = new Map<Slot, THREE.BufferGeometry[]>();

  constructor(readonly segments: number) {}

  /** Add a geometry (moved by `m` if given) to a slot. */
  add(geometry: THREE.BufferGeometry, slot: Slot, m?: THREE.Matrix4): this {
    if (m) geometry.applyMatrix4(m);
    const list = this.pieces.get(slot) ?? [];
    list.push(normalize(geometry));
    this.pieces.set(slot, list);
    return this;
  }

  /** A revolved profile about Z (see `revolve`), shifted by `at` along Z. */
  revolve(profile: readonly ProfilePoint[], slot: Slot, segments = this.segments): this {
    return this.add(revolve(profile, segments), slot);
  }

  /** A solid disc or cone from z0 to z1 with optional chamfer `c` on both rims. */
  disc(r0: number, r1: number, z0: number, z1: number, slot: Slot, c = 0, segments = this.segments): this {
    const ch = Math.max(0, Math.min(c, 0.45 * Math.abs(z1 - z0), 0.45 * Math.min(r0, r1)));
    const profile: ProfilePoint[] =
      ch > 0
        ? [[0, z0], [r0 - ch, z0], [r0, z0 + ch], [r1, z1 - ch], [r1 - ch, z1], [0, z1]]
        : [[0, z0], [r0, z0], [r1, z1], [0, z1]];
    return this.revolve(profile, slot, segments);
  }

  /** A hollow ring (inner rIn, outer rOut) from z0 to z1, outer rims chamfered by `c`. */
  ring(rIn: number, rOut: number, z0: number, z1: number, slot: Slot, c = 0, segments = this.segments): this {
    const ch = Math.max(0, Math.min(c, 0.45 * Math.abs(z1 - z0), 0.45 * (rOut - rIn)));
    const profile: ProfilePoint[] =
      ch > 0
        ? [[rIn, z0], [rOut - ch, z0], [rOut, z0 + ch], [rOut, z1 - ch], [rOut - ch, z1], [rIn, z1], [rIn, z0]]
        : [[rIn, z0], [rOut, z0], [rOut, z1], [rIn, z1], [rIn, z0]];
    return this.revolve(profile, slot, segments);
  }

  /** A block (w × h × d along x, y, z) centred at `at`, its edges rounded by `radius`. */
  block(w: number, h: number, d: number, slot: Slot, at: readonly [number, number, number] = [0, 0, 0], radius = 0): this {
    const r = Math.min(radius, 0.49 * Math.min(w, h, d));
    const g = r > 1e-5 ? new RoundedBoxGeometry(w, h, d, 2, r) : new THREE.BoxGeometry(w, h, d);
    g.translate(at[0], at[1], at[2]);
    return this.add(g, slot);
  }

  /** A cylinder along an axis ('x' | 'y' | 'z') from `a` to `b` on it, centred at (u, v) across it. */
  rod(axis: 'x' | 'y' | 'z', r0: number, r1: number, a: number, b: number, slot: Slot, across: readonly [number, number] = [0, 0], segments = 16): this {
    const g = new THREE.CylinderGeometry(r1, r0, Math.max(1e-5, b - a), segments);
    g.translate(0, (a + b) / 2, 0); // along +Y, r0 at a
    const m = new THREE.Matrix4();
    if (axis === 'z') m.makeRotationX(Math.PI / 2);
    else if (axis === 'x') m.makeRotationZ(-Math.PI / 2);
    g.applyMatrix4(m);
    const [u, v] = across;
    if (axis === 'z') g.translate(u, v, 0);
    else if (axis === 'x') g.translate(0, u, v);
    else g.translate(u, 0, v);
    return this.add(g, slot);
  }

  /**
   * `count` bolt heads on a circle of radius `circle` about Z, standing on
   * z = `z` and pointing along `dir` (+1 or -1). Hex heads by default.
   */
  bolts(count: number, circle: number, head: number, height: number, z: number, dir: 1 | -1, phase = 0, sides = 6, slot: Slot = 'steel'): this {
    for (let k = 0; k < count; k++) {
      const t = phase + (2 * Math.PI * k) / count;
      const g = new THREE.CylinderGeometry(head, head, height, sides);
      g.rotateX(Math.PI / 2);
      g.translate(Math.cos(t) * circle, Math.sin(t) * circle, z + (dir * height) / 2);
      this.add(g, slot);
    }
    return this;
  }

  /**
   * Extrude `shape` (drawn in XY, already inset by `bevel`) into a slab of
   * `thickness` along Z, centred on z = 0, with bevelled (rounded) edges.
   */
  slab(shape: THREE.Shape, thickness: number, bevel: number, slot: Slot, m?: THREE.Matrix4, curveSegments = 12): this {
    const b = Math.max(0, Math.min(bevel, 0.45 * thickness));
    const depth = Math.max(1e-5, thickness - 2 * b);
    const g = new THREE.ExtrudeGeometry(shape, {
      depth,
      bevelEnabled: b > 0,
      bevelThickness: b,
      bevelSize: b,
      bevelSegments: 2,
      curveSegments,
    });
    g.translate(0, 0, -depth / 2);
    return this.add(g, slot, m);
  }

  /** Merge every piece: one geometry, one group per slot used (in `SLOTS` order). */
  build(): PartGeometry {
    const slots: Slot[] = [];
    const merged: THREE.BufferGeometry[] = [];
    for (const slot of SLOTS) {
      const list = this.pieces.get(slot);
      if (!list?.length) continue;
      const one = list.length === 1 ? list[0]! : mergeGeometries(list, false);
      if (!one) throw new Error(`cad: the ${slot} pieces could not be merged`);
      if (one !== list[0]) for (const g of list) g.dispose();
      slots.push(slot);
      merged.push(one);
    }
    if (!merged.length) throw new Error('cad: a part with no pieces');
    const geometry = mergeGeometries(merged, true);
    if (!geometry) throw new Error('cad: a part could not be merged');
    for (const g of merged) g.dispose();
    geometry.computeBoundingBox();
    geometry.computeBoundingSphere();
    return { geometry, slots };
  }
}
