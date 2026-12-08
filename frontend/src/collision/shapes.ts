/**
 * Analytic part shapes used for interference checking, ported from v4.
 *
 * Every drawn part carries one of these in its local frame, so the checker
 * tests the geometry that is actually drawn. Shapes are "Y-axis" primitives:
 * boxes centred on the origin, cylinders along local Y, hulls (rounded,
 * tapered plates) outlined in local XY and extruded along Z, and capsules
 * (robot-description 0.2, ADR-0021) along local Y: the points within `r` of
 * the segment from (0, -hy, 0) to (0, hy, 0).
 *
 * `backend/src/robotic_simulator/collision/shapes.py` is a literal port: the
 * same samples in the same order and the same inside tests.
 */
import * as THREE from 'three';

/** Surface sample spacing for interference tests (metres). */
export const SAMPLE_STEP = 0.012;

export interface BoxShape {
  type: 'box';
  hx: number;
  hy: number;
  hz: number;
  samples?: Float32Array;
}

export interface CylShape {
  type: 'cyl';
  rTop: number;
  rBot: number;
  hy: number;
  rInner: number;
  samples?: Float32Array;
}

export interface Hole {
  x: number;
  y: number;
  r: number;
}

export interface HullShape {
  type: 'hull';
  r1: number;
  r2: number;
  L: number;
  hz: number;
  ca: number;
  sa: number;
  holes: Hole[] | null;
  outline: THREE.Vector2[];
  samples?: Float32Array;
}

export interface SphereShape {
  type: 'sphere';
  r: number;
  samples?: Float32Array;
}

export interface CapsuleShape {
  type: 'capsule';
  r: number;
  /** Half the distance between the two hemisphere centres. */
  hy: number;
  samples?: Float32Array;
}

export type PartShape = BoxShape | CylShape | HullShape | SphereShape | CapsuleShape;

/** Tangent hull of circle r1 at (0,0) and circle r2 at (0,L) in the XY plane. */
export function hullShape(r1: number, r2: number, L: number): THREE.Shape {
  const a = Math.asin((r1 - r2) / L);
  const s = new THREE.Shape();
  s.moveTo(r1 * Math.cos(a), r1 * Math.sin(a));
  s.lineTo(r2 * Math.cos(a), L + r2 * Math.sin(a));
  s.absarc(0, L, r2, a, Math.PI - a, false);
  s.lineTo(-r1 * Math.cos(a), r1 * Math.sin(a));
  s.absarc(0, 0, r1, Math.PI - a, 2 * Math.PI + a, false);
  return s;
}

export function makeHull(r1: number, r2: number, L: number, thick: number, holes: Hole[] | null): HullShape {
  const a = Math.asin((r1 - r2) / L);
  return {
    type: 'hull',
    r1,
    r2,
    L,
    hz: thick / 2,
    ca: Math.cos(a),
    sa: Math.sin(a),
    holes,
    outline: hullShape(r1, r2, L).getPoints(12),
  };
}

export function inHull2D(s: HullShape, x: number, y: number, tol: number): boolean {
  if (s.holes) {
    for (const h of s.holes) {
      if (Math.hypot(x - h.x, y - h.y) <= h.r + tol) return false;
    }
  }
  const r1 = s.r1 - tol;
  const r2 = s.r2 - tol;
  if (x * x + y * y < r1 * r1) return true;
  if (x * x + (y - s.L) * (y - s.L) < r2 * r2) return true;
  if (y < s.r1 * s.sa || y > s.L + s.r2 * s.sa) return false;
  return s.ca * x + s.sa * y < s.r1 - tol && -s.ca * x + s.sa * y < s.r1 - tol;
}

/** Is the local point strictly inside the shape, shrunk by `tol`? */
export function insideShape(s: PartShape, x: number, y: number, z: number, tol: number): boolean {
  if (s.type === 'box') {
    return Math.abs(x) < s.hx - tol && Math.abs(y) < s.hy - tol && Math.abs(z) < s.hz - tol;
  }
  if (s.type === 'cyl') {
    if (Math.abs(y) >= s.hy - tol) return false;
    const r = s.rBot + ((s.rTop - s.rBot) * (y + s.hy)) / (2 * s.hy);
    const rr = Math.hypot(x, z);
    if (s.rInner && rr <= s.rInner + tol) return false;
    return rr < r - tol;
  }
  if (s.type === 'sphere') return Math.hypot(x, y, z) < s.r - tol;
  if (s.type === 'capsule') {
    const dy = Math.max(Math.abs(y) - s.hy, 0);
    return Math.sqrt(x * x + dy * dy + z * z) < s.r - tol;
  }
  if (Math.abs(z) >= s.hz - tol) return false;
  return inHull2D(s, x, y, tol);
}

/** Points on the surface of the shape, as a flat xyz array in the local frame. */
export function sampleShape(s: PartShape): Float32Array {
  const pts: number[] = [];
  const count = (len: number, step = SAMPLE_STEP) => Math.max(2, Math.ceil(len / step) + 1);
  const lin = (a: number, b: number, n: number, i: number) => a + ((b - a) * i) / (n - 1);

  if (s.type === 'box') {
    const H = [s.hx, s.hy, s.hz] as const;
    for (let ax = 0; ax < 3; ax++) {
      const u = (ax + 1) % 3;
      const v = (ax + 2) % 3;
      const nu = count(2 * H[u]!);
      const nv = count(2 * H[v]!);
      for (const sg of [-1, 1]) {
        for (let i = 0; i < nu; i++) {
          for (let j = 0; j < nv; j++) {
            const p = [0, 0, 0];
            p[ax] = sg * H[ax]!;
            p[u] = lin(-H[u]!, H[u]!, nu, i);
            p[v] = lin(-H[v]!, H[v]!, nv, j);
            pts.push(p[0]!, p[1]!, p[2]!);
          }
        }
      }
    }
  } else if (s.type === 'cyl') {
    const ring = (y: number, r: number) => {
      if (r <= 1e-6) {
        pts.push(0, y, 0);
        return;
      }
      const na = Math.max(10, Math.ceil((2 * Math.PI * r) / SAMPLE_STEP));
      for (let k = 0; k < na; k++) {
        const t = (2 * Math.PI * k) / na;
        pts.push(r * Math.cos(t), y, r * Math.sin(t));
      }
    };
    const ny = count(2 * s.hy);
    for (let i = 0; i < ny; i++) {
      const y = lin(-s.hy, s.hy, ny, i);
      const r = s.rBot + ((s.rTop - s.rBot) * (y + s.hy)) / (2 * s.hy);
      ring(y, r);
      if (s.rInner) ring(y, s.rInner);
    }
    for (const [y, r] of [
      [-s.hy, s.rBot],
      [s.hy, s.rTop],
    ] as const) {
      const r0 = s.rInner || 0;
      for (const f of [0, 0.33, 0.66]) ring(y, r0 + (r - r0) * f);
    }
  } else if (s.type === 'capsule') {
    // Rings along the straight part, then each end's hemisphere in rings of
    // latitude from its pole down to (not including) the equator.
    const ring = (y: number, r: number) => {
      if (r <= 1e-6) {
        pts.push(0, y, 0);
        return;
      }
      const na = Math.max(10, Math.ceil((2 * Math.PI * r) / SAMPLE_STEP));
      for (let k = 0; k < na; k++) {
        const t = (2 * Math.PI * k) / na;
        pts.push(r * Math.cos(t), y, r * Math.sin(t));
      }
    };
    const ny = count(2 * s.hy);
    for (let i = 0; i < ny; i++) ring(lin(-s.hy, s.hy, ny, i), s.r);
    const nLat = Math.max(2, Math.ceil(((Math.PI / 2) * s.r) / SAMPLE_STEP));
    for (let i = 0; i < nLat; i++) {
      const phi = ((Math.PI / 2) * i) / nLat;
      for (const sign of [1, -1]) ring(sign * (s.hy + s.r * Math.cos(phi)), s.r * Math.sin(phi));
    }
  } else if (s.type === 'sphere') {
    // Rings of latitude, spaced about SAMPLE_STEP apart along the surface.
    const nLat = Math.max(4, Math.ceil((Math.PI * s.r) / SAMPLE_STEP));
    for (let i = 0; i <= nLat; i++) {
      const phi = (Math.PI * i) / nLat;
      const y = s.r * Math.cos(phi);
      const rr = s.r * Math.sin(phi);
      if (rr <= 1e-6) {
        pts.push(0, y, 0);
        continue;
      }
      const na = Math.max(6, Math.ceil((2 * Math.PI * rr) / SAMPLE_STEP));
      for (let k = 0; k < na; k++) {
        const t = (2 * Math.PI * k) / na;
        pts.push(rr * Math.cos(t), y, rr * Math.sin(t));
      }
    }
  } else {
    const nz = count(2 * s.hz);
    for (let i = 0; i < nz; i++) {
      const z = lin(-s.hz, s.hz, nz, i);
      for (const p of s.outline) pts.push(p.x, p.y, z);
    }
    const rmax = Math.max(s.r1, s.r2);
    const capStep = 0.02;
    for (let x = -rmax; x <= rmax; x += capStep) {
      for (let y = -s.r1; y <= s.L + s.r2; y += capStep) {
        if (inHull2D(s, x, y, 0)) pts.push(x, y, -s.hz, x, y, s.hz);
      }
    }
    if (s.holes) {
      for (const h of s.holes) {
        const na = Math.max(10, Math.ceil((2 * Math.PI * h.r) / SAMPLE_STEP));
        for (let i = 0; i < nz; i++) {
          const z = lin(-s.hz, s.hz, nz, i);
          for (let k = 0; k < na; k++) {
            const t = (2 * Math.PI * k) / na;
            pts.push(h.x + h.r * Math.cos(t), h.y + h.r * Math.sin(t), z);
          }
        }
      }
    }
  }
  return new Float32Array(pts);
}
