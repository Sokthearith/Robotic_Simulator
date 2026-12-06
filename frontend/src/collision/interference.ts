/**
 * Visual interference check on the drawn meshes, ported from v4.
 *
 * Display only: it colours colliding parts red. It is not a safety check;
 * the backend collision check that gates hardware commands comes in Phase 2
 * (docs/SAFETY.md).
 */
import * as THREE from 'three';
import type { PartShape } from './shapes';
import { insideShape } from './shapes';

/** Overlaps smaller than 1.5 mm are ignored (touching faces). */
export const COLL_TOL = 0.0015;

export interface PartData {
  body: string;
  shape: PartShape;
  baseMat: THREE.Material;
  noCollide: boolean;
  wc?: THREE.Vector3;
}

export type Part = THREE.Mesh & { userData: PartData };

export interface Hit {
  a: string;
  b: string;
  bodies: string;
}

export interface InterferenceResult {
  hits: Hit[];
  hitParts: Set<Part>;
}

const collisionMat = new THREE.MeshStandardMaterial({
  color: 0xef4444,
  emissive: 0xb91c1c,
  emissiveIntensity: 0.7,
  roughness: 0.4,
});

const _inv = new THREE.Matrix4();
const _rel = new THREE.Matrix4();

function partHitsPart(A: Part, B: Part): boolean {
  _inv.copy(B.matrixWorld).invert();
  _rel.multiplyMatrices(_inv, A.matrixWorld);
  const e = _rel.elements;
  const pts = A.userData.shape.samples!;
  const sB = B.userData.shape;
  for (let i = 0; i < pts.length; i += 3) {
    const x = pts[i]!;
    const y = pts[i + 1]!;
    const z = pts[i + 2]!;
    const lx = e[0]! * x + e[4]! * y + e[8]! * z + e[12]!;
    const ly = e[1]! * x + e[5]! * y + e[9]! * z + e[13]!;
    const lz = e[2]! * x + e[6]! * y + e[10]! * z + e[14]!;
    if (insideShape(sB, lx, ly, lz, COLL_TOL)) return true;
  }
  return false;
}

function partBelowFloor(P: Part): boolean {
  const e = P.matrixWorld.elements;
  const pts = P.userData.shape.samples!;
  for (let i = 0; i < pts.length; i += 3) {
    const y = e[1]! * pts[i]! + e[5]! * pts[i + 1]! + e[9]! * pts[i + 2]! + e[13]!;
    if (y < -COLL_TOL) return true;
  }
  return false;
}

/** Which pairs to check; from the robot description's `collision` block. */
export interface CheckerOptions {
  /** The body standing on the floor, never checked against it (default `'base'`, as v4). */
  floorBody?: string;
  /** Check parts against the floor plane (default true). */
  floor?: boolean;
  /** Skip a pair of different bodies (default: check every pair, as v4). */
  skipPair?: (a: string, b: string) => boolean;
}

export class InterferenceChecker {
  readonly parts: Part[] = [];
  private readonly pairs: [Part, Part][] = [];
  private readonly floorBody: string;
  private readonly floor: boolean;

  constructor(
    private readonly root: THREE.Object3D,
    options: CheckerOptions = {},
  ) {
    this.floorBody = options.floorBody ?? 'base';
    this.floor = options.floor ?? true;
    const skip = options.skipPair ?? (() => false);
    root.traverse((o) => {
      const data = o.userData as Partial<PartData>;
      if ((o as THREE.Mesh).isMesh && data.shape && !data.noCollide) {
        data.wc = new THREE.Vector3();
        this.parts.push(o as Part);
      }
    });
    for (let i = 0; i < this.parts.length; i++) {
      for (let j = i + 1; j < this.parts.length; j++) {
        const a = this.parts[i]!;
        const b = this.parts[j]!;
        if (a.userData.body !== b.userData.body && !skip(a.userData.body, b.userData.body)) this.pairs.push([a, b]);
      }
    }
  }

  check(): InterferenceResult {
    this.root.updateMatrixWorld(true);
    for (const P of this.parts) {
      P.userData.wc!.copy(P.geometry.boundingSphere!.center).applyMatrix4(P.matrixWorld);
    }
    const hits: Hit[] = [];
    const hitParts = new Set<Part>();
    for (const [A, B] of this.pairs) {
      const ra = A.geometry.boundingSphere!.radius;
      const rb = B.geometry.boundingSphere!.radius;
      if (A.userData.wc!.distanceTo(B.userData.wc!) > ra + rb) continue;
      if (partHitsPart(A, B) || partHitsPart(B, A)) {
        hits.push({ a: A.name, b: B.name, bodies: `${A.userData.body}/${B.userData.body}` });
        hitParts.add(A);
        hitParts.add(B);
      }
    }
    for (const P of this.floor ? this.parts : []) {
      if (P.userData.body === this.floorBody) continue;
      if (P.userData.wc!.y - P.geometry.boundingSphere!.radius > 0) continue;
      if (partBelowFloor(P)) {
        hits.push({ a: P.name, b: 'floor', bodies: `${P.userData.body}/floor` });
        hitParts.add(P);
      }
    }
    return { hits, hitParts };
  }

  /** Colour colliding parts red and the rest with their own material. */
  highlight(result: InterferenceResult): void {
    for (const P of this.parts) {
      P.material = result.hitParts.has(P) ? collisionMat : P.userData.baseMat;
    }
  }
}
