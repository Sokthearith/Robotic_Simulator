/**
 * Part factory, ported from v4. Every mesh carries an analytic shape and a
 * body id, so the interference checker tests the real geometry that is drawn.
 */
import * as THREE from 'three';
import type { PartData } from '../collision/interference';
import type { Hole, PartShape } from '../collision/shapes';
import { hullShape, makeHull, sampleShape } from '../collision/shapes';

export type Euler3 = readonly [number, number, number];
export type Vec3Tuple = readonly [number, number, number];

/** Rotate a Y-axis cylinder onto Z. */
export const AXIS_Z: Euler3 = [Math.PI / 2, 0, 0];
/** Rotate a Y-axis cylinder onto X. */
export const AXIS_X: Euler3 = [0, 0, Math.PI / 2];
export const NO_ROT: Euler3 = [0, 0, 0];

export interface PartOptions {
  noCollide?: boolean;
  segments?: number;
  rInner?: number;
  holes?: Hole[];
}

/** Builds one robot: its parts, its joint groups (in order) and its TCP anchor. */
export class PartBuilder {
  readonly root = new THREE.Group();
  readonly joints: THREE.Group[] = [];
  tcp: THREE.Object3D | null = null;

  private place(
    mesh: THREE.Mesh,
    parent: THREE.Object3D,
    body: string,
    name: string,
    shape: PartShape,
    pos: Vec3Tuple,
    rot: Euler3,
    opts: PartOptions,
  ): THREE.Mesh {
    mesh.position.set(pos[0], pos[1], pos[2]);
    mesh.rotation.set(rot[0], rot[1], rot[2]);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.name = name;
    const data: PartData = {
      body,
      shape,
      baseMat: mesh.material as THREE.Material,
      noCollide: !!opts.noCollide,
    };
    mesh.userData = data;
    if (!opts.noCollide) {
      shape.samples = sampleShape(shape);
      mesh.geometry.computeBoundingSphere();
    }
    parent.add(mesh);
    return mesh;
  }

  /** A ready-made mesh (e.g. a procedural CAD part, `viewer/cad/`) with its analytic shape. */
  custom(
    parent: THREE.Object3D, body: string, name: string, mesh: THREE.Mesh, shape: PartShape, opts: PartOptions = {},
  ): THREE.Mesh {
    return this.place(mesh, parent, body, name, shape, [0, 0, 0], NO_ROT, opts);
  }

  box(
    parent: THREE.Object3D, body: string, name: string, mat: THREE.Material,
    w: number, h: number, d: number,
    pos: Vec3Tuple = [0, 0, 0], rot: Euler3 = NO_ROT, opts: PartOptions = {},
  ): THREE.Mesh {
    const shape: PartShape = { type: 'box', hx: w / 2, hy: h / 2, hz: d / 2 };
    return this.place(new THREE.Mesh(new THREE.BoxGeometry(w, h, d), mat), parent, body, name, shape, pos, rot, opts);
  }

  cyl(
    parent: THREE.Object3D, body: string, name: string, mat: THREE.Material,
    rTop: number, rBot: number, h: number,
    pos: Vec3Tuple = [0, 0, 0], rot: Euler3 = NO_ROT, opts: PartOptions = {},
  ): THREE.Mesh {
    const shape: PartShape = { type: 'cyl', rTop, rBot, hy: h / 2, rInner: opts.rInner || 0 };
    const geo = new THREE.CylinderGeometry(rTop, rBot, h, opts.segments || 40);
    return this.place(new THREE.Mesh(geo, mat), parent, body, name, shape, pos, rot, opts);
  }

  sphere(
    parent: THREE.Object3D, body: string, name: string, mat: THREE.Material,
    r: number,
    pos: Vec3Tuple = [0, 0, 0], rot: Euler3 = NO_ROT, opts: PartOptions = {},
  ): THREE.Mesh {
    const shape: PartShape = { type: 'sphere', r };
    const geo = new THREE.SphereGeometry(r, opts.segments || 32, Math.max(8, Math.round((opts.segments || 32) * 0.75)));
    return this.place(new THREE.Mesh(geo, mat), parent, body, name, shape, pos, rot, opts);
  }

  /** A capsule along local Y: `length` between the hemisphere centres (ADR-0021). */
  capsule(
    parent: THREE.Object3D, body: string, name: string, mat: THREE.Material,
    r: number, length: number,
    pos: Vec3Tuple = [0, 0, 0], rot: Euler3 = NO_ROT, opts: PartOptions = {},
  ): THREE.Mesh {
    const shape: PartShape = { type: 'capsule', r, hy: length / 2 };
    const geo = new THREE.CapsuleGeometry(r, length, 8, opts.segments || 32);
    return this.place(new THREE.Mesh(geo, mat), parent, body, name, shape, pos, rot, opts);
  }

  /** Rounded, tapered link plate: outline in local XY (along +Y), extruded along Z. */
  hull(
    parent: THREE.Object3D, body: string, name: string, mat: THREE.Material,
    r1: number, r2: number, L: number, thick: number,
    pos: Vec3Tuple = [0, 0, 0], rot: Euler3 = NO_ROT, opts: PartOptions = {},
  ): THREE.Mesh {
    const bevel = Math.min(0.004, thick * 0.2);
    const outline2d = hullShape(r1 - bevel, r2 - bevel, L);
    for (const h of opts.holes ?? []) {
      const hole = new THREE.Path();
      hole.absarc(h.x, h.y, h.r + bevel, 0, 2 * Math.PI, true);
      outline2d.holes.push(hole);
    }
    const depth = thick - 2 * bevel;
    const geo = new THREE.ExtrudeGeometry(outline2d, {
      depth,
      bevelEnabled: true,
      bevelThickness: bevel,
      bevelSize: bevel,
      bevelSegments: 2,
      curveSegments: 24,
    });
    geo.translate(0, 0, -depth / 2);
    const shape = makeHull(r1, r2, L, thick, opts.holes ?? null);
    return this.place(new THREE.Mesh(geo, mat), parent, body, name, shape, pos, rot, opts);
  }

  jointGroup(parent: THREE.Object3D, pos: Vec3Tuple = [0, 0, 0]): THREE.Group {
    const g = new THREE.Group();
    g.position.set(pos[0], pos[1], pos[2]);
    parent.add(g);
    this.joints.push(g);
    return g;
  }

  tcpAnchor(parent: THREE.Object3D, y: number): THREE.Object3D {
    const anchor = new THREE.Object3D();
    anchor.position.set(0, y, 0);
    parent.add(anchor);
    const dot = new THREE.Mesh(
      new THREE.SphereGeometry(0.006, 16, 12),
      new THREE.MeshBasicMaterial({ color: 0x22d3ee }),
    );
    anchor.add(dot);
    this.tcp = anchor;
    return anchor;
  }
}
