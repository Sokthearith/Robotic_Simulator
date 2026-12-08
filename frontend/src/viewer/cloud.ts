/**
 * The workspace point cloud (Phase 7, P7-T11): points the robot's tool can
 * reach, from `GET /api/robots/{name}/workspace` (the backend samples the
 * joint limits; the browser only draws). Z-up, metres: it goes in the
 * viewer's Z-up world group. Coloured by height, low blue to high red, so
 * the colour repeats what the position already shows (never the only cue).
 */
import * as THREE from 'three';
import type { Vec3 } from '../api/messages';

/** Hue at the lowest point (blue) and at the highest (red), 0-1. */
const HUE_LOW = 0.66;
const HUE_HIGH = 0;

/** The colour (linear RGB, 0-1) of a point at `z` within `[lo, hi]`. */
export function heightColor(z: number, lo: number, hi: number): [number, number, number] {
  const t = hi > lo ? Math.min(1, Math.max(0, (z - lo) / (hi - lo))) : 0.5;
  const c = new THREE.Color().setHSL(HUE_LOW + (HUE_HIGH - HUE_LOW) * t, 0.85, 0.55);
  return [c.r, c.g, c.b];
}

/** A `Points` object of `points` (Z-up, m), coloured by height within `zRange`. */
export function createCloud(points: readonly Vec3[], zRange: readonly [number, number]): THREE.Points {
  const pos = new Float32Array(points.length * 3);
  const col = new Float32Array(points.length * 3);
  points.forEach((p, i) => {
    pos.set(p, i * 3);
    col.set(heightColor(p[2], zRange[0], zRange[1]), i * 3);
  });
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  geo.setAttribute('color', new THREE.BufferAttribute(col, 3));
  geo.computeBoundingSphere();
  const mat = new THREE.PointsMaterial({ size: 0.008, vertexColors: true, transparent: true, opacity: 0.8 });
  const cloud = new THREE.Points(geo, mat);
  cloud.name = 'workspace-cloud';
  return cloud;
}

/** Free a cloud's GPU buffers. */
export function disposeCloud(cloud: THREE.Points): void {
  cloud.geometry.dispose();
  (cloud.material as THREE.Material).dispose();
}
