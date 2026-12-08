/**
 * The main view's cameras (Phase 7, P7-T8): perspective or orthographic,
 * the Iso / Front / Right / Top presets, and *Fit*.
 *
 * Presets are written Z-up (ADR-0002): "front" looks from −Y (the user's
 * side, "Y away from you") towards +Y. The scene is three.js Y-up, so a
 * Z-up direction goes through `zUpToYUp` (the same rotation as the robot
 * root) before it reaches a camera. The math is pure and tested in
 * `tests/unit/camera.test.ts`; `CameraRig` only applies it to three's cameras.
 */
import * as THREE from 'three';
import type { Vec3 } from '../api/messages';

export type Projection = 'perspective' | 'orthographic';
export type ViewPreset = 'iso' | 'front' | 'right' | 'top';
export const VIEW_PRESETS: readonly ViewPreset[] = ['iso', 'front', 'right', 'top'];

/** Z-up direction from what is looked at to the camera. */
export const PRESET_DIRECTION: Record<ViewPreset, Vec3> = {
  // The start-up camera's direction (scene.ts), so *Iso* goes back to it.
  iso: [1.55, -1.75, 1.15],
  front: [0, -1, 0],
  right: [1, 0, 0],
  // Straight down is a singular point for the orbit controls: tip it a hair towards the user.
  top: [0, -1e-3, 1],
};

/** How much room *Fit* leaves around the robot. */
export const FIT_MARGIN = 1.15;

/** A Z-up vector in three.js Y-up coordinates (rotation −90° about X). */
export function zUpToYUp(v: Vec3): Vec3 {
  return [v[0], v[2], -v[1] === 0 ? 0 : -v[1]];
}

export function normalize(v: Vec3): Vec3 {
  const n = Math.hypot(v[0], v[1], v[2]);
  if (n === 0) throw new Error('cannot normalize a zero vector');
  return [v[0] / n, v[1] / n, v[2] / n];
}

/** A preset's unit direction in three.js (Y-up) coordinates. */
export function presetDirection(preset: ViewPreset): Vec3 {
  return zUpToYUp(normalize(PRESET_DIRECTION[preset]));
}

/**
 * How far a perspective camera with vertical field of view `fovDeg` and
 * `aspect` (width / height) stands so a sphere of `radius` fits, with `margin`.
 */
export function fitDistance(radius: number, fovDeg: number, aspect: number, margin = FIT_MARGIN): number {
  const vHalf = (fovDeg * Math.PI) / 360;
  const hHalf = Math.atan(Math.tan(vHalf) * aspect);
  return (radius * margin) / Math.sin(Math.min(vHalf, hHalf));
}

/** Half the height an orthographic view needs to show what the perspective one shows at `distance`. */
export function orthoHalfHeight(distance: number, fovDeg: number): number {
  return distance * Math.tan((fovDeg * Math.PI) / 360);
}

/** The orthographic half height that fits a sphere of `radius`, with `margin`, at `aspect`. */
export function orthoFitHalfHeight(radius: number, aspect: number, margin = FIT_MARGIN): number {
  return (radius * margin) / Math.min(1, aspect);
}

/** The perspective distance that shows what an orthographic view of `halfHeight` shows. */
export function perspectiveDistance(halfHeight: number, fovDeg: number): number {
  return halfHeight / Math.tan((fovDeg * Math.PI) / 360);
}

/** Both cameras of the main view; `active` is the one drawn. */
export class CameraRig {
  readonly orthographic: THREE.OrthographicCamera;
  projection: Projection = 'perspective';
  /** The orthographic view's half height at zoom 1, m. */
  private halfHeight = 1;

  constructor(readonly perspective: THREE.PerspectiveCamera) {
    this.orthographic = new THREE.OrthographicCamera(-1, 1, 1, -1, 0.01, 100);
    this.setAspect(perspective.aspect);
  }

  get active(): THREE.PerspectiveCamera | THREE.OrthographicCamera {
    return this.projection === 'perspective' ? this.perspective : this.orthographic;
  }

  setAspect(aspect: number): void {
    this.perspective.aspect = aspect;
    this.perspective.updateProjectionMatrix();
    const o = this.orthographic;
    o.left = -this.halfHeight * aspect;
    o.right = this.halfHeight * aspect;
    o.top = this.halfHeight;
    o.bottom = -this.halfHeight;
    o.updateProjectionMatrix();
  }

  /** Switch projection, keeping the view: same place, direction and size of what is at `target`. */
  setProjection(projection: Projection, target: THREE.Vector3): void {
    if (projection === this.projection) return;
    const p = this.perspective;
    const o = this.orthographic;
    if (projection === 'orthographic') {
      this.halfHeight = orthoHalfHeight(p.position.distanceTo(target), p.fov);
      o.position.copy(p.position);
      o.quaternion.copy(p.quaternion);
      o.zoom = 1;
    } else {
      const d = perspectiveDistance(this.halfHeight / o.zoom, p.fov);
      const dir = o.position.clone().sub(target).normalize();
      p.position.copy(target).addScaledVector(dir, d);
      p.quaternion.copy(o.quaternion);
    }
    this.projection = projection;
    this.setAspect(p.aspect);
  }

  /** Look at `center` from `direction` (Y-up, unit) so a sphere of `radius` fits. */
  frame(center: THREE.Vector3, direction: Vec3, radius: number): void {
    const p = this.perspective;
    const dir = new THREE.Vector3(...direction);
    const d = fitDistance(radius, p.fov, p.aspect);
    for (const cam of [p, this.orthographic]) {
      cam.position.copy(center).addScaledVector(dir, d);
      cam.lookAt(center);
    }
    this.halfHeight = orthoFitHalfHeight(radius, p.aspect);
    this.orthographic.zoom = 1;
    this.setAspect(p.aspect);
  }
}
