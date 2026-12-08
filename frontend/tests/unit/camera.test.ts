/** P7-T8: the view presets, Fit and the projection switch (viewer/camera.ts), and the PNG file name. */
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import {
  CameraRig,
  VIEW_PRESETS,
  fitDistance,
  orthoFitHalfHeight,
  orthoHalfHeight,
  perspectiveDistance,
  presetDirection,
  zUpToYUp,
} from '../../src/viewer/camera';
import { pngFileName } from '../../src/viewer/png';

const close = (a: readonly number[], b: readonly number[]) => a.forEach((v, i) => expect(v).toBeCloseTo(b[i]!, 9));

describe('Z-up to the Y-up scene', () => {
  it('is the robot root rotation: X stays, Z goes up, Y goes into the screen', () => {
    close(zUpToYUp([1, 0, 0]), [1, 0, 0]);
    close(zUpToYUp([0, 0, 1]), [0, 1, 0]);
    close(zUpToYUp([0, 1, 0]), [0, 0, -1]);
    // The same as rotating by ZUP_TO_YUP (−90° about X).
    const v = new THREE.Vector3(0.3, -0.2, 0.7).applyEuler(new THREE.Euler(-Math.PI / 2, 0, 0));
    close(zUpToYUp([0.3, -0.2, 0.7]), [v.x, v.y, v.z]);
  });

  it('front looks from the user side (−Y), right from +X, top from above', () => {
    close(presetDirection('front'), [0, 0, 1]);
    close(presetDirection('right'), [1, 0, 0]);
    const top = presetDirection('top');
    expect(top[1]).toBeCloseTo(1, 5);
    expect(top[2]).toBeGreaterThan(0); // tipped a hair towards the user: no singular orbit
    for (const p of VIEW_PRESETS) expect(Math.hypot(...presetDirection(p))).toBeCloseTo(1, 9);
  });
});

describe('fit', () => {
  it('stands far enough for the sphere to touch the narrower field of view', () => {
    // 90° vertical, square: the sphere's tangent at 45° -> d = r / sin 45°.
    expect(fitDistance(1, 90, 1, 1)).toBeCloseTo(Math.SQRT2, 9);
    // A tall, narrow view is limited by the horizontal field of view: farther.
    expect(fitDistance(1, 45, 0.5)).toBeGreaterThan(fitDistance(1, 45, 2));
    expect(fitDistance(1, 45, 2)).toBeCloseTo(fitDistance(1, 45, 1.5), 9);
  });

  it('ortho and perspective show the same size at the target', () => {
    const h = orthoHalfHeight(2, 45);
    expect(perspectiveDistance(h, 45)).toBeCloseTo(2, 9);
    expect(orthoFitHalfHeight(0.5, 2, 1)).toBeCloseTo(0.5, 9);
    expect(orthoFitHalfHeight(0.5, 0.5, 1)).toBeCloseTo(1, 9);
  });
});

describe('CameraRig', () => {
  it('switches to orthographic and back keeping the place and the size at the target', () => {
    const persp = new THREE.PerspectiveCamera(45, 1.6, 0.05, 100);
    persp.position.set(1, 1, 2);
    const target = new THREE.Vector3(0, 0.3, 0);
    persp.lookAt(target);
    const rig = new CameraRig(persp);
    expect(rig.active).toBe(persp);
    const d = persp.position.distanceTo(target);

    rig.setProjection('orthographic', target);
    expect(rig.active).toBe(rig.orthographic);
    close(rig.orthographic.position.toArray(), persp.position.toArray());
    expect(rig.orthographic.top).toBeCloseTo(orthoHalfHeight(d, 45), 9);
    expect(rig.orthographic.right).toBeCloseTo(orthoHalfHeight(d, 45) * 1.6, 9);

    rig.orthographic.zoom = 2; // the user zoomed in: the perspective camera comes closer
    rig.setProjection('perspective', target);
    expect(rig.active).toBe(persp);
    expect(persp.position.distanceTo(target)).toBeCloseTo(d / 2, 6);
  });

  it('frames a sphere from a direction, both cameras', () => {
    const rig = new CameraRig(new THREE.PerspectiveCamera(45, 1, 0.05, 100));
    const c = new THREE.Vector3(0, 0.4, 0);
    rig.frame(c, presetDirection('front'), 0.5);
    const p = rig.perspective.position;
    expect(p.x).toBeCloseTo(0, 9);
    expect(p.y).toBeCloseTo(0.4, 9);
    expect(p.z).toBeCloseTo(fitDistance(0.5, 45, 1), 9);
    close(rig.orthographic.position.toArray(), p.toArray());
    expect(rig.orthographic.top).toBeCloseTo(orthoFitHalfHeight(0.5, 1), 9);
    // Looking at the centre.
    const look = new THREE.Vector3(0, 0, -1).applyQuaternion(rig.perspective.quaternion);
    close(look.toArray(), [0, 0, -1]);
  });
});

describe('PNG file name', () => {
  it('names the robot and the local time, safe for any file system', () => {
    const at = new Date(2026, 11, 8, 9, 5, 7);
    expect(pngFileName('scara', at)).toBe('robot-scara-20261208-090507.png');
    expect(pngFileName('my robot/../x', at)).toBe('robot-my_robot_x-20261208-090507.png');
    expect(pngFileName('', at)).toBe('robot-robot-20261208-090507.png');
  });
});
