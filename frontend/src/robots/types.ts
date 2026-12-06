import type * as THREE from 'three';

/** A drawn robot: scene graph, joints in order, and its TCP. */
export interface RobotRig {
  root: THREE.Group;
  tcp: THREE.Object3D;
  /** Pose the joints from UI-unit values (degrees / mm), as v4 did. */
  applyJoints(qUi: readonly number[]): void;
}
