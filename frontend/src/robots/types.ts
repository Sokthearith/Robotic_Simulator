import type * as THREE from 'three';
import type { JointJson, RobotModelJson } from './description';

/** A drawn robot: scene graph, joints in order, and its TCP. */
export interface RobotRig {
  root: THREE.Group;
  tcp: THREE.Object3D;
  /** Pose the joints from UI-unit values (degrees / mm), as v4 did. */
  applyJoints(qUi: readonly number[]): void;
}

/** A robot built from its description by `viewer/buildRobot.ts`. */
export interface ModelRig extends RobotRig {
  model: RobotModelJson;
  /** The moving joints, in `joint_order`. */
  joints: JointJson[];
  /** Link name -> link frame. */
  links: Record<string, THREE.Object3D>;
  /** End effector name -> TCP frame. `tcp` is the first one. */
  endEffectors: Record<string, THREE.Object3D>;
  /** Pose the joints from SI values (rad / m) in `joint_order`. */
  setJointPositions(q: readonly number[]): void;
}
