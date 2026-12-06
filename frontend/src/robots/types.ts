import type * as THREE from 'three';
import type { JointJson, RobotModelJson } from '../api/messages';

/** A robot drawn from its description by `viewer/buildRobot.ts`. */
export interface ModelRig {
  root: THREE.Group;
  model: RobotModelJson;
  /** The moving joints, in `joint_order`. */
  joints: JointJson[];
  /** Link name -> link frame. */
  links: Record<string, THREE.Object3D>;
  /** End effector name -> TCP frame. `tcp` is the first one. */
  endEffectors: Record<string, THREE.Object3D>;
  tcp: THREE.Object3D;
  /** Pose the joints from SI values (rad / m) in `joint_order`. */
  setJointPositions(q: readonly number[]): void;
}
