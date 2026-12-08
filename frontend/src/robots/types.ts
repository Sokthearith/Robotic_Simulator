import type * as THREE from 'three';
import type { DhRow, JointJson, RobotModelJson, ShapeJson } from '../api/messages';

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

/** A GLB mesh visual (ROBOT_DESCRIPTION.md §3, ADR-0018). Served from P6-T2; drawn by P6-T5. */
export type MeshShape = Extract<ShapeJson, { shape: 'mesh' }>;

export function isMesh(shape: ShapeJson): shape is MeshShape {
  return shape.shape === 'mesh';
}

/** The joint's D-H row when its file gives one (ROBOT_DESCRIPTION.md §4a; from P6-T2), else null. */
export function dhRow(joint: JointJson): DhRow | null {
  return joint.dh ?? null;
}
