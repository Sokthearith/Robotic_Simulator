import type * as THREE from 'three';
import type {
  DhRow,
  EndEffectorJson,
  JointJson,
  MimicJson,
  MountJson,
  RobotModelJson,
  ShapeJson,
  ToolJson,
} from '../api/messages';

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

// ---- robot-description/0.2 (Phase 7; served since P7-T5) ----

/** A capsule shape (ADR-0021): visual and collision, drawn by `viewer/buildRobot.ts`. */
export type CapsuleShape = Extract<ShapeJson, { shape: 'capsule' }>;
/** A procedural CAD part (ADR-0023): drawn only (a simple primitive per kind for now). */
export type PartShape = Extract<ShapeJson, { shape: 'part' }>;

export function isCapsule(shape: ShapeJson): shape is CapsuleShape {
  return shape.shape === 'capsule';
}

export function isPart(shape: ShapeJson): shape is PartShape {
  return shape.shape === 'part';
}

/** The joint's leader and coupling when it is a mimic joint (ADR-0022), else null. */
export function mimicOf(joint: JointJson): MimicJson | null {
  return joint.mimic ?? null;
}

/** The end effector's tool (ADR-0023), else null. */
export function toolOf(ee: EndEffectorJson): ToolJson | null {
  return ee.tool ?? null;
}

const FLOOR: MountJson = { type: 'floor', height: 0 };

/** Where the base stands (ADR-0024): the floor when the file says nothing. */
export function mountOf(model: RobotModelJson): MountJson {
  return model.mount ?? FLOOR;
}
