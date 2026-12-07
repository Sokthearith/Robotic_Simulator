/**
 * The ghost robot (docs/UI_DESIGN.md §6): in hardware mode the solid robot
 * shows the **measured** pose and this see-through copy shows the
 * **commanded** one (`state.q_cmd`), so you can see where the arm is going.
 *
 * It is the same robot description built a second time, drawn in translucent
 * `--primary` at 25 % opacity. It casts and receives no shadows, is never
 * picked by a ray, and is not part of the interference checker (which only
 * looks at the solid robot). It has no DOM, so it is unit-tested in Node.
 */
import * as THREE from 'three';
import type { RobotModelJson } from '../robots/description';
import type { ModelRig } from '../robots/types';
import { buildRobot } from './buildRobot';

/** `--primary` (docs/UI_DESIGN.md §3). */
export const GHOST_COLOURS = { dark: 0x818cf8, light: 0x4f46e5 } as const;
export const GHOST_OPACITY = 0.25;

const noRaycast = (): void => {};

export class GhostRobot {
  readonly rig: ModelRig;
  readonly material: THREE.MeshBasicMaterial;
  /** The joint values drawn (SI), or null while hidden. */
  private shown: number[] | null = null;

  constructor(model: RobotModelJson, dark = true) {
    this.rig = buildRobot(model);
    this.material = new THREE.MeshBasicMaterial({
      color: dark ? GHOST_COLOURS.dark : GHOST_COLOURS.light,
      transparent: true,
      opacity: GHOST_OPACITY,
      depthWrite: false,
    });
    const old = new Set<THREE.Material>();
    this.rig.root.name = `${model.name} (ghost)`;
    this.rig.root.traverse((o) => {
      o.raycast = noRaycast;
      const mesh = o as THREE.Mesh;
      if (!mesh.isMesh) return;
      for (const m of Array.isArray(mesh.material) ? mesh.material : [mesh.material]) old.add(m);
      mesh.material = this.material;
      mesh.castShadow = false;
      mesh.receiveShadow = false;
      mesh.renderOrder = 1; // after the solid robot, so it reads as a glass overlay
      mesh.userData = { ghost: true }; // no collision shape: never checked
    });
    for (const m of old) m.dispose();
    this.rig.root.visible = false;
  }

  get root(): THREE.Group {
    return this.rig.root;
  }

  get visible(): boolean {
    return this.rig.root.visible;
  }

  /** The commanded pose drawn, or null while hidden. */
  get q(): number[] | null {
    return this.shown ? [...this.shown] : null;
  }

  /** Draw at `q` (SI, `joint_order`), or hide with null. */
  show(q: readonly number[] | null): void {
    if (!q || q.length !== this.rig.joints.length) {
      this.shown = null;
      this.rig.root.visible = false;
      return;
    }
    this.shown = [...q];
    this.rig.setJointPositions(this.shown);
    this.rig.root.visible = true;
  }

  setTheme(dark: boolean): void {
    this.material.color.setHex(dark ? GHOST_COLOURS.dark : GHOST_COLOURS.light);
  }

  dispose(): void {
    this.rig.root.traverse((o) => (o as THREE.Mesh).geometry?.dispose());
    this.material.dispose();
  }
}
