/**
 * Drag the IK target in 3D (Phase 7, P7-T11; UI_DESIGN.md §6 "a draggable
 * sphere with a 3-axis gizmo").
 *
 * three's `TransformControls` moves the target marker, which lives in the
 * viewer's Z-up world group, so its position is already the Z-up target in
 * metres. Each move goes to the app (`App.dragTarget`), which sends
 * `ik.solve` at most `DRAG_IK_HZ` times a second (`RateGate`): the browser
 * still never solves IK itself (ADR-0001). The orbit controls pause while
 * the gizmo is held.
 */
import type * as THREE from 'three';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import type { Vec3 } from '../api/messages';

/** The most `ik.solve` requests a second while dragging. */
export const DRAG_IK_HZ = 30;

/** Lets something happen at most `hz` times a second. */
export class RateGate {
  private last = -Infinity;
  readonly intervalMs: number;

  constructor(hz: number) {
    this.intervalMs = 1000 / hz;
  }

  /** Whether enough time has passed since the last `mark`. */
  ready(nowMs: number): boolean {
    return nowMs - this.last >= this.intervalMs;
  }

  mark(nowMs: number): void {
    this.last = nowMs;
  }
}

/** What the drag needs from the viewer. */
export interface DragHost {
  readonly scene: THREE.Scene;
  readonly targetMarker: THREE.Object3D;
  readonly activeCamera: THREE.Camera;
  /** The orbit controls, paused while dragging (null without WebGL). */
  readonly orbit: { enabled: boolean } | null;
  readonly domElement: HTMLElement;
  /** Called with the new camera when the projection changes. */
  onCameraChange(listener: (camera: THREE.Camera) => void): void;
}

export interface DragHandlers {
  /** The gizmo was grabbed (true) or let go (false). */
  onDragging(dragging: boolean): void;
  /** The target moved: Z-up, metres. */
  onMove(target: Vec3): void;
}

export class TargetDrag {
  private readonly controls: TransformControls;
  /** The gizmo's helper object, to hide it in a PNG. */
  readonly helper: THREE.Object3D;
  private wanted = true;
  private allowed = true;

  constructor(host: DragHost, handlers: DragHandlers) {
    const tc = new TransformControls(host.activeCamera, host.domElement);
    tc.setMode('translate');
    tc.setSpace('world');
    tc.setSize(0.7);
    tc.attach(host.targetMarker);
    tc.addEventListener('dragging-changed', (e) => {
      const dragging = Boolean(e.value);
      if (host.orbit) host.orbit.enabled = !dragging;
      handlers.onDragging(dragging);
    });
    tc.addEventListener('objectChange', () => {
      const p = host.targetMarker.position;
      handlers.onMove([p.x, p.y, p.z]);
    });
    host.onCameraChange((camera) => (tc.camera = camera));
    this.controls = tc;
    this.helper = tc.getHelper();
    host.scene.add(this.helper);
  }

  /** The user's choice (the view toolbar's *Drag target*). */
  get enabled(): boolean {
    return this.wanted;
  }

  setEnabled(on: boolean): void {
    this.wanted = on;
    this.apply();
  }

  /** Whether the target can be dragged now (IK mode only). */
  setAllowed(on: boolean): void {
    this.allowed = on;
    this.apply();
  }

  private apply(): void {
    const on = this.wanted && this.allowed;
    this.controls.enabled = on;
    this.helper.visible = on;
  }
}
