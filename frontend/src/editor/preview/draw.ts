/**
 * The preview's three.js drawing of a `Skeleton` (P6-T7): bones as rods,
 * revolute joints as discs on their axis, prismatic joints as sleeves, frames
 * as x/y/z triads (red, green, blue: `createFrameTriad` from `viewer/`), the
 * tool as a cyan dot. The selected joint is drawn in amber. Everything sits
 * under one Z-up group (ADR-0002) that `viewer/`'s scene turns to Y-up.
 */
import * as THREE from 'three';
import { ZUP_TO_YUP } from '../../viewer/buildRobot';
import { createFrameTriad } from '../../viewer/scene';
import { ROUND_KINDS, type PreviewPart } from './parts';
import type { Skeleton, Vec3 } from './skeleton';

const UP = new THREE.Vector3(0, 1, 0); // three.js cylinders and boxes run along their local Y

const COLOURS = {
  bone: 0x94a3b8,
  joint: 0x6366f1,
  selected: 0xf59e0b,
  tool: 0x22d3ee,
  base: 0x475569,
};

/** What the preview has drawn, for tests (`window.__editorPreview`). */
export interface DrawnInfo {
  joints: { name: string; tag: string; origin: Vec3; selected: boolean }[];
  bones: number;
  frames: string[];
  tools: Vec3[];
  /** The builder's parts drawn (Phase 7): kind per part. */
  parts: string[];
}

export class SkeletonView {
  /** The Z-up root; add it to the scene. */
  readonly root = new THREE.Group();
  private readonly content = new THREE.Group();
  /** The builder's parts (Phase 7), drawn as simple solids around the stick figure. */
  private readonly partsGroup = new THREE.Group();
  private readonly partMaterials = new Map<string, THREE.MeshStandardMaterial>();
  private readonly partGeometry = {
    round: new THREE.CylinderGeometry(1, 1, 1, 32),
    box: new THREE.BoxGeometry(1, 1, 1),
  };
  private drawnParts: PreviewPart[] = [];
  private readonly geometry = {
    rod: new THREE.CylinderGeometry(1, 1, 1, 14),
    disc: new THREE.CylinderGeometry(0.022, 0.022, 0.05, 28),
    sleeve: new THREE.BoxGeometry(0.04, 0.075, 0.04),
    dot: new THREE.SphereGeometry(0.011, 16, 12),
    base: new THREE.CylinderGeometry(0.07, 0.08, 0.012, 40),
  };
  private readonly material = {
    bone: new THREE.MeshStandardMaterial({ color: COLOURS.bone, metalness: 0.35, roughness: 0.45 }),
    joint: new THREE.MeshStandardMaterial({ color: COLOURS.joint, metalness: 0.2, roughness: 0.4 }),
    selected: new THREE.MeshStandardMaterial({
      color: COLOURS.selected,
      emissive: COLOURS.selected,
      emissiveIntensity: 0.45,
      metalness: 0.2,
      roughness: 0.4,
    }),
    tool: new THREE.MeshBasicMaterial({ color: COLOURS.tool }),
    base: new THREE.MeshStandardMaterial({ color: COLOURS.base, metalness: 0.2, roughness: 0.7 }),
  };
  private jointMeshes = new Map<string, THREE.Mesh>();
  private selected: string | null = null;
  private drawn: Skeleton | null = null;
  private readonly triads: THREE.Group[] = [];

  constructor() {
    this.root.name = 'editor preview';
    this.root.rotation.copy(ZUP_TO_YUP);
    this.root.add(this.content);
    this.partsGroup.name = 'builder parts';
    this.root.add(this.partsGroup);
    const base = new THREE.Mesh(this.geometry.base, this.material.base);
    base.rotation.x = Math.PI / 2; // its axis along the model's Z
    base.position.z = 0.006;
    base.receiveShadow = true;
    this.root.add(base);
  }

  /** Draw a new pose (or nothing, while the draft has problems: the last good pose is kept, dimmed). */
  draw(skeleton: Skeleton | null): void {
    if (!skeleton) {
      this.setDim(true);
      return;
    }
    this.setDim(false);
    this.drawn = skeleton;
    this.content.clear();
    this.jointMeshes = new Map();
    for (const [a, b] of skeleton.bones) this.content.add(this.rod(a, b));
    for (const joint of skeleton.joints) {
      const prismatic = joint.type === 'prismatic';
      const mesh = new THREE.Mesh(prismatic ? this.geometry.sleeve : this.geometry.disc, this.jointMaterial(joint.name));
      mesh.position.set(...joint.origin);
      mesh.quaternion.setFromUnitVectors(UP, new THREE.Vector3(...joint.axis).normalize());
      mesh.castShadow = true;
      mesh.userData['joint'] = joint.name;
      mesh.name = `${joint.tag} ${joint.name}`;
      this.jointMeshes.set(joint.name, mesh);
      this.content.add(mesh);
    }
    for (const frame of skeleton.frames) {
      const triad = this.triad(0.08);
      triad.matrixAutoUpdate = false;
      triad.matrix.fromArray(frame.matrix).transpose(); // row-major -> three.js column-major
      triad.name = `frame ${frame.label}`;
      this.content.add(triad);
    }
    for (const tool of skeleton.tools) {
      const dot = new THREE.Mesh(this.geometry.dot, this.material.tool);
      dot.position.set(...tool.position);
      dot.name = `tool ${tool.name}`;
      this.content.add(dot);
    }
  }

  /**
   * Draw the builder's parts (or none): a cylinder along local z for round
   * kinds, a box for the others, in each part's material colour.
   */
  drawParts(parts: readonly PreviewPart[]): void {
    this.partsGroup.clear();
    this.drawnParts = [...parts];
    for (const part of parts) {
      const round = ROUND_KINDS.has(part.kind);
      const mesh = new THREE.Mesh(round ? this.partGeometry.round : this.partGeometry.box, this.partMaterial(part.color));
      const pose = new THREE.Matrix4().fromArray(part.matrix).transpose(); // row-major -> column-major
      const shape = new THREE.Matrix4();
      if (round) {
        // three.js cylinders run along their local Y: turn Y onto the part's z, then scale.
        shape.makeRotationX(Math.PI / 2).multiply(new THREE.Matrix4().makeScale(part.radius, part.length, part.radius));
      } else {
        shape.makeScale(...part.size);
      }
      mesh.matrixAutoUpdate = false;
      mesh.matrix.copy(pose.multiply(shape));
      mesh.name = `part ${part.name}`;
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      this.partsGroup.add(mesh);
    }
  }

  /** Show or hide the parts (the stick figure stays). */
  showParts(on: boolean): void {
    this.partsGroup.visible = on;
  }

  private partMaterial(color: string): THREE.MeshStandardMaterial {
    let material = this.partMaterials.get(color);
    if (!material) {
      material = new THREE.MeshStandardMaterial({ color, metalness: 0.35, roughness: 0.5 });
      this.partMaterials.set(color, material);
    }
    return material;
  }

  /** Highlight a joint (or none). */
  select(name: string | null): void {
    this.selected = name;
    for (const [joint, mesh] of this.jointMeshes) mesh.material = this.jointMaterial(joint);
  }

  /** The joint under a ray, if any (clicking a joint selects it). */
  pick(raycaster: THREE.Raycaster): string | null {
    const hits = raycaster.intersectObjects([...this.jointMeshes.values()], false);
    return (hits[0]?.object.userData['joint'] as string | undefined) ?? null;
  }

  info(): DrawnInfo {
    const s = this.drawn;
    return {
      joints: (s?.joints ?? []).map((j) => ({ name: j.name, tag: j.tag, origin: j.origin, selected: j.name === this.selected })),
      bones: s?.bones.length ?? 0,
      frames: (s?.frames ?? []).map((f) => f.label),
      tools: (s?.tools ?? []).map((t) => t.position),
      parts: this.drawnParts.map((p) => p.kind),
    };
  }

  private jointMaterial(name: string): THREE.Material {
    return name === this.selected ? this.material.selected : this.material.joint;
  }

  private rod(a: Vec3, b: Vec3): THREE.Mesh {
    const from = new THREE.Vector3(...a);
    const to = new THREE.Vector3(...b);
    const dir = to.clone().sub(from);
    const mesh = new THREE.Mesh(this.geometry.rod, this.material.bone);
    mesh.scale.set(0.009, dir.length(), 0.009);
    mesh.position.copy(from).addScaledVector(dir, 0.5);
    mesh.quaternion.setFromUnitVectors(UP, dir.normalize());
    mesh.castShadow = true;
    return mesh;
  }

  /** A frame triad; triads are built once per size and cloned (they share geometry). */
  private triad(size: number): THREE.Group {
    let proto = this.triads.find((t) => t.userData['size'] === size);
    if (!proto) {
      proto = createFrameTriad(size);
      proto.userData['size'] = size;
      this.triads.push(proto);
    }
    return proto.clone();
  }

  private setDim(dim: boolean): void {
    for (const m of [this.material.bone, this.material.joint, this.material.selected, ...this.partMaterials.values()]) {
      m.transparent = dim;
      m.opacity = dim ? 0.3 : 1;
    }
  }
}
