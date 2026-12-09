/**
 * The 3D scene, ported from v4: camera, lights, floor, grid, world triad, IK
 * target marker, reach marker and the TCP trail. The robot is added with
 * `setRobot`, and its ghost (hardware mode, `ghost.ts`) with `setGhost`.
 *
 * The scene is three.js Y-up. Everything robot-related is Z-up (ADR-0002):
 * the robot root built by `buildRobot.ts` and the `world` group holding the
 * world triad, target, reach marker and trail each carry the one rotation to
 * Y-up, so every position passed in here is a Z-up `Vec3` in metres.
 *
 * Phase 7 (P7-T8): `camera` is the perspective camera; `rig` (`camera.ts`)
 * adds an orthographic one, and `activeCamera` is the one drawn. View
 * presets, *Fit* and *PNG* are here; the workspace cloud (`cloud.ts`) goes
 * in the world group through `setCloud`.
 */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import type { Vec3 } from '../api/messages';
import { ZUP_TO_YUP } from './buildRobot';
import { CameraRig, presetDirection, type Projection, type ViewPreset } from './camera';
import { capturePng } from './png';
import type { GhostRobot } from './ghost';

const TRAIL_N = 400;

/** Theme colours of the 3D viewport (docs/UI_DESIGN.md §3, `--viewport-bg`). */
const THEME_3D = {
  dark: { bg: 0x0b1120, fog: 0.18, ambient: 0.35, shadow: 0.35, gridMajor: 0x6366f1, gridMinor: 0x334155 },
  light: { bg: 0xf1f5f9, fog: 0.12, ambient: 0.6, shadow: 0.18, gridMajor: 0x4f46e5, gridMinor: 0xcbd5e1 },
} as const;

/**
 * three.js r155+ uses physically based light units. Multiplying the v4
 * (r128, legacy lights) intensities by π gives the same irradiance.
 */
const LEGACY_LIGHT_SCALE = Math.PI;

export class Viewer {
  readonly scene = new THREE.Scene();
  /** Z-up model world (ADR-0002): target, reach marker, trail and world triad. */
  private readonly world = new THREE.Group();
  /** The perspective camera (the editor's preview sets its aspect). */
  readonly camera: THREE.PerspectiveCamera;
  /** Perspective and orthographic (P7-T8). */
  readonly rig: CameraRig;
  readonly renderer: THREE.WebGLRenderer | null;
  private readonly controls: OrbitControls | null;
  private readonly cameraListeners: ((camera: THREE.Camera) => void)[] = [];
  /** Hidden in a PNG (e.g. the drag gizmo). */
  private readonly pngHidden: THREE.Object3D[] = [];
  private cloud: THREE.Object3D | null = null;
  private readonly ambientLight: THREE.AmbientLight;
  private readonly groundPlane: THREE.Mesh<THREE.PlaneGeometry, THREE.ShadowMaterial>;
  private gridHelper: THREE.GridHelper | null = null;
  readonly targetMarker: THREE.Group;
  private readonly targetSphereMat: THREE.MeshStandardMaterial;
  private readonly reachMarker: THREE.Mesh;
  private readonly reachLine: THREE.Line;
  private readonly trailLine: THREE.Line;
  private readonly trailPositions = new Float32Array(TRAIL_N * 3);
  private trailCount = 0;
  private robotRoot: THREE.Object3D | null = null;
  private ghost: GhostRobot | null = null;
  private dark = true;

  constructor(
    private readonly container: HTMLElement,
    preserveDrawingBuffer = false,
  ) {
    const [w, h] = containerSize(container);
    this.camera = new THREE.PerspectiveCamera(45, w / h, 0.05, 100);
    this.camera.position.set(1.55, 1.15, 1.75);
    this.rig = new CameraRig(this.camera);

    const gl = createRenderer(container, this.camera, preserveDrawingBuffer);
    this.renderer = gl?.renderer ?? null;
    this.controls = gl?.controls ?? null;
    this.camera.lookAt(0, 0.32, 0.1);

    const scene = this.scene;
    this.ambientLight = new THREE.AmbientLight(0xffffff, 0.35 * LEGACY_LIGHT_SCALE);
    scene.add(this.ambientLight);
    scene.add(new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.55 * LEGACY_LIGHT_SCALE));

    const dirLight = new THREE.DirectionalLight(0xffffff, 1.1 * LEGACY_LIGHT_SCALE);
    dirLight.position.set(2.5, 4.5, 2.0);
    dirLight.castShadow = true;
    dirLight.shadow.mapSize.set(2048, 2048);
    Object.assign(dirLight.shadow.camera, { left: -1.2, right: 1.2, top: 1.2, bottom: -1.2, near: 0.5, far: 10 });
    dirLight.shadow.bias = -0.0004;
    scene.add(dirLight);

    // v4's PointLight had linear falloff (decay 1) in the legacy light model.
    const bluePoint = new THREE.PointLight(0x6366f1, 0.8 * LEGACY_LIGHT_SCALE, 5, 1);
    bluePoint.position.set(-2, 2, -1);
    scene.add(bluePoint);

    this.groundPlane = new THREE.Mesh(new THREE.PlaneGeometry(10, 10), new THREE.ShadowMaterial({ opacity: 0.25 }));
    this.groundPlane.rotation.x = -Math.PI / 2;
    this.groundPlane.position.y = -0.0005;
    this.groundPlane.receiveShadow = true;
    scene.add(this.groundPlane);

    this.world.rotation.copy(ZUP_TO_YUP);
    scene.add(this.world);
    this.world.add(createFrameTriad(0.3));

    this.targetSphereMat = new THREE.MeshStandardMaterial({
      color: 0x22c55e,
      emissive: 0x22c55e,
      emissiveIntensity: 0.6,
      wireframe: true,
    });
    this.targetMarker = new THREE.Group();
    this.targetMarker.add(new THREE.Mesh(new THREE.SphereGeometry(0.03, 16, 12), this.targetSphereMat));
    this.targetMarker.add(createFrameTriad(0.15));
    this.world.add(this.targetMarker);

    this.reachMarker = new THREE.Mesh(
      new THREE.SphereGeometry(0.012, 16, 12),
      new THREE.MeshBasicMaterial({ color: 0xf59e0b }),
    );
    this.reachMarker.visible = false;
    this.world.add(this.reachMarker);
    const lineGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
    this.reachLine = new THREE.Line(lineGeo, new THREE.LineDashedMaterial({ color: 0xf59e0b, dashSize: 0.015, gapSize: 0.01 }));
    this.reachLine.visible = false;
    this.world.add(this.reachLine);

    const trailGeo = new THREE.BufferGeometry();
    trailGeo.setAttribute('position', new THREE.BufferAttribute(this.trailPositions, 3));
    trailGeo.setDrawRange(0, 0);
    this.trailLine = new THREE.Line(
      trailGeo,
      new THREE.LineBasicMaterial({ color: 0xa855f7, transparent: true, opacity: 0.85 }),
    );
    this.trailLine.frustumCulled = false;
    this.world.add(this.trailLine);

    this.setTheme(true);
    window.addEventListener('resize', () => this.onResize());
    // Phase 8: the view fills its place in the app shell, not the window.
    if (typeof ResizeObserver !== 'undefined') new ResizeObserver(() => this.onResize()).observe(container);
  }

  setTheme(dark: boolean): void {
    this.dark = dark;
    this.ghost?.setTheme(dark);
    const t = dark ? THEME_3D.dark : THEME_3D.light;
    this.scene.fog = new THREE.FogExp2(t.bg, t.fog);
    this.renderer?.setClearColor(t.bg, 1);
    this.ambientLight.intensity = t.ambient * LEGACY_LIGHT_SCALE;
    this.groundPlane.material.opacity = t.shadow;
    if (this.gridHelper) {
      this.scene.remove(this.gridHelper);
      this.gridHelper.dispose();
    }
    this.gridHelper = new THREE.GridHelper(10, 100, t.gridMajor, t.gridMinor);
    this.scene.add(this.gridHelper);
  }

  /** Replace the drawn robot. The old one's geometry is disposed. */
  setRobot(root: THREE.Object3D): void {
    if (this.robotRoot) {
      this.scene.remove(this.robotRoot);
      this.robotRoot.traverse((o) => (o as THREE.Mesh).geometry?.dispose());
    }
    this.robotRoot = root;
    this.scene.add(root);
  }

  /** Replace the ghost robot (hidden until `showGhost`). The old one is disposed. */
  setGhost(ghost: GhostRobot | null): void {
    if (this.ghost) {
      this.scene.remove(this.ghost.root);
      this.ghost.dispose();
    }
    this.ghost = ghost;
    if (ghost) {
      ghost.setTheme(this.dark);
      this.scene.add(ghost.root);
    }
  }

  /** Draw the ghost at the commanded pose `q` (SI), or hide it with null. */
  showGhost(q: readonly number[] | null): void {
    this.ghost?.show(q);
  }

  /** What the ghost shows, for tests (`window.__viewer`). */
  ghostInfo(): { visible: boolean; q: number[] | null; opacity: number | null } {
    const g = this.ghost;
    return { visible: g?.visible ?? false, q: g?.q ?? null, opacity: g?.material.opacity ?? null };
  }

  setTargetPosition(p: Vec3): void {
    this.targetMarker.position.set(...p);
  }

  setTargetColor(hex: number): void {
    this.targetSphereMat.color.setHex(hex);
    this.targetSphereMat.emissive.setHex(hex);
  }

  /** Show where the target was moved to when it was out of reach. */
  showReach(reached: Vec3 | null): void {
    if (!reached) {
      this.reachMarker.visible = this.reachLine.visible = false;
      return;
    }
    this.reachMarker.position.set(...reached);
    this.reachLine.geometry.setFromPoints([this.targetMarker.position.clone(), this.reachMarker.position.clone()]);
    this.reachLine.computeLineDistances();
    this.reachMarker.visible = this.reachLine.visible = true;
  }

  pushTrail(p: Vec3): void {
    if (this.trailCount < TRAIL_N) {
      this.trailCount++;
    } else {
      this.trailPositions.copyWithin(0, 3);
    }
    const i = (this.trailCount - 1) * 3;
    this.trailPositions.set(p, i);
    this.trailLine.geometry.attributes.position!.needsUpdate = true;
    this.trailLine.geometry.setDrawRange(0, this.trailCount);
  }

  clearTrail(): void {
    this.trailCount = 0;
    this.trailLine.geometry.setDrawRange(0, 0);
  }

  render(): void {
    this.targetMarker.rotation.z += 0.01; // spin about the vertical (Z-up world)
    this.controls?.update();
    this.renderer?.render(this.scene, this.rig.active);
  }

  // ---- Phase 7 (P7-T8, P7-T11): cameras, PNG, workspace cloud ----

  /** The camera drawn now. */
  get activeCamera(): THREE.PerspectiveCamera | THREE.OrthographicCamera {
    return this.rig.active;
  }

  /** The orbit controls (null without WebGL): paused while the target is dragged. */
  get orbit(): OrbitControls | null {
    return this.controls;
  }

  /** The canvas (a detached element without WebGL). */
  get domElement(): HTMLElement {
    return this.renderer?.domElement ?? document.createElement('canvas');
  }

  get projection(): Projection {
    return this.rig.projection;
  }

  onCameraChange(listener: (camera: THREE.Camera) => void): void {
    this.cameraListeners.push(listener);
  }

  setProjection(projection: Projection): void {
    this.rig.setProjection(projection, this.orbitTarget());
    this.cameraChanged();
  }

  /** Look at the robot from a preset direction, fitted. */
  viewFrom(preset: ViewPreset): void {
    const { center, radius } = this.robotSphere();
    this.rig.frame(center, presetDirection(preset), radius);
    this.controls?.target.copy(center);
    this.cameraChanged();
  }

  /** Fit the robot in the view, looking from where the camera is now. */
  fit(): void {
    const { center, radius } = this.robotSphere();
    const d = this.rig.active.position.clone().sub(this.orbitTarget());
    if (d.lengthSq() === 0) d.set(1, 1, 1);
    d.normalize();
    this.rig.frame(center, [d.x, d.y, d.z], radius);
    this.controls?.target.copy(center);
    this.cameraChanged();
  }

  /** The view as a PNG data URL, or null without WebGL. */
  toPng(): string | null {
    if (!this.renderer) return null;
    return capturePng(this.renderer, this.scene, this.rig.active, this.pngHidden);
  }

  /** Leave `obj` out of PNG exports (helpers such as the drag gizmo). */
  hideInPng(obj: THREE.Object3D): void {
    this.pngHidden.push(obj);
  }

  /** Show a Z-up object (the workspace cloud) in the world group, replacing the last one; null removes it. */
  setCloud(cloud: THREE.Object3D | null): void {
    if (this.cloud) this.world.remove(this.cloud);
    this.cloud = cloud;
    if (cloud) this.world.add(cloud);
  }

  private orbitTarget(): THREE.Vector3 {
    return this.controls?.target.clone() ?? new THREE.Vector3(0, 0.32, 0.1);
  }

  /** The robot's bounding sphere (three.js coordinates); a default one without a robot. */
  private robotSphere(): { center: THREE.Vector3; radius: number } {
    const box = this.robotRoot ? new THREE.Box3().setFromObject(this.robotRoot) : new THREE.Box3();
    if (box.isEmpty()) return { center: new THREE.Vector3(0, 0.3, 0), radius: 0.5 };
    const sphere = box.getBoundingSphere(new THREE.Sphere());
    return { center: sphere.center, radius: Math.max(sphere.radius, 0.05) };
  }

  private cameraChanged(): void {
    const cam = this.rig.active;
    if (this.controls) {
      this.controls.object = cam;
      this.controls.update();
    }
    for (const listener of this.cameraListeners) listener(cam);
  }

  private onResize(): void {
    // A hidden container (0 × 0) keeps the last size: nothing is drawn there anyway.
    if (this.container.clientWidth === 0 || this.container.clientHeight === 0) return;
    const [w, h] = containerSize(this.container);
    this.rig.setAspect(w / h);
    this.renderer?.setSize(w, h);
  }
}

/** The container's size in CSS pixels, or the window's while it has none (not laid out yet). */
function containerSize(container: HTMLElement): [number, number] {
  const w = container.clientWidth;
  const h = container.clientHeight;
  return w > 0 && h > 0 ? [w, h] : [window.innerWidth, window.innerHeight];
}

/** WebGL renderer and orbit controls, or null where WebGL is unavailable (v4 kept running). */
function createRenderer(
  container: HTMLElement,
  camera: THREE.PerspectiveCamera,
  preserveDrawingBuffer: boolean,
): { renderer: THREE.WebGLRenderer; controls: OrbitControls } | null {
  try {
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer });
    const [w, h] = containerSize(container);
    renderer.setSize(w, h);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFShadowMap;
    container.appendChild(renderer.domElement);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.05;
    controls.target.set(0, 0.32, 0.1);
    return { renderer, controls };
  } catch (err) {
    console.warn('WebGL unavailable, running without rendering:', err);
    return null;
  }
}

/** RGB = XYZ axis triad (docs/UI_DESIGN.md §3 axis colours). */
export function createFrameTriad(scale = 0.2): THREE.Group {
  const group = new THREE.Group();
  const specs: [number, [number, number, number], [number, number, number]][] = [
    [0xef4444, [0, 0, -Math.PI / 2], [scale / 2, 0, 0]],
    [0x22c55e, [0, 0, 0], [0, scale / 2, 0]],
    [0x3b82f6, [Math.PI / 2, 0, 0], [0, 0, scale / 2]],
  ];
  for (const [color, rot, pos] of specs) {
    const m = new THREE.Mesh(
      new THREE.CylinderGeometry(0.006 * scale, 0.006 * scale, scale),
      new THREE.MeshBasicMaterial({ color }),
    );
    m.rotation.set(rot[0], rot[1], rot[2]);
    m.position.set(pos[0], pos[1], pos[2]);
    group.add(m);
  }
  return group;
}
