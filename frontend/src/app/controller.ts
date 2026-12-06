/**
 * App state and main loop, ported from the v4 script's globals.
 *
 * The browser never computes kinematics (ADR-0001): IK and FK results come
 * from the backend, and the viewer only applies joint values to the drawn
 * robot. The UI asks the backend again only when the target or joints change.
 */
import type { LegacyConfig, RobotType, Vec3Json } from '../api/messages';
import { solveFk, solveIk } from '../api/rest';
import { InterferenceChecker } from '../collision/interference';
import type { RobotModelJson } from '../robots/description';
import { checkerOptions } from '../robots/description';
import type { ModelRig } from '../robots/types';
import type { Mode } from '../ui/panels';
import { Ui } from '../ui/panels';
import { buildRobot } from '../viewer/buildRobot';
import { Viewer } from '../viewer/scene';
import type { PathType } from './paths';
import { pathTarget } from './paths';

const TARGET_COLOURS = { ok: 0x22c55e, error: 0xef4444, clamped: 0xf59e0b } as const;

export class App {
  readonly ui = new Ui();
  readonly viewer: Viewer;
  robot: RobotType = 'scara';
  mode: Mode = 'ik';
  dark = true;
  autoPath: PathType | 'off' = 'off';
  autoPathTime = 0;
  target: Vec3Json = { x: 0.26, y: 0.15, z: 0.3 };
  jointValues: number[] = [0, 0, 150, 0];
  rig!: ModelRig;
  checker!: InterferenceChecker;

  private ikDirty = true;
  private ikInFlight = false;
  private fkDirty = false;
  private fkInFlight = false;
  private poseDirty = true;

  constructor(
    readonly cfg: LegacyConfig,
    readonly models: Record<RobotType, RobotModelJson>,
    container: HTMLElement,
    preserveDrawingBuffer: boolean,
  ) {
    this.viewer = new Viewer(container, preserveDrawingBuffer);
    this.ui.fillRobotOptions(cfg, this.robot);
    this.bindEvents();
    this.setRobot(this.robot);
  }

  private bindEvents(): void {
    const { ui } = this;
    ui.robotSelect.addEventListener('change', () => this.setRobot(ui.robotSelect.value as RobotType));
    ui.themeButton.addEventListener('click', () => this.toggleTheme());
    ui.modeIk.addEventListener('click', () => this.setMode('ik'));
    ui.modeFk.addEventListener('click', () => this.setMode('fk'));
    for (const slider of Object.values(ui.targetSliders)) {
      slider.addEventListener('input', () => this.onTargetSliders());
    }
    for (const [type, btn] of Object.entries(ui.pathButtons)) {
      btn.addEventListener('click', () => this.setAutoPath(type as PathType | 'off'));
    }
  }

  /** Build and show a robot; v4's `rebuildActiveRobotMesh`. */
  setRobot(type: RobotType, sync = true): void {
    this.robot = type;
    this.ui.robotSelect.value = type;
    this.rig = buildRobot(this.models[type]);
    this.viewer.setRobot(this.rig.root);
    this.checker = new InterferenceChecker(this.rig.root, checkerOptions(this.rig.model));

    const cfg = this.cfg[type];
    this.jointValues = [...cfg.home];
    this.ui.configureTargetSliders(cfg.workspace);
    const [x, y, z] = cfg.default_target;
    this.target = { x, y, z };
    this.refreshTarget();
    this.buildFkSliders();
    this.updateMesh();
    this.ui.updateTelemetry(cfg.joints, this.jointValues, this.mode);
    this.viewer.clearTrail();
    if (sync) {
      if (this.mode === 'ik') this.ikDirty = true;
      else this.fkDirty = true;
    }
  }

  /** Pose the drawn robot from `jointValues`; v4's `updateRobot3DMesh`. */
  updateMesh(): void {
    this.rig.applyJoints(this.jointValues);
    this.poseDirty = true;
  }

  setMode(mode: Mode): void {
    this.mode = mode;
    this.ui.setMode(mode);
    this.viewer.targetMarker.visible = mode === 'ik';
    if (mode === 'ik') {
      this.ikDirty = true;
    } else {
      this.buildFkSliders();
      this.fkDirty = true;
    }
  }

  setAutoPath(type: PathType | 'off'): void {
    this.autoPath = type;
    this.autoPathTime = 0;
    this.viewer.clearTrail();
    this.ui.setPath(type);
  }

  toggleTheme(): void {
    this.dark = !this.dark;
    this.ui.setTheme(this.dark);
    this.viewer.setTheme(this.dark);
  }

  /** Set joints from UI-unit values (FK mode), e.g. from `?q=`. */
  setJoints(q: number[]): void {
    this.jointValues = q;
    this.buildFkSliders();
    this.updateMesh();
    this.ui.updateTelemetry(this.cfg[this.robot].joints, this.jointValues, this.mode);
    this.fkDirty = true;
  }

  private buildFkSliders(): void {
    this.ui.buildFkSliders(this.cfg[this.robot].joints, this.jointValues, (idx, value) => {
      if (this.mode !== 'fk') return;
      this.jointValues[idx] = value;
      this.updateMesh();
      this.ui.updateTelemetry(this.cfg[this.robot].joints, this.jointValues, this.mode);
      this.fkDirty = true;
    });
  }

  private refreshTarget(): void {
    this.ui.showTarget(this.target);
    this.viewer.setTargetPosition(this.target);
  }

  private onTargetSliders(): void {
    this.target = this.ui.readTargetSliders();
    this.refreshTarget();
    this.ikDirty = true;
  }

  private showResult(data: Awaited<ReturnType<typeof solveIk>>): void {
    const state = this.ui.showSolverStatus(data, this.mode);
    this.viewer.setTargetColor(TARGET_COLOURS[state]);
    this.viewer.showReach(state === 'clamped' ? data.target_pos : null);
  }

  private async syncIk(): Promise<void> {
    this.ikDirty = false;
    this.ikInFlight = true;
    const robot = this.robot;
    const t0 = performance.now();
    try {
      const data = await solveIk({ robot_type: robot, ...this.target });
      if (robot !== this.robot || this.mode !== 'ik') return;
      this.ui.showLatency(performance.now() - t0);
      this.jointValues = data.q_ui.slice();
      this.updateMesh();
      this.ui.updateTelemetry(this.cfg[robot].joints, this.jointValues, this.mode);
      this.showResult(data);
      if (this.autoPath !== 'off') this.viewer.pushTrail(data.ee_pos);
    } catch (err) {
      console.error('Backend API error:', err);
    } finally {
      this.ikInFlight = false;
    }
  }

  private async syncFk(): Promise<void> {
    this.fkDirty = false;
    this.fkInFlight = true;
    const robot = this.robot;
    try {
      const data = await solveFk({ robot_type: robot, q: this.jointValues });
      if (robot !== this.robot) return;
      this.showResult(data);
    } catch (err) {
      console.error('Backend API error:', err);
    } finally {
      this.fkInFlight = false;
    }
  }

  /** One animation frame; v4's `animate`. */
  frame(): void {
    if (this.mode === 'ik' && this.autoPath !== 'off') {
      this.autoPathTime += 0.012;
      this.target = pathTarget(this.robot, this.autoPath, this.autoPathTime);
      this.refreshTarget();
      this.ikDirty = true;
    }
    if (this.mode === 'ik' && this.ikDirty && !this.ikInFlight) void this.syncIk();
    if (this.mode === 'fk' && this.fkDirty && !this.fkInFlight) void this.syncFk();
    if (this.poseDirty && this.mode !== 'selftest') {
      this.poseDirty = false;
      const result = this.checker.check();
      this.checker.highlight(result);
      this.ui.showInterference(result);
    }
    this.viewer.setTargetPosition(this.target);
    this.viewer.render();
  }

  start(): void {
    const loop = () => {
      requestAnimationFrame(loop);
      this.frame();
    };
    loop();
  }
}
