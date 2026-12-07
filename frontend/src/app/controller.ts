/**
 * App state and main loop.
 *
 * The browser never computes kinematics (ADR-0001). It talks to the backend
 * session over the WebSocket (`api/ws.ts`): IK targets go out as `ik.solve`,
 * joint sliders as `joints.command`, and the robot is drawn from the `state`
 * stream, which moves at the joints' velocity limits. Everything is SI and
 * Z-up; only the UI shows degrees and millimetres.
 *
 * Any robot file works: joints, units, target ranges and demo paths all come
 * from its description (`GET /api/robots/{name}`).
 */
import type { IkResult, RobotModelJson, RobotSummary, StateMessage, Vec3 } from '../api/messages';
import type { WsClient } from '../api/ws';
import { InterferenceChecker } from '../collision/interference';
import { checkerOptions, fetchRobotModel, toSi } from '../robots/description';
import type { ModelRig } from '../robots/types';
import type { Mode } from '../ui/panels';
import { Ui } from '../ui/panels';
import { buildRobot } from '../viewer/buildRobot';
import { Viewer } from '../viewer/scene';
import type { PathType } from './paths';
import { availablePaths, pathTarget } from './paths';

const TARGET_COLOURS = { ok: 0x22c55e, error: 0xef4444, clamped: 0xf59e0b } as const;
/** Path time per frame, as in v4. */
const PATH_DT = 0.012;

export class App {
  readonly ui = new Ui();
  readonly viewer: Viewer;
  /** The robot shown (and loaded in the backend session). */
  robot = '';
  mode: Mode = 'ik';
  dark = true;
  autoPath: PathType | 'off' = 'off';
  autoPathTime = 0;
  /**
   * This tab is in hardware mode. Motion on hardware arrives in Phase 3, so
   * nothing is commanded meanwhile: IK only answers whether the target is
   * reachable (`apply: false`), and the joint sliders and paths are locked.
   */
  hardware = false;
  /** Called with each robot once it is loaded and drawn (e.g. for the connect wizard's joints). */
  onRobot: ((model: RobotModelJson) => void) | null = null;
  /** IK target, Z-up, metres. */
  target: Vec3 = [0.3, 0, 0.2];
  /** Joint values drawn now (SI, `joint_order`), from the backend's state stream. */
  q: number[] = [];
  model!: RobotModelJson;
  rig!: ModelRig;
  checker!: InterferenceChecker;

  private readonly models = new Map<string, RobotModelJson>();
  /** The robot the backend session has loaded; states for anything else are stale. */
  private sessionRobot = '';
  /** What FK mode last commanded (SI). */
  private fkCommand: number[] = [];
  private ikDirty = true;
  private ikInFlight = false;
  private poseDirty = true;

  constructor(
    readonly ws: WsClient,
    readonly robots: RobotSummary[],
    container: HTMLElement,
    preserveDrawingBuffer: boolean,
  ) {
    this.viewer = new Viewer(container, preserveDrawingBuffer);
    this.ui.fillRobotOptions(robots, '');
    this.bindEvents();
    ws.on('session.robot_loaded', (m) => {
      this.sessionRobot = m.name;
      if (this.mode === 'ik') this.ikDirty = true; // e.g. after a reconnect
    });
    ws.on('state', (s) => this.onState(s));
    ws.onStatus((status) => {
      if (status !== 'open') this.ui.showLatency(NaN);
    });
  }

  private bindEvents(): void {
    const { ui } = this;
    ui.robotSelect.addEventListener('change', () => void this.setRobot(ui.robotSelect.value));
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

  /** Load a robot in the backend session and draw it. */
  async setRobot(name: string): Promise<void> {
    this.robot = name;
    this.ui.robotSelect.value = name;
    let model = this.models.get(name);
    if (!model) {
      model = await fetchRobotModel(name);
      this.models.set(name, model);
    }
    await this.ws.loadRobot(name);
    if (this.robot !== name) return; // the user picked another robot meanwhile

    this.model = model;
    this.rig = buildRobot(model);
    this.viewer.setRobot(this.rig.root);
    this.checker = new InterferenceChecker(this.rig.root, checkerOptions(model));
    this.setPose(model.home);
    this.fkCommand = [...model.home];

    this.ui.configureTargetSliders(model.display.target_range);
    const paths = availablePaths(model.display.paths);
    this.ui.setAvailablePaths(paths);
    if (this.autoPath !== 'off' && !paths.includes(this.autoPath)) this.setAutoPath('off');
    this.target = model.display.default_target ?? (await this.homeTcp(model));
    this.refreshTarget();
    this.buildFkSliders();
    this.viewer.clearTrail();
    if (this.mode === 'ik') this.ikDirty = true;
    else this.ui.showManual();
    this.onRobot?.(model);
  }

  /** Where the first end effector is at home, from the backend FK. */
  private async homeTcp(model: RobotModelJson): Promise<Vec3> {
    const res = await this.ws.request({ type: 'fk.compute', q: model.home });
    const m = res.ee[model.end_effectors[0]!.name]!;
    return [m[3]!, m[7]!, m[11]!];
  }

  /** Draw the robot at `q` (SI). */
  setPose(q: readonly number[]): void {
    this.q = [...q];
    this.rig.setJointPositions(this.q);
    this.poseDirty = true;
    this.ui.updateTelemetry(this.rig.joints, this.q, this.mode);
  }

  private onState(s: StateMessage): void {
    if (this.mode === 'selftest' || !this.rig) return;
    if (s.q.length !== this.rig.joints.length || this.sessionRobot !== this.robot) return;
    this.setPose(s.q);
    const tcp = s.ee[this.model.end_effectors[0]!.name];
    this.ui.showTcp(tcp);
    if (tcp && this.autoPath !== 'off' && this.mode === 'ik') this.viewer.pushTrail(tcp);
  }

  setMode(mode: Mode): void {
    this.mode = mode;
    this.ui.setMode(mode);
    this.viewer.targetMarker.visible = mode === 'ik';
    if (mode === 'ik') {
      this.ikDirty = true;
    } else if (mode === 'fk') {
      this.fkCommand = [...this.q];
      this.buildFkSliders();
      this.ui.showManual();
      this.viewer.showReach(null);
    }
  }

  setHardware(on: boolean): void {
    if (on === this.hardware) return;
    this.hardware = on;
    if (on) this.setAutoPath('off');
    this.ui.setMotionLocked(on);
    if (this.mode === 'ik') this.ikDirty = true;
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

  /** FK mode: command joints given in display units (degrees / mm), e.g. from `?q=`. */
  setJoints(qDisplay: number[]): void {
    if (this.hardware) return;
    this.fkCommand = toSi(this.rig.joints, qDisplay);
    this.buildFkSliders();
    this.ws.send({ type: 'joints.command', q: this.fkCommand });
  }

  private buildFkSliders(): void {
    this.ui.buildFkSliders(this.rig.joints, this.fkCommand, (idx, si) => {
      if (this.mode !== 'fk' || this.hardware) return;
      this.fkCommand[idx] = si;
      this.ws.send({ type: 'joints.command', q: this.fkCommand });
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

  private showIk(res: IkResult): void {
    const look = this.ui.showIkResult(res);
    this.viewer.setTargetColor(TARGET_COLOURS[look]);
    this.viewer.showReach(res.clamped ? res.target : null);
  }

  private async syncIk(): Promise<void> {
    this.ikDirty = false;
    this.ikInFlight = true;
    const robot = this.robot;
    const t0 = performance.now();
    try {
      const res = await this.ws.request({
        type: 'ik.solve',
        target: { xyz: this.target },
        ...(this.hardware ? { apply: false } : {}),
      });
      if (robot !== this.robot || this.mode !== 'ik') return;
      this.ui.showLatency(performance.now() - t0);
      this.showIk(res);
    } catch (err) {
      console.error('IK request failed:', err);
    } finally {
      this.ikInFlight = false;
    }
  }

  /** One animation frame. */
  frame(): void {
    if (!this.rig) {
      this.viewer.render();
      return;
    }
    if (this.mode === 'ik' && this.autoPath !== 'off') {
      this.autoPathTime += PATH_DT;
      const p = pathTarget(this.model.display.paths, this.autoPath, this.autoPathTime);
      if (p) {
        this.target = p;
        this.refreshTarget();
        this.ikDirty = true;
      }
    }
    if (this.mode === 'ik' && this.ikDirty && !this.ikInFlight && this.sessionRobot === this.robot) {
      void this.syncIk();
    }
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
