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
 *
 * In hardware mode (Phase 3, P3-T9) the solid robot is the **measured** pose
 * (`state.q`) and the ghost robot the **commanded** one (`state.q_cmd`). The
 * joint sliders and the IK target move the real robot only while the motors
 * are enabled; the backend checks every target and may refuse it.
 *
 * Phase 7 (P7-T11): the IK target can also be dragged in 3D (`viewer/drag.ts`);
 * a drag sends `ik.solve` at most 30 times a second. `applyIkResult` shows
 * an `ik.result` that came from elsewhere (the jog pad's `ik.jog`), and
 * `onInterference` hands each collision check to the collision list.
 */
import type { IkResult, RobotModelJson, RobotSummary, StateMessage, Vec3 } from '../api/messages';
import { WsRequestError, type WsClient } from '../api/ws';
import { InterferenceChecker, type InterferenceResult } from '../collision/interference';
import { checkerOptions, fetchRobotList, fetchRobotModel, toSi } from '../robots/description';
import type { ModelRig } from '../robots/types';
import type { Mode } from '../ui/panels';
import { Ui } from '../ui/panels';
import { applyTheme, currentTheme, rememberTheme } from '../ui/theme';
import { buildRobot } from '../viewer/buildRobot';
import { DRAG_IK_HZ, RateGate, TargetDrag } from '../viewer/drag';
import { GhostRobot } from '../viewer/ghost';
import { Viewer } from '../viewer/scene';
import type { PathType } from './paths';
import { availablePaths, pathTarget } from './paths';
import { ghostPose } from './motion';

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
   * This tab is in hardware mode. Until the motors are enabled nothing is
   * commanded: IK only answers whether the target is reachable (`apply: false`)
   * and the joint sliders are locked. Demo paths stay locked on hardware.
   */
  hardware = false;
  /** Hardware mode: the motors are enabled (`hw.motion`), so commands move the real robot. */
  motorsOn = false;
  /** A motion request the backend refused (e.g. `ik.solve` with `apply`), for the toast. */
  onRefusal: ((err: WsRequestError) => void) | null = null;
  /** The last `state` for the robot shown. */
  lastState: StateMessage | null = null;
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
  /** Hardware: the user moved the IK target since the last request, so it may move the robot. */
  private ikMove = false;
  /** Hardware: motors just enabled, the joint sliders wait for the first hardware `q_cmd`. */
  private fkSyncPending = false;
  private poseDirty = true;
  /** The IK target's 3D gizmo (null without WebGL). */
  readonly drag: TargetDrag | null = null;
  /** The gizmo is held: `ik.solve` is rate-limited. */
  private dragging = false;
  private readonly dragGate = new RateGate(DRAG_IK_HZ);
  private readonly interferenceListeners = new Set<(result: InterferenceResult) => void>();
  /** The last collision check, for a listener that joins later. */
  lastInterference: InterferenceResult | null = null;

  constructor(
    readonly ws: WsClient,
    readonly robots: RobotSummary[],
    container: HTMLElement,
    preserveDrawingBuffer: boolean,
  ) {
    this.viewer = new Viewer(container, preserveDrawingBuffer);
    // The starting theme is on <html> already (ui/theme.ts: ?theme= or the remembered choice).
    this.setTheme(currentTheme() === 'dark', false);
    if (this.viewer.renderer) {
      this.drag = new TargetDrag(this.viewer, {
        onDragging: (on) => {
          this.dragging = on;
          if (on) this.setAutoPath('off');
        },
        onMove: (p) => this.dragTarget(p),
      });
      this.viewer.hideInPng(this.drag.helper);
    }
    this.ui.fillRobotOptions(robots, '');
    this.bindEvents();
    ws.on('session.robot_loaded', (m) => {
      this.sessionRobot = m.name;
      if (this.mode === 'ik') this.ikDirty = true; // e.g. after a reconnect
    });
    ws.on('state', (s) => this.onState(s));
    // A refused `joints.command` (hardware mode): the sliders go back to the last accepted target.
    ws.on('error', (e) => {
      if (e.re !== undefined || !this.hardware || !this.rig) return;
      if (e.code !== 'OUT_OF_LIMITS' && e.code !== 'COLLISION' && e.code !== 'HW_NOT_READY') return;
      const back = this.lastState?.q_cmd ?? this.q;
      if (back.length !== this.rig.joints.length) return;
      this.fkCommand = [...back];
      this.ui.setFkSliderValues(this.rig.joints, this.fkCommand);
    });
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
    this.ui.showRobotTitle();
    let model = this.models.get(name);
    if (!model) {
      model = await fetchRobotModel(name);
      this.models.set(name, model);
    }
    await this.ws.loadRobot(name);
    if (this.robot !== name) return; // the user picked another robot meanwhile

    this.model = model;
    const rig = buildRobot(model);
    this.rig = rig;
    // A GLB mesh that doesn't load is drawn as its link's collision shapes; say so.
    void rig.meshes.then((problems) => {
      if (this.rig === rig && problems.length) this.ui.showNotice(problems.join(' '));
    });
    this.viewer.setRobot(this.rig.root);
    this.viewer.setGhost(new GhostRobot(model, this.dark));
    this.lastState = null;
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
    const slidersFollow = this.mode !== 'fk' || (this.hardware && !this.motorsOn);
    this.ui.updateTelemetry(this.rig.joints, this.q, slidersFollow);
  }

  private onState(s: StateMessage): void {
    if (this.mode === 'selftest' || !this.rig) return;
    if (s.q.length !== this.rig.joints.length || this.sessionRobot !== this.robot) return;
    this.lastState = s;
    if (this.fkSyncPending && s.mode === 'hardware' && s.enabled === true && s.source === 'hardware') {
      // The backend starts the command at the measured pose: so do the joint
      // sliders, or the first drag would send the other joints somewhere old.
      this.fkSyncPending = false;
      this.fkCommand = [...s.q_cmd];
      this.ui.setFkSliderValues(this.rig.joints, this.fkCommand);
    }
    this.setPose(s.q);
    this.viewer.showGhost(ghostPose(this.hardware, this.motorsOn, s));
    const tcp = s.ee[this.model.end_effectors[0]!.name];
    this.ui.showTcp(tcp);
    if (tcp && this.autoPath !== 'off' && this.mode === 'ik') this.viewer.pushTrail(tcp);
  }

  setMode(mode: Mode): void {
    this.mode = mode;
    this.ui.setMode(mode);
    this.viewer.targetMarker.visible = mode === 'ik';
    this.drag?.setAllowed(mode === 'ik');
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
    else this.motorsOn = false;
    this.ui.setMotionLocked(on, this.motorsOn);
    this.viewer.showGhost(null);
    if (this.mode === 'ik') this.ikDirty = true;
  }

  /** Hardware mode: the motors were enabled or disabled (`hw.motion`, or a STOP). */
  setMotorsOn(on: boolean): void {
    on = on && this.hardware;
    if (on === this.motorsOn) return;
    this.motorsOn = on;
    this.ikMove = false;
    this.fkSyncPending = on;
    if (!on) this.viewer.showGhost(null);
    this.ui.setMotionLocked(this.hardware, on);
  }

  setAutoPath(type: PathType | 'off'): void {
    this.autoPath = type;
    this.autoPathTime = 0;
    this.viewer.clearTrail();
    this.ui.setPath(type);
  }

  /** The theme button: switch, and remember the choice for the next visit (Phase 8 S2). */
  toggleTheme(): void {
    this.setTheme(!this.dark, true);
  }

  setTheme(dark: boolean, remember: boolean): void {
    this.dark = dark;
    applyTheme(dark ? 'dark' : 'light');
    this.ui.setTheme(dark);
    this.viewer.setTheme(dark);
    if (remember) rememberTheme(dark ? 'dark' : 'light');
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
      if (this.mode !== 'fk' || (this.hardware && (!this.motorsOn || this.fkSyncPending))) return;
      this.fkCommand[idx] = si;
      this.ws.send({ type: 'joints.command', q: this.fkCommand });
    });
  }

  private refreshTarget(): void {
    this.ui.showTarget(this.target);
    this.viewer.setTargetPosition(this.target);
  }

  /** The IK target was dragged in 3D (Z-up, m): solve it, rate-limited while the gizmo is held. */
  dragTarget(p: Vec3): void {
    this.target = [p[0], p[1], p[2]];
    this.ui.showTarget(this.target);
    this.ikDirty = true;
    this.ikMove = true;
  }

  /**
   * Show an `ik.result` the app didn't ask for (the jog pad's `ik.jog`): the
   * target moves to where the tool went, so the next solve doesn't pull it back.
   */
  applyIkResult(res: IkResult): void {
    if (this.mode === 'selftest') return;
    this.target = [res.target[0], res.target[1], res.target[2]];
    this.refreshTarget();
    this.ikDirty = false;
    this.showIk(res);
    if (this.rig && res.q.length === this.rig.joints.length) {
      this.fkCommand = [...res.q];
      if (this.mode === 'fk') this.ui.setFkSliderValues(this.rig.joints, this.fkCommand);
    }
  }

  /** Called after every collision check of the drawn robot; returns an unsubscribe. */
  onInterference(listener: (result: InterferenceResult) => void): () => void {
    this.interferenceListeners.add(listener);
    if (this.lastInterference) listener(this.lastInterference);
    return () => this.interferenceListeners.delete(listener);
  }

  private onTargetSliders(): void {
    this.target = this.ui.readTargetSliders();
    this.refreshTarget();
    this.ikDirty = true;
    this.ikMove = true;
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
    // On hardware only a target the user moved, with the motors on, moves the
    // robot; anything else (a mode switch, a reconnect) just checks the reach.
    const move = this.hardware && this.motorsOn && this.ikMove;
    this.ikMove = false;
    try {
      const res = await this.ws.request({
        type: 'ik.solve',
        target: { xyz: this.target },
        ...(this.hardware ? { apply: move } : {}),
      });
      if (robot !== this.robot || this.mode !== 'ik') return;
      this.ui.showLatency(performance.now() - t0);
      this.showIk(res);
    } catch (err) {
      if (this.hardware && err instanceof WsRequestError && err.code !== 'DISCONNECTED') this.onRefusal?.(err);
      else console.error('IK request failed:', err);
    } finally {
      this.ikInFlight = false;
    }
  }

  /** One animation frame. */
  frame(): void {
    if (this.mode === 'selftest') this.drag?.setAllowed(false);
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
    const now = performance.now();
    if (
      this.mode === 'ik' &&
      this.ikDirty &&
      !this.ikInFlight &&
      this.sessionRobot === this.robot &&
      (!this.dragging || this.dragGate.ready(now))
    ) {
      this.dragGate.mark(now);
      void this.syncIk();
    }
    if (this.poseDirty && this.mode !== 'selftest') {
      this.poseDirty = false;
      const result = this.checker.check();
      this.checker.highlight(result);
      this.ui.showInterference(result);
      this.lastInterference = result;
      for (const listener of this.interferenceListeners) listener(result);
    }
    this.viewer.setTargetPosition(this.target);
    this.viewer.render();
  }

  /**
   * Phase 8: true while another place covers the 3D view (Build): no frames
   * are drawn and no IK is sent until it is shown again.
   */
  paused = false;

  start(): void {
    const loop = () => {
      requestAnimationFrame(loop);
      if (!this.paused) this.frame();
    };
    loop();
  }

  /**
   * Phase 8: a robot file was just written (the editor's *Try in the
   * simulator*): read the robot list again and open it, fresh from the backend.
   */
  async openNewRobot(name: string): Promise<void> {
    const list = await fetchRobotList();
    this.robots.splice(0, this.robots.length, ...list);
    this.ui.fillRobotOptions(list, name);
    this.models.delete(name);
    await this.setRobot(name);
  }
}
