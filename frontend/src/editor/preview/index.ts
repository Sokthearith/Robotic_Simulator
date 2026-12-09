/**
 * The 3D preview of the draft (P6-T7, Phase 6 plan Step 4): the robot
 * as a stick figure with its D-H frames drawn (x red, y green, z blue), the
 * selected joint in amber. Two modes, as in v6: **Manual** (a slider per joint)
 * and **Demo** (every joint sweeps through its range).
 *
 * It reuses `viewer/` (the scene, its lights, grid and floor; the frame triad)
 * and computes nothing itself (ADR-0001): on each draft change or slider move
 * it asks the backend for the frames (`POST /api/editor/preview`, `sync.ts`),
 * puts the reply in `state.preview` (the kinematic diagram, P6-T8, draws the
 * same reply) and draws it. Clicking a joint selects it in `state.selection`.
 */
import * as THREE from 'three';
import { Box, Hand, House, Play } from 'lucide';
import type { EditorDraft, EditorPreview } from '../../api/messages';
import { previewDraft } from '../../api/rest';
import { fmtJoint } from '../../ui/format';
import { Viewer } from '../../viewer/scene';
import type { EditorState } from '../selection';
import { el, icon, uid } from '../table/dom';
import { homePose, jointDisplay, jointRange, jointSi, movingJoints, type JointFile } from '../table/draft';
import { SkeletonView, type DrawnInfo } from './draw';
import { buildMeshes, buildParts } from './parts';
import { buildSkeleton, reach } from './skeleton';
import { PreviewSync, sweepPose } from './sync';

type Mode = 'manual' | 'demo';

/** The preview's test hook, for Playwright (tests/e2e/editor.spec.ts). */
export interface PreviewTestHook extends DrawnInfo {
  mode: Mode;
  /** Joint values sent with the last request (SI); null: the home pose. */
  q: number[] | null;
  /** Replies drawn so far. */
  replies: number;
  /** Whether the last reply had problems (the pose shown is the last good one). */
  stale: boolean;
}

declare global {
  interface Window {
    __editorPreview?: () => PreviewTestHook;
  }
}

export function mount(root: HTMLElement, state: EditorState): void {
  new PreviewPane(root, state);
}

/** The moving joints' identity: when it changes, the sliders are rebuilt and the pose goes home. */
function signature(list: readonly JointFile[]): string {
  return list.map((j) => `${j.name}:${j.type}`).join(',');
}

class PreviewPane {
  private readonly canvas = el('div', { class: 'ed-canvas' });
  private readonly note = el('p', { class: 'ed-canvas-note', hidden: true });
  private readonly summary = el('p', { class: 'ed-summary' });
  private readonly sliders = el('div', { class: 'ed-sliders' });
  private readonly modeButtons = new Map<Mode, HTMLButtonElement>();
  private readonly view = new SkeletonView();
  private readonly viewer: Viewer;
  private readonly sync: PreviewSync;
  private mode: Mode = 'manual';
  private q: number[] | null = null;
  private joints: JointFile[] = [];
  private jointsKey = '';
  private stale = false;
  /** The mesh visuals drawn (paths) and their robot: reloaded only when these change. */
  private meshKey = '';
  private meshRobot: string | null = null;
  private sweepStart = 0;
  /** Zoom to the next good pose (set when another robot is opened). */
  private frameNext = true;

  constructor(
    private readonly root: HTMLElement,
    private readonly state: EditorState,
  ) {
    this.build();
    this.viewer = new Viewer(this.canvas);
    this.viewer.targetMarker.visible = false;
    const dark = () => !document.documentElement.classList.contains('light');
    this.viewer.setTheme(dark());
    // Phase 8: the app's theme button is next door now; follow it.
    new MutationObserver(() => this.viewer.setTheme(dark())).observe(document.documentElement, {
      attributes: true,
      attributeFilter: ['class'],
    });
    this.viewer.setRobot(this.view.root);
    if (!this.viewer.renderer) {
      this.canvas.append(el('p', { class: 'ed-canvas-note' }, 'This browser has no WebGL, so the 3D preview is off. The table and the diagram still work.'));
    }
    this.fit();
    new ResizeObserver(() => this.fit()).observe(this.canvas);
    window.addEventListener('resize', () => this.fit()); // after the viewer's own window-sized resize
    this.wirePicking();

    this.sync = new PreviewSync(
      (draft, q) => previewDraft(draft, q),
      (reply, request) => this.show(reply, request.draft),
      (err) => this.showNote(`The preview couldn't be updated: ${err instanceof Error ? err.message : String(err)}`),
    );
    state.draft.subscribe((draft) => this.onDraft(draft));
    state.selection.subscribe((selected) => this.view.select(selected?.name ?? null));
    window.__editorPreview = () => ({
      ...this.view.info(),
      mode: this.mode,
      q: this.q ? [...this.q] : null,
      replies: this.sync.replies,
      stale: this.stale,
    });
    this.onDraft(state.draft.get());
    this.view.select(state.selection.get()?.name ?? null);
    const frame = (t: number) => {
      this.tick(t);
      requestAnimationFrame(frame);
    };
    requestAnimationFrame(frame);
  }

  private build(): void {
    const segs = el('div', { class: 'ed-seg-group', role: 'group', 'aria-label': 'Preview mode' });
    const modes: [Mode, string, Parameters<typeof icon>[0], string][] = [
      ['manual', 'Manual', Hand, 'Move each joint with its slider'],
      ['demo', 'Demo', Play, 'Every joint sweeps through its range'],
    ];
    for (const [mode, label, glyph, title] of modes) {
      const button = el('button', { type: 'button', class: 'seg ed-seg', 'aria-pressed': String(mode === this.mode), title }, icon(glyph, 14), label);
      button.addEventListener('click', () => this.setMode(mode));
      this.modeButtons.set(mode, button);
      segs.append(button);
    }
    const home = el('button', { type: 'button', class: 'ed-btn ed-btn-small', title: 'Put every joint at its home value' }, icon(House, 14), 'Home');
    home.addEventListener('click', () => {
      this.setMode('manual');
      this.q = null;
      this.updateSliders();
      this.request();
    });
    const parts = el(
      'button',
      { type: 'button', class: 'ed-btn ed-btn-small', 'aria-pressed': 'true', title: "Show the builder's parts around the joints and frames" },
      icon(Box, 14),
      'Parts',
    );
    parts.addEventListener('click', () => {
      const on = parts.getAttribute('aria-pressed') !== 'true';
      parts.setAttribute('aria-pressed', String(on));
      this.view.showParts(on);
    });
    this.root.replaceChildren(
      el('div', { class: 'ed-head' }, el('h2', { class: 'section-title' }, '3D preview'), el('div', { class: 'ed-head-tools' }, segs, parts, home)),
      el('div', { class: 'ed-canvas-wrap' }, this.canvas, this.note),
      this.summary,
      el(
        'p',
        { class: 'ed-hint' },
        'Drag to turn the view, scroll to zoom. Frames: ',
        el('span', { class: 'ed-axis-x' }, 'x red'),
        ', ',
        el('span', { class: 'ed-axis-y' }, 'y green'),
        ', ',
        el('span', { class: 'ed-axis-z' }, 'z blue'),
        '. Click a joint to select it.',
      ),
      this.sliders,
    );
  }

  // -------------------------------------------------------------------------
  // Draft and pose

  private onDraft(draft: EditorDraft | null): void {
    if (!draft) return;
    const list = movingJoints(draft);
    const key = signature(list);
    this.joints = list;
    if (key !== this.jointsKey) {
      this.jointsKey = key;
      this.q = null;
      this.frameNext = true;
      this.buildSliders();
    } else {
      if (this.q) this.q = this.q.map((v, i) => clamp(v, jointRange(list[i]!)));
      this.updateSliders();
    }
    this.request();
  }

  private request(): void {
    const draft = this.state.draft.get();
    if (draft) this.sync.request(draft, this.q ?? undefined);
  }

  private show(reply: EditorPreview, draft: EditorDraft): void {
    this.state.preview.set(reply);
    const skeleton = buildSkeleton(draft, reply);
    this.stale = skeleton === null;
    this.view.draw(skeleton);
    if (skeleton) {
      this.view.drawParts(buildParts(draft, reply));
      const meshes = buildMeshes(draft, reply);
      const robot = typeof draft['name'] === 'string' && draft['name'] ? draft['name'] : null;
      if (meshes.map((m) => m.path).join('|') !== this.meshKey || robot !== this.meshRobot) {
        this.meshKey = meshes.map((m) => m.path).join('|');
        this.meshRobot = robot;
        this.view.drawMeshes(robot, meshes);
      } else this.view.moveMeshes(meshes);
    }
    this.view.select(this.state.selection.get()?.name ?? null);
    if (skeleton === null) {
      this.showNote('The robot has problems (see the table), so the preview shows its last good shape.');
      return;
    }
    this.showNote(null);
    if (this.frameNext) {
      // A new robot: zoom so it fills the view (the viewer's camera is set for a ~1 m arm).
      this.frameNext = false;
      this.viewer.camera.zoom = Math.min(3, Math.max(0.7, 0.85 / Math.max(reach(skeleton), 0.05)));
      this.viewer.camera.updateProjectionMatrix();
    }
    const n = skeleton.joints.length;
    const tool = skeleton.tools[0]?.position;
    this.summary.textContent =
      `${n} moving joint${n === 1 ? '' : 's'}` +
      (tool ? ` · tool at x ${mm(tool[0])}, y ${mm(tool[1])}, z ${mm(tool[2])} mm` : '');
  }

  private showNote(text: string | null): void {
    this.note.hidden = text === null;
    this.note.textContent = text ?? '';
  }

  // -------------------------------------------------------------------------
  // Sliders and modes

  private buildSliders(): void {
    this.sliders.replaceChildren(
      ...this.joints.map((joint, i) => {
        const id = uid('ed-slider');
        const [lower, upper] = jointRange(joint);
        const prismatic = joint.type === 'prismatic';
        const input = el('input', {
          id,
          type: 'range',
          min: jointDisplay(joint, lower),
          max: jointDisplay(joint, upper),
          step: prismatic ? 1 : 0.5,
          'data-joint': joint.name,
        });
        const value = el('span', { class: 'num ed-slider-value', 'aria-hidden': 'true' });
        input.addEventListener('input', () => {
          this.setMode('manual');
          const q = this.currentQ();
          q[i] = jointSi(joint, Number(input.value));
          this.q = q;
          this.updateSliders();
          this.request();
        });
        input.addEventListener('focus', () => this.state.selection.set({ name: joint.name, source: 'preview' }));
        return el(
          'div',
          { class: 'ed-slider' },
          el('label', { for: id, class: 'ed-slider-label' }, el('span', { class: 'ed-tag-small' }, `J${i + 1}`), ` ${joint.name}`),
          value,
          input,
        );
      }),
    );
    this.updateSliders();
  }

  private currentQ(): number[] {
    const draft = this.state.draft.get();
    return this.q ? [...this.q] : draft ? homePose(draft) : [];
  }

  private updateSliders(): void {
    const q = this.currentQ();
    this.sliders.querySelectorAll<HTMLInputElement>('input[type=range]').forEach((input, i) => {
      const joint = this.joints[i];
      if (!joint) return;
      const [lower, upper] = jointRange(joint);
      input.min = String(jointDisplay(joint, lower));
      input.max = String(jointDisplay(joint, upper));
      const shown = jointDisplay(joint, q[i] ?? 0);
      if (document.activeElement !== input || this.mode === 'demo') input.value = String(shown);
      const unit = joint.type === 'prismatic' ? 'mm' : '°';
      const text = fmtJoint(shown, unit);
      input.setAttribute('aria-valuetext', text);
      const label = input.parentElement?.querySelector('.ed-slider-value');
      if (label) label.textContent = text;
    });
  }

  private setMode(mode: Mode): void {
    if (mode === this.mode) return;
    this.mode = mode;
    for (const [m, button] of this.modeButtons) button.setAttribute('aria-pressed', String(m === mode));
    this.sweepStart = performance.now();
  }

  private tick(now: number): void {
    if (this.mode === 'demo' && this.joints.length && this.sync.idle) {
      this.q = sweepPose(this.joints.map(jointRange), (now - this.sweepStart) / 1000);
      this.updateSliders();
      this.request();
    }
    if (this.canvas.clientWidth > 0 && !document.hidden) this.viewer.render();
  }

  // -------------------------------------------------------------------------
  // Canvas

  private fit(): void {
    const renderer = this.viewer.renderer;
    const w = this.canvas.clientWidth;
    const h = this.canvas.clientHeight;
    if (!renderer || w === 0 || h === 0) return;
    renderer.setSize(w, h);
    this.viewer.camera.aspect = w / h;
    this.viewer.camera.updateProjectionMatrix();
  }

  private wirePicking(): void {
    const dom = this.viewer.renderer?.domElement;
    if (!dom) return;
    let down: { x: number; y: number } | null = null;
    dom.addEventListener('pointerdown', (e) => (down = { x: e.clientX, y: e.clientY }));
    dom.addEventListener('pointerup', (e) => {
      if (!down || Math.hypot(e.clientX - down.x, e.clientY - down.y) > 4) return; // a drag turns the view
      const rect = dom.getBoundingClientRect();
      const ndc = new THREE.Vector2(((e.clientX - rect.left) / rect.width) * 2 - 1, -((e.clientY - rect.top) / rect.height) * 2 + 1);
      const ray = new THREE.Raycaster();
      ray.setFromCamera(ndc, this.viewer.camera);
      const name = this.view.pick(ray);
      if (name) this.state.selection.set({ name, source: 'preview' });
    });
  }
}

function clamp(v: number, [lower, upper]: [number, number]): number {
  return Math.min(upper, Math.max(lower, v));
}

function mm(metres: number): string {
  return (metres * 1000).toFixed(0);
}
