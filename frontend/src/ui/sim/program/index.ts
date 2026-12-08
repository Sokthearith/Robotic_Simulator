/**
 * The *Program* tab (Phase 7, P7-T10): waypoints from the robot's current
 * pose, each a joint or linear move with speed, dwell and profile; reorder,
 * delete; play, stop, loop; save and load `program/0.1` JSON. The backend
 * plans, collision-checks and plays the program in the simulator
 * (`program.run`; on hardware it answers `SIM_ONLY`, ADR-0030). A refused
 * program's first collision is shown on its waypoint.
 *
 * Editing is in `model.ts`, playing in `runner.ts`; this file is the DOM.
 */
import type { JointJson, RobotModelJson } from '../../../api/messages';
import { displayUnit, fromSi, movingJoints } from '../../../robots/description';
import { button, downloadBlob, el, mountPoint } from '../dom';
import type { SimToolContext, SimToolHandle } from '../index';
import '../sim.css';
import {
  DWELL_MAX,
  MOVES,
  PROFILES,
  SPEED_MAX_PCT,
  SPEED_MIN_PCT,
  addWaypoint,
  moveWaypoint,
  parseProgram,
  programFileName,
  removeWaypoint,
  toProgram,
  updateWaypoint,
  type Waypoint,
} from './model';
import { ProgramRunner, type RunState } from './runner';

const SYMBOL: Record<string, string> = { deg: '°', rad: ' rad', mm: ' mm', m: ' m' };
const MOVE_WORDS: Record<string, string> = { joint: 'Joint', linear: 'Linear' };
const PROFILE_WORDS: Record<string, string> = { trapezoid: 'Trapezoid', quintic: 'Quintic' };

/** A pose in display units: `"q 10°, 45°, 120 mm"`. */
export function poseWords(joints: readonly JointJson[], q: readonly number[]): string {
  const shown = fromSi(joints, q);
  return shown
    .map((v, i) => {
      const unit = displayUnit(joints[i]!);
      return `${v.toFixed(unit === 'deg' || unit === 'mm' ? 0 : 3)}${SYMBOL[unit]}`;
    })
    .join(', ');
}

/** What the status line says about a run, for `n` waypoints. */
export function runWords(s: RunState, n: number): string {
  switch (s.kind) {
    case 'idle':
      return n === 0 ? 'No waypoints yet.' : `${n} waypoint${n === 1 ? '' : 's'}. Ready to play.`;
    case 'starting':
      return 'Checking the program for collisions…';
    case 'playing': {
      const pass = s.cycle > 0 ? ` (pass ${s.cycle + 1})` : '';
      return `Playing: waypoint ${Math.min(s.segment + 1, n)} of ${n}, ${s.t.toFixed(1)} s of ${s.duration.toFixed(1)} s${pass}.`;
    }
    case 'refused':
      return s.message;
    case 'done':
      if (s.reason === 'finished') return `Finished in ${s.t.toFixed(1)} s. The Charts tab shows the move.`;
      if (s.reason === 'stopped') return `Stopped at ${s.t.toFixed(1)} s.`;
      return `Stopped by an error${s.message ? `: ${s.message}` : '.'}`;
  }
}

class ProgramPanel {
  private list: Waypoint[] = [];
  private readonly byRobot = new Map<string, Waypoint[]>();
  private model: RobotModelJson | null = null;
  private joints: JointJson[] = [];
  private hardware = false;
  private readonly runner: ProgramRunner;
  private readonly listEl: HTMLOListElement;
  private readonly listBox: HTMLFieldSetElement;
  private readonly status: HTMLParagraphElement;
  private readonly addBtn: HTMLButtonElement;
  private readonly playBtn: HTMLButtonElement;
  private readonly stopBtn: HTMLButtonElement;
  private readonly loopBox: HTMLInputElement;
  private readonly saveBtn: HTMLButtonElement;
  private readonly loadBtn: HTMLButtonElement;
  private readonly fileInput: HTMLInputElement;
  private readonly simOnly: HTMLParagraphElement;
  /** `data-focus` key of the control to focus after the next render. */
  private focusKey: string | null = null;

  constructor(
    root: HTMLElement,
    private readonly ctx: SimToolContext,
  ) {
    this.runner = new ProgramRunner(ctx.ws, () => this.renderState());
    this.addBtn = button('Add current pose', { id: 'prog-add', class: 'sim-btn sim-btn-primary' });
    this.playBtn = button('Play', { id: 'prog-play', 'aria-describedby': 'prog-sim-only' });
    this.stopBtn = button('Stop', { id: 'prog-stop' });
    this.loopBox = el('input', { type: 'checkbox', id: 'prog-loop' });
    this.saveBtn = button('Save JSON', { id: 'prog-save' });
    this.loadBtn = button('Load JSON…', { id: 'prog-load' });
    this.fileInput = el('input', { type: 'file', id: 'prog-file', accept: '.json,application/json', hidden: true, 'aria-label': 'Program file' });
    this.listEl = el('ol', { id: 'prog-list', class: 'sim-list' });
    this.listBox = el('fieldset', { class: 'sim-fieldset' }, el('legend', { class: 'sim-h' }, 'Waypoints'), this.listEl);
    this.status = el('p', { id: 'prog-status', class: 'sim-status', role: 'status', 'aria-live': 'polite' });
    this.simOnly = el('p', { id: 'prog-sim-only', class: 'sim-muted', hidden: true }, 'Programs play in the simulator only: switch to Simulate to play one.');
    root.append(
      el('p', { class: 'sim-help' }, 'Move the robot, then add its pose as a waypoint. The program is checked for collisions before it plays.'),
      el('div', { class: 'sim-row' }, this.addBtn),
      this.listBox,
      el(
        'div',
        { class: 'sim-row' },
        this.playBtn,
        this.stopBtn,
        el('label', { class: 'sim-check', for: 'prog-loop' }, this.loopBox, 'Loop'),
      ),
      this.simOnly,
      this.status,
      el('div', { class: 'sim-row' }, this.saveBtn, this.loadBtn, this.fileInput),
    );
    this.wire();
    this.hardware = ctx.hardware.state.mode === 'hardware';
    ctx.hardware.subscribe((s) => {
      const hw = s.mode === 'hardware';
      if (hw === this.hardware) return;
      this.hardware = hw;
      this.renderState();
    });
    this.render();
  }

  setRobot(model: RobotModelJson): void {
    if (this.model) this.byRobot.set(this.model.name, this.list);
    this.model = model;
    this.joints = movingJoints(model);
    this.list = this.byRobot.get(model.name) ?? [];
    this.runner.clear();
    this.render();
  }

  private wire(): void {
    this.addBtn.addEventListener('click', () => {
      const q = this.ctx.app.q;
      if (!this.model || q.length !== this.joints.length) return;
      this.edit(addWaypoint(this.list, q));
      this.focusKey = 'add';
    });
    this.playBtn.addEventListener('click', () => void this.play());
    this.stopBtn.addEventListener('click', () => void this.runner.stop());
    this.saveBtn.addEventListener('click', () => this.save());
    this.loadBtn.addEventListener('click', () => this.fileInput.click());
    this.fileInput.addEventListener('change', () => void this.load());
  }

  private async play(): Promise<void> {
    if (!this.model || this.list.length === 0 || this.hardware) return;
    this.ctx.app.setAutoPath('off'); // a demo path would fight the program
    await this.runner.play(toProgram(this.list, this.model.name, this.model.joint_order), this.loopBox.checked);
    // Focus stays on Play/Stop for keyboard users; Play is disabled while running.
    if (this.runner.playing) this.stopBtn.focus();
  }

  private save(): void {
    if (!this.model) return;
    const json = toProgram(this.list, this.model.name, this.model.joint_order, `${this.model.title} program`);
    downloadBlob(new Blob([`${JSON.stringify(json, null, 2)}\n`], { type: 'application/json' }), programFileName(this.model.name));
    this.say(`Saved ${this.list.length} waypoint${this.list.length === 1 ? '' : 's'} as ${programFileName(this.model.name)}.`);
  }

  private async load(): Promise<void> {
    const file = this.fileInput.files?.[0];
    this.fileInput.value = '';
    if (!file || !this.model) return;
    const result = parseProgram(await file.text(), this.model.name, this.model.joint_order);
    if (!result.ok) {
      this.say(result.error, true);
      return;
    }
    this.edit(result.waypoints);
    this.say(`Loaded ${result.waypoints.length} waypoint${result.waypoints.length === 1 ? '' : 's'} from ${file.name}.`);
  }

  /**
   * Change one field without rebuilding the list: a rebuild on `change` would
   * swallow the click that moved the focus away (e.g. on *Delete*).
   */
  private patch(i: number, patch: Partial<Waypoint>): void {
    this.list = updateWaypoint(this.list, i, patch);
    this.runner.clear();
    this.renderState();
  }

  private edit(next: Waypoint[]): void {
    this.list = next;
    this.runner.clear();
    this.render();
  }

  private say(text: string, bad = false): void {
    this.status.textContent = text;
    if (bad) this.status.dataset.tone = 'bad';
    else delete this.status.dataset.tone;
  }

  /** Rebuild the waypoint list, keeping the focus on the same control. */
  private render(): void {
    const active = document.activeElement as HTMLElement | null;
    const key = this.focusKey ?? (this.listEl.contains(active) ? (active?.dataset.focus ?? null) : null);
    this.focusKey = null;
    this.listEl.replaceChildren(...this.list.map((w, i) => this.row(w, i)));
    if (key === 'add') this.addBtn.focus();
    else if (key) this.listEl.querySelector<HTMLElement>(`[data-focus="${key}"]`)?.focus();
    this.renderState();
  }

  private row(w: Waypoint, i: number): HTMLLIElement {
    const n = this.list.length;
    const id = `prog-wp-${i}`;
    const field = (label: string, control: HTMLElement): HTMLLabelElement =>
      el('label', { class: 'sim-field' }, label, control);
    const select = (name: 'move' | 'profile', options: readonly string[], words: Record<string, string>) => {
      const s = el('select', { 'data-focus': `${i}:${name}`, id: `${id}-${name}` });
      for (const o of options) s.append(new Option(words[o] ?? o, o, false, w[name] === o));
      s.addEventListener('change', () => this.patch(i, { [name]: s.value }));
      return s;
    };
    const speed = el('input', {
      type: 'number',
      min: SPEED_MIN_PCT,
      max: SPEED_MAX_PCT,
      step: 5,
      value: Math.round(w.speed * 100),
      'data-focus': `${i}:speed`,
      id: `${id}-speed`,
    });
    speed.addEventListener('change', () => {
      this.patch(i, { speed: Number(speed.value) / 100 });
      speed.value = String(Math.round(this.list[i]!.speed * 100));
    });
    const dwell = el('input', { type: 'number', min: 0, max: DWELL_MAX, step: 0.5, value: w.dwell, 'data-focus': `${i}:dwell`, id: `${id}-dwell` });
    dwell.addEventListener('change', () => {
      this.patch(i, { dwell: Number(dwell.value) });
      dwell.value = String(this.list[i]!.dwell);
    });
    const name = el('input', { type: 'text', value: w.name, maxlength: 24, 'data-focus': `${i}:name`, id: `${id}-name` });
    name.addEventListener('change', () => this.edit(updateWaypoint(this.list, i, { name: name.value.trim() || w.name })));

    const up = button('Up', { 'aria-label': `Move ${w.name} up`, disabled: i === 0, 'data-focus': `${i}:up` });
    up.addEventListener('click', () => {
      this.focusKey = i - 1 === 0 ? `${i - 1}:down` : `${i - 1}:up`;
      this.edit(moveWaypoint(this.list, i, -1));
    });
    const down = button('Down', { 'aria-label': `Move ${w.name} down`, disabled: i === n - 1, 'data-focus': `${i}:down` });
    down.addEventListener('click', () => {
      this.focusKey = i + 1 === n - 1 ? `${i + 1}:up` : `${i + 1}:down`;
      this.edit(moveWaypoint(this.list, i, 1));
    });
    const del = button('Delete', { 'aria-label': `Delete ${w.name}`, 'data-focus': `${i}:delete` });
    del.addEventListener('click', () => {
      this.focusKey = n > 1 ? `${Math.min(i, n - 2)}:delete` : 'add';
      this.edit(removeWaypoint(this.list, i));
    });

    return el(
      'li',
      { class: 'sim-wp', id, 'aria-label': `Waypoint ${i + 1}: ${w.name}` },
      el(
        'div',
        { class: 'sim-wp-head' },
        el('span', { class: 'sim-wp-title' }, `${i + 1}. ${w.name}`),
        el('span', { class: 'sim-row', style: 'margin:0' }, up, down, del),
      ),
      el('div', { class: 'sim-wp-q' }, poseWords(this.joints, w.q)),
      el(
        'div',
        { class: 'sim-wp-fields' },
        field('Name', name),
        field('Move', select('move', MOVES, MOVE_WORDS)),
        field('Profile', select('profile', PROFILES, PROFILE_WORDS)),
        field('Speed %', speed),
        field('Dwell s', dwell),
      ),
      el('p', { class: 'sim-wp-problem', hidden: true }),
    );
  }

  /** Buttons, the status line, the playing waypoint and a refusal's waypoint. */
  private renderState(): void {
    const s = this.runner.state;
    const n = this.list.length;
    const busy = this.runner.playing;
    this.addBtn.disabled = busy || !this.model;
    this.playBtn.disabled = busy || n === 0 || this.hardware;
    this.stopBtn.disabled = !busy;
    this.loadBtn.disabled = busy;
    this.saveBtn.disabled = n === 0;
    this.simOnly.hidden = !this.hardware;
    // No editing while the program plays (a disabled fieldset disables everything in it).
    this.listBox.disabled = busy;
    this.listEl.querySelectorAll<HTMLLIElement>('li').forEach((li, i) => {
      const current = s.kind === 'playing' && s.segment === i;
      if (current) li.setAttribute('aria-current', 'step');
      else li.removeAttribute('aria-current');
      const problem = li.querySelector<HTMLParagraphElement>('.sim-wp-problem')!;
      const bad = s.kind === 'refused' && s.segment === i;
      problem.hidden = !bad;
      problem.textContent = bad ? s.message : '';
      if (bad) li.dataset.problem = '1';
      else delete li.dataset.problem;
    });
    this.say(runWords(s, n), s.kind === 'refused' || (s.kind === 'done' && s.reason === 'error'));
  }
}

export function mount(ctx: SimToolContext): SimToolHandle | undefined {
  const root = mountPoint('sim-program');
  if (!root) return undefined;
  const panel = new ProgramPanel(root, ctx);
  return { setRobot: (model) => panel.setRobot(model) };
}
