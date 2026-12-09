/**
 * The calibration wizard (Phase 7 area G, P7-T26; ADR-0029, SAFETY.md
 * rule 11) and the servo dialog before *Enable motors* (P7-T20, ADR-0026,
 * SAFETY.md rule 12). Picked up by `ui/sim/index.ts` when this file exists.
 *
 * *Calibrate* (`#btn-calibrate`, hardware mode) opens a dialog inside
 * `#calibrate-panel` that walks one mapped joint at a time through:
 *
 * 1. **Safety**: the motors are on the bench and the E-stop is in reach
 *    (`hw.bench.confirm`, both boxes). Nothing below moves before it.
 * 2. **Wiring**: motors off, turn the joint by hand (`hw.calib.wiring`).
 * 3. **Direction**: a short test move, then "which way did it turn?"
 *    (`hw.calib.direction`, then again with `observed`).
 * 4. **Gear ratio**: measured with the joint encoder (`hw.calib.gear`) or
 *    with a protractor (`hw.calib.protractor`: move, then what you read).
 * 5. **Zero** of an absolute joint encoder (`hw.calib.zero`).
 * 6. **Travel limits**: motors off, move to each end by hand (`hw.calib.mark_end`).
 * 7. **Auto-tune**: up to 6 step tests (`hw.calib.autotune`), then keep or
 *    discard; a gain over 10× its start asks first (`CONFIRM_NEEDED`).
 * 8. **Save** what the steps found to the hardware profile (`hw.calib.save`),
 *    and the joints get "✓ calibrated" (`ui/calibrated.ts`).
 *
 * The backend makes every move and checks every limit (≤ 15° at ≤ 25 %);
 * the wizard only asks and shows. STOP (and `Space`) stays in reach in the
 * dialog's header. Words and checks: `model.ts` (unit-tested).
 */
import type {
  CalibProposalJson,
  CalibStep,
  HwCalibProgress,
  HwCalibResult,
  HwProfileSaved,
  JointMapping,
  RobotModelJson,
} from '../../api/messages';
import { WsRequestError } from '../../api/ws';
import { benchFor, BENCH_LIMITS_WORDS, type BenchConfirmation } from '../../app/bench';
import type { ShellState } from '../../app/hardware';
import { movingJoints } from '../../robots/description';
import { marksFor, type CalibratedMarks } from '../calibrated';
import type { SimToolContext, SimToolHandle } from '../sim';
import { fallbackUnits, jointUnits, type JointUnits } from '../tuning/units';
import { callout, h, status, term, type Child } from './dom';
import {
  amount,
  calibErrorWords,
  findingLines,
  hasProposal,
  mergeProposal,
  parseAngle,
  parseBenchMove,
  parseTuneStep,
  profileNameError,
  proposalLines,
  STEPS,
  tuneRun,
  tuneRunWords,
  wiringTicks,
  benchMoveLimit,
  type TuneRun,
  type WizardStepId,
} from './model';
import { ServoDialog } from './servoDialog';
import './calibrate.css';

/** How long each request may take: the step's own time and a margin. */
const TIMEOUT_MS = { short: 30_000, wiring: 15_000, long: 180_000 } as const;

type Busy = 'bench' | 'motors' | CalibStep | 'observed' | 'keep' | 'discard' | 'save';

interface CalState {
  step: number;
  joint: string | null;
  busy: Busy | null;
  error: string | null;
  progress: HwCalibProgress | null;
  /** Auto-tune runs of the current run, as `hw.calib.progress` reported them. */
  runs: TuneRun[];
  /** Auto-tune: a gain over 10× its start is waiting for a yes. */
  confirmTune: string | null;
  saved: HwProfileSaved | null;
  /** The bench boxes, as ticked. */
  onBench: boolean;
  estop: boolean;
}

export class CalibrationWizard {
  readonly dialog: HTMLDialogElement;
  private s: CalState = {
    step: 0,
    joint: null,
    busy: null,
    error: null,
    progress: null,
    runs: [],
    confirmTune: null,
    saved: null,
    onBench: false,
    estop: false,
  };
  private units = new Map<string, JointUnits>();
  private order: string[] = [];
  private readonly results = new Map<string, HwCalibResult>();
  private readonly proposals = new Map<string, CalibProposalJson>();
  /** The latest measured pose (`state.q`, hardware), in `order`. */
  private q: number[] | null = null;
  private readonly inputs: Record<string, HTMLInputElement> = {};
  private readonly bench: BenchConfirmation;
  private readonly marks: CalibratedMarks;
  private readonly live: HTMLElement;
  private readonly position: HTMLElement;
  private readonly body: HTMLElement;

  constructor(
    root: HTMLElement,
    private readonly ctx: SimToolContext,
  ) {
    this.bench = benchFor(ctx.ws);
    this.marks = marksFor(ctx.ws);
    this.live = h('p', { id: 'cal-live', class: 'g-sr', role: 'status', 'aria-live': 'polite' });
    this.position = h('p', { id: 'cal-position', class: 'g-mono g-position', 'aria-live': 'off' });
    this.body = h('div', { class: 'cal-frame' });
    this.dialog = h(
      'dialog',
      { id: 'cal-dialog', class: 'cal-dialog', 'aria-labelledby': 'cal-title' },
      this.body,
      this.live,
    );
    this.dialog.addEventListener('cancel', (ev) => {
      ev.preventDefault();
      this.close();
    });
    root.replaceChildren(this.dialog);
    root.hidden = false;

    for (const [id, value] of Object.entries({
      'cal-wiring-seconds': '8',
      'cal-protractor-move': '10',
      'cal-protractor-read': '',
      'cal-zero-value': '0',
      'cal-tune-step': '5',
      'cal-tune-overshoot': '10',
      'cal-profile': '',
    })) {
      this.inputs[id] = h('input', {
        id,
        class: 'g-input g-num',
        type: 'text',
        inputmode: id === 'cal-profile' ? null : 'decimal',
        autocomplete: 'off',
        value,
        oninput: (ev: Event) => (ev.currentTarget as HTMLElement).removeAttribute('aria-invalid'),
      });
    }
    this.inputs['cal-profile']!.classList.remove('g-num');
    this.inputs['cal-profile']!.placeholder = 'the profile in use';
    this.inputs['cal-profile']!.setAttribute('aria-describedby', 'cal-profile-help');

    ctx.ws.on('hw.calib.progress', (m) => this.onProgress(m));
    ctx.ws.on('state', (m) => {
      if (m.source !== 'hardware') return;
      this.q = m.q;
      if (this.dialog.open) this.renderPosition();
    });
    this.bench.subscribe((b) => {
      if (!b.confirmed && this.s.step > 0) {
        this.patch({ step: 0, onBench: false, estop: false, error: null });
        this.say(`The bench confirmation was cleared${b.reason ? `: ${b.reason}` : ''}. Confirm it again to go on.`);
      } else this.render();
    });
    this.marks.subscribe(() => this.render());
    ctx.hardware.subscribe((s) => this.onShell(s));
  }

  setRobot(model: RobotModelJson): void {
    const joints = movingJoints(model);
    this.units = new Map(joints.map((j) => [j.name, jointUnits(j)]));
    this.order = joints.map((j) => j.name);
    this.results.clear();
    this.proposals.clear();
    this.q = null;
    this.patch({ joint: null, saved: null, runs: [], progress: null, confirmTune: null });
  }

  unitsOf(joint: string): JointUnits {
    return this.units.get(joint) ?? fallbackUnits(joint);
  }

  open(): void {
    const joints = this.mapped();
    if (!this.s.joint || !joints.some((m) => m.joint === this.s.joint)) this.s.joint = joints[0]?.joint ?? null;
    this.s.step = this.bench.confirmed ? Math.max(this.s.step, 1) : 0;
    this.s.error = null;
    this.render();
    if (!this.dialog.open) this.dialog.showModal();
    (this.dialog.querySelector<HTMLElement>('#cal-step-heading') ?? this.dialog).focus();
  }

  close(): void {
    // Closing in the middle of a move stops it: nothing keeps moving behind a closed window.
    if (this.s.busy && this.s.busy !== 'save' && this.s.busy !== 'bench') this.ctx.shellView.stop();
    if (this.dialog.open) this.dialog.close();
  }

  // ---- state ----------------------------------------------------------------

  /** The mapped joints, in the robot's order. */
  private mapped(): JointMapping[] {
    const mapping = this.ctx.hardware.state.mapping;
    const rank = (j: string) => {
      const i = this.order.indexOf(j);
      return i < 0 ? 1e9 : i;
    };
    return [...mapping].sort((a, b) => rank(a.joint) - rank(b.joint));
  }

  private channelCaps(joint: string) {
    const m = this.ctx.hardware.state.mapping.find((x) => x.joint === joint);
    if (!m) return null;
    const dev = this.ctx.hardware.state.devices.find((d) => d.device.device === m.device);
    return dev?.device.capabilities?.channels.find((c) => c.ch === m.channel) ?? null;
  }

  private onShell(s: Readonly<ShellState>): void {
    if (!this.dialog.open) return;
    // The robot can't be calibrated without its device: say so in place.
    if (s.devices.length === 0 && this.s.busy === null) this.s.error = 'The device went away. Reconnect it with the connect wizard, then calibrate again.';
    this.renderMotorsLine();
  }

  private onProgress(m: HwCalibProgress): void {
    if (m.joint !== this.s.joint) return;
    const run = m.step === 'autotune' ? tuneRun(m.data) : null;
    this.patch({ progress: m, ...(run ? { runs: [...this.s.runs, run] } : {}) });
    this.say(m.message);
  }

  private patch(change: Partial<CalState>): void {
    this.s = { ...this.s, ...change };
    this.render();
  }

  /** For screen readers: each new text is read once. */
  private say(text: string): void {
    this.live.textContent = text;
  }

  private key(joint: string, step: CalibStep): string {
    return `${joint}|${step}`;
  }

  private result(step: CalibStep): HwCalibResult | null {
    return this.s.joint ? (this.results.get(this.key(this.s.joint, step)) ?? null) : null;
  }

  private stepDone(id: WizardStepId, joint: string | null = this.s.joint): boolean {
    if (!joint) return false;
    const st = STEPS.find((x) => x.id === id)!;
    return st.calib.some((c) => this.results.has(this.key(joint, c)));
  }

  // ---- actions ----------------------------------------------------------------

  private async confirmBench(): Promise<void> {
    if (!this.s.onBench || !this.s.estop) {
      this.patch({ error: 'Tick both boxes first: the motors are on the bench, and the E-stop is in reach.' });
      return;
    }
    this.patch({ busy: 'bench', error: null });
    try {
      const ok = await this.bench.confirm();
      this.patch(ok ? { step: 1 } : { error: 'The backend did not accept the confirmation.' });
      if (ok) this.say('Bench confirmed. Step 2, wiring.');
    } catch (err) {
      this.patch({ error: this.words(err) });
    } finally {
      this.patch({ busy: null });
    }
  }

  private async motors(on: boolean): Promise<void> {
    this.patch({ busy: 'motors', error: null });
    try {
      const done = on
        ? await this.ctx.hardware.enable((servos) => this.ctx.shellView.confirmServos(servos))
        : await this.ctx.hardware.disable();
      if (!done) {
        const why = this.ctx.hardware.state.refusal;
        this.patch({ error: why ?? (on ? 'The motors stay off.' : 'The motors are still on.') });
      }
    } finally {
      this.patch({ busy: null });
    }
  }

  /** Send one `hw.calib.<step>` for the selected joint, and keep what it found. */
  private async calib(busy: Busy, send: (joint: string) => Promise<HwCalibResult>): Promise<HwCalibResult | null> {
    const joint = this.s.joint;
    if (!joint || this.s.busy) return null;
    if (!this.bench.confirmed) {
      this.patch({ step: 0, error: calibErrorWords({ code: 'BENCH_NOT_CONFIRMED', message: '' }) });
      return null;
    }
    this.patch({ busy, error: null, progress: null, saved: null });
    try {
      const r = await send(joint);
      this.results.set(this.key(joint, r.step), r);
      if (r.proposed && hasProposal(r.proposed) && r.step !== 'autotune') {
        this.proposals.set(joint, mergeProposal(this.proposals.get(joint), r.proposed));
      } else if (r.proposed?.regenerate_sketch) {
        this.proposals.set(joint, mergeProposal(this.proposals.get(joint), r.proposed));
      }
      this.say(r.message);
      // Auto-tune stopped before a gain over 10× its start (ADR-0029): ask, then run with `confirm`.
      if (r.step === 'autotune' && busy === 'autotune' && r.findings?.['stopped'] === 'confirm') {
        this.patch({ confirmTune: `${r.message.charAt(0).toUpperCase()}${r.message.slice(1).replace(/\.?$/, '.')} Run it again and allow a gain more than 10× its start?` });
      }
      return r;
    } catch (err) {
      if (err instanceof WsRequestError && err.code === 'BENCH_NOT_CONFIRMED') this.s.step = 0;
      if (err instanceof WsRequestError && err.code === 'CONFIRM_NEEDED' && busy === 'autotune') {
        // A gain over 10× its start (ADR-0029): ask, and run again with `confirm` on yes.
        this.patch({ confirmTune: tuneConfirmWords(err) });
        return null;
      }
      this.patch({ error: this.words(err) });
      return null;
    } finally {
      this.patch({ busy: null });
    }
  }

  private words(err: unknown): string {
    if (err instanceof WsRequestError) {
      return calibErrorWords({
        code: err.code,
        message: err.message,
        ...(err.hint ? { hint: err.hint } : {}),
        ...(err.detailData !== undefined ? { details: err.detailData } : {}),
      });
    }
    return err instanceof Error ? err.message : String(err);
  }

  private invalid(id: string, error: string): void {
    this.inputs[id]?.setAttribute('aria-invalid', 'true');
    this.patch({ error });
    this.inputs[id]?.focus();
  }

  private wiring(): void {
    const sec = Number(this.inputs['cal-wiring-seconds']!.value.trim() || '8');
    if (!Number.isFinite(sec) || sec <= 0 || sec > 60) {
      this.invalid('cal-wiring-seconds', 'Type how many seconds you need, from 1 to 60.');
      return;
    }
    void this.calib('wiring', (joint) =>
      this.ctx.ws.request({ type: 'hw.calib.wiring', joint, seconds: sec }, { timeoutMs: sec * 1000 + TIMEOUT_MS.wiring }),
    );
  }

  private direction(observed?: 'as_model' | 'reversed'): void {
    void this.calib(observed ? 'observed' : 'direction', (joint) =>
      this.ctx.ws.request(
        { type: 'hw.calib.direction', joint, ...(observed ? { observed } : {}) },
        { timeoutMs: TIMEOUT_MS.short },
      ),
    );
  }

  private gear(): void {
    void this.calib('gear', (joint) => this.ctx.ws.request({ type: 'hw.calib.gear', joint }, { timeoutMs: TIMEOUT_MS.long }));
  }

  private protractorMove(): void {
    const joint = this.s.joint;
    if (!joint) return;
    const r = parseBenchMove(this.inputs['cal-protractor-move']!.value, this.unitsOf(joint));
    if (!r.ok) return this.invalid('cal-protractor-move', r.error);
    void this.calib('protractor', (j) =>
      this.ctx.ws.request({ type: 'hw.calib.protractor', joint: j, move: r.si }, { timeoutMs: TIMEOUT_MS.short }),
    );
  }

  private protractorRead(): void {
    const joint = this.s.joint;
    if (!joint) return;
    const u = this.unitsOf(joint);
    const r = parseAngle(this.inputs['cal-protractor-read']!.value, u, 'the angle you read');
    if (!r.ok) return this.invalid('cal-protractor-read', r.error);
    if (r.si === 0) return this.invalid('cal-protractor-read', 'Type the angle the joint really turned, like 9.5.');
    void this.calib('protractor', (j) =>
      this.ctx.ws.request({ type: 'hw.calib.protractor', joint: j, measured: r.si }, { timeoutMs: TIMEOUT_MS.short }),
    );
  }

  private zero(): void {
    const joint = this.s.joint;
    if (!joint) return;
    const r = parseAngle(this.inputs['cal-zero-value']!.value || '0', this.unitsOf(joint), 'the position it should read');
    if (!r.ok) return this.invalid('cal-zero-value', r.error);
    void this.calib('zero', (j) =>
      this.ctx.ws.request({ type: 'hw.calib.zero', joint: j, value: r.si }, { timeoutMs: TIMEOUT_MS.short }),
    );
  }

  private markEnd(end: 'lower' | 'upper'): void {
    void this.calib('mark_end', (joint) =>
      this.ctx.ws.request({ type: 'hw.calib.mark_end', joint, end }, { timeoutMs: TIMEOUT_MS.short }),
    );
  }

  private async autotune(confirm: boolean): Promise<void> {
    const joint = this.s.joint;
    if (!joint || this.s.busy) return;
    const u = this.unitsOf(joint);
    const step = parseTuneStep(this.inputs['cal-tune-step']!.value, u);
    if (!step.ok) return this.invalid('cal-tune-step', step.error);
    const over = Number(this.inputs['cal-tune-overshoot']!.value.trim() || '10');
    if (!Number.isFinite(over) || over <= 0 || over > 50) {
      return this.invalid('cal-tune-overshoot', 'Type the most overshoot to allow, from 1 to 50 %.');
    }
    this.s.runs = [];
    this.s.confirmTune = null;
    if (joint) this.tuneDecided.delete(joint);
    await this.calib('autotune', (j) =>
      this.ctx.ws.request(
        { type: 'hw.calib.autotune', joint: j, action: 'run', step: step.si, overshoot: over, ...(confirm ? { confirm: true } : {}) },
        { timeoutMs: TIMEOUT_MS.long },
      ),
    );
  }

  private async tuneDecision(action: 'keep' | 'discard'): Promise<void> {
    const r = await this.calib(action, (joint) =>
      this.ctx.ws.request({ type: 'hw.calib.autotune', joint, action }, { timeoutMs: TIMEOUT_MS.short }),
    );
    const joint = this.s.joint;
    if (!r || !joint) return;
    if (action === 'keep') {
      const run = this.results.get(this.key(joint, 'autotune'));
      const gains = r.proposed?.gains ?? run?.proposed?.gains;
      if (gains) this.proposals.set(joint, mergeProposal(this.proposals.get(joint), { gains }));
    } else {
      const p = { ...(this.proposals.get(joint) ?? {}) };
      delete p.gains;
      this.proposals.set(joint, p);
    }
    this.tuneDecided.add(joint);
    this.render();
  }

  private readonly tuneDecided = new Set<string>();

  private async save(): Promise<void> {
    if (this.s.busy) return;
    const profile = this.inputs['cal-profile']!.value.trim();
    const bad = profileNameError(profile);
    if (bad) return this.invalid('cal-profile', bad);
    this.patch({ busy: 'save', error: null });
    try {
      const saved = await this.ctx.ws.request(
        // Every joint a step ran on (the backend keeps what each found, sketch-only fixes too).
        { type: 'hw.calib.save', ...(profile ? { profile } : {}) },
        { timeoutMs: TIMEOUT_MS.short },
      );
      this.patch({ saved });
      this.say(`Saved to the profile ${saved.profile}.`);
    } catch (err) {
      this.patch({ error: this.words(err) });
    } finally {
      this.patch({ busy: null });
    }
  }

  private goTo(step: number): void {
    if (step < 0 || step >= STEPS.length) return;
    if (step > 0 && !this.bench.confirmed) {
      this.patch({ step: 0, error: 'Confirm the bench and the E-stop first.' });
      return;
    }
    this.patch({ step, error: null, progress: null, confirmTune: null });
    this.say(`Step ${step + 1} of ${STEPS.length}: ${STEPS[step]!.title}.`);
    (this.dialog.querySelector<HTMLElement>('#cal-step-heading') ?? this.dialog).focus();
  }

  // ---- rendering ----------------------------------------------------------------

  private render(): void {
    if (!this.dialog.open && !this.dialog.isConnected) return;
    const focused = (document.activeElement as HTMLElement | null)?.id ?? '';
    const st = STEPS[this.s.step]!;
    this.body.replaceChildren(this.header(), this.stepper(), this.stepBody(st.id), this.footer());
    this.renderPosition();
    if (focused && this.dialog.contains(document.activeElement) === false) {
      document.getElementById(focused)?.focus();
    }
  }

  private header(): HTMLElement {
    const joints = this.mapped();
    const select = h('select', {
      id: 'cal-joint',
      class: 'g-input',
      disabled: this.s.busy !== null,
      onchange: (ev: Event) => {
        const joint = (ev.currentTarget as HTMLSelectElement).value || null;
        this.patch({ joint, error: null, progress: null, runs: [], confirmTune: null, saved: null });
      },
    });
    for (const m of joints) {
      const u = this.unitsOf(m.joint);
      const opt = h('option', { value: m.joint }, `${u.label}${this.marks.has(m.joint) ? ' ✓ calibrated' : ''}`);
      if (m.joint === this.s.joint) opt.selected = true;
      select.append(opt);
    }
    return h(
      'header',
      { class: 'cal-header' },
      h('h2', { id: 'cal-title' }, 'Calibrate'),
      h(
        'div',
        { class: 'cal-joint' },
        h('label', { for: 'cal-joint' }, 'Joint'),
        joints.length ? select : h('span', { class: 'g-muted' }, 'none mapped'),
      ),
      h('span', { class: 'cal-spacer' }),
      h(
        'button',
        {
          id: 'cal-stop',
          type: 'button',
          class: 'g-stop',
          'aria-keyshortcuts': 'Space',
          title: 'Stop every motor now (Space)',
          onclick: () => this.ctx.shellView.stop(),
        },
        'STOP',
      ),
      h('button', { id: 'cal-close', type: 'button', class: 'g-icon-btn', 'aria-label': 'Close', title: 'Close', onclick: () => this.close() }, '✕'),
    );
  }

  private stepper(): HTMLElement {
    return h(
      'nav',
      { class: 'cal-stepper', 'aria-label': 'Calibration steps' },
      h(
        'ol',
        {},
        ...STEPS.map((st, i) => {
          const state = i === this.s.step ? 'current' : this.stepDone(st.id) || (i === 0 && this.bench.confirmed) ? 'done' : 'todo';
          const label = h('span', { class: 'cal-dot', 'aria-hidden': 'true' }, state === 'done' ? '✓' : String(i + 1));
          const reachable = i !== this.s.step && this.s.busy === null && (i === 0 || this.bench.confirmed);
          return h(
            'li',
            { class: `cal-step cal-step-${state}`, 'aria-current': i === this.s.step ? 'step' : null },
            reachable
              ? h('button', { type: 'button', id: `cal-goto-${st.id}`, onclick: () => this.goTo(i) }, label, st.title, state === 'done' ? h('span', { class: 'g-sr' }, ' (done)') : null)
              : h('span', {}, label, st.title, state === 'done' ? h('span', { class: 'g-sr' }, ' (done)') : null),
          );
        }),
      ),
    );
  }

  private stepBody(id: WizardStepId): HTMLElement {
    const st = STEPS.find((x) => x.id === id)!;
    const joint = this.s.joint;
    const u = joint ? this.unitsOf(joint) : fallbackUnits('');
    const content: Child[] = [];
    switch (id) {
      case 'bench':
        content.push(...this.benchStep());
        break;
      case 'wiring':
        content.push(
          h('p', {}, 'Checks that each ', term('encoder', 'A sensor that counts how far a shaft has turned. The motor encoder sits on the motor; a joint encoder (if there is one) sits after the gears, on the joint itself.'), ' sees the joint move, and that they count the same way.'),
          h('ol', { class: 'cal-howto' }, h('li', {}, 'Turn the motors off.'), h('li', {}, 'Press Start, then turn the joint slowly by hand, back and forth, until the time is up.')),
          this.motorsLine('off'),
          h('div', { class: 'g-field' }, h('label', { for: 'cal-wiring-seconds' }, 'Time (s)'), this.inputs['cal-wiring-seconds']!),
          this.actions(this.button('cal-wiring-run', this.s.busy === 'wiring' ? 'Turn the joint now…' : 'Start', () => this.wiring(), true)),
          this.wiringProgress(),
          this.resultBox('wiring', u),
        );
        break;
      case 'direction': {
        const r = this.result('direction');
        content.push(
          h('p', {}, 'A short test move finds a motor or an encoder wired the wrong way round. The joint turns a little (at most ', amount(benchMoveLimit(u) / u.scale, u, 0), ') in the direction the model calls positive.'),
          this.motorsLine('off'),
          this.actions(this.button('cal-direction-run', this.s.busy === 'direction' ? 'Moving…' : 'Test move', () => this.direction(), true)),
          this.resultBox('direction', u),
          r && h(
            'div',
            { class: 'cal-ask', role: 'group', 'aria-labelledby': 'cal-observed-q' },
            h('p', { id: 'cal-observed-q' }, 'Which way did the real joint turn, compared with the arrow of this joint on the 3D robot (its positive direction)?'),
            this.actions(
              this.button('cal-observed-same', 'The way the model shows', () => this.direction('as_model')),
              this.button('cal-observed-reversed', 'The other way', () => this.direction('reversed')),
            ),
          ),
        );
        break;
      }
      case 'gear': {
        const caps = joint ? this.channelCaps(joint) : null;
        const hasJointEncoder = (caps?.encoder2?.length ?? 0) > 0;
        const protractor = this.result('protractor');
        content.push(
          h('p', {}, 'The ', term('gear ratio', 'How many turns the motor makes for one turn of the joint. A 5:1 belt means 5 motor turns per joint turn. If it is wrong, every move is too short or too long.'), ' says how far the joint turns for each motor turn.'),
          this.motorsLine('off'),
          h('h4', { class: 'cal-sub' }, 'With the joint encoder'),
          hasJointEncoder
            ? h('div', {}, h('p', { class: 'g-help' }, `The joint moves back and forth by up to ${amount(benchMoveLimit(u) / u.scale, u, 0)} while both encoders are compared.`), this.actions(this.button('cal-gear-run', this.s.busy === 'gear' ? 'Measuring…' : 'Measure gear ratio', () => this.gear(), true)))
            : h('p', { class: 'g-help', id: 'cal-gear-none' }, "This joint's channel has no joint encoder, so use a protractor below."),
          this.resultBox('gear', u),
          h('h4', { class: 'cal-sub' }, 'With a protractor'),
          h('p', { class: 'g-help' }, `1. Move the joint by a known amount (at most ${amount(benchMoveLimit(u) / u.scale, u, 0)}). 2. Measure how far it really turned and type it in.`),
          h('div', { class: 'g-field' }, h('label', { for: 'cal-protractor-move' }, `Move by (${u.word})`), this.inputs['cal-protractor-move']!),
          this.actions(this.button('cal-protractor-move-run', this.s.busy === 'protractor' && !protractor ? 'Moving…' : 'Move', () => this.protractorMove())),
          protractor && h('div', { class: 'g-field' }, h('label', { for: 'cal-protractor-read' }, `It really turned (${u.word})`), this.inputs['cal-protractor-read']!),
          protractor && this.actions(this.button('cal-protractor-send', 'Use this measurement', () => this.protractorRead())),
          this.resultBox('protractor', u),
        );
        break;
      }
      case 'zero':
        content.push(
          h('p', {}, 'Only for an ', term('absolute encoder', 'An encoder that knows its angle as soon as it powers up (like an AS5047 or AS5600). An incremental encoder only counts from where it started, so it needs Set zero here every time.'), ' on the joint: move the joint by hand to the position below, then press Set zero. With an incremental encoder, skip this step and use Set zero here in the connect wizard each time.'),
          this.motorsLine('off'),
          h('div', { class: 'g-field' }, h('label', { for: 'cal-zero-value' }, `It should read (${u.word})`), this.inputs['cal-zero-value']!),
          this.position,
          this.actions(this.button('cal-zero-run', 'Set zero', () => this.zero(), true)),
          this.resultBox('zero', u),
        );
        break;
      case 'limits':
        content.push(
          h('p', {}, 'Mark how far the joint can really go. The ', term('travel limits', 'The lowest and highest position a joint may be sent to. The device stops the motor if it goes past one. The wizard can only make the robot file’s limits narrower, never wider.'), ' can only get narrower than the robot file’s.'),
          h('ol', { class: 'cal-howto' }, h('li', {}, 'Turn the motors off.'), h('li', {}, 'Move the joint by hand to its lowest safe position, press Mark lower end.'), h('li', {}, 'Then to its highest, press Mark upper end.')),
          this.motorsLine('off'),
          this.position,
          this.actions(
            this.button('cal-mark-lower', 'Mark lower end', () => this.markEnd('lower'), true),
            this.button('cal-mark-upper', 'Mark upper end', () => this.markEnd('upper'), true),
          ),
          this.resultBox('mark_end', u),
          this.proposedLimits(u),
        );
        break;
      case 'autotune':
        content.push(...this.autotuneStep(u));
        break;
      case 'save':
        content.push(...this.saveStep());
        break;
    }
    return h(
      'section',
      { class: 'cal-body', 'aria-labelledby': 'cal-step-heading' },
      h('h3', { id: 'cal-step-heading', tabindex: '-1' }, `${this.s.step + 1}. ${st.title}`, joint && id !== 'bench' && id !== 'save' ? h('span', { class: 'g-muted' }, ` · ${u.label}`) : null),
      id === 'bench' || id === 'save' ? null : h('p', { class: 'cal-rules' }, h('span', { 'aria-hidden': 'true' }, '⚠ '), BENCH_LIMITS_WORDS, ' Keep the motors off: each step drives this one joint by itself. STOP (Space) stops it at once.'),
      ...content,
      this.s.error ? status('danger', this.s.error, { id: 'cal-error', role: 'alert' }) : null,
    );
  }

  private benchStep(): Child[] {
    const b = this.bench.state;
    const box = (id: 'onBench' | 'estop', text: Child[]) =>
      h(
        'label',
        { class: 'cal-check', for: `cal-${id}` },
        (() => {
          const input = h('input', {
            id: `cal-${id}`,
            type: 'checkbox',
            disabled: b.confirmed,
            onchange: (ev: Event) => {
              // No redraw: the box keeps its focus and its tick.
              this.s = { ...this.s, [id]: (ev.currentTarget as HTMLInputElement).checked };
            },
          });
          input.checked = b.confirmed || this.s[id];
          return input;
        })(),
        h('span', {}, ...text),
      );
    return [
      h('p', {}, 'Calibration moves the real motors by itself. Do it with the robot safe to move:'),
      box('onBench', ['The motors are ', h('strong', {}, 'on the bench'), ': off the mechanism, or the joint is free to turn and can’t hit anything.']),
      box('estop', ['The ', term('E-stop', 'The emergency stop: a big switch that cuts the motor power. A software STOP needs the computer and the cable to work; the E-stop doesn’t.'), ' is ', h('strong', {}, 'within reach'), ' and I know how to press it.']),
      callout('info', BENCH_LIMITS_WORDS, 'The confirmation lasts until a reconnect, a fault or a new robot.'),
      b.confirmed
        ? status('ok', 'Bench confirmed for this session.', { id: 'cal-bench-ok' })
        : this.actions(this.button('cal-bench-confirm', this.s.busy === 'bench' ? 'Confirming…' : 'Confirm', () => void this.confirmBench(), true)),
      !b.confirmed && b.reason ? status('warn', `Asked again: ${b.reason}.`) : null,
    ];
  }

  private wiringProgress(): HTMLElement | null {
    const p = this.s.progress;
    if (!p || p.step !== 'wiring') return null;
    const ticks = wiringTicks(p.data);
    const line = (name: string, seen: boolean | null) =>
      seen === null ? null : status(seen ? 'ok' : 'info', `${name}: ${seen ? 'sees it moving' : 'nothing yet'}`);
    return h(
      'div',
      { id: 'cal-wiring-progress', class: 'cal-progress' },
      h('progress', { max: '1', value: String(p.fraction), 'aria-label': 'Wiring check progress' }),
      h('p', {}, p.message),
      line('Motor encoder', ticks.motor),
      line('Joint encoder', ticks.joint),
    );
  }

  private autotuneStep(u: JointUnits): Child[] {
    const r = this.result('autotune');
    const joint = this.s.joint;
    const decided = joint ? this.tuneDecided.has(joint) : false;
    const runs = this.s.runs;
    return [
      h('p', {}, 'Finds first ', term('gains', 'The numbers of the position controller (PID): kp pushes harder the further the joint is from its target, ki removes what is left over, kd damps the motion. Too high and the joint shakes or overshoots.'), ' for this joint: up to 6 small ', term('step tests', 'The joint is told to move a small step, and the app measures how it gets there: how fast, how far past the target (overshoot), how long until it settles.'), ', stopping as soon as one overshoots more than you allow. A gain more than 10× its start asks you first.'),
      
      this.motorsLine('off'),
      h('div', { class: 'g-field' }, h('label', { for: 'cal-tune-step' }, `Step size (${u.word}, at most 5)`), this.inputs['cal-tune-step']!),
      h('div', { class: 'g-field' }, h('label', { for: 'cal-tune-overshoot' }, 'Stop above this overshoot (%)'), this.inputs['cal-tune-overshoot']!),
      this.actions(this.button('cal-tune-run', this.s.busy === 'autotune' ? 'Tuning…' : 'Run auto-tune', () => void this.autotune(false), true)),
      this.s.confirmTune &&
        callout(
          'warn',
          h('p', { id: 'cal-tune-confirm-text' }, this.s.confirmTune),
          'A big jump in a gain can make the joint shake or overshoot hard. Keep STOP within reach.',
          this.actions(
            this.button('cal-tune-confirm-cancel', 'Cancel', () => this.patch({ confirmTune: null })),
            this.button('cal-tune-confirm-go', 'Run anyway', () => void this.autotune(true), true),
          ),
        ),
      runs.length
        ? h('ol', { id: 'cal-tune-runs', class: 'cal-runs', 'aria-label': 'Auto-tune runs' }, ...runs.map((run) => h('li', {}, tuneRunWords(run))))
        : null,
      this.resultBox('autotune', u),
      r && r.ok && !decided
        ? h(
            'div',
            { class: 'cal-ask', role: 'group', 'aria-label': 'Keep the new gains?' },
            h('p', {}, 'Keep the gains it found, or go back to the ones from before?'),
            this.actions(
              this.button('cal-tune-keep', 'Keep', () => void this.tuneDecision('keep'), true),
              this.button('cal-tune-discard', 'Discard', () => void this.tuneDecision('discard')),
            ),
          )
        : null,
      decided && joint
        ? status(this.proposals.get(joint)?.gains ? 'ok' : 'info', this.proposals.get(joint)?.gains ? 'Kept: the new gains will be saved.' : 'Discarded: the gains from before are back.', { id: 'cal-tune-decided' })
        : null,
    ];
  }

  private saveStep(): Child[] {
    const rows = this.mapped()
      .map((m) => ({ joint: m.joint, p: this.proposals.get(m.joint) }))
      .filter((x) => hasProposal(x.p) || x.p?.regenerate_sketch);
    const sketch = rows.some((x) => x.p?.regenerate_sketch);
    const saved = this.s.saved;
    return [
      h('p', {}, 'Everything the steps found is written to the ', term('hardware profile', 'The file that says which board channel drives which joint, and how (gear ratio, direction, gains...). It is read again at every Enable motors, so nothing is stored on the board itself.'), '. Joints get the ✓ calibrated mark.'),
      rows.length
        ? h(
            'ul',
            { id: 'cal-summary', class: 'cal-summary' },
            ...rows.map((x) => {
              const u = this.unitsOf(x.joint);
              return h('li', { 'data-joint': x.joint }, h('strong', {}, u.label), h('ul', {}, ...proposalLines(x.p, u).map((l) => h('li', {}, l))));
            }),
          )
        : status('info', 'Nothing to save yet: run a step first (or the steps found nothing to change).', { id: 'cal-summary-empty' }),
      sketch ? callout('warn', 'Some fixes are built into the board’s sketch (a reversed motor or encoder): after saving, regenerate the sketch in the editor and flash it again.') : null,
      h('div', { class: 'g-field' }, h('label', { for: 'cal-profile' }, 'Profile name'), this.inputs['cal-profile']!),
      h('p', { class: 'g-help', id: 'cal-profile-help' }, 'Small letters, digits, - and _. Leave it empty to write the profile in use (when there is one).'),
      this.actions(this.button('cal-save', this.s.busy === 'save' ? 'Saving…' : 'Save to profile', () => void this.save(), true)),
      saved
        ? h(
            'div',
            { id: 'cal-saved', class: 'cal-saved' },
            status('ok', `Saved to the profile “${saved.profile}”.`),
            h('ul', {}, ...saved.saved.map((l) => h('li', {}, l))),
            ...saved.joints.filter((j) => this.marks.has(j)).map((j) => status('ok', `${this.unitsOf(j).label}: calibrated`, { 'data-joint': j, class: 'g-status g-status-ok cal-mark' })),
          )
        : null,
    ];
  }

  private proposedLimits(u: JointUnits): HTMLElement | null {
    const p = this.s.joint ? this.proposals.get(this.s.joint) : undefined;
    if (!p || (p.lower === undefined && p.upper === undefined)) return null;
    return h(
      'p',
      { id: 'cal-limits-proposed', class: 'g-help' },
      `New limits: ${p.lower !== undefined ? amount(p.lower, u, 1) : 'unchanged'} to ${p.upper !== undefined ? amount(p.upper, u, 1) : 'unchanged'}.`,
    );
  }

  private resultBox(step: CalibStep, u: JointUnits): HTMLElement | null {
    const r = this.result(step);
    if (!r) return null;
    const findings = findingLines(step, r.findings);
    const proposed = proposalLines(r.proposed, u);
    return h(
      'div',
      { id: `cal-result-${step}`, class: 'cal-result', 'data-ok': String(r.ok) },
      status(r.ok ? 'ok' : 'warn', r.message.charAt(0).toUpperCase() + r.message.slice(1)),
      findings.length ? h('ul', { class: 'cal-findings', 'aria-label': 'What it measured' }, ...findings.map((l) => h('li', {}, l))) : null,
      proposed.length
        ? h('div', {}, h('p', { class: 'g-help' }, step === 'autotune' ? 'Found:' : 'Will be saved:'), h('ul', { class: 'cal-findings' }, ...proposed.map((l) => h('li', {}, l))))
        : null,

    );
  }

  /** The motors' state, with the button the step needs. */
  private motorsLine(need: 'on' | 'off' | 'any'): HTMLElement {
    const line = h('div', { class: 'cal-motors', 'data-need': need });
    this.fillMotors(line, need);
    return line;
  }

  private fillMotors(line: HTMLElement, need: 'on' | 'off' | 'any'): void {
    const on = this.ctx.hardware.state.motion.enabled;
    const wrong = (need === 'on' && !on) || (need === 'off' && on);
    line.replaceChildren(
      ...[
      status(wrong ? 'warn' : on ? 'ok' : 'info', on ? 'Motors on' : 'Motors off', { id: 'cal-motors-state' }),
      need !== 'any' && wrong
        ? this.button(
            on ? 'cal-motors-off' : 'cal-motors-on',
            this.s.busy === 'motors' ? 'Wait…' : on ? 'Turn motors off' : 'Turn motors on',
            () => void this.motors(!on),
          )
        : null,
      ].filter((n): n is HTMLElement => n !== null),
    );
  }

  private renderMotorsLine(): void {
    const line = this.dialog.querySelector<HTMLElement>('.cal-motors');
    if (!line) return;
    const focused = document.activeElement?.id;
    this.fillMotors(line, (line.dataset['need'] as 'on' | 'off' | 'any') ?? 'any');
    if (focused && !this.dialog.contains(document.activeElement)) document.getElementById(focused)?.focus();
  }

  private renderPosition(): void {
    const joint = this.s.joint;
    const i = joint ? this.order.indexOf(joint) : -1;
    const v = i >= 0 ? this.q?.[i] : undefined;
    const text = joint && v !== undefined ? `Now at ${amount(v, this.unitsOf(joint), 1)}` : 'Position: waiting for the device…';
    if (this.position.textContent !== text) this.position.textContent = text;
  }

  private footer(): HTMLElement {
    const st = STEPS[this.s.step]!;
    const last = this.s.step === STEPS.length - 1;
    const done = st.id === 'bench' ? this.bench.confirmed : this.stepDone(st.id);
    const next = last
      ? this.button('cal-done', 'Close', () => this.close(), true)
      : this.button(
          'cal-next',
          st.id === 'bench' ? 'Next' : done ? 'Next' : 'Skip this step',
          () => this.goTo(this.s.step + 1),
          done,
        );
    if (st.id === 'bench' && !this.bench.confirmed) next.setAttribute('aria-disabled', 'true');
    return h(
      'footer',
      { class: 'cal-footer' },
      this.s.step > 0 ? this.button('cal-back', 'Back', () => this.goTo(this.s.step - 1)) : h('span', {}),
      h('span', { class: 'g-muted', 'aria-hidden': 'true' }, `Step ${this.s.step + 1} of ${STEPS.length}`),
      next,
    );
  }

  private actions(...buttons: Child[]): HTMLElement {
    return h('div', { class: 'g-actions' }, ...buttons);
  }

  private button(id: string, text: string, onclick: () => void, primary = false): HTMLButtonElement {
    const busy = this.s.busy !== null;
    return h(
      'button',
      {
        id,
        type: 'button',
        class: primary ? 'g-btn g-btn-primary' : 'g-btn',
        'aria-disabled': busy && id !== 'cal-close' ? 'true' : null,
        onclick: () => {
          if (this.s.busy !== null) return;
          if (id === 'cal-next' && STEPS[this.s.step]!.id === 'bench' && !this.bench.confirmed) {
            this.patch({ error: 'Confirm the bench and the E-stop first.' });
            return;
          }
          onclick();
        },
      },
      text,
    );
  }
}

/** `hw.calib.autotune` refused with `CONFIRM_NEEDED`: the gains it held back, in words. */
export function tuneConfirmWords(err: WsRequestError): string {
  const data = err.detailData as { gains?: Record<string, { current: number | null; requested: number }> } | undefined;
  const gains = data && typeof data === 'object' && !Array.isArray(data) ? data.gains : undefined;
  const lines = gains
    ? Object.entries(gains).map(([k, g]) => `${k} from ${g.current === null ? 'unknown' : String(g.current)} to ${g.requested}`)
    : [];
  return `Auto-tune wants a gain more than 10× its start${lines.length ? ` (${lines.join('; ')})` : ''}. Run it again and allow that?`;
}

export function mount(ctx: SimToolContext): SimToolHandle | undefined {
  const root = document.getElementById('calibrate-panel');
  if (!root) return undefined;
  const wizard = new CalibrationWizard(root, ctx);
  const servo = new ServoDialog(ctx.hardware, ctx.ws);
  servo.setUnits((joint) => wizard.unitsOf(joint));
  ctx.shellView.setHooks({
    openCalibration: () => wizard.open(),
    confirmEnable: (servos) => servo.ask(servos),
  });
  return { setRobot: (model) => wizard.setRobot(model) };
}
