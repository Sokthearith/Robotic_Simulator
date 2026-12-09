/**
 * The motor lab (Phase 7 area G, P7-T23; ADR-0029): a section of the tuning
 * panel (UI_DESIGN.md §7a), for the joint the panel has selected.
 *
 * - **Bench**: test patterns move the motor by themselves, so they need the
 *   bench confirmation first (`hw.bench.confirm`, both boxes; `app/bench.ts`,
 *   shared with the calibration wizard).
 * - **Test pattern**: back and forth, sine or triangle, ≤ 15° (15 mm), a
 *   period ≤ 60 s (`hw.pattern.start` / `hw.pattern.stop`); the backend
 *   checks the path and records it.
 * - **Encoder compare** on a recording of a joint with a second encoder
 *   (`analysis.encoders`): backlash, drift and the gear check in words, and Δ
 *   (motor − joint) over time.
 * - **Telemetry rate**: let the backend pick the rate that keeps the link
 *   ≤ 50 % busy (`hw.telemetry_auto`), and what it says about the link.
 *
 * Words and checks: `labWords.ts` (unit-tested).
 */
import type uPlot from 'uplot';
import type { AnalysisEncoderCompare, HwPattern, HwTelemetryBudget, PatternKind } from '../../api/messages';
import { WsRequestError, type WsClient } from '../../api/ws';
import { benchFor, BENCH_LIMITS_WORDS, type BenchConfirmation } from '../../app/bench';
import type { HardwareShell } from '../../app/hardware';
import { h, status, term } from '../calibrate/dom';
import '../calibrate/calibrate.css';
import { chartLines, drawChart, swatch, type LineStyle } from './chart';
import { tuningErrorWords } from './errors';
import type { TuneTarget } from './gains';
import { budgetWords, checkPattern, encoderLines, PATTERN_CHOICES, patternWords, type PatternInput } from './labWords';
import { fmtAmount, type JointUnits } from './units';

export interface LabDeps {
  ws: Pick<WsClient, 'on' | 'onStatus' | 'request'>;
  hardware: Pick<HardwareShell, 'state' | 'subscribe'>;
}

const DELTA_STYLE: LineStyle = { label: 'Motor − joint (Δ)', color: '--danger', dash: [], width: 2 };
const MOTOR_STYLE: LineStyle = { label: 'Motor encoder', color: '--primary', dash: [], width: 2 };
const JOINT_STYLE: LineStyle = { label: 'Joint encoder', color: '--warn', dash: [8, 5], width: 2 };

/** A recording the lab may compare: id, what made it, its joints. */
interface LabRecording {
  id: string;
  what: string;
  joints: string[];
  done: boolean;
}

export class MotorLab {
  readonly el: HTMLElement;
  private target: TuneTarget | null = null;
  private units: JointUnits | null = null;
  private readonly bench: BenchConfirmation;
  private pattern: HwPattern | null = null;
  private recordings: LabRecording[] = [];
  private compare: AnalysisEncoderCompare | null = null;
  private readonly budgets = new Map<string, HwTelemetryBudget>();
  private busy: 'bench' | 'pattern' | 'compare' | 'auto' | null = null;
  private chart: uPlot | null = null;
  private onBench = false;
  private estop = false;

  private readonly benchBox: HTMLElement;
  private readonly kind: HTMLSelectElement;
  private readonly kindHelp: HTMLElement;
  private readonly inputs: Record<keyof PatternInput, HTMLInputElement>;
  private readonly startBtn: HTMLButtonElement;
  private readonly stopBtn: HTMLButtonElement;
  private readonly patternReason: HTMLElement;
  private readonly patternState: HTMLElement;
  private readonly patternMsg: HTMLElement;
  private readonly recSelect: HTMLSelectElement;
  private readonly compareBtn: HTMLButtonElement;
  private readonly compareReason: HTMLElement;
  private readonly compareMsg: HTMLElement;
  private readonly compareResult: HTMLElement;
  private readonly compareLines: HTMLElement;
  private readonly compareLegend: HTMLElement;
  private readonly compareChart: HTMLElement;
  private readonly autoBox: HTMLInputElement;
  private readonly autoState: HTMLElement;

  constructor(private readonly deps: LabDeps) {
    this.bench = benchFor(deps.ws);
    this.benchBox = h('div', { id: 'lab-bench', class: 'lab-bench' });
    this.kind = h(
      'select',
      { id: 'lab-kind', class: 'tn-input', onchange: () => this.render() },
      ...PATTERN_CHOICES.map((c) => h('option', { value: c.value }, c.label)),
    );
    this.kindHelp = h('p', { id: 'lab-kind-help', class: 'tn-help' });
    const input = (id: string, value: string) =>
      h('input', {
        id,
        class: 'tn-input tn-num',
        type: 'text',
        inputmode: 'decimal',
        autocomplete: 'off',
        value,
        oninput: (ev: Event) => (ev.currentTarget as HTMLElement).removeAttribute('aria-invalid'),
      });
    this.inputs = {
      amplitude: input('lab-amplitude', '5'),
      period: input('lab-period', '4'),
      cycles: input('lab-cycles', '2'),
    };
    this.startBtn = h('button', { id: 'lab-start', type: 'button', class: 'tn-btn tn-btn-primary', onclick: () => void this.start() }, 'Start pattern');
    this.stopBtn = h('button', { id: 'lab-stop', type: 'button', class: 'tn-btn', onclick: () => void this.stop() }, 'Stop pattern');
    this.patternReason = h('p', { id: 'lab-start-reason', class: 'tn-reason', hidden: true });
    this.patternState = h('div', { id: 'lab-pattern-state' });
    this.patternMsg = h('p', { id: 'lab-pattern-msg', class: 'tn-msg', role: 'status', 'aria-live': 'polite' });

    this.recSelect = h('select', { id: 'lab-recording', class: 'tn-input' });
    this.compareBtn = h('button', { id: 'lab-compare', type: 'button', class: 'tn-btn tn-btn-primary', onclick: () => void this.runCompare() }, 'Compare encoders');
    this.compareReason = h('p', { id: 'lab-compare-reason', class: 'tn-reason', hidden: true });
    this.compareMsg = h('p', { id: 'lab-compare-msg', class: 'tn-msg', role: 'status', 'aria-live': 'polite' });
    this.compareLines = h('ul', { id: 'lab-compare-lines', class: 'lab-lines' });
    this.compareLegend = h('ul', { class: 'tn-legend', 'aria-hidden': 'true' });
    this.compareChart = h('div', {
      id: 'lab-compare-chart',
      class: 'tn-chart',
      role: 'img',
      'aria-label': 'The motor encoder and the joint encoder over time, and their difference. The numbers are above.',
    });
    this.compareResult = h('div', { id: 'lab-compare-result', class: 'tn-result', hidden: true }, this.compareLines, this.compareLegend, this.compareChart);

    this.autoBox = h('input', { id: 'lab-auto', type: 'checkbox', onchange: () => void this.setAuto(this.autoBox.checked) });
    this.autoState = h('div', { id: 'lab-auto-state' });

    const sub = (id: string, title: string, ...children: (Node | string | null)[]) =>
      h('div', { class: 'lab-sub', role: 'group', 'aria-labelledby': `${id}-title` }, h('h4', { id: `${id}-title`, class: 'lab-sub-title' }, title), ...children);

    this.el = h(
      'section',
      { id: 'tn-lab', class: 'tn-section', 'aria-labelledby': 'tn-lab-title' },
      h('h3', { id: 'tn-lab-title', class: 'tn-section-title' }, 'Motor lab'),
      h('p', { class: 'tn-help' }, 'Test patterns, an encoder check and the telemetry rate. The graphs below the robot show it live (Window: 2–60 s).'),
      this.benchBox,
      sub(
        'lab-pattern',
        'Test pattern',
        h('div', { class: 'tn-field' }, h('label', { for: 'lab-kind' }, 'Pattern'), this.kind),
        this.kindHelp,
        h('div', { class: 'tn-field' }, h('label', { for: 'lab-amplitude', id: 'lab-amplitude-label' }, 'Amplitude'), this.inputs.amplitude),
        h('div', { class: 'tn-field' }, h('label', { for: 'lab-period' }, 'Seconds per cycle (≤ 60)'), this.inputs.period),
        h('div', { class: 'tn-field' }, h('label', { for: 'lab-cycles' }, 'Cycles'), this.inputs.cycles),
        h('div', { class: 'tn-actions' }, this.startBtn, this.stopBtn),
        this.patternReason,
        this.patternState,
        this.patternMsg,
      ),
      sub(
        'lab-enc',
        'Encoder compare',
        h(
          'p',
          { class: 'tn-help' },
          'For a joint with a second ',
          term('encoder', 'A sensor that counts how far a shaft turned. With one on the motor and one on the joint, the difference shows backlash, slipping belts and a wrong gear ratio.'),
          ' on the joint: compares it with the motor encoder over a recording (a test pattern makes a good one).',
        ),
        h('div', { class: 'tn-field' }, h('label', { for: 'lab-recording' }, 'Recording'), this.recSelect),
        h('div', { class: 'tn-actions' }, this.compareBtn),
        this.compareReason,
        this.compareMsg,
        this.compareResult,
      ),
      sub(
        'lab-rate',
        'Telemetry rate',
        h(
          'label',
          { class: 'lab-check', for: 'lab-auto' },
          this.autoBox,
          h('span', {}, 'Pick the rate automatically (the fastest that keeps the link at most half busy)'),
        ),
        this.autoState,
      ),
    );

    deps.ws.on('hw.pattern', (m) => this.onPattern(m));
    deps.ws.on('hw.recording', (m) =>
      this.addRecording({ id: m.recording.id, what: 'Recording', joints: m.recording.joints, done: !m.recording.recording }),
    );
    deps.ws.on('hw.step_result', (m) =>
      this.addRecording({ id: m.recording.id, what: `Step test on ${m.joint}`, joints: m.recording.joints, done: true }),
    );
    deps.ws.on('hw.telemetry_budget', (m) => {
      this.budgets.set(m.device, m);
      this.render();
    });
    deps.ws.onStatus((s) => {
      if (s !== 'open') return;
      // A new backend session: its recordings and patterns are gone.
      this.pattern = null;
      this.recordings = [];
      this.compare = null;
      this.budgets.clear();
      this.render();
    });
    this.bench.subscribe(() => this.render());
    deps.hardware.subscribe(() => this.render());
  }

  /** The joint the tuning panel shows (null: none). */
  setTarget(target: TuneTarget | null, units: JointUnits | null): void {
    const changed = target?.joint !== this.target?.joint;
    this.target = target;
    this.units = units;
    if (changed) {
      this.compare = null;
      this.compareMsg.textContent = '';
      this.patternMsg.textContent = '';
    }
    this.render();
  }

  /** The theme changed: draw the chart again with the new colours. */
  redraw(): void {
    this.drawChart();
  }

  dispose(): void {
    this.chart?.destroy();
  }

  // ---- state ----------------------------------------------------------------

  private channel() {
    const t = this.target;
    if (!t) return null;
    const d = this.deps.hardware.state.devices.find((x) => x.device.device === t.device);
    return { device: d?.device ?? null, caps: d?.device.capabilities?.channels.find((c) => c.ch === t.channel) ?? null };
  }

  private hasJointEncoder(): boolean {
    const c = this.channel();
    return (c?.caps?.encoder2?.length ?? 0) > 0 || (c?.device?.telemetry.includes('pos2') ?? false);
  }

  private onPattern(m: HwPattern): void {
    this.pattern = m;
    if (m.recording) this.addRecording({ id: m.recording, what: `Pattern on ${m.joint}`, joints: [m.joint], done: !m.running }, false);
    if (!m.running && m.recording) this.recSelect.value = m.recording;
    this.render();
  }

  private addRecording(r: LabRecording, render = true): void {
    const old = this.recordings.find((x) => x.id === r.id);
    if (old) {
      old.done = r.done;
      if (r.what.startsWith('Pattern')) old.what = r.what;
    } else this.recordings = [r, ...this.recordings].slice(0, 20);
    if (render) this.render();
  }

  // ---- actions ----------------------------------------------------------------

  private async confirmBench(): Promise<void> {
    if (!this.onBench || !this.estop) {
      this.patternMsg.textContent = 'Tick both boxes first: the motors are on the bench, and the E-stop is in reach.';
      this.patternMsg.classList.add('tn-msg-error');
      return;
    }
    this.busy = 'bench';
    this.render();
    try {
      await this.bench.confirm();
      this.patternMsg.classList.remove('tn-msg-error');
      this.patternMsg.textContent = 'Bench confirmed for this session.';
    } catch (err) {
      this.fail(this.patternMsg, err);
    } finally {
      this.busy = null;
      this.render();
    }
  }

  private blockedStart(): string | null {
    const t = this.target;
    const s = this.deps.hardware.state;
    if (!t) return 'Choose a joint first.';
    if (t.control !== 'you') return 'Another tab controls this device: run patterns from there.';
    if (!this.bench.confirmed) return 'Confirm the bench and the E-stop first (above).';
    if (!s.motion.enabled) return 'Turn the motors on first (Enable motors, top right): a pattern moves the joint.';
    if (this.pattern?.running) return 'A pattern is already running: stop it first.';
    return null;
  }

  private async start(): Promise<void> {
    const t = this.target;
    const u = this.units;
    const blocked = this.blockedStart();
    if (blocked || !t || !u || this.busy) {
      if (blocked) this.flash(this.patternReason);
      return;
    }
    const check = checkPattern(
      { amplitude: this.inputs.amplitude.value, period: this.inputs.period.value, cycles: this.inputs.cycles.value },
      u,
    );
    for (const [k, el] of Object.entries(this.inputs)) el.setAttribute('aria-invalid', String(!check.ok && check.field === k));
    if (!check.ok) {
      this.patternMsg.textContent = check.error;
      this.patternMsg.classList.add('tn-msg-error');
      return;
    }
    this.busy = 'pattern';
    this.patternMsg.classList.remove('tn-msg-error');
    this.patternMsg.textContent = 'Starting…';
    this.render();
    try {
      const kind = this.kind.value as PatternKind;
      const m = await this.deps.ws.request({
        type: 'hw.pattern.start',
        joint: t.joint,
        kind,
        amplitude: check.amplitude,
        period: check.period,
        cycles: check.cycles,
      });
      this.onPattern(m);
      this.patternMsg.textContent = `Running: ${fmtAmount(check.amplitude * u.scale, u)} each way, ${check.cycles} × ${check.period} s. STOP (Space) stops it at once.`;
    } catch (err) {
      this.fail(this.patternMsg, err);
    } finally {
      this.busy = null;
      this.render();
    }
  }

  private async stop(): Promise<void> {
    if (!this.pattern?.running) {
      this.flash(this.patternReason);
      return;
    }
    try {
      const m = await this.deps.ws.request({ type: 'hw.pattern.stop' });
      this.onPattern(m);
      this.patternMsg.textContent = 'Stopped.';
    } catch (err) {
      this.fail(this.patternMsg, err);
    }
  }

  private blockedCompare(): string | null {
    if (!this.target) return 'Choose a joint first.';
    if (!this.hasJointEncoder()) return "This joint's channel has no second (joint) encoder, so there is nothing to compare.";
    if (!this.choices().length) return 'Record this joint first: run a test pattern, or Record in Recordings.';
    return null;
  }

  private async runCompare(): Promise<void> {
    const t = this.target;
    const recording = this.recSelect.value;
    if (this.blockedCompare() || !t || !recording || this.busy) {
      this.flash(this.compareReason);
      return;
    }
    this.busy = 'compare';
    this.compareMsg.classList.remove('tn-msg-error');
    this.compareMsg.textContent = 'Comparing…';
    this.render();
    try {
      this.compare = await this.deps.ws.request({ type: 'analysis.encoders', recording, joint: t.joint });
      this.compareMsg.textContent = 'Compared: the result is below.';
    } catch (err) {
      this.fail(this.compareMsg, err);
    } finally {
      this.busy = null;
      this.render();
      this.drawChart();
    }
  }

  private async setAuto(on: boolean): Promise<void> {
    const t = this.target;
    if (!t || this.busy) return;
    this.busy = 'auto';
    this.render();
    let error: string | null = null;
    try {
      const b = await this.deps.ws.request({ type: 'hw.telemetry_auto', device: t.device, on });
      this.budgets.set(b.device, b);
    } catch (err) {
      this.autoBox.checked = !on;
      error = this.words(err);
    } finally {
      this.busy = null;
      this.render();
    }
    if (error) this.autoState.replaceChildren(status('danger', error, { id: 'lab-auto-error' }));
  }

  private words(err: unknown): string {
    if (err instanceof WsRequestError) {
      if (err.code === 'BENCH_NOT_CONFIRMED') return 'Nothing moved: confirm the bench and the E-stop first (above).';
      return tuningErrorWords(
        { code: err.code, message: err.message, ...(err.hint ? { hint: err.hint } : {}), ...(err.detailData !== undefined ? { details: err.detailData } : {}) },
        'step',
      );
    }
    return err instanceof Error ? err.message : String(err);
  }

  private fail(el: HTMLElement, err: unknown): void {
    el.textContent = this.words(err);
    el.classList.add('tn-msg-error');
  }

  private flash(reason: HTMLElement): void {
    reason.classList.add('tn-reason-flash');
    setTimeout(() => reason.classList.remove('tn-reason-flash'), 600);
  }

  // ---- rendering ----------------------------------------------------------------

  private choices(): LabRecording[] {
    const joint = this.target?.joint;
    return this.recordings.filter((r) => r.done && joint !== undefined && r.joints.includes(joint));
  }

  private render(): void {
    const t = this.target;
    const u = this.units;
    this.el.hidden = !t;
    if (!t || !u) return;
    this.renderBench();

    const choice = PATTERN_CHOICES.find((c) => c.value === this.kind.value);
    this.kindHelp.textContent = choice?.help ?? '';
    const ampLabel = this.el.querySelector('#lab-amplitude-label');
    if (ampLabel) ampLabel.textContent = `Amplitude (${u.word}, at most 15)`;
    const blocked = this.blockedStart();
    this.setBlocked(this.startBtn, this.patternReason, this.busy === 'pattern' ? null : blocked, this.busy === 'pattern' ? 'Starting…' : 'Start pattern');
    const running = this.pattern?.running === true;
    this.stopBtn.setAttribute('aria-disabled', String(!running));
    this.patternState.replaceChildren(
      ...(this.pattern ? [status(this.pattern.running ? 'info' : this.pattern.reason === 'fault' ? 'danger' : 'ok', patternWords(this.pattern, this.label(this.pattern.joint)))] : []),
    );

    const choices = this.choices();
    const key = choices.map((c) => c.id).join('|');
    if (this.recSelect.dataset.key !== key) {
      const keep = this.recSelect.value;
      this.recSelect.dataset.key = key;
      this.recSelect.replaceChildren(...choices.map((c) => h('option', { value: c.id }, `${c.what} (${c.id})`)));
      if (choices.some((c) => c.id === keep)) this.recSelect.value = keep;
    }
    this.setBlocked(this.compareBtn, this.compareReason, this.busy === 'compare' ? null : this.blockedCompare(), this.busy === 'compare' ? 'Comparing…' : 'Compare encoders');
    const r = this.compare && this.compare.joint === t.joint ? this.compare : null;
    this.compareResult.hidden = !r;
    if (r) {
      this.compareResult.dataset.recording = r.recording;
      this.compareLines.replaceChildren(
        ...encoderLines(r, u).map((l) =>
          h('li', { id: `lab-enc-${l.key}`, 'data-value': l.key === 'backlash' ? String(r.backlash ?? '') : null }, status(l.warn ? 'warn' : 'ok', l.text)),
        ),
      );
    }

    const budget = this.budgets.get(t.device);
    this.autoBox.checked = budget?.auto ?? this.autoBox.checked;
    this.autoBox.disabled = this.busy === 'auto' || t.control !== 'you';
    this.autoState.replaceChildren(
      ...(budget
        ? [
            status(budget.load > 0.5 || (budget.dropped ?? 0) > 0 ? 'warn' : 'ok', budgetWords(budget), { id: 'lab-budget' }),
            budget.message ? h('p', { class: 'tn-help' }, budget.message) : null,
          ].filter((n): n is HTMLElement => n !== null)
        : [h('p', { class: 'tn-help' }, t.control === 'you' ? 'The rate is set by hand (in the connect wizard) until you tick this.' : 'Another tab controls this device.')]),
    );
  }

  /** What the bench box was last built from: rebuilt only when that changes, so a tick isn't lost. */
  private benchKey = '';

  private renderBench(): void {
    const b = this.bench.state;
    const key = JSON.stringify([b.confirmed, b.reason, this.busy === 'bench']);
    if (key === this.benchKey) return;
    this.benchKey = key;
    if (b.confirmed) {
      this.benchBox.replaceChildren(status('ok', 'Bench confirmed: test patterns may move the motor.', { id: 'lab-bench-ok' }), h('p', { class: 'tn-help' }, BENCH_LIMITS_WORDS));
      return;
    }
    const box = (id: 'onBench' | 'estop', text: (Node | string)[]) => {
      const input = h('input', {
        id: `lab-${id}`,
        type: 'checkbox',
        onchange: (ev: Event) => {
          this[id] = (ev.currentTarget as HTMLInputElement).checked;
        },
      });
      input.checked = this[id];
      return h('label', { class: 'lab-check', for: `lab-${id}` }, input, h('span', {}, ...text));
    };
    const focused = document.activeElement?.id;
    this.benchBox.replaceChildren(
      status('warn', 'Test patterns move the motor by themselves. First confirm:'),
      box('onBench', ['The motors are on the bench (off the mechanism, or free to turn).']),
      box('estop', ['The E-stop is within reach.']),
      h('p', { class: 'tn-help' }, BENCH_LIMITS_WORDS),
      b.reason ? h('p', { class: 'tn-help' }, `Asked again: ${b.reason}.`) : '',
      h(
        'div',
        { class: 'tn-actions' },
        h('button', { id: 'lab-bench-confirm', type: 'button', class: 'tn-btn tn-btn-primary', 'aria-disabled': String(this.busy === 'bench'), onclick: () => void this.confirmBench() }, this.busy === 'bench' ? 'Confirming…' : 'Confirm bench'),
      ),
    );
    if (focused && !document.getElementById(focused)?.isConnected) return;
    if (focused) document.getElementById(focused)?.focus();
  }

  private setBlocked(btn: HTMLButtonElement, reason: HTMLElement, blocked: string | null, text: string): void {
    btn.textContent = text;
    btn.setAttribute('aria-disabled', String(blocked !== null || this.busy !== null));
    reason.textContent = blocked ?? '';
    reason.hidden = blocked === null;
    if (blocked) btn.setAttribute('aria-describedby', reason.id);
    else btn.removeAttribute('aria-describedby');
  }

  private label(joint: string): string {
    return this.target?.joint === joint && this.units ? this.units.label : joint;
  }

  private drawChart(): void {
    this.chart?.destroy();
    this.chart = null;
    const r = this.compare;
    const u = this.units;
    if (!r || !u || this.compareResult.hidden) return;
    const { lines, unit } = chartLines(r.series, u, (s) =>
      s.name === 'delta' ? DELTA_STYLE : s.name === 'motor' ? MOTOR_STYLE : s.name === 'joint' ? JOINT_STYLE : null,
    );
    // Δ is small next to the positions: draw it alone when there is one.
    const delta = lines.filter((l) => l.style === DELTA_STYLE);
    const drawn = delta.length ? delta : lines;
    this.chart = drawChart(this.compareChart, drawn, unit, 140);
    this.compareLegend.replaceChildren(...drawn.map((l) => h('li', {}, swatch(l.style), l.style.label)));
  }
}
