/**
 * The tuning panel's DOM (P5-T8, UI_DESIGN.md §7a): a collapsible panel on
 * the right, shown only in Advanced mode, working on one mapped joint:
 *
 * - **PID gains**: one field per name in the channel's `gains` capability
 *   (hidden, with a sentence, when the device has no `pid_tuning`); Apply
 *   sends `hw.gains`; a `CONFIRM_NEEDED` answer opens a dialog naming each
 *   held-back gain's old and new value, and Send anyway resends with `confirm`.
 * - **Step test**: a step size in the joint's display unit, Run (`hw.step`,
 *   motors on), the response chart with the input ramp and the metrics in words.
 * - **Recordings**: Record / Stop (`hw.record.*`), this tab's list, Download CSV.
 * - **Fit a model**: `analysis.sysid` on a recording, the parameters with units,
 *   R² (with a warning when low) and the model's curve over the data.
 *
 * The words and checks are in DOM-free modules (`gains.ts`, `units.ts`,
 * `metrics.ts`, `recordings.ts`, `fit.ts`, `errors.ts`), unit-tested. Only
 * capabilities are read, never board types or gain names (CLAUDE.md).
 */
import type uPlot from 'uplot';
import type { AnalysisModel, ConfirmDetails, HwStepResult, JointJson, ModelKind } from '../../api/messages';
import { WsRequestError, type ConnectionStatus, type WsClient } from '../../api/ws';
import type { HardwareShell, ShellState } from '../../app/hardware';
import type { ViewMode } from '../viewMode';
import { chartLines, drawChart, FIT_STYLE, STEP_STYLE, swatch, type ChartLine, type LineStyle } from './chart';
import { tuningErrorWords, type TuningAction } from './errors';
import { MODEL_CHOICES, modelLabel, modelSeriesIndex, paramLines, r2Words } from './fit';
import {
  appliedWords,
  channelKey,
  confirmLines,
  confirmVerdict,
  confirmQuestion,
  forgetStale,
  gainFields,
  isConfirmDetails,
  liveChannelKeys,
  pidAvailability,
  restorePlan,
  sameGains,
  tuneTargets,
  validateGains,
  type ConfirmTarget,
  type TuneTarget,
} from './gains';
import { MotorLab } from './lab';
import { iaeTrend, keepLast, runLabel } from './labWords';
import { metricLines, stepSummary } from './metrics';
import {
  fitChoices,
  NO_RECORDINGS,
  parseSeconds,
  recordingWords,
  reduceRecordings,
  safeCsvHref,
  type RecordingsEvent,
} from './recordings';
import { fallbackUnits, fmtAmount, jointUnits, parseDelta, stepLimit, type JointUnits } from './units';

export interface PanelDeps {
  ws: Pick<WsClient, 'on' | 'onStatus' | 'request' | 'status'>;
  hardware: Pick<HardwareShell, 'state' | 'subscribe'>;
  view: ViewMode;
  /** Opens the connect wizard: the empty state's next action. */
  openWizard?: () => void;
}

type Attrs = Record<string, string | number | boolean | null | undefined | ((ev: Event) => void)>;
type Child = Node | string | null | undefined | false;

function h<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  attrs: Attrs = {},
  ...children: Child[]
): HTMLElementTagNameMap[K] {
  const el = document.createElement(tag);
  for (const [key, value] of Object.entries(attrs)) {
    if (value === null || value === undefined || value === false) continue;
    if (typeof value === 'function') el.addEventListener(key.slice(2), value);
    else if (key === 'class') el.className = String(value);
    else el.setAttribute(key, value === true ? '' : String(value));
  }
  for (const child of children) if (child !== null && child !== false && child !== undefined) el.append(child);
  return el;
}

/** A name as part of an element id. */
function idPart(name: string): string {
  return name.replace(/[^\w-]/g, '_');
}

/** The recorded signal under a model, in words. */
const SIGNAL_WORDS: Record<string, string> = { pos: 'position', vel: 'speed', target: 'target' };

/** Typing again clears an input's error mark (set by a refused Apply / Run / Record). */
function clearInvalid(ev: Event): void {
  (ev.currentTarget as HTMLElement).removeAttribute('aria-invalid');
}

type Busy = 'gains' | 'step' | 'record' | 'fit' | 'profile';

/** The earlier runs of the overlay (Phase 7, P7-T23): muted, thinner, each its own dash. */
const OVERLAY_DASHES: readonly number[][] = [[2, 3], [6, 3], [1, 4], [10, 4]];
function overlayStyle(i: number, label: string): LineStyle {
  return { label, color: '--text-muted', dash: OVERLAY_DASHES[i % OVERLAY_DASHES.length]!, width: 1 };
}

/** A `CONFIRM_NEEDED` answer waiting for the user: the joint *and* the channel the backend checked. */
interface PendingConfirm extends ConfirmTarget {
  gains: Record<string, number>;
  /** It came from *Restore previous gains*. */
  restore: boolean;
}

/** A button that stays focusable when it can't be used, and says why (as *Enable motors* does). */
interface Action {
  button: HTMLButtonElement;
  reason: HTMLElement;
}

export class TuningPanel {
  private expanded = false;
  /** The WebSocket is open: a request made while it isn't goes to the next session. */
  private wsOpen: boolean;
  /** The motors were enabled at the last shell update (Enable motors may send the profile's gains). */
  private wasEnabled = false;
  private units = new Map<string, JointUnits>();
  private order: string[] = [];
  private targets: TuneTarget[] = [];
  private selected: string | null = null;
  /**
   * The last `hw.gains` reply per channel (`channelKey`): what the backend
   * knows it sent. Forgotten when the channel's device goes away or the
   * connection to the backend starts again: both forget the gains too.
   */
  private readonly applied = new Map<string, Record<string, number>>();
  /** The reply before the last one per channel: what *Restore previous gains* sends back. */
  private readonly previous = new Map<string, Record<string, number>>();
  private gainKey = '';
  private readonly gainInputs = new Map<string, HTMLInputElement>();
  private readonly busy = new Set<Busy>();
  private recordings = NO_RECORDINGS;
  private recordingsKey = '';
  private readonly stepResults = new Map<string, HwStepResult>();
  /** Phase 7 (P7-T23): the last 5 step results per joint (newest last), for the overlay. */
  private readonly stepHistory = new Map<string, HwStepResult[]>();
  /** Phase 7 (area G): the motor lab section. */
  private readonly lab: MotorLab;
  private fit: AnalysisModel | null = null;
  /** A `CONFIRM_NEEDED` waiting for the user. */
  private pendingConfirm: PendingConfirm | null = null;
  private stepChart: uPlot | null = null;
  private fitChart: uPlot | null = null;
  private readonly unsubscribe: (() => void)[] = [];

  private readonly toggle: HTMLButtonElement;
  private readonly summary: HTMLElement;
  private readonly body: HTMLElement;
  private readonly empty: HTMLElement;
  private readonly emptyText: HTMLElement;
  private readonly emptyAction: HTMLButtonElement;
  private readonly main: HTMLElement;
  private readonly jointSelect: HTMLSelectElement;
  private readonly jointNote: HTMLElement;
  private readonly pidOff: HTMLElement;
  private readonly pidOn: HTMLElement;
  private readonly gainsBox: HTMLElement;
  private readonly apply: Action;
  private readonly appliedNote: HTMLElement;
  private readonly restoreBox: HTMLElement;
  private readonly restore: Action;
  private readonly restoreNote: HTMLElement;
  private readonly stepDelta: HTMLInputElement;
  private readonly stepDeltaLabel: HTMLElement;
  private readonly run: Action;
  private readonly stepResult: HTMLElement;
  private readonly stepSummary: HTMLElement;
  private readonly stepLegend: HTMLElement;
  private readonly stepChartEl: HTMLElement;
  private readonly metrics: HTMLElement;
  private readonly hints: HTMLElement;
  private readonly readGains: Action;
  private readonly saveGains: Action;
  private readonly recSeconds: HTMLInputElement;
  private readonly record: Action;
  private readonly stop: Action;
  private readonly recEmpty: HTMLElement;
  private readonly recList: HTMLElement;
  private readonly fitModel: HTMLSelectElement;
  private readonly fitRecording: HTMLSelectElement;
  private readonly fitHelp: HTMLElement;
  private readonly fitRun: Action;
  private readonly fitResult: HTMLElement;
  private readonly fitTitle: HTMLElement;
  private readonly fitParams: HTMLElement;
  private readonly fitR2: HTMLElement;
  private readonly fitWarning: HTMLElement;
  private readonly fitLegend: HTMLElement;
  private readonly fitChartEl: HTMLElement;
  private readonly msg: Record<Busy, HTMLElement>;
  private readonly dialog: HTMLDialogElement;
  private readonly confirmQuestionEl: HTMLElement;
  private readonly confirmList: HTMLElement;

  constructor(
    private readonly root: HTMLElement,
    private readonly deps: PanelDeps,
  ) {
    this.wsOpen = deps.ws.status === 'open';
    root.classList.add('tn-panel');
    this.toggle = h(
      'button',
      {
        id: 'tn-toggle',
        type: 'button',
        class: 'tn-toggle',
        'aria-expanded': 'false',
        'aria-controls': 'tn-body',
        onclick: () => this.setExpanded(!this.expanded),
      },
      h('span', { class: 'tn-chevron', 'aria-hidden': 'true' }, '▸'),
      'Tuning',
    );
    this.summary = h('span', { id: 'tn-summary', class: 'tn-summary' });

    // ---- empty state ----
    this.emptyText = h('p', { id: 'tn-empty-text' });
    this.emptyAction = h('button', {
      id: 'tn-empty-action',
      type: 'button',
      class: 'tn-btn tn-btn-primary',
      onclick: () => this.deps.openWizard?.(),
    });
    this.empty = h('div', { id: 'tn-empty', class: 'tn-empty' }, this.emptyText, this.emptyAction);

    // ---- joint ----
    this.jointSelect = h('select', {
      id: 'tn-joint',
      class: 'tn-input',
      onchange: () => {
        this.selected = this.jointSelect.value || null;
        this.render();
      },
    });
    this.jointNote = h('p', { id: 'tn-joint-note', class: 'tn-note' });

    const msg = (id: string) => h('p', { id, class: 'tn-msg', role: 'status', 'aria-live': 'polite' });
    this.msg = {
      gains: msg('tn-pid-msg'),
      step: msg('tn-step-msg'),
      record: msg('tn-rec-msg'),
      fit: msg('tn-fit-msg'),
      profile: msg('tn-profile-msg'),
    };

    this.lab = new MotorLab({ ws: deps.ws, hardware: deps.hardware });

    // ---- PID ----
    this.pidOff = h('p', { id: 'tn-pid-off', class: 'tn-note' });
    this.gainsBox = h('div', { id: 'tn-gains', class: 'tn-gains' });
    this.apply = this.action('tn-apply', 'Apply', true, () => void this.applyGains(false));
    this.appliedNote = h('p', { id: 'tn-applied', class: 'tn-note' });
    this.restore = this.action('tn-restore', 'Restore previous gains', false, () => this.restoreGains());
    this.restoreNote = h('p', { id: 'tn-restore-note', class: 'tn-note' });
    // Phase 7 (ADR-0027): what the board runs now, and keep the gains in the hardware profile.
    this.readGains = this.action('tn-gains-read', 'Read from the board', false, () => void this.readFromBoard());
    this.saveGains = this.action('tn-gains-save', 'Save to profile', false, () => void this.saveToProfile());
    this.restore.button.setAttribute('aria-describedby', 'tn-restore-note');
    this.restoreBox = h(
      'div',
      { id: 'tn-restore-box', hidden: true },
      h('div', { class: 'tn-actions' }, this.restore.button),
      this.restore.reason,
      this.restoreNote,
    );
    this.pidOn = h(
      'div',
      { id: 'tn-pid-on' },
      h('p', { class: 'tn-help' }, 'The gains this channel lists. An empty field keeps its value.'),
      h(
        'form',
        {
          id: 'tn-pid-form',
          class: 'tn-form',
          'aria-labelledby': 'tn-pid-title',
          onsubmit: (ev: Event) => {
            ev.preventDefault();
            void this.applyGains(false);
          },
        },
        this.gainsBox,
        h('div', { class: 'tn-actions' }, this.apply.button),
        this.apply.reason,
      ),
      this.appliedNote,
      this.restoreBox,
      this.msg.gains,
      h('div', { class: 'tn-actions' }, this.readGains.button, this.saveGains.button),
      this.readGains.reason,
      this.saveGains.reason,
      this.msg.profile,
    );

    // ---- step test ----
    this.stepDeltaLabel = h('label', { for: 'tn-step-delta' }, 'Step size');
    this.stepDelta = h('input', {
      id: 'tn-step-delta',
      class: 'tn-input tn-num',
      type: 'text',
      inputmode: 'decimal',
      autocomplete: 'off',
      value: '2',
      'aria-describedby': 'tn-step-help',
      oninput: clearInvalid,
    });
    this.run = this.action('tn-step-run', 'Run step', true, () => void this.runStep());
    this.stepSummary = h('p', { id: 'tn-step-summary', class: 'tn-note' });
    this.stepLegend = h('ul', { class: 'tn-legend', 'aria-hidden': 'true' });
    this.stepChartEl = h('div', {
      id: 'tn-step-chart',
      class: 'tn-chart',
      role: 'img',
      'aria-label':
        'Step response: the target (input) dashed and the position solid, over time. The numbers are below.',
    });
    this.metrics = h('ul', { id: 'tn-metrics', class: 'tn-metrics' });
    this.hints = h('ul', { id: 'tn-step-hints', class: 'tn-hints', 'aria-label': 'Tuning hints' });
    this.stepResult = h(
      'div',
      { id: 'tn-step-result', class: 'tn-result', hidden: true },
      this.stepSummary,
      this.stepLegend,
      this.stepChartEl,
      this.metrics,
      this.hints,
    );

    // ---- recordings ----
    this.recSeconds = h('input', {
      id: 'tn-rec-seconds',
      class: 'tn-input tn-num',
      type: 'text',
      inputmode: 'decimal',
      autocomplete: 'off',
      placeholder: '60',
      oninput: clearInvalid,
    });
    this.record = this.action('tn-rec-start', 'Record', true, () => void this.startRecording());
    this.stop = this.action('tn-rec-stop', 'Stop', false, () => void this.stopRecording());
    this.recEmpty = h(
      'p',
      { id: 'tn-rec-empty', class: 'tn-note' },
      'No recordings yet. Press Record, or run a step test.',
    );
    this.recList = h('ul', { id: 'tn-rec-list', class: 'tn-rec-list' });

    // ---- fit ----
    this.fitModel = h(
      'select',
      { id: 'tn-fit-model', class: 'tn-input', onchange: () => this.renderFit() },
      ...MODEL_CHOICES.map((m) => h('option', { value: m.value }, m.label)),
    );
    this.fitRecording = h('select', { id: 'tn-fit-recording', class: 'tn-input' });
    this.fitHelp = h('p', { id: 'tn-fit-help', class: 'tn-help' });
    this.fitRun = this.action('tn-fit-run', 'Fit', true, () => void this.runFit());
    this.fitTitle = h('p', { id: 'tn-fit-result-title', class: 'tn-result-title' });
    this.fitParams = h('ul', { id: 'tn-fit-params', class: 'tn-metrics' });
    this.fitR2 = h('p', { id: 'tn-fit-r2', class: 'tn-r2' });
    this.fitWarning = h('p', { id: 'tn-fit-warning', class: 'tn-warning', hidden: true });
    this.fitLegend = h('ul', { class: 'tn-legend', 'aria-hidden': 'true' });
    this.fitChartEl = h('div', {
      id: 'tn-fit-chart',
      class: 'tn-chart',
      role: 'img',
      'aria-label':
        "The recorded data solid and the model's response dashed, over time. R² above says how well they match.",
    });
    this.fitResult = h(
      'div',
      { id: 'tn-fit-result', class: 'tn-result', hidden: true },
      this.fitTitle,
      this.fitParams,
      this.fitR2,
      this.fitWarning,
      this.fitLegend,
      this.fitChartEl,
    );

    const section = (id: string, title: string, ...children: Child[]) =>
      h(
        'section',
        { id: `tn-${id}`, class: 'tn-section', 'aria-labelledby': `tn-${id}-title` },
        h('h3', { id: `tn-${id}-title`, class: 'tn-section-title' }, title),
        ...children,
      );

    this.main = h(
      'div',
      { id: 'tn-main', class: 'tn-main' },
      h('div', { class: 'tn-field' }, h('label', { for: 'tn-joint' }, 'Joint'), this.jointSelect),
      this.jointNote,
      section('pid', 'PID gains', this.pidOff, this.pidOn),
      section(
        'step',
        'Step test',
        h(
          'p',
          { id: 'tn-step-help', class: 'tn-help' },
          'Moves the joint by a small step (at most 5° or 5 mm) and measures how it answers. The motors must be on.',
        ),
        h('div', { class: 'tn-field' }, this.stepDeltaLabel, this.stepDelta),
        h('div', { class: 'tn-actions' }, this.run.button),
        this.run.reason,
        this.msg.step,
        this.stepResult,
      ),
      this.lab.el,
      section(
        'rec',
        'Recordings',
        h(
          'p',
          { class: 'tn-help', id: 'tn-rec-help' },
          "Records every mapped joint's telemetry at the device's full rate, for a spreadsheet (CSV) or a model fit.",
        ),
        h(
          'div',
          { class: 'tn-field' },
          h('label', { for: 'tn-rec-seconds' }, 'Length (s, empty for 60)'),
          this.recSeconds,
        ),
        h('div', { class: 'tn-actions' }, this.record.button, this.stop.button),
        this.record.reason,
        this.stop.reason,
        this.msg.record,
        this.recEmpty,
        this.recList,
      ),
      section(
        'fit',
        'Fit a model',
        h(
          'p',
          { class: 'tn-help' },
          'System identification: find a simple model of the joint from a recording. A step test makes a good one.',
        ),
        h('div', { class: 'tn-field' }, h('label', { for: 'tn-fit-model' }, 'Model'), this.fitModel),
        this.fitHelp,
        h('div', { class: 'tn-field' }, h('label', { for: 'tn-fit-recording' }, 'Recording'), this.fitRecording),
        h('div', { class: 'tn-actions' }, this.fitRun.button),
        this.fitRun.reason,
        this.msg.fit,
        this.fitResult,
      ),
    );

    this.body = h('div', { id: 'tn-body', class: 'tn-body', hidden: true }, this.empty, this.main);

    // ---- the confirm dialog ----
    this.confirmQuestionEl = h('p', { id: 'tn-confirm-question' });
    this.confirmList = h('ul', { id: 'tn-confirm-list', class: 'tn-confirm-list' });
    this.dialog = h(
      'dialog',
      {
        id: 'tn-confirm',
        class: 'tn-dialog',
        'aria-labelledby': 'tn-confirm-title',
        'aria-describedby': 'tn-confirm-question',
      },
      h('h2', { id: 'tn-confirm-title', class: 'tn-dialog-title' }, 'Check the new gains'),
      this.confirmQuestionEl,
      this.confirmList,
      h(
        'p',
        { class: 'tn-help' },
        'A big jump in a gain can make the joint shake or overshoot hard. Keep STOP within reach.',
      ),
      h(
        'div',
        { class: 'tn-actions tn-dialog-actions' },
        h(
          'button',
          { id: 'tn-confirm-cancel', type: 'button', class: 'tn-btn', onclick: () => this.cancelConfirm() },
          'Cancel',
        ),
        h(
          'button',
          {
            id: 'tn-confirm-send',
            type: 'button',
            class: 'tn-btn tn-btn-primary',
            onclick: () => this.sendConfirmed(),
          },
          'Send anyway',
        ),
      ),
    );
    this.dialog.addEventListener('cancel', (ev) => {
      ev.preventDefault();
      this.cancelConfirm();
    });

    root.replaceChildren(
      h('div', { class: 'tn-head' }, h('h2', { class: 'tn-title' }, this.toggle), this.summary),
      this.body,
      this.dialog,
    );

    // A theme switch changes the CSS colours the canvases copied: draw them again.
    let dark = document.documentElement.classList.contains('dark');
    const theme = new MutationObserver(() => {
      if (document.documentElement.classList.contains('dark') === dark) return;
      dark = !dark;
      this.drawCharts();
    });
    theme.observe(document.documentElement, { attributes: true, attributeFilter: ['class'] });
    this.unsubscribe.push(() => theme.disconnect());

    this.unsubscribe.push(
      deps.ws.on('hw.gains', (m) => {
        const key = channelKey(m.device, m.channel);
        // A late reply for a channel that has gone (disconnected, unmapped): its gains went with it.
        if (!this.liveKeys().has(key)) return;
        // Phase 7: read back from the board (`hw.gains.read`): fill the fields, but this tab sent nothing.
        if (m.source === 'device') {
          if (m.joint === this.selected) for (const [name, v] of Object.entries(m.gains)) this.setGainInput(name, v);
          return;
        }
        const before = this.applied.get(key);
        if (before && !sameGains(before, m.gains)) this.previous.set(key, before);
        this.applied.set(key, { ...m.gains });
        if (m.joint === this.selected) for (const [name, v] of Object.entries(m.gains)) this.setGainInput(name, v);
        this.render();
      }),
      deps.ws.on('hw.recording', (m) =>
        this.onRecordings({ type: 'recording', recording: m.recording, origin: 'record' }),
      ),
      deps.ws.on('hw.step_result', (m) => {
        this.stepHistory.set(m.joint, keepLast(this.stepHistory.get(m.joint) ?? [], m, 5));
        this.stepResults.set(m.joint, m);
        this.onRecordings({ type: 'recording', recording: m.recording, origin: 'step' });
        if (m.joint === this.selected) this.drawCharts();
      }),
      deps.ws.on('analysis.model', (m) => {
        this.fit = m;
        this.render();
        this.drawCharts();
      }),
      deps.ws.onStatus((status: ConnectionStatus) => {
        this.wsOpen = status === 'open';
        if (status !== 'open') {
          // Send anyway now would be queued into the next session, which checked nothing.
          this.checkPendingConfirm();
          return;
        }
        // A new backend session knows no gains (nor does a restarted backend): forget ours.
        this.forgetGains();
        this.onRecordings({ type: 'session' });
      }),
      deps.hardware.subscribe((s) => this.onShell(s)),
      deps.view.subscribe((advanced) => {
        root.hidden = !advanced;
        if (!advanced && this.dialog.open) this.cancelConfirm();
      }),
    );
    this.onShell(deps.hardware.state);
  }

  dispose(): void {
    for (const off of this.unsubscribe) off();
    this.pendingConfirm = null;
    if (this.dialog.open) this.dialog.close();
    this.stepChart?.destroy();
    this.fitChart?.destroy();
    this.lab.dispose();
  }

  /** The loaded robot's moving joints: labels and display units (degrees, mm). */
  setJoints(joints: readonly JointJson[]): void {
    this.units = new Map(joints.map((j) => [j.name, jointUnits(j)]));
    this.order = joints.map((j) => j.name);
    // A new robot: results keyed by joint name belong to the old one, even when the names match.
    this.stepResults.clear();
    this.stepHistory.clear();
    this.fit = null;
    this.onShell(this.deps.hardware.state);
    this.drawCharts();
  }

  // ---- state ----------------------------------------------------------------

  private unitsOf(joint: string): JointUnits {
    return this.units.get(joint) ?? fallbackUnits(joint);
  }

  private get target(): TuneTarget | null {
    return this.targets.find((t) => t.joint === this.selected) ?? null;
  }

  private onShell(s: Readonly<ShellState>): void {
    this.targets = tuneTargets(s.devices, s.mapping, this.order);
    if (!this.targets.some((t) => t.joint === this.selected)) this.selected = this.targets[0]?.joint ?? null;
    // A channel no longer mapped on a connected device: its gains are gone with it.
    const live = this.liveKeys();
    const forgot = forgetStale(this.applied, live);
    if (forgetStale(this.previous, live) || forgot) this.gainKey = ''; // rebuild the fields empty
    // Enable motors sends CONFIGURE_JOINT again, with the profile's PID values when it has
    // some: what this tab applied may be gone, so don't show it, prefill it or restore it.
    const enabled = s.motion.enabled;
    if (enabled && !this.wasEnabled && (this.applied.size || this.previous.size)) {
      this.applied.clear();
      this.previous.clear();
      this.gainKey = '';
      this.closePending("Enable motors sent the robot's settings to the board again");
      this.note(
        'gains',
        "Enable motors sent the robot's settings to the board again, which may include its gains, so the gains applied before are no longer shown. Apply them again if you need them.",
      );
    }
    this.wasEnabled = enabled;
    this.checkPendingConfirm();
    this.render();
  }

  /** The channels gains are kept for: mapped on a connected device. The one rule for what to remember. */
  private liveKeys(): Set<string> {
    return liveChannelKeys(this.targets);
  }

  /** Forget every remembered gain (a new backend session), and rebuild the fields empty. */
  private forgetGains(): void {
    this.applied.clear();
    this.previous.clear();
    this.gainKey = '';
    this.closePending('the connection to the backend started again'); // the session that asked is gone
    this.render();
  }

  /** The confirm dialog is about one joint on one channel: when that changes, close it, sending nothing. */
  private checkPendingConfirm(): void {
    const pending = this.pendingConfirm;
    if (!pending) return;
    const verdict = this.verdict(pending);
    if (!verdict.keep) this.closePending(verdict.reason);
  }

  /** May *Send anyway* still go to `pending`'s channel ({@link confirmVerdict})? */
  private verdict(pending: ConfirmTarget): ReturnType<typeof confirmVerdict> {
    return confirmVerdict(pending, {
      target: this.targets.find((t) => t.joint === pending.joint) ?? null,
      selected: this.selected,
      wsOpen: this.wsOpen,
      label: this.unitsOf(pending.joint).label,
    });
  }

  /** Close an open confirm, sending nothing, and say why. */
  private closePending(reason: string): void {
    if (!this.pendingConfirm) return;
    this.closeConfirm(false);
    this.note('gains', `Not sent: ${reason}. Check the gains again.`, true);
  }

  private onRecordings(e: RecordingsEvent): void {
    this.recordings = reduceRecordings(this.recordings, e);
    this.render();
  }

  private setExpanded(expanded: boolean): void {
    this.expanded = expanded;
    this.toggle.setAttribute('aria-expanded', String(expanded));
    this.root.classList.toggle('tn-open', expanded);
    this.body.hidden = !expanded;
    if (expanded) this.drawCharts();
  }

  private note(what: Busy, text: string, error = false): void {
    const el = this.msg[what];
    el.textContent = text;
    el.classList.toggle('tn-msg-error', error);
  }

  private action(id: string, label: string, primary: boolean, onPress: () => void): Action {
    const reason = h('p', { id: `${id}-reason`, class: 'tn-reason', hidden: true });
    const button = h(
      'button',
      {
        id,
        type: 'button',
        class: primary ? 'tn-btn tn-btn-primary' : 'tn-btn',
        'aria-disabled': 'false',
        onclick: () => {
          if (button.getAttribute('aria-disabled') === 'true') {
            reason.classList.add('tn-reason-flash');
            setTimeout(() => reason.classList.remove('tn-reason-flash'), 600);
            return;
          }
          onPress();
        },
      },
      label,
    );
    button.dataset.label = label;
    return { button, reason };
  }

  /** Can't be used now: say why (or `null`: usable). `busyText` replaces the label while a request runs. */
  private setAction(a: Action, blocked: string | null, busyText: string | null = null): void {
    const off = blocked !== null || busyText !== null;
    a.button.setAttribute('aria-disabled', String(off));
    a.button.textContent = busyText ?? a.button.dataset.label ?? '';
    if (busyText !== null) a.button.setAttribute('aria-busy', 'true');
    else a.button.removeAttribute('aria-busy');
    a.reason.textContent = blocked ?? '';
    a.reason.hidden = blocked === null;
    if (blocked !== null) a.button.setAttribute('aria-describedby', a.reason.id);
    else a.button.removeAttribute('aria-describedby');
  }

  // ---- rendering ------------------------------------------------------------

  private render(): void {
    const s = this.deps.hardware.state;
    const t = this.target;
    // Empty states (UI_DESIGN.md §5): each offers its next action.
    let empty: { text: string; action: string } | null = null;
    if (!s.devices.length) {
      empty = {
        text: 'Tuning needs a device: connect one (or the simulated device), then map its channels to joints.',
        action: 'Connect a device',
      };
    } else if (!this.targets.length) {
      empty = {
        text: 'No joint is mapped to a channel yet. Map one in the connect wizard to tune it.',
        action: 'Open the connect wizard',
      };
    }
    this.empty.hidden = empty === null;
    this.main.hidden = empty !== null;
    if (empty) {
      this.gainKey = ''; // the next device starts with empty fields
      this.emptyText.textContent = empty.text;
      this.emptyAction.textContent = empty.action;
      this.emptyAction.hidden = !this.deps.openWizard;
      this.summary.textContent = s.devices.length ? 'map a joint first' : 'no device';
      this.lab.setTarget(null, null);
      return;
    }
    const u = this.unitsOf(t!.joint);
    this.summary.textContent = `${u.label} · ${t!.pidTuning && t!.gains.length ? 'PID, ' : ''}step test, motor lab, recordings`;
    this.renderJoints();
    const where = `${t!.device}, channel ${t!.channel}.`;
    this.jointNote.textContent =
      t!.control === 'you' ? where : `${where} Another tab controls this device: tune it from there.`;
    this.renderPid(t!);
    this.renderStep(t!, s);
    this.renderRecordings(t!);
    this.renderFit();
    this.lab.setTarget(t!, u);
  }

  private renderJoints(): void {
    const key = this.targets.map((t) => `${t.joint}:${this.unitsOf(t.joint).label}`).join('|');
    if (this.jointSelect.dataset.key !== key) {
      this.jointSelect.dataset.key = key;
      this.jointSelect.replaceChildren(
        ...this.targets.map((t) => h('option', { value: t.joint }, this.unitsOf(t.joint).label)),
      );
    }
    if (this.selected && this.jointSelect.value !== this.selected) this.jointSelect.value = this.selected;
  }

  private renderPid(t: TuneTarget): void {
    const avail = pidAvailability(t);
    this.pidOff.hidden = avail.ok;
    this.pidOn.hidden = !avail.ok;
    if (!avail.ok) {
      this.pidOff.textContent = avail.reason;
      this.gainKey = '';
      return;
    }
    const channel = channelKey(t.device, t.channel);
    const applied = this.applied.get(channel);
    const key = `${t.joint}|${channel}|${avail.names.join(',')}`;
    if (key !== this.gainKey) {
      this.gainKey = key;
      this.gainInputs.clear();
      this.gainsBox.replaceChildren(
        ...gainFields(avail.names, applied).map((f) => {
          const id = `tn-gain-${idPart(f.name)}`;
          const input = h('input', {
            id,
            class: 'tn-input tn-num',
            type: 'text',
            inputmode: 'decimal',
            autocomplete: 'off',
            spellcheck: 'false',
            value: f.value,
            placeholder: 'unchanged',
            oninput: clearInvalid,
            'data-gain': f.name,
          });
          this.gainInputs.set(f.name, input);
          return h('div', { class: 'tn-gain' }, h('label', { for: id }, f.name), input);
        }),
      );
      this.note('gains', '');
    }
    const words = applied ? appliedWords(applied, avail.names) : '';
    this.appliedNote.textContent = words
      ? `Last applied: ${words}`
      : "Nothing applied from this tab yet, so the values the board runs now aren't shown here.";
    const notController = t.control === 'you' ? null : 'Another tab controls this device, so gains are set from there.';
    this.setAction(this.apply, notController, this.busy.has('gains') ? 'Applying…' : null);
    const device = this.deps.hardware.state.devices.find((d) => d.device.device === t.device)?.device;
    const canRead = device?.capabilities?.features.includes('get_gains') ?? false;
    this.setAction(
      this.readGains,
      notController ?? (canRead ? null : "This board can't report its gains (no get_gains), so they can't be read back."),
      this.busy.has('profile') ? 'Reading…' : null,
    );
    this.setAction(
      this.saveGains,
      notController ?? (applied ? null : 'Apply gains first: the ones applied from this tab are saved.'),
      this.busy.has('profile') ? 'Saving…' : null,
    );
    // The last good gains, one click away (Phase 5 plan risks: bad gains make a joint oscillate).
    const plan = restorePlan(this.previous.get(channel), applied, avail.names);
    this.restoreBox.hidden = plan === null;
    if (plan) {
      const lost = plan.unknown.length
        ? ` ${plan.unknown.join(', ')} had ${plan.unknown.length === 1 ? 'a value' : 'values'} this tab didn't know before, so ${plan.unknown.length === 1 ? 'it stays' : 'they stay'} as now.`
        : '';
      this.restoreNote.textContent = `Before the last change: ${plan.words}.${lost}`;
      this.setAction(this.restore, notController, this.busy.has('gains') ? 'Applying…' : null);
      // setAction drops aria-describedby when usable: keep the note as the description.
      if (!notController) this.restore.button.setAttribute('aria-describedby', 'tn-restore-note');
    }
  }

  private renderStep(t: TuneTarget, s: Readonly<ShellState>): void {
    const u = this.unitsOf(t.joint);
    this.stepDeltaLabel.textContent = `Step size (${u.word}, at most ${stepLimit(u)})`;
    let blocked: string | null = null;
    if (t.control !== 'you') blocked = 'Another tab controls this device: run the step test from there.';
    else if (!t.streamsPos) blocked = "This device doesn't stream positions, so a step can't be measured.";
    else if (!s.motion.enabled)
      blocked = 'Turn the motors on first (Enable motors, top right): a step test moves the joint.';
    this.setAction(this.run, blocked, this.busy.has('step') ? 'Running…' : null);
    const result = this.stepResults.get(t.joint);
    this.stepResult.hidden = !result;
    if (!result) return;
    this.stepResult.dataset.recording = result.recording.id;
    this.stepSummary.textContent = stepSummary(result.metrics, u);
    this.metrics.replaceChildren(
      ...metricLines(result.metrics, result.tracking, u).map((line) =>
        h(
          'li',
          {
            id: `tn-metric-${line.key}`,
            'data-value': line.value === null ? '' : String(line.value),
            class: line.value === null ? 'tn-absent' : null,
          },
          line.text,
        ),
      ),
    );
    // Phase 7 (P7-T23): the backend's hints, and how IAE changed since the run before.
    const runs = this.stepHistory.get(t.joint) ?? [];
    const trend = iaeTrend(result.metrics, runs.length > 1 ? runs[runs.length - 2]!.metrics : undefined);
    const hintLines = [...(result.hints ?? []), ...(trend ? [trend] : [])];
    this.hints.hidden = hintLines.length === 0;
    this.hints.replaceChildren(
      ...hintLines.map((line, i) =>
        h('li', { class: 'tn-hint', id: i < (result.hints?.length ?? 0) ? null : 'tn-iae-trend' }, h('span', { class: 'tn-hint-icon', 'aria-hidden': 'true' }, 'i'), line),
      ),
    );
  }

  private renderRecordings(t: TuneTarget): void {
    const active = this.recordings.active;
    this.setAction(
      this.record,
      t.control === 'you' ? null : 'Another tab controls this device: record from there.',
      this.busy.has('record') && !active ? 'Starting…' : null,
    );
    this.setAction(this.stop, active ? null : 'Nothing is recording.', null);
    const items = this.recordings.items;
    this.recEmpty.hidden = items.length > 0;
    const key = items.map((it) => `${it.recording.id}:${it.recording.recording}:${it.recording.frames}`).join('|');
    if (key === this.recordingsKey) return;
    this.recordingsKey = key;
    const label = (j: string) => this.unitsOf(j).label;
    this.recList.replaceChildren(
      ...items.map((it) => {
        const id = idPart(it.recording.id);
        const href = safeCsvHref(it.recording.csv, location.origin);
        return h(
          'li',
          { id: `tn-rec-${id}`, class: 'tn-rec' },
          h('span', { class: 'tn-rec-words' }, recordingWords(it, label)),
          it.recording.recording
            ? h('span', { class: 'tn-rec-live' }, 'Recording…')
            : href === null
              ? h('span', { class: 'tn-note' }, 'No download link')
              : h(
                'a',
                {
                  id: `tn-rec-csv-${id}`,
                  class: 'tn-link',
                  href,
                  download: `${it.recording.id}.csv`,
                  'aria-label': `Download CSV of recording ${it.n}`,
                },
                'Download CSV',
              ),
        );
      }),
    );
  }

  private renderFit(): void {
    const joint = this.selected;
    if (!joint) return;
    const model = this.fitModel.value as ModelKind;
    this.fitHelp.textContent = MODEL_CHOICES.find((m) => m.value === model)?.help ?? '';
    const choices = fitChoices(this.recordings, joint);
    const label = (j: string) => this.unitsOf(j).label;
    const key = choices.map((c) => c.recording.id).join('|');
    if (this.fitRecording.dataset.key !== key) {
      const keep = this.fitRecording.value;
      this.fitRecording.dataset.key = key;
      this.fitRecording.replaceChildren(
        ...choices.map((c) => h('option', { value: c.recording.id }, recordingWords(c, label))),
      );
      if (choices.some((c) => c.recording.id === keep)) this.fitRecording.value = keep;
    }
    this.setAction(
      this.fitRun,
      choices.length
        ? null
        : `Record ${label(joint)} first (Record, or a step test): a model is fitted to a recording.`,
      this.busy.has('fit') ? 'Fitting…' : null,
    );
    const fit = this.fit && this.fit.joint === joint ? this.fit : null;
    this.fitResult.hidden = !fit;
    if (!fit) return;
    this.fitTitle.textContent = `${modelLabel(fit.model)} for ${label(fit.joint)}`;
    this.fitParams.replaceChildren(
      ...paramLines(fit, this.unitsOf(fit.joint)).map((p) => h('li', { id: `tn-param-${idPart(p.name)}` }, p.text)),
    );
    const r2 = r2Words(fit.r2);
    this.fitR2.textContent = r2.text;
    this.fitR2.dataset.r2 = String(fit.r2);
    this.fitWarning.hidden = r2.warning === null;
    this.fitWarning.textContent = r2.warning ?? '';
  }

  private drawCharts(): void {
    const joint = this.selected;
    this.stepChart?.destroy();
    this.stepChart = null;
    this.fitChart?.destroy();
    this.fitChart = null;
    if (!joint) return;
    const u = this.unitsOf(joint);
    const step = this.stepResults.get(joint);
    if (step) {
      const { lines, unit } = chartLines(step.series, u, (s) => STEP_STYLE[s.name] ?? null);
      // Position and target share an axis; the error is small, so it goes in the words, not on this chart.
      const drawn = lines.filter((l) => l.style !== STEP_STYLE.err);
      // Phase 7 (P7-T23): the earlier runs' positions, muted, to compare gains (the last 5 in all).
      const runs = this.stepHistory.get(joint) ?? [];
      const earlier = runs.slice(0, -1);
      earlier.forEach((run, i) => {
        const label = runLabel(i + 1, run.gains);
        const pos = chartLines(run.series, u, (s) => (s.name === 'pos' ? overlayStyle(i, label) : null)).lines;
        drawn.unshift(...pos);
      });
      this.stepChart = drawChart(this.stepChartEl, drawn, unit);
      this.legend(this.stepLegend, drawn);
    }
    this.lab.redraw();
    const fit = this.fit && this.fit.joint === joint ? this.fit : null;
    if (fit) {
      const model = modelSeriesIndex(fit.series);
      const { lines, unit } = chartLines(fit.series, u, (s, i) =>
        i === model
          ? FIT_STYLE.model
          : { ...FIT_STYLE.data, label: `${FIT_STYLE.data.label} ${SIGNAL_WORDS[s.name] ?? s.name}` },
      );
      this.fitChart = drawChart(this.fitChartEl, lines, unit);
      this.legend(this.fitLegend, lines);
    }
  }

  private legend(el: HTMLElement, lines: readonly ChartLine[]): void {
    el.replaceChildren(...lines.map((l) => h('li', {}, swatch(l.style), l.style.label)));
  }

  private setGainInput(name: string, v: number): void {
    const input = this.gainInputs.get(name);
    if (input) input.value = String(v);
  }

  // ---- requests -------------------------------------------------------------

  private async request<T>(what: Busy, send: () => Promise<T>): Promise<T | WsRequestError | Error> {
    this.busy.add(what);
    this.render();
    try {
      return await send();
    } catch (err) {
      return err instanceof Error ? err : new Error(String(err));
    } finally {
      this.busy.delete(what);
      this.render();
    }
  }

  private fail(what: Busy, err: Error, action: TuningAction): void {
    const e =
      err instanceof WsRequestError
        ? {
            code: err.code,
            message: err.message,
            ...(err.hint ? { hint: err.hint } : {}),
            ...(err.detailData !== undefined ? { details: err.detailData } : {}),
          }
        : { code: 'ERROR', message: err.message };
    this.note(what, tuningErrorWords(e, action), true);
  }

  /**
   * Send `hw.gains` for the selected joint: what is typed, or `gains`. A
   * `restore` that succeeds forgets the gains it replaced, so *Restore* never
   * offers the bad set back.
   */
  private async applyGains(confirm: boolean, gains?: Record<string, number>, restore = false): Promise<void> {
    const t = this.target;
    if (!t || this.busy.has('gains')) return;
    const avail = pidAvailability(t);
    if (!avail.ok) return;
    let toSend = gains;
    if (!toSend) {
      const values: Record<string, string> = {};
      for (const [name, input] of this.gainInputs) values[name] = input.value;
      const check = validateGains(values, avail.names);
      for (const [name, input] of this.gainInputs) {
        input.setAttribute('aria-invalid', String(!check.ok && check.errors.some((e) => e.name === name)));
      }
      if (!check.ok) {
        this.note('gains', `Not sent: ${check.errors.map((e) => e.message).join(' ')}`, true);
        return;
      }
      toSend = check.gains;
    }
    const joint = t.joint;
    const reply = await this.request('gains', () =>
      this.deps.ws.request({ type: 'hw.gains', joint, gains: toSend, ...(confirm ? { confirm: true } : {}) }),
    );
    if (reply instanceof Error) {
      if (reply instanceof WsRequestError && reply.code === 'CONFIRM_NEEDED' && isConfirmDetails(reply.detailData)) {
        this.openConfirm({ joint, device: t.device, channel: t.channel, gains: toSend, restore }, reply.detailData);
        return;
      }
      this.fail('gains', reply, 'gains');
      return;
    }
    if (restore) {
      this.previous.delete(channelKey(reply.device, reply.channel));
      this.render();
    }
    const sent = Object.keys(toSend);
    this.note(
      'gains',
      `Sent to ${this.unitsOf(joint).label}: ${sent.map((n) => `${n} ${reply.gains[n] ?? toSend[n]}`).join(', ')}.`,
    );
  }

  /** `hw.gains.read`: the gains the board runs now fill the fields (nothing is sent to it). */
  private async readFromBoard(): Promise<void> {
    const t = this.target;
    if (!t || this.busy.has('profile')) return;
    const reply = await this.request('profile', () => this.deps.ws.request({ type: 'hw.gains.read', joint: t.joint }));
    if (reply instanceof Error) {
      this.fail('profile', reply, 'gains');
      return;
    }
    const words = Object.entries(reply.gains)
      .map(([k, v]) => `${k} ${v}`)
      .join(', ');
    this.note('profile', `The board runs ${words || 'no gains it can report'}. They are in the fields above; Apply sends them back unchanged.`);
  }

  /** `hw.gains.save`: the applied gains go into the hardware profile (sent again at every Enable motors). */
  private async saveToProfile(): Promise<void> {
    const t = this.target;
    if (!t || this.busy.has('profile')) return;
    const reply = await this.request('profile', () => this.deps.ws.request({ type: 'hw.gains.save', joint: t.joint }));
    if (reply instanceof Error) {
      this.fail('profile', reply, 'gains');
      return;
    }
    this.note('profile', `Saved to profile “${reply.profile}”: ${reply.saved.join('; ')}.`);
  }

  private restoreGains(): void {
    const t = this.target;
    if (!t) return;
    const key = channelKey(t.device, t.channel);
    const plan = restorePlan(this.previous.get(key), this.applied.get(key), t.gains);
    if (!plan) return;
    void this.applyGains(false, plan.gains, true);
  }

  private openConfirm(pending: PendingConfirm, details: ConfirmDetails): void {
    const joint = pending.joint;
    this.pendingConfirm = pending;
    this.confirmQuestionEl.textContent = confirmQuestion(details, this.unitsOf(joint).label);
    this.confirmList.replaceChildren(...confirmLines(details).map((line) => h('li', {}, line)));
    this.note('gains', 'Waiting for you to check the new gains.');
    if (!this.dialog.open) this.dialog.showModal();
    (this.dialog.querySelector('#tn-confirm-cancel') as HTMLButtonElement | null)?.focus();
    this.checkPendingConfirm(); // the target may have changed while the backend answered
  }

  private closeConfirm(focus = true): void {
    if (this.dialog.open) this.dialog.close();
    this.pendingConfirm = null;
    if (focus && !this.root.hidden && !this.main.hidden) this.apply.button.focus();
  }

  private cancelConfirm(): void {
    if (!this.pendingConfirm) {
      if (this.dialog.open) this.dialog.close();
      return;
    }
    this.closeConfirm();
    this.note('gains', 'Not sent: you cancelled. The gains are unchanged.');
  }

  private sendConfirmed(): void {
    const pending = this.pendingConfirm;
    this.closeConfirm();
    if (!pending) return;
    // confirm: true only to the channel the backend checked, on this connection.
    const verdict = this.verdict(pending);
    if (!verdict.keep) {
      this.note('gains', `Not sent: ${verdict.reason}. Check the gains again.`, true);
      return;
    }
    void this.applyGains(true, pending.gains, pending.restore);
  }

  private async runStep(): Promise<void> {
    const t = this.target;
    if (!t || this.busy.has('step')) return;
    const u = this.unitsOf(t.joint);
    const delta = parseDelta(this.stepDelta.value, u);
    this.stepDelta.setAttribute('aria-invalid', String(!delta.ok));
    if (!delta.ok) {
      this.note('step', delta.error, true);
      return;
    }
    this.note('step', `Running a ${fmtAmount(delta.display, u, 3)} step on ${u.label}…`);
    const reply = await this.request('step', () =>
      this.deps.ws.request({ type: 'hw.step', joint: t.joint, delta: delta.si }),
    );
    if (reply instanceof Error) {
      this.fail('step', reply, 'step');
      return;
    }
    this.note('step', 'Done: the result is below, and the recording is in the list.');
  }

  private async startRecording(): Promise<void> {
    if (this.busy.has('record')) return;
    const seconds = parseSeconds(this.recSeconds.value);
    this.recSeconds.setAttribute('aria-invalid', String(!seconds.ok));
    if (!seconds.ok) {
      this.note('record', seconds.error, true);
      return;
    }
    const reply = await this.request('record', () =>
      this.deps.ws.request({
        type: 'hw.record.start',
        ...(seconds.seconds === undefined ? {} : { seconds: seconds.seconds }),
      }),
    );
    if (reply instanceof Error) {
      this.fail('record', reply, 'record');
      return;
    }
    this.note('record', `Recording for up to ${seconds.seconds ?? 60} s. Press Stop to end it sooner.`);
  }

  private async stopRecording(): Promise<void> {
    const reply = await this.request('record', () => this.deps.ws.request({ type: 'hw.record.stop' }));
    if (reply instanceof Error) {
      this.fail('record', reply, 'record');
      return;
    }
    this.note('record', 'Stopped. Download it below, or fit a model to it.');
  }

  private async runFit(): Promise<void> {
    const joint = this.selected;
    const recording = this.fitRecording.value;
    if (!joint || !recording || this.busy.has('fit')) return;
    const model = this.fitModel.value as ModelKind;
    const reply = await this.request('fit', () =>
      this.deps.ws.request({ type: 'analysis.sysid', recording, joint, model }),
    );
    if (reply instanceof Error) {
      this.fail('fit', reply, 'fit');
      return;
    }
    this.note('fit', 'Fitted: the parameters and the curve are below.');
  }
}
