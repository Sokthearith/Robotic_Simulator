/**
 * The telemetry dock's DOM and charts (P5-T7, UI_DESIGN.md §7).
 *
 * A bottom dock, collapsed by default, shown only in Advanced mode. Open, it
 * has one card per chosen joint: a uPlot chart of target (dashed) and
 * position (solid), the tracking error in its own small chart, and any extra
 * signal the device streams (velocity, current, output) the user ticks. The
 * current values are text beside the legend. Pause / Resume (`P`), drag-zoom
 * on time, Reset zoom, and Export CSV of what is visible.
 *
 * Data: `hw.telemetry` frames (channel side) go through the session's
 * mapping into one ring buffer per joint (`convert.ts`, `ring.ts`); redraws
 * are throttled to animation frames. Only capabilities are read, never board
 * types (CLAUDE.md).
 */
import uPlot from 'uplot';
import type { HwTelemetry, JointJson, JointMapping } from '../../api/messages';
import type { WsClient } from '../../api/ws';
import type { HardwareShell, ShellState } from '../../app/hardware';
import { displayUnit, fromSi } from '../../robots/description';
import { fmtJoint } from '../format';
import type { ViewMode } from '../viewMode';
import { channelToJoint, EXTRA_SIGNALS, offeredSignals, type ExtraSignal, type Signal } from './convert';
import { buildCsv, csvFileName, type CsvTrace } from './csv';
import { emptyState, type EmptyState } from './empty';
import { clampHeight, isPauseKey, median, resizeByKey } from './keys';
import { emptySeries, SampleRing, slice, span, type Series } from './ring';

/** Seconds shown live, at first. */
export const WINDOW_S = 10;
/** The time windows offered (Phase 7 area G, the motor lab: 2-60 s). */
export const WINDOW_CHOICES = [2, 5, 10, 20, 30, 60] as const;
/** `setData` timings kept for the median. */
const TIMINGS_KEPT = 600;
const DEFAULT_HEIGHT = 340;
const MIN_HEIGHT = 180;
const SMALL_CHART_H = 96;
const MIN_MAIN_H = 120;

/** What the e2e test reads (tests/e2e/telemetry-graphs.spec.ts). */
export interface GraphStats {
  /** The last `setData` times (ms), each with uPlot's draw. */
  setDataMs: number[];
  /** Median of `setDataMs`, worked out when read. */
  readonly medianMs: number;
  /** Seconds and samples drawn per joint. */
  spanS: Record<string, number>;
  points: Record<string, number>;
  /** The time axis of each joint's charts (s, device clock): the last 10 s, or the zoom. */
  xRange: Record<string, [number, number]>;
  paused: boolean;
  zoomed: boolean;
}

declare global {
  interface Window {
    __robosimGraphStats?: GraphStats;
  }
}

export interface DockDeps {
  ws: Pick<WsClient, 'on'>;
  hardware: Pick<HardwareShell, 'state' | 'subscribe'>;
  view: ViewMode;
  /** Opens the connect wizard: the empty state's next action. */
  openWizard?: () => void;
}

/** How each signal is drawn and named: its own colour AND dash, so neither alone tells them apart. */
const SIGNAL_STYLE: Record<Signal, { label: string; color: string; dash: number[]; width: number }> = {
  target: { label: 'Target', color: '--warn', dash: [8, 5], width: 2 },
  pos: { label: 'Position', color: '--primary', dash: [], width: 2 },
  err: { label: 'Error', color: '--danger', dash: [2, 3], width: 2 },
  vel: { label: 'Velocity', color: '--live-strong', dash: [12, 3, 3, 3], width: 1.75 },
  cur: { label: 'Current', color: '--axis-z', dash: [14, 5], width: 1.75 },
  out: { label: 'Output', color: '--text-muted', dash: [4, 2, 1, 2], width: 1.75 },
};

const EXTRA_WORDS: Record<ExtraSignal, string> = { vel: 'Velocity', cur: 'Current (A)', out: 'Controller output' };

/** Units as the rest of the UI writes them (panels.ts), per display unit. */
const UNIT_SYMBOL: Record<string, { pos: string; vel: string }> = {
  deg: { pos: '°', vel: '°/s' },
  rad: { pos: ' rad', vel: ' rad/s' },
  mm: { pos: 'mm', vel: 'mm/s' },
  m: { pos: ' m', vel: ' m/s' },
};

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

const SVG = 'http://www.w3.org/2000/svg';

/** A legend swatch: a short line in the signal's colour and dash. */
function swatch(signal: Signal): SVGElement {
  const style = SIGNAL_STYLE[signal];
  const svg = document.createElementNS(SVG, 'svg');
  svg.setAttribute('width', '28');
  svg.setAttribute('height', '10');
  svg.setAttribute('viewBox', '0 0 28 10');
  svg.setAttribute('aria-hidden', 'true');
  svg.classList.add('tg-swatch');
  const line = document.createElementNS(SVG, 'line');
  line.setAttribute('x1', '1');
  line.setAttribute('x2', '27');
  line.setAttribute('y1', '5');
  line.setAttribute('y2', '5');
  line.setAttribute('stroke-width', String(style.width + 0.5));
  if (style.dash.length) line.setAttribute('stroke-dasharray', style.dash.join(' '));
  line.style.stroke = `var(${style.color})`;
  svg.append(line);
  return svg;
}

/** A joint name as part of an element id. */
function idPart(name: string): string {
  return name.replace(/[^\w-]/g, '_');
}

function cssVar(name: string): string {
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim() || '#888';
}

interface JointInfo {
  label: string;
  /** SI → display units. */
  scale: number;
  unit: { pos: string; vel: string };
}

interface ChartRef {
  u: uPlot;
  signals: Signal[];
  small: boolean;
}

interface Card {
  joint: string;
  el: HTMLElement;
  charts: ChartRef[];
  values: Map<Signal, HTMLElement>;
  at: HTMLElement;
  /** Cursor index over the charts, else null (show the latest). */
  cursorIdx: number | null;
}

export class TelemetryDock {
  private expanded = false;
  private advanced = false;
  private paused = false;
  /** Seconds shown live (the *Window* choice, 2-60 s). */
  private windowS: number = WINDOW_S;
  private zoomed = false;
  private height = DEFAULT_HEIGHT;
  private selected: string[] = [];
  /** The user ticked or unticked a joint: don't pick the default again. */
  private userChose = false;
  private readonly extras = new Set<ExtraSignal>();
  private readonly rings = new Map<string, SampleRing>();
  /** The mapping each ring was filled with: a change clears it (old values would mean another thing). */
  private readonly ringMapping = new Map<string, string>();
  private jointInfo = new Map<string, JointInfo>();
  private jointOrder: string[] = [];
  private cards: Card[] = [];
  private layoutKey = '';
  /** What each joint's charts draw now: the ring's window, frozen while paused (kept across redraws of the cards). */
  private readonly shown = new Map<string, Series>();
  private choicesKey = '';
  private frame = 0;
  /** True while the dock itself changes a chart's scale (not a user zoom). */
  private selfScaling = false;
  private readonly stats: GraphStats = {
    setDataMs: [],
    get medianMs(): number {
      return this.setDataMs.length ? median(this.setDataMs) : Number.NaN;
    },
    spanS: {},
    points: {},
    xRange: {},
    paused: false,
    zoomed: false,
  };

  private readonly toggle: HTMLButtonElement;
  private readonly summary: HTMLElement;
  private readonly separator: HTMLElement;
  private readonly body: HTMLElement;
  private readonly jointBox: HTMLElement;
  private readonly extraBox: HTMLElement;
  private readonly notes: HTMLElement;
  private readonly toolbar: HTMLElement;
  private readonly pauseBtn: HTMLButtonElement;
  private readonly zoomInBtn: HTMLButtonElement;
  private readonly resetZoomBtn: HTMLButtonElement;
  private readonly exportBtn: HTMLButtonElement;
  private readonly empty: HTMLElement;
  private readonly chartsEl: HTMLElement;
  private readonly status: HTMLElement;
  private readonly unsubscribe: (() => void)[] = [];

  constructor(
    private readonly root: HTMLElement,
    private readonly deps: DockDeps,
  ) {
    root.classList.add('tg-dock');
    this.toggle = h(
      'button',
      {
        id: 'tg-toggle',
        type: 'button',
        class: 'tg-toggle',
        'aria-expanded': 'false',
        'aria-controls': 'tg-body',
        onclick: () => this.setExpanded(!this.expanded),
      },
      h('span', { class: 'tg-chevron', 'aria-hidden': 'true' }, '▸'),
      'Telemetry graphs',
    );
    this.summary = h('span', { id: 'tg-summary', class: 'tg-summary' });
    this.separator = h('div', {
      id: 'tg-resize',
      class: 'tg-resize',
      role: 'separator',
      tabindex: 0,
      'aria-orientation': 'horizontal',
      'aria-label': 'Resize the telemetry graphs (arrow keys)',
      'aria-controls': 'tg-body',
      hidden: true,
    });
    this.pauseBtn = h('button', {
      id: 'tg-pause',
      type: 'button',
      class: 'tg-btn',
      'aria-keyshortcuts': 'P',
      onclick: () => this.setPaused(!this.paused),
    });
    this.zoomInBtn = h(
      'button',
      { id: 'tg-zoom-in', type: 'button', class: 'tg-btn', onclick: () => this.zoomIn() },
      'Zoom in',
    );
    this.resetZoomBtn = h(
      'button',
      { id: 'tg-zoom-reset', type: 'button', class: 'tg-btn', onclick: () => this.resetZoom() },
      'Reset zoom',
    );
    this.exportBtn = h(
      'button',
      { id: 'tg-export', type: 'button', class: 'tg-btn tg-btn-primary', onclick: () => this.exportCsv() },
      'Export CSV',
    );
    // Phase 7 (area G): how many seconds the charts show, 2-60 s.
    const windowSelect = h(
      'select',
      {
        id: 'tg-window',
        class: 'tg-select',
        onchange: (ev: Event) => this.setWindow(Number((ev.currentTarget as HTMLSelectElement).value)),
      },
      ...WINDOW_CHOICES.map((sec) => h('option', { value: String(sec), selected: sec === WINDOW_S }, `${sec} s`)),
    );
    this.toolbar = h(
      'div',
      { class: 'tg-toolbar', role: 'group', 'aria-label': 'Graph controls', hidden: true },
      h('label', { class: 'tg-window', for: 'tg-window' }, 'Window', windowSelect),
      this.pauseBtn,
      this.zoomInBtn,
      this.resetZoomBtn,
      this.exportBtn,
    );
    this.jointBox = h('fieldset', { id: 'tg-joints', class: 'tg-choice' });
    this.extraBox = h('fieldset', { id: 'tg-extras', class: 'tg-choice' });
    this.notes = h('div', { id: 'tg-notes', class: 'tg-notes' });
    this.empty = h('div', { id: 'tg-empty', class: 'tg-empty' });
    this.chartsEl = h('div', {
      id: 'tg-charts',
      class: 'tg-charts',
      role: 'group',
      'aria-label': 'Charts (scrolls)',
      tabindex: 0,
      hidden: true,
    });
    this.status = h('p', { id: 'tg-status', class: 'tg-status', role: 'status', 'aria-live': 'polite' });
    this.body = h(
      'div',
      { id: 'tg-body', class: 'tg-body', hidden: true },
      h('div', { class: 'tg-controls' }, this.jointBox, this.extraBox, this.toolbar),
      this.notes,
      this.empty,
      this.chartsEl,
      this.status,
    );
    root.replaceChildren(
      this.separator,
      h('div', { class: 'tg-head' }, h('h2', { class: 'tg-title' }, this.toggle), this.summary),
      this.body,
    );
    this.setHeight(this.height);
    this.renderPause();
    window.__robosimGraphStats = this.stats;

    this.bindResize();
    const onKey = (ev: KeyboardEvent) => {
      if (!isPauseKey(ev, this.chartsShowing)) return;
      ev.preventDefault();
      this.setPaused(!this.paused);
    };
    document.addEventListener('keydown', onKey);
    this.unsubscribe.push(() => document.removeEventListener('keydown', onKey));

    const onWindow = () => {
      const max = Math.max(MIN_HEIGHT, Math.round(window.innerHeight * 0.7));
      this.setHeight(Math.min(this.height, max));
    };
    window.addEventListener('resize', onWindow);
    this.unsubscribe.push(() => window.removeEventListener('resize', onWindow));

    const resize = new ResizeObserver(() => this.resizeCharts());
    resize.observe(this.chartsEl);
    this.unsubscribe.push(() => resize.disconnect());
    // A theme switch changes the CSS colours the canvas copied: draw the charts again.
    let dark = document.documentElement.classList.contains('dark');
    const theme = new MutationObserver(() => {
      if (document.documentElement.classList.contains('dark') === dark) return;
      dark = !dark;
      this.layoutKey = ''; // if the charts are hidden now, the next rebuild makes them again
      this.rebuild(true);
    });
    theme.observe(document.documentElement, { attributes: true, attributeFilter: ['class'] });
    this.unsubscribe.push(() => theme.disconnect());

    this.unsubscribe.push(
      deps.ws.on('hw.telemetry', (msg) => this.onTelemetry(msg)),
      deps.hardware.subscribe((s) => this.onShell(s)),
      deps.view.subscribe((advanced) => {
        this.advanced = advanced;
        root.hidden = !advanced;
        if (advanced) this.rebuild(false);
      }),
    );
    this.onShell(deps.hardware.state);
  }

  dispose(): void {
    cancelAnimationFrame(this.frame);
    for (const off of this.unsubscribe) off();
    for (const c of this.cards) for (const ch of c.charts) ch.u.destroy();
    this.cards = [];
  }

  /** The loaded robot's moving joints: labels and display units (degrees, mm). */
  setJoints(joints: readonly JointJson[]): void {
    this.jointInfo = new Map(
      joints.map((j) => {
        const unit = displayUnit(j);
        return [j.name, { label: j.label || j.name, scale: fromSi([j], [1])[0]!, unit: UNIT_SYMBOL[unit]! }];
      }),
    );
    this.jointOrder = joints.map((j) => j.name);
    this.onShell(this.deps.hardware.state);
    this.rebuild(true);
  }

  // ---- state ----------------------------------------------------------------

  private get chartsShowing(): boolean {
    return this.advanced && this.expanded;
  }

  private get mapping(): readonly JointMapping[] {
    const order = this.jointOrder;
    const m = [...this.deps.hardware.state.mapping];
    if (order.length) m.sort((a, b) => order.indexOf(a.joint) - order.indexOf(b.joint));
    return m;
  }

  private streamed(device: string): readonly string[] {
    return this.deps.hardware.state.devices.find((d) => d.device.device === device)?.device.telemetry ?? [];
  }

  private shownOf(joint: string): Series {
    return this.shown.get(joint) ?? emptySeries();
  }

  private info(joint: string): JointInfo {
    return this.jointInfo.get(joint) ?? { label: joint, scale: 1, unit: UNIT_SYMBOL.rad! };
  }

  private onShell(s: Readonly<ShellState>): void {
    const mapped = new Set(s.mapping.map((m) => m.joint));
    // A joint whose mapping changed starts again: its old values were converted another way.
    for (const m of s.mapping) {
      const key = `${m.device}/${m.channel}/${m.gear_ratio}/${m.direction}/${m.zero_offset}`;
      if (this.ringMapping.get(m.joint) !== key) {
        this.ringMapping.set(m.joint, key);
        this.rings.get(m.joint)?.clear();
        this.shown.delete(m.joint); // a frozen view would mix the old conversion with the new header
      }
    }
    for (const joint of [...this.rings.keys()]) {
      if (!mapped.has(joint)) {
        this.rings.delete(joint);
        this.shown.delete(joint);
        this.ringMapping.delete(joint);
      }
    }
    this.selected = this.selected.filter((j) => mapped.has(j));
    if (!this.selected.length && !this.userChose) {
      const first = this.mapping[0];
      if (first) this.selected = [first.joint];
    }
    this.renderChoices();
    this.rebuild(false);
  }

  private onTelemetry(msg: HwTelemetry): void {
    let any = false;
    let fresh = false;
    for (const m of this.deps.hardware.state.mapping) {
      if (m.device !== msg.device) continue;
      const ch = msg.channels[m.channel];
      if (!ch) continue;
      let ring = this.rings.get(m.joint);
      if (!ring) this.rings.set(m.joint, (ring = new SampleRing()));
      if (!ring.length && this.selected.includes(m.joint)) fresh = true;
      ring.push(msg.t, channelToJoint(ch, m));
      any = true;
    }
    if (!any || !this.chartsShowing) return;
    if (fresh) this.rebuild(false); // a chosen joint's first frame: its card replaces "Waiting for telemetry"
    if (!this.paused) this.schedule();
  }

  // ---- controls ---------------------------------------------------------------

  private setExpanded(expanded: boolean): void {
    this.expanded = expanded;
    this.toggle.setAttribute('aria-expanded', String(expanded));
    this.body.hidden = !expanded;
    this.separator.hidden = !expanded;
    this.root.classList.toggle('tg-open', expanded);
    if (expanded) this.rebuild(true);
    else this.destroyCards();
    this.renderSummary();
  }

  private setPaused(paused: boolean): void {
    this.paused = paused;
    this.stats.paused = paused;
    if (!paused) {
      this.zoomed = false;
      this.stats.zoomed = false;
      this.schedule();
    }
    this.renderPause();
    this.announce(
      paused ? 'Paused: the graphs and values are frozen. Press P or Resume to follow live again.' : 'Live.',
    );
  }

  private renderPause(): void {
    this.pauseBtn.textContent = this.paused ? 'Resume' : 'Pause';
    this.pauseBtn.setAttribute('aria-pressed', String(this.paused));
    this.pauseBtn.title = this.paused ? 'Follow the live data again (P)' : 'Freeze the graphs (P)';
    this.resetZoomBtn.disabled = !this.zoomed;
    this.root.classList.toggle('tg-paused', this.paused);
    this.renderSummary();
  }

  private renderSummary(): void {
    const n = this.selected.length;
    const live = this.cards.some((c) => this.shownOf(c.joint).t.length);
    let text: string;
    if (!this.deps.hardware.state.mapping.length) text = 'No telemetry yet';
    else if (this.paused) text = this.zoomed ? 'Paused · zoomed' : 'Paused';
    else if (live) text = `${n} joint${n === 1 ? '' : 's'} · live, last ${this.windowS} s`;
    else text = this.expanded ? 'Waiting for telemetry' : `${this.mapping.length} joint(s) mapped`;
    if (this.summary.textContent !== text) this.summary.textContent = text;
  }

  private renderChoices(): void {
    const mapping = this.mapping;
    const joints = mapping.map((m) => m.joint);
    // Extra signals: only those a chosen joint's device streams (`cur` only if listed).
    const offered = new Set<Signal>();
    // Say why a signal is missing (e.g. no `err`: no target line and no error chart).
    const notes = new Set<string>();
    for (const m of mapping) {
      if (!this.selected.includes(m.joint)) continue;
      const streamed = this.streamed(m.device);
      const offer = offeredSignals(streamed);
      for (const s of offer.signals) offered.add(s);
      if (streamed.length) for (const note of offer.notes) notes.add(note);
    }
    const extras = EXTRA_SIGNALS.filter((s) => offered.has(s));
    // Shell updates come every second (hw.status): only redraw the boxes when they change, so focus stays.
    const key = JSON.stringify([
      joints.map((j) => [j, this.info(j).label]),
      this.selected,
      extras,
      [...this.extras],
      [...notes],
    ]);
    if (key === this.choicesKey) return;
    this.choicesKey = key;
    const focused =
      document.activeElement instanceof HTMLElement && this.body.contains(document.activeElement)
        ? document.activeElement.id
        : '';

    this.jointBox.hidden = !joints.length;
    this.jointBox.replaceChildren(
      h('legend', {}, 'Joints'),
      ...joints.map((joint) =>
        this.checkbox(`tg-joint-${idPart(joint)}`, this.info(joint).label, this.selected.includes(joint), (on) => {
          this.userChose = true;
          this.selected = on
            ? joints.filter((j) => j === joint || this.selected.includes(j))
            : this.selected.filter((j) => j !== joint);
          if (!on) this.shown.delete(joint); // ticked again later, it shows its window from then
          this.renderChoices();
          this.rebuild(true);
        }),
      ),
    );
    this.extraBox.hidden = !extras.length;
    this.extraBox.replaceChildren(
      h('legend', {}, 'More signals'),
      ...extras.map((s) =>
        this.checkbox(`tg-extra-${s}`, EXTRA_WORDS[s], this.extras.has(s), (on) => {
          if (on) this.extras.add(s);
          else this.extras.delete(s);
          this.renderChoices();
          this.rebuild(true);
        }),
      ),
    );
    this.notes.replaceChildren(...[...notes].map((n) => h('p', {}, n)));
    this.notes.hidden = !notes.size;
    if (focused) document.getElementById(focused)?.focus();
  }

  private checkbox(id: string, label: string, checked: boolean, change: (on: boolean) => void): HTMLElement {
    const input = h('input', { type: 'checkbox', id, checked });
    input.addEventListener('change', () => change(input.checked));
    // Space is STOP while a device is connected (SAFETY.md): Enter ticks the box instead.
    input.addEventListener('keydown', (ev) => {
      if (ev.key !== 'Enter') return;
      ev.preventDefault();
      input.click();
    });
    return h('label', { class: 'tg-check', for: id }, input, label);
  }

  private bindResize(): void {
    const max = () => Math.max(MIN_HEIGHT, Math.round(window.innerHeight * 0.7));
    this.separator.addEventListener('keydown', (ev) => {
      const next = resizeByKey(this.height, ev.key, ev.shiftKey, MIN_HEIGHT, max());
      if (next === null) return;
      ev.preventDefault();
      this.setHeight(next);
    });
    let startY = 0;
    let startH = 0;
    this.separator.addEventListener('pointerdown', (ev) => {
      startY = ev.clientY;
      startH = this.height;
      this.separator.setPointerCapture(ev.pointerId);
      this.separator.classList.add('tg-dragging');
    });
    this.separator.addEventListener('pointermove', (ev) => {
      if (!this.separator.hasPointerCapture(ev.pointerId)) return;
      this.setHeight(clampHeight(startH + (startY - ev.clientY), MIN_HEIGHT, max()));
    });
    const end = (ev: PointerEvent) => {
      if (this.separator.hasPointerCapture(ev.pointerId)) this.separator.releasePointerCapture(ev.pointerId);
      this.separator.classList.remove('tg-dragging');
    };
    this.separator.addEventListener('pointerup', end);
    this.separator.addEventListener('pointercancel', end);
  }

  private setHeight(height: number): void {
    this.height = height;
    this.root.style.setProperty('--tg-height', `${height}px`);
    this.separator.setAttribute('aria-valuenow', String(height));
    this.separator.setAttribute('aria-valuemin', String(MIN_HEIGHT));
    this.separator.setAttribute('aria-valuemax', String(Math.max(MIN_HEIGHT, Math.round(window.innerHeight * 0.7))));
    this.separator.setAttribute('aria-valuetext', `${height} pixels tall`);
  }

  private announce(text: string): void {
    this.status.textContent = text;
  }

  // ---- charts -----------------------------------------------------------------

  /** The signals a joint's card draws: what its device streams, extras only when ticked. */
  private signalsFor(m: JointMapping): { main: Signal[]; small: Signal[] } {
    const offered = offeredSignals(this.streamed(m.device)).signals;
    const main = offered.filter((s) => s === 'target' || s === 'pos');
    const small: Signal[] = offered.filter((s) => s === 'err');
    for (const s of EXTRA_SIGNALS) if (offered.includes(s) && this.extras.has(s)) small.push(s);
    return { main, small };
  }

  /** Make the cards again if what they show changed (or `force`); then draw. */
  private rebuild(force: boolean): void {
    if (!this.chartsShowing) return;
    const mapping = this.mapping.filter((m) => this.selected.includes(m.joint));
    const withData = mapping.filter((m) => (this.rings.get(m.joint)?.length ?? 0) > 0).map((m) => m.joint);
    const empty = emptyState({
      devices: this.deps.hardware.state.devices.map((d) => ({
        device: d.device.device,
        telemetry: d.device.telemetry,
      })),
      mapped: this.mapping,
      selected: this.selected,
      withData,
    });
    this.renderEmpty(empty);
    const shown = empty ? [] : mapping.filter((m) => withData.includes(m.joint));
    const key = JSON.stringify([shown.map((m) => [m.joint, this.signalsFor(m)]), [...this.extras], this.jointOrder]);
    if (force || key !== this.layoutKey) {
      this.destroyCards();
      this.layoutKey = key;
      this.cards = shown.map((m) => this.makeCard(m));
      this.chartsEl.replaceChildren(...this.cards.map((c) => c.el));
      this.chartsEl.hidden = !this.cards.length;
      this.toolbar.hidden = !this.cards.length;
      this.root.classList.toggle('tg-has-charts', this.cards.length > 0);
      this.resizeCharts();
      if (this.zoomed) {
        // New charts show the whole frozen window: the zoom is gone, so say so.
        this.zoomed = false;
        this.stats.zoomed = false;
        this.renderPause();
      }
      // New charts start empty: fill them now (live, the next frames keep them going).
      this.draw(this.paused);
    }
    this.renderSummary();
  }

  private renderEmpty(state: EmptyState | null): void {
    this.empty.hidden = !state;
    if (!state) return;
    const action =
      state.action && this.deps.openWizard
        ? h(
            'button',
            {
              id: 'tg-empty-action',
              type: 'button',
              class: 'tg-btn tg-btn-primary',
              onclick: () => this.deps.openWizard?.(),
            },
            state.action === 'connect' ? 'Connect a device' : 'Open the connect wizard',
          )
        : null;
    const text = JSON.stringify(state);
    if (this.empty.dataset.state === text) return; // don't rebuild a focused button
    this.empty.dataset.state = text;
    this.empty.replaceChildren(h('p', {}, h('strong', {}, state.title), ' ', state.text), ...(action ? [action] : []));
  }

  private destroyCards(): void {
    for (const c of this.cards) for (const ch of c.charts) ch.u.destroy();
    this.cards = [];
    this.layoutKey = '';
    this.chartsEl.replaceChildren();
    this.chartsEl.hidden = true;
    this.toolbar.hidden = true;
    this.root.classList.remove('tg-has-charts');
  }

  private makeCard(m: JointMapping): Card {
    const info = this.info(m.joint);
    const { main, small } = this.signalsFor(m);
    const id = idPart(m.joint);
    const values = new Map<Signal, HTMLElement>();
    const legend = h('ul', { class: 'tg-legend', 'aria-label': `${info.label}: values` });
    for (const s of [...main, ...small]) {
      const value = h('span', { id: `tg-val-${id}-${s}`, class: 'tg-value num' }, '—');
      values.set(s, value);
      legend.append(h('li', {}, swatch(s), h('span', { class: 'tg-label' }, SIGNAL_STYLE[s].label), value));
    }
    const at = h('span', { id: `tg-at-${id}`, class: 'tg-at' }, 'latest');
    const el = h(
      'article',
      { id: `tg-card-${id}`, class: 'tg-card', 'aria-label': `${info.label} telemetry`, 'data-joint': m.joint },
      h(
        'div',
        { class: 'tg-card-head' },
        h('h3', {}, info.label, h('span', { class: 'tg-where' }, ` ${m.device} · channel ${m.channel}`)),
        at,
      ),
      legend,
    );
    const card: Card = { joint: m.joint, el, charts: [], values, at, cursorIdx: null };
    const groups: { signals: Signal[]; small: boolean; words: string }[] = [];
    if (main.length)
      groups.push({
        signals: main,
        small: false,
        words: main.map((s) => SIGNAL_STYLE[s].label.toLowerCase()).join(' and '),
      });
    for (const s of small) groups.push({ signals: [s], small: true, words: SIGNAL_STYLE[s].label.toLowerCase() });
    for (const g of groups) {
      const holder = h('div', {
        class: g.small ? 'tg-chart tg-chart-small' : 'tg-chart',
        role: 'img',
        'aria-label': `${info.label}: ${g.words} over the chosen time window. The values are written above.`,
      });
      el.append(holder);
      card.charts.push({
        u: this.makeChart(card, g.signals, g.small, holder, info),
        signals: g.signals,
        small: g.small,
      });
    }
    return card;
  }

  private makeChart(card: Card, signals: Signal[], small: boolean, holder: HTMLElement, info: JointInfo): uPlot {
    const muted = cssVar('--text-muted');
    const grid = cssVar('--border');
    const font = '11px "JetBrains Mono Variable", ui-monospace, monospace';
    const unit = (s: Signal) =>
      s === 'cur' ? 'A' : s === 'out' ? '' : s === 'vel' ? info.unit.vel.trim() : info.unit.pos.trim();
    const opts: uPlot.Options = {
      width: 400,
      height: small ? SMALL_CHART_H : 200,
      legend: { show: false },
      cursor: {
        drag: { x: true, y: false, setScale: false },
        sync: { key: `tg-${card.joint}` },
        points: { show: false },
      },
      scales: {
        x: { time: false, range: (_u, min, max) => this.xRange(min, max) },
        y: { range: (_u, min, max) => yRange(min, max, MIN_HALF_SPAN[signals[0]!]) },
      },
      axes: [
        {
          stroke: muted,
          font,
          size: 26,
          grid: { stroke: grid, width: 1 },
          ticks: { stroke: grid, width: 1 },
          values: (_u, splits) => splits.map((v) => `${v.toFixed(1)} s`),
        },
        {
          stroke: muted,
          font,
          size: 64,
          grid: { stroke: grid, width: 1 },
          ticks: { stroke: grid, width: 1 },
          values: (_u, splits) => splits.map((v) => `${Number(v.toPrecision(4))}${unit(signals[0]!)}`),
        },
      ],
      series: [
        { label: 't' },
        ...signals.map((s) => ({
          label: SIGNAL_STYLE[s].label,
          stroke: cssVar(SIGNAL_STYLE[s].color),
          width: SIGNAL_STYLE[s].width,
          dash: SIGNAL_STYLE[s].dash,
          points: { show: false },
        })),
      ],
      hooks: {
        setSelect: [(u) => this.onSelect(card, u)],
        setCursor: [(u) => this.onCursor(card, u)],
      },
    };
    return new uPlot(opts, [[], ...signals.map(() => [])], holder);
  }

  /** The time axis: live, the last `windowS` up to the newest sample; zoomed, as chosen. */
  private xRange(min: number | null, max: number | null): uPlot.Range.MinMax {
    if (min === null || max === null || !Number.isFinite(min) || !Number.isFinite(max)) return [0, this.windowS];
    if (this.zoomed) return [min, max];
    return [max - this.windowS, max];
  }

  private resizeCharts(): void {
    if (!this.cards.length) return;
    const width = Math.max(200, this.chartsEl.clientWidth - 24);
    const area = this.chartsEl.clientHeight;
    for (const c of this.cards) {
      const smallCount = c.charts.filter((ch) => ch.small).length;
      const cardH = Math.max(area / this.cards.length, MIN_MAIN_H + smallCount * SMALL_CHART_H + 70);
      const mainH = Math.max(MIN_MAIN_H, Math.floor(cardH - 70 - smallCount * SMALL_CHART_H));
      for (const ch of c.charts) {
        const height = ch.small ? SMALL_CHART_H : mainH;
        if (ch.u.width !== width || ch.u.height !== height) ch.u.setSize({ width, height });
      }
    }
  }

  private schedule(): void {
    if (this.frame) return;
    this.frame = requestAnimationFrame(() => {
      this.frame = 0;
      if (!this.paused && this.chartsShowing) this.draw(false);
    });
  }

  /** Put the data in the charts: from the rings when live, else what is frozen. */
  private draw(frozen: boolean): void {
    for (const c of this.cards) {
      const ring = this.rings.get(c.joint);
      // Live: the newest window. Paused: what was frozen, or, for a joint ticked
      // (or remapped) while paused, its window now, frozen from here on.
      if (ring && (!frozen || !this.shown.has(c.joint))) this.shown.set(c.joint, ring.window(this.windowS));
      const shown = this.shownOf(c.joint);
      const info = this.info(c.joint);
      for (const ch of c.charts) {
        if (frozen && this.zoomed && ch.u.data[0]?.length) continue; // keep the zoom: nothing new to draw
        const data = chartData(shown, ch.signals, info.scale);
        const start = performance.now();
        this.selfScaling = true;
        try {
          ch.u.batch(() => ch.u.setData(data, true));
        } finally {
          this.selfScaling = false;
        }
        this.recordTiming(performance.now() - start);
      }
      this.stats.spanS[c.joint] = span(shown);
      this.stats.points[c.joint] = shown.t.length;
      this.recordRange(c);
      this.renderValues(c);
    }
    this.renderSummary();
  }

  private recordRange(c: Card): void {
    const x = c.charts[0]?.u.scales.x;
    if (x && x.min != null && x.max != null) this.stats.xRange[c.joint] = [x.min, x.max];
  }

  private recordTiming(ms: number): void {
    const t = this.stats.setDataMs;
    t.push(ms);
    if (t.length > TIMINGS_KEPT) t.splice(0, t.length - TIMINGS_KEPT);
  }

  private renderValues(c: Card): void {
    const s = this.shownOf(c.joint);
    const n = s.t.length;
    const i = c.cursorIdx !== null && c.cursorIdx < n ? c.cursorIdx : n - 1;
    const info = this.info(c.joint);
    for (const [signal, el] of c.values) {
      const v = i >= 0 ? s[signal][i]! : Number.NaN;
      const text = formatValue(signal, v, info);
      if (el.textContent !== text) el.textContent = text;
    }
    const at = c.cursorIdx !== null && i >= 0 ? `at ${s.t[i]!.toFixed(2)} s` : this.paused ? 'paused' : 'latest';
    if (c.at.textContent !== at) c.at.textContent = at;
  }

  private onCursor(card: Card, u: uPlot): void {
    const idx = u.cursor.idx ?? null;
    if (idx === card.cursorIdx) return;
    card.cursorIdx = idx;
    this.renderValues(card);
  }

  /** A drag on a chart zooms every chart of the card into that time span, and pauses. */
  private onSelect(card: Card, u: uPlot): void {
    if (this.selfScaling || u.select.width < 4) return;
    const min = u.posToVal(u.select.left, 'x');
    const max = u.posToVal(u.select.left + u.select.width, 'x');
    this.selfScaling = true;
    try {
      u.setSelect({ left: 0, top: 0, width: 0, height: 0 }, false);
    } finally {
      this.selfScaling = false;
    }
    this.zoomTo(card, min, max);
  }

  private zoomTo(card: Card, min: number, max: number): void {
    if (!(max > min)) return;
    if (!this.paused) this.setPaused(true);
    this.zoomed = true;
    this.stats.zoomed = true;
    this.selfScaling = true;
    try {
      for (const ch of card.charts) ch.u.batch(() => ch.u.setScale('x', { min, max }));
    } finally {
      this.selfScaling = false;
    }
    this.recordRange(card);
    this.renderPause();
    this.announce(
      `Zoomed to ${min.toFixed(2)}–${max.toFixed(2)} s, paused. Reset zoom or Resume to see the last ${this.windowS} s.`,
    );
  }

  /** The keyboard's zoom: the newest half of what each card shows. */
  /** The time window (s, 2-60): the charts show the newest `seconds` from now on. */
  private setWindow(seconds: number): void {
    if (!Number.isFinite(seconds) || seconds < 2 || seconds > 60) return;
    this.windowS = seconds;
    this.draw(this.paused);
    this.renderSummary();
    this.announce(`The graphs show the last ${seconds} s.`);
  }

  private zoomIn(): void {
    for (const c of this.cards) {
      const x = c.charts[0]?.u.scales.x;
      if (!x || x.min == null || x.max == null) continue;
      this.zoomTo(c, x.max - (x.max - x.min) / 2, x.max);
    }
  }

  private resetZoom(): void {
    if (!this.zoomed) return;
    this.zoomed = false;
    this.stats.zoomed = false;
    this.draw(true);
    this.renderPause();
    this.announce(`Zoom reset: the last ${this.windowS} s${this.paused ? ' (still paused)' : ''}.`);
  }

  // ---- export -----------------------------------------------------------------

  /** Export CSV: what each card shows (the zoomed span, if zoomed), as a download. */
  private exportCsv(): void {
    const traces: CsvTrace[] = [];
    let from = Number.POSITIVE_INFINITY;
    let to = Number.NEGATIVE_INFINITY;
    for (const c of this.cards) {
      const m = this.deps.hardware.state.mapping.find((x) => x.joint === c.joint);
      const x = c.charts[0]?.u.scales.x;
      if (!m || !x || x.min == null || x.max == null) continue;
      const visible = slice(this.shownOf(c.joint), x.min, x.max);
      if (!visible.t.length) continue;
      from = Math.min(from, visible.t[0]!);
      to = Math.max(to, visible.t[visible.t.length - 1]!);
      traces.push({ mapping: m, fields: this.streamed(m.device), series: visible });
    }
    if (!traces.length) {
      this.announce('Nothing to export yet: no telemetry in view.');
      return;
    }
    const exportedAt = new Date().toISOString();
    const devices = [...new Set(traces.map((t) => t.mapping.device))].map((device) => {
      const d = this.deps.hardware.state.devices.find((e) => e.device.device === device)?.device;
      return { device, ...(d?.info?.fw ? { fw: d.info.fw } : {}), ...(d?.telemetry_hz ? { hz: d.telemetry_hz } : {}) };
    });
    const csv = buildCsv(traces, { from, to, devices, exportedAt });
    const name = csvFileName(exportedAt);
    const url = URL.createObjectURL(new Blob([csv.text], { type: 'text/csv;charset=utf-8' }));
    const a = h('a', { href: url, download: name, hidden: true });
    document.body.append(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 10_000);
    this.status.dataset.rows = String(csv.rows);
    this.status.dataset.file = name;
    const joints = traces.map((t) => this.info(t.mapping.joint).label).join(', ');
    this.announce(`Exported ${csv.rows} rows (${joints}, ${(to - from).toFixed(1)} s) as ${name}.`);
  }
}

/** The smallest half-height of a chart (display units): a flat line isn't blown up to noise. */
const MIN_HALF_SPAN: Record<Signal, number> = { pos: 1, target: 1, err: 0.1, vel: 1, cur: 0.05, out: 0.05 };

/** The value axis: the data with 10 % room, at least ± `minHalf` around its middle. */
export function yRange(min: number | null, max: number | null, minHalf: number): uPlot.Range.MinMax {
  if (min === null || max === null || !Number.isFinite(min) || !Number.isFinite(max)) return [-minHalf, minHalf];
  const mid = (min + max) / 2;
  const half = Math.max(((max - min) / 2) * 1.1, minHalf);
  return [mid - half, mid + half];
}

/** uPlot data for some signals of a series, in display units; gaps are null. */
export function chartData(s: Series, signals: readonly Signal[], scale: number): uPlot.AlignedData {
  const ys = signals.map((sig) => {
    const k = sig === 'cur' || sig === 'out' ? 1 : scale;
    const src = s[sig];
    const out: (number | null)[] = new Array(src.length);
    for (let i = 0; i < src.length; i++) {
      const v = src[i]!;
      out[i] = Number.isFinite(v) ? v * k : null;
    }
    return out;
  });
  return [s.t, ...ys];
}

/** A value as the values text shows it: the joint's display unit, as the rest of the UI writes it. */
export function formatValue(signal: Signal, v: number, info: Pick<JointInfo, 'scale' | 'unit'>): string {
  if (!Number.isFinite(v)) return '—';
  switch (signal) {
    case 'pos':
    case 'target':
      return fmtJoint(v * info.scale, info.unit.pos);
    case 'err': {
      const d = v * info.scale;
      return `${d >= 0 ? '+' : ''}${d.toFixed(2)}${info.unit.pos}`;
    }
    case 'vel': {
      const d = v * info.scale;
      return `${d >= 0 ? '+' : ''}${d.toFixed(1)}${info.unit.vel}`;
    }
    case 'cur':
      return `${v.toFixed(2)} A`;
    case 'out':
      return `${v >= 0 ? '+' : ''}${v.toFixed(3)}`;
  }
}
