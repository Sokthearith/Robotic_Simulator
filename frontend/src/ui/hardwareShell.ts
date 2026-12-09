/**
 * The hardware shell's DOM (docs/UI_DESIGN.md §2 "Hardware mode additions",
 * §5): the `Simulate | Hardware` switch, the device button, the red **STOP**
 * button and its `Space` shortcut, the fault banner and the status bar.
 * Phase 3 (P3-T9) adds **Enable motors** next to STOP, the speed limit,
 * motion refusals in the toast, and the motors and stale-telemetry state in
 * the status bar.
 *
 * It draws a `HardwareShell` (app/hardware.ts) and opens the connect wizard.
 * The elements live in index.html. Every part is updated in place, and the
 * fault banner only when its content changes, so a focused button keeps
 * focus and a screen reader hears each alert once.
 *
 * Phase 7 hooks (P7-T1; `HardwareShellHooks`, set with `setHooks`): the
 * servo dialog before *Enable motors* (P7-T20, ADR-0026), the *Calibrate*
 * button (P7-T26) and the "✓ calibrated" marks in the status bar (P7-T26).
 * Until a hook is set, the shell looks and behaves as before.
 */
import { OctagonAlert, createElement as lucideElement } from 'lucide';
import type { Mode } from '../api/messages';
import {
  faultKey,
  faultWords,
  type DeviceEntry,
  type HardwareShell,
  type LatchedFault,
  type ShellState,
} from '../app/hardware';
import { enableButtonView, speedPercent, zeroStatus, zeroWords } from '../app/motion';
import type { ServoAsk } from '../app/servos';
import { byId } from './dom';
import { readiness } from './readiness';
import { deviceName, type ConnectWizard } from './connectWizard';

/** How often the status bar's telemetry rate is refreshed. */
const RATE_REFRESH_MS = 500;
const TOAST_MS = 5000;

/** Text fields where Space types a space instead of stopping. */
const TEXT_INPUTS = new Set(['text', 'search', 'url', 'email', 'password', 'tel']);

function isTextEntry(target: EventTarget | null): boolean {
  if (target instanceof HTMLTextAreaElement) return true;
  if (target instanceof HTMLInputElement) return TEXT_INPUTS.has(target.type);
  return target instanceof HTMLElement && target.isContentEditable;
}

function isSpace(ev: KeyboardEvent): boolean {
  return ev.code === 'Space' || ev.key === ' ';
}

function el<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  props: { class?: string; id?: string; text?: string } = {},
  ...children: (Node | string)[]
): HTMLElementTagNameMap[K] {
  const e = document.createElement(tag);
  if (props.class) e.className = props.class;
  if (props.id) e.id = props.id;
  if (props.text !== undefined) e.textContent = props.text;
  e.append(...children);
  return e;
}

/** The fault banner's icon (a drawn icon, not a glyph); the words say what happened. */
function faultIcon(): SVGElement {
  const svg = lucideElement(OctagonAlert);
  svg.setAttribute('width', '18');
  svg.setAttribute('height', '18');
  svg.setAttribute('aria-hidden', 'true');
  return svg;
}

const CONTROL_WORDS = { you: 'you control it', other: 'watching: another tab controls it', none: 'nobody controls it' };

/**
 * Phase 7 hooks into the hardware shell. Modules of later tasks set them with
 * `HardwareShellView.setHooks` (they get the view in `ui/sim/index.ts`'s
 * `SimToolContext`), so they never edit this file.
 */
export interface HardwareShellHooks {
  /**
   * Before every *Enable motors* of a robot with RC servos (ADR-0026, SAFETY.md
   * rule 12; P7-T20): name each servo joint and the park angle (rad or m) it
   * will jump to, as the backend's `CONFIRM_NEEDED` listed them, and resolve
   * true when the user confirms. False cancels the enable (`app/servos.ts`).
   */
  confirmEnable?: ServoAsk;
  /** The *Calibrate* button (P7-T26): shown in hardware mode once this is set. */
  openCalibration?: () => void;
  /** "✓ calibrated" (P7-T26, from the profile's `calibrated` blocks): the joints that are. */
  calibratedJoints?: () => readonly string[];
}

export class HardwareShellView {
  private readonly modeSim = byId<HTMLButtonElement>('btn-sim');
  private readonly modeHw = byId<HTMLButtonElement>('btn-hw');
  private readonly modeBadge = byId('mode-badge');
  private readonly deviceButton = byId<HTMLButtonElement>('btn-device');
  private readonly deviceLabel = byId('btn-device-label');
  private readonly stopButton = byId<HTMLButtonElement>('btn-stop');
  private readonly enableButton = byId<HTMLButtonElement>('btn-enable');
  private readonly enableLabel = byId('btn-enable-label');
  private readonly enableReason = byId('hw-enable-reason');
  /** Phase 8 S3: the reason under Enable (hover, focus), and *Motors not ready* while Enable isn't offered. */
  private readonly enableTip = document.getElementById('btn-enable-tip');
  private readonly motorsWhy = document.getElementById('tb-motors-why');
  private readonly openZero = byId<HTMLButtonElement>('hw-open-zero');
  private readonly speedSlider = byId<HTMLInputElement>('hw-speed-slider');
  private readonly speedValue = byId('hw-speed-value');
  private readonly banner = byId('fault-banner');
  private readonly statusBar = byId('status-bar');
  private readonly toast = byId('toast');
  private readonly calibrateButton = byId<HTMLButtonElement>('btn-calibrate');
  private hooks: HardwareShellHooks = {};
  private bannerKey = '';
  private toastTimer: ReturnType<typeof setTimeout> | null = null;
  /** Hardware was asked for while no device was connected: switch once the wizard closes with one. */
  private wantHardware = false;
  private wizardWasOpen = false;
  /** The speed cap the slider shows. */
  private shownSpeed = NaN;
  /** The STOP whose acknowledgement was last shown. */
  private shownStop: ShellState['lastStop'] = null;

  constructor(
    private readonly shell: HardwareShell,
    private readonly wizard: ConnectWizard,
  ) {
    this.modeSim.addEventListener('click', () => void this.chooseMode('simulation'));
    this.modeHw.addEventListener('click', () => void this.chooseMode('hardware'));
    this.deviceButton.addEventListener('click', () => this.wizard.open());
    this.stopButton.addEventListener('click', () => this.stop());
    this.enableButton.addEventListener('click', () => void this.toggleMotors());
    this.openZero.addEventListener('click', () => this.openZeroStep());
    this.calibrateButton.addEventListener('click', () => this.hooks.openCalibration?.());
    // `change`, not `input`: one hw.speed per choice, not one per pixel dragged.
    this.speedSlider.addEventListener('input', () => this.showSpeed(Number(this.speedSlider.value) / 100));
    this.speedSlider.addEventListener('change', () => void this.changeSpeed());

    // Space is STOP whenever a device is connected, wherever focus is (the wizard
    // too: key events bubble out of the dialog). Capture, so nothing handles it first,
    // and preventDefault on both keydown and keyup, so a focused button isn't also clicked.
    const onKey = (ev: KeyboardEvent): void => {
      if (!isSpace(ev) || !this.shell.anyDevice || isTextEntry(ev.target)) return;
      ev.preventDefault();
      ev.stopPropagation();
      if (ev.type === 'keydown' && !ev.repeat) this.stop();
    };
    window.addEventListener('keydown', onKey, { capture: true });
    window.addEventListener('keyup', onKey, { capture: true });

    // The banner pushes the side panel down instead of covering it.
    new ResizeObserver(() => {
      const h = this.banner.hidden ? 0 : this.banner.offsetHeight + 8;
      document.documentElement.style.setProperty('--banner-h', `${h}px`);
    }).observe(this.banner);

    shell.subscribe((s) => this.render(s));
    wizard.subscribe((w) => {
      if (this.wizardWasOpen && !w.open) void this.wizardClosed();
      this.wizardWasOpen = w.open;
    });
    setInterval(() => this.renderStatusBar(this.shell.state), RATE_REFRESH_MS);
    this.render(shell.state);
  }

  /** Phase 7: set (or replace) hooks; the shell redraws with them. */
  setHooks(hooks: HardwareShellHooks): void {
    this.hooks = { ...this.hooks, ...hooks };
    this.render(this.shell.state);
  }

  /** STOP, from the button or `Space`. */
  stop(): void {
    if (!this.shell.stop()) {
      this.showToast('STOP could not be sent: there is no connection to the backend.', 'danger');
    }
  }

  /** *Enable motors* / *Disable motors*. When it can't be pressed, say why. */
  private async toggleMotors(): Promise<void> {
    const view = enableButtonView(this.shell.state);
    if (view.blocked) {
      this.showToast(view.blocked, 'warn');
      return;
    }
    if (view.on) await this.shell.disable();
    else await this.shell.enable(this.hooks.confirmEnable ? (servos) => this.confirmServos(servos) : null);
  }

  /** The servo dialog (P7-T20), for every place that enables (the connect wizard too). False without one. */
  confirmServos(servos: Readonly<Record<string, number>>): Promise<boolean> {
    return this.hooks.confirmEnable ? this.hooks.confirmEnable(servos) : Promise.resolve(false);
  }

  /** The connect wizard at step ④, where each joint gets *Set zero here*. */
  private openZeroStep(): void {
    this.wizard.open();
    this.wizard.goTo('test');
  }

  private async changeSpeed(): Promise<void> {
    if (await this.shell.setSpeed(Number(this.speedSlider.value) / 100)) return;
    this.shownSpeed = NaN; // refused: put the slider back
    this.renderMotion(this.shell.state);
  }

  private showSpeed(fraction: number): void {
    const pct = speedPercent(fraction);
    this.speedValue.textContent = `${pct} %`;
    this.speedSlider.setAttribute('aria-valuetext', `${pct} percent of the joint speed limits`);
  }

  // ---- mode ----------------------------------------------------------------

  private async chooseMode(mode: Mode): Promise<void> {
    if (mode === this.shell.state.mode) {
      if (mode === 'hardware') this.wizard.open();
      return;
    }
    if (mode === 'hardware' && !this.shell.anyDevice) {
      // UI_DESIGN.md §5: switching to Hardware opens the wizard when no device is connected.
      this.wantHardware = true;
      this.wizard.open();
      return;
    }
    await this.shell.setMode(mode);
  }

  private async wizardClosed(): Promise<void> {
    if (!this.wantHardware) return;
    this.wantHardware = false;
    if (this.shell.anyDevice && this.shell.state.mode !== 'hardware') await this.shell.setMode('hardware');
  }

  // ---- rendering -----------------------------------------------------------

  private render(s: Readonly<ShellState>): void {
    const hw = s.mode === 'hardware';
    this.modeSim.setAttribute('aria-pressed', String(!hw));
    this.modeHw.setAttribute('aria-pressed', String(hw));
    this.modeSim.disabled = this.modeHw.disabled = s.busy === 'mode' || s.connection !== 'open';
    this.modeBadge.textContent = hw ? 'Hardware' : 'Simulation';
    document.documentElement.dataset['mode'] = s.mode;

    const primary = this.shell.primary;
    this.deviceLabel.textContent = primary ? deviceName(primary.device) : 'Connect a device';
    this.deviceButton.title = primary ? 'Device details, mapping and disconnect' : 'Open the connect wizard';

    // Never disabled while a device is connected (UI_DESIGN.md §5); nothing to stop otherwise.
    this.stopButton.hidden = !this.shell.anyDevice;
    this.stopButton.disabled = false;
    this.calibrateButton.hidden = !hw || !this.hooks.openCalibration;
    this.renderMotion(s);

    this.renderBanner(s);
    this.renderStatusBar(s);
    if (s.error) {
      const hint = s.error.hint ? ` ${s.error.hint}.` : '';
      this.showToast(`${s.error.message}.${hint}`.replace(/\.\./g, '.'), 'warn');
      this.shell.dismissError();
    }
    if (s.refusal) {
      this.showToast(s.refusal, 'warn');
      this.shell.dismissRefusal();
    }
    if (s.lastStop?.acked && s.lastStop !== this.shownStop) {
      this.shownStop = s.lastStop;
      const n = s.lastStop.acked.length;
      this.showToast(n ? `Stopped: ${n === 1 ? s.lastStop.acked[0] : `${n} devices`}.` : 'STOP sent.', 'info');
    }
  }

  /** Enable motors and the speed limit (Phase 3). */
  private renderMotion(s: Readonly<ShellState>): void {
    const view = enableButtonView(s);
    this.enableButton.hidden = !view.shown;
    this.enableLabel.textContent = view.label;
    this.enableButton.dataset['on'] = String(view.on);
    // aria-disabled, not disabled: the button stays focusable, so the reason is read out.
    this.enableButton.setAttribute('aria-disabled', String(view.blocked !== null));
    // Blocked: the reason shows under the button (#btn-enable-tip), so no native title on top of it.
    const title = view.blocked
      ? ''
      : view.on
        ? 'Turn the motors off: the robot stops where it is'
        : 'Turn the motors on, so the joint sliders and the IK target move the real robot';
    if (title) this.enableButton.title = title;
    else this.enableButton.removeAttribute('title');
    const reason = view.shown && !view.on ? view.blocked : null;
    if (this.enableReason.textContent !== (reason ?? '')) this.enableReason.textContent = reason ?? '';
    this.enableReason.hidden = reason === null;
    if (this.enableTip) {
      if (this.enableTip.textContent !== (view.blocked ?? '')) this.enableTip.textContent = view.blocked ?? '';
      this.enableTip.hidden = !view.shown || view.blocked === null;
    }
    if (this.motorsWhy) {
      // Hardware mode, but Enable isn't offered yet: say so, and lead to the Hardware place's checklist.
      const why = s.mode === 'hardware' && s.connection === 'open' && !view.shown;
      this.motorsWhy.hidden = !why;
      if (why) {
        const next = readiness(s, (id) => this.nameOf(id)).next;
        const label = `Motors not ready${next ? `: ${next.text}` : ''}. Open Hardware to see every step.`;
        if (this.motorsWhy.getAttribute('aria-label') !== label) {
          this.motorsWhy.setAttribute('aria-label', label);
          this.motorsWhy.title = label;
        }
      }
    }
    // Waiting for zeros (SAFETY.md rule 8): offer the way there.
    const zeros = zeroWords(zeroStatus(s.joints, s.mapping, s.devices.map((d) => d.device), s.zeroed));
    this.openZero.hidden = reason === null || zeros === null || !reason.startsWith(zeros);

    // Only when the speed changes, so a render never moves the slider under a drag.
    if (s.motion.speed !== this.shownSpeed) {
      this.shownSpeed = s.motion.speed;
      this.speedSlider.value = String(speedPercent(s.motion.speed));
      this.showSpeed(s.motion.speed);
    }
  }

  private renderBanner(s: Readonly<ShellState>): void {
    const faults = s.devices.flatMap((d) => d.faults.map((f) => ({ d, f })));
    const key = JSON.stringify([
      faults.map(({ d, f }) => [faultKey(f), f.code, f.message, d.device.control]),
      s.busy,
      s.mapping,
    ]);
    if (key === this.bannerKey) return;
    this.bannerKey = key;
    const focused = document.activeElement?.id ?? '';
    this.banner.hidden = faults.length === 0;
    this.banner.replaceChildren(...faults.map(({ d, f }) => this.faultRow(d, f, s)));
    if (focused) document.getElementById(focused)?.focus();
  }

  private faultRow(entry: DeviceEntry, f: LatchedFault, s: Readonly<ShellState>): HTMLElement {
    const where =
      f.channel === null
        ? 'the whole device'
        : `channel ${f.channel}${this.jointLabel(f.device, f.channel)}`;
    const key = faultKey(f);
    const id = `btn-clear-${key.replace(/[^a-zA-Z0-9-]/g, '_')}`;
    let action: HTMLElement;
    if (entry.device.control === 'other') {
      action = el('span', { class: 'fault-note', text: 'Clear it in the tab that controls this device.' });
    } else {
      const btn = el('button', { class: 'fault-clear', id, text: s.busy === key ? 'Clearing…' : 'Clear fault' });
      btn.type = 'button';
      btn.disabled = s.busy !== null && s.busy !== 'mode';
      btn.setAttribute('aria-label', `Clear fault ${f.code} on ${deviceName(entry.device)}, ${where}`);
      btn.addEventListener('click', () => void this.shell.clearFault(f));
      action = btn;
    }
    return el(
      'div',
      { class: 'fault-row' },
      el('span', { class: 'fault-icon' }, faultIcon()),
      el(
        'div',
        { class: 'fault-text' },
        el('p', { class: 'fault-title' }, `Fault on ${deviceName(entry.device)}, ${where}: `, faultWords(f.code)),
        el(
          'p',
          { class: 'fault-code' },
          el('code', { text: f.code }),
          f.message ? ` · ${f.message}` : '',
          ' · Motors stay off until the fault is cleared.',
        ),
      ),
      action,
    );
  }

  private nameOf(id: string): string {
    const d = this.shell.state.devices.find((e) => e.device.device === id);
    return d ? deviceName(d.device) : id;
  }

  private jointLabel(device: string, channel: number): string {
    const joint = this.shell.jointFor(device, channel);
    return joint ? ` (${joint})` : '';
  }

  private renderStatusBar(s: Readonly<ShellState>): void {
    const parts: Node[] = [];
    const hw = s.mode === 'hardware';
    parts.push(
      el('span', { class: 'sb-mode' }, el('span', { class: 'sb-dot', text: '●' }), hw ? 'Hardware' : 'Simulation'),
    );
    if (hw && s.connection === 'open') {
      parts.push(
        s.motion.enabled
          ? el('span', { id: 'sb-motors', class: 'sb-on' }, `Motors on · speed ${speedPercent(s.motion.speed)} %`)
          : el('span', { id: 'sb-motors' }, 'Motors off'),
      );
      // Encoder-only joints (ADR-0026): measured, never moved.
      if (s.motion.enabled && s.motion.measuredOnly?.length) {
        parts.push(el('span', { id: 'sb-measured' }, `Measured only (no motor): ${s.motion.measuredOnly.join(', ')}`));
      }
      if (s.stale) {
        parts.push(el('span', { id: 'sb-stale', class: 'sb-warn' }, 'Position data is late: the robot shown may be out of date'));
      }
    }
    if (s.connection !== 'open') {
      parts.push(el('span', { class: 'sb-warn', text: 'Backend disconnected, reconnecting…' }));
    } else if (s.devices.length === 0) {
      parts.push(el('span', { text: 'No device connected' }));
    } else {
      for (const d of s.devices) parts.push(...this.deviceParts(d));
    }
    const calibrated = hw ? (this.hooks.calibratedJoints?.() ?? []) : [];
    if (calibrated.length) {
      parts.push(el('span', { id: 'sb-calibrated' }, `✓ calibrated: ${calibrated.join(', ')}`));
    }
    const faults = s.devices.reduce((n, d) => n + d.faults.length, 0);
    if (s.devices.length) {
      parts.push(
        el('span', { id: 'sb-faults', class: faults ? 'sb-danger' : '' }, `${faults} fault${faults === 1 ? '' : 's'}`),
      );
    }
    const children: Node[] = [];
    parts.forEach((p, i) => {
      if (i) children.push(el('span', { class: 'sb-sep', text: '·' }));
      children.push(p);
    });
    this.statusBar.replaceChildren(...children);
  }

  private deviceParts(d: DeviceEntry): Node[] {
    const id = d.device.device;
    const link =
      d.link === null
        ? 'link …'
        : `link ${d.link}${d.rttMs !== null && d.link !== 'lost' ? ` ${d.rttMs.toFixed(0)} ms` : ''}`;
    const hz = this.shell.telemetryHz(id);
    return [
      el('span', { class: 'sb-device' }, `${deviceName(d.device)} (${CONTROL_WORDS[d.device.control]})`),
      el('span', { class: d.link && d.link !== 'ok' ? 'sb-warn' : '', id: `sb-link-${id}` }, link),
      el('span', { id: `sb-rate-${id}` }, `telemetry ${hz} Hz`),
    ];
  }

  private showToast(text: string, tone: 'info' | 'warn' | 'danger'): void {
    this.toast.textContent = text;
    this.toast.dataset['tone'] = tone;
    // A STOP that couldn't be sent is urgent; the rest can wait for a pause.
    this.toast.setAttribute('role', tone === 'danger' ? 'alert' : 'status');
    this.toast.setAttribute('aria-live', tone === 'danger' ? 'assertive' : 'polite');
    this.toast.hidden = false;
    if (this.toastTimer) clearTimeout(this.toastTimer);
    this.toastTimer = setTimeout(() => (this.toast.hidden = true), TOAST_MS);
  }
}
