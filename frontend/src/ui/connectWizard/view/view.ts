/**
 * `ConnectWizardView`: the modal dialog. This file is the frame (header,
 * stepper, alerts, footer), the rebuild-or-update-in-place rule and focus
 * keeping; each step's body is its own file.
 */
import {
  ChevronLeft,
  ChevronRight,
  CircleAlert,
  CircleCheck,
  Cpu,
  type IconNode,
  OctagonX,
  Power,
  Unplug,
  X,
} from 'lucide';
import { deviceName } from '../device';
import { readoutText } from '../format';
import { STEPS, type WizardState } from '../types';
import type { ConnectWizard } from '../wizard';
import { Disclosures, domId, h, icon, jointIndexIn, rttText, setText } from './dom';
import { identifyStep } from './identifyStep';
import { MapStep } from './mapStep';
import { PortStep } from './portStep';
import { TestStep } from './testStep';

/** The wizard as a modal dialog. Call `wizard.open()` to show it. */
export class ConnectWizardView {
  readonly dialog: HTMLDialogElement;
  private frame = 0;
  /** The last control that had focus: a button that was disabled while busy gets it back. */
  private lastFocus = '';
  /** Which <details> are open, so a re-render keeps them open. */
  private readonly disclosures = new Disclosures();
  private readonly port: PortStep;
  private readonly map: MapStep;
  private readonly test: TestStep;
  /** Step ④'s results for screen readers. It is never redrawn, so each new text is read once. */
  private readonly live = h('p', { id: 'cw-live', class: 'cw-sr', role: 'status', 'aria-live': 'polite' });
  private shownConfirmSkip = false;
  private shownNetNotice = false;
  /** What the dialog was last built from (`structure`): the same again means nothing to rebuild. */
  private drawn = '';

  constructor(
    private readonly wizard: ConnectWizard,
    parent: HTMLElement = document.body,
  ) {
    this.port = new PortStep(wizard, this.disclosures);
    this.map = new MapStep(wizard);
    this.test = new TestStep(wizard);
    this.dialog = h('dialog', { class: 'cw', 'aria-labelledby': 'cw-title' });
    // Esc closes the wizard; the device stays connected.
    this.dialog.addEventListener('cancel', (ev) => {
      ev.preventDefault();
      wizard.close();
    });
    this.dialog.addEventListener('focusin', (ev) => {
      if (ev.target instanceof HTMLElement && ev.target.id) this.lastFocus = ev.target.id;
    });
    this.dialog.addEventListener(
      'toggle',
      (ev) => {
        const d = ev.target;
        if (!(d instanceof HTMLDetailsElement) || !d.id) return;
        if (d.open) this.disclosures.open.add(d.id);
        else this.disclosures.open.delete(d.id);
      },
      true, // toggle doesn't bubble
    );
    this.dialog.append(this.live);
    parent.append(this.dialog);
    wizard.subscribe(() => this.schedule());
    this.render();
  }

  /** One render per frame. Focus has moved by then (e.g. Tab after a change), so it is kept. */
  private schedule(): void {
    if (this.frame) return;
    this.frame = requestAnimationFrame(() => {
      this.frame = 0;
      this.render();
    });
  }

  /**
   * Rebuild the dialog when something it shows has changed. Telemetry alone (the
   * 30 Hz `state` stream, the 1 Hz `hw.status`) never rebuilds it: step ④'s live
   * numbers are updated in place, so buttons, focus and clicks survive.
   */
  render(): void {
    const s = this.wizard.state;
    const structure = this.structure(s);
    if (structure === this.drawn && this.dialog.open === s.open) {
      this.updateLive(s);
      return;
    }
    this.drawn = structure;
    const active = document.activeElement;
    const inside = active instanceof HTMLElement && this.dialog.contains(active) && active !== this.dialog;
    const focusId = inside ? active.id : this.lastFocus;
    // A rebuild while typing (an edit dropped a stale choice) keeps the caret where it was.
    const caret =
      inside && active instanceof HTMLInputElement && typeof active.selectionStart === 'number'
        ? [active.selectionStart, active.selectionEnd ?? active.selectionStart]
        : null;

    for (const child of [...this.dialog.childNodes]) if (child !== this.live) child.remove();
    this.live.before(this.header(s), this.stepper(s), this.alerts(s), this.body(s), this.footer(s));
    this.dialog.setAttribute('aria-busy', String(s.busy !== null || s.test.busy !== null));
    this.updateLive(s);

    if (s.open && !this.dialog.open) this.dialog.showModal();
    if (!s.open && this.dialog.open) this.dialog.close();
    if (!this.dialog.open) return;
    // Skip tests: the warning gets focus on its safe choice.
    const skipShown = s.step === 'test' && s.test.confirmSkip && !this.shownConfirmSkip;
    this.shownConfirmSkip = s.step === 'test' && s.test.confirmSkip;
    const noticeShown = s.netNotice && !this.shownNetNotice;
    this.shownNetNotice = s.netNotice;
    // The network notice: focus on its safe choice too, so a second Enter doesn't connect unread.
    const wanted = skipShown ? 'cw-skip-cancel' : noticeShown ? 'cw-net-cancel' : focusId;
    const found = wanted ? document.getElementById(wanted) : null;
    const target = found && this.dialog.contains(found) ? found : this.fallbackFocus(wanted, s);
    if (target && this.dialog.contains(target) && !target.matches(':disabled')) {
      target.focus();
      if (caret && target.id === focusId && target instanceof HTMLInputElement && target.setSelectionRange)
        target.setSelectionRange(caret[0]!, caret[1]!);
    } else if (!this.dialog.contains(document.activeElement) || document.activeElement === this.dialog) {
      // The focused control is gone (e.g. a new step): start at the primary action.
      const next = document.getElementById('cw-next');
      if (next && !next.matches(':disabled')) next.focus();
    }
  }

  /**
   * Everything the dialog is built from, except what `updateLive` changes in place: the
   * measured positions (step ④'s Now and Change), the link's round trip (step ②) and
   * the screen-reader text. The link counts only on the step that shows it.
   */
  private structure(s: Readonly<WizardState>): string {
    return JSON.stringify({
      ...s,
      link: s.step === 'identify' ? (s.link?.link ?? 'checking') : null,
      test: { ...s.test, measured: null, announce: '' },
      ...this.port.structure(),
    });
  }

  /** What changes without a rebuild, where the text differs: the live numbers and the announcement. */
  private updateLive(s: Readonly<WizardState>): void {
    const announce = s.step === 'test' ? s.test.announce : '';
    if (this.live.textContent !== announce) this.live.textContent = announce;
    if (s.step === 'identify') setText(this.dialog.querySelector('#cw-link-rtt'), rttText(s.link));
    if (s.step !== 'test') return;
    for (const row of s.test.rows) {
      const id = domId(row.joint);
      const { now, change } = readoutText(row, s.test.measured?.[jointIndexIn(s, row.joint)]);
      setText(this.dialog.querySelector(`#cw-jog-now-${id}`), now);
      setText(this.dialog.querySelector(`#cw-jog-change-${id}`), change);
    }
  }

  /** Where focus goes when the focused control went away, so keyboard users keep their place in step ④. */
  private fallbackFocus(id: string, s: Readonly<WizardState>): HTMLElement | null {
    const byId = (x: string): HTMLElement | null => document.getElementById(x);
    const m = /^cw-(yes|no|zero-off)-(.+)$/.exec(id);
    if (m) {
      const [, kind, row] = m;
      if (kind === 'no') return byId('cw-motors'); // flipped: the motors are off, turn them on again
      if (kind === 'zero-off') return byId(`cw-zero-${row}`); // motors off: now set the zero
      const next = s.test.rows.find((r) => !r.checked);
      return next ? byId(`cw-jog-plus-${domId(next.joint)}`) : byId('cw-next');
    }
    if (id === 'cw-skip-cancel' || id === 'cw-skip-confirm') return byId('cw-skip');
    if (id === 'cw-skip') return byId('cw-skip-cancel');
    return null;
  }

  // ---- frame -------------------------------------------------------------

  private header(s: Readonly<WizardState>): HTMLElement {
    const connected = s.devices.length > 0;
    return h(
      'header',
      { class: 'cw-header' },
      h('span', { class: 'cw-header-icon' }, icon(Cpu, 20)),
      h('h2', { id: 'cw-title' }, 'Connect hardware'),
      connected &&
        h(
          'button',
          {
            id: 'cw-stop',
            type: 'button',
            class: 'cw-stop',
            'aria-keyshortcuts': 'Space',
            title: 'Stop every motor now (Space)',
            onclick: () => this.wizard.stop(),
          },
          icon(OctagonX, 20),
          'STOP',
        ),
      h(
        'button',
        {
          id: 'cw-close',
          type: 'button',
          class: 'cw-icon-button',
          'aria-label': 'Close',
          onclick: () => this.wizard.close(),
        },
        icon(X, 20),
      ),
    );
  }

  private stepper(s: Readonly<WizardState>): HTMLElement {
    const current = STEPS.findIndex((st) => st.id === s.step);
    return h(
      'nav',
      { class: 'cw-stepper', 'aria-label': 'Progress' },
      h('p', { class: 'cw-sr' }, `Step ${current + 1} of ${STEPS.length}: ${STEPS[current]?.title ?? ''}`),
      h(
        'ol',
        {},
        ...STEPS.map((st, i) => {
          const state = i < current ? 'done' : i === current ? 'current' : 'todo';
          const reachable = i !== current && this.wizard.canGoTo(st.id) && s.busy === null && i < current;
          const content = [
            h(
              'span',
              { class: 'cw-step-dot', 'aria-hidden': 'true' },
              state === 'done' ? icon(CircleCheck, 16) : String(i + 1),
            ),
            h('span', { class: 'cw-step-title' }, st.title),
          ];
          return h(
            'li',
            {
              class: `cw-step cw-step-${state}`,
              'aria-current': state === 'current' ? 'step' : null,
            },
            reachable
              ? h(
                  'button',
                  {
                    id: `cw-goto-${st.id}`,
                    type: 'button',
                    onclick: () => this.wizard.goTo(st.id),
                  },
                  ...content,
                )
              : h('span', {}, ...content),
          );
        }),
      ),
    );
  }

  private alerts(s: Readonly<WizardState>): HTMLElement {
    return h(
      'div',
      { class: 'cw-alerts' },
      s.notice && h('div', { class: 'cw-callout cw-callout-info', role: 'status' }, icon(Unplug), h('p', {}, s.notice)),
      s.error &&
        h(
          'div',
          { class: 'cw-callout cw-callout-danger', role: 'alert' },
          icon(CircleAlert),
          h(
            'div',
            {},
            h('p', {}, s.error.message),
            s.error.hint && h('p', { class: 'cw-muted' }, s.error.hint),
            h('p', { class: 'cw-code' }, s.error.code),
          ),
        ),
    );
  }

  private body(s: Readonly<WizardState>): HTMLElement {
    const main = h('div', { class: 'cw-body' });
    switch (s.step) {
      case 'port':
        main.append(...this.port.render(s));
        break;
      case 'identify':
        main.append(...identifyStep(s));
        break;
      case 'map':
        main.append(...this.map.render(s));
        break;
      case 'test':
        main.append(...this.test.render(s));
        break;
    }
    return main;
  }

  private footer(s: Readonly<WizardState>): HTMLElement {
    const busyLabel = {
      ports: 'Looking for ports…',
      connecting: 'Connecting…',
      mapping: 'Saving…',
      disconnecting: 'Disconnecting…',
    } as const;
    let primary: string;
    let enabled = s.busy === null && s.test.busy === null;
    let primaryIcon: IconNode | null = ChevronRight;
    // In ④ "Done" is not the main thing to do (testing is), so it is a plain button until "Enable motors".
    const plain = s.step === 'test' && !this.wizard.allChecked();
    switch (s.step) {
      case 'port':
        if (s.device && s.choice === null) primary = `Continue with ${deviceName(s.device)}`;
        else {
          primary = 'Connect';
          enabled &&= s.choice !== null && !s.netNotice;
        }
        break;
      case 'identify':
        primary = this.wizard.canGoTo('map') ? 'Next: map joints' : 'Next';
        break;
      case 'map':
        primary = 'Save mapping';
        break;
      case 'test':
        // Every joint checked: finish by enabling. Before that, Done closes with the motors off.
        if (this.wizard.allChecked()) {
          primary = s.test.busy === 'finish' ? 'Enabling…' : 'Enable motors';
          primaryIcon = Power;
        } else {
          primary = s.test.enabled ? 'Done, motors off' : 'Done';
          primaryIcon = null;
        }
        enabled &&= s.device?.control !== 'other' || !this.wizard.allChecked();
        // Every joint needs its zero before the motors go on (SAFETY.md rule 8).
        if (this.wizard.allChecked() && !s.test.enabled) enabled &&= this.wizard.zeros().pending.length === 0;
    }
    const label = s.busy && s.busy !== 'ports' ? busyLabel[s.busy] : primary;
    const spinning = (s.busy !== null && s.busy !== 'ports') || s.test.busy === 'finish';
    const skip =
      s.step === 'test' &&
      s.test.rows.length > 0 &&
      !this.wizard.allChecked() &&
      !s.test.confirmSkip &&
      s.device?.control !== 'other';
    return h(
      'footer',
      { class: 'cw-footer' },
      s.step !== 'port' &&
        h(
          'button',
          {
            id: 'cw-back',
            type: 'button',
            class: 'cw-button',
            disabled: s.busy !== null || s.test.busy !== null,
            onclick: () => this.wizard.back(),
          },
          icon(ChevronLeft),
          'Back',
        ),
      h('span', { class: 'cw-spacer' }),
      skip &&
        h(
          'button',
          {
            id: 'cw-skip',
            type: 'button',
            class: 'cw-button',
            disabled: s.test.busy !== null,
            onclick: () => this.wizard.skipTests(),
          },
          'Skip tests',
        ),
      s.step === 'identify' &&
        s.device?.control !== 'other' &&
        h(
          'button',
          {
            id: 'cw-disconnect',
            type: 'button',
            class: 'cw-button',
            disabled: s.busy !== null,
            onclick: () => void this.wizard.disconnect(),
          },
          icon(Unplug),
          'Disconnect',
        ),
      h(
        'button',
        {
          id: 'cw-next',
          type: 'button',
          class: plain ? 'cw-button' : 'cw-button cw-button-primary',
          disabled: !enabled,
          'aria-busy': spinning ? 'true' : null,
          onclick: () => void this.wizard.next(),
        },
        spinning ? h('span', { class: 'cw-spinner', 'aria-hidden': 'true' }) : null,
        !spinning && primaryIcon === Power ? icon(Power) : null,
        label,
        !spinning && primaryIcon === ChevronRight ? icon(ChevronRight) : null,
      ),
    );
  }
}
