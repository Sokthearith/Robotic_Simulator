/** Step ④: motors on, jog each joint, confirm or flip its direction, set zeros, finish. */
import {
  ArrowLeftRight,
  Check,
  CircleCheck,
  Crosshair,
  Eye,
  Minus,
  Plus,
  Power,
  PowerOff,
  ShieldAlert,
  TriangleAlert,
} from 'lucide';
import { zeroWords } from '../../../app/motion';
import { NO_SET_ZERO } from '../../capabilities';
import { ZERO_FIRST_HINT } from '../errors';
import { formatValue, readoutText } from '../format';
import type { TestRow, WizardState } from '../types';
import type { ConnectWizard } from '../wizard';
import { domId, errorCallout, h, icon, jointIndexIn } from './dom';

export class TestStep {
  constructor(private readonly wizard: ConnectWizard) {}

  render(s: Readonly<WizardState>): Node[] {
    const t = s.test;
    const d = s.device;
    const watching = d?.control === 'other';
    const zeros = this.wizard.zeros();
    const out: Node[] = [
      h(
        'p',
        { class: 'cw-lead' },
        zeros.total > 0
          ? 'First give each joint its zero: with the motors off, move it by hand to its zero position and press ' +
              "Set zero here. Then turn the motors on and check each motor turns the right way. Keep hands clear: each test moves a joint by 5° at slow speed."
          : "Let's check each motor turns the right way. Keep hands clear. Each test moves a joint by 5° at slow speed.",
      ),
      h(
        'div',
        { class: 'cw-callout cw-callout-warn' },
        icon(ShieldAlert),
        h(
          'p',
          {},
          'Keep a physical emergency stop (E-stop) within reach: it is recommended. ',
          h('strong', {}, 'STOP'),
          ' at the top of this window, or the ',
          h('kbd', {}, 'Space'),
          ' key, always stops every motor.',
        ),
      ),
    ];
    if (watching) {
      out.push(
        h(
          'div',
          { class: 'cw-callout cw-callout-info' },
          icon(Eye),
          h('p', {}, 'Watching only: another window or tab controls this board, so testing happens there.'),
        ),
      );
    }
    if (t.rows.length === 0) {
      out.push(
        h(
          'p',
          { class: 'cw-empty' },
          s.joints.length === 0
            ? 'Load a robot, map its joints to channels, then test them here.'
            : 'No joints are mapped yet. Go back to map them to channels, then test them here.',
        ),
      );
      return out;
    }
    out.push(this.motorsCard(s, watching));
    if (t.notice) {
      out.push(h('div', { class: 'cw-callout cw-callout-info', role: 'status' }, icon(PowerOff), h('p', {}, t.notice)));
    }
    if (t.error) out.push(errorCallout(t.error));
    out.push(
      h(
        'section',
        { class: 'cw-section', 'aria-labelledby': 'cw-joints-title' },
        h('h3', { id: 'cw-joints-title' }, 'Test each joint'),
        ...t.rows.map((row) => this.jogRow(s, row, watching)),
      ),
    );
    const left = t.rows.filter((r) => !r.checked).length;
    if (t.confirmSkip) {
      out.push(
        h(
          'div',
          { class: 'cw-callout cw-callout-warn', role: 'alert' },
          icon(TriangleAlert),
          h(
            'div',
            { class: 'cw-grow' },
            h('p', {}, h('strong', {}, 'Enable without testing?')),
            h(
              'p',
              {},
              `${left === 1 ? 'One joint is' : `${left} joints are`} not checked. A motor that turns the wrong way ` +
                'moves the robot away from where the screen shows it, and it can hit something.',
            ),
            h(
              'div',
              { class: 'cw-actions' },
              h(
                'button',
                {
                  id: 'cw-skip-cancel',
                  type: 'button',
                  class: 'cw-button',
                  disabled: t.busy !== null,
                  onclick: () => this.wizard.cancelSkip(),
                },
                'Keep testing',
              ),
              h(
                'button',
                {
                  id: 'cw-skip-confirm',
                  type: 'button',
                  class: 'cw-button cw-button-danger',
                  disabled: t.busy !== null || watching || (!t.enabled && zeros.pending.length > 0),
                  'aria-describedby': !t.enabled && zeros.pending.length > 0 ? 'cw-motors-reason' : null,
                  onclick: () => void this.wizard.finish(),
                },
                icon(Power),
                'Enable without testing',
              ),
            ),
          ),
        ),
      );
    } else if (left > 0) {
      out.push(
        h(
          'p',
          { class: 'cw-small' },
          `Enable motors unlocks when every joint is checked (${t.rows.length - left} of ${t.rows.length} so far).`,
        ),
      );
    }
    return out;
  }

  private motorsCard(s: Readonly<WizardState>, watching: boolean): HTMLElement {
    const t = s.test;
    const on = t.enabled;
    const busy = t.busy !== null || s.busy !== null;
    // The motors wait until every joint has its zero (SAFETY.md rule 8).
    const waiting = on ? null : zeroWords(this.wizard.zeros());
    const label =
      t.busy === 'motors-on'
        ? 'Turning on…'
        : t.busy === 'motors-off'
          ? 'Turning off…'
          : on
            ? 'Turn motors off'
            : 'Turn on motors for testing';
    return h(
      'section',
      { class: `cw-card cw-motors${on ? ' cw-motors-on' : ''}`, 'aria-labelledby': 'cw-motors-title' },
      h('span', { class: 'cw-motors-icon' }, icon(on ? Power : PowerOff, 20)),
      h(
        'div',
        { class: 'cw-grow' },
        h('h3', { id: 'cw-motors-title', class: 'cw-motors-title' }, on ? 'Motors on' : 'Motors off'),
        h(
          'p',
          { class: 'cw-small' },
          on
            ? 'Slow speed (25 %). Jog a joint below, and watch the real robot.'
            : t.mode === 'hardware'
              ? 'Nothing moves until you turn them on.'
              : 'Nothing moves until you turn them on. This also switches the app to Hardware mode.',
        ),
        waiting &&
          h(
            'p',
            { id: 'cw-motors-reason', class: 'cw-small cw-motors-reason' },
            h('strong', {}, waiting),
            ` ${ZERO_FIRST_HINT}`,
          ),
      ),
      h(
        'button',
        {
          id: 'cw-motors',
          type: 'button',
          class: on ? 'cw-button' : 'cw-button cw-button-primary',
          disabled: busy || watching || waiting !== null,
          'aria-describedby': waiting ? 'cw-motors-reason' : null,
          'aria-busy': t.busy === 'motors-on' || t.busy === 'motors-off' ? 'true' : null,
          onclick: () => void (on ? this.wizard.motorsOff() : this.wizard.motorsOn()),
        },
        t.busy === 'motors-on' || t.busy === 'motors-off'
          ? h('span', { class: 'cw-spinner', 'aria-hidden': 'true' })
          : icon(on ? PowerOff : Power),
        label,
      ),
    );
  }

  private jogRow(s: Readonly<WizardState>, row: TestRow, watching: boolean): HTMLElement {
    const t = s.test;
    const id = domId(row.joint);
    const busy = t.busy !== null || s.busy !== null || watching;
    const step = row.prismatic ? '5 mm' : '5°';
    const live = readoutText(row, t.measured?.[jointIndexIn(s, row.joint)]);
    const jog = row.jog;
    const moving = jog !== null && !jog.settled;
    const jogButton = (sign: 1 | -1): HTMLElement =>
      h(
        'button',
        {
          id: `cw-jog-${sign > 0 ? 'plus' : 'minus'}-${id}`,
          type: 'button',
          class: 'cw-button cw-jog-button',
          disabled: busy || !t.enabled,
          title: t.enabled ? null : 'Turn the motors on first',
          'aria-label': `Jog ${row.label} by ${sign > 0 ? '+' : '−'}${step}`,
          onclick: () => void this.wizard.jog(row.joint, sign),
        },
        icon(sign > 0 ? Plus : Minus, 16),
        step,
      );
    const value = (text: string, ddId: string): HTMLElement => h('dd', { id: ddId, class: 'cw-mono' }, text);
    const readout = h(
      'dl',
      { class: 'cw-readout' },
      h('div', {}, h('dt', {}, 'Now'), value(live.now, `cw-jog-now-${id}`)),
      h('div', {}, h('dt', {}, 'Before'), value(jog ? formatValue(jog.before, row.unit) : '—', `cw-jog-before-${id}`)),
      h('div', {}, h('dt', {}, 'Change'), value(live.change, `cw-jog-change-${id}`)),
    );
    return h(
      'article',
      {
        id: `cw-row-${id}`,
        class: `cw-card cw-jog${row.checked ? ' cw-jog-checked' : ''}${row.error ? ' cw-jog-error' : ''}`,
        'aria-labelledby': `cw-row-title-${id}`,
      },
      h(
        'div',
        { class: 'cw-jog-head' },
        h(
          'h4',
          { id: `cw-row-title-${id}`, class: 'cw-jog-title' },
          row.label,
          row.label !== row.joint && h('span', { class: 'cw-mono cw-small' }, row.joint),
        ),
        row.direction === -1 && h('span', { class: 'cw-badge' }, 'reversed'),
        h('span', { class: 'cw-spacer' }),
        this.wizard.canSetZero(row.joint) &&
          (this.wizard.isZeroed(row.joint)
            ? h('span', { class: 'cw-badge cw-badge-you', id: `cw-zeroed-${id}` }, icon(Crosshair, 14), 'Zero set')
            : h('span', { class: 'cw-badge', id: `cw-zeroed-${id}` }, 'Zero not set')),
        row.checked
          ? h('span', { class: 'cw-badge cw-badge-you', id: `cw-checked-${id}` }, icon(CircleCheck, 14), 'Checked')
          : h('span', { class: 'cw-badge' }, 'Not checked yet'),
      ),
      h(
        'div',
        { class: 'cw-jog-main' },
        h(
          'div',
          { class: 'cw-jog-buttons', role: 'group', 'aria-label': `Jog ${row.label}` },
          jogButton(-1),
          jogButton(1),
        ),
        readout,
        moving &&
          h(
            'span',
            { class: 'cw-small cw-moving' },
            h('span', { class: 'cw-spinner', 'aria-hidden': 'true' }),
            'Moving…',
          ),
      ),
      jog?.settled &&
        !row.checked &&
        h(
          'div',
          { class: 'cw-question', role: 'group', 'aria-labelledby': `cw-q-${id}` },
          h(
            'div',
            { class: 'cw-grow' },
            h('p', { id: `cw-q-${id}` }, h('strong', {}, 'Did it move the right way?')),
            h(
              'p',
              { class: 'cw-small' },
              `A + jog should turn it the same way the robot on screen turns when the ${row.label} value goes up.`,
            ),
          ),
          h(
            'button',
            {
              id: `cw-yes-${id}`,
              type: 'button',
              class: 'cw-button',
              disabled: busy,
              onclick: () => this.wizard.confirm(row.joint),
            },
            icon(Check),
            'Yes',
          ),
          h(
            'button',
            {
              id: `cw-no-${id}`,
              type: 'button',
              class: 'cw-button',
              disabled: busy,
              onclick: () => void this.wizard.flip(row.joint),
            },
            icon(ArrowLeftRight),
            t.busy === 'flip' ? 'Flipping…' : 'No, flip it',
          ),
        ),
      row.note && h('p', { class: 'cw-small cw-jog-note' }, icon(CircleCheck, 14), row.note),
      row.error &&
        errorCallout(
          row.error,
          row.zeroNeedsOff &&
            h(
              'button',
              {
                id: `cw-zero-off-${id}`,
                type: 'button',
                class: 'cw-button cw-button-small',
                disabled: busy,
                onclick: () => void this.wizard.motorsOff(),
              },
              icon(PowerOff, 16),
              'Turn motors off',
            ),
        ),
      // A board without `set_zero` gets no button, and the reason instead (CAPABILITIES `features`).
      !this.wizard.canSetZero(row.joint)
        ? h(
            'div',
            { class: 'cw-jog-zero' },
            h('p', { id: `cw-zero-none-${id}`, class: 'cw-small cw-muted' }, NO_SET_ZERO),
          )
        : h(
            'div',
            { class: 'cw-jog-zero' },
            h(
              'button',
              {
                id: `cw-zero-${id}`,
                type: 'button',
                class: 'cw-button cw-button-small',
                disabled: busy,
                'aria-describedby': `cw-zero-help-${id}`,
                onclick: () => void this.wizard.setZero(row.joint),
              },
              icon(Crosshair, 16),
              t.busy === 'zero' ? 'Setting zero…' : 'Set zero here',
            ),
            h(
              'span',
              { id: `cw-zero-help-${id}`, class: 'cw-small' },
              `Move the joint by hand to where it should read ${formatValue(0, row.unit)}, then press this. Only with the motors off.`,
            ),
          ),
    );
  }
}
