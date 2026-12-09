/**
 * "Can the motors be enabled?" in words (Phase 8 S3, UI_DESIGN.md §5–§6).
 *
 * *Enable motors* lives in the top bar and is hidden or `aria-disabled` until
 * everything it needs is in place (`app/motion.ts` `enableButtonView`, the
 * backend's checks, SAFETY.md rules 1, 4, 8 and 10). This turns the same
 * state into a short checklist, so a beginner sees what is missing and the
 * next action on every place that can enable: the Hardware place shows the
 * list, the Lab place and the top bar the first open step.
 *
 * `readiness` is pure (unit-tested in `tests/unit/readiness.test.ts`); it
 * adds no rule of its own: when every item is done, `enableButtonView`
 * offers Enable motors and nothing blocks it. It names no board (CLAUDE.md).
 */
import { CircleAlert, CircleCheck, CircleDashed, Power, createElement, type IconNode } from 'lucide';
import type { ShellState } from '../app/hardware';
import { blockingFaults, enableButtonView, speedPercent, unmappedJoints, zeroStatus } from '../app/motion';

/** done: in place; todo: missing, the next action is ours; wait: can't be checked until an earlier step is done. */
export type ReadyState = 'done' | 'todo' | 'wait';

/** What a step's button does; null: no button (the banner or the note below has it). */
export type ReadyAction = 'connect' | 'hardware' | 'map' | null;

export interface ReadyItem {
  key: 'backend' | 'device' | 'mode' | 'mapped' | 'control' | 'faults' | 'zeros';
  state: ReadyState;
  text: string;
  action: ReadyAction;
  actionLabel: string;
}

export interface Readiness {
  /** on: motors on; ready: Enable motors can be pressed; off: a step is missing. */
  motors: 'on' | 'ready' | 'off';
  headline: string;
  items: ReadyItem[];
  /** The first item still to do, if any. */
  next: ReadyItem | null;
}

const plural = (n: number, word: string): string => `${n} ${word}${n === 1 ? '' : 's'}`;

function list(names: readonly string[]): string {
  if (names.length <= 1) return names.join('');
  return `${names.slice(0, -1).join(', ')} and ${names[names.length - 1]}`;
}

function item(key: ReadyItem['key'], state: ReadyState, text: string, action: ReadyAction = null, actionLabel = ''): ReadyItem {
  return { key, state, text, action, actionLabel };
}

/** The steps before *Enable motors*, in the order a beginner does them. */
export function readiness(s: Readonly<ShellState>, deviceName: (id: string) => string = (id) => id): Readiness {
  const items: ReadyItem[] = [];
  const open = s.connection === 'open';
  if (!open) items.push(item('backend', 'todo', 'The backend is not connected: reconnecting…'));
  const devices = s.devices.map((d) => d.device);
  const any = devices.length > 0;

  items.push(
    any
      ? item('device', 'done', `Device connected: ${list(devices.map((d) => deviceName(d.device)))}`)
      : item('device', 'todo', 'Connect a device (USB or network)', 'connect', 'Connect a device'),
  );
  items.push(
    s.mode === 'hardware'
      ? item('mode', 'done', 'Hardware mode is on')
      : item('mode', any ? 'todo' : 'wait', 'Switch to Hardware mode', any ? 'hardware' : null, 'Switch to Hardware'),
  );
  const unmapped = unmappedJoints(s);
  if (s.joints.length === 0) items.push(item('mapped', 'wait', 'Load a robot to map its joints'));
  else if (unmapped.length === 0) items.push(item('mapped', 'done', `${plural(s.joints.length, 'joint')} mapped to channels`));
  else
    items.push(
      item('mapped', any ? 'todo' : 'wait', `Map ${list(unmapped)} to a channel`, any ? 'map' : null, 'Map joints'),
    );

  const mappedDevices = new Set(s.mapping.map((m) => m.device));
  const others = s.devices.filter((d) => mappedDevices.has(d.device.device) && d.device.control !== 'you');
  items.push(
    !any || mappedDevices.size === 0
      ? item('control', 'wait', 'This tab controls the device')
      : others.length
        ? item('control', 'todo', 'Another tab controls this device: enable the motors there')
        : item('control', 'done', 'This tab controls the device'),
  );
  const faults = blockingFaults(s).length;
  items.push(
    !any
      ? item('faults', 'wait', 'No faults latched')
      : faults
        ? item('faults', 'todo', `${plural(faults, 'fault')} latched: clear ${faults === 1 ? 'it' : 'them'} in the red banner`)
        : item('faults', 'done', 'No faults latched'),
  );
  const zeros = zeroStatus(s.joints, s.mapping, devices, s.zeroed);
  items.push(
    !any || unmapped.length > 0
      ? item('zeros', 'wait', 'Set zero on every joint')
      : zeros.pending.length
        ? item('zeros', 'todo', `Set zero on every joint (${zeros.total - zeros.pending.length} of ${zeros.total} done)`)
        : item('zeros', 'done', zeros.total ? 'Zero set on every joint' : 'No zero to set (the device has no Set zero)'),
  );

  const next = items.find((i) => i.state === 'todo') ?? items.find((i) => i.state === 'wait') ?? null;
  const view = enableButtonView(s);
  if (s.motion.enabled) {
    return { motors: 'on', headline: `Motors on · speed ${speedPercent(s.motion.speed)} %`, items, next: null };
  }
  if (!next && view.shown && view.blocked === null) {
    return { motors: 'ready', headline: 'Ready: press Enable motors in the top bar', items, next: null };
  }
  const left = items.filter((i) => i.state !== 'done').length;
  return {
    motors: 'off',
    headline: left ? `Motors off · ${plural(left, 'step')} before they can move` : 'Motors off',
    items,
    next,
  };
}

// ---- the view ----------------------------------------------------------------

const ICON: Record<ReadyState, IconNode> = { done: CircleCheck, todo: CircleAlert, wait: CircleDashed };
/** Steps the hardware note (`#hw-motion-note`) explains whenever Enable is offered but blocked. */
const NOTE_SAYS = new Set<ReadyItem['key']>(['zeros', 'faults', 'control']);
const STATE_WORD: Record<ReadyState, string> = { done: 'Done', todo: 'To do', wait: 'Later' };

function icon(node: IconNode, cls: string): SVGElement {
  const svg = createElement(node);
  svg.setAttribute('aria-hidden', 'true');
  svg.setAttribute('class', `icon ${cls}`);
  return svg;
}

export interface ReadinessActions {
  connect(): void;
  hardware(): void;
  map(): void;
}

/**
 * The checklist (`compact`: the headline and the next step only). Ids carry
 * `prefix`, so the Hardware and Lab places can each have one.
 */
export class ReadinessView {
  readonly el: HTMLElement;
  private readonly head: HTMLElement;
  private readonly headText: HTMLElement;
  private readonly body: HTMLElement;
  private key = '';
  private more: HTMLAnchorElement | null = null;

  constructor(
    private readonly prefix: string,
    private readonly actions: ReadinessActions,
    private readonly compact = false,
  ) {
    this.headText = document.createElement('span');
    this.headText.id = `${prefix}-headline`;
    this.head = document.createElement('p');
    this.head.className = 'ready-head';
    this.head.append(icon(Power, 'ready-power'), this.headText);
    this.body = document.createElement(compact ? 'div' : 'ul');
    this.body.className = compact ? 'ready-next' : 'ready-list';
    if (!compact) this.body.setAttribute('aria-label', 'Before the motors can move');
    this.el = document.createElement('div');
    this.el.id = prefix;
    this.el.className = 'ready';
    this.el.append(this.head, this.body);
  }

  render(r: Readiness): void {
    const key = JSON.stringify(r);
    if (key === this.key) return; // in place: a focused button keeps its focus
    this.key = key;
    const focused = document.activeElement?.id ?? '';
    this.el.dataset['motors'] = r.motors;
    this.headText.textContent = r.headline;
    if (this.compact) {
      const n = r.next && !NOTE_SAYS.has(r.next.key) ? r.next : null;
      this.body.replaceChildren();
      this.body.hidden = r.motors !== 'off' || n === null;
      // Zeros, faults and control are what the hardware note under this explains, with its own button.
      if (n) {
        const p = document.createElement('p');
        p.className = 'ready-item';
        p.dataset['state'] = n.state;
        p.append(icon(ICON[n.state], 'ready-icon'), this.words(n, true));
        const b = this.button(n);
        if (b) p.append(b);
        this.body.append(p);
      }
      this.more ??= this.moreLink();
      this.more.hidden = r.motors !== 'off';
    } else {
      this.body.replaceChildren(
        ...r.items.map((i) => {
          const li = document.createElement('li');
          li.className = 'ready-item';
          li.id = `${this.prefix}-${i.key}`;
          li.dataset['state'] = i.state;
          li.append(icon(ICON[i.state], 'ready-icon'), this.words(i, false));
          const b = this.button(i);
          if (b) li.append(b);
          return li;
        }),
      );
    }
    if (focused) document.getElementById(focused)?.focus();
  }

  /** Compact: a quiet link to the full list, at the end of the headline. */
  private moreLink(): HTMLAnchorElement {
    const a = document.createElement('a');
    a.id = `${this.prefix}-more`;
    a.href = '#/hardware';
    a.className = 'ready-more';
    a.textContent = 'See all steps';
    this.head.append(a);
    return a;
  }

  private words(i: ReadyItem, lead: boolean): HTMLElement {
    const span = document.createElement('span');
    span.className = 'ready-text';
    const sr = document.createElement('span');
    sr.className = 'sr-only';
    sr.textContent = lead ? 'Next step: ' : `${STATE_WORD[i.state]}: `;
    span.append(sr, i.text);
    return span;
  }

  private button(i: ReadyItem): HTMLButtonElement | null {
    if (i.state !== 'todo' || i.action === null) return null;
    const b = document.createElement('button');
    b.type = 'button';
    b.id = `${this.prefix}-do-${i.key}`;
    b.className = 'btn ready-do';
    b.textContent = i.actionLabel;
    const act = i.action;
    b.addEventListener('click', () => this.actions[act]());
    return b;
  }
}
