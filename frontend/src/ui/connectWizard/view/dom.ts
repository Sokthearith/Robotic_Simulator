/** The wizard view's element builder and the small parts its steps share. */
import { CircleAlert, CircleCheck, Eye, type IconNode, createElement } from 'lucide';
import type { HwDevice, HwStatus } from '../../../api/messages';
import { featureWords, listWords } from '../../capabilities';
import type { WizardError, WizardState } from '../types';

type Child = Node | string | null | false | undefined;
type Attrs = Record<string, string | number | boolean | null | undefined | ((ev: Event) => void)>;

/** A tiny element builder: `on*` attributes become listeners, `false`/`null` are left out. */
export function h<K extends keyof HTMLElementTagNameMap>(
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

export function icon(node: IconNode, size = 18): SVGElement {
  const svg = createElement(node);
  svg.setAttribute('width', String(size));
  svg.setAttribute('height', String(size));
  svg.setAttribute('aria-hidden', 'true');
  svg.classList.add('cw-icon');
  return svg;
}

/** The device's optional features, for the facts list: `set zero here and PID tuning`, `nothing extra`. */
export function featureList(caps: NonNullable<HwDevice['capabilities']>): string {
  const words = featureWords(caps);
  return words.length ? listWords(words) : 'nothing extra';
}

/** An id-safe form of a joint name. */
export function domId(name: string): string {
  return name.replace(/[^A-Za-z0-9_-]/g, '_');
}

export function errorCallout(e: WizardError, action?: Child): HTMLElement {
  return h(
    'div',
    { class: 'cw-callout cw-callout-danger', role: 'alert' },
    icon(CircleAlert),
    h(
      'div',
      { class: 'cw-grow' },
      h('p', {}, e.message),
      e.hint && h('p', { class: 'cw-muted' }, e.hint),
      e.details &&
        e.details.length > 0 &&
        h('ul', { class: 'cw-small cw-details-list' }, ...e.details.map((x) => h('li', {}, x))),
      h('p', { class: 'cw-code' }, e.code),
      action && h('div', { class: 'cw-actions' }, action),
    ),
  );
}

export function fact(term: string, value: string, mono = false): Node[] {
  return [h('dt', {}, term), h('dd', { class: mono ? 'cw-mono' : '' }, value)];
}

export function controlBadge(d: HwDevice): HTMLElement {
  const text = { you: 'yours', other: 'another tab', none: 'free' }[d.control];
  return h('span', { class: `cw-badge cw-badge-${d.control}` }, d.control === 'other' ? icon(Eye, 14) : null, text);
}

/** The round trip after the link pill's words (" · 1.2 ms"). It changes every second, so it is updated in place. */
export function rttText(link: HwStatus | null): string {
  return link?.rtt_ms !== undefined ? ` · ${link.rtt_ms.toFixed(1)} ms` : '';
}

/**
 * "Link OK · 1.2 ms". Only the words are a status for screen readers: the round
 * trip is updated in place every second and would be read out each time.
 */
export function linkPill(link: HwStatus | null): HTMLElement {
  if (!link)
    return h('span', { class: 'cw-pill' }, h('span', { class: 'cw-spinner', 'aria-hidden': 'true' }), 'Checking link…');
  const glyph = link.link === 'ok' ? CircleCheck : CircleAlert;
  const words = { ok: 'Link OK', degraded: 'Link unsteady', lost: 'Link lost' }[link.link];
  return h(
    'span',
    { class: `cw-pill cw-pill-${link.link}` },
    icon(glyph, 16),
    h('span', {}, h('span', { role: 'status' }, words), h('span', { id: 'cw-link-rtt' }, rttText(link))),
  );
}

/** Change an element's text only when it differs, so an unchanged value is not touched (or re-read). */
export function setText(el: Element | null, text: string): void {
  if (el && el.textContent !== text) el.textContent = text;
}

/** The joint's index in the robot's joint order (the order of `state.q`). */
export function jointIndexIn(s: Readonly<WizardState>, joint: string): number {
  return s.joints.findIndex((j) => j.name === joint);
}

/** `<details>` that stay open across re-renders: the view records each toggle in `open`. */
export class Disclosures {
  readonly open = new Set<string>();

  details(id: string, summary: Child[], ...content: Child[]): HTMLDetailsElement {
    return h(
      'details',
      { id, class: 'cw-details', open: this.open.has(id) },
      h('summary', { id: `${id}-summary` }, ...summary),
      ...content,
    );
  }
}
