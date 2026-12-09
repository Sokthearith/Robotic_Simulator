/**
 * Small DOM helpers for area G's views (calibration wizard, servo dialog,
 * motor lab): an element builder, the ⓘ term explanation and status lines
 * that always carry an icon *and* words (UI_DESIGN.md §3: colour is never
 * the only signal).
 */

export type Child = Node | string | null | undefined | false;
export type Attrs = Record<string, string | number | boolean | null | undefined | ((ev: Event) => void)>;

/** `h('button', {type: 'button', onclick}, 'Run')`: `on*` become listeners; `false`/`null` are left out. */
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

let termCount = 0;

/**
 * A robotics word with its ⓘ: a small button that shows (and hides) a
 * one-paragraph explanation right under it. Keyboard reachable; the
 * explanation is announced through `aria-controls` / `aria-expanded`.
 */
export function term(word: string, explanation: string): HTMLElement {
  const id = `g-term-${++termCount}`;
  const text = h('span', { id, class: 'g-term-text', role: 'note', hidden: true }, explanation);
  const btn = h(
    'button',
    {
      type: 'button',
      class: 'g-term-btn',
      'aria-label': `What is ${word.toLowerCase()}?`,
      'aria-expanded': 'false',
      'aria-controls': id,
      title: explanation,
      onclick: () => {
        const open = text.hidden;
        text.hidden = !open;
        btn.setAttribute('aria-expanded', String(open));
      },
    },
    'ⓘ',
  );
  return h('span', { class: 'g-term' }, word, ' ', btn, text);
}

export type Tone = 'ok' | 'warn' | 'danger' | 'info';

const TONE_ICON: Record<Tone, string> = { ok: '✓', warn: '!', danger: '✗', info: 'i' };

/** A status line: an icon and words, coloured by tone (never colour alone). */
export function status(tone: Tone, text: string, attrs: Attrs = {}): HTMLElement {
  return h(
    'p',
    { class: `g-status g-status-${tone}`, 'data-tone': tone, ...attrs },
    h('span', { class: 'g-status-icon', 'aria-hidden': 'true' }, TONE_ICON[tone]),
    h('span', {}, text),
  );
}

/** A boxed note: an icon, then paragraphs. */
export function callout(tone: Tone, ...lines: Child[]): HTMLElement {
  return h(
    'div',
    { class: `g-callout g-callout-${tone}` },
    h('span', { class: 'g-status-icon', 'aria-hidden': 'true' }, TONE_ICON[tone]),
    h('div', {}, ...lines.map((l) => (typeof l === 'string' ? h('p', {}, l) : l))),
  );
}
