/**
 * Small DOM helpers for the editor's views (P6-T7; ADR-0016: no framework).
 * The preview (`../preview/`) uses them too.
 */
import { createElement, type IconNode } from 'lucide';

type Child = Node | string | null | undefined | false;
type Attrs = Record<string, string | number | boolean | null | undefined>;

/**
 * `el('button', {class: 'ed-btn', type: 'button'}, 'Save')`. Attributes with
 * `false`, `null` or `undefined` are left out; `true` sets an empty one.
 */
export function el<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  attrs: Attrs = {},
  ...children: Child[]
): HTMLElementTagNameMap[K] {
  const node = document.createElement(tag);
  for (const [name, value] of Object.entries(attrs)) {
    if (value === false || value === null || value === undefined) continue;
    node.setAttribute(name, value === true ? '' : String(value));
  }
  append(node, ...children);
  return node;
}

export function append(node: Node, ...children: Child[]): void {
  for (const child of children) {
    if (child === null || child === undefined || child === false) continue;
    node.appendChild(typeof child === 'string' ? document.createTextNode(child) : child);
  }
}

/** A decorative Lucide icon (hidden from screen readers). */
export function icon(node: IconNode, size = 16): SVGElement {
  return createElement(node, {
    width: size,
    height: size,
    'aria-hidden': 'true',
    class: 'ed-icon',
  });
}

/** Text only screen readers read. */
export function srOnly(text: string): HTMLSpanElement {
  return el('span', { class: 'ed-sr' }, text);
}

let ids = 0;
/** A page-unique element id. */
export function uid(stem: string): string {
  ids += 1;
  return `${stem}-${ids}`;
}
