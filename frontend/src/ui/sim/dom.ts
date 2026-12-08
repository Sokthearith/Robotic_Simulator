/** Small DOM helpers for Simulation 2.0's tools (no framework, as elsewhere). */

type Child = Node | string | null | undefined | false;
type Attrs = Record<string, string | number | boolean | null | undefined>;

/** `el('button', {class: 'sim-btn', type: 'button'}, 'Play')`; `false`/`null`/`undefined` attributes are left out. */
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
  for (const child of children) {
    if (child === null || child === undefined || child === false) continue;
    node.append(typeof child === 'string' ? document.createTextNode(child) : child);
  }
  return node;
}

/** A plain button. */
export function button(text: string, attrs: Attrs = {}): HTMLButtonElement {
  return el('button', { type: 'button', class: 'sim-btn', ...attrs }, text);
}

/** The mount point `id`, or null when the page has none. */
export function mountPoint(id: string): HTMLElement | null {
  return document.getElementById(id);
}

/** Save `blob` as `fileName` through a temporary link. */
export function downloadBlob(blob: Blob, fileName: string): void {
  const url = URL.createObjectURL(blob);
  const a = el('a', { href: url, download: fileName, hidden: true });
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
