/** Small DOM helpers for Simulation 2.0's tools (no framework, as elsewhere). */

import { el, type Attrs } from '../dom';

export { el };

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
