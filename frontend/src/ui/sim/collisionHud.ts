/**
 * The collision list in the HUD (Phase 7, P7-T11): every pair of parts that
 * touch now, on or off. It lists the display check the app already runs on
 * the drawn robot (`collision/interference.ts`); the backend's check before
 * a move is the one that counts for safety (SAFETY.md). While the list is on,
 * the HUD's short summary (first four pairs) is hidden, so nothing shows twice.
 */
import type { Hit } from '../../collision/interference';
import { button, el, mountPoint } from './dom';
import type { SimToolContext, SimToolHandle } from './index';
import './sim.css';

/** Each touching pair once, `"a ↔ b"`, in a stable order. */
export function touchingPairs(hits: readonly Pick<Hit, 'a' | 'b'>[]): string[] {
  const seen = new Set<string>();
  for (const h of hits) {
    const [a, b] = [h.a, h.b].sort();
    seen.add(`${a} ↔ ${b}`);
  }
  return [...seen].sort();
}

export function mount(ctx: SimToolContext): SimToolHandle | undefined {
  const root = mountPoint('collision-hud');
  if (!root) return undefined;
  const summary = document.getElementById('hud-coll-detail');
  const toggle = button('List touching pairs', { id: 'coll-list-toggle', 'aria-pressed': 'false', 'aria-controls': 'coll-list' });
  const list = el('ul', { id: 'coll-list', 'aria-label': 'Touching pairs', hidden: true });
  root.append(toggle, list);
  root.hidden = false;
  let on = false;
  let shown = '';
  const draw = (pairs: string[]) => {
    const key = pairs.join('\n');
    if (key === shown) return;
    shown = key;
    list.replaceChildren(...(pairs.length ? pairs.map((p) => el('li', {}, p)) : [el('li', { class: 'sim-muted' }, 'Nothing touches.')]));
  };
  ctx.app.onInterference((r) => {
    if (on) draw(touchingPairs(r.hits));
  });
  toggle.addEventListener('click', () => {
    on = !on;
    toggle.setAttribute('aria-pressed', String(on));
    list.hidden = !on;
    if (summary) summary.hidden = on;
    shown = '\u0000';
    if (on) draw(touchingPairs(ctx.app.lastInterference?.hits ?? []));
  });
  return undefined;
}
