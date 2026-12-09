/**
 * The context panel on the right (docs/UI_DESIGN.md §2, §8): it can be hidden
 * and shown again from the view; below 1024 px it is a drawer over the view,
 * closed at start and closed again when the place changes. Build has no
 * panel, so *Show panel* stays hidden there.
 */
import { byId } from '../ui/dom';

/** Below this width the context panel is a drawer over the view (UI_DESIGN.md §8). */
const DRAWER_QUERY = '(max-width: 1023px)';

export class ContextPanel {
  private readonly panel = byId('context-panel');
  private readonly show = byId<HTMLButtonElement>('btn-panel-show');
  private readonly hideButtons = [...document.querySelectorAll<HTMLButtonElement>('.ctx-hide')];
  private readonly drawer = window.matchMedia(DRAWER_QUERY);
  private open: boolean;

  constructor() {
    this.open = !this.drawer.matches;
    for (const hide of this.hideButtons) hide.addEventListener('click', () => this.set(false, true));
    this.show.addEventListener('click', () => this.set(true, true));
    this.panel.addEventListener('keydown', (event) => {
      if (event.key === 'Escape' && this.drawer.matches && this.open) this.set(false, true);
    });
    this.drawer.addEventListener('change', () => this.set(!this.drawer.matches, false));
    this.apply();
  }

  /** The place changed (`<html data-place>` is already written): a drawer closes. */
  placeChanged(): void {
    if (this.drawer.matches && this.open) this.set(false, false);
    this.apply();
  }

  private set(open: boolean, focus: boolean): void {
    this.open = open;
    this.apply();
    if (!focus) return;
    if (open) this.panel.querySelector<HTMLElement>('.ctx-place:not([hidden]) .ctx-hide')?.focus();
    else this.show.focus();
  }

  private apply(): void {
    const build = document.documentElement.dataset['place'] === 'build';
    document.documentElement.dataset['panel'] = this.open ? 'open' : 'closed';
    this.panel.toggleAttribute('inert', !this.open);
    this.show.hidden = this.open || build;
    this.show.setAttribute('aria-expanded', String(this.open));
    for (const hide of this.hideButtons) hide.setAttribute('aria-expanded', String(this.open));
  }
}
