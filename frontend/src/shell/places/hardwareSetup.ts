/**
 * Hardware › setup (`#/hardware/setup`, Phase 8 S3): the editor's hardware
 * setup (`editor/hardware/`, one mount, `#editor-hardware`) covers the view.
 * The same element is the Build place's Hardware tab (`#/build/hardware`); it
 * moves to whichever place shows it, so its draft and its ids stay one.
 */
import { byId, el } from '../../ui/dom';
import type { Route, Router } from '../router';

/** True on `#/hardware/setup`. */
export function isHardwareSetup(route: Route): boolean {
  return route.place === 'hardware' && route.sub === 'setup';
}

export class HardwareSetup {
  private readonly place = byId('place-hw-setup');
  private readonly body = byId('hw-setup-body');
  private readonly link = document.getElementById('hw-setup-link');

  constructor(
    private readonly router: Router,
    /** Mounts the robot editor (once) and resolves when `#editor-hardware` exists. */
    private readonly loadEditor: () => Promise<unknown>,
  ) {
    router.subscribe((route) => this.follow(route));
  }

  private follow(route: Route): void {
    const shown = isHardwareSetup(route);
    this.place.hidden = !shown;
    if (shown) this.link?.setAttribute('aria-current', 'page');
    else this.link?.removeAttribute('aria-current');
    document.documentElement.dataset['sub'] = shown ? 'setup' : '';
    if (shown) {
      void this.loadEditor().then(() => {
        if (!isHardwareSetup(this.router.route)) return;
        const setup = document.getElementById('editor-hardware');
        if (setup && setup.parentElement !== this.body) this.body.replaceChildren(setup);
      });
    } else if (route.place === 'build') {
      const setup = document.getElementById('editor-hardware');
      const tab = document.getElementById('panel-hardware');
      if (setup && tab && setup.parentElement !== tab) {
        tab.append(setup);
        this.body.replaceChildren(el('p', { class: 'text-muted' }, 'Loading the hardware setup…'));
      }
    }
  }
}
