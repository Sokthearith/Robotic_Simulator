/**
 * The Studio app shell (Phase 8 S1, ADR-0031, docs/UI_DESIGN.md §2): the
 * rail of four places, the context panel that changes with the place, and the
 * small parts of the Hardware and Lab places that are the shell's own.
 *
 * - **Places.** `index.html` marks what belongs to a place with
 *   `data-places="simulate hardware"`; the shell hides everything else and
 *   writes `<html data-place>` for CSS. The rail link of the place shown has
 *   `aria-current="page"`.
 * - **Build** mounts the robot editor (`editor/mount.ts`) the first time it
 *   is visited, and pauses the main 3D view while it covers it. The editor's
 *   tab is the route's sub-path (`#/build/hardware`).
 * - **The context panel** can be hidden (and shown again from the view);
 *   below 1024 px it is a drawer over the view, closed at start.
 *
 * Kinematics stay in the backend (ADR-0001) and nothing here knows a board
 * (CLAUDE.md): devices are listed by what they report.
 */
import type { App } from '../app/controller';
import type { HardwareShell, ShellState } from '../app/hardware';
import { deviceName, deviceWhere, type ConnectWizard } from '../ui/connectWizard';
import { viewMode } from '../ui/viewMode';
import { Router, type Place, type Route } from './router';

export interface ShellDeps {
  app: App;
  hardware: HardwareShell;
  wizard: ConnectWizard;
}

export interface Shell {
  readonly router: Router;
}

const PLACE_TITLES: Record<Place, string> = {
  build: 'Build',
  simulate: 'Simulate',
  hardware: 'Hardware',
  lab: 'Lab',
};

/** Below this width the context panel is a drawer over the view (UI_DESIGN.md §8). */
const DRAWER_QUERY = '(max-width: 1023px)';

interface EditorHandle {
  show(sub: string): void;
}

export function mountShell(deps: ShellDeps): Shell {
  const router = new Router();
  const root = document.documentElement;
  const panelled = new PanelToggle();
  let editor: Promise<EditorHandle> | null = null;

  const openInSimulator = (name: string): void => {
    router.go({ place: 'simulate', sub: '' });
    const url = new URL(location.href);
    url.searchParams.set('robot', name);
    history.replaceState(history.state, '', url);
    void deps.app.openNewRobot(name);
  };

  const loadEditor = (): Promise<EditorHandle> => {
    editor ??= import('../editor/mount').then(({ mountEditor }) =>
      mountEditor(document.getElementById('build-body')!, {
        onTabShown: (tab) => {
          if (router.route.place === 'build') router.replaceSub(tab);
        },
        openInSimulator,
      }),
    );
    return editor;
  };

  router.subscribe((route: Route) => {
    const { place } = route;
    root.dataset['place'] = place;
    document.title = `${PLACE_TITLES[place]} · Robotic Simulator`;
    for (const el of document.querySelectorAll<HTMLElement>('[data-places]')) {
      el.hidden = !(el.dataset['places'] ?? '').split(/\s+/).includes(place);
    }
    for (const link of document.querySelectorAll<HTMLAnchorElement>('[data-place-link]')) {
      if (link.dataset['placeLink'] === place) link.setAttribute('aria-current', 'page');
      else link.removeAttribute('aria-current');
    }
    deps.app.paused = place === 'build';
    if (place === 'build') {
      void loadEditor().then((handle) => {
        if (router.route.place === 'build') handle.show(router.route.sub);
      });
    }
    panelled.placeChanged();
  });

  wireLab();
  wireHardware(deps);
  wireTooltips();
  router.start();
  return { router };
}

/** The context panel: hidden and shown again; a drawer below 1024 px. */
class PanelToggle {
  private readonly panel = document.getElementById('context-panel')!;
  private readonly show = document.getElementById('btn-panel-show') as HTMLButtonElement;
  private readonly drawer = window.matchMedia(DRAWER_QUERY);
  private open: boolean;

  constructor() {
    this.open = !this.drawer.matches;
    for (const hide of document.querySelectorAll<HTMLButtonElement>('.ctx-hide')) {
      hide.addEventListener('click', () => this.set(false, true));
    }
    this.show.addEventListener('click', () => this.set(true, true));
    this.panel.addEventListener('keydown', (event) => {
      if (event.key === 'Escape' && this.drawer.matches && this.open) this.set(false, true);
    });
    this.drawer.addEventListener('change', () => this.set(!this.drawer.matches, false));
    this.apply();
  }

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
    for (const hide of document.querySelectorAll<HTMLButtonElement>('.ctx-hide')) {
      hide.setAttribute('aria-expanded', String(this.open));
    }
  }
}

/** Lab: Basic shows how to reach the tools; *Calibrate* here opens the top bar's wizard. */
function wireLab(): void {
  document.getElementById('lab-show-advanced')!.addEventListener('click', () => {
    viewMode().set(true);
    document.getElementById('lab-calibrate')?.focus();
  });
  const calibrate = document.getElementById('btn-calibrate') as HTMLButtonElement;
  const entry = document.getElementById('lab-calibrate') as HTMLButtonElement;
  const note = document.getElementById('lab-calibrate-note')!;
  const NEEDS = 'Calibrate checks each joint’s wiring, direction, gear ratio, zero and limits, then tunes it.';
  const sync = (): void => {
    const ready = !calibrate.hidden;
    entry.setAttribute('aria-disabled', String(!ready));
    note.textContent = ready
      ? `${NEEDS} The wizard moves one joint at a time on the bench.`
      : `${NEEDS} It needs hardware mode and a connected device: use the Hardware switch in the top bar.`;
  };
  new MutationObserver(sync).observe(calibrate, { attributes: true, attributeFilter: ['hidden'] });
  sync();
  entry.addEventListener('click', () => {
    if (!calibrate.hidden) calibrate.click();
  });
}

/** Hardware: the connect wizard entry and the connected devices, as they describe themselves. */
function wireHardware({ hardware, wizard }: ShellDeps): void {
  document.getElementById('hw-connect')!.addEventListener('click', () => wizard.open());
  const list = document.getElementById('hw-devices')!;
  let last = '';
  const render = (s: Readonly<ShellState>): void => {
    const rows = s.devices.map((entry) => {
      const d = entry.device;
      const mapped = s.mapping.filter((m) => m.device === d.device).length;
      const fw = d.info ? ` · firmware ${d.info.fw}` : '';
      const channels = d.info ? `${d.info.channels} channels, ${mapped} mapped` : `${mapped} joints mapped`;
      const faults = entry.faults.length ? `${entry.faults.length} fault${entry.faults.length === 1 ? '' : 's'}` : '';
      return { name: deviceName(d), where: `${deviceWhere(d)}${fw}`, channels, faults };
    });
    const key = JSON.stringify([rows, s.joints.length, s.mode]);
    if (key === last) return;
    last = key;
    if (!rows.length) {
      const p = document.createElement('p');
      p.className = 'text-xs text-muted';
      p.textContent =
        s.mode === 'hardware'
          ? 'No device connected yet. The connect wizard finds boards on USB or on the network.'
          : 'No device connected. Switch to Hardware in the top bar, then connect a board with the wizard.';
      list.replaceChildren(p);
      return;
    }
    list.replaceChildren(
      ...rows.map((r) => {
        const card = document.createElement('div');
        card.className = 'card hw-device';
        const name = document.createElement('p');
        name.className = 'hw-device-name';
        name.append(statusDot(r.faults ? 'danger' : 'live'), ` ${r.name}`);
        const where = document.createElement('p');
        where.className = 'text-xs text-muted';
        where.textContent = r.where;
        const ch = document.createElement('p');
        ch.className = 'text-xs';
        ch.textContent = r.faults ? `${r.channels} · ${r.faults}` : `${r.channels} · connected`;
        card.append(name, where, ch);
        return card;
      }),
    );
  };
  hardware.subscribe(render);
}

function statusDot(tone: 'live' | 'danger'): HTMLElement {
  const dot = document.createElement('span');
  dot.className = `status-dot status-dot-${tone}`;
  dot.setAttribute('aria-hidden', 'true');
  return dot;
}

/** ⓘ tooltips show on hover and focus (CSS); Esc hides the one in focus (WCAG 1.4.13). */
function wireTooltips(): void {
  document.addEventListener('keydown', (event) => {
    if (event.key !== 'Escape') return;
    const target = event.target;
    if (target instanceof HTMLElement && target.classList.contains('term-tip')) {
      target.dataset['tipHidden'] = 'true';
      target.addEventListener('blur', () => delete target.dataset['tipHidden'], { once: true });
    }
  });
}

