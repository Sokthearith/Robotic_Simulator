/**
 * The app shell (Phase 8, ADR-0031, docs/UI_DESIGN.md §2): the four places as
 * tabs in the top bar and the context panel that changes with the place. This module
 * only switches places and puts the parts together:
 *
 * | Part                       | Module                    |
 * |----------------------------|---------------------------|
 * | hash routes                | `router.ts`               |
 * | the context panel / drawer | `contextPanel.ts`         |
 * | Build (the robot editor)   | `places/build.ts`         |
 * | Hardware (devices, setup)  | `places/hardware.ts`      |
 * | Simulate's inspector       | `places/simulate.ts`      |
 * | Lab's own controls         | `places/lab.ts`           |
 * | *Motors* (Hardware, Lab)   | `motors.ts`               |
 * | ⓘ tooltips                 | `tooltips.ts`             |
 * | quick jump (`Ctrl`+`K`)    | `quickJump.ts`            |
 *
 * Simulate's panel is filled by the feature modules (`ui/panels.ts`,
 * `ui/sim/`), mounted from `main.ts`.
 *
 * **Places.** `index.html` marks what belongs to a place with
 * `data-places="simulate hardware"`; the shell hides everything else and
 * writes `<html data-place>` for CSS. The tab of the place shown has
 * `aria-current="page"`. The main 3D view pauses while a place covers it.
 *
 * Kinematics stay in the backend (ADR-0001) and nothing here knows a board
 * (CLAUDE.md).
 */
import type { App } from '../app/controller';
import type { HardwareShell } from '../app/hardware';
import type { ConnectWizard } from '../ui/connectWizard';
import { ContextPanel } from './contextPanel';
import { mountMotors } from './motors';
import { mountBuildPlace } from './places/build';
import { mountHardwarePlace } from './places/hardware';
import { isHardwareSetup } from './places/hardwareSetup';
import { mountLabPlace } from './places/lab';
import { mountSimulatePlace } from './places/simulate';
import { mountQuickJump } from './quickJump';
import { Router, type Place, type Route } from './router';
import { wireTooltips } from './tooltips';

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

/** True when the route's own page covers the 3D view: Build, and Hardware › setup. */
function coversView(route: Route): boolean {
  return route.place === 'build' || isHardwareSetup(route);
}

/** Show what belongs to `place` (`data-places`) and mark its tab. */
function showPlace(place: Place): void {
  for (const el of document.querySelectorAll<HTMLElement>('[data-places]')) {
    el.hidden = !(el.dataset['places'] ?? '').split(/\s+/).includes(place);
  }
  for (const link of document.querySelectorAll<HTMLAnchorElement>('[data-place-link]')) {
    if (link.dataset['placeLink'] === place) link.setAttribute('aria-current', 'page');
    else link.removeAttribute('aria-current');
  }
}

export function mountShell({ app, hardware, wizard }: ShellDeps): Shell {
  const router = new Router();
  const panel = new ContextPanel();
  const build = mountBuildPlace({ app, router });

  // First listener: the places' own listeners (below) run with the place already shown.
  router.subscribe((route) => {
    const { place } = route;
    document.documentElement.dataset['place'] = place;
    document.title = `${PLACE_TITLES[place]} · Robotic Simulator`;
    showPlace(place);
    app.paused = coversView(route);
    if (place === 'build') build.show();
    panel.placeChanged();
  });

  mountSimulatePlace();
  mountLabPlace();
  mountMotors({ hardware, wizard, router });
  mountHardwarePlace({ hardware, wizard, router, loadEditor: build.load });
  wireTooltips();
  mountQuickJump({ go: (route) => router.go(route) });
  router.start();
  return { router };
}
