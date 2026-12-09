/**
 * The *Motors* block of the Hardware and Lab panels (Phase 8 S3,
 * docs/UI_DESIGN.md §5–§6).
 *
 * - **The steps before *Enable motors*** (`ui/readiness.ts`): the Hardware
 *   place shows the whole list, the Lab the next step only.
 * - **The hardware note** (`#hw-motion-note`: why Enable can't be pressed,
 *   *Set zeros*, the speed limit). There is one note; it moves into the panel
 *   of the place shown (Simulate, Hardware, Lab), so its ids stay unique and
 *   the reason is visible wherever Enable motors is.
 */
import type { HardwareShell } from '../app/hardware';
import { deviceName, type ConnectWizard } from '../ui/connectWizard';
import { ReadinessView, readiness } from '../ui/readiness';
import type { Route, Router } from './router';

export interface MotorsDeps {
  hardware: HardwareShell;
  wizard: ConnectWizard;
  router: Router;
}

export function mountMotors({ hardware, wizard, router }: MotorsDeps): void {
  const actions = {
    connect: () => wizard.open(),
    hardware: () => document.getElementById('btn-hw')?.click(),
    map: () => {
      wizard.open();
      wizard.goTo('map');
    },
  };
  const full = new ReadinessView('hw-ready', actions);
  const compact = new ReadinessView('lab-ready', actions, true);
  document.getElementById('hw-ready-host')?.replaceChildren(full.el);
  document.getElementById('lab-ready-host')?.replaceChildren(compact.el);
  const names = (id: string): string => {
    const d = hardware.state.devices.find((e) => e.device.device === id);
    return d ? deviceName(d.device) : id;
  };
  hardware.subscribe((s) => {
    const r = readiness(s, names);
    full.render(r);
    compact.render(r);
  });

  const note = new NoteMover();
  router.subscribe((route) => note.follow(route));
}

/**
 * The hardware note goes to the panel of the place shown:
 * `[data-motion-slot="hardware|lab"]`, or back home in Simulate.
 */
class NoteMover {
  private readonly note = document.getElementById('hw-motion-note');
  private readonly home = document.createComment(' #hw-motion-note lives here in Simulate ');

  constructor() {
    this.note?.before(this.home);
  }

  follow(route: Route): void {
    if (!this.note) return;
    const slot = document.querySelector<HTMLElement>(`[data-motion-slot="${route.place}"]`);
    if (slot) {
      if (this.note.parentElement !== slot) slot.append(this.note);
    } else if (route.place === 'simulate' && this.home.nextSibling !== this.note) {
      this.home.after(this.note);
    }
  }
}
