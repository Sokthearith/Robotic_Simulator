/**
 * Simulation 2.0's tools in the main app (Phase 7, docs/PLAN-phase-7.md Step 3).
 *
 * P7-T1 builds the mount points only: nothing shows until a tool lands. Each
 * tool is a module of its own task, picked up here **when its file exists**
 * (Vite's `import.meta.glob`), so no later task edits this file or `main.ts`:
 *
 * | File (in `ui/sim/`)    | Task   | Mounts into (index.html)                  |
 * |------------------------|--------|-------------------------------------------|
 * | `program/index.ts`     | P7-T10 | `#sim-program`, the *Program* tab         |
 * | `charts/index.ts`      | P7-T10 | `#sim-charts`, the *Charts* tab           |
 * | `jog.ts`               | P7-T11 | `#sim-jog`, the *Jog* tab                 |
 * | `workspace.ts`         | P7-T11 | its own control (in `#sim-jog` or the view toolbar) |
 * | `collisionHud.ts`      | P7-T11 | `#collision-hud`, in the HUD              |
 * | `viewToolbar.ts`       | P7-T8  | `#view-toolbar`                           |
 * | `../calibrate/index.ts`| P7-T26 | `#calibrate-panel`; `#btn-calibrate` through `shellView.setHooks` |
 * | `../calibrated.ts`     | P7-T26 | "✓ calibrated" marks through `shellView.setHooks` |
 *
 * **The contract:** each module exports `mount(ctx: SimToolContext)` and may
 * return a `SimToolHandle`. It finds its mount point by id, fills it and
 * un-hides it. The *Program*, *Jog* and *Charts* tabs (`#sim-tools`) appear
 * when at least one of their modules exists; a tab whose module is missing
 * stays hidden. Kinematics stay in the backend (ADR-0001): tools send
 * requests (`motion.plan`, `program.*`, `ik.jog`, `GET .../workspace`) and
 * draw the replies.
 */
import type { RobotModelJson } from '../../api/messages';
import type { WsClient } from '../../api/ws';
import type { App } from '../../app/controller';
import type { HardwareShell } from '../../app/hardware';
import type { HardwareShellView } from '../hardwareShell';
import '../../shell/places/simulate.css';
import { wireSections } from './sections';

/**
 * What every tool gets: the backend, the hardware state (mode, motors), the
 * app (viewer, robot) and the hardware shell's view (its Phase 7 hooks:
 * `setHooks`, for the servo dialog, *Calibrate* and "✓ calibrated").
 */
export interface SimToolContext {
  ws: WsClient;
  hardware: HardwareShell;
  app: App;
  shellView: HardwareShellView;
}

/** What a tool may hand back: told about each new robot. */
export interface SimToolHandle {
  setRobot?(model: RobotModelJson): void;
}

export interface SimToolModule {
  mount(ctx: SimToolContext): SimToolHandle | undefined;
}

/** The tools as a whole, for `main.ts`. */
export interface SimTools {
  /** The tools that are present (by file, e.g. `./jog.ts`). */
  readonly loaded: readonly string[];
  setRobot(model: RobotModelJson): void;
}

// Only files that exist are imported; with none, this is `{}`.
const MODULES = import.meta.glob<SimToolModule>(
  [
    './program/index.ts',
    './charts/index.ts',
    './jog.ts',
    './workspace.ts',
    './collisionHud.ts',
    './viewToolbar.ts',
    '../calibrate/index.ts',
    '../calibrated.ts',
  ],
  { eager: true },
);

/** The tabbed tools: module file -> tab name (`#sim-tab-<name>`, `#sim-<name>`). */
const TABS: Record<string, string> = {
  './program/index.ts': 'program',
  './jog.ts': 'jog',
  './charts/index.ts': 'charts',
};

/** WAI-ARIA tabs over the tabs that are present. */
function wireTabs(names: string[]): void {
  const panel = document.getElementById('sim-tools');
  if (!panel || names.length === 0) return;
  const show = (name: string, focus: boolean): void => {
    for (const other of names) {
      const tab = document.getElementById(`sim-tab-${other}`);
      const body = document.getElementById(`sim-${other}`);
      if (!tab || !body) continue;
      const on = other === name;
      tab.setAttribute('aria-selected', String(on));
      tab.tabIndex = on ? 0 : -1;
      body.hidden = !on;
      if (on && focus) tab.focus();
    }
  };
  for (const name of names) {
    const tab = document.getElementById(`sim-tab-${name}`);
    if (!tab) continue;
    tab.hidden = false;
    tab.addEventListener('click', () => show(name, false));
    tab.addEventListener('keydown', (event) => {
      const at = names.indexOf(name);
      const step: Record<string, number> = { ArrowRight: 1, ArrowLeft: names.length - 1 };
      const by = step[event.key];
      if (by === undefined) return;
      event.preventDefault();
      show(names[(at + by) % names.length]!, true);
    });
  }
  panel.hidden = false;
  // Phase 8 S2: the tabs live in Simulate's collapsible *Program, jog, charts* section.
  const section = panel.closest('details');
  if (section) section.hidden = false;
  show(names[0]!, false);
}

/** Mount every tool that is present (P7-T1: none yet, so nothing changes on screen). */
export function mountSimTools(ctx: SimToolContext): SimTools {
  wireSections();
  const handles: SimToolHandle[] = [];
  const loaded = Object.keys(MODULES).sort();
  for (const file of loaded) {
    const handle = MODULES[file]!.mount(ctx);
    if (handle) handles.push(handle);
  }
  wireTabs(Object.keys(TABS).filter((file) => file in MODULES).map((file) => TABS[file]!));
  return {
    loaded,
    setRobot(model) {
      for (const handle of handles) handle.setRobot?.(model);
    },
  };
}
