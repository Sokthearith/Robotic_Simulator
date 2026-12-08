/**
 * The telemetry dock: live graphs of target, position and error per joint
 * (Phase 5, P5-T7; UI_DESIGN.md §7, ADR-0012).
 *
 * P5-T1 put the mount point in the page (`#telemetry-dock`, hidden) and
 * calls `mount` once at start-up. The dock shows only in Advanced mode
 * (`ui/viewMode.ts`). Only capabilities, never board types (CLAUDE.md).
 * Styles go in `graphs.css`, never `styles.css`.
 *
 * - `convert.ts`: channel → joint values (the session mapping), offered signals
 * - `ring.ts`: the per-joint ring buffer and its 10 s window
 * - `csv.ts`: Export CSV (ADR-0012 columns)
 * - `keys.ts`, `empty.ts`: the `P` key, the resize keys, the empty states
 * - `dock.ts`: the DOM and the uPlot charts
 */
import 'uplot/dist/uPlot.min.css';
import type { JointJson } from '../../api/messages';
import type { WsClient } from '../../api/ws';
import type { HardwareShell } from '../../app/hardware';
import { viewMode, type ViewMode } from '../viewMode';
import { TelemetryDock } from './dock';
import './graphs.css';

/** What the dock reads: `hw.telemetry` and `hw.device` / `hw.mapping` (through the shell). */
export interface GraphsDeps {
  ws: Pick<WsClient, 'on'>;
  hardware: HardwareShell;
  /** Opens the connect wizard: the empty state's next action. */
  openWizard?: () => void;
  /** Basic / Advanced; the page's own by default. */
  view?: ViewMode;
}

/** The mounted dock. */
export interface Graphs {
  /** The loaded robot's moving joints (labels, display units): call on every robot load. */
  setJoints(joints: readonly JointJson[]): void;
  dispose(): void;
}

/** Build the dock inside `root`. */
export function mount(root: HTMLElement, deps: GraphsDeps): Graphs {
  const dock = new TelemetryDock(root, {
    ws: deps.ws,
    hardware: deps.hardware,
    view: deps.view ?? viewMode(),
    ...(deps.openWizard ? { openWizard: deps.openWizard } : {}),
  });
  return { setJoints: (joints) => dock.setJoints(joints), dispose: () => dock.dispose() };
}
