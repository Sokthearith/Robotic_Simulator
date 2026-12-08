/**
 * The tuning panel: PID gains, the step test, recordings and system
 * identification (Phase 5, P5-T8; ADR-0011, ADR-0012, ADR-0013;
 * UI_DESIGN.md §7a).
 *
 * P5-T1 put the mount point in the page (`#tuning-panel`, hidden) and calls
 * `mount` once at start-up. The panel shows only in Advanced mode
 * (`ui/viewMode.ts`). Gain names come from the channel's `gains` capability,
 * never from a board or driver type (CLAUDE.md). Styles go in `tuning.css`,
 * never `styles.css`.
 *
 * - `gains.ts`: tunable joints, gain fields, validation, the confirm text
 * - `units.ts`: the step size in display units → SI, series in display units
 * - `metrics.ts`: the step result in plain words
 * - `recordings.ts`: this tab's recordings (a reducer over `hw.recording`)
 * - `fit.ts`: system identification in plain words, the low-R² warning
 * - `errors.ts`: refusals in plain words
 * - `chart.ts`, `panel.ts`: the uPlot charts and the DOM
 */
import 'uplot/dist/uPlot.min.css';
import type { JointJson } from '../../api/messages';
import type { WsClient } from '../../api/ws';
import type { HardwareShell } from '../../app/hardware';
import { viewMode, type ViewMode } from '../viewMode';
import { TuningPanel } from './panel';
import './tuning.css';

/** What the panel uses: `hw.gains`, `hw.step`, `hw.record.*`, `analysis.sysid`, and the shell's devices and mapping. */
export interface TuningDeps {
  ws: Pick<WsClient, 'on' | 'onStatus' | 'request' | 'status'>;
  hardware: HardwareShell;
  /** Opens the connect wizard: the empty state's next action. */
  openWizard?: () => void;
  /** Basic / Advanced; the page's own by default. */
  view?: ViewMode;
}

/** The mounted panel. */
export interface Tuning {
  /** The loaded robot's moving joints (labels, display units): call on every robot load. */
  setJoints(joints: readonly JointJson[]): void;
  dispose(): void;
}

/** Build the panel inside `root`. */
export function mount(root: HTMLElement, deps: TuningDeps): Tuning {
  const panel = new TuningPanel(root, {
    ws: deps.ws,
    hardware: deps.hardware,
    view: deps.view ?? viewMode(),
    ...(deps.openWizard ? { openWizard: deps.openWizard } : {}),
  });
  return { setJoints: (joints) => panel.setJoints(joints), dispose: () => panel.dispose() };
}
