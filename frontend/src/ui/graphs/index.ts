/**
 * The telemetry dock: live graphs of target, position and error per joint
 * (Phase 5, P5-T7; UI_DESIGN.md §7, ADR-0012).
 *
 * P5-T1 puts the mount point in the page (`#telemetry-dock`, hidden) and
 * calls `mount` once at start-up; P5-T7 fills it in with uPlot. Only
 * capabilities, never board types (CLAUDE.md). Styles go in `graphs.css`,
 * never `styles.css`.
 */
import type { WsClient } from '../../api/ws';
import type { HardwareShell } from '../../app/hardware';
import './graphs.css';

/** What the dock reads: `hw.telemetry` and `hw.device` (through the shell). */
export interface GraphsDeps {
  ws: WsClient;
  hardware: HardwareShell;
}

/** Build the dock inside `root`. A no-op until P5-T7. */
export function mount(root: HTMLElement, deps: GraphsDeps): void {
  void root;
  void deps;
}
