/**
 * The tuning panel: PID gains, the step test, recordings and system
 * identification (Phase 5, P5-T8; ADR-0011, ADR-0012, ADR-0013).
 *
 * P5-T1 puts the mount point in the page (`#tuning-panel`, hidden) and calls
 * `mount` once at start-up; P5-T8 fills it in. Gain names come from the
 * channel's `gains` capability, never from a board or driver type
 * (CLAUDE.md). Styles go in `tuning.css`, never `styles.css`.
 */
import type { WsClient } from '../../api/ws';
import type { HardwareShell } from '../../app/hardware';
import './tuning.css';

/** What the panel uses: `hw.gains`, `hw.step`, `hw.record.*`, `analysis.*`. */
export interface TuningDeps {
  ws: WsClient;
  hardware: HardwareShell;
}

/** Build the panel inside `root`. A no-op until P5-T8. */
export function mount(root: HTMLElement, deps: TuningDeps): void {
  void root;
  void deps;
}
