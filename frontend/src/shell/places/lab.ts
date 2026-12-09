/**
 * The Lab place's own parts (Phase 8 S3, docs/UI_DESIGN.md §2): Basic shows
 * how to reach the Advanced tools, and *Open the calibration wizard* presses
 * the top bar's *Calibrate*. The telemetry dock and the tuning panel are
 * `ui/graphs` and `ui/tuning`; the *Motors* block is `shell/motors.ts`.
 */
import { byId } from '../../ui/dom';
import { viewMode } from '../../ui/viewMode';
import './lab.css';

const NEEDS = 'Calibrate checks each joint’s wiring, direction, gear ratio, zero and limits, then tunes it.';

export function mountLabPlace(): void {
  byId('lab-show-advanced').addEventListener('click', () => {
    viewMode().set(true);
    document.getElementById('lab-calibrate')?.focus();
  });
  // The top bar's Calibrate (ui/calibrate/) is shown when calibration can start: follow it.
  const calibrate = byId<HTMLButtonElement>('btn-calibrate');
  const entry = byId<HTMLButtonElement>('lab-calibrate');
  const note = byId('lab-calibrate-note');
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
