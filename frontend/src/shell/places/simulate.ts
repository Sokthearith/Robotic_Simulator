/**
 * The Simulate place's inspector (docs/UI_DESIGN.md §2): from 1280 px wide,
 * *Joint state* and *Program, jog, charts* sit in a panel right of the view
 * (`#inspector`), so the controls on the left and the readings on the right
 * are both on screen. Narrower, they stay in the context panel, where
 * `index.html` puts them. The sections move as they are, ids and state kept.
 */
import { byId } from '../../ui/dom';

/** From this width the view keeps enough room between the two panels. */
const INSPECTOR_QUERY = '(min-width: 1280px)';
const SECTIONS = ['sim-sec-joints', 'sim-sec-tools'];

export function mountSimulatePlace(): void {
  const inspector = byId('inspector');
  const home = byId('sim-sec-joints').parentElement!;
  const wide = window.matchMedia(INSPECTOR_QUERY);
  const place = (): void => {
    const target = wide.matches ? inspector : home;
    for (const id of SECTIONS) {
      const section = document.getElementById(id);
      if (section && section.parentElement !== target) target.append(section);
    }
  };
  wide.addEventListener('change', place);
  place();
}
