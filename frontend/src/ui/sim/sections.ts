/**
 * Simulate's panel sections (Phase 8 S2, docs/UI_DESIGN.md §5): *Move the
 * robot*, *Play a path*, *Joint state* and *Program, jog, charts* are native
 * `<details>` in `index.html` (`.sim-sec`). This draws their icons and
 * remembers each one's open state (`localStorage`, `ui/collapsible.ts`'s
 * `PanelMemory`), so a beginner starts with the first three open and the tools
 * closed, and someone who opened the tools finds them open next time.
 */
import { drawIcons } from '../icons';
import { PanelMemory } from '../collapsible';

const MEMORY_KEY = 'robosim.simulate.sections';

export function wireSections(root: ParentNode = document, memory: PanelMemory | null = new PanelMemory(MEMORY_KEY)): void {
  drawIcons();
  for (const details of root.querySelectorAll<HTMLDetailsElement>('details.sim-sec')) {
    if (!details.id || !memory) continue;
    details.open = memory.isOpen(details.id, details.open);
    details.addEventListener('toggle', () => memory.remember(details.id, details.open));
  }
}
