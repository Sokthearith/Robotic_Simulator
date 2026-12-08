/**
 * The 3D preview of the draft, its D-H frames drawn, the selected joint highlighted (P6-T7, docs/PLAN-phase-6.md).
 *
 * P6-T1 puts the mount point in `editor.html` (`#editor-preview`) and calls `mount`
 * once at start-up; P6-T7 fills it in and owns this folder. It reads and writes
 * the editor's shared state (`../selection.ts`); styles go in a CSS
 * file in this folder, never `styles.css`.
 */
import type { EditorState } from '../selection';

/** Build the view inside `root`. A no-op until P6-T7: the page's placeholder stays. */
export function mount(root: HTMLElement, state: EditorState): void {
  void root;
  void state;
}
