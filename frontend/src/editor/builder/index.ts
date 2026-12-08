/**
 * The robot builder, the editor's start view (Phase 7, ADR-0023).
 *
 * P7-T1 builds the hook only: until the builder shell lands (P7-T13,
 * `builder/shell.ts`), the editor opens on the Robot tab exactly as before.
 * The shell is picked up **when its file exists** (Vite's `import.meta.glob`),
 * so no later task edits this file or `editor/main.ts`:
 *
 * - `BUILDER_READY` turns true; `editor/main.ts` then adds a *Builder* tab
 *   (`#tab-builder`, `#panel-builder`, mount point `#editor-builder`) before
 *   the others and opens it first (without a `#tab` in the URL).
 * - **The contract:** `shell.ts` exports `mount(host, ctx: BuilderContext)`.
 *   The draft is the shared `EditorState`'s (an immutable robot-file JSON,
 *   `table/draft.ts`), so the D-H table, the diagram and the hardware tab
 *   follow every build step. Parts, stats and frames come from the backend
 *   (`api/rest.ts`: `builderParts`, `draftStats`, `fetchBuilderCatalog`,
 *   `saveTryDraft`): the browser computes no kinematics (ADR-0001).
 */
import type { EditorState } from '../selection';

/** The editor's tab names (`#tab-<name>`). */
export type EditorTab = 'builder' | 'robot' | 'diagram' | 'hardware';

export interface BuilderContext {
  state: EditorState;
  /** Switch tab, e.g. to the D-H table (`'robot'`) after a build step. */
  showTab(tab: EditorTab): void;
}

export interface BuilderShellModule {
  mount(host: HTMLElement, ctx: BuilderContext): void;
}

// Only a file that exists is imported; without it, this is `{}`.
const SHELLS = import.meta.glob<BuilderShellModule>('./shell.ts', { eager: true });

/** The builder shell has landed: the editor gets its *Builder* start view. */
export const BUILDER_READY = './shell.ts' in SHELLS;

/** Mount the builder into its tab panel (a no-op until P7-T13). */
export function mount(host: HTMLElement, ctx: BuilderContext): void {
  SHELLS['./shell.ts']?.mount(host, ctx);
}
