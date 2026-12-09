/**
 * The robot builder, the editor's start view (Phase 7, ADR-0023; ✅ P7-T13).
 *
 * The shell is picked up because its file exists (Vite's `import.meta.glob`,
 * the P7-T1 hook): `BUILDER_READY` is true, so `editor/mount.ts` adds a
 * *Builder* tab (`#tab-builder`, `#panel-builder`, mount point
 * `#editor-builder`) before the others and opens it first (without a `#tab`
 * in the URL).
 *
 * - **The contract:** `shell.ts` exports `mount(host, ctx: BuilderContext)`.
 *   The draft is the shared `EditorState`'s (an immutable robot-file JSON,
 *   `table/draft.ts`), so the D-H table, the diagram and the hardware tab
 *   follow every build step. Parts, stats and frames come from the backend
 *   (`api/rest.ts`: `builderParts`, `draftStats`, `fetchBuilderCatalog`,
 *   `saveTryDraft`): the browser computes no kinematics (ADR-0001).
 */
import type { EditorState } from '../selection';
import type { TableApi } from '../table';

/** The editor's tab names (`#tab-<name>`). */
export type EditorTab = 'builder' | 'robot' | 'diagram' | 'hardware';

export interface BuilderContext {
  state: EditorState;
  /** Switch tab, e.g. to the D-H table (`'robot'`) after a build step. */
  showTab(tab: EditorTab): void;
  /** Call `listener` with the tab shown, now and on every switch. */
  onTab(listener: (tab: EditorTab) => void): void;
  /** Open and save go through the Robot tab's table, which owns the session (unsaved changes, names). */
  table: TableApi;
  /** The 3D preview's card (`#editor-preview`): the builder shows it beside its build list. */
  preview: HTMLElement;
  /**
   * Phase 8 (ADR-0031): *Try in the simulator* opens this robot in the same
   * app (`#/simulate`) instead of a new browser tab. Without it, a new tab.
   */
  openInSimulator?(name: string): void;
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
