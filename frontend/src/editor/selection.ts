/**
 * The robot editor's shared state (P6-T1): the selected joint, the draft
 * robot and its preview. The table, the 3D preview, the kinematic diagram and
 * the hardware setup each read and write it, so a joint picked in one view is
 * highlighted in the others (v6's `joint-bus`, typed, without a global).
 *
 * `main.ts` makes one `EditorState` for the page and hands it to every tab's
 * `mount`. No DOM here: this runs in the unit tests as it is.
 */
import type { EditorDraft, EditorPreview } from '../api/messages';

/** A value that views watch. `set` notifies only on a change (`Object.is`). */
export class Store<T> {
  private value: T;
  private readonly listeners = new Set<(value: T, previous: T) => void>();

  constructor(initial: T) {
    this.value = initial;
  }

  get(): T {
    return this.value;
  }

  set(next: T): void {
    const previous = this.value;
    if (Object.is(next, previous)) return;
    this.value = next;
    let failure: unknown = null;
    for (const listener of [...this.listeners]) {
      try {
        listener(next, previous);
      } catch (err) {
        failure ??= err; // the other views still hear about the change
      }
    }
    if (failure !== null) throw failure;
  }

  /** Call `listener` on every change from now on; the returned function stops it. */
  subscribe(listener: (value: T, previous: T) => void): () => void {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }
}

/** The view a selection came from, so a view can skip reacting to its own clicks. */
export type SelectionSource = 'table' | 'preview' | 'diagram' | 'hardware' | 'builder';

/** A selected joint, by name (the table renames it with a new selection). */
export interface SelectedJoint {
  name: string;
  source: SelectionSource;
}

export interface EditorState {
  /** The joint the user is working on, or none. */
  selection: Store<SelectedJoint | null>;
  /** The robot being edited, as a robot file in JSON (human units kept as strings). */
  draft: Store<EditorDraft | null>;
  /** The backend's frames for the draft (`POST /api/editor/preview`); null while none. */
  preview: Store<EditorPreview | null>;
}

export function createEditorState(): EditorState {
  return {
    selection: new Store<SelectedJoint | null>(null),
    draft: new Store<EditorDraft | null>(null),
    preview: new Store<EditorPreview | null>(null),
  };
}
