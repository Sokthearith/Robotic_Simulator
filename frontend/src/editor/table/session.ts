/**
 * Which robot the editor has open, and whether it has unsaved changes (P6-T7).
 * Pure: the page asks it, the unsaved-changes guard asks it. No DOM.
 */
import type { EditorDraft } from '../../api/messages';

/** Where the open draft came from. */
export type DraftOrigin =
  | { kind: 'new' } // the editor's own template: nothing saved yet
  | { kind: 'builtin'; name: string } // a robot shipped with the app (a preset)
  | { kind: 'user'; name: string } // one of the user's saved robots
  | { kind: 'urdf'; file: string }; // imported from a URDF file

export class EditorSession {
  private snapshot: string;
  origin: DraftOrigin;

  /** Open `draft`; it counts as unchanged when `clean`. */
  constructor(draft: EditorDraft, origin: DraftOrigin, clean = true) {
    this.origin = origin;
    this.snapshot = clean ? key(draft) : '';
  }

  /** Open another draft (a preset, a saved robot, an import). */
  open(draft: EditorDraft, origin: DraftOrigin, clean = true): void {
    this.origin = origin;
    this.snapshot = clean ? key(draft) : '';
  }

  /** The draft was saved as the user robot `name`. */
  saved(draft: EditorDraft, name: string): void {
    this.origin = { kind: 'user', name };
    this.snapshot = key(draft);
  }

  /** Whether `draft` differs from what was opened or last saved. */
  dirty(draft: EditorDraft | null): boolean {
    return draft !== null && key(draft) !== this.snapshot;
  }

  /** The user robot that Save overwrites without asking, or null (Save asks for a name). */
  saveTarget(draft: EditorDraft | null): string | null {
    return this.origin.kind === 'user' && draft?.['name'] === this.origin.name ? this.origin.name : null;
  }

  /** The saved robot that Export URDF downloads: only when nothing is unsaved. */
  exportName(draft: EditorDraft | null): string | null {
    if (this.dirty(draft)) return null;
    return this.origin.kind === 'user' || this.origin.kind === 'builtin' ? this.origin.name : null;
  }

  /** A short description for the header: "scara (built-in)", "my_arm (yours)". */
  describe(): string {
    switch (this.origin.kind) {
      case 'new':
        return 'a new robot, not saved yet';
      case 'builtin':
        return `${this.origin.name} (built-in: save it under your own name)`;
      case 'user':
        return `${this.origin.name} (your robot)`;
      case 'urdf':
        return `imported from ${this.origin.file}, not saved yet`;
    }
  }
}

function key(draft: EditorDraft): string {
  return JSON.stringify(draft);
}
