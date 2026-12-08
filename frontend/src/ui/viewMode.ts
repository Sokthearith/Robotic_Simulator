/**
 * Basic / Advanced (UI_DESIGN.md §1 principle 2): Basic is the default; the
 * telemetry dock (P5-T7) and the tuning panel (P5-T8) show only in Advanced.
 *
 * A tiny store: `advanced` is kept in localStorage (`robosim.ui.advanced`;
 * a browser that refuses storage just forgets it) and mirrored on
 * `<html data-view="advanced|basic">` so CSS can follow it. Panels call
 * `viewMode().subscribe(...)`. The header button `#btn-view` toggles it.
 */

export const VIEW_STORAGE_KEY = 'robosim.ui.advanced';

export type ViewListener = (advanced: boolean) => void;

export interface ViewStorage {
  getItem(key: string): string | null;
  setItem(key: string, value: string): void;
}

export interface ViewRoot {
  dataset: Record<string, string | undefined>;
}

export class ViewMode {
  private value: boolean;
  private readonly listeners = new Set<ViewListener>();

  constructor(
    private readonly storage: ViewStorage | null,
    private readonly root: ViewRoot | null,
  ) {
    let stored: string | null;
    try {
      stored = storage?.getItem(VIEW_STORAGE_KEY) ?? null;
    } catch {
      stored = null; // storage blocked: start in Basic
    }
    this.value = stored === 'true';
    this.apply();
  }

  get advanced(): boolean {
    return this.value;
  }

  set(advanced: boolean): void {
    if (advanced === this.value) return;
    this.value = advanced;
    try {
      this.storage?.setItem(VIEW_STORAGE_KEY, String(advanced));
    } catch {
      // storage full or blocked: the choice lasts until the page reloads
    }
    this.apply();
    for (const listener of [...this.listeners]) listener(advanced);
  }

  toggle(): void {
    this.set(!this.value);
  }

  /** Call `listener` now and on every change; returns the unsubscribe. */
  subscribe(listener: ViewListener): () => void {
    this.listeners.add(listener);
    listener(this.value);
    return () => this.listeners.delete(listener);
  }

  private apply(): void {
    if (this.root) this.root.dataset.view = this.value ? 'advanced' : 'basic';
  }
}

let shared: ViewMode | null = null;

function browserStorage(): ViewStorage | null {
  try {
    return window.localStorage;
  } catch {
    return null;
  }
}

/** The page's one view mode. */
export function viewMode(): ViewMode {
  shared ??= new ViewMode(browserStorage(), typeof document === 'undefined' ? null : document.documentElement);
  return shared;
}

/** Wire the header toggle: a press flips Basic / Advanced; `aria-pressed` follows. */
export function bindViewButton(button: HTMLButtonElement, mode: ViewMode = viewMode()): void {
  button.addEventListener('click', () => mode.toggle());
  mode.subscribe((advanced) => {
    button.setAttribute('aria-pressed', String(advanced));
    button.title = advanced
      ? 'Advanced mode is on: telemetry graphs and tuning are shown. Press for Basic.'
      : 'Show Advanced tools: telemetry graphs and tuning.';
  });
}
