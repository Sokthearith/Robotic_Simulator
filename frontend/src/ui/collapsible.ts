/**
 * Collapsible panels (Phase 7, area E): a native `<details>` with a title and
 * a one-line summary that stays visible when the panel is closed, an
 * *Open all* / *Close all* pair, and the open state remembered per panel
 * (`localStorage`, under one key per page section).
 *
 * `<details>`/`<summary>` give the keyboard and screen-reader behaviour for
 * free (Enter/Space toggles, the expanded state is announced). Styling lives
 * with the caller (`.collapsible`, `.collapsible-summary`, `.collapsible-line`).
 */

/** Where open states are kept: `localStorage`, or anything with the same two calls (tests). */
export interface StateStore {
  getItem(key: string): string | null;
  setItem(key: string, value: string): void;
}

function defaultStore(): StateStore | null {
  try {
    return typeof localStorage === 'undefined' ? null : localStorage;
  } catch {
    return null; // storage blocked (private mode, sandbox): nothing is remembered
  }
}

/** The open state of each panel of one section, read and written as one JSON object. */
export class PanelMemory {
  constructor(
    readonly key: string,
    private readonly store: StateStore | null = defaultStore(),
  ) {}

  private read(): Record<string, boolean> {
    try {
      const data: unknown = JSON.parse(this.store?.getItem(this.key) ?? '{}');
      return data && typeof data === 'object' ? (data as Record<string, boolean>) : {};
    } catch {
      return {};
    }
  }

  /** The remembered state of panel `id`, or `fallback` when it has none. */
  isOpen(id: string, fallback: boolean): boolean {
    const value = this.read()[id];
    return typeof value === 'boolean' ? value : fallback;
  }

  remember(id: string, open: boolean): void {
    try {
      this.store?.setItem(this.key, JSON.stringify({ ...this.read(), [id]: open }));
    } catch {
      // full or blocked: the panel still works, it just isn't remembered
    }
  }
}

export interface CollapsibleOptions {
  /** The panel's id (also the key its state is remembered under). */
  id: string;
  /** The title: text, or an element (a heading). */
  title: string | Node;
  /** The one-line summary shown next to the title, open or closed. */
  summary?: string;
  /** Open when nothing is remembered (default: open). */
  open?: boolean;
  memory?: PanelMemory | null;
  /** Extra classes for the `<details>`. */
  className?: string;
}

export interface Collapsible {
  element: HTMLDetailsElement;
  /** Change the one-line summary. */
  setSummary(text: string): void;
}

/** A collapsible panel holding `content`. */
export function collapsible(options: CollapsibleOptions, ...content: Node[]): Collapsible {
  const details = document.createElement('details');
  details.id = options.id;
  details.className = ['collapsible', options.className ?? ''].join(' ').trim();
  const summary = document.createElement('summary');
  summary.className = 'collapsible-summary';
  const title = typeof options.title === 'string' ? document.createTextNode(options.title) : options.title;
  const line = document.createElement('span');
  line.className = 'collapsible-line';
  line.textContent = options.summary ?? '';
  summary.append(title, line);
  details.append(summary, ...content);
  const memory = options.memory ?? null;
  details.open = memory ? memory.isOpen(options.id, options.open ?? true) : (options.open ?? true);
  details.addEventListener('toggle', () => memory?.remember(options.id, details.open));
  return {
    element: details,
    setSummary(text: string) {
      line.textContent = text;
    },
  };
}

/** Open (or close) every collapsible panel inside `root`, remembering each. */
export function setAll(root: ParentNode, open: boolean, memory?: PanelMemory | null): void {
  for (const details of root.querySelectorAll<HTMLDetailsElement>('details.collapsible')) {
    details.open = open;
    if (details.id) memory?.remember(details.id, open); // `toggle` fires later, async
  }
}

/** The *Open all* / *Close all* buttons for the panels inside `root` (buttons get `buttonClass`). */
export function openCloseAll(root: ParentNode, memory?: PanelMemory | null, buttonClass = '', idPrefix = 'collapsible'): HTMLElement {
  const bar = document.createElement('div');
  bar.className = 'collapsible-all';
  bar.setAttribute('role', 'group');
  bar.setAttribute('aria-label', 'Panels');
  for (const [open, label] of [
    [true, 'Open all'],
    [false, 'Close all'],
  ] as const) {
    const button = document.createElement('button');
    button.type = 'button';
    button.className = buttonClass;
    button.id = `${idPrefix}-${open ? 'open' : 'close'}-all`;
    button.textContent = label;
    button.addEventListener('click', () => setAll(root, open, memory));
    bar.append(button);
  }
  return bar;
}
