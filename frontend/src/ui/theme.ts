/**
 * The colour theme (Phase 8 S2, docs/UI_DESIGN.md §3): dark by default, light
 * on request. The choice is remembered (`localStorage` `robosim.ui.theme`);
 * `?theme=light` or `?theme=dark` in the URL wins over it, for that page load.
 *
 * Importing this module puts the starting theme on `<html>` at once, before
 * the app has talked to the backend, so a light page doesn't open dark first.
 * The 3D view and the editor's preview read the class from `<html>`.
 */

export type Theme = 'dark' | 'light';

const KEY = 'robosim.ui.theme';

/** The theme a URL query and a remembered value ask for (pure; unit-testable). */
export function startTheme(search: string, remembered: string | null): Theme {
  const asked = new URLSearchParams(search).get('theme');
  if (asked === 'light' || asked === 'dark') return asked;
  return remembered === 'light' ? 'light' : 'dark';
}

function remembered(): string | null {
  try {
    return localStorage.getItem(KEY);
  } catch {
    return null; // storage blocked (private mode, sandbox): dark
  }
}

/** Remember the theme for the next visit (nothing happens when storage is blocked). */
export function rememberTheme(theme: Theme): void {
  try {
    localStorage.setItem(KEY, theme);
  } catch {
    // full or blocked: the theme still switches, it just isn't remembered
  }
}

/** Put `theme` on `<html>` (the `dark` / `light` class the tokens hang on). */
export function applyTheme(theme: Theme): void {
  const html = document.documentElement;
  html.classList.toggle('dark', theme === 'dark');
  html.classList.toggle('light', theme === 'light');
}

/** The theme `<html>` shows now. */
export function currentTheme(): Theme {
  return document.documentElement.classList.contains('light') ? 'light' : 'dark';
}

if (typeof document !== 'undefined') applyTheme(startTheme(location.search, remembered()));
