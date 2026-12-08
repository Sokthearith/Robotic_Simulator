/**
 * The robot editor page, `/editor.html` (Phase 6; ADR-0016: no framework, its
 * own page, the app's design tokens and `viewer/`).
 *
 * P6-T1 builds the shell: three tabs (Robot, Diagram, Hardware) and one
 * shared `EditorState`. Each tab's view is a folder that mounts itself:
 * `table/` and `preview/` (P6-T7), `diagram/` (P6-T8), `hardware/` (P6-T10).
 * Kinematics stay in the backend (ADR-0001): views ask `api/rest.ts` for
 * frames and draw what comes back.
 */
import '@fontsource-variable/plus-jakarta-sans';
import '@fontsource-variable/jetbrains-mono';
import '../styles.css';
import { ArrowLeft, Cpu, PencilRuler, Waypoints, createIcons } from 'lucide';
import { mount as mountDiagram } from './diagram';
import { mount as mountHardware } from './hardware';
import { mount as mountPreview } from './preview';
import { createEditorState } from './selection';
import { mount as mountTable } from './table';

const TABS = ['robot', 'diagram', 'hardware'] as const;
type Tab = (typeof TABS)[number];

/** The tab a URL hash names (`#diagram`), or the first. */
function tabFromHash(hash: string): Tab {
  const name = hash.replace(/^#/, '');
  return (TABS as readonly string[]).includes(name) ? (name as Tab) : 'robot';
}

/** WAI-ARIA tabs: one tab selected and focusable, its panel shown. */
function showTab(tab: Tab, focus: boolean): void {
  for (const name of TABS) {
    const button = document.getElementById(`tab-${name}`)!;
    const panel = document.getElementById(`panel-${name}`)!;
    const on = name === tab;
    button.setAttribute('aria-selected', String(on));
    button.tabIndex = on ? 0 : -1;
    panel.hidden = !on;
    if (on && focus) button.focus();
  }
  if (location.hash !== `#${tab}`) history.replaceState(null, '', `#${tab}`);
}

function wireTabs(): void {
  for (const name of TABS) {
    const button = document.getElementById(`tab-${name}`)!;
    button.addEventListener('click', () => showTab(name, false));
    button.addEventListener('keydown', (event) => {
      const at = TABS.indexOf(name);
      const next: Record<string, number> = {
        ArrowRight: (at + 1) % TABS.length,
        ArrowLeft: (at + TABS.length - 1) % TABS.length,
        Home: 0,
        End: TABS.length - 1,
      };
      const to = next[event.key];
      if (to !== undefined) {
        event.preventDefault();
        showTab(TABS[to]!, true);
      }
    });
  }
  window.addEventListener('hashchange', () => showTab(tabFromHash(location.hash), false));
}

function start(): void {
  createIcons({ icons: { ArrowLeft, Cpu, PencilRuler, Waypoints } });
  if (new URLSearchParams(location.search).get('theme') === 'light') {
    document.documentElement.classList.replace('dark', 'light');
  }
  const state = createEditorState();
  mountTable(document.getElementById('editor-table')!, state);
  mountPreview(document.getElementById('editor-preview')!, state);
  // The 3D preview (P6-T7) fetches `state.preview` once per edit; the diagram only draws it.
  mountDiagram(document.getElementById('editor-diagram')!, state, { fetchPreview: false });
  mountHardware(document.getElementById('editor-hardware')!, state);
  wireTabs();
  showTab(tabFromHash(location.hash), false);
}

start();
