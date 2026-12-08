/**
 * The robot editor page, `/editor.html` (Phase 6; ADR-0016: no framework, its
 * own page, the app's design tokens and `viewer/`).
 *
 * P6-T1 builds the shell: three tabs (Robot, Diagram, Hardware) and one
 * shared `EditorState`. Each tab's view is a folder that mounts itself:
 * `table/` and `preview/` (P6-T7), `diagram/` (P6-T8), `hardware/` (P6-T10).
 * Kinematics stay in the backend (ADR-0001): views ask `api/rest.ts` for
 * frames and draw what comes back.
 *
 * Phase 7 (ADR-0023): the robot builder (`builder/`, ✅ P7-T13) is a
 * *Builder* tab before the others and the start view. It shares the draft,
 * opens and saves through the table, and shows the 3D preview beside its
 * build list (the preview card moves between the Builder and Robot tabs).
 */
import '@fontsource-variable/plus-jakarta-sans';
import '@fontsource-variable/jetbrains-mono';
import '../styles.css';
import { ArrowLeft, Blocks, Cpu, PencilRuler, Waypoints, createIcons } from 'lucide';
import { BUILDER_READY, mount as mountBuilder, type EditorTab } from './builder';
import { mount as mountDiagram } from './diagram';
import { mount as mountHardware } from './hardware';
import { mount as mountPreview } from './preview';
import { createEditorState } from './selection';
import { mount as mountTable } from './table';

type Tab = EditorTab;
const TABS: readonly Tab[] = BUILDER_READY ? ['builder', 'robot', 'diagram', 'hardware'] : ['robot', 'diagram', 'hardware'];

/** The tab a URL hash names (`#diagram`), or the first. */
function tabFromHash(hash: string): Tab {
  const name = hash.replace(/^#/, '');
  return (TABS as readonly string[]).includes(name) ? (name as Tab) : TABS[0]!;
}

const tabListeners: ((tab: Tab) => void)[] = [];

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
  for (const listener of tabListeners) listener(tab);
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

/** The *Builder* tab and its panel, first in the tab list (only once the builder has landed). */
function addBuilderTab(): HTMLElement {
  const robotTab = document.getElementById('tab-robot')!;
  const tab = document.createElement('button');
  tab.id = 'tab-builder';
  tab.type = 'button';
  tab.className = robotTab.className;
  tab.setAttribute('role', 'tab');
  tab.setAttribute('aria-controls', 'panel-builder');
  tab.innerHTML = '<i data-lucide="blocks" class="h-4 w-4" aria-hidden="true"></i> Builder';
  robotTab.before(tab);
  const panel = document.createElement('section');
  panel.id = 'panel-builder';
  panel.setAttribute('role', 'tabpanel');
  panel.setAttribute('aria-labelledby', 'tab-builder');
  panel.tabIndex = 0;
  panel.hidden = true;
  const host = document.createElement('div');
  host.id = 'editor-builder';
  panel.append(host);
  document.getElementById('panel-robot')!.before(panel);
  return host;
}

function start(): void {
  const builderHost = BUILDER_READY ? addBuilderTab() : null;
  createIcons({ icons: { ArrowLeft, Blocks, Cpu, PencilRuler, Waypoints } });
  if (new URLSearchParams(location.search).get('theme') === 'light') {
    document.documentElement.classList.replace('dark', 'light');
  }
  const state = createEditorState();
  const table = mountTable(document.getElementById('editor-table')!, state);
  const preview = document.getElementById('editor-preview')!;
  mountPreview(preview, state);
  // The 3D preview (P6-T7) fetches `state.preview` once per edit; the diagram only draws it.
  mountDiagram(document.getElementById('editor-diagram')!, state, { fetchPreview: false });
  mountHardware(document.getElementById('editor-hardware')!, state);
  if (builderHost) {
    mountBuilder(builderHost, {
      state,
      showTab: (tab) => showTab(tab, false),
      onTab: (listener) => tabListeners.push(listener),
      table,
      preview,
    });
  }
  wireTabs();
  showTab(tabFromHash(location.hash), false);
}

start();
