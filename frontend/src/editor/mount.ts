/**
 * The robot editor, mounted in the app's **Build** place (Phase 8 S1,
 * ADR-0031; before that its own page, `/editor.html`, ADR-0016). The shell
 * imports this module the first time Build is visited (`shell/places/build.ts`).
 *
 * Tabs (Builder, Robot, Diagram, Hardware) share one `EditorState`. Each
 * tab's view is a folder that mounts itself: `builder/` (Phase 7, ADR-0023,
 * the start view), `table/` and `preview/` (P6-T7), `diagram/` (P6-T8),
 * `hardware/` (P6-T10). The tab is the route's sub-path: `#/build/diagram`.
 * Kinematics stay in the backend (ADR-0001): views ask `api/rest.ts` for
 * frames and draw what comes back.
 *
 * The draft lives as long as the page: switching to another place keeps it,
 * and the table's `beforeunload` guard asks before a reload or a close loses
 * unsaved changes.
 */
import { drawIcons } from '../ui/icons';
import { BUILDER_READY, mount as mountBuilder, type EditorTab } from './builder';
import { mount as mountDiagram } from './diagram';
import { mount as mountHardware } from './hardware';
import { mount as mountPreview } from './preview';
import { createEditorState } from './selection';
import { mount as mountTable } from './table';
import '../shell/places/build.css';

type Tab = EditorTab;
const TABS: readonly Tab[] = BUILDER_READY ? ['builder', 'robot', 'diagram', 'hardware'] : ['robot', 'diagram', 'hardware'];

/** The tab a route sub-path names (`diagram`), or the first. */
export function tabFromSub(sub: string): Tab {
  const name = sub.split('/')[0] ?? '';
  return (TABS as readonly string[]).includes(name) ? (name as Tab) : TABS[0]!;
}

export interface EditorOptions {
  /** A tab was shown: the shell writes it into the route (`#/build/<tab>`). */
  onTabShown(tab: string): void;
  /** *Try in the simulator*: open this robot in the Simulate place. */
  openInSimulator(name: string): void;
}

export interface EditorHandle {
  /** Show the tab a route sub-path names. */
  show(sub: string): void;
}

const MARKUP = `
  <div role="tablist" aria-label="Editor views" class="build-tabs">
    <button id="tab-robot" role="tab" type="button" aria-selected="true" aria-controls="panel-robot" class="build-tab">
      <i data-lucide="pencil-ruler" class="icon" aria-hidden="true"></i> Robot
    </button>
    <button id="tab-diagram" role="tab" type="button" aria-selected="false" aria-controls="panel-diagram" tabindex="-1" class="build-tab">
      <i data-lucide="waypoints" class="icon" aria-hidden="true"></i> Diagram
    </button>
    <button id="tab-hardware" role="tab" type="button" aria-selected="false" aria-controls="panel-hardware" tabindex="-1" class="build-tab">
      <i data-lucide="cpu" class="icon" aria-hidden="true"></i> Hardware
    </button>
  </div>

  <section id="panel-robot" role="tabpanel" aria-labelledby="tab-robot" tabindex="0" class="build-panel build-split">
    <div id="editor-table" class="card build-card"></div>
    <div id="editor-preview" class="card build-card min-h-64"></div>
  </section>

  <section id="panel-diagram" role="tabpanel" aria-labelledby="tab-diagram" tabindex="0" class="build-panel" hidden>
    <div id="editor-diagram" class="card build-card"></div>
  </section>

  <section id="panel-hardware" role="tabpanel" aria-labelledby="tab-hardware" tabindex="0" class="build-panel" hidden>
    <div id="editor-hardware" class="card build-card"></div>
  </section>
`;

/** Build the editor inside `host` (the Build place's body). */
export function mountEditor(host: HTMLElement, options: EditorOptions): EditorHandle {
  host.innerHTML = MARKUP;
  const tabListeners: ((tab: Tab) => void)[] = [];

  /** WAI-ARIA tabs: one tab selected and focusable, its panel shown. */
  const showTab = (tab: Tab, focus: boolean): void => {
    for (const name of TABS) {
      const button = document.getElementById(`tab-${name}`)!;
      const panel = document.getElementById(`panel-${name}`)!;
      const on = name === tab;
      button.setAttribute('aria-selected', String(on));
      button.tabIndex = on ? 0 : -1;
      panel.hidden = !on;
      if (on && focus) button.focus();
    }
    options.onTabShown(tab);
    for (const listener of tabListeners) listener(tab);
  };

  const builderHost = BUILDER_READY ? addBuilderTab() : null;
  drawIcons();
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
      openInSimulator: options.openInSimulator,
    });
  }
  // *Saved as … Open it in the simulator* (table and builder): switch places in this tab, like *Try in the
  // simulator*, instead of loading the page again. A modified click (new tab or window) keeps the link.
  host.addEventListener('click', (event) => {
    const link = event.target instanceof Element ? event.target.closest<HTMLAnchorElement>('a[data-open-robot]') : null;
    if (!link || event.button !== 0 || event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
    event.preventDefault();
    options.openInSimulator(link.dataset['openRobot']!);
  });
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
  return { show: (sub) => showTab(tabFromSub(sub), false) };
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
  tab.innerHTML = '<i data-lucide="blocks" class="icon" aria-hidden="true"></i> Builder';
  robotTab.before(tab);
  const panel = document.createElement('section');
  panel.id = 'panel-builder';
  panel.setAttribute('role', 'tabpanel');
  panel.setAttribute('aria-labelledby', 'tab-builder');
  panel.tabIndex = 0;
  panel.className = 'build-panel';
  panel.hidden = true;
  const host = document.createElement('div');
  host.id = 'editor-builder';
  panel.append(host);
  document.getElementById('panel-robot')!.before(panel);
  return host;
}
