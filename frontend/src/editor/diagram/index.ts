/**
 * The kinematic diagram: side, front and top views in SVG, from the backend's
 * frames (P6-T8, docs/PLAN-phase-6.md Step 4).
 *
 * `mount(root, state)` builds the view inside `root` (`#editor-diagram` on
 * `editor.html`). It draws `state.preview` (the frames `POST
 * /api/editor/preview` returns for `state.draft`) and follows
 * `state.selection`: a joint picked in another view is highlighted here, and
 * a joint clicked here (in a drawing or the frames table) becomes the
 * selection. It computes no pose (ADR-0001): `project.ts` only projects the
 * backend's points.
 *
 * Who asks the backend for the preview: whoever edits the draft sets
 * `state.preview` too; with `{ fetchPreview: true }` the diagram asks itself
 * whenever the draft changes. Until the editor has a draft or a preview, the
 * page's placeholder stays.
 */
import type { EditorDraft, EditorPreview } from '../../api/messages';
import { previewDraft } from '../../api/rest';
import type { EditorState } from '../selection';
import './diagram.css';
import { buildModel, fitModel, layoutView } from './layout';
import { VIEW_ORDER, VIEWS } from './project';
import { html, renderLegend, renderTable, renderView } from './render';

export interface DiagramOptions {
  /** Ask the backend for `state.preview` whenever `state.draft` changes (default false). */
  fetchPreview?: boolean;
}

export interface DiagramHandle {
  /** Stop following the state and empty `root`. */
  destroy(): void;
}

/** The diagram mounted on each element, so mounting again replaces it. */
const mounted = new WeakMap<HTMLElement, DiagramHandle>();

let instances = 0;

const text = (value: unknown): string | null => (typeof value === 'string' && value !== '' ? value : null);

/** Build the diagram inside `root`, following `state`. Mounting twice on one element replaces the first. */
export function mount(root: HTMLElement, state: EditorState, options: DiagramOptions = {}): DiagramHandle {
  mounted.get(root)?.destroy();
  const uid = `kd${++instances}`;
  const stops: (() => void)[] = [];
  let built = false;
  let drawn = false;

  const status = html('p', { class: 'kd-status', role: 'status' });
  const views = html('div', { class: 'kd-views' });
  const tableSlot = html('div', { class: 'kd-table-wrap' });
  const body = html(
    'div',
    { class: 'kd' },
    html('div', { class: 'kd-head' }, html('h2', { class: 'section-title' }, 'Kinematic diagram'), status),
    html(
      'p',
      { class: 'kd-intro' },
      'The robot as a textbook drawing, seen from the side, the front and the top, drawn from the joint frames the backend computes. Click a joint to select it.',
    ),
    views,
    html('div', { class: 'kd-foot' }, renderLegend(), tableSlot),
  );

  function build(): void {
    if (built) return;
    built = true;
    root.replaceChildren(body);
  }

  function say(message: string, tone: 'info' | 'warn' = 'info'): void {
    status.textContent = message;
    status.dataset['tone'] = tone;
  }

  function applySelection(): void {
    const name = state.selection.get()?.name ?? null;
    for (const el of body.querySelectorAll('[data-joint]')) {
      el.classList.toggle('is-selected', el.getAttribute('data-joint') === name);
    }
    for (const button of body.querySelectorAll<HTMLButtonElement>('button.kd-pick')) {
      button.setAttribute('aria-pressed', String(button.dataset['joint'] === name));
    }
  }

  function draw(preview: EditorPreview, draft: EditorDraft | null): void {
    const model = buildModel(preview, draft);
    const fit = fitModel(model);
    const figures = VIEW_ORDER.map((name) => {
      const view = VIEWS[name];
      return html(
        'figure',
        { class: 'kd-view' },
        html(
          'figcaption',
          {},
          html('span', { class: 'kd-view-title' }, `${view.title} view`),
          html('span', { class: 'kd-view-axes' }, `${view.axes.right} → · ${view.axes.up} ↑`),
        ),
        renderView(layoutView(model, view, fit), `${uid}-${name}`),
      );
    });
    // Keep the keyboard where it was when the table is rebuilt under it.
    const active = document.activeElement;
    const refocus = active instanceof HTMLButtonElement && tableSlot.contains(active) ? active.dataset['joint'] : undefined;
    views.replaceChildren(...figures);
    const baseLink = text(draft?.['base_link']) ?? preview.frames[0]?.name ?? 'base';
    tableSlot.replaceChildren(renderTable(model, baseLink));
    if (refocus !== undefined) {
      tableSlot.querySelector<HTMLButtonElement>(`button.kd-pick[data-joint="${CSS.escape(refocus)}"]`)?.focus();
    }
    const revolute = model.joints.filter((j) => j.kind === 'revolute').length;
    const n = model.joints.length;
    const title = text(draft?.['title']) ?? text(draft?.['name']) ?? 'The robot';
    say(`${title}: ${n} joint${n === 1 ? '' : 's'} (${revolute} revolute, ${n - revolute} prismatic)`);
    drawn = true;
    applySelection();
  }

  function update(): void {
    const preview = state.preview.get();
    const draft = state.draft.get();
    if (preview === null && draft === null && !built) return; // the page's placeholder stays
    build();
    if (preview === null) {
      if (!drawn) say('Waiting for the robot’s frames…');
      return; // keep the last drawing while a new preview is on its way
    }
    if (preview.problems.length > 0) {
      const first = preview.problems[0]!;
      const where = first.path ? ` (${first.path})` : '';
      const more = preview.problems.length > 1 ? ` (and ${preview.problems.length - 1} more)` : '';
      const shape = drawn ? ', so the drawing shows its last good shape' : '';
      say(`The robot doesn’t load yet${shape}: ${first.message}${where}${more}`, 'warn');
      return;
    }
    draw(preview, draft);
  }

  // A click on a joint, in a drawing or on its table button, selects it.
  body.addEventListener('click', (event) => {
    const target = event.target instanceof Element ? event.target.closest('.kd-joint, button.kd-pick') : null;
    const name = target?.getAttribute('data-joint');
    if (name) state.selection.set({ name, source: 'diagram' });
  });

  stops.push(state.preview.subscribe(update), state.draft.subscribe(update), state.selection.subscribe(applySelection));

  if (options.fetchPreview) {
    let seq = 0;
    let timer: ReturnType<typeof setTimeout> | undefined;
    const ask = (draft: EditorDraft | null): void => {
      clearTimeout(timer);
      const mine = ++seq;
      if (draft === null) return;
      timer = setTimeout(() => {
        previewDraft(draft).then(
          (preview) => {
            if (mine === seq) state.preview.set(preview);
          },
          (err: unknown) => {
            if (mine !== seq) return;
            build();
            say(`Couldn’t get the robot’s frames from the backend: ${err instanceof Error ? err.message : String(err)}`, 'warn');
          },
        );
      }, 30);
    };
    stops.push(state.draft.subscribe(ask), () => {
      seq++;
      clearTimeout(timer);
    });
    ask(state.draft.get());
  }

  update();

  const handle: DiagramHandle = {
    destroy() {
      for (const stop of stops.splice(0)) stop();
      if (built) root.replaceChildren();
      mounted.delete(root);
    },
  };
  mounted.set(root, handle);
  return handle;
}

/** The same as `mount`, under a name that reads well outside this folder. */
export const mountDiagram = mount;
