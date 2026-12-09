/**
 * The robot builder, the editor's start view (Phase 7, ADR-0023, P7-T13).
 *
 * Pick a template, then shape the build list (Base → joints → end effector):
 * insert modules with +, reorder, duplicate, delete, set each joint's D-H row
 * with sliders, pick a tool and a mount. Every change is one undo step
 * (Ctrl+Z / Ctrl+Y, 100 steps). The backend turns each change into a robot
 * file with parts and collision shapes (`POST /api/editor/builder/parts`) and
 * measures it (`POST /api/editor/stats`); the browser computes no kinematics
 * (ADR-0001). The draft is the editor's shared one, so the Robot, Diagram and
 * Hardware tabs follow it; open and save go through the Robot tab's table.
 */
import { CircleCheck, CircleExclamationPoint, FileUp, Info, Play, Redo2, Save, Undo2 } from 'lucide';
import type { BuilderCatalogEntry, BuilderCatalogJson, BuilderPartsResult, DraftStatsJson, EditorDraft, EditorProblem } from '../../api/messages';
import { builderParts, draftStats, fetchBuilderCatalog, importV74, saveTryDraft } from '../../api/rest';
import { el, icon } from '../table/dom';
import { catalogIcon } from './icons';
import type { BuilderContext, EditorTab } from './index';
import { History, armJoints, isBuilderDraft } from './model';
import { StatsView, type StatRow } from './stats';
import { LatestSync } from './sync';
import { buildList, panel, type BuilderActions, type Selected } from './views';
import './builder.css';

/** The builder's test hook, for Playwright (tests/e2e/builder.spec.ts). */
export interface BuilderTestHook {
  /** Nothing waiting: parts and stats are up to date with the draft. */
  idle(): boolean;
  undoSteps(): number;
  stats(): StatRow[];
  warnings(): EditorProblem[];
}

declare global {
  interface Window {
    __builder?: BuilderTestHook;
  }
}

const STATS_DELAY_MS = 250;

function message(err: unknown): string {
  return err instanceof Error ? err.message : String(err);
}

function isTyping(target: EventTarget | null): boolean {
  if (!(target instanceof HTMLElement)) return false;
  if (target.isContentEditable) return true;
  if (target instanceof HTMLTextAreaElement || target instanceof HTMLSelectElement) return true;
  return target instanceof HTMLInputElement && !['range', 'button', 'checkbox', 'radio'].includes(target.type);
}

export function mount(host: HTMLElement, ctx: BuilderContext): void {
  new Builder(host, ctx);
}

class Builder implements BuilderActions {
  catalog: BuilderCatalogJson = {
    templates: [],
    modules: [],
    tools: [],
    bases: [],
    mounts: [],
    link_styles: [],
    linear_styles: [],
    paint_schemes: [],
    colours: {},
    finishes: [],
    limits: { moving_joints: 8, parts: 12 },
  };
  /** The newest draft (the shared one, or a change still waiting for its parts). */
  private latest: EditorDraft | null;
  /** Drafts the backend generated (their parts are up to date). */
  private readonly generated = new WeakSet<EditorDraft>();
  private readonly history = new History<EditorDraft>();
  /** The draft before a slider drag started: one undo step when it settles. */
  private dragBase: EditorDraft | null = null;
  private selected: Selected = { kind: 'base' };
  private warnings: EditorProblem[] = [];
  private visible = false;
  /** The table's origin last seen: another robot opened clears undo and the stat arrows. */
  private origin: unknown;
  private compareStats = false;
  private statsTimer: ReturnType<typeof setTimeout> | null = null;

  private readonly parts: LatestSync<EditorDraft, BuilderPartsResult>;
  private readonly statsSync: LatestSync<EditorDraft, DraftStatsJson>;

  private readonly templates = el('div', { class: 'bd-templates' });
  private readonly templatesBox = el('details', { class: 'card bd-card bd-templates-card', open: true });
  private readonly list = el('div', { class: 'bd-list-wrap' });
  private readonly detail = el('section', { class: 'card bd-card bd-panel', 'aria-label': 'Selected part' });
  private readonly empty = el('p', { class: 'bd-empty' });
  private readonly status = el('div', { class: 'bd-status', role: 'status', 'aria-live': 'polite' });
  private readonly warningBox = el('div', { class: 'bd-warnings', 'aria-live': 'polite' });
  private readonly stats = new StatsView();
  private readonly undoButton = el('button', { type: 'button', class: 'ed-btn', title: 'Undo (Ctrl+Z)', disabled: true }, icon(Undo2), 'Undo');
  private readonly redoButton = el('button', { type: 'button', class: 'ed-btn', title: 'Redo (Ctrl+Y)', disabled: true }, icon(Redo2), 'Redo');
  private readonly saveButton = el('button', { type: 'button', class: 'ed-btn', id: 'bd-save' }, icon(Save), 'Save');
  private readonly tryButton = el('button', { type: 'button', class: 'ed-btn ed-btn-primary', id: 'bd-try' }, icon(Play), 'Try in the simulator');
  private readonly importInput = el('input', { type: 'file', accept: '.json,application/json', hidden: true, id: 'bd-import-file' });
  private readonly previewSlot = el('div', { class: 'bd-preview-slot' });
  private readonly previewHome: { parent: ParentNode | null; next: Node | null };

  constructor(
    private readonly host: HTMLElement,
    private readonly ctx: BuilderContext,
  ) {
    this.latest = ctx.state.draft.get();
    this.origin = ctx.table.origin();
    this.previewHome = { parent: ctx.preview.parentNode, next: ctx.preview.nextSibling };
    this.parts = new LatestSync(
      (draft) => builderParts(draft),
      (reply, input) => this.onParts(reply, input),
      (err, input) => this.onPartsError(err, input),
    );
    this.statsSync = new LatestSync(
      (draft) => draftStats(draft),
      (reply, input) => {
        if (input !== this.ctx.state.draft.get()) return;
        this.stats.show(reply, this.compareStats);
        this.compareStats = true;
      },
      (err) => this.stats.unavailable(`No stats: ${message(err)}`),
    );
    this.layout();
    ctx.state.draft.subscribe((draft) => this.onDraft(draft));
    ctx.onTab((tab) => this.onTab(tab));
    document.addEventListener('keydown', (event) => this.onKey(event));
    window.__builder = {
      idle: () => this.parts.idle && this.statsSync.idle && this.statsTimer === null && this.latest === this.ctx.state.draft.get(),
      undoSteps: () => this.history.size,
      stats: () => this.stats.rows,
      warnings: () => [...this.warnings],
    };
    void this.loadCatalog();
  }

  // -------------------------------------------------------------------------
  // BuilderActions

  draft(): EditorDraft {
    return this.latest ?? {};
  }

  commit(next: EditorDraft): void {
    const before = this.dragBase ?? this.latest;
    this.dragBase = null;
    if (next === before) return;
    if (before) this.history.push(before);
    this.apply(next);
  }

  live(next: EditorDraft): void {
    this.dragBase ??= this.latest;
    this.apply(next, false);
  }

  settle(): void {
    if (!this.dragBase) return;
    if (this.dragBase !== this.latest) this.history.push(this.dragBase);
    this.dragBase = null;
    this.render();
  }

  select(selected: Selected): void {
    this.selected = selected;
    const joint = selected.kind === 'joint' && this.latest ? armJoints(this.latest)[selected.pos] : undefined;
    this.ctx.state.selection.set(joint ? { name: joint.name, source: 'builder' } : null);
    this.render();
  }

  say(kind: 'ok' | 'error' | 'info', text: string, ...extra: Node[]): void {
    // State is never colour alone (UI_DESIGN.md §3): an icon and the words, like the table's messages.
    const glyph = kind === 'ok' ? CircleCheck : kind === 'error' ? CircleExclamationPoint : Info;
    this.status.replaceChildren(el('div', { class: `ed-say ed-say-${kind}` }, icon(glyph, 16), el('p', { class: 'm-0' }, text, ...extra)));
  }

  // -------------------------------------------------------------------------
  // Drafts

  /** Show `next` and ask for its parts; `redraw` false while a slider moves. */
  private apply(next: EditorDraft, redraw = true): void {
    this.latest = next;
    if (this.generated.has(next)) {
      this.parts.cancel();
      this.ctx.state.draft.set(next);
    } else {
      this.parts.request(next);
    }
    this.updateButtons();
    if (redraw) this.render();
    else this.renderList();
  }

  private onParts(reply: BuilderPartsResult, input: EditorDraft): void {
    if (input !== this.latest) return; // a newer change is on its way
    this.generated.add(reply.robot);
    this.latest = reply.robot;
    this.warnings = reply.warnings;
    this.ctx.state.draft.set(reply.robot);
    this.showWarnings();
  }

  private onPartsError(err: unknown, input: EditorDraft): void {
    if (input !== this.latest) return;
    this.say('error', `That change couldn't be built: ${message(err)}`);
    this.latest = this.ctx.state.draft.get();
    this.render();
  }

  /** The shared draft changed: ours (a parts reply), or another view's (the table, an open). */
  private onDraft(draft: EditorDraft | null): void {
    const origin = this.ctx.table.origin();
    if (origin !== this.origin) {
      this.origin = origin;
      this.history.clear();
      this.compareStats = false;
      this.selected = { kind: 'base' };
      this.warnings = [];
      this.showWarnings();
    }
    const own = draft === this.latest; // a parts reply: the arm, tool and base are as the panel shows them
    if (!own) {
      // another view changed it: our next step starts from here, and undo can go back
      if (this.latest && draft && isBuilderDraft(this.latest)) this.history.push(this.latest);
      this.latest = draft;
      this.parts.cancel();
      this.dragBase = null;
      if (draft && isBuilderDraft(draft) && !this.generated.has(draft) && this.visible) this.parts.request(draft);
    }
    this.updateButtons();
    if (this.visible) {
      if (own) this.renderList();
      else this.render();
      this.queueStats();
    }
  }

  private queueStats(): void {
    if (this.statsTimer !== null) clearTimeout(this.statsTimer);
    this.statsTimer = setTimeout(() => {
      this.statsTimer = null;
      const draft = this.ctx.state.draft.get();
      if (draft && isBuilderDraft(draft) && this.visible) this.statsSync.request(draft);
    }, STATS_DELAY_MS);
  }

  private undo(): void {
    if (this.dragBase) this.settle();
    const current = this.latest;
    if (!current) return;
    const previous = this.history.undo(current);
    if (previous) {
      this.apply(previous);
      this.say('info', 'Undone.');
    }
  }

  private redo(): void {
    const current = this.latest;
    if (!current) return;
    const next = this.history.redo(current);
    if (next) {
      this.apply(next);
      this.say('info', 'Redone.');
    }
  }

  // -------------------------------------------------------------------------
  // Templates, import, save, try

  private async loadCatalog(): Promise<void> {
    try {
      this.catalog = await fetchBuilderCatalog();
    } catch (err) {
      this.say('error', `The builder's catalog didn't load: ${message(err)}`);
      return;
    }
    this.templates.replaceChildren(...this.catalog.templates.map((t) => this.templateCard(t)));
    this.render();
  }

  private templateCard(template: BuilderCatalogEntry): HTMLButtonElement {
    const dof = Number(template['dof'] ?? 0);
    const card = el(
      'button',
      { type: 'button', class: 'bd-template', 'data-template': template.id },
      el('span', { class: 'bd-template-icon' }, icon(catalogIcon(template.icon), 22)),
      el('span', { class: 'bd-template-label' }, template.label),
      el('span', { class: 'bd-template-meta' }, `${dof} DOF`),
      template.blurb ? el('span', { class: 'bd-template-blurb' }, template.blurb) : null,
    );
    card.addEventListener('click', () => void this.pickTemplate(template));
    return card;
  }

  private async pickTemplate(template: BuilderCatalogEntry): Promise<void> {
    const draft = template['draft'];
    if (!draft || typeof draft !== 'object') return;
    if (!(await this.ctx.table.guard(`start from the ${template.label} template`))) return;
    const copy = structuredClone(draft) as EditorDraft;
    this.generated.add(copy);
    this.latest = copy;
    this.ctx.table.openDraft(copy, { kind: 'builder', label: template.label });
    this.templatesBox.open = false;
    this.select({ kind: 'base' });
    this.say('ok', `Started from the ${template.label} template. Pick a slot to change it.`);
  }

  private async importPicked(): Promise<void> {
    const file = this.importInput.files?.[0];
    this.importInput.value = '';
    if (!file) return;
    let data: unknown;
    try {
      data = JSON.parse(await file.text());
    } catch {
      this.say('error', `${file.name} isn't a JSON file.`);
      return;
    }
    try {
      const reply = await importV74(data);
      if (!(await this.ctx.table.guard(`import ${file.name}`))) return;
      this.generated.add(reply.robot);
      this.latest = reply.robot;
      this.ctx.table.openDraft(reply.robot, { kind: 'builder', label: file.name }, false);
      this.warnings = reply.warnings;
      this.showWarnings();
      this.templatesBox.open = false;
      this.select({ kind: 'base' });
      this.say('ok', `Imported ${file.name}.`);
    } catch (err) {
      this.say('error', `Not imported: ${message(err)}`);
    }
  }

  private async save(): Promise<void> {
    const result = await this.ctx.table.save(false);
    if ('name' in result) {
      // `data-open-robot`: the editor switches to Simulate in the same tab (editor/mount.ts).
      const href = `/?robot=${encodeURIComponent(result.name)}#/simulate`;
      this.say('ok', `Saved as ${result.name}. `, el('a', { href, class: 'ed-link', 'data-open-robot': result.name }, 'Open it in the simulator'));
    } else if (result.error) {
      this.say('error', `Not saved: ${result.error}`);
    }
  }

  /** Save a `.draft` (beside any saved robot, never over one) and open the simulator with it. */
  private async tryIt(): Promise<void> {
    const draft = this.ctx.state.draft.get();
    if (!draft || !isBuilderDraft(draft)) return;
    const name = typeof draft['name'] === 'string' && draft['name'] ? draft['name'] : 'my_robot';
    this.tryButton.disabled = true;
    try {
      const reply = await saveTryDraft(name, draft);
      const href = `/?robot=${encodeURIComponent(reply.name)}`;
      const open = this.ctx.openInSimulator;
      if (open) {
        // One app (Phase 8): switch to Simulate with the draft loaded; the link does the same.
        const link = el('a', { href, class: 'ed-link', id: 'bd-try-link' }, `Open ${reply.name} in the simulator`);
        link.addEventListener('click', (event) => {
          event.preventDefault();
          open(reply.name);
        });
        this.say('ok', 'Ready to try. ', link);
        open(reply.name);
      } else {
        const link = el('a', { href, target: '_blank', rel: 'noopener', class: 'ed-link', id: 'bd-try-link' }, `Open ${reply.name} in the simulator`);
        this.say('ok', 'Ready to try. ', link);
        window.open(href, '_blank', 'noopener');
      }
    } catch (err) {
      this.say('error', `Not ready to try: ${message(err)}`);
    } finally {
      this.updateButtons();
    }
  }

  // -------------------------------------------------------------------------
  // Tabs, keys

  private onTab(tab: EditorTab): void {
    this.visible = tab === 'builder';
    const preview = this.ctx.preview;
    if (this.visible) {
      this.previewSlot.append(preview);
      const draft = this.ctx.state.draft.get();
      if (draft && isBuilderDraft(draft) && !this.generated.has(draft) && draft === this.latest) this.parts.request(draft);
      this.render();
      this.queueStats();
    } else if (tab === 'robot' && preview.parentNode === this.previewSlot) {
      const { parent, next } = this.previewHome;
      if (parent) parent.insertBefore(preview, next && next.parentNode === parent ? next : null);
    }
  }

  private onKey(event: KeyboardEvent): void {
    if (!this.visible || !(event.ctrlKey || event.metaKey) || event.altKey || isTyping(event.target)) return;
    if (!this.host.checkVisibility()) return; // another place of the app is shown (Phase 8)
    const key = event.key.toLowerCase();
    if (key === 'z' && !event.shiftKey) {
      event.preventDefault();
      this.undo();
    } else if (key === 'y' || (key === 'z' && event.shiftKey)) {
      event.preventDefault();
      this.redo();
    }
  }

  // -------------------------------------------------------------------------
  // Layout and drawing

  private layout(): void {
    this.templatesBox.append(
      el(
        'summary',
        { class: 'bd-summary' },
        el('span', { class: 'section-title' }, 'Start from a template'),
        el('span', { class: 'ed-hint' }, 'Each one is a working robot you can reshape.'),
      ),
      this.templates,
    );
    this.undoButton.addEventListener('click', () => this.undo());
    this.redoButton.addEventListener('click', () => this.redo());
    this.saveButton.addEventListener('click', () => void this.save());
    this.tryButton.addEventListener('click', () => void this.tryIt());
    const importButton = el(
      'button',
      { type: 'button', class: 'ed-btn', title: 'Open a .dclab-robot.json file saved by the v7.4 Robot Builder' },
      icon(FileUp),
      'Import v7.4…',
    );
    importButton.addEventListener('click', () => this.importInput.click());
    this.importInput.addEventListener('change', () => void this.importPicked());
    const toRobot = el('button', { type: 'button', class: 'ed-link bd-link-button' }, 'Edit it as a D-H table');
    toRobot.addEventListener('click', () => this.ctx.showTab('robot'));
    const buildCard = el(
      'section',
      { class: 'card bd-card', 'aria-labelledby': 'bd-build-title' },
      el('div', { class: 'ed-head' }, el('h2', { class: 'section-title', id: 'bd-build-title' }, 'Build'), el('div', { class: 'ed-head-tools' }, this.undoButton, this.redoButton)),
      this.empty,
      this.list,
      el('div', { class: 'ed-toolbar' }, this.saveButton, this.tryButton, importButton, this.importInput),
      this.status,
      el('p', { class: 'ed-hint' }, 'The table, the diagram and the hardware setup follow every change. ', toRobot),
    );
    this.host.replaceChildren(
      el(
        'div',
        { class: 'bd-layout' },
        el('div', { class: 'bd-column' }, this.templatesBox, buildCard, this.detail),
        el('div', { class: 'bd-column bd-side' }, this.previewSlot, this.warningBox, this.stats.root),
      ),
    );
  }

  private updateButtons(): void {
    const ready = isBuilderDraft(this.latest);
    this.undoButton.disabled = !this.history.canUndo;
    this.redoButton.disabled = !this.history.canRedo;
    this.saveButton.disabled = !ready;
    this.tryButton.disabled = !ready;
  }

  /** Redraw the list; keep focus on the control with the same `data-key`. */
  private renderList(): void {
    const draft = this.latest;
    if (!draft || !isBuilderDraft(draft) || !this.catalog.templates.length) {
      this.list.replaceChildren();
      return;
    }
    this.keepFocus(this.list, () => this.list.replaceChildren(buildList(this, this.selected)));
  }

  private render(): void {
    const ready = isBuilderDraft(this.latest);
    this.empty.textContent = ready
      ? ''
      : this.catalog.templates.length
        ? "This robot wasn't made with the builder. Pick a template above (or import a v7.4 file) to build one; the Robot tab edits any robot as a D-H table."
        : 'Loading the builder…';
    this.empty.hidden = ready;
    if (!ready) this.templatesBox.open = true;
    this.renderList();
    this.detail.hidden = !ready || !this.catalog.templates.length;
    if (!this.detail.hidden) this.keepFocus(this.detail, () => this.detail.replaceChildren(panel(this, this.selected)));
    this.updateButtons();
  }

  private keepFocus(root: HTMLElement, draw: () => void): void {
    const active = document.activeElement;
    const key = active instanceof HTMLElement && root.contains(active) ? active.dataset['key'] : undefined;
    draw();
    if (key) root.querySelector<HTMLElement>(`[data-key="${CSS.escape(key)}"]`)?.focus();
  }

  private showWarnings(): void {
    this.warningBox.replaceChildren();
    if (!this.warnings.length) return;
    this.warningBox.append(
      el(
        'section',
        { class: 'card bd-card bd-warn', 'aria-labelledby': 'bd-warn-title' },
        el('h2', { class: 'section-title', id: 'bd-warn-title' }, 'Design checks'),
        el('ul', { class: 'bd-warn-list' }, ...this.warnings.map((w) => el('li', {}, w.message))),
      ),
    );
  }
}
