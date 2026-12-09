/**
 * The joint table (P6-T7, Phase 6 plan Step 4; docs/ROBOT_EDITOR.md):
 * start from a preset, edit each joint's D-H row (or origin) and limits in
 * degrees and millimetres, add, remove and reorder joints (revolute or
 * prismatic, up to 8), then Save, Save as, Import URDF or Export URDF. Leaving
 * with unsaved changes asks first.
 *
 * It owns the draft: every edit writes `state.draft` (the robot file as JSON),
 * and the 3D preview (`../preview/`), the kinematic diagram (`../diagram/`,
 * P6-T8) and the hardware setup (`../hardware/`, P6-T10) follow it. Clicking a
 * row selects its joint in `state.selection`, which the other views highlight;
 * a selection made elsewhere highlights the row here. The backend's problems
 * for the draft (`state.preview`) are shown next to their cells.
 */
import '../editor.css';
import {
  ArrowDown,
  Box,
  ArrowUp,
  CircleCheck,
  CircleExclamationPoint,
  FileDown,
  FileUp,
  Info,
  Plus,
  Save,
  SaveAll,
  Trash2,
} from 'lucide';
import type { EditorDraft, EditorPreview, RobotSummary } from '../../api/messages';
import { RestError, fetchUrdf, importUrdf, openDraft, saveRobot } from '../../api/rest';
import { fetchRobotList } from '../../robots/description';
import type { EditorState } from '../selection';
import { askSaveName, confirmDiscard } from './dialogs';
import { el, icon, srOnly, uid } from './dom';
import {
  AXES,
  DH_FIELDS,
  MAX_JOINTS,
  ORIGIN_FIELDS,
  addJoint,
  axisChoice,
  copyName,
  customTemplate,
  fieldKind,
  fieldText,
  isDh,
  jointTag,
  joints,
  moveJoint,
  movingJoints,
  problemCell,
  removeJoint,
  setAxis,
  setField,
  setName,
  setType,
  type Field,
  type JointFile,
  type JointType,
} from './draft';
import { STEP_ACCEPT, STEP_PICK_HINT, importStep } from '../cad';
import { URDF_PICK_HINT, base64, download, sortUrdfPick } from './files';
import { EditorSession, type DraftOrigin, type SaveResult, type TableApi } from './session';
import { cellHint, cellValue, type Quantity } from './units';

/** What the backend's preview reply carries beyond `EditorPreview` (P6-T6). */

const FIELD_LABEL: Record<Field, string> = {
  theta: 'θ',
  d: 'd',
  a: 'a',
  alpha: 'α',
  x: 'x',
  y: 'y',
  z: 'z',
  roll: 'roll',
  pitch: 'pitch',
  yaw: 'yaw',
  lower: 'lower limit',
  upper: 'upper limit',
};

const TYPE_LABEL: Record<JointType, string> = {
  revolute: 'Revolute',
  prismatic: 'Prismatic',
  continuous: 'Continuous',
  fixed: 'Fixed',
};

/** The badge of a draft with no unsaved changes, by where it came from. */
const CLEAN_CHIP: Record<DraftOrigin['kind'], string> = {
  new: 'Not saved yet',
  builtin: 'Built-in, unchanged',
  user: 'Saved',
  urdf: 'Imported',
  builder: 'Not saved yet',
};

const unitOf = (kind: Quantity): string => (kind === 'angle' ? '°' : 'mm');

type FocusMark = { key: string; start: number | null; end: number | null };

/** The table's test hook, for Playwright (tests/e2e/editor.spec.ts). */
export interface EditorTestHook {
  state: EditorState;
  dirty(): boolean;
  origin(): DraftOrigin;
}

declare global {
  interface Window {
    __editor?: EditorTestHook;
  }
}

export type { SaveResult, TableApi } from './session';

export function mount(root: HTMLElement, state: EditorState): TableApi {
  return new JointTable(root, state);
}

class JointTable implements TableApi {
  private readonly session: EditorSession;
  private robots: RobotSummary[] = [];
  /** Set while the table itself writes the draft from a cell, so it doesn't redraw under the cursor. */
  private writing = false;
  /** Cells whose text isn't a quantity: key -> hint. Cleared by a redraw. */
  private readonly localErrors = new Map<string, string>();

  private readonly picker = el('select', { class: 'ed-input ed-select ed-input-wide', id: 'ed-start-from' });
  private readonly where = el('p', { class: 'ed-where' });
  private readonly chip = el('span', { class: 'ed-chip' });
  private readonly status = el('div', { class: 'ed-status', role: 'status', 'aria-live': 'polite' });
  private readonly titleInput = el('input', {
    class: 'ed-input ed-input-wide',
    id: 'ed-title',
    type: 'text',
    autocomplete: 'off',
  });
  private readonly count = el('span', { class: 'ed-count' });
  private readonly addButton = el('button', { type: 'button', class: 'ed-btn ed-btn-primary' }, icon(Plus), 'Add joint');
  private readonly tbody = el('tbody');
  private readonly problems = el('div', { class: 'ed-problems', 'aria-live': 'polite' });
  private readonly exportButton = el('button', { type: 'button', class: 'ed-btn' }, icon(FileDown), 'Export URDF');
  private readonly exportHint = el('p', { class: 'ed-hint', id: uid('ed-export-hint') });
  private readonly fileInput = el('input', {
    type: 'file',
    accept: '.urdf,.xml,application/xml,text/xml,.stl,.obj,.glb',
    multiple: true,
    class: 'ed-sr',
    tabindex: -1,
    'aria-hidden': 'true',
    'data-testid': 'urdf-file',
  });
  /** *Import STEP…* (ADR-0032): one .step/.stp assembly; `../cad/` does the rest. */
  private readonly stepInput = el('input', {
    type: 'file',
    accept: STEP_ACCEPT,
    class: 'ed-sr',
    tabindex: -1,
    'aria-hidden': 'true',
    'data-testid': 'step-file',
  });

  constructor(
    private readonly root: HTMLElement,
    private readonly state: EditorState,
  ) {
    const start = customTemplate();
    this.session = new EditorSession(start, { kind: 'new' });
    this.build();
    state.draft.subscribe(() => {
      if (!this.writing) this.render();
      this.updateHeader();
    });
    state.preview.subscribe((preview) => this.showProblems(preview));
    state.selection.subscribe((selected) => this.showSelection(selected?.name ?? null, selected?.source !== 'table'));
    window.addEventListener('beforeunload', (event) => {
      if (!this.session.dirty(state.draft.get())) return;
      event.preventDefault();
      event.returnValue = ''; // older browsers need it set to ask
    });
    window.__editor = {
      state,
      dirty: () => this.session.dirty(state.draft.get()),
      origin: () => this.session.origin,
    };
    state.draft.set(start);
    void this.loadRobotList().then(() => {
      const wanted = new URLSearchParams(location.search).get('robot');
      if (wanted) void this.open(wanted, false);
    });
  }

  // -------------------------------------------------------------------------
  // Layout

  private build(): void {
    const saveButton = el('button', { type: 'button', class: 'ed-btn ed-btn-primary' }, icon(Save), 'Save');
    const saveAsButton = el('button', { type: 'button', class: 'ed-btn' }, icon(SaveAll), 'Save as…');
    const importButton = el('button', { type: 'button', class: 'ed-btn', title: URDF_PICK_HINT }, icon(FileUp), 'Import URDF…');
    saveButton.addEventListener('click', () => void this.save(false));
    saveAsButton.addEventListener('click', () => void this.save(true));
    importButton.addEventListener('click', () => void this.pickUrdf());
    const stepButton = el('button', { type: 'button', class: 'ed-btn', title: STEP_PICK_HINT, id: 'ed-import-step' }, icon(Box), 'Import STEP…');
    stepButton.addEventListener('click', () => {
      this.stepInput.value = '';
      this.stepInput.click();
    });
    this.stepInput.addEventListener('change', () => void this.importStepPicked());
    this.exportButton.addEventListener('click', () => void this.exportUrdf());
    this.exportButton.setAttribute('aria-describedby', this.exportHint.id);
    this.fileInput.addEventListener('change', () => void this.importPicked());
    this.addButton.addEventListener('click', () => this.edit((d) => addJoint(d)));
    this.picker.addEventListener('change', () => void this.pick());
    this.titleInput.addEventListener('input', () => {
      const draft = this.state.draft.get();
      if (draft) this.write({ ...draft, title: this.titleInput.value });
    });

    const head = (text: string, unit?: string, extra?: string) =>
      el('th', { scope: 'col', class: extra }, text, unit ? el('span', { class: 'ed-unit' }, ` ${unit}`) : null);
    const table = el(
      'table',
      { class: 'ed-table' },
      el(
        'caption',
        { class: 'ed-sr' },
        'Joints, from the base to the tool. D-H rows: θ and α in degrees, d and a in millimetres.',
      ),
      el(
        'thead',
        {},
        el(
          'tr',
          {},
          head('Joint'),
          head('Name'),
          head('Type'),
          head('θ', '°', 'ed-col-num'),
          head('d', 'mm', 'ed-col-num'),
          head('a', 'mm', 'ed-col-num'),
          head('α', '°', 'ed-col-num'),
          head('Lower', undefined, 'ed-col-num'),
          head('Upper', undefined, 'ed-col-num'),
          el('th', { scope: 'col' }, srOnly('Actions')),
        ),
      ),
      this.tbody,
    );

    this.root.replaceChildren(
      el('div', { class: 'ed-head' }, el('h2', { class: 'section-title' }, 'Robot'), this.chip),
      this.where,
      el(
        'div',
        { class: 'ed-fields' },
        el('div', { class: 'ed-field' }, el('label', { class: 'ed-label', for: this.picker.id }, 'Start from'), this.picker),
        el('div', { class: 'ed-field' }, el('label', { class: 'ed-label', for: this.titleInput.id }, 'Title'), this.titleInput),
      ),
      el(
        'div',
        { class: 'ed-toolbar', role: 'group', 'aria-label': 'Robot file' },
        saveButton,
        saveAsButton,
        importButton,
        stepButton,
        this.exportButton,
        this.fileInput,
        this.stepInput,
      ),
      this.exportHint,
      this.status,
      el(
        'div',
        { class: 'ed-head ed-joints-head' },
        el('h3', { class: 'section-title' }, 'Joints ', this.count),
        this.addButton,
      ),
      el('div', { class: 'ed-table-wrap' }, table),
      el(
        'p',
        { class: 'ed-hint' },
        icon(Info, 14),
        ' Each D-H row starts from the previous frame: turn θ about z, move d along z, move a along x, turn α about x. ' +
          'The joint adds to θ (R) or to d (P).',
      ),
      this.problems,
    );
  }

  // -------------------------------------------------------------------------
  // Drawing

  private render(): void {
    const draft = this.state.draft.get() ?? {};
    const focus = this.focusMark();
    this.localErrors.clear();
    this.tbody.replaceChildren(...joints(draft).map((joint, i) => this.row(draft, joint, i)));
    const moving = movingJoints(draft).length;
    this.count.textContent = `· ${moving} of ${MAX_JOINTS}`;
    this.addButton.disabled = moving >= MAX_JOINTS;
    this.addButton.title = moving >= MAX_JOINTS ? `A robot has at most ${MAX_JOINTS} moving joints` : '';
    if (document.activeElement !== this.titleInput) this.titleInput.value = String(draft['title'] ?? '');
    this.showSelection(this.state.selection.get()?.name ?? null, false);
    this.showProblems(this.state.preview.get());
    this.restoreFocus(focus);
  }

  private row(draft: EditorDraft, joint: JointFile, index: number): HTMLTableRowElement {
    const tag = jointTag(draft, index);
    const who = `${tag} (${joint.name})`;
    const list = joints(draft);
    const moving = movingJoints(draft).length;
    const tr = el('tr', { 'data-row': index, 'data-joint': joint.name });
    tr.addEventListener('focusin', () => this.select(joint.name));
    tr.addEventListener('click', () => this.select(joint.name));

    const pick = el(
      'button',
      { type: 'button', class: 'ed-tag', 'aria-pressed': 'false', 'data-key': `${index}:pick` },
      tag,
      srOnly(`, select ${joint.name}`),
    );

    const name = el('input', {
      class: 'ed-input ed-input-name',
      type: 'text',
      value: joint.name,
      'aria-label': `${tag} name`,
      'data-key': `${index}:name`,
      autocomplete: 'off',
      spellcheck: 'false',
    });
    name.addEventListener('change', () => {
      const value = name.value.trim();
      if (!value || value === joint.name) return;
      const selected = this.state.selection.get()?.name === joint.name;
      this.edit((d) => setName(d, index, value));
      if (selected) this.state.selection.set({ name: value, source: 'table' });
    });

    const type = el('select', { class: 'ed-input ed-select', 'aria-label': `${tag} type`, 'data-key': `${index}:type` });
    const types: JointType[] = ['revolute', 'prismatic'];
    if (!types.includes(joint.type)) types.push(joint.type);
    for (const t of types) type.append(el('option', { value: t, selected: t === joint.type }, TYPE_LABEL[t]));
    type.addEventListener('change', () => this.edit((d) => setType(d, index, type.value as JointType)));

    const geometry: HTMLTableCellElement[] = isDh(joint)
      ? DH_FIELDS.map((f) => el('td', { class: 'ed-col-num' }, this.numberInput(joint, index, f, tag)))
      : [el('td', { colspan: 4, class: 'ed-origin' }, ...this.originInputs(joint, index, tag))];

    const limits: HTMLTableCellElement[] =
      joint.type === 'revolute' || joint.type === 'prismatic'
        ? (['lower', 'upper'] as const).map((f) =>
            el(
              'td',
              { class: 'ed-col-num' },
              el(
                'span',
                { class: 'ed-with-unit' },
                this.numberInput(joint, index, f, tag),
                el('span', { class: 'ed-unit', 'aria-hidden': 'true' }, unitOf(fieldKind(f, joint.type))),
              ),
            ),
          )
        : [el('td', { colspan: 2, class: 'ed-muted' }, joint.type === 'continuous' ? 'no stops' : '—')];

    const up = this.iconButton(ArrowUp, `Move ${who} up`, `${index}:up`, index === 0);
    const down = this.iconButton(ArrowDown, `Move ${who} down`, `${index}:down`, index === list.length - 1);
    const lastMoving = joint.type !== 'fixed' && moving <= 1;
    const remove = this.iconButton(Trash2, `Remove ${who}`, `${index}:remove`, lastMoving);
    if (lastMoving) remove.title = 'A robot needs at least one moving joint';
    up.addEventListener('click', () => this.edit((d) => moveJoint(d, index, -1), `${index - 1}:up`));
    down.addEventListener('click', () => this.edit((d) => moveJoint(d, index, 1), `${index + 1}:down`));
    remove.addEventListener('click', () => {
      const selected = this.state.selection.get()?.name === joint.name;
      if (selected) this.state.selection.set(null);
      this.edit((d) => removeJoint(d, index), `${Math.max(0, index - 1)}:pick`);
    });

    tr.append(
      el('th', { scope: 'row' }, pick),
      el('td', {}, name),
      el('td', {}, type),
      ...geometry,
      ...limits,
      el('td', {}, el('div', { class: 'ed-actions' }, up, down, remove)),
    );
    return tr;
  }

  /** An origin row's x y z (mm), roll pitch yaw (°) and axis, in one cell. */
  private originInputs(joint: JointFile, index: number, tag: string): Node[] {
    const group = (label: string, fields: readonly Field[], unit: string) =>
      el(
        'span',
        { class: 'ed-origin-group', role: 'group', 'aria-label': `${tag} ${label}` },
        el('span', { class: 'ed-origin-label', 'aria-hidden': 'true' }, label),
        ...fields.map((f) => this.numberInput(joint, index, f, tag, true)),
        el('span', { class: 'ed-unit', 'aria-hidden': 'true' }, unit),
      );
    const out: Node[] = [
      el(
        'span',
        { class: 'ed-form-badge', title: 'Placed by an origin (x y z, roll pitch yaw) and an axis, not a D-H row' },
        'origin',
      ),
      group('xyz', ORIGIN_FIELDS.slice(0, 3), 'mm'),
      group('rpy', ORIGIN_FIELDS.slice(3), '°'),
    ];
    if (joint.type !== 'fixed') {
      const axis = el('select', {
        class: 'ed-input ed-select ed-select-axis',
        'aria-label': `${tag} axis`,
        'data-key': `${index}:axis`,
      });
      const at = axisChoice(joint);
      if (at === null) axis.append(el('option', { value: '', selected: true }, `[${(joint.axis ?? []).join(', ')}]`));
      AXES.forEach((a, i) => axis.append(el('option', { value: String(i), selected: i === at }, a.label)));
      axis.addEventListener('change', () => {
        const choice = AXES[Number(axis.value)];
        if (choice) this.edit((d) => setAxis(d, index, choice.axis));
      });
      out.push(
        el(
          'span',
          { class: 'ed-origin-group' },
          el('span', { class: 'ed-origin-label', 'aria-hidden': 'true' }, 'axis'),
          axis,
        ),
      );
    }
    return out;
  }

  private numberInput(joint: JointFile, index: number, field: Field, tag: string, compact = false): HTMLInputElement {
    const kind = fieldKind(field, joint.type);
    const key = `${index}:${field}`;
    const input = el('input', {
      class: compact ? 'ed-input ed-num ed-num-compact' : 'ed-input ed-num',
      type: 'text',
      inputmode: 'decimal',
      value: fieldText(joint, field),
      'aria-label': `${tag} ${FIELD_LABEL[field]} (${kind === 'angle' ? 'degrees' : 'millimetres'})`,
      'data-key': key,
      'data-row': index,
      'data-field': field,
      autocomplete: 'off',
      spellcheck: 'false',
    });
    input.addEventListener('input', () => {
      const value = cellValue(input.value, kind);
      if (value === null) {
        this.localErrors.set(key, cellHint(kind));
        this.markInput(input, cellHint(kind));
        return;
      }
      this.localErrors.delete(key);
      this.markInput(input, null);
      const draft = this.state.draft.get();
      if (draft) this.write(setField(draft, index, field, value));
    });
    input.addEventListener('keydown', (event) => {
      if (event.key === 'Enter') input.blur();
    });
    return input;
  }

  private iconButton(node: Parameters<typeof icon>[0], label: string, key: string, disabled: boolean): HTMLButtonElement {
    return el(
      'button',
      { type: 'button', class: 'ed-icon-btn', 'aria-label': label, title: label, 'data-key': key, disabled },
      icon(node),
    );
  }

  /**
   * Mark a cell invalid: a typing mistake gets its hint under the cell; a
   * backend problem (`listed`: the id of its line in the problem list) only
   * points there, so rows keep their height.
   */
  private markInput(input: HTMLInputElement, problem: string | null, listed?: string): void {
    const id = `ed-cell-${(input.dataset['key'] ?? '').replace(':', '-')}-problem`;
    let hint = document.getElementById(id);
    if (problem !== null && listed) {
      hint?.remove();
      input.setAttribute('aria-invalid', 'true');
      input.setAttribute('aria-describedby', listed);
      input.title = problem;
      return;
    }
    input.removeAttribute('title');
    if (problem === null) {
      input.removeAttribute('aria-invalid');
      input.removeAttribute('aria-describedby');
      hint?.remove();
      return;
    }
    input.setAttribute('aria-invalid', 'true');
    if (!hint) {
      hint = el('span', { id, class: 'ed-cell-problem' });
      input.closest('td')?.append(hint);
    }
    hint.textContent = problem;
    input.setAttribute('aria-describedby', id);
  }

  private updateHeader(): void {
    const draft = this.state.draft.get();
    const dirty = this.session.dirty(draft);
    this.where.textContent = `Editing ${this.session.describe()}.`;
    this.chip.replaceChildren(
      icon(dirty ? CircleExclamationPoint : CircleCheck, 14),
      dirty ? 'Unsaved changes' : CLEAN_CHIP[this.session.origin.kind],
    );
    this.chip.classList.toggle('ed-chip-dirty', dirty);
    const exportName = this.session.exportName(draft);
    this.exportButton.disabled = exportName === null;
    this.exportHint.textContent =
      exportName === null ? 'Export URDF makes the file from the saved robot: save your changes first.' : '';
    this.syncPicker();
  }

  // -------------------------------------------------------------------------
  // Problems and selection

  private showProblems(preview: EditorPreview | null): void {
    for (const input of this.tbody.querySelectorAll<HTMLInputElement>('input[data-field]')) {
      this.markInput(input, this.localErrors.get(input.dataset['key']!) ?? null);
    }
    for (const tr of this.tbody.querySelectorAll('tr')) tr.classList.remove('ed-row-bad');
    const problems = preview?.problems ?? [];
    const warnings = preview?.warnings ?? [];
    for (const [i, problem] of problems.entries()) {
      const cell = problemCell(problem.path);
      if (!cell) continue;
      this.tbody.querySelector(`tr[data-row="${cell.row}"]`)?.classList.add('ed-row-bad');
      if (!cell.field) continue;
      const input = this.tbody.querySelector<HTMLInputElement>(
        `input[data-row="${cell.row}"][data-field="${cell.field}"]`,
      );
      if (input && !this.localErrors.has(input.dataset['key']!)) this.markInput(input, problem.message, `ed-problem-${i}`);
    }
    const n = problems.length;
    this.problems.replaceChildren(
      ...present(
      n
        ? el(
            'div',
            { class: 'ed-problem-box ed-problem-bad' },
            el(
              'p',
              { class: 'ed-problem-title' },
              icon(CircleExclamationPoint, 16),
              ` ${n} problem${n > 1 ? 's' : ''} to fix before saving`,
            ),
            el('ul', {}, ...problems.map((p, i) => el('li', { id: `ed-problem-${i}` }, p.message))),
          )
        : null,
      warnings.length
        ? el(
            'div',
            { class: 'ed-problem-box' },
            el('p', { class: 'ed-problem-title' }, icon(Info, 16), ' Notes'),
            el('ul', {}, ...warnings.map((w) => el('li', {}, w))),
          )
        : null,
      ),
    );
  }

  private select(name: string): void {
    if (this.state.selection.get()?.name !== name) this.state.selection.set({ name, source: 'table' });
  }

  private showSelection(name: string | null, scroll: boolean): void {
    for (const tr of this.tbody.querySelectorAll<HTMLTableRowElement>('tr')) {
      const on = tr.dataset['joint'] === name;
      tr.classList.toggle('ed-row-selected', on);
      tr.querySelector('.ed-tag')?.setAttribute('aria-pressed', String(on));
      if (on && scroll) tr.scrollIntoView({ block: 'nearest' });
    }
  }

  // -------------------------------------------------------------------------
  // Edits

  /** Write a draft the table made from a cell, without redrawing the table. */
  private write(draft: EditorDraft): void {
    this.writing = true;
    try {
      this.state.draft.set(draft);
    } finally {
      this.writing = false;
    }
  }

  /** Apply a structural edit and redraw; `focus` names the control to focus afterwards. */
  private edit(change: (draft: EditorDraft) => EditorDraft, focus?: string): void {
    const draft = this.state.draft.get();
    if (!draft) return;
    const next = change(draft);
    if (next === draft) return;
    this.state.draft.set(next);
    if (focus) this.restoreFocus({ key: focus, start: null, end: null });
  }

  private focusMark(): FocusMark | null {
    const active = document.activeElement;
    if (!(active instanceof HTMLElement) || !this.tbody.contains(active)) return null;
    const key = active.dataset['key'];
    if (!key) return null;
    const text = active instanceof HTMLInputElement && active.type === 'text';
    return { key, start: text ? active.selectionStart : null, end: text ? active.selectionEnd : null };
  }

  private restoreFocus(focus: FocusMark | null): void {
    if (!focus) return;
    let target = this.tbody.querySelector<HTMLElement>(`[data-key="${focus.key}"]`);
    if (target instanceof HTMLButtonElement && target.disabled) {
      target = this.tbody.querySelector(`[data-key="${focus.key.split(':')[0]}:pick"]`);
    }
    target ??= this.tbody.querySelector<HTMLElement>('[data-key$=":pick"]');
    target?.focus();
    if (target instanceof HTMLInputElement && focus.start !== null) target.setSelectionRange(focus.start, focus.end);
  }

  // -------------------------------------------------------------------------
  // Robots: open, save, import, export

  private async loadRobotList(): Promise<void> {
    try {
      this.robots = await fetchRobotList();
    } catch (err) {
      this.say('error', `The robot list couldn't be loaded: ${message(err)}`);
      this.robots = [];
    }
    const builtin = this.robots.filter((r) => r.source === 'builtin' && r.joints !== null);
    const mine = this.robots.filter((r) => r.source === 'user');
    this.picker.replaceChildren(
      ...present(
      el(
        'optgroup',
        { label: 'Start a new robot' },
        el('option', { value: 'new:custom' }, 'Custom arm: 3 joints in D-H rows'),
      ),
      el(
        'optgroup',
        { label: 'Built-in robots (presets)' },
        ...builtin.map((r) => el('option', { value: `builtin:${r.name}` }, `${r.title || r.name} · ${r.joints} joints`)),
      ),
      mine.length
        ? el(
            'optgroup',
            { label: 'Your robots' },
            ...mine.map((r) =>
              el('option', { value: `user:${r.name}` }, `${r.title || r.name}${r.joints === null ? ' (has problems)' : ''}`),
            ),
          )
        : null,
      ),
    );
    this.syncPicker();
  }

  /** The picker shows what is open; an import shows as "Imported: file". */
  private syncPicker(): void {
    const origin = this.session.origin;
    const value =
      origin.kind === 'new' ? 'new:custom' : 'name' in origin ? `${origin.kind}:${origin.name}` : origin.kind;
    this.picker.querySelector('option[value="urdf"]')?.remove();
    this.picker.querySelector('option[value="builder"]')?.remove();
    if (origin.kind === 'urdf') this.picker.prepend(el('option', { value: 'urdf' }, `Imported: ${origin.file}`));
    if (origin.kind === 'builder') this.picker.prepend(el('option', { value: 'builder' }, `Builder: ${origin.label}`));
    if ([...this.picker.options].some((o) => o.value === value)) this.picker.value = value;
  }

  private async pick(): Promise<void> {
    const value = this.picker.value;
    if (value === 'urdf' || value === 'builder') return;
    if (value === 'new:custom') {
      if (!(await this.guard('Starting a new robot'))) return this.syncPicker();
      this.openDraft(customTemplate(), { kind: 'new' });
      this.say('ok', 'Started a new robot from the custom arm.');
      return;
    }
    await this.open(value.slice(value.indexOf(':') + 1), true);
  }

  private async open(name: string, guard: boolean): Promise<void> {
    if (guard && !(await this.guard(`Opening ${name}`))) return this.syncPicker();
    try {
      const opened = await openDraft(name);
      this.openDraft(opened.robot, { kind: opened.source, name: opened.name });
      this.say('ok', `Opened ${opened.name}.`);
    } catch (err) {
      this.say('error', `${name} couldn't be opened: ${message(err)}`);
      this.syncPicker();
    }
  }

  origin(): DraftOrigin {
    return this.session.origin;
  }

  dirty(): boolean {
    return this.session.dirty(this.state.draft.get());
  }

  openDraft(draft: EditorDraft, origin: DraftOrigin, clean = true): void {
    this.session.open(draft, origin, clean);
    this.state.selection.set(null);
    this.state.draft.set(draft);
    this.updateHeader();
    this.setUrlRobot(origin.kind === 'user' || origin.kind === 'builtin' ? origin.name : null);
  }

  private setUrlRobot(name: string | null): void {
    const url = new URL(location.href);
    if (name) url.searchParams.set('robot', name);
    else url.searchParams.delete('robot');
    history.replaceState(history.state, '', url);
  }

  /** True when nothing unsaved would be lost, or the user agreed to lose it. */
  async guard(what: string): Promise<boolean> {
    return !this.session.dirty(this.state.draft.get()) || confirmDiscard(what);
  }

  async save(askName: boolean): Promise<SaveResult> {
    const draft = this.state.draft.get();
    if (!draft) return { error: null };
    let name = askName ? null : this.session.saveTarget(draft);
    if (name === null) {
      const builtin = new Set(this.robots.filter((r) => r.source === 'builtin').map((r) => r.name));
      const mine = new Set(this.robots.filter((r) => r.source === 'user').map((r) => r.name));
      const current = typeof draft['name'] === 'string' ? draft['name'] : '';
      const suggested =
        !current || builtin.has(current) ? copyName(current || 'my_robot', new Set([...builtin, ...mine])) : current;
      name = await askSaveName({ suggested, builtin, mine });
      if (name === null) return { error: null };
    }
    const named: EditorDraft = { ...draft, name, ...copyTitle(draft, name, this.robots) };
    try {
      await saveRobot(name, named);
    } catch (err) {
      this.say('error', `Not saved: ${message(err)}`);
      return { error: message(err) };
    }
    this.session.saved(named, name);
    this.state.draft.set(named);
    this.setUrlRobot(name);
    await this.loadRobotList();
    this.updateHeader();
    this.say(
      'ok',
      `Saved as ${name}. `,
      // `data-open-robot`: the editor switches to Simulate in the same tab (editor/mount.ts).
      el('a', { href: `/?robot=${encodeURIComponent(name)}#/simulate`, class: 'ed-link', 'data-open-robot': name }, 'Open it in the simulator'),
    );
    return { name };
  }

  private async importStepPicked(): Promise<void> {
    const file = this.stepInput.files?.[0];
    if (!file) return;
    await importStep(file, {
      draft: () => this.state.draft.get(),
      ensureSaved: async () => {
        const draft = this.state.draft.get();
        const target = this.session.saveTarget(draft);
        if (target && !this.session.dirty(draft)) return target;
        const saved = await this.save(target === null);
        return 'name' in saved ? saved.name : null;
      },
      opened: (robot, name, warnings, meshes) => {
        this.openDraft(robot, { kind: 'user', name }, true);
        const n = warnings.length;
        this.say(
          n ? 'info' : 'ok',
          `Added ${meshes} CAD mesh${meshes === 1 ? '' : 'es'} to ${name} and saved it. `,
          el('a', { href: `/?robot=${encodeURIComponent(name)}#/simulate`, class: 'ed-link', 'data-open-robot': name }, 'Open it in the simulator'),
          n ? details(`${n} note${n > 1 ? 's' : ''}`, warnings) : null,
        );
      },
      say: (kind, text) => this.say(kind, text),
    });
  }

  private async pickUrdf(): Promise<void> {
    if (!(await this.guard('Importing a URDF'))) return;
    this.fileInput.value = '';
    this.fileInput.click();
  }

  private async importPicked(): Promise<void> {
    const files = [...(this.fileInput.files ?? [])];
    if (!files.length) return;
    const pick = sortUrdfPick(files);
    if (typeof pick === 'string') {
      this.say('error', pick);
      return;
    }
    const file = pick.urdf;
    try {
      const meshes = Object.fromEntries(await Promise.all(pick.meshes.map(async (m) => [m.name, await base64(m)] as const)));
      const result = await importUrdf(await file.text(), meshes);
      this.openDraft(result.robot, { kind: 'urdf', file: file.name }, false);
      const n = result.warnings.length;
      this.say(
        n ? 'info' : 'ok',
        `Imported ${file.name}: ${movingJoints(result.robot).length} moving joints. Save it to keep it.`,
        n ? details(`${n} thing${n > 1 ? 's' : ''} didn't carry over`, result.warnings) : null,
      );
    } catch (err) {
      this.say('error', `${file.name} couldn't be imported: ${message(err)}`);
    }
  }

  private async exportUrdf(): Promise<void> {
    const name = this.session.exportName(this.state.draft.get());
    if (!name) return;
    try {
      const { text, warnings } = await fetchUrdf(name);
      download(`${name}.urdf`, text);
      const n = warnings.length;
      this.say(
        n ? 'info' : 'ok',
        `Exported ${name}.urdf.`,
        n ? details(`${n} thing${n > 1 ? 's' : ''} URDF can't say exactly`, warnings) : null,
      );
    } catch (err) {
      this.say('error', `${name}.urdf couldn't be made: ${message(err)}`);
    }
  }

  private say(kind: 'ok' | 'error' | 'info', text: string, ...extra: (Node | null)[]): void {
    const glyph = kind === 'ok' ? CircleCheck : kind === 'error' ? CircleExclamationPoint : Info;
    this.status.replaceChildren(
      el('div', { class: `ed-say ed-say-${kind}` }, icon(glyph, 16), el('div', {}, text, ...extra)),
    );
  }
}

/** The given nodes, without the nulls. */
function present<T extends Node>(...nodes: (T | null)[]): T[] {
  return nodes.filter((n): n is T => n !== null);
}

function details(summary: string, lines: readonly string[]): HTMLDetailsElement {
  return el(
    'details',
    { class: 'ed-details' },
    el('summary', {}, summary),
    el('ul', {}, ...lines.map((line) => el('li', {}, line))),
  );
}

function message(err: unknown): string {
  if (err instanceof RestError) return err.message;
  return err instanceof Error ? err.message : String(err);
}

/**
 * A copy saved under a new name keeps its source's title only if the user
 * changed it: an unchanged title gets the new name, so the robot picker can
 * tell the two apart (``Two-Link Planar Arm (my_arm)``).
 */
function copyTitle(draft: EditorDraft, name: string, robots: readonly RobotSummary[]): { title?: string } {
  const current = typeof draft['name'] === 'string' ? draft['name'] : '';
  const title = typeof draft['title'] === 'string' ? draft['title'] : '';
  if (!current || current === name || !title) return {};
  const source = robots.find((r) => r.name === current);
  return source && source.title === title ? { title: `${title} (${name})` } : {};
}
