/**
 * The robot builder's views (Phase 7, ADR-0023): the build list (Base →
 * joints → end effector, with + between the slots) and the panel for the
 * selected slot (a joint's type, D-H sliders and limits; the end effector; the
 * base and mount; or the modules to insert). They read the builder's latest
 * draft and send every change through `BuilderActions`; the shell keeps undo,
 * asks the backend for the parts and redraws. No kinematics here (ADR-0001).
 */
import { ArrowDown, ArrowUp, Copy, Plus, Trash2 } from 'lucide';
import type { BuilderCatalogEntry, BuilderCatalogJson, EditorDraft } from '../../api/messages';
import { el, icon, uid } from '../table/dom';
import { fieldKind, fieldSi, type Field, type JointFile, type JointType } from '../table/draft';
import { deg, formatNumber, mm, toDisplay } from '../table/units';
import { catalogIcon } from './icons';
import {
  armJoints,
  armTag,
  baseOf,
  canAdd,
  duplicateJoint,
  groupOf,
  insertModule,
  jointLabel,
  moveJoint,
  removeJoint,
  setBase,
  setJointField,
  setJointLabel,
  setJointType,
  setStyles,
  setTool,
  stylesOf,
  toolOf,
  type EditResult,
  type MountType,
} from './model';

/** The slot the panel shows. */
export type Selected = { kind: 'base' } | { kind: 'tool' } | { kind: 'joint'; pos: number } | { kind: 'insert'; at: number };

export interface BuilderActions {
  readonly catalog: BuilderCatalogJson;
  /** The builder's latest draft (maybe still waiting for its parts). */
  draft(): EditorDraft;
  /** One undo step; the list and the panel are redrawn (focus kept by `data-key`). */
  commit(next: EditorDraft): void;
  /** A slider moving: shown at once, one undo step when it settles. */
  live(next: EditorDraft): void;
  settle(): void;
  select(selected: Selected): void;
  say(kind: 'ok' | 'error' | 'info', text: string): void;
}

const TYPES: { type: JointType; label: string }[] = [
  { type: 'revolute', label: 'Revolute' },
  { type: 'continuous', label: 'Continuous' },
  { type: 'prismatic', label: 'Prismatic' },
  { type: 'fixed', label: 'Fixed' },
];

const label = (list: readonly BuilderCatalogEntry[], id: string): string => list.find((e) => e.id === id)?.label ?? id;

function applyResult(actions: BuilderActions, result: EditResult, select?: Selected): void {
  if (result.error) {
    actions.say('error', result.error);
    return;
  }
  actions.commit(result.draft);
  if (select) actions.select(select);
}

// ---------------------------------------------------------------------------
// The build list

function iconButton(glyph: Parameters<typeof icon>[0], text: string, key: string, onClick: () => void, disabled = false): HTMLButtonElement {
  const button = el('button', { type: 'button', class: 'ed-icon-btn', 'aria-label': text, title: text, 'data-key': key, disabled }, icon(glyph));
  button.addEventListener('click', onClick);
  return button;
}

function insertSlot(actions: BuilderActions, at: number, selected: Selected): HTMLLIElement {
  const on = selected.kind === 'insert' && selected.at === at;
  const where = at === 0 ? 'after the base' : `after joint ${at}`;
  const button = el(
    'button',
    { type: 'button', class: 'bd-insert', 'aria-pressed': String(on), 'aria-label': `Insert a joint ${where}`, title: `Insert a joint ${where}`, 'data-key': `insert-${at}` },
    icon(Plus, 14),
  );
  button.addEventListener('click', () => actions.select({ kind: 'insert', at }));
  return el('li', { class: 'bd-slot bd-slot-insert' }, button);
}

function slotButton(text: Node[], key: string, on: boolean, onClick: () => void): HTMLButtonElement {
  const button = el('button', { type: 'button', class: 'bd-slot-main', 'aria-pressed': String(on), 'data-key': key });
  button.append(...text);
  button.addEventListener('click', onClick);
  return button;
}

/** The build list: Base, then each arm joint with + between, then the end effector. */
export function buildList(actions: BuilderActions, selected: Selected): HTMLOListElement {
  const draft = actions.draft();
  const { catalog } = actions;
  const list = el('ol', { class: 'bd-list', 'aria-label': 'Build list, from the base to the end effector' });
  const base = baseOf(draft);
  list.append(
    el(
      'li',
      { class: 'bd-slot' },
      slotButton(
        [
          el('span', { class: 'bd-tag' }, 'Base'),
          el('span', { class: 'bd-slot-text' }, `${label(catalog.bases, base.base)}, ${label(catalog.mounts, base.mount).toLowerCase()}${base.height ? ` at ${formatNumber(base.height)} mm` : ''}`),
        ],
        'base',
        selected.kind === 'base',
        () => actions.select({ kind: 'base' }),
      ),
    ),
    insertSlot(actions, 0, selected),
  );
  const arm = armJoints(draft);
  arm.forEach((joint, pos) => {
    const group = groupOf(draft, joint.name);
    const tag = armTag(draft, pos);
    const on = selected.kind === 'joint' && selected.pos === pos;
    const typeText = TYPES.find((t) => t.type === joint.type)?.label ?? joint.type;
    const main = slotButton(
      [
        el('span', { class: `bd-tag bd-tag-${joint.type}` }, tag),
        el('span', { class: 'bd-slot-text' }, jointLabel(joint)),
        el('span', { class: 'bd-slot-meta' }, group ? `${typeText} · ${label(catalog.modules, group.kind)}` : typeText),
      ],
      `joint-${pos}`,
      on,
      () => actions.select({ kind: 'joint', pos }),
    );
    const name = jointLabel(joint);
    const tools = el(
      'span',
      { class: 'bd-slot-tools' },
      iconButton(ArrowUp, `Move ${name} up`, `up-${pos}`, () => {
        actions.commit(moveJoint(actions.draft(), pos, pos - 1));
        actions.select({ kind: 'joint', pos: pos - 1 });
      }, pos === 0),
      iconButton(ArrowDown, `Move ${name} down`, `down-${pos}`, () => {
        actions.commit(moveJoint(actions.draft(), pos, pos + 1));
        actions.select({ kind: 'joint', pos: pos + 1 });
      }, pos === arm.length - 1),
      iconButton(Copy, `Duplicate ${name}`, `dup-${pos}`, () => applyResult(actions, duplicateJoint(actions.draft(), pos), { kind: 'joint', pos: pos + 1 })),
      iconButton(Trash2, `Delete ${name}`, `del-${pos}`, () =>
        applyResult(actions, removeJoint(actions.draft(), pos), { kind: 'joint', pos: Math.max(0, Math.min(pos, arm.length - 2)) }),
      ),
    );
    list.append(
      el('li', { class: `bd-slot${group && !group.first ? ' bd-slot-grouped' : ''}`, 'data-joint': joint.name }, main, tools),
      insertSlot(actions, pos + 1, selected),
    );
  });
  const tool = toolOf(draft);
  list.append(
    el(
      'li',
      { class: 'bd-slot' },
      slotButton(
        [
          el('span', { class: 'bd-tag' }, 'Tool'),
          el('span', { class: 'bd-slot-text' }, `${label(catalog.tools, tool.type)}, ${formatNumber(tool.length)} mm`),
        ],
        'tool',
        selected.kind === 'tool',
        () => actions.select({ kind: 'tool' }),
      ),
    ),
  );
  return list;
}

// ---------------------------------------------------------------------------
// Small controls

function field(text: string, control: HTMLElement, hint?: string): HTMLElement {
  const id = control.id || uid('bd-field');
  control.id = id;
  return el('div', { class: 'ed-field' }, el('label', { class: 'ed-label', for: id }, text), control, hint ? el('p', { class: 'ed-hint' }, hint) : null);
}

/** A group of toggle buttons, one pressed. */
function choices<T extends string>(name: string, items: { id: T; label: string; icon?: unknown; title?: string }[], current: string, onPick: (id: T) => void): HTMLElement {
  const group = el('div', { class: 'bd-choices', role: 'group', 'aria-label': name });
  for (const item of items) {
    const button = el(
      'button',
      { type: 'button', class: 'bd-choice', 'aria-pressed': String(item.id === current), title: item.title ?? null, 'data-choice': item.id },
      item.icon !== undefined ? icon(catalogIcon(item.icon), 16) : null,
      item.label,
    );
    button.addEventListener('click', () => {
      if (item.id !== current) onPick(item.id);
    });
    group.append(button);
  }
  return group;
}

interface SliderSpec {
  label: string;
  value: number;
  min: number;
  max: number;
  step: number;
  unit: string;
  /** Snap buttons (display units). */
  snaps?: number[];
  /** While dragging. */
  onLive(value: number): void;
  /** Settled (drag ended, a number typed, a snap). */
  onCommit(value: number | null): void;
}

/** A labelled slider with a number box (and snaps): the range clamps, the box doesn't. */
function slider(spec: SliderSpec, key: string): HTMLElement {
  const id = uid('bd-slider');
  const range = el('input', {
    type: 'range',
    class: 'bd-range',
    min: spec.min,
    max: spec.max,
    step: spec.step,
    value: String(spec.value),
    'aria-label': spec.label,
    'data-key': `${key}-range`,
  });
  const box = el('input', {
    type: 'number',
    id,
    class: 'ed-input ed-num',
    step: 'any',
    value: formatNumber(spec.value),
    'data-key': `${key}-box`,
  });
  range.addEventListener('input', () => {
    box.value = range.value;
    spec.onLive(Number(range.value));
  });
  range.addEventListener('change', () => spec.onCommit(null));
  box.addEventListener('change', () => {
    const value = Number(box.value);
    if (box.value.trim() === '' || !Number.isFinite(value)) {
      box.setAttribute('aria-invalid', 'true');
      return;
    }
    box.removeAttribute('aria-invalid');
    range.value = String(value);
    spec.onCommit(value);
  });
  const snaps = spec.snaps?.length
    ? el(
        'div',
        { class: 'bd-snaps', role: 'group', 'aria-label': `Snap ${spec.label}` },
        ...spec.snaps.map((v) => {
          const b = el('button', { type: 'button', class: 'bd-snap', 'aria-label': `${spec.label}: ${v}${spec.unit}`, 'data-key': `${key}-snap-${v}` }, `${v}${spec.unit}`);
          b.addEventListener('click', () => spec.onCommit(v));
          return b;
        }),
      )
    : null;
  return el(
    'div',
    { class: 'bd-slider', 'data-field': key },
    el('label', { class: 'ed-label', for: id }, spec.label),
    el('span', { class: 'ed-with-unit' }, box, el('span', { class: 'ed-unit' }, spec.unit.trim())),
    range,
    snaps,
  );
}

// ---------------------------------------------------------------------------
// Panels

const DH_LABEL: Record<'theta' | 'd' | 'a' | 'alpha', string> = {
  theta: 'θ, turn about z',
  d: 'd, offset along z',
  a: 'a, length along x',
  alpha: 'α, twist about x',
};

/** A joint's panel: label, type, its D-H row as sliders, and its limits. */
function jointPanel(actions: BuilderActions, pos: number): HTMLElement {
  const draft = actions.draft();
  const joint = armJoints(draft)[pos];
  if (!joint) return el('p', { class: 'ed-hint' }, 'Pick a slot in the build list.');
  const tag = armTag(draft, pos);
  const name = el('input', { type: 'text', class: 'ed-input ed-input-wide', value: jointLabel(joint), maxlength: 40, autocomplete: 'off', 'data-key': 'joint-label' });
  name.addEventListener('change', () => {
    const text = name.value.trim();
    if (text) actions.commit(setJointLabel(actions.draft(), pos, text));
  });
  const type = choices(
    'Joint type',
    TYPES.map((t) => ({ id: t.type, label: t.label })),
    joint.type,
    (picked) => applyResult(actions, setJointType(actions.draft(), pos, picked)),
  );
  const sliders = el('div', { class: 'bd-sliders' });
  for (const f of ['theta', 'd', 'a', 'alpha'] as const) sliders.append(dhSlider(actions, joint, pos, f));
  const parts: (HTMLElement | null)[] = [
    el('h3', { class: 'bd-panel-title' }, `${tag}: ${jointLabel(joint)}`),
    field('Label', name),
    el('div', { class: 'ed-field' }, el('span', { class: 'ed-label' }, 'Type'), type),
    el('h4', { class: 'bd-sub' }, 'D-H row'),
    el(
      'p',
      { class: 'ed-hint' },
      joint.type === 'prismatic'
        ? 'Standard D-H: this joint slides along z; θ, d, a and α place the next joint.'
        : joint.type === 'fixed'
          ? 'Standard D-H: a fixed joint is a rigid step; θ, d, a and α place the next joint.'
          : 'Standard D-H: this joint turns about z; θ is its zero angle, then d, a and α place the next joint.',
    ),
    sliders,
    limitsBlock(actions, joint, pos),
  ];
  return el('div', { class: 'bd-panel-body' }, ...parts);
}

function dhSlider(actions: BuilderActions, joint: JointFile, pos: number, f: 'theta' | 'd' | 'a' | 'alpha'): HTMLElement {
  const kind = f === 'theta' || f === 'alpha' ? 'angle' : 'length';
  const value = toDisplay(fieldSi(joint, f) ?? 0, kind);
  const write = (v: number) => (kind === 'angle' ? deg(v) : mm(v));
  return slider(
    {
      label: DH_LABEL[f],
      value,
      min: kind === 'angle' ? -180 : -1000,
      max: kind === 'angle' ? 180 : 1000,
      step: kind === 'angle' ? 1 : 5,
      unit: kind === 'angle' ? '°' : ' mm',
      snaps: kind === 'angle' ? [0, 90, -90, 180] : undefined,
      onLive: (v) => actions.live(setJointField(actions.draft(), pos, f, write(v))),
      onCommit: (v) => (v === null ? actions.settle() : actions.commit(setJointField(actions.draft(), pos, f, write(v)))),
    },
    `dh-${f}`,
  );
}

function limitsBlock(actions: BuilderActions, joint: JointFile, pos: number): HTMLElement | null {
  if (joint.type === 'fixed') return null;
  if (joint.type === 'continuous') return el('p', { class: 'ed-hint' }, 'A continuous joint turns without limits.');
  const kind = fieldKind('lower', joint.type);
  const unit = kind === 'angle' ? '°' : 'mm';
  const box = (f: Field, text: string) => {
    const input = el('input', {
      type: 'number',
      class: 'ed-input ed-num',
      step: 'any',
      value: formatNumber(toDisplay(fieldSi(joint, f) ?? 0, kind)),
      'data-key': `limit-${f}`,
    });
    input.addEventListener('change', () => {
      const v = Number(input.value);
      if (input.value.trim() === '' || !Number.isFinite(v)) {
        input.setAttribute('aria-invalid', 'true');
        return;
      }
      actions.commit(setJointField(actions.draft(), pos, f, kind === 'angle' ? deg(v) : mm(v)));
    });
    return field(text, el('span', { class: 'ed-with-unit' }, input, el('span', { class: 'ed-unit' }, unit)));
  };
  // `field` labels the wrapper span's first input through its id
  const lower = box('lower', 'Lower limit');
  const upper = box('upper', 'Upper limit');
  for (const block of [lower, upper]) {
    const input = block.querySelector('input')!;
    const labelEl = block.querySelector('label')!;
    input.id = uid('bd-limit');
    labelEl.htmlFor = input.id;
  }
  return el('div', {}, el('h4', { class: 'bd-sub' }, 'Limits'), el('div', { class: 'bd-row' }, lower, upper));
}

/** The end effector: the tool, its length (flange to tool point) and, for a gripper, how open it is at home. */
function toolPanel(actions: BuilderActions): HTMLElement {
  const { catalog } = actions;
  const tool = toolOf(actions.draft());
  const entry = catalog.tools.find((t) => t.id === tool.type);
  const fingers = Number(entry?.['fingers'] ?? 0);
  const body = el(
    'div',
    { class: 'bd-panel-body' },
    el('h3', { class: 'bd-panel-title' }, 'End effector'),
    choices(
      'Tool',
      catalog.tools.map((t) => ({ id: t.id, label: t.label, icon: t.icon })),
      tool.type,
      (picked) => actions.commit(setTool(actions.draft(), { type: picked }, catalog.tools)),
    ),
    slider(
      {
        label: 'Length, flange to tool point',
        value: tool.length,
        min: 0,
        max: 400,
        step: 5,
        unit: ' mm',
        onLive: (v) => actions.live(setTool(actions.draft(), { length: v }, catalog.tools)),
        onCommit: (v) => (v === null ? actions.settle() : actions.commit(setTool(actions.draft(), { length: v }, catalog.tools))),
      },
      'tool-length',
    ),
  );
  if (fingers > 0) {
    body.append(
      slider(
        {
          label: 'Gripper open at home',
          value: Math.round(tool.grip * 100),
          min: 0,
          max: 100,
          step: 5,
          unit: '%',
          onLive: (v) => actions.live(setTool(actions.draft(), { grip: v / 100 }, catalog.tools)),
          onCommit: (v) => (v === null ? actions.settle() : actions.commit(setTool(actions.draft(), { grip: v / 100 }, catalog.tools))),
        },
        'tool-grip',
      ),
      el('p', { class: 'ed-hint' }, `${fingers} fingers: one moves, the others follow it (mimic joints).`),
    );
  }
  return body;
}

/** The base, the mount (floor, wall, ceiling) and its height, and the link and linear styles. */
function basePanel(actions: BuilderActions): HTMLElement {
  const { catalog } = actions;
  const draft = actions.draft();
  const base = baseOf(draft);
  const styles = stylesOf(draft);
  const select = (key: 'link' | 'linear', list: BuilderCatalogEntry[], text: string) => {
    const input = el('select', { class: 'ed-input ed-select ed-input-wide', 'data-key': `style-${key}` });
    for (const s of list) input.append(el('option', { value: s.id, selected: s.id === styles[key] }, s.label));
    input.addEventListener('change', () => actions.commit(setStyles(actions.draft(), { [key]: input.value })));
    return field(text, input);
  };
  return el(
    'div',
    { class: 'bd-panel-body' },
    el('h3', { class: 'bd-panel-title' }, 'Base and mount'),
    el(
      'div',
      { class: 'ed-field' },
      el('span', { class: 'ed-label' }, 'Base'),
      choices(
        'Base',
        catalog.bases.map((b) => ({ id: b.id, label: b.label, icon: b.icon, title: b.blurb })),
        base.base,
        (picked) => actions.commit(setBase(actions.draft(), { base: picked }, catalog.mounts)),
      ),
    ),
    el(
      'div',
      { class: 'ed-field' },
      el('span', { class: 'ed-label' }, 'Mount'),
      choices(
        'Mount',
        catalog.mounts.map((m) => ({ id: m.id as MountType, label: m.label, title: m.blurb })),
        base.mount,
        (picked) => actions.commit(setBase(actions.draft(), { mount: picked }, catalog.mounts)),
      ),
    ),
    slider(
      {
        label: base.mount === 'floor' ? 'Height above the floor' : `Height of the ${base.mount} mount`,
        value: base.height,
        min: 0,
        max: 2000,
        step: 10,
        unit: ' mm',
        onLive: (v) => actions.live(setBase(actions.draft(), { height: v }, catalog.mounts)),
        onCommit: (v) => (v === null ? actions.settle() : actions.commit(setBase(actions.draft(), { height: v }, catalog.mounts))),
      },
      'mount-height',
    ),
    el('h4', { class: 'bd-sub' }, 'Look'),
    el('div', { class: 'bd-row' }, select('link', catalog.link_styles, 'Links'), select('linear', catalog.linear_styles, 'Linear joints')),
  );
}

/** The modules to insert at `at`: single joints and joint groups (a wrist, a gantry). */
function insertPanel(actions: BuilderActions, at: number): HTMLElement {
  const draft = actions.draft();
  const where = at === 0 ? 'right after the base' : `after joint ${at}`;
  const grid = el('div', { class: 'bd-modules' });
  for (const module of actions.catalog.modules) {
    const fresh = (Array.isArray(module['joints']) ? module['joints'] : []) as JointFile[];
    const why = canAdd(draft, fresh);
    const button = el(
      'button',
      { type: 'button', class: 'bd-module', disabled: why !== null, title: why ?? module.blurb ?? null, 'data-module': module.id },
      icon(catalogIcon(module.icon), 18),
      el('span', { class: 'bd-module-label' }, module.label),
      module.blurb ? el('span', { class: 'bd-module-blurb' }, module.blurb) : null,
    );
    button.addEventListener('click', () => {
      const result = insertModule(actions.draft(), at, module);
      applyResult(actions, result, result.error ? undefined : { kind: 'joint', pos: result.inserted[0] ?? at });
      if (!result.error) actions.say('ok', `Added ${module.label.toLowerCase()} ${where}.`);
    });
    grid.append(button);
  }
  return el('div', { class: 'bd-panel-body' }, el('h3', { class: 'bd-panel-title' }, `Insert ${where}`), grid);
}

/** The panel for the selected slot. */
export function panel(actions: BuilderActions, selected: Selected): HTMLElement {
  switch (selected.kind) {
    case 'base':
      return basePanel(actions);
    case 'tool':
      return toolPanel(actions);
    case 'insert':
      return insertPanel(actions, selected.at);
    case 'joint':
      return jointPanel(actions, selected.pos);
  }
}
