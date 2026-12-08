/**
 * The robot builder's edits on a draft (Phase 7, ADR-0023). A builder draft is
 * a robot file with a `builder:` block; its **arm** (the build list) is the
 * joints the builder didn't generate, each a D-H row, in file order. These
 * functions change the arm, the end effector's `tool`, the `mount` and the
 * `builder` block and return a new draft; the backend then rewrites the chain,
 * the tool, the fingers and the shapes (`POST /api/editor/builder/parts`).
 *
 * Pure: no DOM, no network, no kinematics (ADR-0001). Joint fields go through
 * the table's own edits (`table/draft.ts`), so the Builder and Robot tabs
 * change a joint the same way.
 */
import type { BuilderCatalogEntry, EditorDraft } from '../../api/messages';
import { builderJoints, joints, setField, setType, type Field, type JointFile, type JointType } from '../table/draft';
import { mm, parseQuantity } from '../table/units';

/** v7.4's limits: moving joints in the arm (gripper fingers don't count), and joints in all. */
export const MAX_MOVING = 8;
export const MAX_ELEMENTS = 12;
/** Undo steps kept. */
export const HISTORY_STEPS = 100;

type Rec = Record<string, unknown>;

function isRecord(value: unknown): value is Rec {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

/** The draft's `builder:` block, or null when the builder didn't make it. */
export function builderBlock(draft: EditorDraft | null): Rec | null {
  const block = draft?.['builder'];
  return isRecord(block) ? block : null;
}

export function isBuilderDraft(draft: EditorDraft | null): draft is EditorDraft {
  return builderBlock(draft) !== null;
}

/** The build list: the joints the builder didn't generate, in file order. */
export function armJoints(draft: EditorDraft): JointFile[] {
  const generated = builderJoints(draft);
  return joints(draft).filter((j) => !generated.has(j.name));
}

/** Where arm joint `pos` is in the file's joint list. */
function fileIndex(draft: EditorDraft, pos: number): number {
  const name = armJoints(draft)[pos]?.name;
  return name === undefined ? -1 : joints(draft).findIndex((j) => j.name === name);
}

const moves = (j: JointFile) => j.type !== 'fixed';

/** "J1", "J2", … for moving arm joints; "F" for a fixed one. */
export function armTag(draft: EditorDraft, pos: number): string {
  const arm = armJoints(draft);
  if (!arm[pos] || !moves(arm[pos])) return 'F';
  return `J${arm.slice(0, pos + 1).filter(moves).length}`;
}

/** The label the build list shows: the joint's display label, else its name. */
export function jointLabel(joint: JointFile): string {
  const label = joint.display?.label;
  return typeof label === 'string' && label ? label : joint.name;
}

/** Why `added` can't join the arm (v7.4's limits), or null. */
export function canAdd(draft: EditorDraft, added: readonly JointFile[]): string | null {
  const arm = armJoints(draft);
  if (arm.length + added.length > MAX_ELEMENTS) return `At most ${MAX_ELEMENTS} joints, fixed ones included.`;
  if (arm.filter(moves).length + added.filter(moves).length > MAX_MOVING) return `At most ${MAX_MOVING} moving joints.`;
  return null;
}

function unique(name: string, taken: Set<string>): string {
  if (!taken.has(name)) return name;
  for (let i = 2; ; i++) if (!taken.has(`${name}_${i}`)) return `${name}_${i}`;
}

/** The draft with its joint list replaced (the arm first, then the generated ones as they were). */
function withArm(draft: EditorDraft, arm: JointFile[]): EditorDraft {
  const generated = builderJoints(draft);
  const rest = joints(draft).filter((j) => generated.has(j.name));
  return { ...draft, joints: [...arm, ...rest] };
}

/** The builder block with `change` applied to it. */
function withBlock(draft: EditorDraft, change: (block: Rec) => Rec): EditorDraft {
  return { ...draft, builder: change({ ...(builderBlock(draft) ?? {}) }) };
}

export type EditResult = { draft: EditorDraft; error: null; inserted: number[] } | { draft: EditorDraft; error: string; inserted: [] };

const fail = (draft: EditorDraft, error: string): EditResult => ({ draft, error, inserted: [] });

/**
 * Insert a module's joints (catalog `joints`, robot-file form) at arm position
 * `at`. Names are made unique; a group of several joints is recorded in
 * `builder.parts`, so the build list shows them together.
 */
export function insertModule(draft: EditorDraft, at: number, module: BuilderCatalogEntry): EditResult {
  const fresh = (Array.isArray(module['joints']) ? module['joints'] : []) as JointFile[];
  if (!fresh.length) return fail(draft, `The module ${module.label} has no joints.`);
  const error = canAdd(draft, fresh);
  if (error) return fail(draft, error);
  const arm = structuredClone(armJoints(draft));
  const taken = new Set(joints(draft).map((j) => j.name));
  const added = fresh.map((j) => {
    const name = unique(j.name, taken);
    taken.add(name);
    return { ...structuredClone(j), name };
  });
  const pos = Math.max(0, Math.min(at, arm.length));
  arm.splice(pos, 0, ...added);
  let out = withArm(draft, arm);
  if (added.length > 1) {
    out = withBlock(out, (block) => ({
      ...block,
      parts: [...(Array.isArray(block['parts']) ? block['parts'] : []), { kind: module.id, joints: added.map((j) => j.name) }],
    }));
  }
  return { draft: out, error: null, inserted: added.map((_, k) => pos + k) };
}

/** A copy of arm joint `pos` right after it. */
export function duplicateJoint(draft: EditorDraft, pos: number): EditResult {
  const joint = armJoints(draft)[pos];
  if (!joint) return fail(draft, 'No such joint.');
  const error = canAdd(draft, [joint]);
  if (error) return fail(draft, error);
  const arm = structuredClone(armJoints(draft));
  const copy = structuredClone(joint);
  copy.name = unique(joint.name, new Set(joints(draft).map((j) => j.name)));
  arm.splice(pos + 1, 0, copy);
  return { draft: withArm(draft, arm), error: null, inserted: [pos + 1] };
}

/** Remove arm joint `pos` (the arm keeps at least one moving joint); its home entry goes too. */
export function removeJoint(draft: EditorDraft, pos: number): EditResult {
  const arm = structuredClone(armJoints(draft));
  const [gone] = arm.splice(pos, 1);
  if (!gone) return fail(draft, 'No such joint.');
  if (!arm.some(moves)) return fail(draft, 'The robot needs at least one moving joint.');
  const out = withArm(draft, arm);
  const home = draft['home'];
  if (isRecord(home) && gone.name in home) {
    out['home'] = Object.fromEntries(Object.entries(home).filter(([k]) => k !== gone.name));
  }
  return { draft: out, error: null, inserted: [] };
}

/** Move arm joint `from` to position `to` (clamped). */
export function moveJoint(draft: EditorDraft, from: number, to: number): EditorDraft {
  const arm = structuredClone(armJoints(draft));
  if (!arm[from]) return draft;
  const target = Math.max(0, Math.min(arm.length - 1, to));
  if (target === from) return draft;
  const [joint] = arm.splice(from, 1);
  arm.splice(target, 0, joint!);
  return withArm(draft, arm);
}

/** Change arm joint `pos`'s type (its limits reset as in the table); null if the limits forbid it. */
export function setJointType(draft: EditorDraft, pos: number, type: JointType): EditResult {
  const joint = armJoints(draft)[pos];
  if (!joint) return fail(draft, 'No such joint.');
  if (joint.type === 'fixed' && type !== 'fixed') {
    const error = canAdd({ ...draft, joints: joints(draft).filter((j) => j !== joint) }, [{ ...joint, type }]);
    if (error) return fail(draft, error);
  }
  if (type === 'fixed' && armJoints(draft).filter(moves).length <= 1 && moves(joint)) {
    return fail(draft, 'The robot needs at least one moving joint.');
  }
  return { draft: setType(draft, fileIndex(draft, pos), type), error: null, inserted: [] };
}

/** Set one D-H or limit field of arm joint `pos` to a robot-file value (`"90deg"`, `"150mm"`). */
export function setJointField(draft: EditorDraft, pos: number, field: Field, value: string): EditorDraft {
  const at = fileIndex(draft, pos);
  return at < 0 ? draft : setField(draft, at, field, value);
}

/** Set arm joint `pos`'s label (the name the build list and the sliders show). */
export function setJointLabel(draft: EditorDraft, pos: number, label: string): EditorDraft {
  const arm = structuredClone(armJoints(draft));
  const joint = arm[pos];
  if (!joint) return draft;
  joint.display = { ...(joint.display ?? {}), label };
  return withArm(draft, arm);
}

// ---------------------------------------------------------------------------
// End effector, base, mount, styles

export interface ToolState {
  type: string;
  /** mm, flange to TCP. */
  length: number;
  grip: number;
}

/** The end effector's tool (a flange when there is none). */
export function toolOf(draft: EditorDraft): ToolState {
  const ees = Array.isArray(draft['end_effectors']) ? (draft['end_effectors'] as Rec[]) : [];
  const tool = isRecord(ees[0]?.['tool']) ? (ees[0]!['tool'] as Rec) : {};
  const length = parseQuantity(tool['length'] ?? 0, 'length') ?? 0;
  const grip = typeof tool['grip'] === 'number' ? tool['grip'] : 0.5;
  return { type: typeof tool['type'] === 'string' ? tool['type'] : 'flange', length: length * 1000, grip };
}

/**
 * Change the tool. A new type takes its catalog length unless `length` is given
 * (v7.4's `setTool`); the backend moves the TCP and adds or removes fingers.
 */
export function setTool(draft: EditorDraft, patch: Partial<ToolState>, tools: readonly BuilderCatalogEntry[]): EditorDraft {
  const now = toolOf(draft);
  const next = { ...now, ...patch };
  if (patch.type && patch.type !== now.type && patch.length === undefined) {
    const entry = tools.find((t) => t.id === patch.type);
    const length = parseQuantity(entry?.['length'] ?? 0, 'length');
    if (length !== null) next.length = length * 1000;
  }
  next.grip = Math.min(1, Math.max(0, next.grip));
  next.length = Math.max(0, next.length);
  const ees = Array.isArray(draft['end_effectors']) ? structuredClone(draft['end_effectors'] as Rec[]) : [];
  const first: Rec = ees[0] ?? { name: 'tcp', parent: String(draft['base_link'] ?? 'base') };
  first['tool'] = { type: next.type, length: mm(next.length), grip: next.grip };
  ees[0] = first;
  return { ...draft, end_effectors: ees };
}

export type MountType = 'floor' | 'wall' | 'ceiling';

export interface BaseState {
  base: string;
  mount: MountType;
  /** mm above the floor. */
  height: number;
}

export function baseOf(draft: EditorDraft): BaseState {
  const block = builderBlock(draft) ?? {};
  const mount = isRecord(draft['mount']) ? draft['mount'] : {};
  const type = mount['type'];
  return {
    base: typeof block['base'] === 'string' ? block['base'] : 'pedestal',
    mount: type === 'wall' || type === 'ceiling' ? type : 'floor',
    height: (parseQuantity(mount['height'] ?? 0, 'length') ?? 0) * 1000,
  };
}

/**
 * Change the base or the mount. A new mount takes its catalog height unless
 * `height` is given; a riser on the floor starts 300 mm up, another base on the
 * floor at 0 (v7.4's `setBase`).
 */
export function setBase(draft: EditorDraft, patch: Partial<BaseState>, mounts: readonly BuilderCatalogEntry[]): EditorDraft {
  const now = baseOf(draft);
  const next = { ...now, ...patch };
  if (patch.mount && patch.mount !== now.mount && patch.height === undefined) {
    const entry = mounts.find((m) => m.id === patch.mount);
    next.height = (parseQuantity(entry?.['height'] ?? 0, 'length') ?? 0) * 1000;
  }
  if (patch.base && patch.base !== now.base && patch.height === undefined && next.mount === 'floor') {
    next.height = patch.base === 'riser' ? Math.max(next.height, 300) : 0;
  }
  next.height = Math.max(0, next.height);
  const out = withBlock(draft, (block) => ({ ...block, base: next.base }));
  out['mount'] = { type: next.mount, height: mm(next.height) };
  return out;
}

export interface Styles {
  link: string;
  linear: string;
}

export function stylesOf(draft: EditorDraft): Styles {
  const styles = builderBlock(draft)?.['styles'];
  const s = isRecord(styles) ? styles : {};
  return {
    link: typeof s['link'] === 'string' ? s['link'] : 'plate',
    linear: typeof s['linear'] === 'string' ? s['linear'] : 'rail',
  };
}

export function setStyles(draft: EditorDraft, patch: Partial<Styles>): EditorDraft {
  return withBlock(draft, (block) => ({ ...block, styles: { ...stylesOf(draft), ...patch } }));
}

/** The module group an arm joint belongs to (`builder.parts`), if any: its kind and whether it starts it. */
export function groupOf(draft: EditorDraft, name: string): { kind: string; first: boolean } | null {
  const parts = builderBlock(draft)?.['parts'];
  for (const group of Array.isArray(parts) ? parts : []) {
    if (!isRecord(group) || !Array.isArray(group['joints'])) continue;
    const members = group['joints'] as unknown[];
    const at = members.indexOf(name);
    if (at >= 0) return { kind: String(group['kind'] ?? ''), first: at === 0 };
  }
  return null;
}

// ---------------------------------------------------------------------------
// Undo and redo

/** Undo/redo as two stacks of drafts (ADR-0023: drafts are immutable JSON). */
export class History<T> {
  private past: T[] = [];
  private future: T[] = [];

  constructor(private readonly limit = HISTORY_STEPS) {}

  /** Remember `state` before a change; a new change clears the redo stack. */
  push(state: T): void {
    if (this.past.length && JSON.stringify(this.past[this.past.length - 1]) === JSON.stringify(state)) return;
    this.past.push(state);
    if (this.past.length > this.limit) this.past.shift();
    this.future = [];
  }

  /** The state before `current`, or null; `current` goes on the redo stack. */
  undo(current: T): T | null {
    const previous = this.past.pop();
    if (previous === undefined) return null;
    this.future.push(current);
    return previous;
  }

  /** The state undone last, or null; `current` goes back on the undo stack. */
  redo(current: T): T | null {
    const next = this.future.pop();
    if (next === undefined) return null;
    this.past.push(current);
    return next;
  }

  clear(): void {
    this.past = [];
    this.future = [];
  }

  get canUndo(): boolean {
    return this.past.length > 0;
  }

  get canRedo(): boolean {
    return this.future.length > 0;
  }

  get size(): number {
    return this.past.length;
  }
}
