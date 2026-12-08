/**
 * Edits on a draft robot, the editor table's model (P6-T7). A draft is a robot
 * file as JSON (`EditorDraft`, docs/ROBOT_DESCRIPTION.md): the table reads its
 * joints and writes back only the fields the user changed, so whatever it
 * doesn't show (materials, IK, hardware, comments-free YAML fields) carries
 * over untouched. Every function returns a new draft and leaves its input
 * alone. Pure: no DOM, no network, no kinematics (ADR-0001: the backend
 * turns D-H rows into frames).
 */
import type { EditorDraft } from '../../api/messages';
import { deg, displayText, fromDisplay, mm, parseQuantity, toDisplay, type Quantity } from './units';

/** The most moving joints a robot made in the editor may have (Phase 6 plan Done-when 4). */
export const MAX_JOINTS = 8;

export type JointType = 'revolute' | 'continuous' | 'prismatic' | 'fixed';
export type Vec3 = [number, number, number];

/** One joint as the file has it (only the fields the table touches are typed). */
export interface JointFile {
  name: string;
  type: JointType;
  parent: string;
  child: string;
  origin?: { xyz?: unknown[]; rpy?: unknown[] };
  axis?: unknown[];
  dh?: { theta?: unknown; d?: unknown; a?: unknown; alpha?: unknown; convention?: unknown };
  limits?: Record<string, unknown>;
  display?: { label?: unknown; unit?: unknown };
  [key: string]: unknown;
}

interface LinkFile {
  name: string;
  visuals?: Record<string, unknown>[];
  [key: string]: unknown;
}

interface EndEffectorFile {
  name: string;
  parent: string;
  origin?: { xyz?: unknown[]; rpy?: unknown[] };
}

/** A table cell holding a number: D-H (θ, d, a, α), origin (x, y, z, roll, pitch, yaw) or a limit. */
export type Field = 'theta' | 'd' | 'a' | 'alpha' | 'x' | 'y' | 'z' | 'roll' | 'pitch' | 'yaw' | 'lower' | 'upper';

export const DH_FIELDS = ['theta', 'd', 'a', 'alpha'] as const;
export const ORIGIN_FIELDS = ['x', 'y', 'z', 'roll', 'pitch', 'yaw'] as const;

/** Whether a field is a length or an angle (limits depend on the joint type). */
export function fieldKind(field: Field, type: JointType): Quantity {
  switch (field) {
    case 'd':
    case 'a':
    case 'x':
    case 'y':
    case 'z':
      return 'length';
    case 'lower':
    case 'upper':
      return type === 'prismatic' ? 'length' : 'angle';
    default:
      return 'angle';
  }
}

/** The draft's joints (an empty list if it has none). */
export function joints(draft: EditorDraft): JointFile[] {
  const list = draft['joints'];
  return Array.isArray(list) ? (list as JointFile[]) : [];
}

function links(draft: EditorDraft): LinkFile[] {
  const list = draft['links'];
  return Array.isArray(list) ? (list as LinkFile[]) : [];
}

function endEffectors(draft: EditorDraft): EndEffectorFile[] {
  const list = draft['end_effectors'];
  return Array.isArray(list) ? (list as EndEffectorFile[]) : [];
}

/**
 * Joints that move (not `fixed`) on their own: the robot's joint vector, in
 * file order. A mimic joint (0.2, a gripper's second finger) follows its
 * leader, so it isn't in the vector (as `RobotModel.joint_order`).
 */
export function movingJoints(draft: EditorDraft): JointFile[] {
  return joints(draft).filter((j) => j.type !== 'fixed' && (j['mimic'] === undefined || j['mimic'] === null));
}

export function isDh(joint: JointFile): boolean {
  return joint.dh !== undefined && joint.dh !== null;
}

/** "J1", "J2", … for the moving joints, in file order; fixed joints get "F". */
export function jointTag(draft: EditorDraft, index: number): string {
  const list = joints(draft);
  if (list[index]?.type === 'fixed') return 'F';
  return `J${list.slice(0, index + 1).filter((j) => j.type !== 'fixed').length}`;
}

/** The raw file value behind a table cell. */
export function rawField(joint: JointFile, field: Field): unknown {
  switch (field) {
    case 'theta':
    case 'd':
    case 'a':
    case 'alpha':
      return joint.dh?.[field] ?? 0;
    case 'x':
    case 'y':
    case 'z':
      return joint.origin?.xyz?.[ORIGIN_FIELDS.indexOf(field)] ?? 0;
    case 'roll':
    case 'pitch':
    case 'yaw':
      return joint.origin?.rpy?.[ORIGIN_FIELDS.indexOf(field) - 3] ?? 0;
    case 'lower':
    case 'upper':
      return joint.limits?.[field] ?? null;
  }
}

/** A cell's text in the table's unit (mm or degrees); `""` when the file has no value. */
export function fieldText(joint: JointFile, field: Field): string {
  const raw = rawField(joint, field);
  return raw === null ? '' : displayText(raw, fieldKind(field, joint.type));
}

/** A cell's value in SI, or null if the file has none or it isn't a quantity. */
export function fieldSi(joint: JointFile, field: Field): number | null {
  return parseQuantity(rawField(joint, field), fieldKind(field, joint.type));
}

const clone = <T>(value: T): T => structuredClone(value);

function withJoints(draft: EditorDraft, list: JointFile[]): EditorDraft {
  return { ...draft, joints: list };
}

function vec3(value: unknown[] | undefined): unknown[] {
  const out = Array.isArray(value) ? [...value] : [];
  while (out.length < 3) out.push(0);
  return out.slice(0, 3);
}

/** Set one numeric cell to a robot-file value (`"90deg"`, `"150mm"`). */
export function setField(draft: EditorDraft, index: number, field: Field, value: string): EditorDraft {
  return keepTools(draft, () => {
    const list = clone(joints(draft));
    const joint = list[index];
    if (!joint) return draft;
    switch (field) {
      case 'theta':
      case 'd':
      case 'a':
      case 'alpha':
        joint.dh = { ...(joint.dh ?? {}), [field]: value };
        break;
      case 'x':
      case 'y':
      case 'z': {
        const xyz = vec3(joint.origin?.xyz);
        xyz[ORIGIN_FIELDS.indexOf(field)] = value;
        joint.origin = { ...(joint.origin ?? {}), xyz };
        break;
      }
      case 'roll':
      case 'pitch':
      case 'yaw': {
        const rpy = vec3(joint.origin?.rpy);
        rpy[ORIGIN_FIELDS.indexOf(field) - 3] = value;
        joint.origin = { ...(joint.origin ?? {}), rpy };
        break;
      }
      case 'lower':
      case 'upper':
        joint.limits = { ...(joint.limits ?? {}), [field]: value };
        break;
    }
    return refreshAutoShapes(withJoints(draft, list));
  });
}

/** Rename a joint; its `home` and `collision.sweep` entries follow it. */
export function setName(draft: EditorDraft, index: number, name: string): EditorDraft {
  const list = clone(joints(draft));
  const joint = list[index];
  if (!joint || joint.name === name) return draft;
  const old = joint.name;
  joint.name = name;
  const out = withJoints(draft, list);
  renameKey(out, ['home'], old, name);
  renameKey(out, ['collision', 'sweep'], old, name);
  return out;
}

/** Default limits, speeds and display unit for a newly typed joint. */
function defaults(type: JointType): Pick<JointFile, 'limits'> & { unit: 'deg' | 'mm' | null } {
  switch (type) {
    case 'prismatic':
      return {
        limits: { lower: mm(0), upper: mm(100), velocity: '100mm/s', acceleration: '400mm/s^2' },
        unit: 'mm',
      };
    case 'revolute':
      return {
        limits: { lower: deg(-180), upper: deg(180), velocity: '120deg/s', acceleration: '360deg/s^2' },
        unit: 'deg',
      };
    case 'continuous':
      return { limits: { velocity: '120deg/s', acceleration: '360deg/s^2' }, unit: 'deg' };
    case 'fixed':
      return { unit: null };
  }
}

/**
 * Change a joint's type. Between revolute and prismatic its limits, speeds and
 * home value are reset (their units change); revolute <-> continuous keeps the
 * speeds.
 */
export function setType(draft: EditorDraft, index: number, type: JointType): EditorDraft {
  const list = clone(joints(draft));
  const joint = list[index];
  if (!joint || joint.type === type) return draft;
  const angular = (t: JointType) => t === 'revolute' || t === 'continuous';
  const keepSpeeds = angular(joint.type) && angular(type);
  const fresh = defaults(type);
  const limits = fresh.limits ? { ...fresh.limits } : undefined;
  if (keepSpeeds && limits && joint.limits) {
    for (const key of ['velocity', 'acceleration']) if (joint.limits[key] !== undefined) limits[key] = joint.limits[key];
  }
  joint.type = type;
  if (limits) joint.limits = limits;
  else delete joint.limits;
  if (joint.display?.unit !== undefined) {
    if (fresh.unit) joint.display = { ...joint.display, unit: fresh.unit };
    else {
      const { unit: _unit, ...rest } = joint.display;
      void _unit;
      joint.display = rest;
    }
  }
  const out = refreshAutoShapes(withJoints(draft, list));
  if (!keepSpeeds) {
    // its unit changed, or it no longer moves
    dropKey(out, ['home'], joint.name);
    dropKey(out, ['collision', 'sweep'], joint.name);
  }
  return out;
}

/** Set an origin joint's axis (a unit vector in the joint frame). */
export function setAxis(draft: EditorDraft, index: number, axis: Vec3): EditorDraft {
  const list = clone(joints(draft));
  const joint = list[index];
  if (!joint) return draft;
  joint.axis = [...axis];
  return withJoints(draft, list);
}

/** The axis choices the table offers, as in most robot files. */
export const AXES: { label: string; axis: Vec3 }[] = [
  { label: '+X', axis: [1, 0, 0] },
  { label: '−X', axis: [-1, 0, 0] },
  { label: '+Y', axis: [0, 1, 0] },
  { label: '−Y', axis: [0, -1, 0] },
  { label: '+Z', axis: [0, 0, 1] },
  { label: '−Z', axis: [0, 0, -1] },
];

/** Which of `AXES` a joint's axis is, or null for another direction. */
export function axisChoice(joint: JointFile): number | null {
  const axis = (joint.axis ?? [1, 0, 0]).map(Number);
  const at = AXES.findIndex((a) => a.axis.every((v, i) => Math.abs(v - (axis[i] ?? NaN)) < 1e-9));
  return at < 0 ? null : at;
}

function uniqueName(taken: Set<string>, stem: string, from: number): string {
  for (let i = from; ; i++) {
    const name = `${stem}${i}`;
    if (!taken.has(name)) return name;
  }
}

/** Joints the robot builder generated (its tool flange and gripper fingers, Phase 7): not part of the arm. */
export function builderJoints(draft: EditorDraft): Set<string> {
  const block = draft['builder'];
  const generated = isRecord(block) ? block['generated'] : null;
  const names = isRecord(generated) ? generated['joints'] : null;
  return new Set(Array.isArray(names) ? names.filter((n): n is string => typeof n === 'string') : []);
}

/** The arm's moving joints: the builder's gripper fingers aren't the end of the chain. */
function armMoving(draft: EditorDraft): JointFile[] {
  const generated = builderJoints(draft);
  return movingJoints(draft).filter((j) => !generated.has(j.name));
}

/** The chain's tip: the child of the last moving joint, else the base link. */
function tipLink(draft: EditorDraft): string {
  const moving = armMoving(draft);
  const last = moving[moving.length - 1];
  return last ? last.child : String(draft['base_link'] ?? 'base');
}

/**
 * Add a revolute joint at the end of the chain. It gets a new link, the form
 * of the last joint (a D-H row, or an origin + axis), and whatever hung off the
 * old tip (end effectors, fixed joints) moves to the new link, so the tool
 * stays at the end of the arm.
 */
export function addJoint(draft: EditorDraft): EditorDraft {
  if (movingJoints(draft).length >= MAX_JOINTS) return draft;
  return keepTools(draft, () => {
    const list = clone(joints(draft));
    const linkList = clone(links(draft));
    const tip = tipLink(draft);
    const n = movingJoints(draft).length + 1;
    const name = uniqueName(new Set(list.map((j) => j.name)), 'joint_', n);
    const child = uniqueName(new Set(linkList.map((l) => l.name)), 'link_', n);
    const moving = armMoving(draft);
    const last = moving[moving.length - 1];
    const useDh = last ? isDh(last) : true;
    const fresh = defaults('revolute');
    const joint: JointFile = {
      name,
      type: 'revolute',
      parent: tip,
      child,
      ...(useDh
        ? { dh: { theta: deg(0), d: mm(0), a: mm(100), alpha: deg(0) } }
        : { origin: { xyz: [mm(100), 0, 0] }, axis: [0, 0, 1] }),
      limits: fresh.limits!,
    };
    for (const j of list) if (j.type === 'fixed' && j.parent === tip) j.parent = child;
    const at = last ? list.findIndex((j) => j.name === last.name) + 1 : list.length;
    list.splice(at, 0, joint);
    linkList.push({ name: child });
    const ees = clone(endEffectors(draft)).map((ee) => (ee.parent === tip ? { ...ee, parent: child } : ee));
    return refreshAutoShapes({ ...withJoints(draft, list), links: linkList, end_effectors: ees });
  });
}

/**
 * Remove a joint and its child link. What hung off that link (joints, end
 * effectors) moves to the joint's parent link; its `home` and
 * `collision.sweep` entries and the collision pairs naming the link go.
 */
export function removeJoint(draft: EditorDraft, index: number): EditorDraft {
  const target = joints(draft)[index];
  if (!target) return draft;
  if (target.type !== 'fixed' && movingJoints(draft).length <= 1) return draft;
  return keepTools(draft, () => {
    const { parent, child } = target;
    const list = clone(joints(draft))
      .filter((_, i) => i !== index)
      .map((j) => (j.parent === child ? { ...j, parent } : j));
    const linkList = links(draft).filter((l) => l.name !== child);
    const ees = clone(endEffectors(draft)).map((ee) => (ee.parent === child ? { ...ee, parent } : ee));
    const out: EditorDraft = { ...withJoints(draft, list), links: clone(linkList), end_effectors: ees };
    dropKey(out, ['home'], target.name);
    dropKey(out, ['collision', 'sweep'], target.name);
    const collision = out['collision'];
    if (isRecord(collision) && Array.isArray(collision['ignore_pairs'])) {
      out['collision'] = {
        ...collision,
        ignore_pairs: (collision['ignore_pairs'] as unknown[]).filter(
          (pair) => !(Array.isArray(pair) && pair.includes(child)),
        ),
      };
    }
    return refreshAutoShapes(out);
  });
}

/**
 * Move a joint up (-1) or down (+1) in the chain. The links stay where they
 * are; the two joints swap what they are (name, type, D-H row or origin,
 * limits, hardware), so the tree stays valid and the joint vector order
 * follows.
 */
export function moveJoint(draft: EditorDraft, index: number, delta: -1 | 1): EditorDraft {
  const other = index + delta;
  const list = joints(draft);
  if (!list[index] || !list[other]) return draft;
  return keepTools(draft, () => {
    const out = clone(list);
    const a = out[index]!;
    const b = out[other]!;
    out[index] = { ...b, parent: a.parent, child: a.child };
    out[other] = { ...a, parent: b.parent, child: b.child };
    return refreshAutoShapes(withJoints(draft, out));
  });
}

// ---------------------------------------------------------------------------
// The tool follows the last D-H frame

const close = (a: number | null, b: number) => a !== null && Math.abs(a - b) < 1e-9;

/** The joint whose child is `link`. */
function jointOf(draft: EditorDraft, link: string): JointFile | undefined {
  return joints(draft).find((j) => j.child === link);
}

/**
 * Whether an end effector sits on its link's textbook D-H frame *i*: at
 * `[a, 0, 0]`, turned α about x (docs/ROBOT_DESCRIPTION.md §4a). Such a tool
 * stays on that frame when the row changes.
 */
function onDhFrame(draft: EditorDraft, ee: EndEffectorFile): boolean {
  const joint = jointOf(draft, ee.parent);
  if (!joint || !isDh(joint)) return false;
  const a = parseQuantity(joint.dh?.a ?? 0, 'length');
  const alpha = parseQuantity(joint.dh?.alpha ?? 0, 'angle');
  const xyz = vec3(ee.origin?.xyz).map((v) => parseQuantity(v, 'length'));
  const rpy = vec3(ee.origin?.rpy).map((v) => parseQuantity(v, 'angle'));
  return (
    a !== null &&
    alpha !== null &&
    close(xyz[0]!, a) &&
    close(xyz[1]!, 0) &&
    close(xyz[2]!, 0) &&
    close(rpy[0]!, alpha) &&
    close(rpy[1]!, 0) &&
    close(rpy[2]!, 0)
  );
}

/** Put an end effector on its link's D-H frame (kept as the row's own strings). */
function placeOnDhFrame(draft: EditorDraft, ee: EndEffectorFile): EndEffectorFile {
  const joint = jointOf(draft, ee.parent);
  if (!joint || !isDh(joint)) return ee;
  const a = joint.dh?.a ?? 0;
  const alpha = joint.dh?.alpha ?? 0;
  const zero = (v: unknown) => parseQuantity(v, 'angle') === 0;
  return { ...ee, origin: { xyz: [a, 0, 0], ...(zero(alpha) ? {} : { rpy: [alpha, 0, 0] }) } };
}

/** Run an edit; the end effectors that were on a D-H frame are put back on theirs. */
function keepTools(draft: EditorDraft, edit: () => EditorDraft): EditorDraft {
  const following = new Set(endEffectors(draft).filter((ee) => onDhFrame(draft, ee)).map((ee) => ee.name));
  const out = edit();
  if (out === draft || !following.size) return out;
  const ees = endEffectors(out).map((ee) => (following.has(ee.name) ? placeOnDhFrame(out, ee) : ee));
  return { ...out, end_effectors: ees };
}

// ---------------------------------------------------------------------------
// Simple shapes for D-H links that have none of their own

/** Visuals the editor draws itself are named so; a link with any other visual keeps its own. */
export const AUTO_PREFIX = 'auto ';
export const AUTO_MATERIAL = 'editor_link';
const AUTO_MATERIAL_SPEC = { color: '#64748b', roughness: 0.45, metalness: 0.35 };

function isAuto(shape: Record<string, unknown>): boolean {
  return typeof shape['name'] === 'string' && shape['name'].startsWith(AUTO_PREFIX);
}

/**
 * The editor's shapes for a D-H joint's child link, in that link's frame (on
 * the joint axis, x along `a`; ROBOT_DESCRIPTION.md §4a): a housing on the
 * axis, a bar back down the axis over `d` to the previous frame, and a bar
 * along x over `a`. Drawn only, never collision geometry.
 */
export function autoShapes(joint: JointFile): Record<string, unknown>[] {
  const d = parseQuantity(joint.dh?.d ?? 0, 'length') ?? 0;
  const a = parseQuantity(joint.dh?.a ?? 0, 'length') ?? 0;
  const common = { material: AUTO_MATERIAL, collide: false };
  const out: Record<string, unknown>[] = [
    joint.type === 'prismatic'
      ? { name: `${AUTO_PREFIX}sleeve`, shape: 'box', size: [mm(50), mm(50), mm(70)], ...common }
      : { name: `${AUTO_PREFIX}housing`, shape: 'cylinder', radius: mm(25), length: mm(60), ...common },
  ];
  if (Math.abs(d) > 1e-6) {
    out.push({
      name: `${AUTO_PREFIX}d bar`,
      shape: 'cylinder',
      radius: mm(12),
      length: mm(toDisplay(Math.abs(d), 'length')),
      origin: { xyz: [0, 0, mm(toDisplay(-d / 2, 'length'))] },
      ...common,
    });
  }
  if (Math.abs(a) > 1e-6) {
    out.push({
      name: `${AUTO_PREFIX}a bar`,
      shape: 'box',
      size: [mm(toDisplay(Math.abs(a), 'length')), mm(24), mm(24)],
      origin: { xyz: [mm(toDisplay(a / 2, 'length')), 0, 0] },
      ...common,
    });
  }
  return out;
}

/**
 * Redraw the editor's own shapes: every D-H joint whose child link has no
 * visual of its own gets `autoShapes`; adds the material they use if the
 * draft lacks it.
 */
export function refreshAutoShapes(draft: EditorDraft): EditorDraft {
  const byChild = new Map(joints(draft).map((j) => [j.child, j]));
  let used = false;
  let changed = false;
  const linkList = links(draft).map((link) => {
    const visuals = link.visuals ?? [];
    const own = visuals.filter((v) => !isAuto(v));
    const joint = byChild.get(link.name);
    const wanted = joint && isDh(joint) && own.length === 0 ? autoShapes(joint) : [];
    if (wanted.length) used = true;
    const current = visuals.filter(isAuto);
    if (JSON.stringify(current) === JSON.stringify(wanted)) return link;
    changed = true;
    const next: LinkFile = { ...link, visuals: [...own, ...wanted] };
    if (!next.visuals!.length) delete next.visuals;
    return next;
  });
  if (!changed && (!used || hasMaterial(draft))) return draft;
  const out: EditorDraft = { ...draft, links: linkList };
  if (used && !hasMaterial(draft)) {
    const materials = isRecord(draft['materials']) ? draft['materials'] : {};
    out['materials'] = { ...materials, [AUTO_MATERIAL]: { ...AUTO_MATERIAL_SPEC } };
  }
  return out;
}

function hasMaterial(draft: EditorDraft): boolean {
  const materials = draft['materials'];
  return isRecord(materials) && AUTO_MATERIAL in materials;
}

// ---------------------------------------------------------------------------
// Joint values (the preview's sliders)

/** A moving joint's range in SI; a continuous joint (or one without limits) turns ±π. */
export function jointRange(joint: JointFile): [number, number] {
  const fallback: [number, number] = joint.type === 'prismatic' ? [0, 0.1] : [-Math.PI, Math.PI];
  if (joint.type === 'continuous') return fallback;
  const lower = fieldSi(joint, 'lower');
  const upper = fieldSi(joint, 'upper');
  if (lower === null || upper === null || !(lower < upper)) return fallback;
  return [lower, upper];
}

/** The draft's home pose in SI, one value per moving joint (0, or the nearest limit). */
export function homePose(draft: EditorDraft): number[] {
  const home = isRecord(draft['home']) ? draft['home'] : {};
  return movingJoints(draft).map((joint) => {
    const kind: Quantity = joint.type === 'prismatic' ? 'length' : 'angle';
    const [lower, upper] = jointRange(joint);
    const value = parseQuantity(home[joint.name] ?? 0, kind) ?? 0;
    return Math.min(upper, Math.max(lower, value));
  });
}

/** SI -> the joint's display unit (degrees or mm). */
export function jointDisplay(joint: JointFile, si: number): number {
  return toDisplay(si, joint.type === 'prismatic' ? 'length' : 'angle');
}

/** The joint's display unit -> SI. */
export function jointSi(joint: JointFile, value: number): number {
  return fromDisplay(value, joint.type === 'prismatic' ? 'length' : 'angle');
}

// ---------------------------------------------------------------------------
// Problems, names, templates

/** Where a backend problem points in the table: `joints[2].dh.a` -> row 2, cell `a`. */
export function problemCell(path: string): { row: number; field: Field | null } | null {
  const match = /^joints\[(\d+)\](?:\.(.*))?$/.exec(path);
  if (!match) return null;
  const row = Number(match[1]);
  const rest = match[2] ?? '';
  const table: [RegExp, Field][] = [
    [/^dh\.(theta|d|a|alpha)\b/, 'theta'],
    [/^origin\.xyz\[(\d)\]/, 'x'],
    [/^origin\.rpy\[(\d)\]/, 'roll'],
    [/^limits\.(lower|upper)\b/, 'lower'],
  ];
  for (const [pattern, base] of table) {
    const m = pattern.exec(rest);
    if (!m) continue;
    if (base === 'x') return { row, field: ORIGIN_FIELDS[Number(m[1])] ?? null };
    if (base === 'roll') return { row, field: ORIGIN_FIELDS[3 + Number(m[1])] ?? null };
    return { row, field: m[1] as Field };
  }
  return { row, field: null };
}

const RESERVED = new Set(['con', 'prn', 'aux', 'nul', ...Array.from({ length: 10 }, (_, i) => [`com${i}`, `lpt${i}`]).flat()]);

/**
 * Why `name` can't name a saved robot, in plain words, or null. A saved robot
 * is a file `<name>.yaml` whose `name` is the same (ROBOT_DESCRIPTION.md §2,
 * §13): lower-case letters, digits and `_`, starting with a letter, ≤ 64.
 */
export function robotNameProblem(name: string): string | null {
  if (!name) return 'Give the robot a name.';
  if (name.length > 64) return 'The name is too long: 64 characters at most.';
  if (!/^[a-z][a-z0-9_]*$/.test(name)) {
    return 'Use lower-case letters, digits and _ only, starting with a letter (like my_arm).';
  }
  if (RESERVED.has(name)) return `"${name}" is a name Windows keeps for devices: pick another.`;
  return null;
}

/** A free name for a copy of `name` among `taken`: `scara_copy`, `scara_copy2`, … */
export function copyName(name: string, taken: ReadonlySet<string>): string {
  const stem = (name.replace(/[^a-z0-9_]/g, '_').replace(/^[^a-z]+/, '') || 'my_robot').slice(0, 55);
  let candidate = `${stem}_copy`;
  for (let i = 2; taken.has(candidate); i++) candidate = `${stem}_copy${i}`;
  return candidate;
}

/**
 * A new robot to start from: v6's "custom" preset, three revolute joints in
 * D-H rows on a pedestal, with a tool on the last D-H frame and the generic IK.
 */
export function customTemplate(): EditorDraft {
  const limits = (lo: number, hi: number) => ({
    lower: deg(lo),
    upper: deg(hi),
    velocity: '120deg/s',
    acceleration: '360deg/s^2',
  });
  return refreshAutoShapes({
    schema: 'robot-description/0.1',
    name: 'my_robot',
    title: 'My robot',
    description: 'Made in the robot editor from D-H rows.',
    base_link: 'base',
    materials: {
      base: { color: '#475569', roughness: 0.6 },
    },
    links: [
      {
        name: 'base',
        visuals: [
          { name: 'pedestal', shape: 'cylinder', radius: mm(60), length: mm(100), origin: { xyz: [0, 0, mm(50)] }, material: 'base' },
        ],
      },
      { name: 'link_1' },
      { name: 'link_2' },
      { name: 'link_3' },
    ],
    joints: [
      { name: 'joint_1', type: 'revolute', parent: 'base', child: 'link_1', dh: { theta: deg(0), d: mm(120), a: mm(200), alpha: deg(0) }, limits: limits(-180, 180) },
      { name: 'joint_2', type: 'revolute', parent: 'link_1', child: 'link_2', dh: { theta: deg(0), d: mm(0), a: mm(150), alpha: deg(0) }, limits: limits(-150, 150) },
      { name: 'joint_3', type: 'revolute', parent: 'link_2', child: 'link_3', dh: { theta: deg(0), d: mm(0), a: mm(80), alpha: deg(0) }, limits: limits(-150, 150) },
    ],
    end_effectors: [{ name: 'tool', parent: 'link_3', origin: { xyz: [mm(80), 0, 0] } }],
    ik: { solver: 'dls', orientation: 'none' },
  });
}

// ---------------------------------------------------------------------------
// Small helpers

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

/** Replace the record at `path` in `draft` (a fresh top-level copy) with `change(record)`. */
function mapAt(draft: EditorDraft, path: string[], change: (record: Record<string, unknown>) => Record<string, unknown>): void {
  let parent: Record<string, unknown> = draft;
  for (const [i, key] of path.entries()) {
    const value = parent[key];
    if (!isRecord(value)) return;
    const next = i === path.length - 1 ? change(value) : { ...value };
    parent[key] = next;
    parent = next;
  }
}

function renameKey(draft: EditorDraft, path: string[], from: string, to: string): void {
  mapAt(draft, path, (record) =>
    from in record ? Object.fromEntries(Object.entries(record).map(([k, v]) => [k === from ? to : k, v])) : record,
  );
}

function dropKey(draft: EditorDraft, path: string[], key: string): void {
  mapAt(draft, path, (record) => Object.fromEntries(Object.entries(record).filter(([k]) => k !== key)));
}
