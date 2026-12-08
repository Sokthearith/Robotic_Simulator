import { describe, expect, it } from 'vitest';
import type { BuilderCatalogEntry, EditorDraft } from '../../src/api/messages';
import {
  History,
  MAX_ELEMENTS,
  MAX_MOVING,
  armJoints,
  armTag,
  baseOf,
  canAdd,
  duplicateJoint,
  groupOf,
  insertModule,
  isBuilderDraft,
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
} from '../../src/editor/builder/model';
import { homePose, joints, movingJoints } from '../../src/editor/table/draft';

const revolute = (name: string, a = '100mm') => ({
  name,
  type: 'revolute',
  parent: '',
  child: '',
  dh: { theta: '0deg', d: '0mm', a, alpha: '0deg' },
  limits: { lower: '-90deg', upper: '90deg', velocity: '90deg/s', acceleration: '360deg/s^2' },
  display: { label: name.toUpperCase() },
});

/** A builder draft as the backend makes it, cut down: two arm joints, a flange, two gripper fingers. */
function draft(): EditorDraft {
  return {
    schema: 'robot-description/0.2',
    name: 'arm',
    base_link: 'base',
    mount: { type: 'floor', height: '0mm' },
    links: [{ name: 'base' }, { name: 'link_1' }, { name: 'link_2' }, { name: 'tool' }, { name: 'finger_1' }, { name: 'finger_2' }],
    joints: [
      { ...revolute('j1'), parent: 'base', child: 'link_1' },
      { ...revolute('j2'), parent: 'link_1', child: 'link_2' },
      { name: 'tool_flange', type: 'fixed', parent: 'link_2', child: 'tool', dh: { theta: 0, d: 0, a: 0, alpha: 0 } },
      { name: 'finger_1_joint', type: 'prismatic', parent: 'tool', child: 'finger_1', axis: [1, 0, 0], limits: { lower: 0, upper: '25mm' } },
      { name: 'finger_2_joint', type: 'prismatic', parent: 'tool', child: 'finger_2', axis: [1, 0, 0], limits: { lower: 0, upper: '25mm' }, mimic: { joint: 'finger_1_joint' } },
    ],
    end_effectors: [{ name: 'tcp', parent: 'tool', origin: { xyz: [0, 0, '120mm'] }, tool: { type: 'gripper2', length: '120mm', grip: 0.5 } }],
    home: { j1: '10deg', finger_1_joint: '12.5mm' },
    builder: {
      template: 'custom',
      base: 'pedestal',
      styles: { link: 'plate', linear: 'rail' },
      parts: [],
      generated: { links: ['tool', 'finger_1', 'finger_2'], joints: ['tool_flange', 'finger_1_joint', 'finger_2_joint'] },
    },
  };
}

const wrist: BuilderCatalogEntry = {
  id: 'wrist2',
  label: '2-axis wrist',
  joints: [revolute('wrist_pitch', '0mm'), revolute('wrist_roll', '0mm')],
  moving: 2,
};
const single: BuilderCatalogEntry = { id: 'revolute', label: 'Revolute joint', joints: [revolute('rotate')], moving: 1 };
const fixedModule: BuilderCatalogEntry = { id: 'fixed', label: 'Fixed', joints: [{ ...revolute('bracket'), type: 'fixed', limits: undefined }], moving: 0 };
const tools: BuilderCatalogEntry[] = [
  { id: 'flange', label: 'Flange', length: '0mm' },
  { id: 'gripper2', label: 'Gripper', length: '120mm' },
  { id: 'torch', label: 'Torch', length: '190mm' },
];
const mounts: BuilderCatalogEntry[] = [
  { id: 'floor', label: 'Floor', height: '0mm' },
  { id: 'wall', label: 'Wall', height: '600mm' },
  { id: 'ceiling', label: 'Ceiling', height: '900mm' },
];
const names = (d: EditorDraft) => armJoints(d).map((j) => j.name);

describe('the arm', () => {
  it('is the joints the builder did not generate, in file order', () => {
    expect(isBuilderDraft(draft())).toBe(true);
    expect(isBuilderDraft({ name: 'x' })).toBe(false);
    expect(names(draft())).toEqual(['j1', 'j2']);
    expect(armTag(draft(), 1)).toBe('J2');
  });

  it('leaves mimic fingers out of the joint vector (as the backend does)', () => {
    expect(movingJoints(draft()).map((j) => j.name)).toEqual(['j1', 'j2', 'finger_1_joint']);
    expect(homePose(draft())).toHaveLength(3);
  });
});

describe('inserting modules', () => {
  it('inserts a joint group at a position, with unique names, recorded as a group', () => {
    const { draft: out, error, inserted } = insertModule(draft(), 1, wrist);
    expect(error).toBeNull();
    expect(inserted).toEqual([1, 2]);
    expect(names(out)).toEqual(['j1', 'wrist_pitch', 'wrist_roll', 'j2']);
    expect(groupOf(out, 'wrist_roll')).toEqual({ kind: 'wrist2', first: false });
    expect(groupOf(out, 'j1')).toBeNull();
    // the generated joints stay after the arm
    expect(joints(out).slice(-3).map((j) => j.name)).toEqual(['tool_flange', 'finger_1_joint', 'finger_2_joint']);
    const again = insertModule(out, 0, wrist).draft;
    expect(names(again).slice(0, 2)).toEqual(['wrist_pitch_2', 'wrist_roll_2']);
  });

  it(`stops at ${MAX_MOVING} moving joints and ${MAX_ELEMENTS} in all`, () => {
    let d = draft();
    for (let i = 0; i < 6; i++) d = insertModule(d, 0, single).draft;
    expect(armJoints(d)).toHaveLength(8);
    expect(canAdd(d, single['joints'] as never)).toMatch(/8 moving/);
    expect(insertModule(d, 0, single).error).toMatch(/8 moving/);
    for (let i = 0; i < 4; i++) d = insertModule(d, 0, fixedModule).draft;
    expect(armJoints(d)).toHaveLength(12);
    expect(insertModule(d, 0, fixedModule).error).toMatch(/12 joints/);
  });
});

describe('duplicate, delete, move', () => {
  it('duplicates right after, with a new name', () => {
    const { draft: out, inserted } = duplicateJoint(draft(), 0);
    expect(names(out)).toEqual(['j1', 'j1_2', 'j2']);
    expect(inserted).toEqual([1]);
  });

  it('deletes a joint and its home entry, but keeps one moving joint', () => {
    const one = removeJoint(draft(), 0);
    expect(one.error).toBeNull();
    expect(names(one.draft)).toEqual(['j2']);
    expect(one.draft['home']).toEqual({ finger_1_joint: '12.5mm' });
    expect(removeJoint(one.draft, 0).error).toMatch(/at least one moving/);
  });

  it('moves a joint, clamped to the list', () => {
    expect(names(moveJoint(draft(), 0, 1))).toEqual(['j2', 'j1']);
    expect(names(moveJoint(draft(), 1, 5))).toEqual(['j1', 'j2']);
  });
});

describe('joint fields', () => {
  it('sets a D-H value, a label and a type', () => {
    const d = setJointField(draft(), 1, 'alpha', '90deg');
    expect(armJoints(d)[1]!.dh!.alpha).toBe('90deg');
    expect(armJoints(setJointLabel(d, 0, 'Base'))[0]!.display!.label).toBe('Base');
    const p = setJointType(d, 1, 'prismatic');
    expect(p.error).toBeNull();
    expect(armJoints(p.draft)[1]!.type).toBe('prismatic');
  });

  it('refuses to make the last moving joint fixed', () => {
    const one = removeJoint(draft(), 0).draft;
    expect(setJointType(one, 0, 'fixed').error).toMatch(/at least one moving/);
  });
});

describe('tool, base, mount, styles', () => {
  it('a new tool takes its catalog length; grip and length are clamped', () => {
    expect(toolOf(draft())).toEqual({ type: 'gripper2', length: 120, grip: 0.5 });
    const torch = setTool(draft(), { type: 'torch' }, tools);
    expect(toolOf(torch)).toEqual({ type: 'torch', length: 190, grip: 0.5 });
    expect(toolOf(setTool(torch, { length: -5, grip: 3 }, tools))).toEqual({ type: 'torch', length: 0, grip: 1 });
  });

  it('a new mount takes its height; a riser on the floor starts 300 mm up', () => {
    expect(baseOf(draft())).toEqual({ base: 'pedestal', mount: 'floor', height: 0 });
    const wall = setBase(draft(), { mount: 'wall' }, mounts);
    expect(baseOf(wall)).toEqual({ base: 'pedestal', mount: 'wall', height: 600 });
    expect(wall['mount']).toEqual({ type: 'wall', height: '600mm' });
    expect(baseOf(setBase(draft(), { base: 'riser' }, mounts))).toEqual({ base: 'riser', mount: 'floor', height: 300 });
    expect(baseOf(setBase(wall, { height: 750 }, mounts)).height).toBe(750);
  });

  it('keeps the styles in the builder block', () => {
    const d = setStyles(draft(), { link: 'tube' });
    expect(stylesOf(d)).toEqual({ link: 'tube', linear: 'rail' });
    expect((d['builder'] as Record<string, unknown>)['template']).toBe('custom');
  });
});

describe('History', () => {
  it('undoes and redoes; a new change clears redo', () => {
    const h = new History<number>();
    h.push(1);
    h.push(2);
    expect(h.undo(3)).toBe(2);
    expect(h.undo(2)).toBe(1);
    expect(h.undo(1)).toBeNull();
    expect(h.redo(1)).toBe(2);
    expect(h.canRedo).toBe(true);
    h.push(2);
    expect(h.canRedo).toBe(false);
  });

  it('keeps 100 steps and skips a repeat', () => {
    const h = new History<number>();
    for (let i = 0; i < 150; i++) h.push(i);
    h.push(149);
    expect(h.size).toBe(100);
    let last: number | null = 150;
    let steps = 0;
    while ((last = h.undo(last!)) !== null) steps++;
    expect(steps).toBe(100);
  });
});
