import { describe, expect, it } from 'vitest';
import type { EditorDraft } from '../../src/api/messages';
import {
  AUTO_MATERIAL,
  MAX_JOINTS,
  addJoint,
  axisChoice,
  copyName,
  customTemplate,
  fieldText,
  homePose,
  jointRange,
  jointTag,
  joints,
  moveJoint,
  movingJoints,
  problemCell,
  removeJoint,
  robotNameProblem,
  setAxis,
  setField,
  setName,
  setType,
} from '../../src/editor/table/draft';

type Rec = Record<string, unknown>;
const links = (d: EditorDraft) => d['links'] as { name: string; visuals?: Rec[] }[];
const ees = (d: EditorDraft) => d['end_effectors'] as { name: string; parent: string; origin?: { xyz?: unknown[]; rpy?: unknown[] } }[];
const visualNames = (d: EditorDraft, link: string) => (links(d).find((l) => l.name === link)?.visuals ?? []).map((v) => v['name']);

/** An origin-form robot like scara.yaml, cut down, with extras the table must keep. */
function originRobot(): EditorDraft {
  return {
    schema: 'robot-description/0.1',
    name: 'arm',
    base_link: 'base',
    links: [{ name: 'base', visuals: [{ name: 'plate', shape: 'box', size: [0.1, 0.1, 0.01] }] }, { name: 'l1' }, { name: 'l2' }, { name: 'flange' }],
    joints: [
      { name: 'q1', type: 'revolute', parent: 'base', child: 'l1', origin: { xyz: [0, 0, 0.1] }, axis: [0, 0, 1], limits: { lower: '-90deg', upper: '90deg' }, hardware: { device: 'd', channel: 0 } },
      { name: 'q2', type: 'prismatic', parent: 'l1', child: 'l2', origin: { xyz: ['300mm', 0, 0] }, axis: [0, 0, -1], limits: { lower: 0, upper: 0.2 } },
      { name: 'tool_mount', type: 'fixed', parent: 'l2', child: 'flange' },
    ],
    end_effectors: [{ name: 'tip', parent: 'l2', origin: { xyz: [0, 0, -0.05] } }],
    home: { q1: '10deg', q2: 0.05 },
    collision: { ignore_pairs: [['base', 'l2']], sweep: { q1: [0], q2: { steps: 3 } } },
    ik: { solver: 'dls' },
  };
}

describe('the custom template', () => {
  it('is three revolute D-H rows with the tool on the last D-H frame and simple shapes', () => {
    const d = customTemplate();
    expect(movingJoints(d).map((j) => j.name)).toEqual(['joint_1', 'joint_2', 'joint_3']);
    expect(movingJoints(d).every((j) => j.dh && !j.origin)).toBe(true);
    expect(ees(d)[0]).toEqual({ name: 'tool', parent: 'link_3', origin: { xyz: ['80mm', 0, 0] } });
    expect(visualNames(d, 'link_1')).toEqual(['auto housing', 'auto d bar', 'auto a bar']);
    expect(visualNames(d, 'link_2')).toEqual(['auto housing', 'auto a bar']);
    expect(visualNames(d, 'base')).toEqual(['pedestal']);
    expect((d['materials'] as Rec)[AUTO_MATERIAL]).toBeDefined();
    const bar = links(d)[1]!.visuals![1]!;
    expect(bar).toMatchObject({ shape: 'cylinder', length: '120mm', origin: { xyz: [0, 0, '-60mm'] }, collide: false });
  });
});

describe('editing cells', () => {
  it('writes D-H, origin and limit cells as human strings and shows them back', () => {
    let d = customTemplate();
    d = setField(d, 1, 'alpha', '90deg');
    d = setField(d, 1, 'd', '25mm');
    expect(joints(d)[1]!.dh).toEqual({ theta: '0deg', d: '25mm', a: '150mm', alpha: '90deg' });
    expect(fieldText(joints(d)[1]!, 'alpha')).toBe('90');
    let o = setField(originRobot(), 0, 'y', '20mm');
    o = setField(o, 0, 'yaw', '45deg');
    o = setField(o, 1, 'upper', '250mm');
    expect(joints(o)[0]!.origin).toEqual({ xyz: [0, '20mm', 0.1], rpy: [0, 0, '45deg'] });
    expect(fieldText(joints(o)[0]!, 'z')).toBe('100');
    expect(joints(o)[1]!.limits).toEqual({ lower: 0, upper: '250mm' });
    expect(fieldText(joints(o)[1]!, 'lower')).toBe('0');
  });

  it('never changes the draft it is given', () => {
    const d = originRobot();
    const before = JSON.stringify(d);
    setField(d, 0, 'x', '5mm');
    setName(d, 0, 'renamed');
    setType(d, 1, 'revolute');
    addJoint(d);
    removeJoint(d, 1);
    moveJoint(d, 0, 1);
    expect(JSON.stringify(d)).toBe(before);
  });

  it('keeps the tool on the last D-H frame when that row changes', () => {
    let d = setField(customTemplate(), 2, 'a', '120mm');
    expect(ees(d)[0]!.origin).toEqual({ xyz: ['120mm', 0, 0] });
    d = setField(d, 2, 'alpha', '-90deg');
    expect(ees(d)[0]!.origin).toEqual({ xyz: ['120mm', 0, 0], rpy: ['-90deg', 0, 0] });
    expect(visualNames(d, 'link_3')).toEqual(['auto housing', 'auto a bar']);
  });

  it('leaves a tool that is not on the D-H frame where the file put it', () => {
    const d = customTemplate();
    (ees(d)[0] as Rec)['origin'] = { xyz: [0, 0, 0.05] };
    expect(ees(setField(d, 2, 'a', '10mm'))[0]!.origin).toEqual({ xyz: [0, 0, 0.05] });
  });

  it('renames a joint with its home and sweep entries', () => {
    const d = setName(originRobot(), 0, 'shoulder');
    expect(joints(d)[0]!.name).toBe('shoulder');
    expect(d['home']).toEqual({ shoulder: '10deg', q2: 0.05 });
    expect(Object.keys((d['collision'] as Rec)['sweep'] as Rec)).toEqual(['shoulder', 'q2']);
  });

  it('changes the type, resetting limits, unit and home when the unit changes', () => {
    const d = setType(originRobot(), 0, 'prismatic');
    expect(joints(d)[0]!.type).toBe('prismatic');
    expect(joints(d)[0]!.limits).toEqual({ lower: '0mm', upper: '100mm', velocity: '100mm/s', acceleration: '400mm/s^2' });
    expect(d['home']).toEqual({ q2: 0.05 });
    expect(Object.keys((d['collision'] as Rec)['sweep'] as Rec)).toEqual(['q2']);
    const c = setType(setField(customTemplate(), 0, 'upper', '90deg'), 0, 'continuous');
    expect(joints(c)[0]!.limits).toEqual({ velocity: '120deg/s', acceleration: '360deg/s^2' });
    expect(visualNames(setType(customTemplate(), 2, 'prismatic'), 'link_3')[0]).toBe('auto sleeve');
  });

  it('sets an origin joint axis and recognises the usual ones', () => {
    const d = setAxis(originRobot(), 0, [0, -1, 0]);
    expect(joints(d)[0]!.axis).toEqual([0, -1, 0]);
    expect(axisChoice(joints(d)[0]!)).toBe(3);
    expect(axisChoice({ ...joints(d)[0]!, axis: [0.6, 0.8, 0] })).toBeNull();
  });
});

describe('adding, removing and reordering joints', () => {
  it('adds a joint at the end of the chain; the tool and the fixed flange move to it', () => {
    const d = addJoint(customTemplate());
    const j = joints(d)[3]!;
    expect(j).toMatchObject({ name: 'joint_4', type: 'revolute', parent: 'link_3', child: 'link_4' });
    expect(j.dh).toEqual({ theta: '0deg', d: '0mm', a: '100mm', alpha: '0deg' });
    expect(ees(d)[0]).toEqual({ name: 'tool', parent: 'link_4', origin: { xyz: ['100mm', 0, 0] } });
    expect(visualNames(d, 'link_4')).toEqual(['auto housing', 'auto a bar']);

    const o = addJoint(originRobot());
    const added = joints(o)[2]!;
    expect(added).toMatchObject({ parent: 'l2', origin: { xyz: ['100mm', 0, 0] }, axis: [0, 0, 1] });
    expect(joints(o)[3]).toMatchObject({ name: 'tool_mount', parent: added.child });
    expect(ees(o)[0]!.parent).toBe(added.child);
    expect(jointTag(o, 2)).toBe('J3');
    expect(jointTag(o, 3)).toBe('F');
  });

  it(`stops at ${MAX_JOINTS} moving joints`, () => {
    let d = customTemplate();
    for (let i = 0; i < 10; i++) d = addJoint(d);
    expect(movingJoints(d)).toHaveLength(MAX_JOINTS);
    expect(addJoint(d)).toBe(d);
  });

  it('removes a joint and its link; what hung off the link moves up', () => {
    const d = removeJoint(originRobot(), 1);
    expect(joints(d).map((j) => [j.name, j.parent, j.child])).toEqual([
      ['q1', 'base', 'l1'],
      ['tool_mount', 'l1', 'flange'],
    ]);
    expect(links(d).map((l) => l.name)).toEqual(['base', 'l1', 'flange']);
    expect(ees(d)[0]!.parent).toBe('l1');
    expect(d['home']).toEqual({ q1: '10deg' });
    expect((d['collision'] as Rec)['ignore_pairs']).toEqual([]);
    expect(Object.keys((d['collision'] as Rec)['sweep'] as Rec)).toEqual(['q1']);
    expect(removeJoint(d, 0)).toBe(d); // the last moving joint stays
  });

  it('removing the last D-H row puts the tool on the new last frame', () => {
    const d = removeJoint(customTemplate(), 2);
    expect(ees(d)[0]).toEqual({ name: 'tool', parent: 'link_2', origin: { xyz: ['150mm', 0, 0] } });
  });

  it('reorders by swapping what two joints are; the links stay', () => {
    const d = moveJoint(originRobot(), 0, 1);
    expect(joints(d).slice(0, 2).map((j) => [j.name, j.type, j.parent, j.child])).toEqual([
      ['q2', 'prismatic', 'base', 'l1'],
      ['q1', 'revolute', 'l1', 'l2'],
    ]);
    expect(joints(d)[1]!.hardware).toEqual({ device: 'd', channel: 0 });
    expect(moveJoint(d, 0, -1)).toBe(d);
  });
});

describe('poses, problems, names', () => {
  it('reads ranges and the home pose in SI, clamped to the limits', () => {
    const d = originRobot();
    expect(jointRange(movingJoints(d)[0]!)).toEqual([-Math.PI / 2, Math.PI / 2]);
    expect(jointRange({ ...movingJoints(d)[0]!, type: 'continuous' })).toEqual([-Math.PI, Math.PI]);
    expect(homePose(d)[0]).toBeCloseTo((10 * Math.PI) / 180, 12);
    expect(homePose(d)[1]).toBe(0.05);
    expect(homePose({ ...d, home: { q2: 5 } })[1]).toBe(0.2);
  });

  it('points backend problems at their cell', () => {
    expect(problemCell('joints[2].dh.alpha')).toEqual({ row: 2, field: 'alpha' });
    expect(problemCell('joints[0].dh.a')).toEqual({ row: 0, field: 'a' });
    expect(problemCell('joints[1].origin.xyz[2]')).toEqual({ row: 1, field: 'z' });
    expect(problemCell('joints[1].origin.rpy[0]')).toEqual({ row: 1, field: 'roll' });
    expect(problemCell('joints[3].limits.upper')).toEqual({ row: 3, field: 'upper' });
    expect(problemCell('joints[3].parent')).toEqual({ row: 3, field: null });
    expect(problemCell('joints[3]')).toEqual({ row: 3, field: null });
    expect(problemCell('end_effectors[0].parent')).toBeNull();
  });

  it('checks save names in plain words and offers free copy names', () => {
    expect(robotNameProblem('my_arm')).toBeNull();
    expect(robotNameProblem('')).toMatch(/name/);
    expect(robotNameProblem('My Arm')).toMatch(/lower-case/);
    expect(robotNameProblem('2arm')).toMatch(/starting with a letter/);
    expect(robotNameProblem('../x')).not.toBeNull();
    expect(robotNameProblem('con')).toMatch(/Windows/);
    expect(robotNameProblem('a'.repeat(65))).toMatch(/64/);
    expect(copyName('scara', new Set(['scara']))).toBe('scara_copy');
    expect(copyName('scara', new Set(['scara_copy']))).toBe('scara_copy2');
    expect(copyName('', new Set())).toBe('my_robot_copy');
  });
});
