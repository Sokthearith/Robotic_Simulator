/**
 * P7-T10: the program panel's model (ui/sim/program/model.ts) and its runner
 * (runner.ts) against a fake backend that answers `program.run`/`program.stop`
 * the way docs/WEBSOCKET_API.md §8 says (P7-T3), including refusals.
 */
import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import type { ProgramChecked, RobotModelJson, ServerMessage } from '../../src/api/messages';
import { WsRequestError, type Outgoing } from '../../src/api/ws';
import { movingJoints } from '../../src/robots/description';
import { poseWords, runWords } from '../../src/ui/sim/program';
import {
  addWaypoint,
  clampDwell,
  clampSpeed,
  moveWaypoint,
  nextName,
  parseProgram,
  programFileName,
  removeWaypoint,
  toProgram,
  updateWaypoint,
  type Waypoint,
} from '../../src/ui/sim/program/model';
import { ProgramRunner, collisionWords, refusedFromError, type RunState, type RunnerClient } from '../../src/ui/sim/program/runner';

const scara = JSON.parse(readFileSync(new URL('../fixtures/robots/scara.json', import.meta.url), 'utf-8')) as RobotModelJson;
const ORDER = scara.joint_order;

function three(): Waypoint[] {
  let list: Waypoint[] = [];
  list = addWaypoint(list, [0, 0, 0, 0]);
  list = addWaypoint(list, [0.5, -0.5, 0.05, 0]);
  list = addWaypoint(list, [1, 0.2, 0.1, 0.3]);
  return list;
}

describe('editing', () => {
  it('adds the pose with the defaults, then copies the last waypoint\'s settings', () => {
    let list = addWaypoint([], [0.1, 0.2, 0.03, 0]);
    expect(list).toEqual([{ name: 'P1', q: [0.1, 0.2, 0.03, 0], move: 'joint', speed: 0.5, dwell: 0, profile: 'trapezoid' }]);
    list = updateWaypoint(list, 0, { move: 'linear', speed: 0.25, dwell: 1, profile: 'quintic' });
    list = addWaypoint(list, [0, 0, 0, 0]);
    expect(list[1]).toMatchObject({ name: 'P2', move: 'linear', speed: 0.25, dwell: 1, profile: 'quintic' });
  });

  it('names never repeat after a delete', () => {
    let list = three();
    list = removeWaypoint(list, 0);
    expect(list.map((w) => w.name)).toEqual(['P2', 'P3']);
    expect(nextName(list)).toBe('P4');
  });

  it('reorders, and leaves the ends alone', () => {
    const list = three();
    expect(moveWaypoint(list, 2, -1).map((w) => w.name)).toEqual(['P1', 'P3', 'P2']);
    expect(moveWaypoint(list, 0, 1).map((w) => w.name)).toEqual(['P2', 'P1', 'P3']);
    expect(moveWaypoint(list, 0, -1).map((w) => w.name)).toEqual(['P1', 'P2', 'P3']);
    expect(moveWaypoint(list, 2, 1).map((w) => w.name)).toEqual(['P1', 'P2', 'P3']);
  });

  it('keeps speed in 1-100 % and dwell in 0-60 s', () => {
    expect(clampSpeed(0)).toBe(0.01);
    expect(clampSpeed(2)).toBe(1);
    expect(clampSpeed(0.333)).toBe(0.33);
    expect(clampSpeed(NaN)).toBe(0.5);
    expect(clampDwell(-1)).toBe(0);
    expect(clampDwell(99)).toBe(60);
    expect(clampDwell(1.26)).toBe(1.3);
    expect(updateWaypoint(three(), 1, { speed: 7 })[1]!.speed).toBe(1);
  });
});

describe('program/0.1 JSON', () => {
  it('saves and loads back the same waypoints', () => {
    const list = updateWaypoint(three(), 1, { move: 'linear', dwell: 2.5, profile: 'quintic', speed: 0.8 });
    const json = toProgram(list, 'scara', ORDER, 'demo');
    expect(json).toMatchObject({ schema: 'program/0.1', name: 'demo', robot: 'scara', joint_order: ORDER });
    expect(json.waypoints[1]).toEqual({ name: 'P2', q: [0.5, -0.5, 0.05, 0], move: 'linear', speed: 0.8, dwell: 2.5, profile: 'quintic' });
    const back = parseProgram(JSON.stringify(json), 'scara', ORDER);
    expect(back).toEqual({ ok: true, name: 'demo', waypoints: list });
  });

  it('fills in the optional fields', () => {
    const text = JSON.stringify({ schema: 'program/0.1', robot: 'scara', joint_order: ORDER, waypoints: [{ q: [0, 0, 0, 0] }] });
    expect(parseProgram(text, 'scara', ORDER)).toEqual({
      ok: true,
      name: null,
      waypoints: [{ name: 'P1', q: [0, 0, 0, 0], move: 'joint', speed: 0.5, dwell: 0, profile: 'trapezoid' }],
    });
  });

  it('refuses another robot, other joints, bad values, with a reason', () => {
    const good = toProgram(three(), 'scara', ORDER);
    const bad = (patch: object) => {
      const r = parseProgram(JSON.stringify({ ...good, ...patch }), 'scara', ORDER);
      expect(r.ok).toBe(false);
      return r.ok ? '' : r.error;
    };
    expect(parseProgram('{nope', 'scara', ORDER)).toEqual({ ok: false, error: 'This file is not JSON.' });
    expect(bad({ schema: 'program/9' })).toContain('not a program/0.1 program');
    expect(bad({ robot: 'articulated' })).toContain('"articulated". Pick that robot first');
    expect(bad({ joint_order: ['a', 'b'] })).toContain('are not this robot');
    expect(bad({ waypoints: [{ q: [0, 0] }] })).toBe('Waypoint 1 needs 4 joint values (q).');
    expect(bad({ waypoints: [{ q: [0, 0, 0, 0], speed: 0 }] })).toContain('speed');
    expect(bad({ waypoints: [{ q: [0, 0, 0, 0], dwell: 61 }] })).toContain('dwell');
    expect(bad({ waypoints: [{ q: [0, 0, 0, 0], move: 'spline' }] })).toContain('unknown move');
    expect(bad({ waypoints: [{ q: [0, 0, 0, 0], profile: 's-curve' }] })).toContain('unknown profile');
  });

  it('file name', () => {
    expect(programFileName('scara')).toBe('program-scara.json');
    expect(programFileName('a b')).toBe('program-a_b.json');
  });
});

describe('words', () => {
  it('shows a pose in degrees and mm', () => {
    expect(poseWords(movingJoints(scara), [Math.PI / 2, -Math.PI / 4, 0.12, 0])).toBe('90°, -45°, 120 mm, 0°');
  });

  it('says where a program is', () => {
    expect(runWords({ kind: 'idle' }, 0)).toBe('No waypoints yet.');
    expect(runWords({ kind: 'idle' }, 1)).toBe('1 waypoint. Ready to play.');
    expect(runWords({ kind: 'playing', t: 1.23, duration: 4, segment: 1, cycle: 0 }, 3)).toBe(
      'Playing: waypoint 2 of 3, 1.2 s of 4.0 s.',
    );
    expect(runWords({ kind: 'playing', t: 0, duration: 4, segment: 0, cycle: 2 }, 3)).toContain('(pass 3)');
    expect(runWords({ kind: 'done', reason: 'finished', t: 4, message: null }, 3)).toContain('Finished in 4.0 s');
    expect(runWords({ kind: 'done', reason: 'stopped', t: 2, message: null }, 3)).toBe('Stopped at 2.0 s.');
  });
});

// ---- the runner against a fake backend ------------------------------------

class FakeBackend {
  readonly requests: Outgoing[] = [];
  answer: (msg: Outgoing) => ServerMessage | WsRequestError = () => {
    throw new Error('no answer');
  };
  private readonly handlers = new Map<string, Set<(m: ServerMessage) => void>>();

  readonly client: RunnerClient = {
    request: (async (msg: Outgoing) => {
      this.requests.push(msg);
      await Promise.resolve();
      const reply = this.answer(msg);
      if (reply instanceof WsRequestError) throw reply;
      this.emit(reply);
      return reply;
    }) as RunnerClient['request'],
    on: ((type: string, handler: (m: ServerMessage) => void) => {
      let set = this.handlers.get(type);
      if (!set) this.handlers.set(type, (set = new Set()));
      set.add(handler);
      return () => set.delete(handler);
    }) as RunnerClient['on'],
  };

  emit(msg: ServerMessage): void {
    for (const h of this.handlers.get(msg.type) ?? []) h(msg);
  }
}

const checked = (patch: Partial<ProgramChecked> = {}): ProgramChecked => ({
  v: 1,
  type: 'program.checked',
  ok: true,
  duration: 3.5,
  segments: [],
  ...patch,
});

describe('ProgramRunner', () => {
  const program = toProgram(three(), 'scara', ORDER);

  it('plays: run, progress, done; loop is sent only when asked', async () => {
    const be = new FakeBackend();
    const states: RunState[] = [];
    const runner = new ProgramRunner(be.client, (s) => states.push(s));
    be.answer = () => checked();
    await runner.play(program, false);
    expect(be.requests[0]).toEqual({ type: 'program.run', program });
    expect(runner.state).toEqual({ kind: 'playing', t: 0, duration: 3.5, segment: 0, cycle: 0 });
    expect(runner.playing).toBe(true);
    be.emit({ v: 1, type: 'program.progress', t: 1.5, segment: 1, duration: 3.5 });
    expect(runner.state).toEqual({ kind: 'playing', t: 1.5, duration: 3.5, segment: 1, cycle: 0 });
    be.emit({ v: 1, type: 'program.done', reason: 'finished', t: 3.5 });
    expect(runner.state).toEqual({ kind: 'done', reason: 'finished', t: 3.5, message: null });
    expect(runner.playing).toBe(false);
    expect(states[0]).toEqual({ kind: 'starting' });

    await runner.play(program, true);
    expect(be.requests[1]).toEqual({ type: 'program.run', program, loop: true });
  });

  it('stop asks the backend; its program.done ends the run', async () => {
    const be = new FakeBackend();
    const runner = new ProgramRunner(be.client, () => {});
    be.answer = (m) =>
      m.type === 'program.run' ? checked() : { v: 1, type: 'program.done', reason: 'stopped', t: 0.7 };
    await runner.play(program, true);
    await runner.stop();
    expect(be.requests.map((r) => r.type)).toEqual(['program.run', 'program.stop']);
    expect(runner.state).toEqual({ kind: 'done', reason: 'stopped', t: 0.7, message: null });
  });

  it('a refused check names the waypoint whose segment collides', async () => {
    const be = new FakeBackend();
    const runner = new ProgramRunner(be.client, () => {});
    be.answer = () =>
      checked({ ok: false, collision: { pairs: [['upper_arm', 'floor']], t: 1.234, segment: 2 }, segment: 2 });
    await runner.play(program, false);
    expect(runner.state).toEqual({
      kind: 'refused',
      message: 'Refused: upper_arm and floor would touch on the way to waypoint 3, 1.23 s into the program.',
      segment: 2,
    });
  });

  it('a refused check without a collision gives the reason', async () => {
    const be = new FakeBackend();
    const runner = new ProgramRunner(be.client, () => {});
    be.answer = () => checked({ ok: false, reason: 'the line leaves the workspace', segment: 1 });
    await runner.play(program, false);
    expect(runner.state).toEqual({ kind: 'refused', message: 'Refused (waypoint 2): the line leaves the workspace', segment: 1 });
  });

  it('a COLLISION error with program details is shown on its waypoint', async () => {
    const be = new FakeBackend();
    const runner = new ProgramRunner(be.client, () => {});
    const details = { pairs: [['link_2', 'base']] as [string, string][], t: 0.5, segment: 0 };
    be.answer = () => new WsRequestError('COLLISION', 'the program collides', undefined, undefined, details);
    await runner.play(program, false);
    expect(runner.state).toEqual({ kind: 'refused', message: collisionWords(details), segment: 0 });
  });

  it('SIM_ONLY on hardware, NOT_AVAILABLE before the backend has programs', async () => {
    const be = new FakeBackend();
    const runner = new ProgramRunner(be.client, () => {});
    be.answer = () => new WsRequestError('SIM_ONLY', 'programs play in the simulator only', 'Switch to Simulate.');
    await runner.play(program, false);
    expect(runner.state).toEqual({
      kind: 'refused',
      message: 'Refused: programs play in the simulator only. Switch to Simulate.',
      segment: null,
    });
    expect(refusedFromError(new WsRequestError('NOT_AVAILABLE', "'program.run' isn't available yet"))).toEqual({
      kind: 'refused',
      message: "Refused: 'program.run' isn't available yet.",
      segment: null,
    });
  });

  it('a lost connection ends a running program', async () => {
    const be = new FakeBackend();
    let status: ((s: 'connecting' | 'open' | 'closed') => void) | null = null;
    const runner = new ProgramRunner({ ...be.client, onStatus: (h) => ((status = h), () => {}) }, () => {});
    be.answer = () => checked();
    await runner.play(program, false);
    status!('closed');
    expect(runner.state).toEqual({ kind: 'done', reason: 'error', t: 0, message: 'the connection to the backend was lost' });
  });

  it('clear forgets a refusal but never a running program; dispose unsubscribes', async () => {
    const be = new FakeBackend();
    const states: RunState[] = [];
    const runner = new ProgramRunner(be.client, (s) => states.push(s));
    be.answer = () => checked();
    await runner.play(program, false);
    runner.clear();
    expect(runner.state.kind).toBe('playing');
    runner.dispose();
    const n = states.length;
    be.emit({ v: 1, type: 'program.done', reason: 'finished', t: 1 });
    expect(states.length).toBe(n);
  });
});
