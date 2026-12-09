/**
 * Phase 7 area G, without a DOM: the servo confirmation before *Enable
 * motors* (P7-T20, ADR-0026), the bench confirmation store (ADR-0029), the
 * calibration wizard's words and checks (P7-T26), the "✓ calibrated" marks,
 * and the motor lab's words (P7-T23).
 */
import { describe, expect, it } from 'vitest';
import type { AnalysisEncoderCompare, HwMotion, ServerMessage } from '../../src/api/messages';
import { WsRequestError, type ConnectionStatus, type Outgoing } from '../../src/api/ws';
import { BenchConfirmation, type BenchClient } from '../../src/app/bench';
import { enableWithServos, servoDetails, ServoEnableCancelled } from '../../src/app/servos';
import {
  benchMoveLimit,
  calibErrorWords,
  findingLines,
  hasProposal,
  mergeProposal,
  parseBenchMove,
  parseTuneStep,
  profileNameError,
  proposalLines,
  REGENERATE_WORDS,
  STEPS,
  tuneRun,
  tuneRunWords,
  wiringTicks,
} from '../../src/ui/calibrate/model';
import { calibratedFrom } from '../../src/ui/calibrated';
import { budgetWords, checkPattern, encoderLines, iaeTrend, keepLast, patternWords, runLabel } from '../../src/ui/tuning/labWords';
import { metricLines } from '../../src/ui/tuning/metrics';
import type { JointUnits } from '../../src/ui/tuning/units';

const DEG: JointUnits = { name: 'shoulder', label: 'Shoulder', scale: 180 / Math.PI, symbol: '°', word: 'degrees', linear: false };
const MM: JointUnits = { name: 'z', label: 'Z', scale: 1000, symbol: 'mm', word: 'mm', linear: true };
const rad = (deg: number) => (deg * Math.PI) / 180;

const MOTION: HwMotion = { v: 1, type: 'hw.motion', enabled: true, speed: 0.25 };
const SERVO_REFUSAL = new WsRequestError('CONFIRM_NEEDED', 'the servo joint gripper will jump', undefined, undefined, {
  servos: { gripper: 0.7853982 },
});

describe('enable with RC servos (ADR-0026, SAFETY.md rule 12)', () => {
  it('reads the servos and park angles from CONFIRM_NEEDED, nothing else', () => {
    expect(servoDetails(SERVO_REFUSAL)).toEqual({ gripper: 0.7853982 });
    expect(servoDetails(new WsRequestError('CONFIRM_NEEDED', 'gains', undefined, undefined, { gains: {} }))).toBeNull();
    expect(servoDetails(new WsRequestError('HW_NOT_READY', 'x'))).toBeNull();
    expect(servoDetails(new Error('x'))).toBeNull();
  });

  function client(refuseFirst: boolean) {
    const sent: Outgoing[] = [];
    let n = 0;
    return {
      sent,
      api: {
        request: (async (msg: Outgoing) => {
          sent.push(msg);
          await Promise.resolve();
          if (refuseFirst && n++ === 0) throw SERVO_REFUSAL;
          return MOTION;
        }) as never,
      },
    };
  }

  it('asks with exactly the angles the backend named, then resends them', async () => {
    const c = client(true);
    const asked: Record<string, number>[] = [];
    const reply = await enableWithServos(c.api, async (servos) => {
      asked.push({ ...servos });
      return true;
    });
    expect(reply.enabled).toBe(true);
    expect(asked).toEqual([{ gripper: 0.7853982 }]);
    expect(c.sent).toEqual([{ type: 'hw.enable' }, { type: 'hw.enable', confirm_servos: { gripper: 0.7853982 } }]);
  });

  it('sends nothing more when the user cancels, or when there is no dialog', async () => {
    const c = client(true);
    await expect(enableWithServos(c.api, async () => false)).rejects.toBeInstanceOf(ServoEnableCancelled);
    expect(c.sent).toHaveLength(1);
    const d = client(true);
    await expect(enableWithServos(d.api, null)).rejects.toBe(SERVO_REFUSAL);
    expect(d.sent).toHaveLength(1);
  });

  it('never asks for a robot without servos, and asks again on every enable', async () => {
    const c = client(false);
    let asked = 0;
    await enableWithServos(c.api, async () => (asked++, true));
    expect(asked).toBe(0);
    const d = client(true);
    await enableWithServos(d.api, async () => (asked++, true));
    const e = client(true);
    await enableWithServos(e.api, async () => (asked++, true));
    expect(asked).toBe(2);
  });
});

describe('bench confirmation store (ADR-0029)', () => {
  function fake() {
    const handlers = new Map<string, (m: ServerMessage) => void>();
    let status: (s: ConnectionStatus) => void = () => {};
    const sent: Outgoing[] = [];
    const api: BenchClient = {
      on: ((type: string, h: (m: ServerMessage) => void) => {
        handlers.set(type, h);
        return () => {};
      }) as BenchClient['on'],
      onStatus: (h) => {
        status = h;
        return () => {};
      },
      request: (async (msg: Outgoing) => {
        sent.push(msg);
        return { v: 1, type: 'hw.bench', confirmed: true };
      }) as BenchClient['request'],
    };
    return { api, sent, emit: (m: ServerMessage) => handlers.get(m.type)?.(m), status: (s: ConnectionStatus) => status(s) };
  }

  it('confirms with both answers, and is cleared by the backend or a reconnect', async () => {
    const f = fake();
    const bench = new BenchConfirmation(f.api);
    expect(bench.confirmed).toBe(false);
    expect(await bench.confirm()).toBe(true);
    expect(f.sent).toEqual([{ type: 'hw.bench.confirm', on_bench: true, estop_in_reach: true }]);
    f.emit({ v: 1, type: 'hw.bench', confirmed: false, reason: 'a fault' });
    expect(bench.state).toEqual({ confirmed: false, reason: 'a fault' });
    await bench.confirm();
    f.status('closed');
    expect(bench.confirmed).toBe(false);
  });
});

describe('calibration wizard words (P7-T26)', () => {
  it('has the eight steps in order', () => {
    expect(STEPS.map((s) => s.id)).toEqual(['bench', 'wiring', 'direction', 'gear', 'zero', 'limits', 'autotune', 'save']);
  });

  it('keeps every bench move within 15° (15 mm) and every tune step within 5°', () => {
    expect(benchMoveLimit(DEG)).toBe(15);
    expect(benchMoveLimit(MM)).toBe(15);
    const ok = parseBenchMove('10', DEG);
    expect(ok.ok && ok.si).toBeCloseTo(rad(10));
    expect(parseBenchMove('16', DEG)).toMatchObject({ ok: false });
    expect(parseBenchMove('0', DEG)).toMatchObject({ ok: false });
    expect(parseBenchMove('abc', DEG)).toMatchObject({ ok: false });
    const edge = parseBenchMove('15', DEG);
    expect(edge.ok && edge.si).toBeLessThanOrEqual(rad(15));
    expect(parseTuneStep('6', DEG)).toMatchObject({ ok: false });
    expect(parseTuneStep('-2', DEG)).toMatchObject({ ok: false });
    const s = parseTuneStep('5', DEG);
    expect(s.ok && s.si).toBeLessThanOrEqual(0.0873);
  });

  it('says what a step proposes, and merges proposals per joint', () => {
    const p = mergeProposal({ gear_ratio: 5 }, { gear_ratio: 5.2, direction: -1, regenerate_sketch: true });
    expect(p).toEqual({ gear_ratio: 5.2, direction: -1, regenerate_sketch: true });
    const lines = proposalLines({ ...p, lower: rad(-80), gains: { kp: 8 } }, DEG);
    expect(lines).toContain('Gear ratio: 5.2 motor turns per joint turn');
    expect(lines.some((l) => l.startsWith('Direction: reversed'))).toBe(true);
    expect(lines).toContain('Lower travel limit: -80°');
    expect(lines).toContain('Gains: kp 8');
    expect(hasProposal({ regenerate_sketch: true })).toBe(false);
    expect(hasProposal({ encoder2_invert: true })).toBe(true);
  });

  it('says a sketch-only fix (an open-loop motor turning the wrong way) and an inverted motor encoder', () => {
    expect(proposalLines({ regenerate_sketch: true }, DEG)).toEqual([REGENERATE_WORDS]);
    expect(proposalLines({ encoder_invert: true }, DEG)).toEqual(['Motor encoder: count the other way (inverted)']);
    expect(profileNameError('')).toBeNull();
    expect(profileNameError('bench-arm_2')).toBeNull();
    expect(profileNameError('Bench Arm')).toContain('small letters');
  });

  it('puts findings and progress in words', () => {
    expect(findingLines('wiring', { motor: true, joint: true, opposite: true })).toEqual([
      'Motor encoder: saw the joint move',
      'Joint encoder: saw the joint move',
      'The two encoders count opposite ways',
    ]);
    expect(findingLines('gear', { configured: 5, measured: 5.2 })).toEqual(['Gear ratio in the profile: 5', 'Gear ratio measured: 5.2']);
    expect(wiringTicks({ motor: true, joint: false })).toEqual({ motor: true, joint: false });
    const run = tuneRun({ gains: { kp: 8, kd: 0.05 }, overshoot: 4, settling_time: 0.21, iae: 0.004 });
    expect(run && tuneRunWords(run)).toBe('kp 8, kd 0.05 · overshoot 4 % · settles in 0.21 s · IAE 0.004');
    expect(tuneRun({ overshoot: 3 })).toBeNull();
  });

  it('explains refusals', () => {
    expect(calibErrorWords({ code: 'BENCH_NOT_CONFIRMED', message: '' })).toContain('confirm the bench');
    expect(calibErrorWords({ code: 'NOT_AVAILABLE', message: '' })).toContain("can't calibrate yet");
  });
});

describe('"✓ calibrated" marks', () => {
  it('takes the joints whose saved line says calibrated', () => {
    expect(
      calibratedFrom({ saved: ['shoulder: gear ratio, gains, calibrated', 'elbow: gains', 'wrist: calibrated'] }),
    ).toEqual(['shoulder', 'wrist']);
  });
});

describe('motor lab words (P7-T23)', () => {
  it('checks a pattern against the bench rules', () => {
    const ok = checkPattern({ amplitude: '10', period: '2', cycles: '3' }, DEG);
    expect(ok).toMatchObject({ ok: true, period: 2, cycles: 3 });
    expect(ok.ok && ok.amplitude).toBeCloseTo(rad(10));
    expect(checkPattern({ amplitude: '20', period: '2', cycles: '3' }, DEG)).toMatchObject({ ok: false, field: 'amplitude' });
    expect(checkPattern({ amplitude: '5', period: '61', cycles: '3' }, DEG)).toMatchObject({ ok: false, field: 'period' });
    expect(checkPattern({ amplitude: '5', period: '2', cycles: '1.5' }, DEG)).toMatchObject({ ok: false, field: 'cycles' });
    expect(checkPattern({ amplitude: '15', period: '2', cycles: '' }, MM)).toMatchObject({ ok: true, cycles: 1 });
  });

  it('says how a pattern ended', () => {
    expect(patternWords({ v: 1, type: 'hw.pattern', joint: 'shoulder', kind: 'sine', running: false, t: 4.2, cycles_done: 2, reason: 'stopped' }, 'Shoulder')).toBe(
      'Sine wave on Shoulder: stopped after 4.2 s, 2 cycles done.',
    );
  });

  it('finds the backlash and the gear error in the encoder compare', () => {
    const r: AnalysisEncoderCompare = {
      v: 1,
      type: 'analysis.encoder_compare',
      recording: 'r-7',
      joint: 'shoulder',
      delta: { mean: 0.0021, rms: 0.0068, max_abs: 0.0121 },
      backlash: rad(0.69),
      drift: 0.0004,
      gear: { configured: 5, suggested: 5.2, error_pct: 4 },
      series: [],
    };
    const lines = encoderLines(r, DEG);
    expect(lines.find((l) => l.key === 'backlash')).toMatchObject({ warn: true, text: expect.stringContaining('Backlash 0.69°') });
    expect(lines.find((l) => l.key === 'gear')).toMatchObject({ warn: true, text: expect.stringContaining('off by 4 %') });
  });

  it('writes the link budget, run labels, the IAE trend and keeps 5 runs', () => {
    expect(budgetWords({ v: 1, type: 'hw.telemetry_budget', device: 'd', auto: true, hz: 200, load: 0.46, encoding: 'bin1' })).toBe(
      'Automatic: 200 Hz · link 46 % busy (bin1)',
    );
    expect(runLabel(2, { kp: 8, ki: 0.5 })).toBe('Run 2 · kp 8, ki 0.5');
    const base = { initial: 0, target: 0.1, overshoot: 0, steady_state_error: 0, band: 0.02 };
    expect(iaeTrend({ ...base, iae: 0.008 }, { ...base, iae: 0.01 })).toContain('down 20 %');
    expect(keepLast([1, 2, 3, 4, 5], 6)).toEqual([2, 3, 4, 5, 6]);
  });

  it('adds IAE to the step metrics', () => {
    const lines = metricLines({ initial: 0, target: rad(5), overshoot: 14, steady_state_error: 0, band: 0.02, iae: 0.0061 }, null, DEG);
    expect(lines.find((l) => l.key === 'iae')?.text).toMatch(/^IAE 0\.35°·s/);
  });
});
