/**
 * The motor lab's words and checks (Phase 7 area G, P7-T23; ADR-0029).
 * Pure, no DOM: `tests/unit/motorLab.test.ts`.
 */
import type { AnalysisEncoderCompare, HwPattern, HwTelemetryBudget, PatternKind, StepMetricsJson } from '../../api/messages';
import { fmtAmount, fmtNumber, type JointUnits } from './units';

export const PATTERN_CHOICES: readonly { value: PatternKind; label: string; help: string }[] = [
  {
    value: 'back_and_forth',
    label: 'Back and forth',
    help: 'Moves to +amplitude, then −amplitude, and back: good for finding backlash (play in the gears).',
  },
  { value: 'sine', label: 'Sine wave', help: 'A smooth wave: good for comparing the target and the position.' },
  {
    value: 'triangle',
    label: 'Triangle',
    help: 'Constant speed up, constant speed down: good for checking the speed and the gear ratio.',
  },
];

/** A test pattern's limits (bench rules, SAFETY.md rule 11): ≤ 15° (15 mm), a period ≤ 60 s. */
export const PATTERN_LIMIT_SI = { angular: (15 * Math.PI) / 180, linear: 0.015 } as const;
export const PERIOD_MAX_S = 60;
export const CYCLES_MAX = 1000;

export interface PatternInput {
  amplitude: string;
  period: string;
  cycles: string;
}

export type PatternCheck =
  | { ok: true; amplitude: number; period: number; cycles: number }
  | { ok: false; field: keyof PatternInput; error: string };

/** The pattern fields (amplitude in display units) → SI, or the first thing wrong. */
export function checkPattern(input: PatternInput, u: JointUnits): PatternCheck {
  const limitSi = u.linear ? PATTERN_LIMIT_SI.linear : PATTERN_LIMIT_SI.angular;
  const limit = Number((limitSi * u.scale).toPrecision(3));
  const amp = Number(input.amplitude.trim());
  if (input.amplitude.trim() === '' || !Number.isFinite(amp) || amp <= 0) {
    return { ok: false, field: 'amplitude', error: `Type how far to move, more than 0 and at most ${fmtAmount(limit, u)}.` };
  }
  if (amp > limit + 1e-9) {
    return { ok: false, field: 'amplitude', error: `A test pattern moves at most ${fmtAmount(limit, u)} from where it starts (bench rules). Nothing was sent.` };
  }
  const period = Number(input.period.trim());
  if (!Number.isFinite(period) || period <= 0 || period > PERIOD_MAX_S) {
    return { ok: false, field: 'period', error: `Type the seconds per cycle, more than 0 and at most ${PERIOD_MAX_S}.` };
  }
  const cycles = input.cycles.trim() === '' ? 1 : Number(input.cycles.trim());
  if (!Number.isInteger(cycles) || cycles < 1 || cycles > CYCLES_MAX) {
    return { ok: false, field: 'cycles', error: `Type how many cycles, a whole number from 1 to ${CYCLES_MAX}.` };
  }
  return { ok: true, amplitude: Math.min(amp / u.scale, limitSi), period, cycles };
}

const END_WORDS: Record<NonNullable<HwPattern['reason']>, string> = {
  finished: 'finished',
  stopped: 'stopped',
  fault: 'stopped by a fault',
  disconnected: 'stopped: the device went away',
};

/** A pattern's state in one line. */
export function patternWords(p: HwPattern, label: string): string {
  const kind = PATTERN_CHOICES.find((c) => c.value === p.kind)?.label ?? p.kind;
  if (p.running) return `${kind} on ${label}: running…`;
  const why = p.reason ? END_WORDS[p.reason] : 'ended';
  const cycles = p.cycles_done !== undefined ? `, ${p.cycles_done} cycle${p.cycles_done === 1 ? '' : 's'} done` : '';
  const t = p.t !== undefined ? ` after ${fmtNumber(p.t, 1)} s` : '';
  return `${kind} on ${label}: ${why}${t}${cycles}.`;
}

export interface EncoderLine {
  key: 'backlash' | 'drift' | 'gear' | 'delta';
  text: string;
  /** A problem worth a look (shown with a warning icon). */
  warn: boolean;
}

/** Above this much backlash (rad, 0.5°) or drift, or this gear error (%), the line is a warning. */
const BACKLASH_WARN = (0.5 * Math.PI) / 180;
const GEAR_WARN_PCT = 1;

/** The encoder comparison in plain words. */
export function encoderLines(r: AnalysisEncoderCompare, u: JointUnits): EncoderLine[] {
  const out: EncoderLine[] = [];
  const amt = (si: number) => fmtAmount(si * u.scale, u, 2);
  if (r.backlash !== undefined && r.backlash !== null) {
    out.push({
      key: 'backlash',
      text: `Backlash ${amt(r.backlash)}: the play between the motor and the joint, seen each time the direction changes.`,
      warn: !u.linear && r.backlash > BACKLASH_WARN,
    });
  } else {
    out.push({ key: 'backlash', text: "Backlash: not measured (the joint didn't change direction in this recording).", warn: false });
  }
  if (r.drift !== undefined && r.drift !== null) {
    out.push({
      key: 'drift',
      text: `Drift ${amt(r.drift)}: how much the two encoders moved apart from the start to the end (slipping belt or skipped steps if large).`,
      warn: !u.linear && Math.abs(r.drift) > BACKLASH_WARN,
    });
  }
  if (r.gear) {
    const off = Math.abs(r.gear.error_pct);
    out.push({
      key: 'gear',
      text:
        off < GEAR_WARN_PCT
          ? `Gear ratio checks out: ${fmtNumber(r.gear.configured, 3)} configured, ${fmtNumber(r.gear.suggested, 3)} measured.`
          : `Gear ratio is off by ${fmtNumber(off, 1)} %: ${fmtNumber(r.gear.configured, 3)} configured, ${fmtNumber(r.gear.suggested, 3)} measured. Fix it in the calibration wizard.`,
      warn: off >= GEAR_WARN_PCT,
    });
  }
  out.push({
    key: 'delta',
    text: `Motor − joint: ${amt(r.delta.mean)} on average, ${amt(r.delta.max_abs)} at most (RMS ${amt(r.delta.rms)}).`,
    warn: false,
  });
  return out;
}

/** The link's load in words: `200 Hz · link 46 % busy (bin1)`. */
export function budgetWords(b: HwTelemetryBudget): string {
  const pct = Math.round(b.load * 100);
  return `${b.auto ? 'Automatic: ' : ''}${b.hz} Hz · link ${pct} % busy (${b.encoding})`;
}

/** One past step run, as the overlay's legend names it: `Run 3 · kp 8, ki 0.5`. */
export function runLabel(n: number, gains: Readonly<Record<string, number>> | undefined): string {
  const g = gains
    ? Object.entries(gains)
        .map(([k, v]) => `${k} ${fmtNumber(v, 3)}`)
        .join(', ')
    : '';
  return g ? `Run ${n} · ${g}` : `Run ${n}`;
}

/** Keep the newest `max` runs (newest last). */
export function keepLast<T>(runs: readonly T[], next: T, max = 5): T[] {
  return [...runs, next].slice(-max);
}

/** A short comparison of a run with the one before: `IAE 0.004 (−20 % from the run before)`. */
export function iaeTrend(now: StepMetricsJson, before: StepMetricsJson | undefined): string | null {
  if (now.iae === undefined || before?.iae === undefined || before.iae === 0) return null;
  const change = ((now.iae - before.iae) / before.iae) * 100;
  if (Math.abs(change) < 1) return 'IAE about the same as the run before.';
  return `IAE ${change < 0 ? 'down' : 'up'} ${fmtNumber(Math.abs(change), 0)} % from the run before (${change < 0 ? 'better' : 'worse'}).`;
}
