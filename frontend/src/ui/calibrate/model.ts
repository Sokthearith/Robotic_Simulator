/**
 * The calibration wizard's words and checks (Phase 7 area G, P7-T26;
 * ADR-0029, SAFETY.md rule 11). Pure, no DOM: `tests/unit/calibrate.test.ts`.
 *
 * - `STEPS`: the wizard's steps, in order, with their titles.
 * - `proposalLines`: what a step proposes for the profile, in plain words.
 * - `findingLines`: what a step measured, in plain words.
 * - `parseBenchMove`, `parseAngle`: the numbers the user types (display units).
 * - `calibErrorWords`: a refusal in plain words.
 */
import { detailLines, type CalibProposalJson, type CalibStep, type ErrorDetails } from '../../api/messages';
import { refusalWords, sentence } from '../../app/motion';
import { fmtAmount, fmtNumber, STEP_LIMIT_SI, type JointUnits } from '../tuning/units';

export type WizardStepId = 'bench' | 'wiring' | 'direction' | 'gear' | 'zero' | 'limits' | 'autotune' | 'save';

export interface WizardStep {
  id: WizardStepId;
  title: string;
  /** The `hw.calib.<step>` results that count as this step done. */
  calib: readonly CalibStep[];
}

export const STEPS: readonly WizardStep[] = [
  { id: 'bench', title: 'Safety', calib: [] },
  { id: 'wiring', title: 'Wiring', calib: ['wiring'] },
  { id: 'direction', title: 'Direction', calib: ['direction'] },
  { id: 'gear', title: 'Gear ratio', calib: ['gear', 'protractor'] },
  { id: 'zero', title: 'Zero', calib: ['zero'] },
  { id: 'limits', title: 'Travel limits', calib: ['mark_end'] },
  { id: 'autotune', title: 'Auto-tune', calib: ['autotune'] },
  { id: 'save', title: 'Save', calib: [] },
];

/** A calibration move (bench rules, SAFETY.md rule 11): at most 15° or 15 mm. */
export const BENCH_MOVE_SI = { angular: (15 * Math.PI) / 180, linear: 0.015 } as const;

/** How far a bench move may go, in the joint's display unit (15 for degrees and mm). */
export function benchMoveLimit(u: JointUnits): number {
  const si = u.linear ? BENCH_MOVE_SI.linear : BENCH_MOVE_SI.angular;
  return Number((si * u.scale).toPrecision(3));
}

export type NumberCheck = { ok: true; si: number } | { ok: false; error: string };

/** A number the user typed in display units → SI; `max` (display units) bounds its size when given. */
export function parseAngle(text: string, u: JointUnits, what: string, max?: number): NumberCheck {
  const t = text.trim();
  if (t === '') return { ok: false, error: `Type ${what} first.` };
  const v = Number(t);
  if (!Number.isFinite(v)) return { ok: false, error: `${sentence(what)} must be a number, like 10.` };
  if (max !== undefined && Math.abs(v) > max + 1e-9) {
    return { ok: false, error: `At most ${fmtAmount(max, u)} on the bench, so nothing was sent. Type a smaller number.` };
  }
  return { ok: true, si: v / u.scale };
}

/** The protractor move: not zero, at most 15° (15 mm). */
export function parseBenchMove(text: string, u: JointUnits): NumberCheck {
  const r = parseAngle(text, u, 'how far to move', benchMoveLimit(u));
  if (r.ok && r.si === 0) return { ok: false, error: "A move of 0 doesn't turn the joint: type a size like 10." };
  if (!r.ok) return r;
  const max = u.linear ? BENCH_MOVE_SI.linear : BENCH_MOVE_SI.angular;
  return { ok: true, si: Math.sign(r.si) * Math.min(Math.abs(r.si), max) };
}

/** The auto-tune step size: like a step test, at most 5° (5 mm). */
export function parseTuneStep(text: string, u: JointUnits): NumberCheck {
  const max = u.linear ? STEP_LIMIT_SI.linear : STEP_LIMIT_SI.angular;
  const r = parseAngle(text, u, 'a step size', Number((max * u.scale).toPrecision(3)));
  if (!r.ok) return r;
  if (r.si <= 0) return { ok: false, error: 'The step size must be more than 0, like 5.' };
  return { ok: true, si: Math.min(r.si, max) };
}

/** An SI amount in the joint's display unit: `5.2°`, `12mm`. */
export function amount(si: number, u: JointUnits, digits = 2): string {
  return fmtAmount(si * u.scale, u, digits);
}

/** Gains as `kp 8, ki 0.5`. */
export function gainsText(gains: Readonly<Record<string, number>>): string {
  return Object.entries(gains)
    .map(([k, v]) => `${k} ${fmtNumber(v, 4)}`)
    .join(', ');
}

/** An open-loop motor turning the wrong way: the fix is the profile's motor invert, built into the sketch. */
export const REGENERATE_WORDS =
  'Motor: turns the wrong way. The fix (motor invert) is saved in the profile and built into the board’s sketch: after saving, regenerate the sketch and flash it again';

/** A profile name the backend takes: `[a-z0-9_-]`, at most 64. Empty: the profile in use. */
export function profileNameError(name: string): string | null {
  if (name === '') return null;
  return /^[a-z0-9_-]{1,64}$/.test(name)
    ? null
    : 'A profile name uses only small letters, digits, - and _ (at most 64), like bench-arm.';
}

/** What a step proposes for the hardware profile, in plain words (one line each). */
export function proposalLines(p: CalibProposalJson | null | undefined, u: JointUnits): string[] {
  if (!p) return [];
  const out: string[] = [];
  if (p.direction !== undefined) {
    out.push(p.direction === -1 ? 'Direction: reversed (−1), so the joint turns the way the model shows' : 'Direction: as wired (+1)');
  }
  if (p.encoder_invert !== undefined) {
    out.push(p.encoder_invert ? 'Motor encoder: count the other way (inverted)' : 'Motor encoder: counts the right way');
  }
  if (p.encoder2_invert !== undefined) {
    out.push(p.encoder2_invert ? 'Joint encoder: count the other way (inverted)' : 'Joint encoder: counts the right way');
  }
  if (p.gear_ratio !== undefined) out.push(`Gear ratio: ${fmtNumber(p.gear_ratio, 4)} motor turns per joint turn`);
  if (p.zero_offset !== undefined) out.push(`Zero offset: ${amount(p.zero_offset, u)}`);
  if (p.lower !== undefined) out.push(`Lower travel limit: ${amount(p.lower, u, 1)}`);
  if (p.upper !== undefined) out.push(`Upper travel limit: ${amount(p.upper, u, 1)}`);
  if (p.gains) out.push(`Gains: ${gainsText(p.gains)}`);
  if (p.servo_park !== undefined) out.push(`Servo park angle: ${amount(p.servo_park, u, 1)}`);
  if (p.regenerate_sketch) out.push(REGENERATE_WORDS);
  return out;
}

/** Later proposals for the same joint win, field by field; `gains` as a whole. */
export function mergeProposal(a: CalibProposalJson | undefined, b: CalibProposalJson | null | undefined): CalibProposalJson {
  const out: CalibProposalJson = { ...(a ?? {}) };
  for (const [k, v] of Object.entries(b ?? {})) {
    if (v === undefined || v === null) continue;
    (out as Record<string, unknown>)[k] = v;
  }
  return out;
}

/** True when a proposal has something to write (a sketch note alone is not). */
export function hasProposal(p: CalibProposalJson | undefined): boolean {
  if (!p) return false;
  return Object.entries(p).some(([k, v]) => k !== 'regenerate_sketch' && v !== undefined && v !== null);
}

const FINDING_WORDS: Record<string, string> = {
  motor: 'Motor encoder',
  joint: 'Joint encoder',
  opposite: 'The two encoders count opposite ways',
  configured: 'Gear ratio in the profile',
  measured: 'Gear ratio measured',
  moved: 'Moved',
  counts: 'Encoder counts',
  runs: 'Runs',
  overshoot: 'Overshoot',
  settling_time: 'Settling time',
  iae: 'IAE',
  position: 'Position',
  value: 'Position',
};

/** A measurement in words. Unknown keys are shown as sent, so nothing is hidden. */
export function findingLines(step: CalibStep, findings: Readonly<Record<string, unknown>> | undefined): string[] {
  if (!findings) return [];
  const out: string[] = [];
  for (const [key, v] of Object.entries(findings)) {
    const label = FINDING_WORDS[key] ?? key.replace(/_/g, ' ');
    if (typeof v === 'boolean') {
      if (step === 'wiring' && (key === 'motor' || key === 'joint')) {
        out.push(`${label}: ${v ? 'saw the joint move' : "didn't see it move"}`);
      } else if (key === 'opposite') {
        if (v) out.push(label);
      } else out.push(`${label}: ${v ? 'yes' : 'no'}`);
    } else if (typeof v === 'number') {
      out.push(`${label}: ${fmtNumber(v, 4)}`);
    } else if (typeof v === 'string') {
      out.push(`${label}: ${v.replace(/_/g, ' ')}`);
    } else if (Array.isArray(v)) {
      out.push(`${label}: ${v.length} item${v.length === 1 ? '' : 's'}`);
    } else if (v && typeof v === 'object') {
      const inner = Object.entries(v as Record<string, unknown>)
        .filter(([, x]) => typeof x === 'number' || typeof x === 'string' || typeof x === 'boolean')
        .map(([k, x]) => `${k} ${typeof x === 'number' ? fmtNumber(x, 4) : String(x)}`);
      if (inner.length) out.push(`${label}: ${inner.join(', ')}`);
    }
  }
  return out;
}

/** The wiring step's live ticks (`hw.calib.progress` `data`): which encoders have seen the joint move. */
export function wiringTicks(data: Readonly<Record<string, unknown>> | undefined): { motor: boolean | null; joint: boolean | null } {
  const pick = (v: unknown) => (typeof v === 'boolean' ? v : null);
  return { motor: pick(data?.['motor']), joint: pick(data?.['joint']) };
}

/** One auto-tune run (`hw.calib.progress` `data`), when it has the documented shape. */
export interface TuneRun {
  gains: Record<string, number>;
  overshoot: number | null;
  settling_time: number | null;
  iae: number | null;
}

export function tuneRun(data: Readonly<Record<string, unknown>> | undefined): TuneRun | null {
  if (!data) return null;
  const g = data['gains'];
  if (!g || typeof g !== 'object') return null;
  const gains: Record<string, number> = {};
  for (const [k, v] of Object.entries(g as Record<string, unknown>)) if (typeof v === 'number') gains[k] = v;
  const num = (v: unknown) => (typeof v === 'number' && Number.isFinite(v) ? v : null);
  return { gains, overshoot: num(data['overshoot']), settling_time: num(data['settling_time']), iae: num(data['iae']) };
}

/** A run in one line: `kp 8, kd 0.05 · overshoot 4 % · settles in 0.21 s · IAE 0.004`. */
export function tuneRunWords(run: TuneRun): string {
  const parts = [gainsText(run.gains)];
  if (run.overshoot !== null) parts.push(`overshoot ${fmtNumber(run.overshoot, 1)} %`);
  parts.push(run.settling_time === null ? "didn't settle" : `settles in ${fmtNumber(run.settling_time, 3)} s`);
  if (run.iae !== null) parts.push(`IAE ${fmtNumber(run.iae, 4)}`);
  return parts.join(' · ');
}

export interface CalibError {
  code: string;
  message: string;
  hint?: string;
  details?: ErrorDetails;
}

/** A refused calibration request in plain words. */
export function calibErrorWords(e: CalibError): string {
  const lines = detailLines(e.details);
  const details = lines.length ? ` (${lines.join('; ')})` : '';
  const hint = e.hint ? ` ${sentence(e.hint)}` : '';
  switch (e.code) {
    case 'BENCH_NOT_CONFIRMED':
      return 'Nothing moved: confirm the bench and the E-stop first (step 1, Safety).';
    case 'NOT_AVAILABLE':
      return "This version of the backend can't calibrate yet. Nothing was sent.";
    case 'NOT_SUPPORTED':
      return `This board can't do that step: ${sentence(e.message + details)} Skip it, or use another way.`;
    case 'HW_BUSY':
      return 'Another tab or computer controls this device. Calibrate it from the tab that connected it.';
    case 'HW_NOT_READY':
      return `Not ready: ${sentence(e.message + details)}${hint}`;
    case 'TIMEOUT':
      return "The backend didn't answer in time. Press STOP if anything is still moving, then try again.";
    case 'DISCONNECTED':
    case 'CLOSED':
      return 'The connection to the backend was lost. It reconnects by itself; confirm the bench again, then retry.';
    case 'OUT_OF_LIMITS':
    case 'COLLISION':
    case 'HW_FAULT':
    case 'HW_NOT_CONNECTED':
    case 'HW_TIMEOUT':
      return refusalWords(e);
    default:
      return `${sentence(e.message + details)}${hint}`;
  }
}
