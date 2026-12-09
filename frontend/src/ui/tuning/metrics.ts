/**
 * A step test's result in plain words (P5-T8, ADR-0013): overshoot, rise,
 * peak and settling time, steady-state error and tracking error, all from
 * `hw.step_result`. A time that is absent didn't happen ("didn't settle").
 * Pure, no DOM (tests/unit/tuningStep.test.ts).
 */
import type { StepMetricsJson, TrackingErrorJson } from '../../api/messages';
import { fmtAmount, fmtNumber, type JointUnits } from './units';

export type MetricKey = 'overshoot' | 'rise' | 'peak' | 'settling' | 'steady' | 'tracking' | 'iae';

export interface MetricLine {
  key: MetricKey;
  /** The plain sentence. */
  text: string;
  /** The number it is about (%, s or display units), or null when it didn't happen. */
  value: number | null;
}

/** Seconds for people: `0.123 s`. */
export function fmtSeconds(s: number): string {
  return `${fmtNumber(s, 3)} s`;
}

/** The backend leaves a time out when it didn't happen; tolerate `null` too. */
function absent(v: number | null | undefined): v is null | undefined {
  return v === undefined || v === null;
}

export function metricLines(m: StepMetricsJson, tracking: TrackingErrorJson | null, u: JointUnits): MetricLine[] {
  const step = Math.abs(m.target - m.initial) * u.scale;
  const band = `${fmtNumber(m.band * 100, 1)} %`;
  const lines: MetricLine[] = [];

  const over = Math.max(0, m.overshoot);
  lines.push({
    key: 'overshoot',
    value: over,
    text:
      over > 0
        ? `Overshoot ${fmtNumber(over, 1)} % (the joint went ${fmtAmount((over / 100) * step, u)} past the target)`
        : "No overshoot (the joint didn't go past the target)",
  });

  lines.push(
    absent(m.rise_time)
      ? { key: 'rise', value: null, text: "Rise time: it didn't reach 90 % of the step" }
      : {
          key: 'rise',
          value: m.rise_time,
          text: `Rise time ${fmtSeconds(m.rise_time)} (from 10 % to 90 % of the step)`,
        },
  );

  if (!absent(m.peak_time) && over > 0) {
    lines.push({ key: 'peak', value: m.peak_time, text: `Peak at ${fmtSeconds(m.peak_time)}` });
  }

  lines.push(
    absent(m.settling_time)
      ? {
          key: 'settling',
          value: null,
          text: `Settling time: didn't settle (it never stayed within ${band} of the step around the target)`,
        }
      : {
          key: 'settling',
          value: m.settling_time,
          text: `Settling time ${fmtSeconds(m.settling_time)} (then it stayed within ${band} of the step around the target)`,
        },
  );

  const sse = Math.abs(m.steady_state_error) * u.scale;
  lines.push({
    key: 'steady',
    value: sse,
    text:
      fmtNumber(sse, 2) === '0'
        ? `Steady-state error ${fmtAmount(0, u)} (it ended on the target)`
        : `Steady-state error ${fmtAmount(sse, u)} (how far from the target it ended up)`,
  });

  // Phase 7 (P7-T23): one number to compare runs by.
  if (!absent(m.iae) && Number.isFinite(m.iae)) {
    const iae = m.iae * u.scale;
    lines.push({
      key: 'iae',
      value: iae,
      text: `IAE ${fmtNumber(iae, 3)}${u.symbol.trim()}·s (integrated absolute error: the area between the target and the position; smaller is better)`,
    });
  }

  if (tracking && tracking.samples > 0) {
    lines.push({
      key: 'tracking',
      value: tracking.rms * u.scale,
      text: `Tracking error ${fmtAmount(tracking.rms * u.scale, u)} on average (RMS), ${fmtAmount(tracking.max_abs * u.scale, u)} at worst`,
    });
  }
  return lines;
}

/** One line under the chart: what was asked. */
export function stepSummary(m: StepMetricsJson, u: JointUnits): string {
  const from = m.initial * u.scale;
  const to = m.target * u.scale;
  return `${u.label}: a step from ${fmtAmount(from, u, 1)} to ${fmtAmount(to, u, 1)}`;
}
