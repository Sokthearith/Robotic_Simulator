/**
 * System identification in plain words (P5-T8, ADR-0012): the models the
 * backend fits (`analysis.sysid`), the parameters with their units, and R²
 * with a warning when the fit is poor. Pure, no DOM (tests/unit/tuningFit.test.ts).
 */
import type { AnalysisModel, ModelKind } from '../../api/messages';
import { fmtNumber, type JointUnits } from './units';

/** Below this R² the panel warns that the model doesn't describe the data. */
export const R2_WARN = 0.8;

export interface ModelChoice {
  value: ModelKind;
  label: string;
  /** What it fits, for the help line. */
  help: string;
}

/** The models of WEBSOCKET_API.md §5 `analysis.sysid`. The position model first: it fits a step test. */
export const MODEL_CHOICES: readonly ModelChoice[] = [
  {
    value: 'dc_motor',
    label: 'Position model (DC motor)',
    help: 'K/(s(τs+1)) on the position: how the motor turns the controller output into motion.',
  },
  {
    value: 'fopdt',
    label: 'Speed model (first order + dead time)',
    help: 'K/(τs+1)·e^(−θs) on the speed: a gain, a lag and a delay.',
  },
];

/** What the usual parameter names mean; any other name is shown as sent. */
const PARAM_WORDS: Record<string, string> = {
  K: 'gain',
  tau: 'time constant',
  theta: 'dead time',
};
const PARAM_SYMBOL: Record<string, string> = { tau: 'τ', theta: 'θ' };

export interface ParamLine {
  name: string;
  text: string;
}

/** One side of a unit (`rad/s`, `m`, `s`) in display units: its new text and the factor to multiply by. */
function sideDisplay(unit: string, u: JointUnits): { unit: string; scale: number } {
  const base = u.linear ? 'm' : 'rad';
  if (!new RegExp(`^${base}(?=$|/)`).test(unit)) return { unit, scale: 1 };
  return { unit: `${u.symbol.trim()}${unit.slice(base.length)}`, scale: u.scale };
}

/**
 * A parameter in the joint's display unit, as the chart is: a unit that starts
 * with the joint's SI unit (`rad`, `rad/s`; `m` for a sliding joint) gets `°`
 * or `mm` and its value scaled. A ratio (`rad/s per 1`, `rad/s per rad/s`) is
 * converted on both sides, so units are never mixed (`°/s per °/s`, the value
 * unchanged). Anything else (`s`, `A`) as sent.
 */
export function paramDisplay(value: number, unit: string, u?: JointUnits): { value: number; unit: string } {
  if (!u || u.scale === 1) return { value, unit };
  const [num = '', den] = unit.split(' per ');
  const top = sideDisplay(num, u);
  if (den === undefined) return { value: value * top.scale, unit: top.unit };
  const bottom = sideDisplay(den, u);
  return { value: (value * top.scale) / bottom.scale, unit: `${top.unit} per ${bottom.unit}` };
}

/** Each parameter with its unit, in display units: `τ (time constant) = 0.05 s`, `K (gain) = 573 °/s per 1`. */
export function paramLines(fit: Pick<AnalysisModel, 'params' | 'units'>, u?: JointUnits): ParamLine[] {
  return Object.entries(fit.params).map(([name, raw]) => {
    const { value, unit } = paramDisplay(raw, fit.units[name] ?? '', u);
    const words = PARAM_WORDS[name];
    const symbol = PARAM_SYMBOL[name] ?? name;
    const shown = String(Number(value.toPrecision(4)));
    return { name, text: `${symbol}${words ? ` (${words})` : ''} = ${shown}${unit ? ` ${unit}` : ''}` };
  });
}

export interface R2Words {
  text: string;
  /** A plain warning when the fit is poor, else null. */
  warning: string | null;
}

/** R² in plain words. */
export function r2Words(r2: number): R2Words {
  const percent = fmtNumber(Math.min(100, Math.max(0, r2 * 100)), 0);
  const text = `R² = ${fmtNumber(r2, 3)}: the model explains ${percent} % of how the joint moved.`;
  if (!Number.isFinite(r2) || r2 < R2_WARN) {
    return {
      text,
      warning:
        "Poor fit: this model doesn't match the recording well, so don't rely on its numbers. Try a recording with more movement (a step test), or the other model.",
    };
  }
  return { text, warning: null };
}

/** The model's name for headings. */
export function modelLabel(model: ModelKind): string {
  return MODEL_CHOICES.find((m) => m.value === model)?.label ?? model;
}

/**
 * Which series of `analysis.model` is the model's response: the one named
 * `model` (or ending in `_model`), else the last of several (WEBSOCKET_API.md
 * §5 sends the data, then the model). -1: none (only data).
 */
export function modelSeriesIndex(series: readonly { name: string }[]): number {
  const named = series.findIndex((s) => s.name === 'model' || s.name.endsWith('_model'));
  if (named >= 0) return named;
  return series.length > 1 ? series.length - 1 : -1;
}
