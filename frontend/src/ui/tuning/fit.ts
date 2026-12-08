/**
 * System identification in plain words (P5-T8, ADR-0012): the models the
 * backend fits (`analysis.sysid`), the parameters with their units, and R²
 * with a warning when the fit is poor. Pure, no DOM (tests/unit/tuningFit.test.ts).
 */
import type { AnalysisModel, ModelKind } from '../../api/messages';
import { fmtNumber } from './units';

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

/** Each parameter with its unit: `τ (time constant) = 0.05 s`. */
export function paramLines(fit: Pick<AnalysisModel, 'params' | 'units'>): ParamLine[] {
  return Object.entries(fit.params).map(([name, value]) => {
    const unit = fit.units[name] ?? '';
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
