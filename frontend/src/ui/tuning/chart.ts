/**
 * The tuning panel's result charts (P5-T8): a step response with its input
 * ramp, and a fitted model over the data. uPlot, set up like the telemetry
 * dock's charts (`ui/graphs/dock.ts`): every line has its own colour AND dash,
 * so neither alone tells them apart, and the numbers are also written as text.
 */
import uPlot from 'uplot';
import type { SeriesJson } from '../../api/messages';
import { seriesScale, type JointUnits } from './units';

/** How one line is drawn. */
export interface LineStyle {
  label: string;
  /** A CSS custom property of styles.css (`--primary`). */
  color: string;
  dash: number[];
  width: number;
}

/** Step test: the commanded ramp dashed, the position solid, the error dotted (as in the dock). */
export const STEP_STYLE: Record<string, LineStyle> = {
  target: { label: 'Target (input)', color: '--warn', dash: [8, 5], width: 2 },
  pos: { label: 'Position', color: '--primary', dash: [], width: 2 },
  err: { label: 'Error', color: '--danger', dash: [2, 3], width: 1.5 },
};

/** Model fit: the data solid, the model's response dashed. */
export const FIT_STYLE = {
  data: { label: 'Recorded', color: '--primary', dash: [], width: 2 },
  model: { label: 'Model', color: '--warn', dash: [8, 5], width: 2 },
} satisfies Record<string, LineStyle>;

/** One line of a chart: its style and its points (display units). */
export interface ChartLine {
  style: LineStyle;
  t: number[];
  y: number[];
}

/** Series in display units, each with its style; `pick` chooses the style by name (null: not drawn). */
export function chartLines(
  series: readonly SeriesJson[],
  u: JointUnits,
  pick: (s: SeriesJson, index: number) => LineStyle | null,
): { lines: ChartLine[]; unit: string } {
  const lines: ChartLine[] = [];
  let unit = '';
  series.forEach((s, i) => {
    const style = pick(s, i);
    if (!style) return;
    const scaled = seriesScale(s.unit, u);
    if (!unit) unit = scaled.unit;
    lines.push({ style, t: s.t, y: s.y.map((v) => v * scaled.scale) });
  });
  return { lines, unit };
}

function cssVar(name: string): string {
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim() || '#888';
}

/** Draw `lines` in `holder` (replacing what was there). Returns the chart, to destroy later. */
export function drawChart(holder: HTMLElement, lines: readonly ChartLine[], unit: string, height = 170): uPlot | null {
  holder.replaceChildren();
  if (!lines.length) return null;
  const muted = cssVar('--text-muted');
  const grid = cssVar('--border');
  const font = '11px "JetBrains Mono Variable", ui-monospace, monospace';
  // Lines may come on different time bases: join them (gaps are spanned).
  const data = uPlot.join(lines.map((l) => [l.t, l.y] as uPlot.AlignedData));
  const opts: uPlot.Options = {
    width: Math.max(220, holder.clientWidth || 290),
    height,
    legend: { show: false },
    cursor: { drag: { x: false, y: false }, points: { show: false } },
    scales: { x: { time: false } },
    axes: [
      {
        stroke: muted,
        font,
        size: 26,
        grid: { stroke: grid, width: 1 },
        ticks: { stroke: grid, width: 1 },
        values: (_u, splits) => splits.map((v) => `${Number(v.toPrecision(3))} s`),
      },
      {
        stroke: muted,
        font,
        size: 58,
        grid: { stroke: grid, width: 1 },
        ticks: { stroke: grid, width: 1 },
        values: (_u, splits) => splits.map((v) => `${Number(v.toPrecision(4))}${unit}`),
      },
    ],
    series: [
      { label: 't' },
      ...lines.map((l) => ({
        label: l.style.label,
        stroke: cssVar(l.style.color),
        width: l.style.width,
        dash: l.style.dash,
        spanGaps: true,
        points: { show: false },
      })),
    ],
  };
  return new uPlot(opts, data, holder);
}

const SVG = 'http://www.w3.org/2000/svg';

/** A legend swatch: a short line in the style's colour and dash. */
export function swatch(style: LineStyle): SVGElement {
  const svg = document.createElementNS(SVG, 'svg');
  svg.setAttribute('width', '28');
  svg.setAttribute('height', '10');
  svg.setAttribute('viewBox', '0 0 28 10');
  svg.setAttribute('aria-hidden', 'true');
  svg.classList.add('tn-swatch');
  const line = document.createElementNS(SVG, 'line');
  line.setAttribute('x1', '1');
  line.setAttribute('x2', '27');
  line.setAttribute('y1', '5');
  line.setAttribute('y2', '5');
  line.setAttribute('stroke-width', String(style.width + 0.5));
  if (style.dash.length) line.setAttribute('stroke-dasharray', style.dash.join(' '));
  line.style.stroke = `var(${style.color})`;
  svg.append(line);
  return svg;
}
