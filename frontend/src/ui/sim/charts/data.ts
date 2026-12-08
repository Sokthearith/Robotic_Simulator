/**
 * The last move's analysis (`MotionAnalysisJson`, computed by the backend) as
 * chart lines and figures in display units: degrees and millimetres
 * (ADR-0002). Pure, no DOM (tests/unit/simCharts.test.ts).
 */
import type { JointJson, MotionAnalysisJson, SeriesJson } from '../../../api/messages';
import type { ChartLine, LineStyle } from '../../tuning/chart';

/** SI unit → display unit and factor. */
const DISPLAY: Record<string, { unit: string; scale: number }> = {
  rad: { unit: '°', scale: 180 / Math.PI },
  'rad/s': { unit: '°/s', scale: 180 / Math.PI },
  m: { unit: 'mm', scale: 1000 },
  'm/s': { unit: 'mm/s', scale: 1000 },
};

export function displayOf(siUnit: string): { unit: string; scale: number } {
  return DISPLAY[siUnit] ?? { unit: siUnit, scale: 1 };
}

/** Each line has its own colour AND dash (never colour alone), as in the dock and tuning charts. */
const COLORS = ['--primary', '--warn', '--live', '--danger', '--axis-z', '--text-muted'];
const DASHES: number[][] = [[], [8, 5], [2, 3], [10, 3, 2, 3], [4, 4], [1, 2]];

export function lineStyle(i: number, label: string): LineStyle {
  return { label, color: COLORS[i % COLORS.length]!, dash: DASHES[i % DASHES.length]!, width: 2 };
}

export interface ChartGroup {
  id: 'positions' | 'speeds' | 'tool';
  title: string;
  lines: ChartLine[];
  /** The y axis unit; empty when the lines mix units (each legend entry then names its own). */
  unit: string;
}

const SPEED = ' speed';
const TOOL = 'tool speed';

function toLines(series: readonly SeriesJson[], label: (s: SeriesJson) => string): { lines: ChartLine[]; unit: string } {
  const units = new Set<string>();
  const lines = series.map((s, i) => {
    const d = displayOf(s.unit);
    units.add(d.unit);
    return { style: lineStyle(i, `${label(s)} (${d.unit})`), t: s.t, y: s.y.map((v) => v * d.scale) };
  });
  return { lines, unit: units.size === 1 ? [...units][0]! : '' };
}

/** Joint positions, joint speeds and tool speed; joints named by their labels. */
export function chartGroups(a: MotionAnalysisJson, joints: readonly JointJson[]): ChartGroup[] {
  const labels = new Map(joints.map((j) => [j.name, j.label || j.name]));
  const order = joints.map((j) => j.name);
  const byOrder = (a1: SeriesJson, b1: SeriesJson, strip = '') =>
    order.indexOf(a1.name.slice(0, a1.name.length - strip.length)) - order.indexOf(b1.name.slice(0, b1.name.length - strip.length));
  const positions = a.series.filter((s) => labels.has(s.name)).sort((x, y) => byOrder(x, y));
  const speeds = a.series
    .filter((s) => s.name !== TOOL && s.name.endsWith(SPEED) && labels.has(s.name.slice(0, -SPEED.length)))
    .sort((x, y) => byOrder(x, y, SPEED));
  const tool = a.series.filter((s) => s.name === TOOL);
  return [
    { id: 'positions', title: 'Joint positions', ...toLines(positions, (s) => labels.get(s.name)!) },
    { id: 'speeds', title: 'Joint speeds', ...toLines(speeds, (s) => labels.get(s.name.slice(0, -SPEED.length))!) },
    { id: 'tool', title: 'Tool speed', ...toLines(tool, () => 'Tool') },
  ];
}

/** The figures under the charts: `[label, value]`. */
export function figures(a: MotionAnalysisJson, joints: readonly JointJson[]): [string, string][] {
  const out: [string, string][] = [
    ['Duration', `${a.duration.toFixed(2)} s`],
    ['Path length', `${(a.path_length * 1000).toFixed(1)} mm`],
    ['Peak tool speed', `${(a.peak_tool_speed * 1000).toFixed(1)} mm/s`],
  ];
  a.peak_joint_speeds.forEach((v, i) => {
    const j = joints[i];
    if (!j) return;
    const d = displayOf(j.type === 'prismatic' ? 'm/s' : 'rad/s');
    out.push([`Peak speed, ${j.label || j.name}`, `${(v * d.scale).toFixed(1)} ${d.unit}`]);
  });
  return out;
}
