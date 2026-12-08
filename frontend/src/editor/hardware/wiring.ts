/**
 * The wiring diagram of one joint, drawn as SVG from the backend's model
 * (`POST /api/editor/hardware/wiring`, `hardware/wiring.py`). Generic: it
 * draws boxes (nodes, placed by their `col` and `row`) and wires between
 * their pins, coloured by kind; it knows no board, driver or motor.
 *
 * - `layoutWiring(model)`: where every box, pin and wire goes (pure, tested).
 * - `renderWiring(model)`: the `<svg>` (`role="img"`, a `<title>`, a legend).
 *   Its colours are fixed on a light panel, so a downloaded file looks the
 *   same as the page; every kind also differs by line style or width.
 * - `describeWiring(model)`: the same wiring as plain sentences, for the
 *   text list screen readers read.
 * - `svgFile(svg)`: the SVG as a standalone file, for *Download SVG*.
 */
import type { WiringNodeJson, WiringV2Json } from '../../api/rest';

const SVG = 'http://www.w3.org/2000/svg';
const BOX_W = 220;
const COL_GAP = 120;
const HEAD = 42;
const PIN_H = 18;
const ROW_GAP = 56;
const PAD = 28;
const LEGEND_H = 64;

type WireKind = WiringV2Json['wires'][number]['kind'];

/** Each wire kind: its colour, width, dash, and what the legend and the text list call it. */
export const WIRE_STYLE: Record<WireKind | 'missing', { colour: string; width: number; dash: string; label: string }> = {
  signal: { colour: '#1d4ed8', width: 2, dash: '', label: 'logic signal' },
  pwm: { colour: '#0369a1', width: 2, dash: '8 3', label: 'PWM / step pulses' },
  can: { colour: '#15803d', width: 2.4, dash: '', label: 'CAN' },
  feedback: { colour: '#7e22ce', width: 2, dash: '', label: 'encoder feedback' },
  logic: { colour: '#a16207', width: 2, dash: '', label: 'logic power' },
  motor_power: { colour: '#b91c1c', width: 4, dash: '', label: 'motor power' },
  phase: { colour: '#c2410c', width: 4, dash: '', label: 'motor phases' },
  ground: { colour: '#334155', width: 1.6, dash: '2 3', label: 'ground (GND)' },
  missing: { colour: '#dc2626', width: 2.4, dash: '6 4', label: 'not mapped yet' },
};

export interface PlacedNode extends WiringNodeJson {
  x: number;
  y: number;
  w: number;
  h: number;
}

export interface RoutedWire {
  from: string;
  to: string;
  kind: WireKind;
  label: string;
  missing: boolean;
  /** The SVG path (`M… H… V… H…`). */
  d: string;
  /** Where its label goes. */
  labelAt: [number, number];
}

export interface WiringLayout {
  nodes: PlacedNode[];
  wires: RoutedWire[];
  width: number;
  height: number;
}

const r1 = (v: number): number => Math.round(v * 10) / 10;

function split(end: string): [string, string] {
  const at = end.indexOf(':');
  return [end.slice(0, at), end.slice(at + 1)];
}

/** Where every box, pin and wire of the diagram goes. */
export function layoutWiring(model: WiringV2Json): WiringLayout {
  const cols = model.nodes.map((n) => n.col);
  const minCol = Math.min(0, ...cols);
  const rows = [...new Set(model.nodes.map((n) => n.row))].sort((a, b) => a - b);
  const height = (n: WiringNodeJson): number => HEAD + Math.max(n.pins.length, 1) * PIN_H + 10;
  // Boxes in one cell (the same col and row) stack; a row is as tall as its tallest cell.
  const cell = (n: WiringNodeJson): string => `${n.col}:${n.row}`;
  const cellHeights = new Map<string, number>();
  const above = new Map<WiringNodeJson, number>();
  for (const n of model.nodes) {
    const used = cellHeights.get(cell(n)) ?? 0;
    above.set(n, used);
    cellHeights.set(cell(n), used + height(n) + (used ? 16 : 0));
  }
  let y = PAD;
  const rowY = new Map<number, number>();
  for (const row of rows) {
    rowY.set(row, y);
    const tallest = Math.max(...model.nodes.filter((n) => n.row === row).map((n) => cellHeights.get(cell(n)) ?? 0));
    y += tallest + ROW_GAP;
  }
  const nodes: PlacedNode[] = model.nodes.map((n) => {
    const stacked = above.get(n) ?? 0;
    return {
      ...n,
      x: PAD + (n.col - minCol) * (BOX_W + COL_GAP),
      y: (rowY.get(n.row) ?? PAD) + stacked + (stacked ? 16 : 0),
      w: BOX_W,
      h: height(n),
    };
  });
  const byId = new Map(nodes.map((n) => [n.id, n]));
  const pinY = (n: PlacedNode, pin: string): number => n.y + HEAD + Math.max(n.pins.indexOf(pin), 0) * PIN_H + PIN_H / 2;
  const lanes = new Map<string, number>();
  const lane = (key: string): number => {
    const k = lanes.get(key) ?? 0;
    lanes.set(key, k + 1);
    return k;
  };
  const wires: RoutedWire[] = [];
  for (const w of model.wires) {
    const [aId, aPin] = split(w.from);
    const [bId, bPin] = split(w.to);
    const a = byId.get(aId);
    const b = byId.get(bId);
    if (!a || !b) continue;
    const ya = pinY(a, aPin);
    const yb = pinY(b, bPin);
    let d: string;
    let labelAt: [number, number];
    if (a.col !== b.col) {
      const forward = a.col < b.col;
      const xa = forward ? a.x + a.w : a.x;
      const xb = forward ? b.x : b.x + b.w;
      const gap = Math.min(a.col, b.col);
      const k = lane(`gap${gap}`);
      const mid = (forward ? xa : xb) + COL_GAP / 2 + ((k % 9) - 4) * 9;
      d = `M${r1(xa)},${r1(ya)} H${r1(mid)} V${r1(yb)} H${r1(xb)}`;
      labelAt = [mid + 4, (ya + yb) / 2];
    } else {
      // One above the other (a supply over its driver, an encoder under it): round the left side.
      const k = lane(`left${a.col}`);
      const x = a.x - 14 - (k % 6) * 8;
      d = `M${r1(a.x)},${r1(ya)} H${r1(x)} V${r1(yb)} H${r1(b.x)}`;
      labelAt = [x - 4, (ya + yb) / 2];
    }
    wires.push({ ...w, d, labelAt });
  }
  const right = Math.max(...nodes.map((n) => n.x + n.w)) + PAD;
  return { nodes, wires, width: Math.max(right, 720), height: y - ROW_GAP + PAD + LEGEND_H };
}

function el<K extends keyof SVGElementTagNameMap>(tag: K, attrs: Record<string, string | number>, text?: string): SVGElementTagNameMap[K] {
  const node = document.createElementNS(SVG, tag);
  for (const [key, value] of Object.entries(attrs)) node.setAttribute(key, String(value));
  if (text !== undefined) node.textContent = text;
  return node;
}

const styleOf = (w: { kind: WireKind; missing: boolean }): (typeof WIRE_STYLE)[WireKind] => (w.missing ? WIRE_STYLE.missing : WIRE_STYLE[w.kind]);

/** The diagram as an `<svg>` element. `titleId` names its `<title>` (for `aria-labelledby`). */
export function renderWiring(model: WiringV2Json, titleId: string): SVGSVGElement {
  const layout = layoutWiring(model);
  const svg = el('svg', {
    xmlns: SVG,
    viewBox: `0 0 ${r1(layout.width)} ${r1(layout.height)}`,
    width: r1(layout.width),
    height: r1(layout.height),
    role: 'img',
    'aria-labelledby': titleId,
    class: 'hws-wiring-svg',
    'font-family': 'system-ui, sans-serif',
  });
  svg.append(el('title', { id: titleId }, `Wiring of ${model.title}`));
  svg.append(el('rect', { x: 0, y: 0, width: r1(layout.width), height: r1(layout.height), fill: '#f8fafc', rx: 10 }));
  for (const w of layout.wires) {
    const s = styleOf(w);
    svg.append(
      el('path', {
        d: w.d,
        fill: 'none',
        stroke: s.colour,
        'stroke-width': s.width,
        ...(s.dash ? { 'stroke-dasharray': s.dash } : {}),
        'stroke-linejoin': 'round',
        'data-kind': w.kind,
        'data-missing': String(w.missing),
      }),
    );
    if (w.label) {
      svg.append(el('text', { x: r1(w.labelAt[0]), y: r1(w.labelAt[1]), fill: s.colour, 'font-size': 11, 'font-weight': 700 }, w.label));
    }
  }
  for (const n of layout.nodes) {
    const g = el('g', { 'data-node': n.id, 'data-kind': n.kind });
    g.append(el('rect', { x: n.x, y: n.y, width: n.w, height: n.h, rx: 8, fill: '#ffffff', stroke: '#64748b', 'stroke-width': 1.2 }));
    g.append(el('text', { x: n.x + 10, y: n.y + 17, fill: '#0f172a', 'font-size': 12.5, 'font-weight': 700 }, clip(n.label, 30)));
    if (n.note) g.append(el('text', { x: n.x + 10, y: n.y + 32, fill: '#475569', 'font-size': 10.5 }, clip(n.note, 36)));
    n.pins.forEach((pin, k) => {
      const py = n.y + HEAD + k * PIN_H + PIN_H / 2;
      g.append(el('circle', { cx: n.x, cy: py, r: 2.5, fill: '#0f172a' }));
      g.append(el('circle', { cx: n.x + n.w, cy: py, r: 2.5, fill: '#0f172a' }));
      g.append(el('text', { x: n.x + 10, y: py + 4, fill: '#0f172a', 'font-size': 11 }, clip(pin, 34)));
    });
    svg.append(g);
  }
  // The legend: every kind, its line and its name.
  const entries = Object.entries(WIRE_STYLE) as [WireKind | 'missing', (typeof WIRE_STYLE)[WireKind]][];
  const top = layout.height - LEGEND_H + 14;
  const per = Math.max(1, Math.floor((layout.width - 2 * PAD) / 150));
  entries.forEach(([kind, s], k) => {
    const x = PAD + (k % per) * 150;
    const y = top + Math.floor(k / per) * 20;
    const g = el('g', { 'data-legend': kind });
    g.append(el('line', { x1: x, y1: y, x2: x + 26, y2: y, stroke: s.colour, 'stroke-width': s.width, ...(s.dash ? { 'stroke-dasharray': s.dash } : {}) }));
    g.append(el('text', { x: x + 32, y: y + 4, fill: '#334155', 'font-size': 11 }, s.label));
    svg.append(g);
  });
  return svg;
}

function clip(text: string, n: number): string {
  return text.length > n ? `${text.slice(0, n - 1)}…` : text;
}

/** The wiring as sentences: one per wire (missing ones say so), then the notes. */
export function describeWiring(model: WiringV2Json): string[] {
  const label = new Map(model.nodes.map((n) => [n.id, n.label]));
  const lines = model.wires.map((w) => {
    const [aId, aPin] = split(w.from);
    const [bId, bPin] = split(w.to);
    const what = w.missing ? `${WIRE_STYLE[w.kind].label}, not mapped yet: choose a pin` : WIRE_STYLE[w.kind].label;
    const extra = w.label ? `, ${w.label}` : '';
    return `${label.get(aId) ?? aId} ${aPin} to ${label.get(bId) ?? bId} ${bPin} (${what}${extra})`;
  });
  return [...lines, ...model.notes];
}

/** The SVG as a standalone file's text. */
export function svgFile(svg: SVGSVGElement): string {
  return `<?xml version="1.0" encoding="UTF-8"?>\n${new XMLSerializer().serializeToString(svg)}\n`;
}
