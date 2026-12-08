/**
 * The kinematic diagram's DOM (P6-T8): one SVG per view from `layoutView`,
 * the symbol legend and the frames table (the diagram as text, for screen
 * readers and anyone who wants the numbers). Colours come from the theme
 * tokens through `diagram.css`.
 */
import type { Vec3Tuple } from '../../api/messages';
import type { DiagramModel, JointMark, Line, SymbolName, ToolMark, ViewLayout } from './layout';
import { R } from './layout';

const SVG = 'http://www.w3.org/2000/svg';

type Attrs = Record<string, string | number>;

export function svg<K extends keyof SVGElementTagNameMap>(tag: K, attrs: Attrs = {}, ...children: Node[]): SVGElementTagNameMap[K] {
  const el = document.createElementNS(SVG, tag);
  for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, String(typeof v === 'number' ? round(v) : v));
  el.append(...children);
  return el;
}

export function html<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  attrs: Record<string, string> = {},
  ...children: (Node | string)[]
): HTMLElementTagNameMap[K] {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, v);
  el.append(...children);
  return el;
}

/** SVG numbers to 1/1000 of a unit: short markup, exact to the eye. */
const round = (v: number): number => Math.round(v * 1000) / 1000;

const line = (l: Line, cls: string): SVGLineElement => svg('line', { x1: l.x1, y1: l.y1, x2: l.x2, y2: l.y2, class: cls });

/** A joint symbol drawn at the origin, its axis along +x (the caller rotates it). */
function symbolShape(symbol: SymbolName): SVGElement[] {
  switch (symbol) {
    case 'circle-dot':
      return [
        svg('circle', { r: R + 5, class: 'kd-halo' }),
        svg('circle', { r: R, class: 'kd-body' }),
        svg('circle', { r: 2.4, class: 'kd-dot' }),
      ];
    case 'cylinder':
      return [
        svg('rect', { x: -1.25 * R - 5, y: -0.75 * R - 5, width: 2.5 * R + 10, height: 1.5 * R + 10, rx: 6, class: 'kd-halo' }),
        svg('line', { x1: -2.1 * R, y1: 0, x2: 2.1 * R, y2: 0, class: 'kd-axisline' }),
        svg('rect', { x: -1.25 * R, y: -0.75 * R, width: 2.5 * R, height: 1.5 * R, rx: 2, class: 'kd-body' }),
        svg('line', { x1: -0.85 * R, y1: -0.75 * R, x2: -0.85 * R, y2: 0.75 * R, class: 'kd-mark' }),
        svg('line', { x1: 0.85 * R, y1: -0.75 * R, x2: 0.85 * R, y2: 0.75 * R, class: 'kd-mark' }),
      ];
    case 'sleeve':
      return [
        svg('rect', { x: -1.5 * R - 5, y: -0.6 * R - 5, width: 3 * R + 10, height: 1.2 * R + 10, rx: 6, class: 'kd-halo' }),
        svg('rect', { x: -1.5 * R, y: -0.6 * R, width: 3 * R, height: 1.2 * R, class: 'kd-body' }),
        svg('line', { x1: -2.3 * R, y1: 0, x2: 2.3 * R, y2: 0, class: 'kd-rod' }),
      ];
    case 'sleeve-end':
      return [
        svg('rect', { x: -R - 5, y: -R - 5, width: 2 * R + 10, height: 2 * R + 10, rx: 6, class: 'kd-halo' }),
        svg('rect', { x: -R, y: -R, width: 2 * R, height: 2 * R, class: 'kd-body' }),
        svg('rect', { x: -0.42 * R, y: -0.42 * R, width: 0.84 * R, height: 0.84 * R, class: 'kd-dot' }),
      ];
  }
}

function jointGroup(mark: JointMark): SVGGElement {
  const g = svg(
    'g',
    {
      class: 'kd-joint',
      'data-joint': mark.joint,
      'data-symbol': mark.symbol,
      'data-kind': mark.kind,
      'data-x': mark.x,
      'data-y': mark.y,
      transform: `translate(${round(mark.x)} ${round(mark.y)}) rotate(${round(mark.angle)})`,
    },
    svg('title', {}, document.createTextNode(`${mark.label} ${mark.joint} (${mark.kind})`)),
    ...symbolShape(mark.symbol),
    svg('circle', { r: R + 7, class: 'kd-hit' }),
  );
  return g;
}

function toolGroup(mark: ToolMark): SVGGElement {
  const parts: SVGElement[] =
    mark.angle === null
      ? [
          // The gripper seen along its approach: two finger ends.
          svg('rect', { x: -0.95 * R, y: -0.55 * R, width: 0.45 * R, height: 1.1 * R, class: 'kd-tool-solid' }),
          svg('rect', { x: 0.5 * R, y: -0.55 * R, width: 0.45 * R, height: 1.1 * R, class: 'kd-tool-solid' }),
        ]
      : [
          svg('path', {
            d: `M ${R} 0 H ${1.7 * R} M ${1.7 * R} ${-0.85 * R} V ${0.85 * R} M ${1.7 * R} ${-0.85 * R} H ${2.7 * R} M ${1.7 * R} ${0.85 * R} H ${2.7 * R}`,
            class: 'kd-tool',
          }),
        ];
  return svg(
    'g',
    {
      class: 'kd-toolmark',
      'data-tool': mark.link,
      'data-symbol': mark.angle === null ? 'gripper-end' : 'gripper',
      transform: `translate(${round(mark.x)} ${round(mark.y)}) rotate(${round(mark.angle ?? 0)})`,
    },
    ...parts,
  );
}

/** Which way the screen's axes point, in the view's bottom-left corner. */
function axesBadge(layout: ViewLayout): SVGGElement {
  const x = 14;
  const y = layout.size - 14;
  const len = 22;
  const color = (axis: string): string => `kd-axis-${axis}`;
  const { right, up } = layout.view.axes;
  return svg(
    'g',
    { class: 'kd-axes' },
    svg('path', { d: `M ${x} ${y} H ${x + len} m -5 -3 l 5 3 l -5 3`, class: `kd-axis ${color(right)}` }),
    svg('path', { d: `M ${x} ${y} V ${y - len} m -3 5 l 3 -5 l 3 5`, class: `kd-axis ${color(up)}` }),
    svg('text', { x: x + len + 4, y: y + 4, class: 'kd-axis-label' }, document.createTextNode(right)),
    svg('text', { x: x - 3, y: y - len - 5, class: 'kd-axis-label' }, document.createTextNode(up)),
  );
}

/** One view's SVG. `id` must be unique on the page (it names the SVG's title). */
export function renderView(layout: ViewLayout, id: string): SVGSVGElement {
  const { view, size } = layout;
  const titleId = `${id}-title`;
  const root = svg(
    'svg',
    { viewBox: `0 0 ${size} ${size}`, role: 'img', 'aria-labelledby': titleId, class: 'kd-svg', 'data-view': view.name },
    svg('title', { id: titleId }, document.createTextNode(`${view.title} view of the robot (${view.axes.right} to the right, ${view.axes.up} up)`)),
  );
  const base = svg(
    'g',
    { class: 'kd-base', 'data-symbol': `base-${layout.base.style}` },
    ...layout.base.hatch.map((l) => line(l, 'kd-hatch')),
    ...layout.base.outline.map((l) => line(l, 'kd-ground')),
  );
  root.append(
    axesBadge(layout),
    base,
    svg('g', { class: 'kd-links' }, ...layout.links.map((l) => line(l, 'kd-link'))),
    svg('g', { class: 'kd-tools' }, ...layout.tools.map(toolGroup)),
    svg('g', { class: 'kd-joints' }, ...layout.joints.map(jointGroup)),
    svg(
      'g',
      { class: 'kd-labels' },
      ...layout.labels.map((l) =>
        svg('text', { x: l.x, y: l.y, 'text-anchor': l.anchor, class: 'kd-label', 'data-joint': l.joint }, document.createTextNode(l.text)),
      ),
    ),
  );
  return root;
}

// ---------------------------------------------------------------------------
// Legend and table

const LEGEND: { symbol: SymbolName | 'base' | 'tool'; text: string }[] = [
  { symbol: 'circle-dot', text: 'Revolute joint, its axis pointing at you' },
  { symbol: 'cylinder', text: 'Revolute joint, its axis across the page' },
  { symbol: 'sleeve', text: 'Prismatic joint (a sleeve the rod slides in)' },
  { symbol: 'base', text: 'Base, fixed to the ground' },
  { symbol: 'tool', text: 'Tool (gripper)' },
];

function legendIcon(symbol: SymbolName | 'base' | 'tool'): SVGSVGElement {
  const s = 40;
  const icon = svg('svg', { viewBox: `0 0 ${s} ${s}`, width: 28, height: 28, 'aria-hidden': 'true', class: 'kd-legend-icon' });
  if (symbol === 'base') {
    for (let k = 0; k < 5; k++) icon.append(svg('line', { x1: 10 + k * 6, y1: 26, x2: 4 + k * 6, y2: 32, class: 'kd-hatch' }));
    icon.append(svg('line', { x1: 20, y1: 10, x2: 20, y2: 26, class: 'kd-ground' }), svg('line', { x1: 4, y1: 26, x2: 36, y2: 26, class: 'kd-ground' }));
  } else if (symbol === 'tool') {
    icon.append(toolGroup({ link: '', x: 2, y: 20, angle: 0 }));
  } else {
    icon.append(svg('g', { transform: 'translate(20 20)' }, ...symbolShape(symbol).filter((el) => !el.classList.contains('kd-halo'))));
  }
  return icon;
}

export function renderLegend(): HTMLElement {
  return html(
    'ul',
    { class: 'kd-legend', 'aria-label': 'Symbols' },
    ...LEGEND.map((item) => html('li', {}, legendIcon(item.symbol), html('span', {}, item.text))),
  );
}

/** Millimetres with one decimal ("-0.0" shown as "0.0"). */
export function fmtMm(m: number): string {
  const s = (m * 1000).toFixed(1);
  return s === '-0.0' ? '0.0' : s;
}

/** A unit axis in words: "+z" when it is a world axis, else its components. */
export function fmtAxis(a: Vec3Tuple): string {
  const names = ['x', 'y', 'z'];
  for (let i = 0; i < 3; i++) {
    if (Math.abs(Math.abs(a[i]!) - 1) < 1e-9) return `${a[i]! > 0 ? '+' : '−'}${names[i]}`;
  }
  return `(${a.map((v) => (Math.abs(v) < 5e-4 ? '0' : v.toFixed(3))).join(', ')})`;
}

const cell = (text: string, cls = 'num'): HTMLTableCellElement => html('td', { class: cls }, text);

/** The frames as a table: the base, each joint (a button that selects it) and each tool. */
export function renderTable(model: DiagramModel, baseName: string): HTMLTableElement {
  const head = html(
    'thead',
    {},
    html(
      'tr',
      {},
      ...['Joint', 'Type', 'x (mm)', 'y (mm)', 'z (mm)', 'Axis'].map((t, i) => html('th', { scope: 'col', class: i > 1 ? 'num' : '' }, t)),
    ),
  );
  const xyz = (p: Vec3Tuple): HTMLTableCellElement[] => p.map((v) => cell(fmtMm(v)));
  const rows: HTMLTableRowElement[] = [
    html('tr', { class: 'kd-row-fixed' }, html('th', { scope: 'row' }, `Base (${baseName})`), cell('fixed to the ground', ''), ...xyz(model.base), cell('–')),
  ];
  for (const j of model.joints) {
    const button = html(
      'button',
      { type: 'button', class: 'kd-pick', 'data-joint': j.name, 'aria-pressed': 'false' },
      html('span', { class: 'kd-var' }, j.label),
      ` ${j.name}`,
    );
    rows.push(
      html(
        'tr',
        { 'data-joint': j.name },
        html('th', { scope: 'row' }, button),
        cell(j.kind === 'prismatic' ? 'prismatic (slides)' : 'revolute (turns)', ''),
        ...xyz(j.origin),
        cell(fmtAxis(j.axis)),
      ),
    );
  }
  for (const t of model.tools) {
    rows.push(html('tr', { class: 'kd-row-fixed' }, html('th', { scope: 'row' }, `Tool (${t.link})`), cell('end of the chain', ''), ...xyz(t.at), cell('–')));
  }
  return html(
    'table',
    { class: 'kd-table' },
    html('caption', {}, 'Joint frames in the base frame, for the pose drawn above. Pick a joint to highlight it in the drawings.'),
    head,
    html('tbody', {}, ...rows),
  );
}
