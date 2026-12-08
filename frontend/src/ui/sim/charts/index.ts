/**
 * The *Charts* tab (Phase 7, P7-T10): the last move's joint positions, joint
 * speeds and tool speed, its path length and peak speeds, and its samples as
 * CSV (`GET /api/motion/last.csv`). The backend computes the analysis and
 * sends it with `program.done` (and `motion.planned`); this draws it with
 * uPlot, styled like the tuning charts (`ui/tuning/chart.ts`).
 */
import 'uplot/dist/uPlot.min.css';
import type uPlot from 'uplot';
import type { JointJson, MotionAnalysisJson, RobotModelJson } from '../../../api/messages';
import { MOTION_CSV_URL } from '../../../api/rest';
import { movingJoints } from '../../../robots/description';
import { drawChart, swatch } from '../../tuning/chart';
import { el, mountPoint } from '../dom';
import type { SimToolContext, SimToolHandle } from '../index';
import '../sim.css';
import { chartGroups, figures } from './data';

const CHART_WIDTH = 330;
const CHART_HEIGHT = 150;

class ChartsPanel {
  private joints: JointJson[] = [];
  private plots: uPlot[] = [];
  private readonly body: HTMLDivElement;
  private readonly empty: HTMLParagraphElement;
  private readonly csv: HTMLAnchorElement;

  constructor(root: HTMLElement, ctx: SimToolContext) {
    this.empty = el('p', { id: 'charts-empty', class: 'sim-help' }, 'No move yet. Play a program and the charts of its motion show here.');
    this.body = el('div', { id: 'charts-body' });
    this.csv = el('a', { id: 'charts-csv', class: 'sim-btn', href: MOTION_CSV_URL, download: 'last-move.csv', hidden: true }, 'Download CSV');
    root.append(this.empty, this.body, el('div', { class: 'sim-row' }, this.csv));
    ctx.ws.on('program.done', (m) => {
      if (m.analysis) this.show(m.analysis);
    });
    ctx.ws.on('motion.planned', (m) => {
      if (m.ok && m.analysis) this.show(m.analysis);
    });
  }

  setRobot(model: RobotModelJson): void {
    this.joints = movingJoints(model);
    this.show(null); // the last move was another robot's
  }

  private show(a: MotionAnalysisJson | null): void {
    for (const p of this.plots) p.destroy();
    this.plots = [];
    this.body.replaceChildren();
    this.empty.hidden = a !== null;
    this.csv.hidden = a === null;
    if (!a) return;
    for (const g of chartGroups(a, this.joints)) {
      const holder = el('div', { class: 'sim-chart', role: 'img', 'aria-label': `${g.title} chart, ${g.lines.length} line${g.lines.length === 1 ? '' : 's'} over ${a.duration.toFixed(2)} s` });
      holder.style.width = `${CHART_WIDTH}px`;
      const legend = el('ul', { class: 'sim-legend' }, ...g.lines.map((l) => el('li', {}, swatch(l.style), l.style.label)));
      this.body.append(el('h2', { class: 'sim-h' }, g.title), legend, holder);
      if (g.lines.length === 0) {
        holder.replaceWith(el('p', { class: 'sim-muted' }, 'Nothing to show for this move.'));
        continue;
      }
      // The legend names each line's unit; the axis shows numbers only (units like mm/s don't fit).
      const plot = drawChart(holder, g.lines, '', CHART_HEIGHT);
      if (plot) this.plots.push(plot);
    }
    this.body.append(
      el('dl', { class: 'sim-stats', id: 'charts-figures' }, ...figures(a, this.joints).flatMap(([k, v]) => [el('dt', {}, k), el('dd', {}, v)])),
    );
  }
}

export function mount(ctx: SimToolContext): SimToolHandle | undefined {
  const root = mountPoint('sim-charts');
  if (!root) return undefined;
  const panel = new ChartsPanel(root, ctx);
  return { setRobot: (model) => panel.setRobot(model) };
}
