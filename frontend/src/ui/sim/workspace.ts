/**
 * *Show workspace* (Phase 7, P7-T11), in the Jog tab: the points the tool can
 * reach, from `GET /api/robots/{name}/workspace?n=3000` (the backend samples
 * the joint limits, ADR-0001), drawn as a cloud coloured by height
 * (`viewer/cloud.ts`), with the reach and height range in words.
 */
import type { RobotModelJson, WorkspaceJson } from '../../api/messages';
import { fetchWorkspace } from '../../api/rest';
import { createCloud, disposeCloud } from '../../viewer/cloud';
import { button, el, mountPoint } from './dom';
import type { SimToolContext, SimToolHandle } from './index';
import './sim.css';

export const CLOUD_POINTS = 3000;

const mm = (m: number) => `${(m * 1000).toFixed(0)} mm`;

/** `"3000 points. Reach 620 mm (420 mm across the floor), height −100 to +550 mm."` */
export function workspaceWords(w: WorkspaceJson): string {
  const z = (m: number) => `${m > 0 ? '+' : m < 0 ? '−' : ''}${Math.abs(m * 1000).toFixed(0)}`;
  const [lo, hi] = w.z_range;
  const height =
    hi - lo < 0.0005
      ? `all at height ${z(lo)} mm.`
      : `height ${z(lo)} to ${z(hi)} mm. Low points are blue, high ones red.`;
  return `${w.points.length} reachable points. Reach ${mm(w.reach)} (${mm(w.horizontal_reach)} across the floor), ${height}`;
}

class WorkspaceToggle {
  private robot = '';
  private on = false;
  private cloud: ReturnType<typeof createCloud> | null = null;
  private readonly cache = new Map<string, WorkspaceJson>();
  private readonly btn: HTMLButtonElement;
  private readonly status: HTMLParagraphElement;
  /** Bumped on every request, so a slow reply for an old robot is dropped. */
  private seq = 0;

  constructor(
    root: HTMLElement,
    private readonly ctx: SimToolContext,
  ) {
    this.btn = button('Show workspace', { id: 'ws-cloud', 'aria-pressed': 'false' });
    this.btn.addEventListener('click', () => void this.set(!this.on));
    this.status = el('p', { id: 'ws-cloud-status', class: 'sim-status', role: 'status', 'aria-live': 'polite' });
    root.append(
      el('h2', { class: 'sim-h' }, 'Workspace'),
      el('p', { class: 'sim-help' }, 'Where the tool can reach within the joint limits.'),
      el('div', { class: 'sim-row' }, this.btn),
      this.status,
    );
  }

  setRobot(model: RobotModelJson): void {
    if (model.name === this.robot) return;
    this.robot = model.name;
    this.clear();
    if (this.on) void this.set(true);
  }

  private clear(): void {
    this.ctx.app.viewer.setCloud(null);
    if (this.cloud) disposeCloud(this.cloud);
    this.cloud = null;
    this.status.textContent = '';
    delete this.status.dataset.tone;
  }

  private async set(on: boolean): Promise<void> {
    this.on = on;
    this.btn.setAttribute('aria-pressed', String(on));
    const seq = ++this.seq;
    if (!on) {
      this.clear();
      return;
    }
    const robot = this.robot;
    if (!robot) return;
    let w = this.cache.get(robot);
    if (!w) {
      this.status.textContent = 'Sampling the workspace…';
      try {
        w = await fetchWorkspace(robot, CLOUD_POINTS);
      } catch (err) {
        if (seq !== this.seq) return;
        this.status.textContent = `The workspace isn't available: ${err instanceof Error ? err.message : String(err)}`;
        this.status.dataset.tone = 'bad';
        return;
      }
      this.cache.set(robot, w);
    }
    if (seq !== this.seq || robot !== this.robot) return;
    this.clear();
    this.cloud = createCloud(w.points, w.z_range);
    this.ctx.app.viewer.setCloud(this.cloud);
    this.status.textContent = workspaceWords(w);
  }
}

export function mount(ctx: SimToolContext): SimToolHandle | undefined {
  // In the Jog tab, under the pad (jog.ts mounts first: files mount in name order).
  const root = mountPoint('sim-jog');
  if (!root) return undefined;
  const section = el('section', { id: 'ws-section', 'aria-label': 'Workspace' });
  root.append(section);
  const toggle = new WorkspaceToggle(section, ctx);
  return { setRobot: (model) => toggle.setRobot(model) };
}
