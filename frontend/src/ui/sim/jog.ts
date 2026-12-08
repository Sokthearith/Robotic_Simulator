/**
 * The *Jog* tab (Phase 7, P7-T11): move the tool one step along X, Y, Z or
 * turn it about them, in the world frame or the tool's own frame. Each
 * press sends `ik.jog`; the backend solves IK (ADR-0001) and moves the robot,
 * and the reply (`ik.result`) moves the IK target with it.
 *
 * Turning needs a robot whose IK sets the whole orientation
 * (`ik.orientation: full`); for the others those buttons are disabled and say
 * why. On hardware a step is at most 5 mm or 5° (WEBSOCKET_API.md), so the
 * pad never asks for more.
 */
import type { IkJog, IkResult, RobotModelJson, Vec3 } from '../../api/messages';
import { WsRequestError } from '../../api/ws';
import { button, el, mountPoint } from './dom';
import type { SimToolContext, SimToolHandle } from './index';
import './sim.css';

export type JogAxis = 'x' | 'y' | 'z' | 'rx' | 'ry' | 'rz';
export type JogFrame = 'world' | 'tool';
export const JOG_AXES: readonly JogAxis[] = ['x', 'y', 'z', 'rx', 'ry', 'rz'];
/** Step choices, mm and degrees. */
export const STEPS_MM = [1, 2, 5, 10, 20, 50] as const;
export const STEPS_DEG = [1, 2, 5, 10, 15] as const;
/** The largest step on hardware, mm and degrees. */
export const HARDWARE_STEP = { mm: 5, deg: 5 } as const;

export interface JogSettings {
  frame: JogFrame;
  stepMm: number;
  stepDeg: number;
  hardware: boolean;
}

/** The step actually sent (capped on hardware), in mm or degrees. */
export function effectiveStep(axis: JogAxis, s: JogSettings): number {
  const turn = axis.startsWith('r');
  const step = turn ? s.stepDeg : s.stepMm;
  if (!s.hardware) return step;
  return Math.min(step, turn ? HARDWARE_STEP.deg : HARDWARE_STEP.mm);
}

/** The `ik.jog` request for one press: `dxyz` in m, `drpy` in rad. */
export function jogRequest(axis: JogAxis, dir: 1 | -1, s: JogSettings, ee?: string): Omit<IkJog, 'v' | 'id'> {
  const step = effectiveStep(axis, s) * dir;
  const vec: Vec3 = [0, 0, 0];
  const k = 'xyz'.indexOf(axis.slice(-1));
  if (axis.startsWith('r')) {
    vec[k] = (step * Math.PI) / 180;
    return { type: 'ik.jog', frame: s.frame, drpy: vec, ...(ee ? { ee } : {}) };
  }
  vec[k] = step / 1000;
  return { type: 'ik.jog', frame: s.frame, dxyz: vec, ...(ee ? { ee } : {}) };
}

/** Whether a robot's IK can turn the tool (`ik.orientation: full`). */
export function canTurn(model: Pick<RobotModelJson, 'ik'>): boolean {
  return model.ik.orientation === 'full';
}

/** What the status line says after a jog. */
export function jogWords(res: IkResult): string {
  const p = res.target.map((v) => `${v >= 0 ? '+' : ''}${(v * 1000).toFixed(1)}`).join(', ');
  if (!res.ok) return `Out of reach: the tool stopped at ${p} mm (${(res.error_m * 1000).toFixed(1)} mm short).`;
  return `Tool at ${p} mm.`;
}

const AXIS_NAME: Record<JogAxis, string> = { x: 'X', y: 'Y', z: 'Z', rx: 'Rx', ry: 'Ry', rz: 'Rz' };

class JogPad {
  private readonly s: JogSettings = { frame: 'world', stepMm: 10, stepDeg: 5, hardware: false };
  private model: RobotModelJson | null = null;
  private busy = false;
  private readonly frameBtns: Record<JogFrame, HTMLButtonElement>;
  private readonly turnBtns: HTMLButtonElement[] = [];
  private readonly turnNote: HTMLParagraphElement;
  private readonly hwNote: HTMLParagraphElement;
  private readonly status: HTMLParagraphElement;

  constructor(
    root: HTMLElement,
    private readonly ctx: SimToolContext,
  ) {
    this.frameBtns = {
      world: button('World', { 'aria-pressed': 'true', id: 'jog-frame-world' }),
      tool: button('Tool', { 'aria-pressed': 'false', id: 'jog-frame-tool' }),
    };
    for (const f of ['world', 'tool'] as const) this.frameBtns[f].addEventListener('click', () => this.setFrame(f));
    const stepSel = el('select', { id: 'jog-step', class: 'sim-select' });
    for (const v of STEPS_MM) stepSel.append(new Option(`${v} mm`, String(v), false, v === this.s.stepMm));
    stepSel.addEventListener('change', () => (this.s.stepMm = Number(stepSel.value)));
    const turnSel = el('select', { id: 'jog-turn', class: 'sim-select' });
    for (const v of STEPS_DEG) turnSel.append(new Option(`${v}°`, String(v), false, v === this.s.stepDeg));
    turnSel.addEventListener('change', () => (this.s.stepDeg = Number(turnSel.value)));

    const grid = el('div', { class: 'sim-jog-grid', role: 'group', 'aria-label': 'Jog the tool' });
    for (const [row, axis] of ['x', 'y', 'z'].entries()) {
      const a = axis as 'x' | 'y' | 'z';
      const r = `r${a}` as JogAxis;
      grid.append(this.jogButton(a, -1, row), this.jogButton(a, 1, row), el('span'), this.jogButton(r, -1, row), this.jogButton(r, 1, row));
    }
    this.turnNote = el('p', { id: 'jog-turn-note', class: 'sim-muted', hidden: true }, "This robot's IK keeps the tool's orientation fixed, so it can't be turned: only X, Y and Z move.");
    this.hwNote = el('p', { class: 'sim-muted', hidden: true }, `On hardware each step is at most ${HARDWARE_STEP.mm} mm or ${HARDWARE_STEP.deg}°.`);
    this.status = el('p', { id: 'jog-status', class: 'sim-status', role: 'status', 'aria-live': 'polite' });
    root.append(
      el('p', { class: 'sim-help' }, 'Move the tool one step at a time. The backend solves the joints.'),
      el('div', { class: 'sim-row', role: 'group', 'aria-label': 'Jog frame' }, el('span', { class: 'sim-muted' }, 'Frame'), this.frameBtns.world, this.frameBtns.tool),
      el(
        'div',
        { class: 'sim-row' },
        el('label', { class: 'sim-field', for: 'jog-step' }, 'Step', stepSel),
        el('label', { class: 'sim-field', for: 'jog-turn' }, 'Turn', turnSel),
      ),
      grid,
      this.turnNote,
      this.hwNote,
      this.status,
    );
    const follow = (mode: string) => {
      this.s.hardware = mode === 'hardware';
      this.hwNote.hidden = !this.s.hardware;
    };
    follow(ctx.hardware.state.mode);
    ctx.hardware.subscribe((st) => follow(st.mode));
  }

  setRobot(model: RobotModelJson): void {
    this.model = model;
    const turn = canTurn(model);
    for (const b of this.turnBtns) {
      b.disabled = !turn;
      if (turn) b.removeAttribute('aria-describedby');
      else b.setAttribute('aria-describedby', 'jog-turn-note');
    }
    this.turnNote.hidden = turn;
    this.status.textContent = '';
  }

  private jogButton(axis: JogAxis, dir: 1 | -1, row: number): HTMLButtonElement {
    const sign = dir > 0 ? '+' : '−';
    const b = button(`${sign}${AXIS_NAME[axis]}`, {
      class: `sim-btn sim-axis-${'xyz'[row]}`,
      'data-jog': `${axis}${dir > 0 ? '+' : '-'}`,
      title: `${axis.startsWith('r') ? 'Turn about' : 'Move along'} ${AXIS_NAME[axis].slice(-1)}, ${dir > 0 ? 'positive' : 'negative'}`,
    });
    b.addEventListener('click', () => void this.jog(axis, dir));
    if (axis.startsWith('r')) this.turnBtns.push(b);
    return b;
  }

  private setFrame(frame: JogFrame): void {
    this.s.frame = frame;
    for (const f of ['world', 'tool'] as const) this.frameBtns[f].setAttribute('aria-pressed', String(f === frame));
  }

  private async jog(axis: JogAxis, dir: 1 | -1): Promise<void> {
    if (this.busy || !this.model) return;
    this.busy = true;
    try {
      const req = jogRequest(axis, dir, this.s);
      const res = await this.ctx.ws.request(req);
      this.ctx.app.applyIkResult(res);
      this.status.textContent = jogWords(res);
      delete this.status.dataset.tone;
    } catch (err) {
      const msg = err instanceof WsRequestError ? `${err.message}${err.hint ? `. ${err.hint}` : ''}` : String(err);
      this.status.textContent = `Jog refused: ${msg}`;
      this.status.dataset.tone = 'bad';
    } finally {
      this.busy = false;
    }
  }
}

export function mount(ctx: SimToolContext): SimToolHandle | undefined {
  const root = mountPoint('sim-jog');
  if (!root) return undefined;
  const pad = new JogPad(root, ctx);
  return { setRobot: (model) => pad.setRobot(model) };
}
