/**
 * DOM side of the v4 UI: robot picker, mode switch, IK target sliders, joint
 * sliders, joint telemetry, HUD and theme toggle. No robotics logic here.
 */
import type { JointLimit, LegacyConfig, RobotType, SolverResult, Vec3Json } from '../api/messages';
import { ROBOT_TYPES } from '../api/messages';
import type { PathType } from '../app/paths';
import type { InterferenceResult } from '../collision/interference';
import { byId } from './dom';
import { fmtJoint, fmtM } from './format';

export type Mode = 'ik' | 'fk' | 'selftest';
const AXES = ['x', 'y', 'z'] as const;

export class Ui {
  readonly robotSelect = byId<HTMLSelectElement>('select-robot-type');
  readonly themeButton = byId<HTMLButtonElement>('btn-theme-toggle');
  readonly modeIk = byId<HTMLButtonElement>('btn-mode-ik');
  readonly modeFk = byId<HTMLButtonElement>('btn-mode-fk');
  readonly targetSliders = {
    x: byId<HTMLInputElement>('slider-target-x'),
    y: byId<HTMLInputElement>('slider-target-y'),
    z: byId<HTMLInputElement>('slider-target-z'),
  };
  readonly pathButtons: Record<PathType | 'off', HTMLButtonElement> = {
    off: byId('btn-path-off'),
    lissajous: byId('btn-path-lissajous'),
    circle: byId('btn-path-circle'),
    box: byId('btn-path-box'),
  };
  readonly selftestOutput = byId<HTMLPreElement>('selftest-output');

  fillRobotOptions(cfg: LegacyConfig, selected: RobotType): void {
    this.robotSelect.replaceChildren(
      ...ROBOT_TYPES.map((type) => new Option(cfg[type].name, type, false, type === selected)),
    );
  }

  setTheme(dark: boolean): void {
    const html = document.documentElement;
    html.classList.toggle('dark', dark);
    html.classList.toggle('light', !dark);
    byId('theme-icon-sun').classList.toggle('hidden', !dark);
    byId('theme-icon-moon').classList.toggle('hidden', dark);
    byId('theme-text').innerText = dark ? 'Light mode' : 'Dark mode';
  }

  setMode(mode: Mode): void {
    this.modeIk.setAttribute('aria-pressed', String(mode === 'ik'));
    this.modeFk.setAttribute('aria-pressed', String(mode === 'fk'));
    byId('panel-ik').classList.toggle('hidden', mode !== 'ik');
    byId('panel-fk').classList.toggle('hidden', mode !== 'fk');
  }

  setPath(type: PathType | 'off'): void {
    for (const [name, btn] of Object.entries(this.pathButtons)) {
      btn.setAttribute('aria-pressed', String(name === type));
    }
  }

  configureTargetSliders(ws: { x: [number, number]; y: [number, number]; z: [number, number] }): void {
    for (const ax of AXES) {
      this.targetSliders[ax].min = String(ws[ax][0]);
      this.targetSliders[ax].max = String(ws[ax][1]);
    }
  }

  readTargetSliders(): Vec3Json {
    return {
      x: parseFloat(this.targetSliders.x.value),
      y: parseFloat(this.targetSliders.y.value),
      z: parseFloat(this.targetSliders.z.value),
    };
  }

  showTarget(target: Vec3Json): void {
    for (const ax of AXES) {
      this.targetSliders[ax].value = String(target[ax]);
      this.targetSliders[ax].setAttribute('aria-valuetext', `${target[ax].toFixed(2)} metres`);
      byId(`val-target-${ax}`).innerText = fmtM(target[ax]);
    }
  }

  buildFkSliders(joints: JointLimit[], values: number[], onInput: (idx: number, value: number) => void): void {
    const container = byId('joint-sliders-container');
    container.replaceChildren();
    joints.forEach((lim, idx) => {
      const div = document.createElement('div');
      div.className = 'card rounded-xl p-2.5';
      const head = document.createElement('div');
      head.className = 'mb-1 flex justify-between text-xs';
      const label = document.createElement('label');
      label.htmlFor = `slider-q${idx + 1}`;
      label.className = 'font-semibold';
      label.textContent = lim.name;
      const value = document.createElement('span');
      value.id = `val-q${idx + 1}`;
      value.className = 'num font-bold text-primary';
      value.textContent = fmtJoint(values[idx]!, lim.unit);
      head.append(label, value);

      const slider = document.createElement('input');
      Object.assign(slider, { type: 'range', id: `slider-q${idx + 1}`, min: String(lim.min), max: String(lim.max), step: '1' });
      slider.value = String(values[idx]);
      slider.addEventListener('input', () => onInput(idx, parseFloat(slider.value)));
      div.append(head, slider);
      container.appendChild(div);
    });
  }

  updateTelemetry(joints: JointLimit[], values: number[], mode: Mode): void {
    const grid = byId('joint-telemetry-grid');
    byId('telemetry-labels').innerText = `Q1..Q${joints.length}`;
    grid.replaceChildren();
    values.forEach((val, idx) => {
      const unit = joints[idx]!.unit;
      const text = fmtJoint(val, unit);
      const box = document.createElement('div');
      box.className = 'card rounded-lg p-2 text-center';
      const name = document.createElement('div');
      name.className = 'text-xs font-bold text-muted';
      name.textContent = `Q${idx + 1}`;
      const v = document.createElement('div');
      v.className = 'num text-primary';
      v.textContent = text;
      box.append(name, v);
      grid.appendChild(box);

      const txt = document.getElementById(`val-q${idx + 1}`);
      if (txt) txt.innerText = text;
      const slider = document.getElementById(`slider-q${idx + 1}`) as HTMLInputElement | null;
      if (slider) {
        if (mode !== 'fk') slider.value = String(val);
        slider.setAttribute('aria-valuetext', unit === 'mm' ? `${val.toFixed(1)} millimetres` : `${val.toFixed(1)} degrees`);
      }
    });
  }

  showLatency(ms: number): void {
    byId('hud-latency').innerText = `${ms.toFixed(1)} ms`;
  }

  /** HUD lines for the latest solver result; returns how the target should look. */
  showSolverStatus(data: SolverResult, mode: Mode): 'clamped' | 'ok' | 'error' {
    const p = data.ee_pos;
    byId('hud-tcp').innerText = `${p.x.toFixed(3)}, ${p.y.toFixed(3)}, ${p.z.toFixed(3)}`;
    byId('hud-error').innerText = `${data.error_mm.toFixed(2)} mm`;
    const reach = byId('hud-reach');
    if (mode === 'ik' && data.clamped) {
      reach.innerText = `Limited (${data.offset_mm} mm)`;
      reach.className = 'num font-bold text-warn';
      return 'clamped';
    }
    reach.innerText = mode === 'ik' ? 'Reachable' : 'FK (manual)';
    reach.className = 'num font-bold text-live';
    return data.error_mm > 1.0 ? 'error' : 'ok';
  }

  showInterference(result: InterferenceResult): void {
    const el = byId('hud-coll');
    const detail = byId('hud-coll-detail');
    if (result.hits.length === 0) {
      el.innerText = '✓ Clear';
      el.className = 'num font-bold text-live';
      detail.innerText = '';
    } else {
      el.innerText = `✗ ${result.hits.length} contact${result.hits.length > 1 ? 's' : ''}`;
      el.className = 'num font-bold text-danger';
      const names = [...new Set(result.hits.map((h) => `${h.a} ↔ ${h.b}`))];
      detail.innerText = names.slice(0, 4).join('\n');
    }
  }
}
