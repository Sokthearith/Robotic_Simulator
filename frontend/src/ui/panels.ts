/**
 * DOM side of the UI: robot picker, mode switch, IK target sliders, joint
 * sliders, joint telemetry, HUD and theme toggle. No robotics logic here.
 *
 * Everything comes from the robot description: joint labels, limits and
 * display units, target ranges and which demo paths exist. Values arrive in
 * SI (rad, m, Z-up) and are converted for display only (ADR-0002).
 */
import type { DisplayUnit, IkResult, JointJson, RobotSummary, TargetRange, Vec3 } from '../api/messages';
import type { PathType } from '../app/paths';
import type { InterferenceResult } from '../collision/interference';
import { displayUnit, fromSi, jointRange, toSi } from '../robots/description';
import { byId } from './dom';
import { fmtJoint, fmtM } from './format';

export type Mode = 'ik' | 'fk' | 'selftest';
const AXES = ['x', 'y', 'z'] as const;

/** How each display unit is written and how fine its slider steps are. */
const UNITS: Record<DisplayUnit, { symbol: string; step: number; spoken: string }> = {
  deg: { symbol: '°', step: 1, spoken: 'degrees' },
  rad: { symbol: ' rad', step: 0.01, spoken: 'radians' },
  mm: { symbol: 'mm', step: 1, spoken: 'millimetres' },
  m: { symbol: ' m', step: 0.001, spoken: 'metres' },
};

/** Target slider range when the robot file has no `display.target_range`. */
const DEFAULT_RANGE: TargetRange = { x: [-0.6, 0.6], y: [-0.6, 0.6], z: [0, 0.8] };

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

  /** Robots that load go in the picker; broken files are listed but disabled, with their first problem. */
  fillRobotOptions(robots: RobotSummary[], selected: string): void {
    this.robotSelect.replaceChildren(
      ...robots.map((r) => {
        const ok = r.joints !== null;
        const opt = new Option(ok ? r.title : `${r.name} (file has problems)`, r.name, false, r.name === selected);
        opt.disabled = !ok;
        if (!ok) opt.title = r.problems[0] ?? '';
        return opt;
      }),
    );
    this.showRobotTitle();
  }

  /** The picker is width-capped (a long robot title would push the top bar off screen): the full title is its tooltip. */
  showRobotTitle(): void {
    const opt = this.robotSelect.selectedOptions[0];
    this.robotSelect.title = opt ? opt.text : '';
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
    // Phase 8 S2: the Move section's summary says which way moves the robot; demo paths move the tool (IK only).
    byId('sim-sec-move-line').textContent = mode === 'fk' ? 'Move joints (FK)' : 'Move the tool (IK)';
    byId('sim-sec-paths').hidden = mode !== 'ik';
  }

  setPath(type: PathType | 'off'): void {
    for (const [name, btn] of Object.entries(this.pathButtons)) {
      btn.setAttribute('aria-pressed', String(name === type));
    }
    // The path section's summary names the path playing, so it reads right when the section is closed.
    byId('sim-sec-paths-line').textContent = type === 'off' ? 'Off' : this.pathButtons[type].textContent!.trim();
  }

  /**
   * Hardware mode moves the real robot only while the motors are enabled
   * (Phase 3): until then the joint sliders are locked, and the note says why.
   * Demo paths stay locked on hardware (no path streaming in Phase 3).
   */
  setMotionLocked(hardware: boolean, motorsOn: boolean): void {
    byId('hw-motion-note').hidden = !hardware;
    byId('hw-note-off').hidden = motorsOn;
    byId('hw-note-on').hidden = !motorsOn;
    const locked = hardware && !motorsOn;
    const sliders = byId('joint-sliders-container');
    sliders.inert = locked;
    sliders.classList.toggle('opacity-50', locked);
    for (const btn of Object.values(this.pathButtons)) btn.disabled = hardware;
  }

  /** Move the joint sliders to `q` (SI) without rebuilding them (keeps focus and a drag). */
  setFkSliderValues(joints: JointJson[], q: readonly number[]): void {
    fromSi(joints, q).forEach((val, idx) => {
      const slider = document.getElementById(`slider-q${idx + 1}`) as HTMLInputElement | null;
      if (slider) slider.value = String(val);
    });
  }

  /** Show only the path buttons this robot has a path for. */
  setAvailablePaths(paths: readonly PathType[]): void {
    for (const [name, btn] of Object.entries(this.pathButtons)) {
      btn.classList.toggle('hidden', name !== 'off' && !paths.includes(name as PathType));
    }
  }

  configureTargetSliders(range: TargetRange | null): void {
    const r = range ?? DEFAULT_RANGE;
    for (const ax of AXES) {
      this.targetSliders[ax].min = String(r[ax][0]);
      this.targetSliders[ax].max = String(r[ax][1]);
    }
  }

  readTargetSliders(): Vec3 {
    return AXES.map((ax) => parseFloat(this.targetSliders[ax].value)) as Vec3;
  }

  showTarget(target: Vec3): void {
    AXES.forEach((ax, i) => {
      const v = target[i]!;
      this.targetSliders[ax].value = String(v);
      this.targetSliders[ax].setAttribute('aria-valuetext', `${v.toFixed(2)} metres`);
      byId(`val-target-${ax}`).innerText = fmtM(v);
    });
  }

  /** One slider per moving joint, in its display unit. `onInput` gets the joint index and the SI value. */
  buildFkSliders(joints: JointJson[], q: readonly number[], onInput: (idx: number, si: number) => void): void {
    const container = byId('joint-sliders-container');
    container.replaceChildren();
    const shown = fromSi(joints, q);
    joints.forEach((joint, idx) => {
      const unit = UNITS[displayUnit(joint)];
      const [lo, hi] = fromSi([joint, joint], jointRange(joint));
      const div = document.createElement('div');
      div.className = 'slider-row';
      const head = document.createElement('div');
      head.className = 'slider-row-head';
      const label = document.createElement('label');
      label.htmlFor = `slider-q${idx + 1}`;
      label.textContent = joint.label;
      const value = document.createElement('span');
      value.id = `val-q${idx + 1}`;
      value.className = 'num';
      value.textContent = fmtJoint(shown[idx]!, unit.symbol);
      head.append(label, value);

      const slider = document.createElement('input');
      Object.assign(slider, { type: 'range', id: `slider-q${idx + 1}`, min: String(lo), max: String(hi), step: String(unit.step) });
      slider.value = String(shown[idx]);
      slider.addEventListener('input', () => onInput(idx, toSi([joint], [parseFloat(slider.value)])[0]!));
      div.append(head, slider);
      container.appendChild(div);
    });
  }

  /** Joint readouts from SI values; the joint sliders follow too when `slidersFollow`. */
  updateTelemetry(joints: JointJson[], q: readonly number[], slidersFollow: boolean): void {
    const grid = byId('joint-telemetry-grid');
    byId('telemetry-labels').innerText = `Q1..Q${joints.length}`;
    grid.replaceChildren();
    fromSi(joints, q).forEach((val, idx) => {
      const unit = UNITS[displayUnit(joints[idx]!)];
      const text = fmtJoint(val, unit.symbol);
      // One row per joint: its number, where it sits between its limits, its value.
      const [lo, hi] = fromSi([joints[idx]!, joints[idx]!], jointRange(joints[idx]!));
      const box = document.createElement('div');
      box.className = 'joint-cell';
      box.title = joints[idx]!.label;
      const name = document.createElement('span');
      name.className = 'joint-cell-name';
      name.textContent = `Q${idx + 1}`;
      const range = document.createElement('span');
      range.className = 'joint-cell-range';
      range.setAttribute('aria-hidden', 'true');
      if (Number.isFinite(lo) && Number.isFinite(hi) && hi! > lo!) {
        const at = Math.min(1, Math.max(0, (val - lo!) / (hi! - lo!)));
        const mark = document.createElement('span');
        mark.className = 'joint-cell-mark';
        mark.style.left = `${(at * 100).toFixed(1)}%`;
        range.append(mark);
        box.title = `${joints[idx]!.label}: ${fmtJoint(lo!, unit.symbol)} to ${fmtJoint(hi!, unit.symbol)}`;
      }
      const v = document.createElement('span');
      v.className = 'num joint-cell-value';
      v.textContent = text;
      box.append(name, range, v);
      grid.appendChild(box);

      const txt = document.getElementById(`val-q${idx + 1}`);
      if (txt) txt.innerText = text;
      const slider = document.getElementById(`slider-q${idx + 1}`) as HTMLInputElement | null;
      if (slider) {
        if (slidersFollow) slider.value = String(val);
        slider.setAttribute('aria-valuetext', `${val.toFixed(1)} ${unit.spoken}`);
      }
    });
  }

  showLatency(ms: number): void {
    byId('hud-latency').innerText = Number.isFinite(ms) ? `${ms.toFixed(1)} ms` : '-- ms';
  }

  showTcp(p: Vec3 | undefined): void {
    byId('hud-tcp').innerText = p ? p.map((v) => v.toFixed(3)).join(', ') : '--';
  }

  /** HUD lines for an IK answer; returns how the target should look. */
  showIkResult(res: IkResult): 'clamped' | 'ok' | 'error' {
    const errMm = res.error_m * 1000;
    byId('hud-error').innerText = `${errMm.toFixed(2)} mm`;
    const reach = byId('hud-reach');
    if (res.clamped) {
      const offMm = Math.hypot(...res.requested.map((v, i) => v - res.target[i]!)) * 1000;
      reach.innerText = `Limited (${offMm.toFixed(1)} mm)`;
      reach.className = 'num font-bold text-warn';
      return 'clamped';
    }
    reach.innerText = res.ok ? 'Reachable' : 'Out of reach';
    reach.className = `num font-bold ${res.ok ? 'text-live' : 'text-danger'}`;
    return res.ok && errMm <= 1.0 ? 'ok' : 'error';
  }

  showManual(): void {
    const reach = byId('hud-reach');
    reach.innerText = 'FK (manual)';
    reach.className = 'num font-bold text-live';
    byId('hud-error').innerText = '0.00 mm';
  }

  /**
   * A problem with the robot's drawing (a GLB mesh that didn't load, P6-T5), in
   * the toast the hardware shell also uses. It stays until it is replaced.
   */
  showNotice(text: string): void {
    const toast = byId('toast');
    toast.textContent = text;
    toast.dataset['tone'] = 'warn';
    toast.setAttribute('role', 'status');
    toast.setAttribute('aria-live', 'polite');
    toast.hidden = false;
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
