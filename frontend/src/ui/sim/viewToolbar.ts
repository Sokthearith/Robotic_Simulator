/**
 * The view toolbar (Phase 7, P7-T8), bottom of the 3D view: orthographic or
 * perspective, the Iso / Front / Right / Top presets, *Fit* (also `F`,
 * UI_DESIGN.md §10), *PNG* export, and *Drag target* (the IK target's 3D
 * gizmo, `viewer/drag.ts`). The camera math is in `viewer/camera.ts`.
 */
import * as THREE from 'three';
import { VIEW_PRESETS, type Projection, type ViewPreset } from '../../viewer/camera';
import { downloadUrl, pngFileName } from '../../viewer/png';
import { isTyping } from '../graphs/keys';
import { button, el, mountPoint } from './dom';
import type { SimToolContext, SimToolHandle } from './index';
import './sim.css';

/** What the view shows, for Playwright (tests/e2e/sim2.spec.ts). */
interface SimViewHook {
  projection(): Projection;
  /** The IK target's centre on the page, CSS px (to grab the drag gizmo). */
  targetOnPage(): { x: number; y: number };
}

declare global {
  interface Window {
    __simView?: SimViewHook;
  }
}

const PRESET_WORDS: Record<ViewPreset, string> = { iso: 'Iso', front: 'Front', right: 'Right', top: 'Top' };

export function mount(ctx: SimToolContext): SimToolHandle | undefined {
  const root = mountPoint('view-toolbar');
  if (!root) return undefined;
  const { viewer } = ctx.app;

  const ortho = button('Orthographic', { id: 'view-ortho', 'aria-pressed': 'false', title: 'Orthographic (no perspective): sizes stay true across the view' });
  ortho.addEventListener('click', () => {
    const on = viewer.projection !== 'orthographic';
    viewer.setProjection(on ? 'orthographic' : 'perspective');
    ortho.setAttribute('aria-pressed', String(on));
  });

  const presets = VIEW_PRESETS.map((p) => {
    const b = button(PRESET_WORDS[p], { id: `view-${p}`, title: `Look from the ${p === 'iso' ? 'corner' : p}, fitted` });
    b.addEventListener('click', () => viewer.viewFrom(p));
    return b;
  });

  const fit = button('Fit', { id: 'view-fit', 'aria-keyshortcuts': 'F', title: 'Fit the robot in the view (F)' });
  fit.addEventListener('click', () => viewer.fit());
  window.addEventListener('keydown', (e) => {
    if ((e.key === 'f' || e.key === 'F') && !e.ctrlKey && !e.metaKey && !e.altKey && !isTyping(e.target)) {
      viewer.fit();
    }
  });

  const png = button('PNG', { id: 'view-png', title: 'Save the view as a PNG image' });
  png.addEventListener('click', () => {
    const url = viewer.toPng();
    if (url) downloadUrl(url, pngFileName(ctx.app.robot, new Date()));
  });
  if (!viewer.renderer) png.disabled = true;

  const drag = button('Drag target', { id: 'view-drag', 'aria-pressed': String(ctx.app.drag?.enabled ?? false), title: 'Show the arrows that drag the IK target in 3D' });
  drag.addEventListener('click', () => {
    const d = ctx.app.drag;
    if (!d) return;
    d.setEnabled(!d.enabled);
    drag.setAttribute('aria-pressed', String(d.enabled));
  });
  if (!ctx.app.drag) drag.disabled = true;

  root.append(ortho, el('span', { class: 'sim-sep', 'aria-hidden': 'true' }), ...presets, fit, el('span', { class: 'sim-sep', 'aria-hidden': 'true' }), png, drag);
  root.hidden = false;

  window.__simView = {
    projection: () => viewer.projection,
    targetOnPage: () => {
      const p = viewer.targetMarker.getWorldPosition(new THREE.Vector3()).project(viewer.activeCamera);
      const r = viewer.domElement.getBoundingClientRect();
      return { x: r.left + ((p.x + 1) / 2) * r.width, y: r.top + ((1 - p.y) / 2) * r.height };
    },
  };
  return undefined;
}
