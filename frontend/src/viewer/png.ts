/**
 * *PNG*: the 3D view as an image (Phase 7, P7-T8).
 *
 * The canvas is drawn once more and read straight away, in the same task,
 * so it works without `preserveDrawingBuffer`. Helpers (the drag gizmo) are
 * hidden for that one frame.
 */
import type * as THREE from 'three';

/** `robot-<name>-<YYYYMMDD-HHMMSS>.png`, local time; safe as a file name. */
export function pngFileName(robot: string, at: Date): string {
  const two = (n: number) => String(n).padStart(2, '0');
  const stamp =
    `${at.getFullYear()}${two(at.getMonth() + 1)}${two(at.getDate())}` +
    `-${two(at.getHours())}${two(at.getMinutes())}${two(at.getSeconds())}`;
  const safe = robot.replace(/[^A-Za-z0-9_-]+/g, '_') || 'robot';
  return `robot-${safe}-${stamp}.png`;
}

/** Draw the scene and return it as a PNG data URL, with `hide` hidden for that frame. */
export function capturePng(
  renderer: THREE.WebGLRenderer,
  scene: THREE.Scene,
  camera: THREE.Camera,
  hide: readonly THREE.Object3D[] = [],
): string {
  const was = hide.map((o) => o.visible);
  for (const o of hide) o.visible = false;
  try {
    renderer.render(scene, camera);
    return renderer.domElement.toDataURL('image/png');
  } finally {
    hide.forEach((o, i) => (o.visible = was[i]!));
  }
}

/** Save `url` as `fileName` through a temporary link. */
export function downloadUrl(url: string, fileName: string): void {
  const a = document.createElement('a');
  a.href = url;
  a.download = fileName;
  a.hidden = true;
  document.body.append(a);
  a.click();
  a.remove();
}
