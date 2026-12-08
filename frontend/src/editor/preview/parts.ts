/**
 * The robot builder's parts in the editor's 3D preview (Phase 7, ADR-0023):
 * each `{shape: part}` visual of the draft, placed in its link's frame as the
 * backend posed it (`POST /api/editor/preview`). Placing a shape in its link
 * is what any viewer does with a link frame: the frames themselves come from
 * the backend (ADR-0001). Pure: no DOM, no three.js, so the unit tests check
 * it as it is; `draw.ts` turns each into a simple mesh.
 */
import type { EditorDraft, EditorPreview } from '../../api/messages';
import { parseQuantity } from '../table/units';
import type { Matrix } from './skeleton';

/** Part kinds drawn round (a cylinder along local z); the rest are boxes (`size`). */
export const ROUND_KINDS = new Set(['housing', 'flange', 'tube', 'quill', 'pedestal', 'riser', 'telescopic', 'tool']);

export interface PreviewPart {
  link: string;
  name: string;
  kind: string;
  /** Round kinds: radius and length (m, along local z). */
  radius: number;
  length: number;
  /** Box kinds: x, y, z sizes (m). */
  size: [number, number, number];
  /** World pose, row-major 4x4. */
  matrix: number[];
  /** `#rrggbb`, from the part's material. */
  color: string;
}

type Rec = Record<string, unknown>;
const isRecord = (v: unknown): v is Rec => typeof v === 'object' && v !== null && !Array.isArray(v);

/** Row-major product a·b of two 4x4 matrices. */
export function multiply(a: readonly number[], b: readonly number[]): number[] {
  const out = new Array<number>(16).fill(0);
  for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) for (let k = 0; k < 4; k++) out[r * 4 + c]! += a[r * 4 + k]! * b[k * 4 + c]!;
  return out;
}

/** A robot-file `origin` (xyz, URDF rpy: R = Rz(yaw)·Ry(pitch)·Rx(roll)) as a row-major 4x4. */
export function originMatrix(origin: unknown): number[] {
  const o = isRecord(origin) ? origin : {};
  const list = (v: unknown) => (Array.isArray(v) ? v : []);
  const [x, y, z] = [0, 1, 2].map((i) => parseQuantity(list(o['xyz'])[i] ?? 0, 'length') ?? 0) as [number, number, number];
  const [r, p, w] = [0, 1, 2].map((i) => parseQuantity(list(o['rpy'])[i] ?? 0, 'angle') ?? 0) as [number, number, number];
  const [cr, sr, cp, sp, cy, sy] = [Math.cos(r), Math.sin(r), Math.cos(p), Math.sin(p), Math.cos(w), Math.sin(w)];
  return [
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y,
    -sp, cp * sr, cp * cr, z,
    0, 0, 0, 1,
  ]; // prettier-ignore
}

function positive(value: unknown, fallback: number): number {
  const v = parseQuantity(value, 'length');
  return v !== null && v > 0 ? v : fallback;
}

/** Every part of the draft, posed by `reply` (empty while the draft has problems). */
export function buildParts(draft: EditorDraft, reply: EditorPreview | null): PreviewPart[] {
  if (!reply || !reply.frames.length) return [];
  const frames = new Map<string, Matrix>(reply.frames.map((f) => [f.name, f.matrix]));
  const materials = isRecord(draft['materials']) ? draft['materials'] : {};
  const colour = (name: unknown): string => {
    const m = typeof name === 'string' ? materials[name] : undefined;
    return isRecord(m) && typeof m['color'] === 'string' ? m['color'] : '#94a3b8';
  };
  const out: PreviewPart[] = [];
  for (const link of Array.isArray(draft['links']) ? (draft['links'] as Rec[]) : []) {
    const frame = frames.get(String(link['name']));
    if (!frame) continue;
    for (const shape of Array.isArray(link['visuals']) ? (link['visuals'] as unknown[]) : []) {
      if (!isRecord(shape) || shape['shape'] !== 'part') continue;
      const kind = String(shape['kind'] ?? '');
      const params = isRecord(shape['params']) ? shape['params'] : {};
      const size = Array.isArray(params['size']) ? params['size'] : [];
      out.push({
        link: String(link['name']),
        name: String(shape['name'] ?? kind),
        kind,
        radius: positive(params['radius'], 0.03),
        length: positive(params['length'], 0.05),
        size: [positive(size[0], 0.1), positive(size[1], 0.04), positive(size[2], 0.02)],
        matrix: multiply(frame, originMatrix(shape['origin'])),
        color: colour(shape['material']),
      });
    }
  }
  return out;
}
