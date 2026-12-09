/**
 * STEP import, the pure half (ADR-0032): what the STEP reader returns, the
 * parts the dialog lists, the link each part probably belongs to, and the
 * request body for `POST /api/editor/robots/{name}/cad`. No DOM, no
 * kinematics: the backend places the parts (ADR-0001).
 */
import type { CadFrameJson, CadPartJson } from '../../api/messages';

export type CadUnit = 'mm' | 'm' | 'in';
export type Rgb = [number, number, number];

/** One tessellated solid from the STEP file (positions in the file's own unit). */
export interface StepMesh {
  name: string;
  color: Rgb | null;
  positions: Float32Array;
  indices: Uint32Array;
}

export interface StepNode {
  name: string;
  meshes: number[];
  children: StepNode[];
}

/** What `read.ts` returns: the assembly tree, its meshes and the unit the numbers are in. */
export interface StepRead {
  root: StepNode;
  meshes: StepMesh[];
  /** The unit the file declares (and the numbers are in), or null: read as millimetres. */
  unit: CadUnit | null;
}

/** A row of the dialog: one assembly node that has solids. */
export interface CadPartRow {
  /** `Arm / Link_2 / Bracket`: the assembly names from the top. */
  path: string;
  meshes: number[];
  triangles: number;
}

/** The largest STEP file read (ADR-0032). */
export const MAX_STEP_BYTES = 50 * 1024 * 1024;

export const UNIT_LABEL: Record<CadUnit, string> = { mm: 'millimetres', m: 'metres', in: 'inches' };

/** The length unit a STEP file declares, from its text (null: not found). */
export function detectUnit(text: string): CadUnit | null {
  if (/CONVERSION_BASED_UNIT\s*\(\s*'INCH'/i.test(text)) return 'in';
  if (/SI_UNIT\s*\(\s*\.MILLI\.\s*,\s*\.METRE\.\s*\)/i.test(text)) return 'mm';
  if (/SI_UNIT\s*\(\s*\$\s*,\s*\.METRE\.\s*\)/i.test(text)) return 'm';
  return null;
}

/** Why `name` + its first bytes aren't a STEP file we read, or null. */
export function stepFileProblem(name: string, size: number, head: string): string | null {
  if (!/\.(step|stp)$/i.test(name)) return `${name} isn't a STEP file: pick a .step or .stp file.`;
  if (size > MAX_STEP_BYTES) {
    return `${name} is ${(size / 1e6).toFixed(0)} MB: STEP files up to 50 MB are read. Leave out small parts (screws) in your CAD tool and export again.`;
  }
  if (!head.trimStart().startsWith('ISO-10303-21')) {
    return `${name} isn't a STEP file: it doesn't start with ISO-10303-21.`;
  }
  return null;
}

/** The dialog's rows: each assembly node with solids, named by its path. */
export function listParts(read: StepRead): CadPartRow[] {
  const rows: CadPartRow[] = [];
  const seen = new Map<string, number>();
  const walk = (node: StepNode, names: string[]): void => {
    const here = node.name.trim() ? [...names, node.name.trim()] : names;
    if (node.meshes.length) {
      let path = here.join(' / ') || read.meshes[node.meshes[0]!]?.name || 'Part';
      const n = (seen.get(path) ?? 0) + 1;
      seen.set(path, n);
      if (n > 1) path = `${path} (${n})`;
      const triangles = node.meshes.reduce((sum, i) => sum + (read.meshes[i]?.indices.length ?? 0) / 3, 0);
      rows.push({ path, meshes: [...node.meshes], triangles });
    }
    for (const child of node.children) walk(child, here);
  };
  walk(read.root, []);
  // Drop the top assembly's name when every row shares it: "Base" reads better than "arm / Base".
  const first = rows[0]?.path.split(' / ')[0];
  if (first && rows.length > 1 && rows.every((r) => r.path.startsWith(`${first} / `))) {
    for (const r of rows) r.path = r.path.slice(first.length + 3);
  }
  return rows;
}

/** Lower case, letters and digits only; a CAD instance suffix (`-1`, `<2>`) dropped. */
export function normalise(name: string): string {
  return name
    .replace(/<\d+>$/, '')
    .replace(/[-:]\d+$/, '')
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, '');
}

export interface RobotLinks {
  /** Link names in the file's order (the base first). */
  links: readonly string[];
  /** Moving joints in order: name and child link. */
  joints: readonly { name: string; child: string }[];
  base: string;
}

/**
 * The link a part's path probably names, or null ("Leave out"). Tries the
 * part's own name, then each assembly above it: a link name (`Upper_Link-1` ->
 * `upper_link`), a joint name or `J3` (its child link), `link_2` (the third
 * link), `base`, then a link name inside the part's name.
 */
export function guessLink(path: string, robot: RobotLinks): string | null {
  const byNorm = new Map(robot.links.map((l) => [normalise(l), l] as const));
  const names = path.split(' / ').reverse();
  for (const raw of names) {
    const n = normalise(raw);
    if (!n) continue;
    const exact = byNorm.get(n);
    if (exact) return exact;
    const joint = robot.joints.find((j) => normalise(j.name) === n);
    if (joint) return joint.child;
    const jn = /^(?:j|joint|axis)(\d+)$/.exec(n);
    if (jn) {
      const j = robot.joints[Number(jn[1]) - 1];
      if (j) return j.child;
    }
    const ln = /^link(\d+)$/.exec(n);
    if (ln) {
      const l = robot.links[Number(ln[1])];
      if (l) return l;
    }
    if (n === 'base' || n === 'baselink' || n === 'pedestal') return robot.base;
    let best: string | null = null;
    for (const [norm, link] of byNorm) {
      if (norm.length >= 3 && n.includes(norm) && (!best || norm.length > normalise(best).length)) best = link;
    }
    if (best) return best;
  }
  return null;
}

/** A typed array's bytes as base64 (little-endian, as every browser stores them). */
export function toBase64(array: Float32Array | Uint32Array): string {
  const bytes = new Uint8Array(array.buffer, array.byteOffset, array.byteLength);
  let binary = '';
  for (let i = 0; i < bytes.length; i += 0x8000) binary += String.fromCharCode(...bytes.subarray(i, i + 0x8000));
  return btoa(binary);
}

/** The request's parts: one entry per solid of every assigned row (colours kept per solid). */
export function buildParts(read: StepRead, rows: readonly CadPartRow[], links: readonly (string | null)[]): CadPartJson[] {
  const out: CadPartJson[] = [];
  rows.forEach((row, i) => {
    const link = links[i];
    if (!link) return;
    for (const m of row.meshes) {
      const mesh = read.meshes[m];
      if (!mesh || !mesh.indices.length) continue;
      out.push({
        name: row.path,
        link,
        positions: toBase64(mesh.positions),
        indices: toBase64(mesh.indices),
        color: mesh.color,
      });
    }
  });
  return out;
}

/** The CAD frame as the request wants it: offset typed in millimetres, sent in metres. */
export function cadFrame(unit: CadUnit, up: 'z' | 'y', offsetMm: readonly [number, number, number]): CadFrameJson {
  return { unit, up, offset: offsetMm.map((v) => (Number.isFinite(v) ? v / 1000 : 0)) as [number, number, number] };
}
