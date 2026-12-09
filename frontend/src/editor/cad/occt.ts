/**
 * Read a STEP file with `occt-import-js` (OpenCascade as WebAssembly,
 * ADR-0032). Runs in the worker (`step.worker.ts`), or on the main thread
 * when a worker can't start. The ~7 MB `.wasm` is served by Vite as an asset
 * of this chunk (no CDN); nothing here loads until a STEP file is imported.
 */
import occtimportjs, { type Occt, type OcctNode } from 'occt-import-js';
import wasmUrl from 'occt-import-js/dist/occt-import-js.wasm?url';
import { detectUnit, type CadUnit, type StepMesh, type StepNode, type StepRead } from './model';

const OCCT_UNIT: Record<CadUnit, 'millimeter' | 'meter' | 'inch'> = { mm: 'millimeter', m: 'meter', in: 'inch' };

let occt: Promise<Occt> | null = null;

function loadOcct(): Promise<Occt> {
  occt ??= occtimportjs({ locateFile: () => wasmUrl });
  occt.catch(() => (occt = null));
  return occt;
}

function node(n: OcctNode): StepNode {
  return { name: n.name ?? '', meshes: [...n.meshes], children: n.children.map(node) };
}

/** The file's assembly tree and solids, numbers in the unit the file declares (else mm). */
export async function readStepBytes(bytes: Uint8Array, onStage: (stage: 'loading' | 'reading') => void): Promise<StepRead> {
  onStage('loading');
  const reader = await loadOcct();
  onStage('reading');
  // The unit lives in the DATA section; its first megabytes are enough.
  const unit = detectUnit(new TextDecoder('latin1').decode(bytes.subarray(0, 4 * 1024 * 1024)));
  const result = reader.ReadStepFile(bytes, { linearUnit: OCCT_UNIT[unit ?? 'mm'] });
  if (!result.success) throw new Error('OpenCascade could not read it (is the file complete?)');
  const meshes: StepMesh[] = result.meshes.map((m) => ({
    name: m.name ?? '',
    color: m.color ?? m.brep_faces.find((f) => f.color)?.color ?? null,
    positions: Float32Array.from(m.attributes.position.array),
    indices: Uint32Array.from(m.index.array),
  }));
  return { root: node(result.root), meshes, unit };
}
