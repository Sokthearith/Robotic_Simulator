/**
 * The editor's local file helpers (P6-T7): start a download, and the largest
 * URDF it reads. Every call to the backend (open, save, import, export,
 * preview) is in `api/rest.ts`.
 */

/** Let the browser save `text` as `filename` (a download, no server round trip). */
export function download(filename: string, text: string, type = 'application/xml'): void {
  const url = URL.createObjectURL(new Blob([text], { type }));
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  a.hidden = true;
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 10_000);
}

/** The largest URDF the editor reads (the backend refuses bodies over 2 MB). */
export const MAX_URDF_BYTES = 2 * 1024 * 1024 - 1024;

/** Mesh files the URDF import converts (ADR-0021): each up to 5 MB, 50 MB in all. */
export const MESH_EXTENSIONS = ['.stl', '.obj', '.glb'] as const;
export const MAX_MESH_BYTES = 5 * 1024 * 1024;
export const MAX_MESHES_BYTES = 50 * 1024 * 1024;

/** The *Import URDF…* button's hint. */
export const URDF_PICK_HINT = 'Pick a .urdf file, with its STL, OBJ or GLB mesh files if it has any';

/** A picked URDF and the mesh files picked with it (base64, by file name). */
export interface UrdfPick {
  urdf: File;
  meshes: File[];
}

function extension(name: string): string {
  const at = name.lastIndexOf('.');
  return at < 0 ? '' : name.slice(at).toLowerCase();
}

/**
 * Sort the files picked for *Import URDF…*: one `.urdf` (or `.xml`) and any
 * STL, OBJ or GLB meshes it names. Returns the pick, or why it can't be imported.
 */
export function sortUrdfPick(files: readonly File[]): UrdfPick | string {
  const urdfs = files.filter((f) => ['.urdf', '.xml'].includes(extension(f.name)));
  if (urdfs.length !== 1) {
    return urdfs.length ? 'Pick one URDF file at a time (with its mesh files).' : 'Pick a .urdf file (and its mesh files, if it has any).';
  }
  const urdf = urdfs[0]!;
  if (urdf.size > MAX_URDF_BYTES) return `${urdf.name} is larger than 2 MB: the editor reads URDF files up to 2 MB.`;
  const meshes = files.filter((f) => f !== urdf);
  const other = meshes.find((f) => !(MESH_EXTENSIONS as readonly string[]).includes(extension(f.name)));
  if (other) return `${other.name} isn't a mesh the import reads: STL, OBJ or GLB files only.`;
  const big = meshes.find((f) => f.size > MAX_MESH_BYTES);
  if (big) return `${big.name} is larger than 5 MB: each mesh may be up to 5 MB.`;
  if (meshes.reduce((sum, f) => sum + f.size, 0) > MAX_MESHES_BYTES) return 'The meshes are larger than 50 MB in all.';
  return { urdf, meshes };
}

/** A file's bytes as base64 text (for the JSON body of the URDF import). */
export async function base64(file: Blob): Promise<string> {
  const bytes = new Uint8Array(await file.arrayBuffer());
  let binary = '';
  for (let i = 0; i < bytes.length; i += 0x8000) binary += String.fromCharCode(...bytes.subarray(i, i + 0x8000));
  return btoa(binary);
}
