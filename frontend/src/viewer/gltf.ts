/**
 * GLB meshes for the viewer (P6-T5, ADR-0018, ROBOT_DESCRIPTION.md §3).
 *
 * A mesh shape is a binary glTF file next to the robot file, served by
 * `GET /api/robots/{name}/meshes/{path}`. glTF is **Y-up**; the robot model is
 * Z-up (ADR-0002). So every file is turned once, at load, by +90° about X
 * (glTF +Y → model +Z, glTF +Z → model −Y), and from then on it lives in the
 * shape's frame like any primitive.
 *
 * In the shape frame, a mesh is: the shape's origin, then its `scale` (per
 * axis, in the model's Z-up axes), then the Y-up turn, then the file's scene.
 *
 * Each file is fetched and parsed once (cached by URL) and every robot that
 * uses it gets a clone that shares its geometry.
 */
import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

/** glTF Y-up → model Z-up: +90° about X. */
export const YUP_TO_ZUP = new THREE.Euler(Math.PI / 2, 0, 0);

/** Fetch a file's bytes; the default asks the backend. Tests pass their own. */
export type FetchBytes = (url: string) => Promise<ArrayBuffer>;

export async function fetchBytes(url: string): Promise<ArrayBuffer> {
  const reply = await fetch(url);
  if (!reply.ok) {
    let detail = `the server answered ${reply.status}`;
    try {
      const body = (await reply.json()) as { detail?: unknown };
      if (typeof body.detail === 'string') detail = body.detail;
    } catch {
      // not JSON: keep the status
    }
    throw new Error(detail);
  }
  return reply.arrayBuffer();
}

/** Parse GLB bytes into a scene, already turned to Z-up (one wrapper group). */
export async function parseGlb(bytes: ArrayBuffer): Promise<THREE.Group> {
  const loader = new GLTFLoader();
  const gltf = await new Promise<{ scene: THREE.Group }>((resolve, reject) => {
    loader.parse(bytes, '', resolve, (err: unknown) => reject(err instanceof Error ? err : new Error(String(err))));
  });
  const turned = new THREE.Group();
  turned.name = 'glTF Y-up → Z-up';
  turned.rotation.copy(YUP_TO_ZUP);
  turned.add(gltf.scene);
  return turned;
}

/** Turn a loader error into words a user can act on. */
export function explainLoadError(err: unknown): string {
  const text = err instanceof Error ? err.message : String(err);
  if (/magic|Unexpected token|JSON|glTF|Unsupported asset|version/i.test(text)) {
    return `it isn't a valid GLB file (${text})`;
  }
  return text;
}

/** GLB scenes by URL: each file is fetched and parsed once. */
export class GltfCache {
  private readonly scenes = new Map<string, Promise<THREE.Group>>();

  constructor(private readonly fetchFile: FetchBytes = fetchBytes) {}

  /** A new copy of the file's Z-up scene (geometry and materials shared). */
  async instance(url: string): Promise<THREE.Group> {
    let scene = this.scenes.get(url);
    if (!scene) {
      scene = this.fetchFile(url).then(parseGlb);
      this.scenes.set(url, scene);
      // A failed load is tried again next time (the file may have been fixed).
      scene.catch(() => this.scenes.delete(url));
    }
    return (await scene).clone(true);
  }

  /** Forget every file (e.g. after the meshes changed on disk). */
  clear(): void {
    this.scenes.clear();
  }
}

/** The cache the viewer uses. */
export const meshCache = new GltfCache();

/** `scale` as written in the robot model: one factor or x, y, z. */
export function scaleVector(scale: number | readonly number[]): THREE.Vector3 {
  if (typeof scale === 'number') return new THREE.Vector3(scale, scale, scale);
  return new THREE.Vector3(scale[0] ?? 1, scale[1] ?? 1, scale[2] ?? 1);
}
