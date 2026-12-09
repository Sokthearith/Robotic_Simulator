/**
 * Types for `occt-import-js` (OpenCascade as WebAssembly, LGPL-2.1, ADR-0032),
 * which ships none: only what `read.ts` uses.
 */
declare module 'occt-import-js' {
  export type Rgb = [number, number, number];

  export interface OcctMesh {
    name: string;
    color?: Rgb;
    brep_faces: { first: number; last: number; color: Rgb | null }[];
    attributes: { position: { array: number[] }; normal?: { array: number[] } };
    index: { array: number[] };
  }

  export interface OcctNode {
    name: string;
    meshes: number[];
    children: OcctNode[];
  }

  export interface OcctResult {
    success: boolean;
    root: OcctNode;
    meshes: OcctMesh[];
  }

  export interface OcctParams {
    linearUnit?: 'millimeter' | 'centimeter' | 'meter' | 'inch' | 'foot';
    linearDeflectionType?: 'bounding_box_ratio' | 'absolute_value';
    linearDeflection?: number;
    angularDeflection?: number;
  }

  export interface Occt {
    ReadStepFile(content: Uint8Array, params: OcctParams | null): OcctResult;
  }

  export default function occtimportjs(overrides?: { locateFile?: (path: string, prefix: string) => string }): Promise<Occt>;
}
