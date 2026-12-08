# ADR-0021: Mesh formats: GLB stays native, STL and OBJ converted on import; collision from capsules

- **Status:** Accepted by delegation (coordinator, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** coordinator, by the owner's delegation for Phase 7
- **Amends:** [ADR-0018](0018-glb-meshes-and-urdf.md) (mesh formats, collision)

## Context
ADR-0018 accepted GLB only and kept meshes visual only, with collision from
the robot file's primitives. Its revisit trigger is "users bring many
STL/DAE robots". The owner's v7.4 prototype loads STL, OBJ, DAE and glTF in
the browser and fits collision capsules to the drawn CAD parts and meshes.
Phase 7 brings v7.4 parity ([PLAN-phase-7.md](../PLAN-phase-7.md)), including
robots made in the builder, which today have **no** collision geometry
(their auto shapes are `collide: false`).

## Options considered
1. **Load every format in the browser** (three's `STLLoader`, `OBJLoader`,
   `ColladaLoader`).
   - Pro: no conversion step. Con: four loaders and their unit and up-axis
     quirks in the viewer; the backend never sees the geometry, so it can't
     fit collision shapes or check sizes.
2. **GLB stays the one format the viewer loads; the backend converts STL
   and OBJ to GLB when a URDF (or a package folder) is imported.** DAE is
   not supported: the import warns and names each DAE file. Meshes stay
   visual only. Collision uses primitives plus a new `capsule` shape:
   the builder emits capsules fitted to its procedural parts, and the URDF
   import writes a bounding capsule (from the mesh's vertices, once, at
   import) for a mesh link that has no `<collision>`, with a warning.
   - Pro: one loader; the conversion is pure Python (STL binary/ASCII and
     OBJ are simple formats; the GLB writer already exists in
     `tools/make_glb.py`), no new dependency; the collision check stays
     analytic and fast.
   - Con: DAE robots still need Blender first; a fitted capsule is coarse.
3. **Mesh collision** (triangle or convex-hull tests).
   - Pro: exact. Con: slow in the 60 Hz check and the path check; a big change to `collision/`.

## Decision
Option 2. GLB is the native format. STL and OBJ are accepted on URDF
import only and converted to GLB by the backend (`model/mesh_convert.py`);
the converted files are written next to the imported robot file under
`meshes/`. DAE (and any other format) gets a placeholder and a warning
naming the file. Meshes are never collision geometry. The robot file gains
a `capsule` shape (`radius`, `length`, axis along local Z, like
`cylinder`), usable as a visual and a collision.

## Consequences
- Editor-made robots get self-collision and floor checks (builder parts
  come with capsules).
- The collision module learns one new analytic shape; the v4 golden
  contacts don't change (no v4 robot uses it).
- A size cap on imported meshes (5 MB per file, 50 MB per import), and the
  converter never reads outside the uploaded files.
- Follow-up: P7-T6 (converter, import), P7-T7 (capsules in `collision/`),
  P7-T12 (builder capsules).

## Revisit if
Users bring many DAE robots, or capsules prove too coarse for real cells.
