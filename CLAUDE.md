# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Commands

```bash
cargo test                   # Run all tests
cargo run --bin brep-viewer  # Launch interactive 3D viewer
cargo clippy                 # Lint
cargo build                  # Build library and viewer
```

## Architecture

This is a **planar B-rep (boundary representation) kernel** implemented as a single Rust crate with a library and an interactive viewer binary.

### Core architectural principle

Keep **topology**, **geometry**, **algorithms**, and **tolerance policy** in separate layers. A B-rep kernel becomes unmaintainable when these blur together.

| Layer | What it knows | What it must not know |
|-------|--------------|----------------------|
| **Topology** | Incidence: which entities exist, how they connect | Coordinates, normals, distances, EPS |
| **Geometry** | Where entities approximately are: positions, curves, surfaces | Which topology entities are "connected" |
| **Algorithms** | How to combine topology and geometry: intersection, boolean | The numeric thresholds to use |
| **Tolerance policy** | Explicit `Tolerance` struct — thresholds for algorithms | Topology or geometry internals |

### Mutation discipline

Every topology mutation goes through a named operator (`mev`, `mef`, `kev`, `kef`, `kemr`, `mekr`). Direct patching of half-edge fields is forbidden outside of `topology/operators.rs`. Operators preserve invariants; after every operator in debug builds `validate_topology()` is asserted.

### Target module layout

```
src/
  ids.rs              # Newtype ID handles — VertexId, HalfEdgeId, EdgeId, LoopId, FaceId, ShellId, SolidId
  arena.rs            # Typed Vec-backed arenas indexed by newtype IDs

  topology/
    mod.rs            # Topology struct: pure incidence, no geometry
    entities.rs       # HalfEdge, Edge, Loop, Face, Shell, Solid (IDs only, no coordinates)
    validate.rs       # validate_topology(), validate_shell_manifoldness()
    operators.rs      # Euler operators: mev, mef, kev, kef, kemr, mekr
    traversal.rs      # Iterator helpers: face_halfedges(), vertex_star(), …

  geometry/
    mod.rs
    point.rs          # Point3, Vector3 as distinct types (f64)
    curve.rs          # Curve enum + Line, Circle, Ellipse structs; EvaluateCurve trait
    surface.rs        # Surface enum + Plane, Cylinder, Cone, Sphere, Torus; EvaluateSurface trait
    store.rs          # GeometryStore: CurveId/SurfaceId arenas; attaches geometry to topology IDs

  tolerance.rs        # Tolerance struct { vertex_merge, edge_collapse, surface_distance }
  healing.rs          # heal(&mut Kernel, &Tolerance)
  validate.rs         # validate_geometry_attachment(), validate_tolerances(), validate_orientation()

  algorithms/
    extrude.rs
    split.rs
    boolean.rs

  io/
    obj.rs            # OBJ export for debug
    dot.rs            # Graphviz .dot topology dump

  mesh.rs             # DisplayMesh — fan-triangulated GPU representation
  lib.rs              # Re-exports, cuboid() / square_lamina() examples, integration tests

bin/viewer.rs         # egui + wgpu interactive viewer (ViewerApp, ViewportRenderer)
```

### Half-edge topology

`Topology` owns typed arenas indexed by newtype ID handles (`VertexId`, `HalfEdgeId`, `EdgeId`, `LoopId`, `FaceId`, `ShellId`, `SolidId`). The fundamental invariant is that every `Edge` owns exactly two `HalfEdge`s pointing in opposite directions; `twin`, `next`, and `prev` fields on `HalfEdge` form closed loops around each face.

Key hierarchy: `Shell` → `Face` → `Loop` (outer + inner holes) → `HalfEdge` → `Edge` + `Vertex`.

Topology knows nothing about geometry. Planarity, normals, distances, and EPS live in the geometry layer.

### Geometry layer

`GeometryStore` attaches geometric data to topology IDs via parallel arenas:
- `vertex_positions: Arena<VertexId, Point3>`
- `edge_curves: Arena<EdgeId, (CurveId, Interval)>`
- `face_surfaces: Arena<FaceId, SurfaceId>`
- `coedge_geom: Arena<HalfEdgeId, CoedgeGeom>` — UV parameters, p-curves

`Surface` and `Curve` are enums of named structs (`Plane`, `Cylinder`, `Line`, `Circle`, …) implementing `EvaluateSurface` / `EvaluateCurve` traits. Geometry IDs (`CurveId`, `SurfaceId`) are distinct from topology IDs.

### Validation layers

Validators are small and layered — not one mega-validator:

```text
validate_topology()            — twin/next/prev linkage, loop closure, Euler characteristic
validate_geometry_attachment() — every topology ID has geometry; no dangling references
validate_shell_manifoldness()  — each edge shared by exactly two half-edges
validate_tolerances()          — edge gaps ≤ tolerance, boundary-to-surface deviations ≤ tolerance
validate_orientation()         — consistent face normals, loop winding
```

### Tolerance policy

Tolerance is explicit, not a magic global `EPS`:

```rust
struct Tolerance {
    vertex_merge:    f64,  // max distance to merge two vertices
    edge_collapse:   f64,  // max edge length to collapse
    surface_distance: f64, // max boundary-to-surface deviation
}
```

Pass it explicitly to algorithms: `intersect_faces(a, b, &tol)`, `kernel.heal(&tol)`. Observed measurements (`edge.gap`, per-face deviation) are stored on entities and compared against the passed `Tolerance` at validation time.

### Viewer rendering

`ViewportRenderer` (in `bin/viewer.rs`) owns two wgpu pipelines (triangles for faces, line-list for edges) and an MVP uniform buffer. The WGSL shader is embedded as a string literal. egui custom paint callbacks drive the wgpu render pass each frame.

### What is intentionally missing

Boolean operations, non-planar geometry (curves and surfaces beyond planes), p-curves, NURBS, and healing are not yet implemented — the codebase is a scaffold for building these in the staged plan.

## Roadmap

See [PLAN.md](PLAN.md) for the staged plan toward a Parasolid-class geometry system. The central design principle running through all stages: **topology defines intent; geometry approximates it within tolerance.**

See [PLAN_UI.md](PLAN_UI.md) for the parallel viewer roadmap — each kernel stage has a corresponding UI section covering inspection, editing, and debug overlays.
