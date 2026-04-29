# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Commands

```bash
cargo test                   # Run all tests
cargo run --bin app          # Launch interactive 3D viewer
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

Every topology mutation goes through a named operator (`mev`, `mef`, `kev`, `kef`, `kemr`, `mekr`). Direct patching of coedge fields is forbidden outside of the `Topology` impl in `topology.rs`. Operators preserve invariants; after every operator in debug builds `validate_topology()` is asserted.

### Current module layout

```
src/
  lib.rs              # Kernel { topo: Topology, geom: GeometryStore }; module re-exports
  topology.rs         # Topology, all entity types (Vertex/Edge/Coedge/Loop/Face/Shell),
                      # ID newtypes, Euler operators (mev/mef/kev/kef/kemr/mekr)
  geometry/
    mod.rs            # Plane, Vec3 (euclid::default::Vector3D<f64>); re-exports
    shapes.rs         # cuboid() and square_lamina() constructors
    store.rs          # GeometryStore: vertex_positions/face_planes/edge_gaps as parallel Vecs
  tolerance.rs        # Tolerance { vertex_merge, edge_collapse, surface_distance }
  validate.rs         # validate_topology(), validate_geometry_attachment(), validate_kernel()
  mesh.rs             # DisplayMesh — fan-triangulated GPU representation
  bin/
    app/
      main.rs         # egui app entry point
      app.rs          # ViewerApp, ViewportRenderer
tests/
  tests.rs            # Integration tests
```

### Topology

`Topology` owns plain `Vec`s of entities indexed by newtype ID handles (`VertexId`, `CoedgeId`, `EdgeId`, `LoopId`, `FaceId`, `ShellId`). The fundamental invariant is that every `Edge` owns exactly two `Coedge`s pointing in opposite directions; `twin`, `next`, and `prev` fields on `Coedge` form closed loops around each face.

Key hierarchy: `Shell` → `Face` → `Loop` (outer + inner holes) → `Coedge` → `Edge` + `Vertex`.

The top-level entry point is `Kernel { topo: Topology, geom: GeometryStore }` defined in `src/lib.rs`. Topology knows nothing about geometry. Positions, normals, and EPS live in `GeometryStore`.

### Geometry layer

`GeometryStore` (`src/geometry/store.rs`) attaches geometric data to topology IDs via parallel `Vec`s:
- `vertex_positions: Vec<Vec3>` — one entry per vertex, indexed by `VertexId.0`
- `face_planes: Vec<Plane>` — one entry per face, indexed by `FaceId.0`
- `edge_gaps: Vec<f64>` — observed gap per edge; `0.0` = watertight

`Vec3` is `euclid::default::Vector3D<f64>`. `Plane` is a normal + offset. Curves, surfaces, and coedge geometry are not yet implemented.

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

`ViewportRenderer` (in `src/bin/app/app.rs`) owns two wgpu pipelines (triangles for faces, line-list for edges) and an MVP uniform buffer. The WGSL shader is embedded as a string literal. egui custom paint callbacks drive the wgpu render pass each frame.

### What is intentionally missing

Boolean operations, non-planar geometry (curves and surfaces beyond planes), p-curves, NURBS, and healing are not yet implemented — the codebase is a scaffold for building these in the staged plan.

## Roadmap

See [PLAN.md](PLAN.md) for the staged plan toward a Parasolid-class geometry system. The central design principle running through all stages: **topology defines intent; geometry approximates it within tolerance.**

See [PLAN_UI.md](PLAN_UI.md) for the parallel viewer roadmap — each kernel stage has a corresponding UI section covering inspection, editing, and debug overlays.
