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

### Crate layout

| File | Role |
|------|------|
| `src/topology.rs` | Core half-edge data structures and `Solid` builder methods |
| `src/math.rs` | `Vec3` and `Plane` (normal + offset) |
| `src/validate.rs` | Topological invariant checks; returns `Vec<ValidationError>` |
| `src/mesh.rs` | `DisplayMesh` — fan-triangulated GPU representation of a `Solid` |
| `src/lib.rs` | Re-exports, `cuboid()` / `square_lamina()` examples, single integration test |
| `src/bin/viewer.rs` | egui + wgpu interactive viewer (`ViewerApp`, `ViewportRenderer`) |

### Half-edge topology

`Solid` owns seven typed `Vec`s indexed by newtype ID handles (`VertexId`, `EdgeId`, `CoedgeId`, `LoopId`, `FaceId`, `ShellId`, `SolidId`). The fundamental invariant is that every `Edge` owns exactly two `Coedge`s (half-edges) pointing in opposite directions; `twin`, `next`, and `prev` fields on `Coedge` form closed loops around each face.

Key hierarchy: `Shell` → `Face` → `Loop` (outer + inner holes) → `Coedge` → `Edge` + `Vertex`.

Each `Face` carries an explicit `Plane` (normal + offset); `validate_solid()` checks planarity, twin consistency, loop linkage, and the Euler characteristic (V − E + F = 2 per shell).

### Viewer rendering

`ViewportRenderer` (in `bin/viewer.rs`) owns two wgpu pipelines (triangles for faces, line-list for edges) and an MVP uniform buffer. The WGSL shader is embedded as a string literal. egui custom paint callbacks drive the wgpu render pass each frame.

### What is intentionally missing

Euler operators (mev, mef, kemr, kfmrh) for topological surgery, Boolean operations, and non-planar geometry are not yet implemented — the codebase is a scaffold for building these.

## Roadmap

See [PLAN.md](PLAN.md) for the staged plan toward a Parasolid-class geometry system. The central design principle running through all stages: **topology defines intent; geometry approximates it within tolerance.**

See [PLAN_UI.md](PLAN_UI.md) for the parallel viewer roadmap — each kernel stage has a corresponding UI section covering inspection, editing (primitive creation, move/rotate/scale on vertex/edge/face/solid), and debug overlays.
