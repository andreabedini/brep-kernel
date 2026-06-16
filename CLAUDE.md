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

Every topology mutation goes through a named operator (`mev`, `mef`, `kev`, `kef`, `kemr`, `mekr`, `dissolve_vertex`). Direct patching of halfedge fields is forbidden outside of the `Topology` impl in `topology.rs`. Operators preserve invariants; after every operator in debug builds `validate_topology()` is asserted.

### Current module layout

```
src/
  lib.rs              # Kernel { topo: Topology, geom: GeometryStore }; module re-exports
  topology.rs         # Topology, all entity types (Vertex/Edge/HalfEdge/Loop/Face/Shell),
                      # ID newtypes, Euler operators (mev/mef/kev/kef/kemr/mekr/dissolve_vertex)
  normalize.rs        # Kernel::normalize + NormalizationReport: merge coplanar faces,
                      # collapse short edges, dissolve collinear vertices
  algorithms/
    boolean.rs        # convex boolean (union/intersection/subtract) + BooleanResult
  geometry/
    mod.rs            # Plane, Vec3 (glam::DVec3); re-exports
    shapes.rs         # cuboid() and square_lamina() constructors
    store.rs          # GeometryStore: vertex_positions/face_planes/edge_gaps as parallel Vecs
  tolerance.rs        # Tolerance { vertex_merge, edge_collapse, surface_distance, coplanar_normal }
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

`Topology` owns plain `Vec`s of entities indexed by newtype ID handles (`VertexId`, `HalfEdgeId`, `EdgeId`, `LoopId`, `FaceId`, `ShellId`). The fundamental invariant is that every `Edge` owns exactly two `HalfEdge`s pointing in opposite directions; `twin`, `next`, and `prev` fields on `HalfEdge` form closed loops around each face.

Key hierarchy: `Shell` → `Face` → `Loop` (outer + inner holes) → `HalfEdge` → `Edge` + `Vertex`.

The top-level entry point is `Kernel { topo: Topology, geom: GeometryStore }` defined in `src/lib.rs`. Topology knows nothing about geometry. Positions, normals, and EPS live in `GeometryStore`.

### Geometry layer

`GeometryStore` (`src/geometry/store.rs`) attaches geometric data to topology IDs via parallel `Vec`s:
- `vertex_positions: Vec<Vec3>` — one entry per vertex, indexed by `VertexId.0`
- `face_planes: Vec<Plane>` — one entry per face, indexed by `FaceId.0`
- `edge_gaps: Vec<f64>` — observed gap per edge; `0.0` = watertight

`Vec3` is `euclid::default::Vector3D<f64>`. `Plane` is a normal + offset. Curves, surfaces, and halfedge geometry are not yet implemented.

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
    coplanar_normal: f64,  // max (1 - n1·n2) for two faces to count as coplanar
}
```

Pass it explicitly to algorithms: `intersect_faces(a, b, &tol)`, `kernel.heal(&tol)`. Observed measurements (`edge.gap`, per-face deviation) are stored on entities and compared against the passed `Tolerance` at validation time.

### Viewer rendering

`ViewportRenderer` (in `src/bin/app/app.rs`) owns two wgpu pipelines (triangles for faces, line-list for edges) and an MVP uniform buffer. The WGSL shader is embedded as a string literal. egui custom paint callbacks drive the wgpu render pass each frame.

### What is intentionally missing

Convex boolean operations (union/intersection/subtract) and output normalization (`Kernel::normalize`) are implemented (Stage 5). Still missing: a watertight `union` (the convex union is not yet stitched at the seam — see PLAN.md §5c), general non-convex booleans, non-planar geometry beyond planes (curves/surfaces are scaffolded but algorithms assume planes), p-curves, NURBS, and general healing — the codebase grows these through the staged plan.

## Roadmap

See [PLAN.md](PLAN.md) for the staged plan toward a Parasolid-class geometry system. The central design principle running through all stages: **topology defines intent; geometry approximates it within tolerance.**

See [PLAN_UI.md](PLAN_UI.md) for the parallel viewer roadmap — each kernel stage has a corresponding UI section covering inspection, editing, and debug overlays.

## Rust design patterns

Use the type system to encode: **IDs not pointers · builders may be invalid · kernels are valid · tolerance is explicit · topology mutates only through operators · geometry and topology are separate.**

### Newtype IDs

Never pass raw `usize`. The existing `VertexId`, `HalfEdgeId`, etc. follow this. Consider `slotmap`, `generational-arena`, or `thunderdome` for generational IDs later.

### Private fields + smart mutation methods

Do not expose raw mutable topology. All mutations go through named operators. This is already enforced — keep it.

### Typestate for construction

Builders may be temporarily invalid; completed kernels must be valid:

```rust
pub struct KernelBuilder { topo: Topology }
pub struct Kernel { topo: Topology }

impl KernelBuilder {
    pub fn build(self) -> Result<Kernel, KernelError> {
        self.topo.validate()?;
        Ok(Kernel { topo: self.topo })
    }
}
```

### Transactions for complex operations

Modeling operations (booleans, fillets) need temporarily invalid states:

```rust
let mut edit = kernel.begin_edit();
edit.split_face(face, a, b)?;
edit.attach_surface(new_face, surface)?;
let kernel = edit.commit()?;  // validate here
```

This prevents half-applied operations from leaking.

### Layered error types

Use `thiserror`. Avoid panics except for genuine internal bugs:

```rust
#[derive(thiserror::Error, Debug)]
pub enum KernelError {
    #[error("invalid topology: {0}")]
    Topology(#[from] TopologyError),
    #[error("degenerate geometry: {0}")]
    DegenerateGeometry(String),
    #[error("operation unsupported: {0}")]
    Unsupported(String),
}
```

### Iterator-based traversal

Do not return `Vec` everywhere. Make topology traversal lazy:

```rust
pub struct LoopHalfEdges<'a> {
    topo: &'a Topology,
    start: HalfEdgeId,
    current: Option<HalfEdgeId>,
}

impl<'a> Iterator for LoopHalfEdges<'a> {
    type Item = HalfEdgeId;
    fn next(&mut self) -> Option<Self::Item> {
        let id = self.current?;
        let next = self.topo[id].next;
        self.current = if next == self.start { None } else { Some(next) };
        Some(id)
    }
}
```

### Index traits for ergonomics

```rust
impl std::ops::Index<HalfEdgeId> for Topology {
    type Output = HalfEdge;
    fn index(&self, id: HalfEdgeId) -> &Self::Output { &self.halfedges[id.0] }
}
```

Then: `let twin = topo[he].twin;`

### Debug assertions after mutations

Already in use — keep this pattern for every operator:

```rust
#[cfg(debug_assertions)]
self.validate().expect("operator broke topology");
```

### Property-based tests

Use `proptest` for operation sequences — invariant tests are more valuable than example tests:

```rust
proptest! {
    #[test]
    fn operations_preserve_validity(ops in arb_ops()) {
        let mut k = cuboid(...);
        for op in ops { let _ = k.try_apply(op); }
        prop_assert!(k.validate().is_ok());
    }
}
```

### Operation plans before mutation

For hard operations, compute a plan first, then apply:

```rust
pub fn plan_extrude(kernel: &Kernel, face: FaceId, dist: f64) -> Result<ExtrudePlan, Error>;
pub fn apply_plan(kernel: &mut Kernel, plan: ExtrudePlan) -> Result<(), Error>;
```

This is essential for booleans and fillets.

### Surface geometry as enums (for now)

Prefer enums over trait objects early on — easier to pattern-match and serialize:

```rust
pub enum Surface { Plane(Plane), Cylinder(Cylinder), Sphere(Sphere) }
```

Use traits for behavior (`SurfaceEval`), enums for dispatch.

### Phantom types for coordinate spaces

Once UV curves and 3D curves exist, distinguish spaces at the type level:

```rust
pub struct Point<S> { coords: [f64; 3], _space: PhantomData<S> }
pub struct Space3; pub struct UvSpace;
```

At minimum: never mix `Point2` UV and `Point3` world coordinates.

### Structured logging

Use `tracing`, not `println!`:

```rust
tracing::debug!(?face, ?edge, "splitting face");
tracing::warn!(?edge, length, "collapsing short edge");
```

### Avoid clever borrow gymnastics

When you need two mutable arena entries, use `split_at_mut` or `get_many_mut`:

```rust
fn two_halfedges_mut(&mut self, a: HalfEdgeId, b: HalfEdgeId) -> (&mut HalfEdge, &mut HalfEdge) {
    assert_ne!(a, b);
    let (lo, hi, flip) = if a.0 < b.0 { (a.0, b.0, false) } else { (b.0, a.0, true) };
    let (left, right) = self.halfedges.split_at_mut(hi);
    if flip { (&mut right[0], &mut left[lo]) } else { (&mut left[lo], &mut right[0]) }
}
```

### No `unsafe`

A B-rep kernel does not need `unsafe`. If you think you do, the data structure is too reference-heavy — switch to ID-based indirection.
