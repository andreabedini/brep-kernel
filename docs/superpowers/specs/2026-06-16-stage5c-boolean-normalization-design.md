# Stage 5c — Boolean Output Normalization (Design)

Date: 2026-06-16
Status: Approved (design)

## Context

Stages 1–5 of [PLAN.md](../../../PLAN.md) are implemented. The convex boolean
(`src/algorithms/boolean.rs`) clips each body's faces against the other body's
planes (Sutherland–Hodgman) and rebuilds a fresh `Kernel` via `add_face`. All 20
tests pass.

What is missing is **Stage 5c — output normalization**. The current result has:

- **Coplanar adjacent faces** — both clipping fragments of a single original face
  and cross-body coplanar faces (A-face and B-face on the same plane).
- **Redundant vertices** — valence-2 vertices left on straight boundaries by
  clipping and by face merges.
- **Potential short edges / sliver faces** where a clip plane grazes a vertex.

This design adds a normalization pass that produces a clean, minimal model and
reports the residual tolerance distribution.

## Goal

> A normalized boolean result has no coplanar adjacent faces, no valence-2
> collinear vertices, no edges shorter than `tol.edge_collapse`, and passes
> `validate_kernel`.

## API surface

A method on `Kernel`, auto-run by `boolean()`:

```rust
impl Kernel {
    /// Merge coplanar adjacent faces, dissolve collinear vertices, collapse
    /// short edges. Runs to a fixpoint. Re-validates in debug builds.
    pub fn normalize(&mut self, tol: &Tolerance) -> NormalizationReport;
}
```

`boolean()` calls `normalize` after `apply_boolean_plan` and folds the report
into `BooleanResult`. `normalize` is general-purpose (usable outside booleans).

```rust
pub struct NormalizationReport {
    pub faces_merged: usize,
    pub vertices_dissolved: usize,
    pub edges_collapsed: usize,
    pub max_gap: f64,            // residual tolerance distribution
    pub max_face_deviation: f64,
}
```

`BooleanResult` gains a `normalization: NormalizationReport` field. Its existing
`max_gap` / `max_face_deviation` fields are kept but populated from the report
(computed by `normalize`, not separately in `apply_boolean_plan`).

## Tolerance policy change

Coplanarity is an **angular** test, and `Tolerance` currently has no angular
field. Add:

```rust
pub struct Tolerance {
    pub vertex_merge: f64,
    pub edge_collapse: f64,
    pub surface_distance: f64,
    pub coplanar_normal: f64,   // NEW: max (1 - n1·n2) for two faces to be coplanar
}
```

Two adjacent faces are coplanar when `1 - n1·n2 <= coplanar_normal` AND their
plane offsets agree within `surface_distance`. `Tolerance::default()` gains a
sensible default (e.g. `1e-9`).

## Component 1 — Coplanar face merge

1. Iterate live edges. For each, read the stored planes of the two adjacent
   faces.
2. If coplanar (test above), the edge is removable → `kef(edge)`. The surviving
   face keeps `face0`'s plane.
3. Repeat to a fixpoint: one merge can make a previously non-shared coplanar pair
   adjacent. Bound the loop by "no merges in a full pass."

`kef` requires the two halfedges to be on different faces (already enforced). A
self-edge (both halfedges on one face) is skipped.

## Component 2 — Collinear-vertex cleanup

After merges, redundant vertices appear in two forms:

- **Spike** (from multi-shared-edge merges): leftover edge satisfies
  `he.next == he.twin`. Handled by the **existing `kev`**.
- **Through-vertex**: a valence-2 vertex where two collinear edges meet on a real
  boundary. `kev` cannot handle this (its precondition is a spike). Requires a
  **new named operator**.

### New operator: `dissolve_vertex`

```rust
impl Topology {
    /// Merge the two edges meeting at a valence-2 vertex into a single edge,
    /// deleting the vertex. Errors if the vertex is not valence-2.
    pub fn dissolve_vertex(&mut self, v: VertexId) -> Result<EdgeId, KernelError>;
}
```

- Precondition: `v` has exactly two incident edges (four halfedges:
  `a_in, a_out` on one face, `b_in, b_out` on the twin face).
- Re-link `next`/`prev` so the surviving edge spans the two outer neighbors;
  retire the second edge and `v`; update `edge_lookup`.
- Debug-asserts `validate_topology()` after mutation (mutation-through-operators
  discipline — no raw field patching outside this method).

A vertex is dissolved only when its two edges are **collinear** within
`coplanar_normal` (direction agreement); the geometric test lives in
`normalize`, not in the operator (operators know no tolerance).

After `dissolve_vertex`, the surviving edge's `Curve::Line`, `Interval`, and
`edge_gap` are recomputed in the geometry layer for the new endpoints.

## Component 3 — Short-edge collapse

Edges with length `< tol.edge_collapse` are collapsed. Depending on the local
configuration this is a `kev` (spike) or a `dissolve_vertex` (through-vertex);
when neither precondition holds the edge is left in place and noted (it will be
counted only when actually collapsed). Each collapse increments
`edges_collapsed`.

## Component 4 — Report + revalidate

After all passes, recompute `max_gap` (max `edge_gap` over live edges) and
`max_face_deviation` (max `|signed_distance(vertex, face_plane)|` over live face
loops), populate `NormalizationReport`, and in debug builds assert
`validate_kernel`.

## Geometry-store consistency

`normalize` mutates topology in place. `GeometryStore` uses parallel `Vec`s with
dead-entry sets; killed vertices/edges/faces leave stale-but-unreferenced
entries, which `validate_geometry_attachment` ignores (it only checks live IDs).
The one active geometry update is recomputing the surviving edge's curve/gap
after `dissolve_vertex`.

## Testing (TDD)

Write tests first, in this order:

1. **Unit — `dissolve_vertex`:** hand-build a square whose right edge has a
   midpoint vertex (5 vertices, valence-2 midpoint). `dissolve_vertex(mid)` →
   4-gon, `validate_topology` passes, `edge_lookup` consistent.
2. **Unit — non-valence-2 rejection:** `dissolve_vertex` on a cube corner
   (valence 3) returns `KernelError`.
3. **Unit — coplanar merge fixpoint:** two adjacent coplanar quads sharing one
   edge → single quad after `normalize`.
4. **Integration — union of two offset cubes:** after `normalize`, no coplanar
   adjacent faces remain, no valence-2 collinear vertices remain, Euler
   characteristic correct, `validate_kernel` passes, report counts > 0.
5. **Property — idempotence:** `normalize` then `normalize` again → second pass
   reports zero merges/dissolves/collapses.
6. **Regression:** existing 4 boolean integration tests still pass with
   normalized output (update expected V/E/F counts).

## Out of scope

- Non-convex booleans (Stage 6).
- Gap-based degeneracy marking (gaps are structurally 0 for these convex,
  Line-edge cases; deferred to Stage 6 where marching residuals are non-zero).
- Sliver-face deletion beyond what short-edge collapse removes.
