# Plan: Grow B-rep Kernel toward Parasolid-class Geometry System

See also [PLAN_UI.md](PLAN_UI.md) — the parallel viewer roadmap that tracks how each stage is exposed and made interactively editable.

## Context

The current kernel is a correct, minimal planar B-rep scaffold: half-edge topology, closed-manifold validation, fan-triangulation for display, and six Euler operators. To grow it toward an industrial geometry kernel we need to work through well-defined stages, each a prerequisite for the next.

The foundational architectural principle that must be established before any other expansion:

> **Topology defines intent; geometry approximates it within tolerance.**

Topology says which vertices are connected, which faces share an edge, which shells form a body. Geometry says *where* those entities approximately are. The gap between topological intent and geometric reality is a first-class value, not a bug to be suppressed. Every stage in this plan carries that uncertainty forward and resolves it consistently — there is no "tolerant modelling phase" added later; it is baked in from day one.

---

## What exists today (baseline)

| Component | File | Notes |
|-----------|------|-------|
| `Vec3`, `Plane` | `src/math.rs` | f32, no parametric curves |
| `Solid` half-edge topology | `src/topology.rs` | planar faces only, sequential IDs |
| Euler operators | `src/topology.rs` | mev, mef, kev, kef, kemr, mekr |
| `validate_solid` | `src/validate.rs` | 11 checks, Euler characteristic |
| `DisplayMesh` | `src/mesh.rs` | fan triangulation, segments |
| egui + wgpu viewer | `src/bin/viewer.rs` | pick by vertex/edge/face, MVP camera |

---

## Foundational — four-layer separation

Establish this structure before adding any new geometry. It is not a refactor to do "later"; it is the load-bearing frame everything else hangs from.

### Layer 1 — Topology (pure incidence)

Topology knows only which entities exist and how they connect. No coordinates. No normals. No EPS.

```rust
struct HalfEdge {
    twin: HalfEdgeId,
    next: HalfEdgeId,
    prev: HalfEdgeId,
    edge: EdgeId,
    vertex: VertexId,  // origin vertex
    loop_: LoopId,
}

struct Edge {
    halfedges: [HalfEdgeId; 2],
    // NO curve, NO gap here — those are geometry
}

struct Face {
    outer: LoopId,
    holes: Vec<LoopId>,
    // NO surface, NO normal here — those are geometry
}
```

Topology invariants are purely structural:
```text
he.next.prev == he
he.prev.next == he
he.twin.twin == he
loop closes (following next returns to start)
face owns loops; shell owns faces
```

### Layer 2 — Geometry (attached separately)

`GeometryStore` holds parallel arenas keyed by topology IDs:

```rust
struct GeometryStore {
    vertex_positions: Arena<VertexId, Point3>,
    edge_curves:      Arena<EdgeId, (CurveId, Interval)>,
    edge_gaps:        Arena<EdgeId, f64>,          // observed gap measurement
    face_surfaces:    Arena<FaceId, SurfaceId>,
    halfedge_geom:      Arena<HalfEdgeId, HalfEdgeGeom>, // UV params, optional p-curve
    curves:           Arena<CurveId, Curve>,
    surfaces:         Arena<SurfaceId, Surface>,
}
```

A topological `Edge` is not the same thing as a geometric `Curve`. A topological `Face` is not the same thing as a geometric `Surface`. That distinction prevents a class of conceptual bugs.

The top-level `Kernel` struct wraps both:
```rust
struct Kernel {
    topo: Topology,
    geom: GeometryStore,
}
```

### Layer 3 — Algorithms

Algorithms are free functions (or `impl Kernel` methods) that read topology and geometry and produce new topology and geometry. They do not embed tolerance thresholds — those come from the caller.

Staged algorithm pattern for complex operations:
1. Compute candidate intersections or splits (read-only)
2. Classify
3. Build an operation plan (data structure, inspectable)
4. Validate the plan
5. Apply topology mutation (operators only)
6. Attach geometry to new entities
7. Heal
8. Validate result

Represent plans explicitly so bugs are inspectable:
```rust
struct SplitPlan { split_edges: Vec<...>, new_vertices: Vec<...> }
struct BooleanPlan { split_edges: Vec<...>, delete_faces: Vec<FaceId>, create_faces: Vec<...> }
```

### Layer 4 — Tolerance policy

Tolerance is explicit, never a magic global `EPS`:

```rust
struct Tolerance {
    vertex_merge:     f64,
    edge_collapse:    f64,
    surface_distance: f64,
}
```

Pass it explicitly to algorithms:

```rust
intersect_faces(a, b, &tol)?;
kernel.heal(&tol)?;
```

`edge_gaps` and face deviation fields are *observed measurements* stored in geometry. Validation compares those measurements against a `Tolerance` supplied by the caller.

---

## Foundational — structural prerequisites

These cross-cutting concerns should be in place before Stage 2.

### Arena + typed IDs

All entity collections are typed arenas (`Vec<T>`) indexed by newtype handles:

```rust
#[derive(Copy, Clone, Eq, PartialEq, Hash, Debug)]
struct HalfEdgeId(usize);
```

Later: add a generation field to catch stale handles (`HalfEdgeId(index, gen)`).

### Mutation through operators only

All topology mutations go through named operators. Raw field writes are forbidden outside `topology/operators.rs`. Euler operators call `validate_topology()` in debug builds after every mutation.

Operators return typed result tokens where useful:

```rust
fn mev(topo: &mut Topology, face: FaceId, v1: VertexId) -> Result<(VertexId, EdgeId), KernelError>
fn mef(topo: &mut Topology, he1: HalfEdgeId, he2: HalfEdgeId) -> Result<(EdgeId, FaceId), KernelError>
```

### Transaction / builder for intermediate states

Some operations temporarily break invariants. Isolate that in a builder:

```rust
let mut txn = kernel.edit();
txn.split_face(...)?;
txn.commit()?;  // validates here; rolls back on failure
```

The public `Kernel` should be valid except during an open transaction.

### Layered validation

Small, composable validators — not one mega-function:

```rust
validate_topology(&topo) -> Vec<TopoError>
validate_geometry_attachment(&topo, &geom) -> Vec<GeomError>
validate_shell_manifoldness(&topo) -> Vec<ManifoldError>
validate_tolerances(&geom, &tol) -> Vec<TolError>
validate_orientation(&topo, &geom) -> Vec<OrientationError>
```

Run the cheap ones first; short-circuit on hard failures.

### Error model

Every geometric operation may fail. Panic only for internal invariant violations:

```rust
enum KernelError {
    InvalidTopology(String),
    DegenerateGeometry(String),
    ToleranceExceeded { observed: f64, limit: f64 },
    NonManifoldResult,
    UnsupportedCase,
}
```

### Property testing

Use `proptest` for topology invariants:

```text
make_cuboid()          → validate_topology() passes
split_edge()           → validate_topology() passes
split_face()           → validate_topology() passes
extrude_face()         → validate_topology() passes
collapse_short_edge()  → passes or returns KernelError cleanly
```

Also test bad inputs: duplicate vertices, zero-area faces, non-planar loops, unpaired half-edges, reversed twins. Tests should assert invariants, not exact entity layouts.

### Debug dump infrastructure

```rust
impl Kernel {
    fn dump_dot_topology(&self) -> String  // Graphviz: HE→next, HE→twin, HE→face
    fn export_obj_debug(&self) -> String   // Wavefront OBJ for quick mesh inspection
    fn export_json_debug(&self) -> String  // Full state for post-mortem analysis
}
```

A `.dot` graph of half-edges is the single most useful debugging tool for a B-rep kernel.

---

## Stage 2 — Analytic geometry & parametric curves

**Goal:** Faces are no longer restricted to planes. Edges carry a curve type. The topology is unchanged; only the geometry layer grows.

### 2a. Upgrade math module

- Promote all geometry to `f64` (do this now; boolean operations on f32 lose precision catastrophically).
- Add `Point3`, `Vector3` as distinct types (position vs direction semantics matter).
- Add `Transform` (4×4 homogeneous matrix, f64) with compose, invert, apply-to-point/vector.
- Add `Interval` — a closed `[t_min, t_max]` on a parameter line.

### 2b. Analytic surface types

Each surface variant is a named struct; `Surface` enum wraps them:

```rust
pub struct Plane    { pub normal: Vector3, pub offset: f64 }
pub struct Cylinder { pub axis: Ray3, pub radius: f64 }
pub struct Cone     { pub apex: Point3, pub axis: Vector3, pub half_angle: f64 }
pub struct Sphere   { pub centre: Point3, pub radius: f64 }
pub struct Torus    { pub centre: Point3, pub axis: Vector3, pub major_r: f64, pub minor_r: f64 }

pub enum Surface {
    Plane(Plane),
    Cylinder(Cylinder),
    Cone(Cone),
    Sphere(Sphere),
    Torus(Torus),
    // Nurbs(NurbsSurface) added in Stage 9
}
```

Each struct implements `EvaluateSurface`:
- `point_at(u, v) -> Point3`
- `normal_at(u, v) -> Vector3`
- `closest_point(p: Point3) -> (u, v, f64)` — parameters + signed distance
- `bounds() -> Option<UVBox>`

`Surface` delegates via `match`; exhaustive matching is the compiler's static check.

**Geometry attachment:** When constructing a face, compute `max |closest_point(v).distance|` over all boundary vertices and store it in `edge_gaps` / a face deviation store — representing how well the boundary geometry lies on the surface.

### 2c. Analytic curve types

```rust
pub struct Line    { pub origin: Point3, pub direction: Vector3 }
pub struct Circle  { pub centre: Point3, pub normal: Vector3, pub radius: f64 }
pub struct Ellipse { pub centre: Point3, pub normal: Vector3, pub major: Vector3, pub minor_r: f64 }

pub enum Curve {
    Line(Line),
    Circle(Circle),
    Ellipse(Ellipse),
    // Nurbs(NurbsCurve) added in Stage 9
}
```

Each struct implements `EvaluateCurve`:
- `point_at(t) -> Point3`
- `tangent_at(t) -> Vector3`
- `closest_point(p: Point3) -> (t, f64)`

`Curve2d` (for trim curves in UV space) mirrors the same struct-per-variant pattern in 2D.

### 2d. Populate the geometry store

- Register surfaces in `GeometryStore::surfaces` for each face.
- Register curves in `GeometryStore::curves` for each edge; store `(CurveId, Interval)` in `edge_curves`.
- Compute `edge_gaps`: for each edge, measure `|curve.point_at(interval.start) - vertex_positions[v0]|`.
- Existing planar faces → `Surface::Plane(...)`, straight edges → `Curve::Line { ... }`.

### 2e. Update DisplayMesh

Replace fan triangulation with UV-grid sampling for curved surfaces. Fixed resolution initially; curvature-adaptive in Stage 8.

---

## Stage 3 — Edge parameterisation & trimmed surfaces

**Goal:** Edges carry their own parameter intervals; half-edges know their UV parameters on adjacent faces. Required for face splitting.

### 3a. HalfEdgeGeom

```rust
struct HalfEdgeGeom {
    t_start: f64,
    t_end: f64,
    uv_start: (f64, f64),
    uv_end:   (f64, f64),
    endpoint_residual: f64,  // |curve.point_at(t_start) - vertex_position|
    pcurve: Option<Curve2dId>,
}
```

Stored in `GeometryStore::halfedge_geom`. Topology traversal never needs to touch this.

### 3b. Trimming infrastructure

```rust
struct TrimCurve {
    curve_2d:  Curve2d,
    curve_3d:  Curve,
    interval:  Interval,
    tolerance: f64,  // max |curve_3d.point_at(t) - surface.point_at(curve_2d.point_at(t))|
}
```

Each `Loop` gains a `Vec<TrimCurve>` one-to-one with its half-edges. `TrimCurve::tolerance` records how well the 2D and 3D representations agree — uncertainty inherited from the intersection operation.

### 3c. Explicit orientation functions

Orientation bugs are invisible until everything explodes. Provide:

```rust
fn face_normal(kernel: &Kernel, face: FaceId) -> Vector3
fn loop_winding(kernel: &Kernel, loop_: LoopId) -> Orientation
fn halfedge_direction(kernel: &Kernel, he: HalfEdgeId) -> Vector3
```

These are the canonical sources of orientation truth — not ad-hoc `cross(a, b)` calls scattered through algorithms.

---

## Stage 4 — Euler operators (complete & tested)

The six Euler operators are implemented. This stage focuses on completeness and correctness:

| Operator | Effect | ΔV | ΔE | ΔF |
|----------|--------|----|----|----|
| `mev` | add vertex + edge on a face | +1 | +1 | 0 |
| `mef` | split a face with a new edge | 0 | +1 | +1 |
| `kev` | inverse of mev | −1 | −1 | 0 |
| `kef` | merge two faces | 0 | −1 | −1 |
| `kemr` | remove edge, create inner loop | 0 | −1 | 0 |
| `mekr` | inverse of kemr | 0 | +1 | 0 |

Each operator must:
- Accept and return typed IDs (no raw indices)
- Return `Result<_, KernelError>` on invalid input
- Re-link `next`/`prev`/`twin` and update any edge lookup
- Assert `validate_topology()` in debug builds after execution
- Propagate geometry: new edges/vertices inherit geometry from context or are left unattached (caller must populate `GeometryStore`)

Re-express `cuboid()` / `square_lamina()` as sequences of Euler operators — these serve as integration tests.

Add property tests: `split_edge → valid`, `split_face → valid`, `kef(mef(x)) == x`.

---

## Stage 5 — Simple Boolean (convex bodies)

**Goal:** Union/subtract/intersect for two convex polyhedra, establishing the B-rep combination pipeline and its tolerance propagation rules.

### 5a. Intersection machinery (convex case)

1. Classify all vertices of A w.r.t. B (inside/outside/on-face). Classification is tolerance-aware: a vertex within `tol.vertex_merge` of a face boundary is "on-face".
2. Classify vertices of B w.r.t. A.
3. Compute face-face intersection segments (plane/plane → line, clipped to both face boundaries).
4. Chain segments into closed intersection curves.

Implement as pure functions in `algorithms/boolean.rs`. They take `(&Kernel, &Kernel, &Tolerance)` — they do not mutate.

**Uncertainty output:** Each computed intersection point carries a position uncertainty derived from the conditioning of the intersection — ill-conditioned (nearly-parallel planes) produces high-uncertainty vertices; well-conditioned produces tight ones. Record this as the `edge_gap` of the new edges.

### 5b. BooleanPlan + apply

Represent the mutation as an inspectable plan:

```rust
struct BooleanPlan {
    split_edges: Vec<(EdgeId, Point3)>,
    split_faces: Vec<(FaceId, HalfEdgeId, HalfEdgeId)>,
    delete_faces: Vec<FaceId>,
    create_faces: Vec<NewFaceSpec>,
}
```

Apply the plan using Euler operators only. No direct field writes.

### 5c. Output normalization — **implemented**

Implemented as `Kernel::normalize(&mut self, &Tolerance) -> NormalizationReport`
(`src/normalize.rs`), run automatically by `boolean()` after `apply_boolean_plan`.
Three passes, each to a fixpoint:

- **Merge coplanar faces** — adjacent faces whose normals agree within
  `tol.coplanar_normal` and offsets within `tol.surface_distance` are merged with
  `kef`.
- **Collapse short edges** — edges shorter than `tol.edge_collapse` are removed by
  dissolving a valence-2 endpoint.
- **Dissolve collinear vertices** — valence-2 through-vertices on straight
  boundaries are removed with the `dissolve_vertex` operator (the inverse of an
  edge split), which merges the two collinear edges into one.

The result's residual tolerance distribution (`max_gap`, `max_face_deviation`) is
recomputed and returned in the report, embedded in `BooleanResult.normalization`.

```rust
struct BooleanResult {
    kernel:             Kernel,
    face_origins:       HashMap<FaceId, FaceOrigin>,
    max_gap:            f64,
    max_face_deviation: f64,
    normalization:      NormalizationReport,
}
```

**Notes / known limitations:**
- A latent bug in `Plane::new` was fixed in passing: `offset` was derived from the
  un-normalized input normal while `signed_distance` uses the normalized normal,
  so face-deviation measurements were wrong for any non-unit-magnitude normal
  (e.g. a cross product of non-unit-length edges).
- For the current *convex* booleans, `intersect`/`subtract` already produce
  minimal closed solids, so `normalize` typically has nothing to merge there; its
  merge/dissolve passes are exercised by unit tests and will matter once the union
  path (below) and general (Stage 6) booleans emit coplanar fragments.
- **The convex `union` path is not yet watertight**: it does not stitch/dedup the
  A and B fragments at the overlap seam, so the union result is non-manifold
  (`OpenEdge`) and `normalize` cannot repair it (the fragments share no
  topological edges). This is a pre-existing Stage 5 boolean limitation, tracked by
  the `union_is_not_yet_watertight` characterization test, and is the next thing to
  fix before relying on union output.
- Gap-based degeneracy marking is deferred to Stage 6 (gaps are structurally 0 for
  these convex, straight-edge cases).

---

## Stage 6 — General Boolean

This is the hard stage. General (non-convex) booleans require:

### 6a. Surface-surface intersection

For each face-pair (A×B) with overlapping bounding boxes:
- Plane/plane: exact line → zero uncertainty contribution
- Plane/cylinder: analytic conic → small uncertainty
- Cylinder/cylinder: numerical marching → uncertainty = step-size residual

Return `Vec<IntersectionCurve>` where each carries an uncertainty value that becomes the `edge_gap` of the resulting edges.

### 6b. Arrangement on faces (UV-space)

For each face F, project intersection curves to UV space. Build a planar arrangement (DCEL on F's UV domain). Classify each region.

When two intersection curve endpoints are within `tol.vertex_merge` of each other in 3D, they are topologically the same vertex — create one vertex and record the gap explicitly.

### 6c. Degeneracy handling

- **Coincident faces:** both surfaces within mutual `surface_distance` tolerance → resolve by operation semantics.
- **Tangential intersections:** curve degenerates to a point when curvatures agree within tolerance.
- **Sliver fragments:** face fragments whose area is within tolerance of zero → record, do not silently delete.

---

## Stage 7 — Assemblies & transforms

```rust
struct Assembly {
    solids:          Vec<(Kernel, Transform)>,
    model_tolerance: Tolerance,
}
```

- `Assembly::boolean(a, b, op, &tol)` — evaluates A and B in world space, runs boolean, inherits worst-case uncertainties.
- Generation-stamped IDs so consumers can track topology through operations.

---

## Stage 8 — Adaptive tessellation

Replace the fixed UV-grid in `DisplayMesh` with curvature-adaptive sampling:
- Compute principal curvature radii from surface second derivatives.
- Target chord-height deviation `δ = max_edge_length² / (8R)`.
- Recursive subdivision per face patch.
- Never subdivide finer than the surface's own uncertainty — no point tessellating below what the geometry is known to.

---

## Stage 9 — NURBS (freeform geometry)

Add `Surface::Nurbs(NurbsSurface)` and `Curve::Nurbs(NurbsCurve)` to the enums from Stage 2.
- De Boor evaluation.
- Knot insertion / degree elevation.
- Surface-surface intersection via subdivision; each step tightens the uncertainty bound on the intersection curve.

Implement as a stand-alone `nurbs` module; test in isolation; plug into the enums.

---

## Stage 10 — Fillets and blends (long-term)

Offset F1 and F2 by radius r → rolling-ball spine → blend surface → trim and fill. Corner patching at multi-edge junctions.

Offset surfaces accumulate uncertainty from base surfaces; fillet uncertainties are bounded by input face deviations. Requires Stage 6 to be solid.

---

## Target crate structure

```
brep-kernel/
  src/
    ids.rs
    arena.rs

    topology/
      mod.rs
      entities.rs
      validate.rs
      operators.rs
      traversal.rs

    geometry/
      mod.rs
      point.rs
      curve.rs
      surface.rs
      store.rs
      intersect.rs

    tolerance.rs
    healing.rs
    validate.rs      # geometry + orientation validators

    algorithms/
      extrude.rs
      split.rs
      boolean.rs
      fillet.rs

    io/
      obj.rs
      dot.rs
      json.rs

    mesh.rs
    lib.rs

brep-viewer/
  src/
    app.rs
    viewport.rs
    inspector.rs
```

---

## Critical design decisions

1. **f32 → f64:** Migrate before Stage 2. Viewer converts at the `DisplayMesh` boundary.

2. **Struct-per-variant enum:** Each geometry variant is a named struct (`Line`, `Circle`, `Plane`, `Cylinder`, …); the enum wraps them. Specialised code holds a concrete type; generic code matches on the enum.

3. **Geometry in parallel arenas:** `HalfEdgeGeom`, face surfaces, and edge curves live in `GeometryStore` keyed by topology IDs, not embedded in topology structs. Topology traversal stays geometry-agnostic.

4. **Gap is never zero-by-assumption:** `edge_gap` is always computed, never assumed zero. A watertight model is one where all gaps are within tolerance — not one where gaps are hidden.

5. **Explicit Tolerance struct:** No global `EPS`. Pass `&Tolerance` to every algorithm and validator. The model stores observed measurements; the caller decides what threshold is acceptable.

6. **Staged algorithms:** For any multi-step operation (boolean, fillet), compute → plan → validate → apply → heal → validate. Never mutate while computing.

---

## Verification (per stage)

- **Foundational:** `validate_topology()` passes after every Euler operator; property tests green; `.dot` dump produces a valid graph.
- **Stage 2:** Cylinder example passes `validate_topology()` + `validate_geometry_attachment()`; face deviation stored in geometry store.
- **Stage 3:** Round-trip test: build trimmed surface, extract UV loop, re-evaluate, check `|error| < TrimCurve::tolerance`.
- **Stage 4:** Each Euler operator has property tests; `cuboid()` re-expressed via operators matches hand-built version; `kef(mef(x)) == x`.
- **Stage 5:** Overlapping unit-cube boolean: V/E/F counts correct, `validate_topology()` passes, `BooleanResult::max_gap` is reported.
- **Stage 6:** Cylinder subtracted from cube: cylindrical face appears, loops are closed, Euler characteristic holds, edge uncertainties reflect marching residuals.
- **Stage 8:** Tessellation chord-height ≤ δ target, verified per-face.
