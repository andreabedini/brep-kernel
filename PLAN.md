# Plan: Grow B-rep Kernel toward Parasolid-class Geometry System

See also [PLAN_UI.md](PLAN_UI.md) — the parallel viewer roadmap that tracks how each stage is exposed and made interactively editable.

## Context

The current kernel is a correct, minimal planar B-rep scaffold: half-edge topology, closed-manifold validation, fan-triangulation for display. To grow it toward an industrial geometry kernel we need to work through well-defined stages, each a prerequisite for the next.

The foundational architectural principle that must be established before any other expansion:

> **Topology defines intent; geometry approximates it within tolerance.**

Topology says which vertices are connected, which faces share an edge, which shells form a body. Geometry says *where* those entities approximately are. The gap between topological intent and geometric reality is a first-class value, not a bug to be suppressed. Every stage in this plan carries that uncertainty forward and resolves it consistently — there is no "tolerant modelling phase" added later; it is baked in from day one.

---

## What exists today (baseline)

| Component | File | Notes |
|-----------|------|-------|
| `Vec3`, `Plane` | `src/math.rs` | f32, no parametric curves |
| `Solid` half-edge topology | `src/topology.rs` | planar faces only, sequential IDs |
| `validate_solid` | `src/validate.rs` | 11 checks, Euler characteristic |
| `DisplayMesh` | `src/mesh.rs` | fan triangulation, segments |
| egui + wgpu viewer | `src/bin/viewer.rs` | pick by vertex/edge/face, MVP camera |

---

## Foundational: tolerance as a first-class value

Establish this model before touching curves or surfaces.

### Tolerance model

Every geometric entity carries a `tolerance: f64` — the radius of the uncertainty ball around its geometric realisation.

```rust
pub struct Vertex {
    pub id: VertexId,
    pub position: Point3,
    pub tolerance: f64,     // uncertainty in position
    pub incident_coedge: Option<CoedgeId>,
}

pub struct Edge {
    pub id: EdgeId,
    pub vertices: [VertexId; 2],
    pub coedges: [CoedgeId; 2],
    pub gap: f64,           // |pos(coedge[0].end) - pos(coedge[1].end)|; 0 = watertight
    pub tolerance: f64,     // permitted gap for this edge
}

pub struct Face {
    pub id: FaceId,
    // ...
    pub surface: Surface,
    pub tolerance: f64,     // max permitted deviation of boundary from surface
}
```

`Solid` stores a `model_tolerance: f64` as the default for newly created entities; individual entities may have tighter or looser tolerances as operations refine or degrade geometry.

### What tolerance means at each entity

- **Vertex tolerance:** the position is known within this radius. Two vertices may share a topological identity (same `VertexId`) even if their geometric positions differ by up to `max(v1.tolerance, v2.tolerance)`.
- **Edge gap:** the actual Euclidean distance between the geometric endpoints of the two coedges. A topologically closed edge has `gap ≤ edge.tolerance`; tracking this explicitly means we never silently snap geometry.
- **Face tolerance:** boundary curves are within this distance of the supporting surface. Produced by intersection operations and inherited from input tolerances.

### Validation changes

All validation checks become tolerance-aware. Replace the current hardcoded `1e-4` planarity threshold with:

```rust
assert!(deviation.abs() <= face.tolerance, ...);
assert!(endpoint_gap <= edge.tolerance, ...);
```

Validation now reports not just pass/fail but the *observed* values vs tolerance bounds — useful for diagnosing near-degenerate models.

---

## Stage 2 — Analytic geometry & parametric curves

**Goal:** Faces are no longer restricted to planes. Edges carry a curve type. The topology is unchanged; only the geometry layer grows.

### 2a. Upgrade math module

- Promote all geometry to `f64` (do this now; boolean operations on f32 lose precision catastrophically).
- Add `Point3`, `Vector3` as distinct types (position vs direction semantics matter).
- Add `Transform` (4×4 homogeneous matrix, f64) with compose, invert, apply-to-point/vector.
- Add `Interval` — a closed `[t_min, t_max]` on a parameter line.

### 2b. Analytic surface types

Each surface variant is a named struct; `Surface` enum wraps them. This approximates GADTs: code that holds a `Cylinder` directly doesn't pay for the tag or match, while code handling the general case uses the enum.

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

Each struct implements a `SurfaceGeom` trait:
- `evaluate(u, v) -> Point3`
- `normal(u, v) -> Vector3` — outward unit normal
- `closest_point(p: Point3) -> (u, v, f64)` — parameter + signed distance
- `bounds() -> Option<UVBox>` — natural parameter domain

`Surface` delegates via `match`; exhaustive matching is the compiler's static check.

**Tolerance implication:** `closest_point` returns a distance. When constructing a face, `face.tolerance` is initialised to the maximum `|closest_point(v.position).2|` over all boundary vertices — representing how well the boundary geometry actually lies on the surface.

### 2c. Analytic curve types

Same pattern — named struct per variant, enum for the general case:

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

Each struct implements a `CurveGeom` trait:
- `evaluate(t) -> Point3`
- `tangent(t) -> Vector3`
- `closest_point(p: Point3) -> (t, f64)`

`Curve2d` (for trim curves in UV space) mirrors the same struct-per-variant pattern in 2D.

**Tolerance implication:** When attaching a `Curve` to an `Edge`, compute the gap between `curve.evaluate(interval.start)` and `edge.vertices[0].position`. This becomes `edge.gap`; if it exceeds `edge.tolerance`, the edge is tolerant but still valid.

### 2d. Attach geometry to topology

Modify `Face` to hold `surface: Surface` instead of `plane: Plane`.
Modify `Edge` to hold `curve: Curve` and `interval: Interval`.
Per-face UV for vertices lives in `CoedgeGeom` (see Stage 3).

**Migration:** `Plane` → `Surface::Plane(...)`, straight edges → `Curve::Line { ... }` with interval `[0, length]`, existing zero gap → `edge.gap = 0.0`.

### 2e. Update DisplayMesh

Replace fan triangulation with UV-grid sampling for curved surfaces. Fixed resolution initially; curvature-adaptive in Stage 8.

---

## Stage 3 — Edge parameterisation & trimmed surfaces

**Goal:** Edges carry their own parameter intervals; vertices know their UV on adjacent faces. Required for face splitting.

### 3a. Geometry layer separation

Add `CoedgeGeom { t: f64, uv_start: (f64,f64), uv_end: (f64,f64) }` stored in a parallel `Vec` indexed by `CoedgeId`. Keeping geometry out of the topology structs preserves the clean split — topology traversal never needs geometry, and geometry can be re-fitted without touching topology.

**Tolerance implication:** The gap at a coedge endpoint is `|curve.evaluate(coedge_geom.t) - vertex.position|`. Store this per-coedge as `endpoint_residual: f64`; the edge's `gap` is `max(residual[coedge[0]], residual[coedge[1]])`.

### 3b. Trimming infrastructure

A `TrimCurve` lives in surface UV space:
```rust
pub struct TrimCurve {
    pub curve_2d: Curve2d,   // parametric curve in (u,v)
    pub curve_3d: Curve,     // 3d lift for evaluation/gap checking
    pub interval: Interval,
    pub tolerance: f64,      // max |curve_3d.evaluate(t) - surface.evaluate(curve_2d.evaluate(t))|
}
```

Each `Loop` gains a `Vec<TrimCurve>` one-to-one with its coedges. `TrimCurve::tolerance` records how well the 2D and 3D representations agree — uncertainty inherited from the intersection operation that produced the trim curve.

### 3c. Surface evaluator extensions

- `iso_curve(surface, u_or_v, value, direction)` — extract a curve at constant parameter
- `surface_point(surface, u, v)` → position + normal + principal curvatures (needed for fillets)

---

## Stage 4 — Euler operators (topological surgery)

**Goal:** Safe primitives for modifying B-rep topology that maintain all invariants, including tolerance bookkeeping.

| Operator | Effect | ΔV | ΔE | ΔF |
|----------|--------|----|----|----|
| `mev` | add vertex + edge on a face | +1 | +1 | 0 |
| `mef` | split a face with a new edge | 0 | +1 | +1 |
| `kev` | inverse of mev | −1 | −1 | 0 |
| `kef` | merge two faces | 0 | −1 | −1 |
| `kemr` | remove edge, create inner loop (hole) | 0 | −1 | 0 |
| `mekr` | inverse of kemr | 0 | +1 | 0 |

Each operator:
- Is a method on `Solid` with typed arguments and typed return values.
- Re-links `next`/`prev`/`twin` and updates `edge_lookup`.
- Propagates tolerance: new edges/vertices inherit `solid.model_tolerance` unless the caller provides a tighter value.
- In debug builds: asserts `validate_solid(self).is_ok()` after execution.

Re-express `add_planar_face` / `upsert_directed_edge` as sequences of Euler operators — these then serve as integration tests.

---

## Stage 5 — Simple Boolean (convex bodies)

**Goal:** Union/subtract/intersect for two convex polyhedra, establishing the B-rep combination pipeline and its tolerance propagation rules.

### 5a. Intersection machinery (convex case)

1. Classify all vertices of A w.r.t. B (inside/outside/on-face). Classification is tolerance-aware: a vertex within `vertex.tolerance` of a face is "on-face", not strictly inside or outside.
2. Classify vertices of B w.r.t. A.
3. Compute face-face intersection segments (plane/plane → line, clipped to both face boundaries).
4. Chain segments into closed intersection curves.

Implement in `src/intersect.rs`.

**Tolerance output:** Each computed intersection point carries a position uncertainty derived from the conditioning of the intersection calculation — ill-conditioned intersections (nearly-parallel planes) produce high-tolerance vertices; well-conditioned ones produce tight vertices.

### 5b. Merge & re-topology

1. Split affected faces using `mef` from Stage 4.
2. Classify face fragments inside/outside the other solid (tolerance-aware: fragments spanning the boundary default to the operation's conservative choice).
3. Stitch boundary edges from A and B together. Two edges within `max(e_A.tolerance, e_B.tolerance)` of each other become a single shared edge; the gap is recorded, not silently zeroed.

### 5c. Output normalization

- Merge coplanar face pairs (within angular and distance tolerances) with `kef`.
- Mark edges whose `gap > edge.tolerance` as degenerate rather than silently deleting them.
- Re-validate; report the tolerance distribution of the output model.

```rust
pub struct BooleanResult {
    pub solid: Solid,
    pub face_origins: HashMap<FaceId, FaceOrigin>,
    pub max_gap: f64,           // worst-case edge gap in the output
    pub max_face_tolerance: f64,
}
```

---

## Stage 6 — General Boolean

This is the hard stage. General (non-convex) booleans require:

### 6a. Surface-surface intersection

For each face-pair (A×B) with overlapping bounding boxes:
- Compute intersection curves with uncertainty bounds:
  - Plane/plane: exact line → zero tolerance contribution
  - Plane/cylinder: analytic conic → small tolerance
  - Cylinder/cylinder: numerical marching → tolerance = step-size residual
- Return `Vec<IntersectionCurve>` where each carries a `tolerance: f64`.

### 6b. Arrangement on faces (UV-space)

For each face F, project intersection curves to UV space. Build a planar arrangement (DCEL on F's UV domain). Classify each region.

**Tolerance implication:** When two intersection curve endpoints are within `max(tol1, tol2)` of each other in 3D, they are topologically the same vertex — create one `Vertex` with `tolerance = max(tol1, tol2)` and record the gap explicitly.

### 6c. Degeneracy handling (tolerance-driven)

- **Coincident faces:** detect as "both surfaces within mutual tolerance of each other" → resolve by operation semantics.
- **Tangential intersections:** intersection curve degenerates to a point when curvatures agree within tolerance.
- **Sliver fragments:** face fragments whose area is within model tolerance of zero → record as zero-area but do not silently delete; let the caller decide.

**Recommended reference:** Requicha & Voelcker (1985); Laidlaw-Trumbore-Hughes polyhedral booleans.

---

## Stage 7 — Assemblies & transforms

```rust
pub struct Model {
    pub solids: Vec<(Solid, Transform)>,
    pub model_tolerance: f64,
}
```

- `Model::boolean(a_idx, b_idx, op)` — evaluates A and B in world space, runs boolean, inherits the worst-case tolerance of the two inputs as the output model tolerance.
- Persistent IDs: generation-stamped IDs so consumers can track topology through operations and know whether a cached tolerance value is still valid.

---

## Stage 8 — Adaptive tessellation

Replace the fixed UV-grid in `DisplayMesh` with curvature-adaptive sampling. This is a display concern only; the geometric truth lives in the tolerance-annotated B-rep.

- Compute principal curvature radii from surface second derivatives.
- Target chord-height deviation `δ = max_edge_length² / (8 * R)`.
- Use recursive subdivision per face patch.
- Tessellation inherits `face.tolerance` as the minimum meaningful chord-height — no point tessellating finer than the geometry is known.

---

## Stage 9 — NURBS (freeform geometry)

Add `Surface::Nurbs(NurbsSurface)` and `Curve::Nurbs(NurbsCurve)` to the enums from Stage 2.

- De Boor evaluation.
- Knot insertion / degree elevation (needed for intersection).
- NURBS surface-surface intersection via subdivision; each subdivision step produces a tighter tolerance bound on the intersection curve.

Implement as a stand-alone `nurbs` module; test in isolation; plug into the enums.

---

## Stage 10 — Fillets and blends (long-term)

Offset F1 and F2 by radius r → rolling-ball spine → blend surface → trim and fill. Corner patching at multi-edge junctions.

The tolerance model is essential here: offset surfaces accumulate uncertainty from the base surfaces; fillet tolerances are bounded by the input face tolerances. This is research-grade hard; tackle only after Stage 6 is solid.

---

## Crate structure (starting Stage 2)

```
kernel/
├── Cargo.toml               (workspace)
├── brep-kernel/
│   └── src/
│       ├── topology.rs      (half-edge structures + tolerance fields)
│       ├── geometry/
│       │   ├── surface.rs   (Surface enum + named structs)
│       │   ├── curve.rs     (Curve enum + named structs)
│       │   └── nurbs.rs     (Stage 9)
│       ├── operators.rs     (Euler operators)
│       ├── intersect.rs     (surface-surface intersection)
│       ├── boolean.rs       (boolean pipeline)
│       ├── validate.rs      (tolerance-aware validation)
│       └── mesh.rs          (adaptive tessellation)
└── brep-viewer/
    └── src/main.rs
```

---

## Critical design decisions

1. **f32 → f64:** Migrate before Stage 2. Viewer converts at the `DisplayMesh` boundary.

2. **Struct-per-variant enum:** Each geometry variant is a named struct (`Line`, `Circle`, `Plane`, `Cylinder`, …); the enum wraps them. Specialised code holds a concrete type; generic code matches. Escape hatch: `Surface::Other(Box<dyn SurfaceGeom>)`.

3. **Geometry in parallel Vecs:** `CoedgeGeom`, `FaceGeom` live in parallel `Vec`s indexed by the same IDs, not embedded in topology structs. Topology traversal stays geometry-agnostic.

4. **Tolerance on entities, not the model:** Per-entity `tolerance: f64` from the start. The model carries a `model_tolerance` as a default for new entities; individual entities may differ. No operation may silently narrow an entity's tolerance below what the geometry actually supports.

5. **Gap is never zero-by-assumption:** `edge.gap` is always computed, never assumed zero. A watertight model is one where all gaps are within tolerance — not one where gaps are hidden.

---

## Verification (per stage)

- **Tolerance foundation:** `validate_solid` reports observed deviations alongside pass/fail. A model with `gap = 0.3 * tolerance` is valid but different from one with `gap = 0.0`.
- **Stage 2:** Cylinder example passes `validate_solid`; `face.tolerance` equals the max boundary-to-surface deviation.
- **Stage 3:** Round-trip test: build trimmed surface, extract UV loop, re-evaluate, check `|error| < TrimCurve::tolerance`.
- **Stage 4:** Each Euler operator tested individually; `cuboid()` re-expressed via Euler operators matches hand-built version.
- **Stage 5:** Overlapping unit-cube boolean: V/E/F counts correct, `validate_solid` passes, `BooleanResult::max_gap` is reported.
- **Stage 6:** Cylinder subtracted from cube: cylindrical face appears, loops are closed, Euler characteristic holds, intersection-edge tolerances reflect marching residuals.
- **Stage 8:** Tessellation chord-height ≤ `δ` target, verified per-face.
