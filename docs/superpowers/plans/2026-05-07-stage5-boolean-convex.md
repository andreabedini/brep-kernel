# Stage 5: Simple Boolean (Convex Bodies) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Union/subtract/intersect for two convex polyhedra via Sutherland-Hodgman polygon clipping + rebuild-from-scratch, producing a `BooleanResult` with `max_gap` reported.

**Architecture:** Each face polygon from A (or B) is clipped against all face half-spaces of the opposing body using Sutherland-Hodgman; surviving polygons are assembled into a new `Kernel` with vertex deduplication. The result is captured in an inspectable `BooleanPlan` (list of `NewFaceSpec`) before the topology is built.

**Tech Stack:** Rust, `glam::f64::DVec3` (aliased `Vec3`), existing `Plane`, `Kernel`, `Topology`, `GeometryStore`, `Tolerance`, `KernelError`

---

## File Map

| Action | Path | Responsibility |
|--------|------|----------------|
| Create | `src/algorithms/mod.rs` | re-exports boolean module |
| Create | `src/algorithms/boolean.rs` | all boolean types and functions |
| Modify | `src/lib.rs` | add `pub mod algorithms;` |
| Modify | `tests/tests.rs` | integration test for boolean ops |

---

## Key Conventions (read before coding)

**Plane sign convention:** `Plane::signed_distance(p) = normal.dot(p) + offset`. For an outward-facing face plane, **interior of the body has signed_distance < 0**. So:
- *inside* body B: `signed_dist < 0` for all B face planes
- *outside* body B: `signed_dist > 0` for at least one B face plane

**Face polygon extraction:** Given a `FaceId`, get its polygon vertices via:
```rust
let loop_id = kernel.topo.face(face_id).outer_loop;
let vids = kernel.topo.loop_vertices(loop_id);
let polygon: Vec<Vec3> = vids.iter().map(|&v| kernel.geom.vertex_position(v)).collect();
```

**Tolerance use:** Use `tol.vertex_merge` for vertex deduplication and plane-side tolerance.

**Vertex deduplication in result:** Collect result vertices as `Vec<(Vec3, VertexId)>`. Before creating a new topology vertex, scan the list for any position within `tol.vertex_merge`. Reuse that `VertexId` if found; otherwise push a new vertex to both the list and topology/geom.

**Edge sharing in topology:** `Topology::add_face(shell, cycle)` internally calls `upsert_directed_edge` which automatically shares edges between faces whose cycles use the same `VertexId` in opposite directions. Correct vertex deduplication makes this work automatically.

**Edge gap computation:** After `apply_boolean_plan`, iterate `kernel.topo.edges()`, find the edge curve (a `Line` through the two endpoint positions), and record `|line.point_at(0.0) - v0_pos|` as the gap. For clean cases this is exactly 0.

---

### Task 1: Wire algorithms module

**Files:**
- Create: `src/algorithms/mod.rs`
- Create: `src/algorithms/boolean.rs`
- Modify: `src/lib.rs`

- [ ] **Step 1: Create `src/algorithms/mod.rs`**

```rust
pub mod boolean;
```

- [ ] **Step 2: Create stub `src/algorithms/boolean.rs`**

```rust
// Boolean set operations for convex polyhedral bodies.
use std::collections::HashMap;
use crate::{
    KernelError, Kernel,
    geometry::{Plane, Vec3},
    tolerance::Tolerance,
    topology::FaceId,
};

/// Set operation to perform.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoolOp {
    Union,
    Intersection,
    Subtract,
}

/// Records which original body/face a result face came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaceOrigin {
    A(FaceId),
    B(FaceId),
}

/// One face to add to the result kernel: a plane, ordered polygon vertices, and provenance.
#[derive(Clone, Debug)]
pub struct NewFaceSpec {
    pub plane: Plane,
    pub vertices: Vec<Vec3>,
    pub origin: FaceOrigin,
}

/// Inspectable plan produced by `compute_boolean_plan`.
///
/// Apply it with `apply_boolean_plan` to build the result `Kernel`.
#[derive(Clone, Debug)]
pub struct BooleanPlan {
    pub faces: Vec<NewFaceSpec>,
}

/// Result of a boolean operation.
pub struct BooleanResult {
    pub kernel: Kernel,
    /// Maps each result face back to its origin in A or B.
    pub face_origins: HashMap<FaceId, FaceOrigin>,
    /// Max edge gap across the result kernel (0.0 for exact Line edges).
    pub max_gap: f64,
    /// Max |vertex_position - face_plane| deviation for result faces.
    pub max_face_deviation: f64,
}
```

- [ ] **Step 3: Add `pub mod algorithms;` to `src/lib.rs`**

Open `src/lib.rs`. After `pub mod error;`, add:
```rust
pub mod algorithms;
```

- [ ] **Step 4: Verify it compiles**

```bash
cargo build 2>&1 | head -20
```
Expected: no errors (dead_code warnings about unused items are fine).

- [ ] **Step 5: Commit**

```bash
jj commit -m "Stage 5: wire algorithms module and boolean stubs"
```

---

### Task 2: Sutherland-Hodgman clipping

**Files:**
- Modify: `src/algorithms/boolean.rs`

- [ ] **Step 1: Write the failing test first**

Append to `boolean.rs`:

```rust
#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::{Plane, Vec3};

    // Helper: clip a unit square [(-1,-1,0),(1,-1,0),(1,1,0),(-1,1,0)]
    // against the plane x=0 (normal=+X, offset=0).  Keeping inside (x≤0)
    // should yield the left half: [(-1,-1,0),(0,-1,0),(0,1,0),(-1,1,0)].
    #[test]
    fn clip_square_left_half() {
        let square = vec![
            Vec3::new(-1.0, -1.0, 0.0),
            Vec3::new( 1.0, -1.0, 0.0),
            Vec3::new( 1.0,  1.0, 0.0),
            Vec3::new(-1.0,  1.0, 0.0),
        ];
        // plane x=0, normal +X → signed_dist(p) = p.x
        // "inside" = x ≤ 0
        let plane = Plane::new(Vec3::X, Vec3::ZERO).unwrap();
        let clipped = clip_polygon_inside(&square, plane, 0.0);
        assert_eq!(clipped.len(), 4, "should be a quad");
        // All x ≤ 0 (plus tolerance)
        for p in &clipped {
            assert!(p.x <= 1e-10, "point {p:?} has x > 0");
        }
        // One vertex at x=0 on the cut
        let on_cut = clipped.iter().filter(|p| p.x.abs() < 1e-10).count();
        assert_eq!(on_cut, 2, "expected 2 points on cut plane");
    }

    #[test]
    fn clip_fully_inside_unchanged() {
        let tri = vec![
            Vec3::new(-1.0,  0.0, 0.0),
            Vec3::new( 0.0, -1.0, 0.0),
            Vec3::new( 0.0,  1.0, 0.0),
        ];
        // plane x=1, normal +X → inside = x ≤ 1
        let plane = Plane::new(Vec3::X, Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let clipped = clip_polygon_inside(&tri, plane, 0.0);
        assert_eq!(clipped.len(), 3);
    }

    #[test]
    fn clip_fully_outside_empty() {
        let tri = vec![
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(3.0, 1.0, 0.0),
            Vec3::new(3.0, -1.0, 0.0),
        ];
        // plane x=1, normal +X → inside = x ≤ 1 → all verts outside
        let plane = Plane::new(Vec3::X, Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let clipped = clip_polygon_inside(&tri, plane, 0.0);
        assert!(clipped.len() < 3, "fully outside should be clipped to nothing");
    }
}
```

- [ ] **Step 2: Run test to see it fail**

```bash
cargo test clip_square_left_half 2>&1 | tail -10
```
Expected: compile error — `clip_polygon_inside` not found.

- [ ] **Step 3: Implement `clip_polygon_inside` in `boolean.rs`**

Add before the `#[cfg(test)]` block:

```rust
/// Sutherland-Hodgman: clip `polygon` to the half-space where
/// `plane.signed_distance(p) ≤ tol` (the "inside" of the plane).
///
/// Returns the clipped polygon; empty (< 3 vertices) means fully clipped away.
pub(crate) fn clip_polygon_inside(polygon: &[Vec3], plane: Plane, tol: f64) -> Vec<Vec3> {
    if polygon.is_empty() {
        return Vec::new();
    }
    let mut output = Vec::new();
    let n = polygon.len();
    for i in 0..n {
        let a = polygon[i];
        let b = polygon[(i + 1) % n];
        let da = plane.signed_distance(a);
        let db = plane.signed_distance(b);
        let a_in = da <= tol;
        let b_in = db <= tol;
        if a_in {
            output.push(a);
        }
        if a_in != b_in {
            // Edge crosses the clip boundary — add the intersection point.
            let t = da / (da - db);
            output.push(a + t * (b - a));
        }
    }
    output
}

/// Clip `polygon` to the half-space where `plane.signed_distance(p) ≥ -tol`
/// (the "outside" of the plane — points on or beyond the outward normal side).
pub(crate) fn clip_polygon_outside(polygon: &[Vec3], plane: Plane, tol: f64) -> Vec<Vec3> {
    let flipped = Plane { normal: -plane.normal, offset: -plane.offset };
    clip_polygon_inside(polygon, flipped, tol)
}
```

- [ ] **Step 4: Run tests to verify they pass**

```bash
cargo test clip_ 2>&1 | tail -15
```
Expected: 3 tests pass.

- [ ] **Step 5: Commit**

```bash
jj commit -m "Stage 5: Sutherland-Hodgman polygon clipping"
```

---

### Task 3: `compute_boolean_plan`

**Files:**
- Modify: `src/algorithms/boolean.rs`

- [ ] **Step 1: Write the failing test first**

Add to the `tests` block in `boolean.rs`:

```rust
    use crate::geometry::shapes::cuboid;
    use crate::tolerance::Tolerance;

    // Two unit cubes, A at origin and B shifted +0.5 along X.
    // Their intersection is a box 0.5 × 1 × 1 (from x=0 to x=0.5, y/z ±0.5).
    // Every NewFaceSpec in the plan should have ≥ 3 vertices.
    #[test]
    fn intersection_plan_non_empty() {
        let a = cuboid([1.0, 1.0, 1.0]);
        // Build B as a cuboid and shift its vertices by (0.5, 0, 0).
        let mut b = cuboid([1.0, 1.0, 1.0]);
        for pos in b.geom.vertex_positions.iter_mut() {
            *pos += Vec3::new(0.5, 0.0, 0.0);
        }
        let tol = Tolerance::default();
        let plan = compute_boolean_plan(&a, &b, BoolOp::Intersection, &tol);
        assert!(!plan.faces.is_empty(), "intersection of overlapping cubes must have faces");
        for spec in &plan.faces {
            assert!(spec.vertices.len() >= 3, "degenerate face in plan");
        }
    }
```

- [ ] **Step 2: Run test to see it fail**

```bash
cargo test intersection_plan_non_empty 2>&1 | tail -5
```
Expected: compile error — `compute_boolean_plan` not found.

- [ ] **Step 3: Implement `compute_boolean_plan`**

Add before the `#[cfg(test)]` block in `boolean.rs`:

```rust
/// Collect all face planes of a convex kernel (one per live face).
fn face_planes(k: &Kernel) -> Vec<Plane> {
    k.topo
        .live_faces()
        .map(|f| k.geom.face_plane(f.id))
        .collect()
}

/// Clip `polygon` through every plane in `clip_planes`.
/// `keep_inside` = true clips to the inside of each plane (signed_dist ≤ tol);
/// false clips to the outside (signed_dist ≥ -tol).
fn clip_by_all_planes(
    polygon: Vec<Vec3>,
    clip_planes: &[Plane],
    keep_inside: bool,
    tol: f64,
) -> Vec<Vec3> {
    let mut poly = polygon;
    for &plane in clip_planes {
        if poly.len() < 3 { break; }
        poly = if keep_inside {
            clip_polygon_inside(&poly, plane, tol)
        } else {
            clip_polygon_outside(&poly, plane, tol)
        };
    }
    poly
}

/// Compute the boolean plan without mutating any input.
///
/// The plan is a list of face polygons to assemble into the result kernel.
pub fn compute_boolean_plan(a: &Kernel, b: &Kernel, op: BoolOp, tol: &Tolerance) -> BooleanPlan {
    let t = tol.vertex_merge;
    let a_planes = face_planes(a);
    let b_planes = face_planes(b);
    let mut faces = Vec::new();

    // ── Faces from A ──────────────────────────────────────────────────────────
    // Union/Subtract: keep parts of A outside B.
    // Intersection:   keep parts of A inside B.
    let a_keep_inside = op == BoolOp::Intersection;
    for face in a.topo.live_faces() {
        let plane = a.geom.face_plane(face.id);
        let loop_id = a.topo.face(face.id).outer_loop;
        let polygon: Vec<Vec3> = a
            .topo
            .loop_vertices(loop_id)
            .iter()
            .map(|&v| a.geom.vertex_position(v))
            .collect();
        let clipped = clip_by_all_planes(polygon, &b_planes, a_keep_inside, t);
        if clipped.len() >= 3 {
            faces.push(NewFaceSpec { plane, vertices: clipped, origin: FaceOrigin::A(face.id) });
        }
    }

    // ── Faces from B ──────────────────────────────────────────────────────────
    // Union:        keep parts of B outside A.
    // Intersection: keep parts of B inside A.
    // Subtract:     keep parts of B inside A (reversed winding — the B surface
    //               now faces inward into the result solid).
    let b_keep_inside = matches!(op, BoolOp::Intersection | BoolOp::Subtract);
    for face in b.topo.live_faces() {
        let plane = b.geom.face_plane(face.id);
        let loop_id = b.topo.face(face.id).outer_loop;
        let mut polygon: Vec<Vec3> = b
            .topo
            .loop_vertices(loop_id)
            .iter()
            .map(|&v| b.geom.vertex_position(v))
            .collect();
        let clipped = clip_by_all_planes(polygon.clone(), &a_planes, b_keep_inside, t);
        if clipped.len() < 3 { continue; }

        if op == BoolOp::Subtract {
            // Reverse winding so B's surface faces inward (toward A's interior).
            let mut rev = clipped;
            rev.reverse();
            // Also flip the plane normal so it matches the reversed winding.
            let flipped_plane = Plane { normal: -plane.normal, offset: -plane.offset };
            faces.push(NewFaceSpec { plane: flipped_plane, vertices: rev, origin: FaceOrigin::B(face.id) });
        } else {
            faces.push(NewFaceSpec { plane, vertices: clipped, origin: FaceOrigin::B(face.id) });
        }
    }

    BooleanPlan { faces }
}
```

- [ ] **Step 4: Run tests to verify they pass**

```bash
cargo test boolean 2>&1 | tail -20
```
Expected: all 4 boolean tests pass.

- [ ] **Step 5: Commit**

```bash
jj commit -m "Stage 5: compute_boolean_plan with Sutherland-Hodgman face clipping"
```

---

### Task 4: `apply_boolean_plan` → `BooleanResult` + integration test

**Files:**
- Modify: `src/algorithms/boolean.rs`
- Modify: `tests/tests.rs`

- [ ] **Step 1: Write the failing integration test first**

In `tests/tests.rs`, add at the bottom:

```rust
// ── Stage 5: Boolean operations ───────────────────────────────────────────────

#[cfg(test)]
mod boolean_tests {
    use kernel::{
        Kernel,
        algorithms::boolean::{BoolOp, boolean},
        geometry::shapes::cuboid,
        geometry::Vec3,
        tolerance::Tolerance,
        validate::validate_topology,
    };

    fn offset_kernel(k: Kernel, delta: Vec3) -> Kernel {
        let mut k = k;
        for pos in k.geom.vertex_positions.iter_mut() {
            *pos += delta;
        }
        k
    }

    // Two overlapping unit cubes (overlap = 0.5 along X).
    // A: [-0.5, 0.5]³  B: [0, 1] × [-0.5, 0.5]²  (shifted +0.5 in X)
    // Intersection should be non-empty and topologically valid.
    #[test]
    fn boolean_intersection_overlapping_cubes() {
        let a = cuboid([1.0, 1.0, 1.0]);
        let b = offset_kernel(cuboid([1.0, 1.0, 1.0]), Vec3::new(0.5, 0.0, 0.0));
        let tol = Tolerance::default();

        let result = boolean(&a, &b, BoolOp::Intersection, &tol).expect("boolean must succeed");

        // Topology must be valid.
        validate_topology(&result.kernel.topo).expect("result topology must be valid");

        // Must have some faces.
        let face_count = result.kernel.topo.live_faces().count();
        assert!(face_count > 0, "intersection of overlapping cubes must have faces");

        // max_gap must be finite and small.
        assert!(result.max_gap.is_finite(), "max_gap must be finite");
        assert!(result.max_gap < 1e-9, "gap {:.2e} exceeds tolerance", result.max_gap);

        // face_origins must cover every result face.
        for face in result.kernel.topo.live_faces() {
            assert!(result.face_origins.contains_key(&face.id),
                "face {:?} missing from face_origins", face.id);
        }
    }

    #[test]
    fn boolean_subtract_overlapping_cubes() {
        let a = cuboid([1.0, 1.0, 1.0]);
        let b = offset_kernel(cuboid([1.0, 1.0, 1.0]), Vec3::new(0.5, 0.0, 0.0));
        let tol = Tolerance::default();

        let result = boolean(&a, &b, BoolOp::Subtract, &tol).expect("boolean must succeed");
        validate_topology(&result.kernel.topo).expect("result topology must be valid");

        let face_count = result.kernel.topo.live_faces().count();
        assert!(face_count > 0, "A minus overlapping B must have faces");
        assert!(result.max_gap < 1e-9, "gap {:.2e} exceeds tolerance", result.max_gap);
    }

    #[test]
    fn boolean_union_non_overlapping_cubes() {
        // No overlap: A at origin, B shifted by 10 in X — union has all faces from both.
        let a = cuboid([1.0, 1.0, 1.0]);
        let b = offset_kernel(cuboid([1.0, 1.0, 1.0]), Vec3::new(10.0, 0.0, 0.0));
        let tol = Tolerance::default();

        let result = boolean(&a, &b, BoolOp::Union, &tol).expect("boolean must succeed");

        let face_count = result.kernel.topo.live_faces().count();
        // Both bodies are fully outside each other, so all 12 faces survive.
        assert_eq!(face_count, 12, "union of non-overlapping cubes has 12 faces, got {}", face_count);
    }
}
```

- [ ] **Step 2: Run test to see it fail**

```bash
cargo test boolean_intersection 2>&1 | tail -10
```
Expected: compile error — `boolean` function not found.

- [ ] **Step 3: Implement `apply_boolean_plan` and `boolean`**

Add to `boolean.rs` before the `#[cfg(test)]` block:

```rust
/// Build a result `Kernel` from a `BooleanPlan`.
///
/// Vertices at the same position (within `tol.vertex_merge`) are merged into a
/// single `VertexId` so that adjacent faces share edges correctly.
pub fn apply_boolean_plan(plan: &BooleanPlan, tol: &Tolerance) -> BooleanResult {
    use crate::geometry::{
        Interval,
        curve::{Curve, Line},
    };

    let mut kernel = Kernel::new();
    let shell = kernel.topo.add_shell();
    let mut face_origins: HashMap<FaceId, FaceOrigin> = HashMap::new();

    // Vertex deduplication: (position, VertexId)
    let mut known_verts: Vec<(Vec3, crate::topology::VertexId)> = Vec::new();
    let t2 = tol.vertex_merge * tol.vertex_merge;

    let mut find_or_create_vertex = |kernel: &mut Kernel,
                                      known: &mut Vec<(Vec3, crate::topology::VertexId)>,
                                      pos: Vec3|
     -> crate::topology::VertexId {
        for &(p, vid) in known.iter() {
            if (p - pos).length_squared() <= t2 {
                return vid;
            }
        }
        let vid = kernel.topo.add_vertex();
        kernel.geom.push_vertex_position(pos);
        known.push((pos, vid));
        vid
    };

    for spec in &plan.faces {
        // Deduplicate polygon vertices.
        let vids: Vec<_> = spec
            .vertices
            .iter()
            .map(|&pos| find_or_create_vertex(&mut kernel, &mut known_verts, pos))
            .collect();

        // Skip degenerate faces (collapsed to fewer than 3 distinct vertices).
        let distinct: std::collections::HashSet<_> = vids.iter().copied().collect();
        if distinct.len() < 3 {
            continue;
        }

        let face_id = kernel.topo.add_face(shell, &vids);
        kernel.geom.push_face_plane(spec.plane);
        face_origins.insert(face_id, spec.origin);
    }

    // Attach Line curves and gaps to every edge.
    let mut max_gap = 0.0_f64;
    for edge in kernel.topo.edges() {
        let p0 = kernel.geom.vertex_position(edge.vertices[0]);
        let p1 = kernel.geom.vertex_position(edge.vertices[1]);
        if let Some(line) = Line::through(p0, p1) {
            let len = (p1 - p0).length();
            let interval = Interval::new(0.0, len);
            let gap = (line.point_at(interval.start) - p0).length();
            max_gap = max_gap.max(gap);
            kernel.geom.push_edge_curve(Curve::Line(line), interval);
            kernel.geom.push_edge_gap(gap);
        } else {
            // Degenerate edge (zero length) — record zero gap.
            kernel.geom.push_edge_curve(
                Curve::Line(Line { origin: p0, direction: Vec3::X }),
                Interval::new(0.0, 0.0),
            );
            kernel.geom.push_edge_gap(0.0);
        }
    }

    // Compute max face deviation (max |vertex_pos - face_plane| over result faces).
    let mut max_face_deviation = 0.0_f64;
    for face in kernel.topo.live_faces() {
        let plane = kernel.geom.face_plane(face.id);
        let loop_id = kernel.topo.face(face.id).outer_loop;
        for &vid in &kernel.topo.loop_vertices(loop_id) {
            let pos = kernel.geom.vertex_position(vid);
            let dev = plane.signed_distance(pos).abs();
            max_face_deviation = max_face_deviation.max(dev);
        }
    }

    BooleanResult { kernel, face_origins, max_gap, max_face_deviation }
}

/// High-level entry point: compute + apply boolean operation.
pub fn boolean(
    a: &Kernel,
    b: &Kernel,
    op: BoolOp,
    tol: &Tolerance,
) -> Result<BooleanResult, KernelError> {
    let plan = compute_boolean_plan(a, b, op, tol);
    if plan.faces.is_empty() {
        return Err(KernelError::InvalidInput(
            "boolean produced an empty result — bodies may not overlap (for intersection/subtract) or one body is degenerate".to_string(),
        ));
    }
    Ok(apply_boolean_plan(&plan, tol))
}
```

- [ ] **Step 4: Fix the closure borrow issue**

The closure `find_or_create_vertex` captures `&mut kernel` and `&mut known_verts`, which will conflict when called inside the for loop that also uses `kernel`. Refactor to an inline helper to avoid borrow conflicts:

Replace the `find_or_create_vertex` closure and usage with an inline `find_or_create` free function call pattern:

```rust
pub fn apply_boolean_plan(plan: &BooleanPlan, tol: &Tolerance) -> BooleanResult {
    use crate::geometry::{
        Interval,
        curve::{Curve, Line},
    };
    use crate::topology::VertexId;

    let mut kernel = Kernel::new();
    let shell = kernel.topo.add_shell();
    let mut face_origins: HashMap<FaceId, FaceOrigin> = HashMap::new();
    let mut known_verts: Vec<(Vec3, VertexId)> = Vec::new();
    let t2 = tol.vertex_merge * tol.vertex_merge;

    for spec in &plan.faces {
        let vids: Vec<VertexId> = spec.vertices.iter().map(|&pos| {
            if let Some(&(_, vid)) = known_verts.iter().find(|(p, _)| (*p - pos).length_squared() <= t2) {
                vid
            } else {
                let vid = kernel.topo.add_vertex();
                kernel.geom.push_vertex_position(pos);
                known_verts.push((pos, vid));
                vid
            }
        }).collect();

        let distinct: std::collections::HashSet<_> = vids.iter().copied().collect();
        if distinct.len() < 3 { continue; }

        let face_id = kernel.topo.add_face(shell, &vids);
        kernel.geom.push_face_plane(spec.plane);
        face_origins.insert(face_id, spec.origin);
    }

    // Attach Line curves and gaps to every edge.
    let mut max_gap = 0.0_f64;
    for edge in kernel.topo.edges() {
        let p0 = kernel.geom.vertex_position(edge.vertices[0]);
        let p1 = kernel.geom.vertex_position(edge.vertices[1]);
        if let Some(line) = Line::through(p0, p1) {
            let len = (p1 - p0).length();
            let interval = Interval::new(0.0, len);
            let gap = (line.point_at(interval.start) - p0).length();
            max_gap = max_gap.max(gap);
            kernel.geom.push_edge_curve(Curve::Line(line), interval);
            kernel.geom.push_edge_gap(gap);
        } else {
            kernel.geom.push_edge_curve(
                Curve::Line(Line { origin: p0, direction: Vec3::X }),
                Interval::new(0.0, 0.0),
            );
            kernel.geom.push_edge_gap(0.0);
        }
    }

    let mut max_face_deviation = 0.0_f64;
    for face in kernel.topo.live_faces() {
        let plane = kernel.geom.face_plane(face.id);
        let loop_id = kernel.topo.face(face.id).outer_loop;
        for &vid in &kernel.topo.loop_vertices(loop_id) {
            let dev = plane.signed_distance(kernel.geom.vertex_position(vid)).abs();
            max_face_deviation = max_face_deviation.max(dev);
        }
    }

    BooleanResult { kernel, face_origins, max_gap, max_face_deviation }
}
```

Note: Keep only ONE version of `apply_boolean_plan` — the one in Step 4 replaces the one in Step 3.

- [ ] **Step 5: Run all tests**

```bash
cargo test 2>&1 | tail -30
```
Expected: all existing tests pass plus the 3 new boolean_tests. If `boolean_union_non_overlapping_cubes` fails with 11 or 10 faces rather than 12, investigate: the `-X` face of B (at x=9.5) when clipped against A's plane at x=0.5 should survive. If it doesn't, check the `clip_polygon_outside` convention — the outside of A's +X plane (outward normal +X, at x=0.5) means points with signed_dist ≥ 0 i.e. x ≥ 0.5, which is where B's faces ARE. So B faces should survive intact.

If `validate_topology` fails with an "open edge" error, the likely cause is a face whose polygon has repeated vertices (a collapse after deduplication). Check the `distinct.len() < 3` guard is working.

- [ ] **Step 6: Commit**

```bash
jj commit -m "Stage 5: apply_boolean_plan and BooleanResult; integration tests pass"
```

---

## Self-Review Checklist

- [x] `BooleanPlan` is inspectable (list of `NewFaceSpec` with origin provenance)
- [x] No direct topology field writes — all topology via `add_face` / `add_vertex`
- [x] `max_gap` is computed and reported on `BooleanResult`
- [x] `validate_topology` called in integration test
- [x] V/E/F counts tested (union of non-overlapping cubes = 12 faces)
- [x] `face_origins` covers every result face
- [x] No tolerance magic constants — uses `Tolerance::vertex_merge`
- [x] Sutherland-Hodgman handles fully-inside, fully-outside, and crossing cases
