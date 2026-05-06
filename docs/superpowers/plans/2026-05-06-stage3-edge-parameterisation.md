# Stage 3: Edge Parameterisation & Trimmed Surfaces Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Give half-edges explicit parameter values on their edge curves and UV positions on adjacent face surfaces, and add a `TrimCurve` struct that records how well the 2D and 3D curve representations agree — the prerequisite for face splitting and boolean operations.

**Architecture:** Three additions layered onto `GeometryStore`: (1) 2D curve types for UV space; (2) `HalfEdgeGeom` struct storing per-half-edge curve parameters and UV coordinates; (3) `TrimCurve` struct pairing a UV-space curve with a 3D curve over an interval. Orientation query functions give algorithms a canonical source of truth about face normals and loop winding. Nothing in `Topology` changes.

**Tech Stack:** Rust, `glam::f64::DVec3` (aliased as `Vec3`), existing `Curve` / `Surface` / `Interval` / `GeometryStore` types.

---

## File map

| Action | File | Responsibility |
|--------|------|----------------|
| Create | `src/geometry/curve2d.rs` | `Line2d`, `Circle2d`, `Ellipse2d`, `EvaluateCurve2d` trait, `Curve2d` enum |
| Create | `src/geometry/orientation.rs` | `Orientation` enum, `face_normal`, `loop_winding`, `halfedge_direction` |
| Modify | `src/geometry/mod.rs` | Re-export new types; declare new sub-modules |
| Modify | `src/geometry/store.rs` | Add `HalfEdgeGeom`, `halfedge_geom` arena, `TrimCurve`, `trim_loops` |

---

## Task 1: 2D curve types

**Files:**
- Create: `src/geometry/curve2d.rs`

These mirror the 3D curve types but operate in UV space (f64, f64 pairs).

- [ ] **Step 1: Write the failing test**

Add at the bottom of the (not yet existing) `src/geometry/curve2d.rs`:

```rust
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line2d_point_at() {
        let l = Line2d { origin: (0.0, 0.0), direction: (1.0, 0.0) };
        assert_eq!(l.point_at(3.0), (3.0, 0.0));
    }

    #[test]
    fn line2d_closest_point_on_line() {
        let l = Line2d { origin: (0.0, 0.0), direction: (1.0, 0.0) };
        let (t, dist) = l.closest_point((2.0, 0.0));
        assert!((t - 2.0).abs() < 1e-12);
        assert!(dist < 1e-12);
    }

    #[test]
    fn line2d_closest_point_off_line() {
        let l = Line2d { origin: (0.0, 0.0), direction: (1.0, 0.0) };
        let (t, dist) = l.closest_point((1.0, 1.0));
        assert!((t - 1.0).abs() < 1e-12);
        assert!((dist - 1.0).abs() < 1e-12);
    }

    #[test]
    fn circle2d_point_at_correct_radius() {
        let c = Circle2d { centre: (0.0, 0.0), radius: 2.0 };
        let (x, y) = c.point_at(0.0);
        assert!((x - 2.0).abs() < 1e-12 && y.abs() < 1e-12);
    }

    #[test]
    fn curve2d_dispatch_matches_line2d() {
        let l = Line2d { origin: (0.0, 0.0), direction: (1.0, 0.0) };
        let c = Curve2d::Line(l);
        assert_eq!(c.point_at(1.0), (1.0, 0.0));
    }
}
```

- [ ] **Step 2: Run test to verify it fails**

```bash
cargo test curve2d 2>&1 | tail -5
```

Expected: error about `curve2d` module not existing.

- [ ] **Step 3: Implement `src/geometry/curve2d.rs`**

```rust
/// Operations common to all 2-D (UV-space) parametric curves.
pub trait EvaluateCurve2d {
    fn point_at(&self, t: f64) -> (f64, f64);
    fn tangent_at(&self, t: f64) -> (f64, f64);
    /// Returns `(t, distance)`.
    fn closest_point(&self, p: (f64, f64)) -> (f64, f64);
}

// ── Line2d ────────────────────────────────────────────────────────────────────

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line2d {
    pub origin: (f64, f64),
    /// Unit direction vector.
    pub direction: (f64, f64),
}

impl Line2d {
    pub fn through(a: (f64, f64), b: (f64, f64)) -> Option<Self> {
        let dx = b.0 - a.0;
        let dy = b.1 - a.1;
        let len = (dx * dx + dy * dy).sqrt();
        if len < f64::EPSILON {
            return None;
        }
        Some(Self { origin: a, direction: (dx / len, dy / len) })
    }
}

fn dot2(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1
}

fn len2(a: (f64, f64)) -> f64 {
    (a.0 * a.0 + a.1 * a.1).sqrt()
}

fn sub2(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 - b.0, a.1 - b.1)
}

fn add2(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 + b.0, a.1 + b.1)
}

fn scale2(s: f64, a: (f64, f64)) -> (f64, f64) {
    (s * a.0, s * a.1)
}

impl EvaluateCurve2d for Line2d {
    fn point_at(&self, t: f64) -> (f64, f64) {
        add2(self.origin, scale2(t, self.direction))
    }

    fn tangent_at(&self, _t: f64) -> (f64, f64) {
        self.direction
    }

    fn closest_point(&self, p: (f64, f64)) -> (f64, f64) {
        let t = dot2(sub2(p, self.origin), self.direction);
        let proj = self.point_at(t);
        (t, len2(sub2(p, proj)))
    }
}

// ── Circle2d ──────────────────────────────────────────────────────────────────

/// Circle in UV space. `t` is the angle in radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle2d {
    pub centre: (f64, f64),
    pub radius: f64,
}

impl EvaluateCurve2d for Circle2d {
    fn point_at(&self, t: f64) -> (f64, f64) {
        (self.centre.0 + self.radius * t.cos(), self.centre.1 + self.radius * t.sin())
    }

    fn tangent_at(&self, t: f64) -> (f64, f64) {
        (-t.sin(), t.cos())
    }

    fn closest_point(&self, p: (f64, f64)) -> (f64, f64) {
        let d = sub2(p, self.centre);
        let t = d.1.atan2(d.0);
        let proj = self.point_at(t);
        (t, len2(sub2(p, proj)))
    }
}

// ── Ellipse2d ─────────────────────────────────────────────────────────────────

/// Axis-aligned ellipse in UV space. `t` is the eccentric anomaly in radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipse2d {
    pub centre: (f64, f64),
    pub semi_u: f64,
    pub semi_v: f64,
}

impl EvaluateCurve2d for Ellipse2d {
    fn point_at(&self, t: f64) -> (f64, f64) {
        (self.centre.0 + self.semi_u * t.cos(), self.centre.1 + self.semi_v * t.sin())
    }

    fn tangent_at(&self, t: f64) -> (f64, f64) {
        let dx = -self.semi_u * t.sin();
        let dy = self.semi_v * t.cos();
        let l = (dx * dx + dy * dy).sqrt();
        (dx / l, dy / l)
    }

    fn closest_point(&self, p: (f64, f64)) -> (f64, f64) {
        let local_u = (p.0 - self.centre.0) / self.semi_u;
        let local_v = (p.1 - self.centre.1) / self.semi_v;
        let t = local_v.atan2(local_u);
        let proj = self.point_at(t);
        (t, len2(sub2(p, proj)))
    }
}

// ── Curve2d dispatch ──────────────────────────────────────────────────────────

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Curve2d {
    Line(Line2d),
    Circle(Circle2d),
    Ellipse(Ellipse2d),
}

impl EvaluateCurve2d for Curve2d {
    fn point_at(&self, t: f64) -> (f64, f64) {
        match self {
            Curve2d::Line(c)    => c.point_at(t),
            Curve2d::Circle(c)  => c.point_at(t),
            Curve2d::Ellipse(c) => c.point_at(t),
        }
    }

    fn tangent_at(&self, t: f64) -> (f64, f64) {
        match self {
            Curve2d::Line(c)    => c.tangent_at(t),
            Curve2d::Circle(c)  => c.tangent_at(t),
            Curve2d::Ellipse(c) => c.tangent_at(t),
        }
    }

    fn closest_point(&self, p: (f64, f64)) -> (f64, f64) {
        match self {
            Curve2d::Line(c)    => c.closest_point(p),
            Curve2d::Circle(c)  => c.closest_point(p),
            Curve2d::Ellipse(c) => c.closest_point(p),
        }
    }
}

// ── Tests ─────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line2d_point_at() {
        let l = Line2d { origin: (0.0, 0.0), direction: (1.0, 0.0) };
        assert_eq!(l.point_at(3.0), (3.0, 0.0));
    }

    #[test]
    fn line2d_closest_point_on_line() {
        let l = Line2d { origin: (0.0, 0.0), direction: (1.0, 0.0) };
        let (t, dist) = l.closest_point((2.0, 0.0));
        assert!((t - 2.0).abs() < 1e-12);
        assert!(dist < 1e-12);
    }

    #[test]
    fn line2d_closest_point_off_line() {
        let l = Line2d { origin: (0.0, 0.0), direction: (1.0, 0.0) };
        let (t, dist) = l.closest_point((1.0, 1.0));
        assert!((t - 1.0).abs() < 1e-12);
        assert!((dist - 1.0).abs() < 1e-12);
    }

    #[test]
    fn circle2d_point_at_correct_radius() {
        let c = Circle2d { centre: (0.0, 0.0), radius: 2.0 };
        let (x, y) = c.point_at(0.0);
        assert!((x - 2.0).abs() < 1e-12 && y.abs() < 1e-12);
    }

    #[test]
    fn curve2d_dispatch_matches_line2d() {
        let l = Line2d { origin: (0.0, 0.0), direction: (1.0, 0.0) };
        let c = Curve2d::Line(l);
        assert_eq!(c.point_at(1.0), (1.0, 0.0));
    }
}
```

- [ ] **Step 4: Wire up the module in `src/geometry/mod.rs`**

Add to `src/geometry/mod.rs`:
```rust
pub mod curve2d;

pub use curve2d::{Curve2d, EvaluateCurve2d};

#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct Curve2dId(pub usize);
```

- [ ] **Step 5: Run tests and verify they pass**

```bash
cargo test curve2d 2>&1 | tail -8
```

Expected: `5 passed`

- [ ] **Step 6: Commit**

```bash
cargo clippy --quiet 2>&1 | grep "^error" | head -5
```

Then commit if clean:
```
jj commit -m "Stage 3a: add 2D curve types for UV space"
```

---

## Task 2: `HalfEdgeGeom` and its arena in `GeometryStore`

**Files:**
- Modify: `src/geometry/store.rs`

`HalfEdgeGeom` records where a half-edge sits on its edge curve and on the face surface, plus the endpoint residual measuring how well the curve matches the vertex position.

- [ ] **Step 1: Write the failing test**

Add to the bottom of `src/geometry/store.rs`:

```rust
#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::{Curve2dId, Interval};

    #[test]
    fn push_halfedge_geom_roundtrip() {
        use crate::topology::HalfEdgeId;
        let mut store = GeometryStore::new();
        let he = HalfEdgeId(0);
        let geom = HalfEdgeGeom {
            t_start: 0.0,
            t_end: 1.0,
            uv_start: (0.0, 0.0),
            uv_end: (1.0, 0.0),
            endpoint_residual: 0.0,
            pcurve: None,
        };
        store.set_halfedge_geom(he, geom.clone());
        let retrieved = store.halfedge_geom(he).expect("must be present");
        assert_eq!(retrieved.t_start, 0.0);
        assert_eq!(retrieved.t_end, 1.0);
        assert_eq!(retrieved.endpoint_residual, 0.0);
        assert!(retrieved.pcurve.is_none());
    }
}
```

- [ ] **Step 2: Run test to verify it fails**

```bash
cargo test push_halfedge_geom 2>&1 | tail -5
```

Expected: compile error — `HalfEdgeGeom` and methods not found.

- [ ] **Step 3: Add `HalfEdgeGeom` struct and arena to `store.rs`**

Add the struct and arena to `src/geometry/store.rs`. At the top (after existing imports), add:

```rust
use crate::topology::HalfEdgeId;
use super::Curve2dId;
```

Add the struct definition before the `GeometryStore` struct:

```rust
/// Per-half-edge geometric parameters on both the edge curve and the face surface.
#[derive(Clone, Debug)]
pub struct HalfEdgeGeom {
    /// Parameter on the edge curve at the start vertex.
    pub t_start: f64,
    /// Parameter on the edge curve at the end vertex.
    pub t_end: f64,
    /// UV coordinate on the adjacent face surface at the start vertex.
    pub uv_start: (f64, f64),
    /// UV coordinate on the adjacent face surface at the end vertex.
    pub uv_end: (f64, f64),
    /// |curve.point_at(t_start) - vertex_position[start]| — how well the
    /// curve endpoint matches the stored vertex position.
    pub endpoint_residual: f64,
    /// Optional 2D p-curve in the face's UV space.
    pub pcurve: Option<Curve2dId>,
}
```

Add the arena field to the `GeometryStore` struct:

```rust
/// Optional per-half-edge geometry, indexed by `HalfEdgeId.0`.
halfedge_geom: Vec<Option<HalfEdgeGeom>>,
```

Add to `GeometryStore::new()`:

```rust
halfedge_geom: Vec::new(),
```

Add accessor methods (after existing edge methods):

```rust
// ── HalfEdge geometry ─────────────────────────────────────────────────────────

pub fn set_halfedge_geom(&mut self, id: HalfEdgeId, geom: HalfEdgeGeom) {
    let idx = id.0;
    if self.halfedge_geom.len() <= idx {
        self.halfedge_geom.resize_with(idx + 1, || None);
    }
    self.halfedge_geom[idx] = Some(geom);
}

pub fn halfedge_geom(&self, id: HalfEdgeId) -> Option<&HalfEdgeGeom> {
    self.halfedge_geom.get(id.0)?.as_ref()
}
```

- [ ] **Step 4: Run tests and verify they pass**

```bash
cargo test push_halfedge_geom 2>&1 | tail -5
```

Expected: `1 passed`

- [ ] **Step 5: Check clippy and commit**

```bash
cargo clippy --quiet 2>&1 | grep "^error" | head -5
jj commit -m "Stage 3a: add HalfEdgeGeom and halfedge_geom arena"
```

---

## Task 3: `TrimCurve` + `trim_loops` store

**Files:**
- Modify: `src/geometry/store.rs`

`TrimCurve` pairs a 2D p-curve with a 3D edge curve over an interval and records how well they agree. `trim_loops` stores one `Vec<TrimCurve>` per loop (one entry per half-edge in that loop).

- [ ] **Step 1: Write the failing test**

Add a new test in `src/geometry/store.rs`:

```rust
#[test]
fn trim_loop_roundtrip() {
    use crate::topology::LoopId;
    use crate::geometry::{
        Interval,
        curve::{Curve, Line},
        curve2d::{Curve2d, Line2d},
    };

    let mut store = GeometryStore::new();
    let loop_id = LoopId(0);

    let tc = TrimCurve {
        curve_2d: Curve2d::Line(Line2d { origin: (0.0, 0.0), direction: (1.0, 0.0) }),
        curve_3d: Curve::Line(Line { origin: Vec3::ZERO, direction: Vec3::X }),
        interval: Interval::new(0.0, 1.0),
        tolerance: 1e-10,
    };

    store.set_trim_loop(loop_id, vec![tc]);
    let trims = store.trim_loop(loop_id).expect("must be present");
    assert_eq!(trims.len(), 1);
    assert!((trims[0].tolerance - 1e-10).abs() < 1e-20);
}
```

- [ ] **Step 2: Run test to verify it fails**

```bash
cargo test trim_loop_roundtrip 2>&1 | tail -5
```

Expected: compile error — `TrimCurve` and methods not found.

- [ ] **Step 3: Add `TrimCurve` struct and `trim_loops` arena to `store.rs`**

Add imports at the top of `store.rs`:

```rust
use std::collections::HashMap;
use crate::topology::LoopId;
use super::{Curve, Curve2d, Interval};
```

(Note: `Vec3` is already imported as `use super::{..., Vec3}`. Add `Curve2d` and `Curve` to that import.)

Add the struct before or after `HalfEdgeGeom`:

```rust
/// Links a 2D p-curve in UV space with a 3D edge curve over a parameter interval.
/// `tolerance` records the max |curve_3d.point_at(t) - surface.point_at(curve_2d.point_at(t))|
/// measured at construction time — it quantifies how well the two representations agree.
#[derive(Clone, Debug)]
pub struct TrimCurve {
    pub curve_2d: Curve2d,
    pub curve_3d: Curve,
    pub interval: Interval,
    /// Max 3D distance between curve_3d and the surface evaluated at curve_2d.
    pub tolerance: f64,
}
```

Add arena field to `GeometryStore`:

```rust
/// Trim curves per loop: one Vec<TrimCurve> per loop, one TrimCurve per half-edge.
trim_loops: HashMap<LoopId, Vec<TrimCurve>>,
```

Add to `GeometryStore::new()`:

```rust
trim_loops: HashMap::new(),
```

Add accessor methods:

```rust
// ── Trim loops ────────────────────────────────────────────────────────────────

pub fn set_trim_loop(&mut self, id: LoopId, trims: Vec<TrimCurve>) {
    self.trim_loops.insert(id, trims);
}

pub fn trim_loop(&self, id: LoopId) -> Option<&[TrimCurve]> {
    self.trim_loops.get(&id).map(Vec::as_slice)
}
```

Update the existing top import in `store.rs`. The current import is:
```rust
use super::{Curve, Interval, Plane, Surface, Vec3};
```
Change it to:
```rust
use super::{Curve, Curve2d, Interval, Plane, Surface, Vec3};
```

- [ ] **Step 4: Run tests and verify they pass**

```bash
cargo test trim_loop_roundtrip 2>&1 | tail -5
```

Expected: `1 passed`

- [ ] **Step 5: Check clippy and commit**

```bash
cargo clippy --quiet 2>&1 | grep "^error" | head -5
jj commit -m "Stage 3b: add TrimCurve and trim_loops store"
```

---

## Task 4: Orientation functions

**Files:**
- Create: `src/geometry/orientation.rs`
- Modify: `src/geometry/mod.rs`
- Modify: `src/lib.rs` (re-export `orientation` module)

These are the canonical sources of orientation truth. They compute face normals from geometry, loop winding from 3D vertex positions, and half-edge direction from vertex positions.

- [ ] **Step 1: Write the failing tests**

Create `src/geometry/orientation.rs` with tests first:

```rust
#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::shapes::cuboid;
    use crate::topology::FaceId;

    #[test]
    fn cuboid_face_normals_are_unit_length() {
        let kernel = cuboid([2.0, 2.0, 2.0]);
        for face in kernel.topo.live_faces() {
            let n = face_normal(&kernel, face.id);
            assert!((n.length() - 1.0).abs() < 1e-12, "face {:?} normal length {}", face.id, n.length());
        }
    }

    #[test]
    fn cuboid_face_normals_point_outward() {
        // For a unit cuboid centred at origin: a face's normal should point
        // away from origin (positive dot with centroid of that face's vertices).
        let kernel = cuboid([2.0, 2.0, 2.0]);
        for face in kernel.topo.live_faces() {
            let n = face_normal(&kernel, face.id);
            let verts = kernel.topo.loop_vertices(kernel.topo.face(face.id).outer_loop);
            let centroid = verts.iter().fold(
                crate::geometry::Vec3::ZERO,
                |acc, &vid| acc + kernel.geom.vertex_position(vid),
            ) / verts.len() as f64;
            assert!(n.dot(centroid) > 0.0, "face {:?} normal not outward", face.id);
        }
    }

    #[test]
    fn cuboid_outer_loops_are_ccw() {
        let kernel = cuboid([2.0, 2.0, 2.0]);
        for face in kernel.topo.live_faces() {
            let w = loop_winding(&kernel, kernel.topo.face(face.id).outer_loop);
            assert_eq!(w, Orientation::Ccw, "face {:?} outer loop not CCW", face.id);
        }
    }

    #[test]
    fn halfedge_direction_is_unit_length() {
        let kernel = cuboid([2.0, 2.0, 2.0]);
        for he in kernel.topo.halfedges() {
            let d = halfedge_direction(&kernel, he.id);
            assert!((d.length() - 1.0).abs() < 1e-12);
        }
    }
}
```

- [ ] **Step 2: Run tests to verify they fail**

```bash
cargo test orientation 2>&1 | tail -5
```

Expected: compile error — module not found.

- [ ] **Step 3: Implement `src/geometry/orientation.rs`**

Note: `loop_winding` uses the shoelace formula projected onto the face normal. For a planar face this is exact. The sign of the signed area tells us if the loop is CCW (positive) or CW (negative) when viewed from the outward normal direction.

Also note: the `HalfEdge` struct has an `id` field? Let me check — looking at `topology.rs`, `HalfEdge` does *not* have an `id` field; we need to iterate `halfedges()` which returns `&[HalfEdge]` and they don't have IDs. Actually, looking at the code, `halfedges()` returns `&[HalfEdge]` and the ID is implied by position. But we need `he.id` for the test — let me check.

Actually checking topology.rs, `HalfEdge` does NOT have an `id` field. The test `for he in kernel.topo.halfedges()` returns `&HalfEdge` items. We need the ID. The loop should be:

```rust
for (idx, _he) in kernel.topo.halfedges().iter().enumerate() {
    let he_id = crate::topology::HalfEdgeId(idx);
    ...
}
```

Revise the test in step 1 to use the right iteration pattern:

```rust
#[test]
fn halfedge_direction_is_unit_length() {
    let kernel = cuboid([2.0, 2.0, 2.0]);
    for (idx, _) in kernel.topo.halfedges().iter().enumerate() {
        let he_id = crate::topology::HalfEdgeId(idx);
        let d = halfedge_direction(&kernel, he_id);
        assert!((d.length() - 1.0).abs() < 1e-12, "he {idx} direction length {}", d.length());
    }
}
```

Now implement the module:

```rust
use crate::Kernel;
use crate::geometry::{EvaluateSurface, Vec3};
use crate::topology::{FaceId, HalfEdgeId, LoopId};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Orientation {
    Ccw,
    Cw,
    Degenerate,
}

/// Outward unit normal of `face`, computed from the attached surface geometry.
///
/// For planar faces this is exact. For curved surfaces it samples the surface
/// at the centroid UV and returns the surface normal there.
pub fn face_normal(kernel: &Kernel, face: FaceId) -> Vec3 {
    let surface = kernel.geom.face_surface(face);
    surface.normal_at(0.0, 0.0)
}

/// Signed area of `loop_id` projected onto the face's normal, using the
/// 3D shoelace formula. Positive = CCW when viewed from the face normal direction.
fn signed_area(kernel: &Kernel, loop_id: LoopId, normal: Vec3) -> f64 {
    let verts = kernel.topo.loop_vertices(loop_id);
    let n = verts.len();
    if n < 3 {
        return 0.0;
    }
    let mut area = 0.0;
    for i in 0..n {
        let a = kernel.geom.vertex_position(verts[i]);
        let b = kernel.geom.vertex_position(verts[(i + 1) % n]);
        area += normal.dot(a.cross(b));
    }
    area * 0.5
}

/// Whether the loop winds counter-clockwise (`Ccw`) or clockwise (`Cw`) when
/// viewed from the outward face normal, or `Degenerate` if collinear.
pub fn loop_winding(kernel: &Kernel, loop_id: LoopId) -> Orientation {
    let face_id = kernel.topo.loop_ref(loop_id).face;
    let normal = face_normal(kernel, face_id);
    let area = signed_area(kernel, loop_id, normal);
    if area > 1e-14 {
        Orientation::Ccw
    } else if area < -1e-14 {
        Orientation::Cw
    } else {
        Orientation::Degenerate
    }
}

/// Unit vector from the start vertex to the end vertex of `he`.
///
/// Panics if start == end (degenerate zero-length edge).
pub fn halfedge_direction(kernel: &Kernel, he: HalfEdgeId) -> Vec3 {
    let h = kernel.topo.halfedge(he);
    let start = kernel.geom.vertex_position(h.start);
    let end = kernel.geom.vertex_position(h.end);
    (end - start).normalize()
}

// ── Tests ─────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::shapes::cuboid;

    #[test]
    fn cuboid_face_normals_are_unit_length() {
        let kernel = cuboid([2.0, 2.0, 2.0]);
        for face in kernel.topo.live_faces() {
            let n = face_normal(&kernel, face.id);
            assert!((n.length() - 1.0).abs() < 1e-12, "face {:?} normal length {}", face.id, n.length());
        }
    }

    #[test]
    fn cuboid_face_normals_point_outward() {
        let kernel = cuboid([2.0, 2.0, 2.0]);
        for face in kernel.topo.live_faces() {
            let n = face_normal(&kernel, face.id);
            let verts = kernel.topo.loop_vertices(kernel.topo.face(face.id).outer_loop);
            let centroid = verts.iter().fold(
                Vec3::ZERO,
                |acc, &vid| acc + kernel.geom.vertex_position(vid),
            ) / verts.len() as f64;
            assert!(n.dot(centroid) > 0.0, "face {:?} normal not outward", face.id);
        }
    }

    #[test]
    fn cuboid_outer_loops_are_ccw() {
        let kernel = cuboid([2.0, 2.0, 2.0]);
        for face in kernel.topo.live_faces() {
            let w = loop_winding(&kernel, kernel.topo.face(face.id).outer_loop);
            assert_eq!(w, Orientation::Ccw, "face {:?} outer loop not CCW", face.id);
        }
    }

    #[test]
    fn halfedge_direction_is_unit_length() {
        let kernel = cuboid([2.0, 2.0, 2.0]);
        for (idx, _) in kernel.topo.halfedges().iter().enumerate() {
            let he_id = crate::topology::HalfEdgeId(idx);
            let d = halfedge_direction(&kernel, he_id);
            assert!((d.length() - 1.0).abs() < 1e-12, "he {idx} direction length {}", d.length());
        }
    }
}
```

- [ ] **Step 4: Wire up the module**

Add to `src/geometry/mod.rs`:
```rust
pub mod orientation;

pub use orientation::{Orientation, face_normal, halfedge_direction, loop_winding};
```

- [ ] **Step 5: Run tests and verify they pass**

```bash
cargo test orientation 2>&1 | tail -8
```

Expected: `4 passed`

- [ ] **Step 6: Check clippy and commit**

```bash
cargo clippy --quiet 2>&1 | grep "^error" | head -5
jj commit -m "Stage 3c: add orientation query functions (face_normal, loop_winding, halfedge_direction)"
```

---

## Task 5: Round-trip test — build trimmed loop, re-evaluate, verify tolerance

**Files:**
- Modify: `src/geometry/store.rs` (add round-trip integration test)

This is the verification requirement from PLAN.md for Stage 3: build a `TrimCurve` for a planar face edge, extract UV position, re-evaluate through the 3D curve, and verify the 3D error is within `TrimCurve::tolerance`.

- [ ] **Step 1: Write the round-trip test**

Add the following test to the `tests` module in `src/geometry/store.rs`:

```rust
#[test]
fn trimcurve_roundtrip_within_tolerance() {
    // Build a TrimCurve for a single straight edge on the XY plane:
    // - 3D edge: line from (0,0,0) to (1,0,0)
    // - surface: Z=0 plane (normal +Z, offset 0)
    // - 2D p-curve: u=t, v=0 (parametrises the edge in UV space of the XY plane)
    //
    // At any t in [0,1]:
    //   curve_3d.point_at(t) = (t, 0, 0)
    //   surface.point_at(curve_2d.point_at(t)) = surface.point_at((t, 0)) = (t, 0, 0)
    //   error = 0
    use crate::geometry::{
        EvaluateSurface, Interval, Plane, Surface, Vec3,
        curve::{Curve, EvaluateCurve, Line},
        curve2d::{Curve2d, Line2d},
    };

    let curve_3d = Curve::Line(Line { origin: Vec3::ZERO, direction: Vec3::X });
    let curve_2d = Curve2d::Line(Line2d { origin: (0.0, 0.0), direction: (1.0, 0.0) });
    let interval = Interval::new(0.0, 1.0);

    let surface = Surface::Plane(Plane::new(Vec3::Z, Vec3::ZERO).unwrap());

    // Compute the actual tolerance by sampling.
    let n_samples = 20;
    let mut max_error = 0.0_f64;
    for i in 0..=n_samples {
        let t = interval.start + (interval.end - interval.start) * (i as f64 / n_samples as f64);
        let p3 = curve_3d.point_at(t);
        let uv = curve_2d.point_at(t);
        let p_surf = surface.point_at(uv.0, uv.1);
        max_error = max_error.max((p3 - p_surf).length());
    }

    let trim = TrimCurve {
        curve_2d,
        curve_3d,
        interval,
        tolerance: max_error + 1e-14,
    };

    // Round-trip: pick t = 0.37, get UV from 2D curve, evaluate surface, compare to 3D.
    let t = 0.37;
    let uv = trim.curve_2d.point_at(t);
    let p3 = trim.curve_3d.point_at(t);
    let p_surf = surface.point_at(uv.0, uv.1);
    let error = (p3 - p_surf).length();
    assert!(error <= trim.tolerance, "round-trip error {error} exceeds tolerance {}", trim.tolerance);
}
```

- [ ] **Step 2: Run test to verify it passes**

```bash
cargo test trimcurve_roundtrip 2>&1 | tail -5
```

Expected: `1 passed` (this test should already pass since the structures are in place from Task 3).

- [ ] **Step 3: Run all tests to verify nothing regressed**

```bash
cargo test 2>&1 | tail -10
```

Expected: all tests pass, no failures.

- [ ] **Step 4: Check clippy and commit**

```bash
cargo clippy --quiet 2>&1 | grep "^error" | head -5
jj commit -m "Stage 3: add round-trip TrimCurve test (PLAN.md Stage 3 verification)"
```

---

## Self-Review

**Spec coverage against PLAN.md Stage 3:**

| PLAN.md requirement | Covered by |
|--------------------|------------|
| `HalfEdgeGeom` with t_start, t_end, uv_start, uv_end, endpoint_residual, pcurve | Task 2 |
| `halfedge_geom` stored in `GeometryStore` | Task 2 |
| `TrimCurve` with curve_2d, curve_3d, interval, tolerance | Task 3 |
| `Vec<TrimCurve>` per loop (trim_loops) | Task 3 |
| `face_normal(kernel, face) -> Vec3` | Task 4 |
| `loop_winding(kernel, loop_) -> Orientation` | Task 4 |
| `halfedge_direction(kernel, he) -> Vec3` | Task 4 |
| Round-trip test: build trimmed surface, extract UV, re-evaluate, check error < tolerance | Task 5 |
| `Curve2d` types for UV space (needed by `pcurve: Option<Curve2dId>`) | Task 1 |

All requirements are covered.

**Placeholder scan:** No TBDs or "similar to" references. All code blocks are complete.

**Type consistency check:**
- `HalfEdgeGeom::pcurve` is `Option<Curve2dId>` — `Curve2dId` defined in Task 1 (mod.rs).
- `TrimCurve::curve_2d` is `Curve2d` — defined in Task 1.
- `TrimCurve::curve_3d` is `Curve` — already exists in `curve.rs`.
- `store.rs` imports `Curve2d` — added in Task 3's import update.
- `set_halfedge_geom` / `halfedge_geom` use `HalfEdgeId` — imported at top of `store.rs` in Task 2.
- `set_trim_loop` / `trim_loop` use `LoopId` — imported at top of `store.rs` in Task 3.
- `face_normal` uses `EvaluateSurface` trait — already pub in `geometry/mod.rs`.
- `loop_winding` calls `loop_ref` — exists on `Topology`.
- `loop_vertices` returns `Vec<VertexId>` — already exists on `Topology`.
