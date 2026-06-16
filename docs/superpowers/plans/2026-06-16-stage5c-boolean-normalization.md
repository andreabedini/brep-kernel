# Stage 5c — Boolean Output Normalization Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Normalize convex-boolean output so it has no coplanar adjacent faces, no valence-2 collinear vertices, and no edges shorter than `tol.edge_collapse`.

**Architecture:** A new `Kernel::normalize(&mut self, &Tolerance) -> NormalizationReport` (in `src/normalize.rs`) runs three passes — coplanar-face merge (`kef`), collinear-vertex dissolve (new `dissolve_vertex` operator), short-edge collapse — to a fixpoint, then recomputes the tolerance distribution. `boolean()` calls it automatically and folds the report into `BooleanResult`.

**Tech Stack:** Rust, `glam::DVec3`, existing half-edge topology + `GeometryStore`. Version control is **jj** (colocated jj+git) — commit with `jj commit -m "..."`.

**Spec:** `docs/superpowers/specs/2026-06-16-stage5c-boolean-normalization-design.md`

---

## File Structure

- Modify `src/tolerance.rs` — add `coplanar_normal` field + default.
- Modify `src/geometry/store.rs` — add `set_edge_curve`, `set_edge_gap`.
- Modify `src/topology.rs` — add `dissolve_vertex` operator + `vertex_valence` helper.
- Create `src/normalize.rs` — `NormalizationReport` + `impl Kernel { normalize }`.
- Modify `src/lib.rs` — declare `mod normalize;`, re-export `NormalizationReport`.
- Modify `src/algorithms/boolean.rs` — call `normalize` in `boolean()`, add `normalization` field to `BooleanResult`.
- Modify `tests/tests.rs` — update boolean integration tests for normalized counts.

---

## Task 1: Add `coplanar_normal` tolerance field

**Files:**
- Modify: `src/tolerance.rs`

- [ ] **Step 1: Add the field and default**

In `src/tolerance.rs`, add `coplanar_normal` to the struct and `Default`:

```rust
#[allow(dead_code)]
pub struct Tolerance {
    pub vertex_merge: f64,
    pub edge_collapse: f64,
    pub surface_distance: f64,
    /// Max (1 - n1·n2) for two face normals to count as coplanar.
    pub coplanar_normal: f64,
}

impl Default for Tolerance {
    fn default() -> Self {
        Self {
            vertex_merge: 1e-6,
            edge_collapse: 1e-6,
            surface_distance: 1e-6,
            coplanar_normal: 1e-6,
        }
    }
}
```

- [ ] **Step 2: Build to find all constructor sites**

Run: `cargo build 2>&1 | rg "missing field|coplanar_normal"`
Expected: errors only at any `Tolerance { ... }` struct-literal sites (not `Tolerance::default()`). If none, the build passes.

- [ ] **Step 3: Fix any struct-literal sites**

For each reported `Tolerance { ... }` literal, add `coplanar_normal: 1e-6,`. (Most code uses `Tolerance::default()`, so there may be none.)

- [ ] **Step 4: Verify build**

Run: `cargo build`
Expected: success.

- [ ] **Step 5: Commit**

```bash
jj commit -m "Stage 5c: add coplanar_normal tolerance field"
```

---

## Task 2: Geometry-store setters for existing edges

**Files:**
- Modify: `src/geometry/store.rs`

- [ ] **Step 1: Add setters after `push_edge_gap`**

In `src/geometry/store.rs`, in `impl GeometryStore`, after `push_edge_gap` (around line 143):

```rust
    /// Replace the curve and interval attached to an existing edge.
    pub fn set_edge_curve(&mut self, id: EdgeId, curve: Curve, interval: Interval) {
        let curve_idx = self.curves.len();
        self.curves.push(curve);
        self.edge_curves[id.0] = (curve_idx, interval);
    }

    /// Replace the observed gap for an existing edge.
    pub fn set_edge_gap(&mut self, id: EdgeId, gap: f64) {
        self.edge_gaps[id.0] = gap;
    }
```

- [ ] **Step 2: Verify build**

Run: `cargo build`
Expected: success (functions are `pub`, may warn unused until Task 4 — that is fine).

- [ ] **Step 3: Commit**

```bash
jj commit -m "Stage 5c: add set_edge_curve/set_edge_gap to GeometryStore"
```

---

## Task 3: `dissolve_vertex` operator + `vertex_valence` helper

**Files:**
- Modify: `src/topology.rs`
- Test: `src/topology.rs` (inline `#[cfg(test)]` module) — follow the existing operator test style.

A valence-2 vertex `v` has exactly two incident edges. In half-edge terms there are exactly two live outgoing half-edges `o1, o2` from `v`. Their twins `t1 = twin(o1)`, `t2 = twin(o2)` are incoming. The two edges are `e1 = edge(o1)`, `e2 = edge(o2)`. Dissolving `v` keeps `e1`, retires `e2` and `v`, and re-links so the surviving edge spans the far endpoints.

Geometry of which edge survives: we keep the edge whose forward half-edge `o1` has `o1.next` leaving `v`'s neighborhood; concretely we keep `e1` and stretch its half-edges to the neighbors currently reached past `e2`.

- [ ] **Step 1: Write the failing test**

Add to the `#[cfg(test)]` module in `src/topology.rs`:

```rust
#[test]
fn dissolve_vertex_merges_collinear_edges() {
    // Build a single quad face, then split one edge so a valence-2 vertex exists.
    // Square v0..v3; we want a midpoint m on edge v0->v1.
    let mut topo = Topology::new();
    let shell = topo.add_shell();
    let v0 = topo.add_vertex();
    let m = topo.add_vertex();
    let v1 = topo.add_vertex();
    let v2 = topo.add_vertex();
    let v3 = topo.add_vertex();
    // Pentagon-as-quad: v0 -> m -> v1 -> v2 -> v3, with m collinear on v0..v1.
    let _f = topo.add_face(shell, &[v0, m, v1, v2, v3]);
    topo.validate().expect("setup valid");
    let chi_before = topo.euler_characteristic();

    let removed_edge = topo.dissolve_vertex(m).expect("dissolve valence-2 vertex");

    // m and one edge are now dead; the face is a clean quad.
    assert!(topo.is_dead_vertex(m), "m should be dead");
    assert!(topo.is_dead_edge(removed_edge), "merged edge should be dead");
    // dissolve is ΔV=-1, ΔE=-1, ΔF=0 → Euler characteristic is invariant.
    assert_eq!(topo.euler_characteristic(), chi_before, "dissolve preserves V-E+F");
    topo.validate().expect("topology valid after dissolve");
}

#[test]
fn dissolve_vertex_rejects_non_valence2() {
    let mut topo = Topology::new();
    let shell = topo.add_shell();
    let v0 = topo.add_vertex();
    let v1 = topo.add_vertex();
    let v2 = topo.add_vertex();
    let v3 = topo.add_vertex();
    topo.add_face(shell, &[v0, v1, v2, v3]);
    // A fresh, unreferenced vertex has valence 0, so dissolve_vertex must reject it.
    let lone = topo.add_vertex();
    assert!(topo.dissolve_vertex(lone).is_err(), "valence-0 vertex must error");
}
```

Note: `validate()` here refers to the existing topology validator entry point used by other operator tests. If the operator tests call `validate_topology(&topo)` instead, match that style. Check the existing `mev_kev_roundtrip` test for the exact call and mirror it.

- [ ] **Step 2: Run test to verify it fails**

Run: `cargo test dissolve_vertex 2>&1 | rg "error\\[|cannot find|FAILED|test result"`
Expected: compile error — `dissolve_vertex`, `is_dead_vertex`, `is_dead_edge` not found.

- [ ] **Step 3: Add dead-state query helpers (if missing)**

In `impl Topology`, add (skip any that already exist — grep first with `rg "fn is_dead_vertex|fn is_dead_edge" src/topology.rs`):

```rust
    pub fn is_dead_vertex(&self, v: VertexId) -> bool {
        self.dead_vertices.contains(&v)
    }

    pub fn is_dead_edge(&self, e: EdgeId) -> bool {
        self.dead_edges.contains(&e)
    }
```

- [ ] **Step 4: Implement `vertex_valence` and `dissolve_vertex`**

Add to `impl Topology` near the other Euler operators:

```rust
    /// Number of live outgoing half-edges from `v` (its edge valence in a manifold).
    pub fn vertex_valence(&self, v: VertexId) -> usize {
        if self.dead_vertices.contains(&v) {
            return 0;
        }
        self.halfedges
            .iter()
            .filter(|he| he.start == v && !self.dead_edges.contains(&he.edge))
            .count()
    }

    /// **dissolve_vertex** — merge the two edges meeting at a valence-2 vertex
    /// into a single edge, deleting the vertex.
    ///
    /// ΔV = -1, ΔE = -1, ΔF = 0. Errors unless `v` has exactly two incident edges.
    /// The caller is responsible for the geometric collinearity check; this operator
    /// only enforces the topological precondition.
    pub fn dissolve_vertex(&mut self, v: VertexId) -> Result<EdgeId, KernelError> {
        if self.vertex_valence(v) != 2 {
            return Err(KernelError::InvalidInput(
                "dissolve_vertex: vertex must have exactly two incident edges".to_string(),
            ));
        }

        // Naming (a manifold valence-2 vertex has exactly four half-edges):
        //   b  = an outgoing half-edge from v   (b.start == v, b.end == w)
        //   a  = b.prev                          (a.end == v,   a.start == u)  same loop/face as b
        //   ta = twin(a)  (ta.start == v, ta.end == u)   on the opposite loop/face
        //   tb = twin(b)  (tb.start == w, tb.end == v)   on the opposite loop/face
        // We KEEP edge e_a = edge(a) and stretch it to span u..w; we RETIRE
        // edge e_b = edge(b) and vertex v.
        let b = (0..self.halfedges.len())
            .map(HalfEdgeId)
            .find(|&h| self.halfedges[h.0].start == v && !self.dead_edges.contains(&self.halfedges[h.0].edge))
            .expect("valence-2 vertex has an outgoing half-edge");
        let a = self.halfedges[b.0].prev;
        let ta = self.halfedges[a.0].twin;
        let tb = self.halfedges[b.0].twin;

        let e_a = self.halfedges[a.0].edge;
        let e_b = self.halfedges[b.0].edge;
        debug_assert_ne!(e_a, e_b, "the two incident edges must be distinct");

        let u = self.halfedges[a.0].start; // far end on the kept side
        let w = self.halfedges[b.0].end;   // far end on the dropped side
        let b_next = self.halfedges[b.0].next;
        let tb_prev = self.halfedges[tb.0].prev;

        // Forward loop: a now goes u -> w, skipping v (was a -> b -> b_next).
        self.halfedges[a.0].end = w;
        self.halfedges[a.0].next = b_next;
        self.halfedges[b_next.0].prev = a;

        // Opposite loop: ta now goes w -> u (was tb -> ta), so ta.start = w.
        self.halfedges[ta.0].start = w;
        self.halfedges[ta.0].prev = tb_prev;
        self.halfedges[tb_prev.0].next = ta;

        // The surviving edge now connects u and w.
        self.edges[e_a.0].vertices = [u, w];

        // edge_lookup: drop every entry that referenced v; add the merged span.
        self.edge_lookup.retain(|&(p, q), _| p != v && q != v);
        self.edge_lookup.insert((u, w), e_a);
        self.edge_lookup.insert((w, u), e_a);

        // Repoint any loop that started at an absorbed half-edge (b or tb).
        for lp in self.loops.iter_mut() {
            if lp.first_halfedge == b {
                lp.first_halfedge = a;
            } else if lp.first_halfedge == tb {
                lp.first_halfedge = ta;
            }
        }

        self.dead_edges.insert(e_b);
        self.dead_vertices.insert(v);

        #[cfg(debug_assertions)]
        self.validate().expect("dissolve_vertex broke topology");

        Ok(e_b)
    }
```

**Implementation note for the engineer:** if `validate()` fails in Step 5, the debug assert names the broken invariant (`next.prev == self`, twin pairing, or loop closure). The likely culprit is the `a`/`b` orientation — confirm `a.end == v` and `b.start == v` hold after selection; if the half-edge whose `start == v` is not the one you expect, the loop you walk may be the opposite one (swap `a`/`b` handling). Do **not** patch fields outside this method.

- [ ] **Step 5: Run tests to verify they pass**

Run: `cargo test dissolve_vertex 2>&1 | rg "test result|panicked|assertion"`
Expected: both tests pass.

- [ ] **Step 6: Run the full suite (no regressions)**

Run: `cargo test 2>&1 | tail -5`
Expected: all previously-passing tests still pass.

- [ ] **Step 7: Commit**

```bash
jj commit -m "Stage 5c: add dissolve_vertex operator and vertex_valence"
```

---

## Task 4: `Kernel::normalize` — coplanar merge pass

**Files:**
- Create: `src/normalize.rs`
- Modify: `src/lib.rs`
- Test: `src/normalize.rs` (inline `#[cfg(test)]`)

- [ ] **Step 1: Create `src/normalize.rs` with the report and a merge-only `normalize`**

```rust
//! Output normalization: merge coplanar faces, dissolve collinear vertices,
//! collapse short edges. Used to clean boolean results.
use glam::DVec3;

use crate::geometry::{Interval, Plane};
use crate::geometry::curve::{Curve, EvaluateCurve, Line};
use crate::tolerance::Tolerance;
use crate::topology::{EdgeId, VertexId};
use crate::Kernel;

/// Summary of what `Kernel::normalize` changed and the residual tolerances.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NormalizationReport {
    pub faces_merged: usize,
    pub vertices_dissolved: usize,
    pub edges_collapsed: usize,
    pub max_gap: f64,
    pub max_face_deviation: f64,
}

impl Kernel {
    /// Merge coplanar adjacent faces, dissolve collinear valence-2 vertices, and
    /// collapse edges shorter than `tol.edge_collapse`. Runs to a fixpoint.
    pub fn normalize(&mut self, tol: &Tolerance) -> NormalizationReport {
        let mut report = NormalizationReport::default();
        report.faces_merged = self.merge_coplanar_faces(tol);
        self.recompute_tolerance_distribution(&mut report);
        report
    }

    /// Merge every pair of coplanar faces sharing an edge, to a fixpoint.
    /// Returns the number of `kef` merges performed.
    fn merge_coplanar_faces(&mut self, tol: &Tolerance) -> usize {
        let mut merged = 0;
        loop {
            let candidate = self.topo.live_edges().find_map(|e| {
                let [h0, h1] = e.halfedges;
                let f0 = self.topo.halfedge(h0).face;
                let f1 = self.topo.halfedge(h1).face;
                if f0 == f1 {
                    return None; // self-edge (e.g. seam); kef would reject
                }
                let p0 = self.geom.face_plane(f0);
                let p1 = self.geom.face_plane(f1);
                if planes_coplanar(p0, p1, tol) {
                    Some(e.id)
                } else {
                    None
                }
            });
            match candidate {
                Some(edge) => {
                    if self.topo.kef(edge).is_ok() {
                        merged += 1;
                    } else {
                        break; // defensive: shouldn't happen for f0 != f1
                    }
                }
                None => break,
            }
        }
        merged
    }

    fn recompute_tolerance_distribution(&self, report: &mut NormalizationReport) {
        let mut max_gap = 0.0_f64;
        for e in self.topo.live_edges() {
            max_gap = max_gap.max(self.geom.edge_gaps[e.id.0]);
        }
        let mut max_dev = 0.0_f64;
        for f in self.topo.live_faces() {
            let plane = self.geom.face_plane(f.id);
            let loop_id = self.topo.face(f.id).outer_loop;
            for &vid in &self.topo.loop_vertices(loop_id) {
                max_dev = max_dev.max(plane.signed_distance(self.geom.vertex_position(vid)).abs());
            }
        }
        report.max_gap = max_gap;
        report.max_face_deviation = max_dev;
    }
}

/// Two planes are coplanar when normals agree within `coplanar_normal` and
/// offsets within `surface_distance` (same orientation).
fn planes_coplanar(a: Plane, b: Plane, tol: &Tolerance) -> bool {
    (1.0 - a.normal.dot(b.normal)).abs() <= tol.coplanar_normal
        && (a.offset - b.offset).abs() <= tol.surface_distance
}
```

- [ ] **Step 2: Declare the module and re-export**

In `src/lib.rs`, add `pub mod normalize;` after `pub mod mesh;`, and below the `pub use error::KernelError;` line add:

```rust
pub use normalize::NormalizationReport;
```

- [ ] **Step 3: Write the failing coplanar-merge test**

Add to `src/normalize.rs`:

```rust
#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::shapes::cuboid;
    use crate::tolerance::Tolerance;

    #[test]
    fn merge_two_coplanar_quads_into_one() {
        // Two unit quads sharing edge v1-v2, all in the z=0 plane:
        //   left:  (0,0) (1,0) (1,1) (0,1)
        //   right: (1,0) (2,0) (2,1) (1,1)
        // After normalize they become a single 2x1 rectangle.
        let mut k = Kernel::new();
        let shell = k.topo.add_shell();
        let p = |x: f64, y: f64| DVec3::new(x, y, 0.0);
        let coords = [p(0.,0.), p(1.,0.), p(2.,0.), p(2.,1.), p(1.,1.), p(0.,1.)];
        let mut vids = Vec::new();
        for c in coords { let v = k.topo.add_vertex(); k.geom.push_vertex_position(c); vids.push(v); }
        let (a,b,c,d,e,f) = (vids[0],vids[1],vids[2],vids[3],vids[4],vids[5]);
        let plane = Plane::new(DVec3::Z, DVec3::ZERO).unwrap();
        let f_left = k.topo.add_face(shell, &[a, b, e, f]);
        k.geom.push_face_plane(plane);
        let _f_right = k.topo.add_face(shell, &[b, c, d, e]);
        k.geom.push_face_plane(plane);
        // Attach line curves + zero gaps so recompute works.
        for edge in k.topo.edges().to_vec() {
            let p0 = k.geom.vertex_position(edge.vertices[0]);
            let p1 = k.geom.vertex_position(edge.vertices[1]);
            let line = Line::through(p0, p1).unwrap();
            k.geom.push_edge_curve(Curve::Line(line), Interval::new(0.0, (p1 - p0).length()));
            k.geom.push_edge_gap(0.0);
        }
        let _ = (f_left,);

        let report = k.normalize(&Tolerance::default());
        assert_eq!(report.faces_merged, 1, "the two coplanar quads should merge once");
        assert_eq!(k.topo.live_faces().count(), 1, "one face remains");
    }
}
```

- [ ] **Step 4: Run to verify it passes**

Run: `cargo test merge_two_coplanar_quads 2>&1 | rg "test result|panicked"`
Expected: PASS. (If it fails to find shared edges, confirm `add_face` shares the `b-e` edge via `edge_lookup` — it should, since both faces traverse that vertex pair in opposite directions.)

- [ ] **Step 5: Commit**

```bash
jj commit -m "Stage 5c: Kernel::normalize with coplanar face merge"
```

---

## Task 5: Add collinear-vertex dissolve to `normalize`

**Files:**
- Modify: `src/normalize.rs`

After merging, the merged rectangle still carries the two valence-2 vertices where left/right edges met (e.g. the midpoints on the top and bottom edges). Dissolve them.

- [ ] **Step 1: Add a dissolve pass and call it from `normalize`**

In `src/normalize.rs`, add to `impl Kernel`:

```rust
    /// Dissolve every valence-2 vertex whose two edges are collinear, to a fixpoint.
    /// Returns the number of vertices dissolved.
    fn dissolve_collinear_vertices(&mut self, tol: &Tolerance) -> usize {
        let mut dissolved = 0;
        loop {
            let candidate = self
                .topo
                .live_vertices()
                .map(|v| v.id)
                .find(|&v| self.topo.vertex_valence(v) == 2 && self.vertex_is_collinear(v, tol));
            match candidate {
                Some(v) => {
                    let removed = self.topo.dissolve_vertex(v).expect("valence-2 dissolve");
                    self.fix_edge_geometry_after_dissolve(v, removed);
                    dissolved += 1;
                }
                None => break,
            }
        }
        dissolved
    }

    /// True if the two edges at valence-2 vertex `v` are collinear within tolerance.
    fn vertex_is_collinear(&self, v: VertexId, tol: &Tolerance) -> bool {
        let nbrs = self.topo.vertex_neighbors(v);
        if nbrs.len() != 2 {
            return false;
        }
        let p = self.geom.vertex_position(v);
        let a = (self.geom.vertex_position(nbrs[0]) - p).normalize_or_zero();
        let b = (self.geom.vertex_position(nbrs[1]) - p).normalize_or_zero();
        // Collinear through-vertex: the two directions are opposite (a ≈ -b).
        (1.0 + a.dot(b)).abs() <= tol.coplanar_normal
    }

    /// After dissolving `v`, recompute the surviving edge's line curve and gap.
    fn fix_edge_geometry_after_dissolve(&mut self, _v: VertexId, _removed: EdgeId) {
        // The surviving edge endpoints changed; recompute its curve/interval/gap.
        // We rebuild geometry for ALL live edges cheaply — correctness over speed
        // at this stage (convex booleans are small models).
        for edge in self.topo.live_edges().map(|e| e.id).collect::<Vec<_>>() {
            let [vs, ve] = self.topo.edge(edge).vertices;
            let p0 = self.geom.vertex_position(vs);
            let p1 = self.geom.vertex_position(ve);
            if let Some(line) = Line::through(p0, p1) {
                let len = (p1 - p0).length();
                self.geom.set_edge_curve(edge, Curve::Line(line), Interval::new(0.0, len));
                let gap = (line.point_at(0.0) - p0).length();
                self.geom.set_edge_gap(edge, gap);
            }
        }
    }
```

Then wire it into `normalize`, between merge and recompute:

```rust
    pub fn normalize(&mut self, tol: &Tolerance) -> NormalizationReport {
        let mut report = NormalizationReport::default();
        report.faces_merged = self.merge_coplanar_faces(tol);
        report.vertices_dissolved = self.dissolve_collinear_vertices(tol);
        self.recompute_tolerance_distribution(&mut report);
        report
    }
```

- [ ] **Step 2: Add `vertex_neighbors` to topology**

In `src/topology.rs`, in `impl Topology`:

```rust
    /// Distinct neighbor vertices reachable via one live edge from `v`.
    pub fn vertex_neighbors(&self, v: VertexId) -> Vec<VertexId> {
        let mut out = Vec::new();
        for he in self.halfedges.iter() {
            if he.start == v && !self.dead_edges.contains(&he.edge) && !out.contains(&he.end) {
                out.push(he.end);
            }
        }
        out
    }
```

- [ ] **Step 3: Extend the merge test to assert dissolve**

In the `merge_two_coplanar_quads_into_one` test, after the existing asserts add:

```rust
        assert!(report.vertices_dissolved >= 2, "the two shared-edge midpoints dissolve");
        let loop_id = k.topo.face(k.topo.live_faces().next().unwrap().id).outer_loop;
        assert_eq!(k.topo.loop_vertices(loop_id).len(), 4, "result is a clean rectangle");
```

- [ ] **Step 4: Run to verify it passes**

Run: `cargo test merge_two_coplanar_quads 2>&1 | rg "test result|panicked|assertion"`
Expected: PASS — `faces_merged == 1`, `vertices_dissolved >= 2`, final loop has 4 vertices.

- [ ] **Step 5: Run full suite**

Run: `cargo test 2>&1 | tail -5`
Expected: all pass.

- [ ] **Step 6: Commit**

```bash
jj commit -m "Stage 5c: dissolve collinear vertices in normalize"
```

---

## Task 6: Short-edge collapse pass

**Files:**
- Modify: `src/normalize.rs`

- [ ] **Step 1: Add collapse pass and wire it in**

In `src/normalize.rs`, add to `impl Kernel`:

```rust
    /// Collapse edges shorter than `tol.edge_collapse` where the configuration
    /// permits (one endpoint is a dissolvable valence-2 vertex). Returns the count.
    fn collapse_short_edges(&mut self, tol: &Tolerance) -> usize {
        let mut collapsed = 0;
        loop {
            let short = self.topo.live_edges().find_map(|e| {
                let [a, b] = e.vertices;
                let len = (self.geom.vertex_position(a) - self.geom.vertex_position(b)).length();
                if len < tol.edge_collapse { Some((e.id, a, b)) } else { None }
            });
            let Some((_edge, a, b)) = short else { break };
            // Dissolve whichever endpoint is valence-2 (removes this edge).
            let target = if self.topo.vertex_valence(a) == 2 {
                Some(a)
            } else if self.topo.vertex_valence(b) == 2 {
                Some(b)
            } else {
                None
            };
            match target {
                Some(v) => {
                    let removed = self.topo.dissolve_vertex(v).expect("collapse via dissolve");
                    self.fix_edge_geometry_after_dissolve(v, removed);
                    collapsed += 1;
                }
                None => break, // no safe collapse available; leave as-is
            }
        }
        collapsed
    }
```

Wire into `normalize` after dissolve:

```rust
        report.vertices_dissolved = self.dissolve_collinear_vertices(tol);
        report.edges_collapsed = self.collapse_short_edges(tol);
        self.recompute_tolerance_distribution(&mut report);
```

- [ ] **Step 2: Write a short-edge test**

Add to the `tests` module in `src/normalize.rs`:

```rust
    #[test]
    fn collapse_removes_tiny_edge() {
        // A pentagon with one near-zero-length edge between two otherwise-clean verts.
        let mut k = Kernel::new();
        let shell = k.topo.add_shell();
        let p = |x: f64, y: f64| DVec3::new(x, y, 0.0);
        // Square with an extra vertex 1e-9 away from a corner → a tiny edge.
        let coords = [p(0.,0.), p(1.,0.), p(1.0 + 1e-9, 0.0), p(1.,1.), p(0.,1.)];
        let mut vids = Vec::new();
        for c in coords { let v = k.topo.add_vertex(); k.geom.push_vertex_position(c); vids.push(v); }
        let plane = Plane::new(DVec3::Z, DVec3::ZERO).unwrap();
        k.topo.add_face(shell, &vids);
        k.geom.push_face_plane(plane);
        for edge in k.topo.edges().to_vec() {
            let p0 = k.geom.vertex_position(edge.vertices[0]);
            let p1 = k.geom.vertex_position(edge.vertices[1]);
            let line = Line::through(p0, p1).unwrap_or(Line { origin: p0, direction: DVec3::X });
            k.geom.push_edge_curve(Curve::Line(line), Interval::new(0.0, (p1 - p0).length()));
            k.geom.push_edge_gap(0.0);
        }
        let report = k.normalize(&Tolerance::default());
        assert!(report.edges_collapsed >= 1, "the 1e-9 edge collapses");
    }
```

- [ ] **Step 3: Run to verify**

Run: `cargo test collapse_removes_tiny_edge 2>&1 | rg "test result|panicked|assertion"`
Expected: PASS.

- [ ] **Step 4: Commit**

```bash
jj commit -m "Stage 5c: short-edge collapse pass in normalize"
```

---

## Task 7: Wire `normalize` into `boolean()` and `BooleanResult`

**Files:**
- Modify: `src/algorithms/boolean.rs`

- [ ] **Step 1: Add `normalization` to `BooleanResult`**

In `src/algorithms/boolean.rs`, update the struct:

```rust
pub struct BooleanResult {
    pub kernel: Kernel,
    pub face_origins: HashMap<FaceId, FaceOrigin>,
    pub max_gap: f64,
    pub max_face_deviation: f64,
    pub normalization: crate::normalize::NormalizationReport,
}
```

- [ ] **Step 2: Run `normalize` in `boolean()` and populate fields**

Replace the body of `boolean()` (after computing the plan + emptiness check) so it normalizes and reads tolerances from the report:

```rust
pub fn boolean(
    a: &Kernel,
    b: &Kernel,
    op: BoolOp,
    tol: &Tolerance,
) -> Result<BooleanResult, KernelError> {
    let plan = compute_boolean_plan(a, b, op, tol);
    if plan.faces.is_empty() {
        return Err(KernelError::InvalidInput(
            "boolean produced an empty result — bodies may not overlap (for intersection/subtract) or a body is degenerate".to_string(),
        ));
    }
    let mut result = apply_boolean_plan(&plan, tol);
    let report = result.kernel.normalize(tol);
    result.max_gap = report.max_gap;
    result.max_face_deviation = report.max_face_deviation;
    result.normalization = report;
    Ok(result)
}
```

- [ ] **Step 3: Initialize the new field in `apply_boolean_plan`**

In `apply_boolean_plan`, set `normalization: NormalizationReport::default()` in the returned `BooleanResult { ... }`. Add `use crate::normalize::NormalizationReport;` at the top of the function or module.

- [ ] **Step 4: Build**

Run: `cargo build 2>&1 | rg "error" || echo OK`
Expected: `OK`.

- [ ] **Step 5: Update boolean integration tests for normalized counts**

Run the boolean integration tests to see new V/E/F counts:

Run: `cargo test boolean_ 2>&1 | rg "test result|panicked|left|right"`

For each failing assertion in `tests/tests.rs` (e.g. expected face/edge counts), update the expected numbers to the normalized values shown in the failure output. Normalized union of two overlapping cubes has fewer faces than the un-normalized fragment count. Verify each new number is geometrically sensible (a clean union of two axis-aligned offset cubes is an L-shaped solid; count its faces by hand to confirm) before pasting it in.

- [ ] **Step 6: Run full suite**

Run: `cargo test 2>&1 | tail -5`
Expected: all pass.

- [ ] **Step 7: Commit**

```bash
jj commit -m "Stage 5c: run normalize in boolean() and report in BooleanResult"
```

---

## Task 8: Idempotence property test + final validation

**Files:**
- Modify: `tests/tests.rs`

- [ ] **Step 1: Write the idempotence + cleanliness integration test**

Add to `tests/tests.rs`:

```rust
#[test]
fn normalized_union_is_clean_and_idempotent() {
    use kernel::algorithms::boolean::{boolean, BoolOp};
    use kernel::geometry::shapes::cuboid;
    use kernel::tolerance::Tolerance;
    use kernel::validate::validate_kernel;

    let a = cuboid([1.0, 1.0, 1.0]);
    let mut b = cuboid([1.0, 1.0, 1.0]);
    for pos in b.geom.vertex_positions.iter_mut() {
        *pos += glam::DVec3::new(0.5, 0.0, 0.0);
    }
    let tol = Tolerance::default();
    let mut result = boolean(&a, &b, BoolOp::Union, &tol).expect("union");

    // Result validates as a whole.
    validate_kernel(&result.kernel, &tol).expect("normalized union validates");

    // No coplanar adjacent faces remain: a second normalize is a no-op.
    let second = result.kernel.normalize(&tol);
    assert_eq!(second.faces_merged, 0, "no coplanar faces remain");
    assert_eq!(second.vertices_dissolved, 0, "no collinear vertices remain");
    assert_eq!(second.edges_collapsed, 0, "no short edges remain");
}
```

Match the actual import paths to how existing tests in `tests/tests.rs` reference the crate (check whether they use `kernel::` or another crate name; mirror it). Confirm `cuboid` and `boolean`/`BoolOp` visibility — adjust `use` paths to the real ones.

- [ ] **Step 2: Run to verify it passes**

Run: `cargo test normalized_union_is_clean_and_idempotent 2>&1 | rg "test result|panicked|assertion"`
Expected: PASS.

- [ ] **Step 3: Run full suite + clippy**

Run: `cargo test 2>&1 | tail -5 && cargo clippy 2>&1 | rg "warning|error" | head`
Expected: all tests pass; no new clippy warnings in the touched files.

- [ ] **Step 4: Commit**

```bash
jj commit -m "Stage 5c: idempotence + clean-union integration test"
```

---

## Task 9: Documentation

**Files:**
- Modify: `PLAN.md`
- Modify: `CLAUDE.md`

- [ ] **Step 1: Mark Stage 5c done in PLAN.md**

In `PLAN.md`, under Stage 5c, add a short note that output normalization (coplanar merge, collinear-vertex dissolve, short-edge collapse) is implemented via `Kernel::normalize`, auto-run by `boolean()`.

- [ ] **Step 2: Note the new operator in CLAUDE.md**

In `CLAUDE.md`, in the mutation-discipline section listing operators (`mev`, `mef`, `kev`, `kef`, `kemr`, `mekr`), add `dissolve_vertex` to the list of named operators.

- [ ] **Step 3: Commit**

```bash
jj commit -m "Stage 5c: document normalize and dissolve_vertex"
```

---

## Self-Review Notes

- **Spec coverage:** Component 1 (coplanar merge) → Task 4; Component 2 (`dissolve_vertex` + collinear cleanup) → Tasks 3, 5; Component 3 (short-edge collapse) → Task 6; Component 4 (report + revalidate) → Tasks 4, 7, 8; Tolerance change → Task 1; geometry-store update → Tasks 2, 5; testing list → Tasks 3–8.
- **Known risk:** the `dissolve_vertex` half-edge relinking (Task 3, Step 4) is the hardest part and may need iteration against `validate()`. The debug assert localizes failures. If the consecutive-edge assumption proves too strict, the operator should locate the two outgoing half-edges by walking each adjacent loop rather than assuming `prev(o2) == o1`.
- **Out of scope (per spec):** non-convex booleans, gap-based degeneracy marking, sliver-face deletion beyond short-edge collapse.
