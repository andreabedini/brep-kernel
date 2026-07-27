//! Output normalization: merge coplanar faces, dissolve collinear vertices,
//! collapse short edges. Used to clean boolean results.
use std::collections::HashSet;

use crate::geometry::curve::{Curve, EvaluateCurve, Line};
use crate::geometry::{Interval, Plane};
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
    /// Merge coplanar adjacent faces, collapse short edges, then dissolve collinear
    /// valence-2 vertices. Each sub-pass runs to its own fixpoint; the three are
    /// sequenced once (sufficient for convex boolean output, which has no
    /// merge→dissolve→merge cascades).
    ///
    /// No whole-kernel `validate_kernel` assertion is made here on purpose: `boolean()`
    /// runs `normalize` on every result including the convex *union*, which is not yet
    /// watertight (see PLAN.md §5c) — `normalize` must pass such input through, not
    /// panic on it. The mutating passes only run when the input topology is already a
    /// valid manifold (the `kef`/`dissolve_vertex` operators assume that and assert it
    /// in debug builds); otherwise the input is passed through unchanged.
    pub fn normalize(&mut self, tol: &Tolerance) -> NormalizationReport {
        // The mutating passes rewire topology through `kef` / `dissolve_vertex`,
        // which assume a valid manifold and assert topology validity in debug
        // builds. `boolean()` runs `normalize` on every result, including the
        // convex union and other degenerate cases that are not yet watertight
        // (non-manifold `OpenEdge`; see PLAN.md §5c). Cleaning such input is out
        // of Stage-5 scope and would hand the operators topology they cannot
        // safely rewire — so pass invalid input through untouched, recomputing
        // only the (read-only) residual-tolerance distribution.
        let (faces_merged, edges_collapsed, vertices_dissolved) =
            if crate::validate::validate_topology(&self.topo).is_ok() {
                let faces_merged = self.merge_coplanar_faces(tol);
                let edges_collapsed = self.collapse_short_edges(tol);
                let vertices_dissolved = self.dissolve_collinear_vertices(tol);
                (faces_merged, edges_collapsed, vertices_dissolved)
            } else {
                (0, 0, 0)
            };
        let mut report = NormalizationReport {
            faces_merged,
            edges_collapsed,
            vertices_dissolved,
            ..Default::default()
        };
        self.recompute_tolerance_distribution(&mut report);
        report
    }

    /// Merge every pair of coplanar faces sharing an edge, to a fixpoint.
    /// Returns the number of `kef` merges performed.
    fn merge_coplanar_faces(&mut self, tol: &Tolerance) -> usize {
        let mut merged = 0;
        // Edges whose `kef` failed are recorded so the scan moves past them
        // instead of re-selecting the same edge forever.
        let mut skip: HashSet<EdgeId> = HashSet::new();
        loop {
            let candidate = self.topo.live_edges().find_map(|e| {
                if skip.contains(&e.id) {
                    return None;
                }
                let [h0, h1] = e.halfedges;
                let f0 = self.topo.halfedge(h0).face;
                let f1 = self.topo.halfedge(h1).face;
                // Skip boundary edges (one side unassigned) and self-edges.
                if f0 == f1 || f0.0 == usize::MAX || f1.0 == usize::MAX {
                    return None;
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
                        skip.insert(edge); // defensive: skip and continue
                    }
                }
                None => break,
            }
        }
        merged
    }

    /// Collapse edges shorter than `tol.edge_collapse` by dissolving a valence-2
    /// endpoint (which removes the short edge). Edges whose endpoints are both
    /// higher-valence are left in place. Returns the count collapsed.
    fn collapse_short_edges(&mut self, tol: &Tolerance) -> usize {
        let mut collapsed = 0;
        // Short edges we can't collapse (no valence-2 endpoint, or the dissolve
        // would be degenerate) are skipped so the scan reaches the others.
        let mut skip: HashSet<EdgeId> = HashSet::new();
        loop {
            let short = self.topo.live_edges().find_map(|e| {
                if skip.contains(&e.id) {
                    return None;
                }
                let [a, b] = e.vertices;
                let len = (self.geom.vertex_position(a) - self.geom.vertex_position(b)).length();
                if len < tol.edge_collapse {
                    Some((e.id, a, b))
                } else {
                    None
                }
            });
            let Some((eid, a, b)) = short else { break };
            let target = if self.topo.vertex_valence(a) == 2 {
                Some(a)
            } else if self.topo.vertex_valence(b) == 2 {
                Some(b)
            } else {
                None
            };
            match target {
                Some(v) => match self.topo.dissolve_vertex(v) {
                    Ok(removed) => {
                        self.fix_edge_geometry_after_dissolve(v, removed);
                        collapsed += 1;
                    }
                    Err(_) => {
                        skip.insert(eid); // would be degenerate; leave it, try others
                    }
                },
                None => {
                    skip.insert(eid); // no safe collapse available; try others
                }
            }
        }
        collapsed
    }

    /// Dissolve every valence-2 vertex whose two edges are collinear, to a fixpoint.
    /// Returns the number of vertices dissolved.
    fn dissolve_collinear_vertices(&mut self, tol: &Tolerance) -> usize {
        let mut dissolved = 0;
        // Collinear vertices whose dissolve would be degenerate are skipped so the
        // scan reaches the remaining candidates instead of re-selecting this one.
        let mut skip: HashSet<VertexId> = HashSet::new();
        loop {
            let candidate = self.topo.live_vertices().map(|v| v.id).find(|&v| {
                !skip.contains(&v)
                    && self.topo.vertex_valence(v) == 2
                    && self.vertex_is_collinear(v, tol)
            });
            match candidate {
                Some(v) => {
                    match self.topo.dissolve_vertex(v) {
                        Ok(removed) => {
                            self.fix_edge_geometry_after_dissolve(v, removed);
                            dissolved += 1;
                        }
                        // Degenerate (would make a <3 loop) — skip it, try others.
                        Err(_) => {
                            skip.insert(v);
                        }
                    }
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

    /// After dissolving a vertex, recompute every live edge's line curve and gap
    /// (cheap for the small models Stage 5 produces; correctness over speed).
    fn fix_edge_geometry_after_dissolve(&mut self, _v: VertexId, _removed: EdgeId) {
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

    fn recompute_tolerance_distribution(&self, report: &mut NormalizationReport) {
        let mut max_gap = 0.0_f64;
        for e in self.topo.live_edges() {
            if e.id.0 < self.geom.edge_gaps.len() {
                max_gap = max_gap.max(self.geom.edge_gaps[e.id.0]);
            }
        }
        let mut max_dev = 0.0_f64;
        for f in self.topo.live_faces() {
            let plane = self.geom.face_plane(f.id);
            let loop_id = self.topo.face(f.id).outer_loop;
            for vid in self.topo.loop_vertices(loop_id) {
                max_dev =
                    max_dev.max(plane.signed_distance(self.geom.vertex_position(vid)).abs());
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::curve::Line;
    use crate::tolerance::Tolerance;
    use crate::validate::validate_kernel;
    use glam::DVec3;

    /// Hand-built closed manifold: a box from (0,0,0) to (2,1,1) whose front face
    /// (y=0) is pre-split into two coplanar quads at x=1. The split points lie on
    /// the bottom-front and top-front edges, so the bottom and top faces are
    /// 5-gons routing through them.
    ///
    /// `normalize` must merge the two coplanar front halves (removing the shared
    /// edge 8-9) and then dissolve the resulting valence-2 collinear vertices 8
    /// and 9, restoring a clean 6-face box.
    fn presplit_box_fixture() -> Kernel {
        presplit_box_fixture_with_m0(DVec3::new(1.0, 0.0, 0.0))
    }

    /// Variant where the bottom-front split point (vertex 8) sits near corner 0
    /// at (0.005, 0, 0), so edge 0-8 is short (length 0.005) but still collinear
    /// on the bottom-front edge line — the fixture stays a valid closed manifold.
    fn presplit_box_fixture_short_edge() -> Kernel {
        presplit_box_fixture_with_m0(DVec3::new(0.005, 0.0, 0.0))
    }

    fn presplit_box_fixture_with_m0(m0: DVec3) -> Kernel {
        let mut k = Kernel::new();
        let shell = k.topo.add_shell();

        // 10 vertices, pushed in index order.
        let positions = [
            DVec3::new(0.0, 0.0, 0.0), // 0 bottom corners (z=0)
            DVec3::new(2.0, 0.0, 0.0), // 1
            DVec3::new(2.0, 1.0, 0.0), // 2
            DVec3::new(0.0, 1.0, 0.0), // 3
            DVec3::new(0.0, 0.0, 1.0), // 4 top corners (z=1)
            DVec3::new(2.0, 0.0, 1.0), // 5
            DVec3::new(2.0, 1.0, 1.0), // 6
            DVec3::new(0.0, 1.0, 1.0), // 7
            m0,                        // 8 point on bottom-front edge 0-1
            DVec3::new(1.0, 0.0, 1.0), // 9 midpoint of top-front edge 4-5
        ];
        let v: Vec<_> = positions.iter().map(|_| k.topo.add_vertex()).collect();
        for &pos in &positions {
            k.geom.push_vertex_position(pos);
        }

        // Faces, outward-CCW. Push each face plane immediately after add_face.
        let face_cycles: [&[usize]; 7] = [
            &[0, 3, 2, 1, 8], // bottom (z=0, -Z); 1->8->0 collinear
            &[5, 6, 7, 4, 9], // top    (z=1, +Z); 4->9->5 collinear (rotated so first 3 non-collinear)
            &[0, 8, 9, 4],    // front-left  (y=0, -Y)
            &[8, 1, 5, 9],    // front-right (y=0, -Y)
            &[2, 3, 7, 6],    // back   (y=1, +Y)
            &[0, 4, 7, 3],    // left   (x=0, -X)
            &[1, 2, 6, 5],    // right  (x=2, +X)
        ];

        for cycle_indices in face_cycles {
            let cycle: Vec<_> = cycle_indices.iter().map(|&i| v[i]).collect();
            k.topo.add_face(shell, &cycle);
            let p0 = positions[cycle_indices[0]];
            let p1 = positions[cycle_indices[1]];
            let p2 = positions[cycle_indices[2]];
            let plane =
                Plane::from_points(p0, p1, p2).expect("face vertices must be non-collinear");
            k.geom.push_face_plane(plane);
        }

        // Attach a Line curve + gap to every edge, in EdgeId order.
        for edge in k.topo.edges() {
            let p0 = positions[edge.vertices[0].0];
            let p1 = positions[edge.vertices[1].0];
            let line = Line::through(p0, p1).expect("box edges must be non-degenerate");
            let len = (p1 - p0).length();
            let interval = Interval::new(0.0, len);
            k.geom.push_edge_curve(Curve::Line(line), interval);
            let gap = (line.point_at(interval.start) - p0).length();
            k.geom.push_edge_gap(gap);
        }

        k
    }

    /// True if `mid` lies on the straight segment from `a` to `b` (the two
    /// directions out of `mid` toward `a` and `b` are opposite within tolerance).
    fn collinear_through(k: &Kernel, mid: VertexId, a: VertexId, b: VertexId, tol: &Tolerance) -> bool {
        let p = k.geom.vertex_position(mid);
        let da = (k.geom.vertex_position(a) - p).normalize_or_zero();
        let db = (k.geom.vertex_position(b) - p).normalize_or_zero();
        (1.0 + da.dot(db)).abs() <= tol.coplanar_normal
    }

    #[test]
    fn normalize_cleans_presplit_box() {
        let tol = Tolerance::default();
        let mut k = presplit_box_fixture();

        // Fixture sanity: a valid closed solid with one extra (split) front face.
        validate_kernel(&k, &tol).expect("fixture is a valid closed solid");
        assert_eq!(
            k.topo.live_faces().count(),
            7,
            "box 6 faces + 1 split front = 7"
        );

        // The split vertices 8 and 9 are valence-3 in the pre-merge fixture
        // (each touches the shared edge 8-9 plus its two straight-edge
        // neighbours). They become valence-2 only after the coplanar-merge pass
        // removes edge 8-9. So here we verify the *geometric* precondition that
        // makes the later dissolve fire: vertex 8 lies exactly on the straight
        // bottom-front edge 0-1, and vertex 9 on the top-front edge 4-5.
        let v8 = VertexId(8);
        let v9 = VertexId(9);
        assert_eq!(k.topo.vertex_valence(v8), 3, "split vertex is valence-3 pre-merge");
        assert!(
            collinear_through(&k, v8, VertexId(0), VertexId(1), &tol),
            "split vertex 8 must lie on the straight bottom-front edge 0-1"
        );
        assert!(
            collinear_through(&k, v9, VertexId(4), VertexId(5), &tol),
            "split vertex 9 must lie on the straight top-front edge 4-5"
        );

        let report = k.normalize(&tol);

        assert!(
            report.faces_merged >= 1,
            "the two coplanar front halves should merge (got {})",
            report.faces_merged
        );
        assert!(
            report.vertices_dissolved >= 1,
            "the collinear split vertices should dissolve (got {})",
            report.vertices_dissolved
        );
        validate_kernel(&k, &tol).expect("normalized result valid");
        assert_eq!(
            k.topo.live_faces().count(),
            6,
            "normalization restores a clean 6-face box"
        );
    }

    #[test]
    fn normalize_collapses_short_edge() {
        // edge_collapse 0.01 so the 0.005-long edge 0-8 is "short"; vertex_merge
        // tiny so the fixture's distinct vertices are never merged.
        let tol = Tolerance {
            vertex_merge: 1e-9,
            edge_collapse: 0.01,
            surface_distance: 1e-6,
            coplanar_normal: 1e-6,
        };
        let mut k = presplit_box_fixture_short_edge();
        validate_kernel(&k, &tol).expect("fixture is a valid closed solid");

        let report = k.normalize(&tol);

        assert!(report.faces_merged >= 1, "front halves merge (got {})", report.faces_merged);
        assert!(
            report.edges_collapsed >= 1,
            "the 0.005-long edge should be collapsed (got {})",
            report.edges_collapsed
        );
        validate_kernel(&k, &tol).expect("normalized result valid");
        assert_eq!(k.topo.live_faces().count(), 6, "back to a clean box");
    }
}
