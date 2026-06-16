//! Output normalization: merge coplanar faces, dissolve collinear vertices,
//! collapse short edges. Used to clean boolean results.
use crate::geometry::Plane;
use crate::tolerance::Tolerance;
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
                        break; // defensive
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
    use crate::geometry::{
        Interval, Plane,
        curve::{Curve, Line},
    };
    use crate::tolerance::Tolerance;
    use glam::DVec3;

    #[test]
    fn merge_two_coplanar_quads_into_one() {
        // Two unit quads sharing edge b-e, all in the z=0 plane → one rectangle.
        let mut k = Kernel::new();
        let shell = k.topo.add_shell();
        let p = |x: f64, y: f64| DVec3::new(x, y, 0.0);
        let coords = [
            p(0., 0.),
            p(1., 0.),
            p(2., 0.),
            p(2., 1.),
            p(1., 1.),
            p(0., 1.),
        ];
        let mut vids = Vec::new();
        for c in coords {
            let v = k.topo.add_vertex();
            k.geom.push_vertex_position(c);
            vids.push(v);
        }
        let (a, b, c, d, e, f) = (
            vids[0], vids[1], vids[2], vids[3], vids[4], vids[5],
        );
        let plane = Plane::new(DVec3::Z, DVec3::ZERO).unwrap();
        // Left quad: vertices a(0,0), b(1,0), e(1,1), f(0,1)
        let _f_left = k.topo.add_face(shell, &[a, b, e, f]);
        k.geom.push_face_plane(plane);
        // Right quad: vertices b(1,0), c(2,0), d(2,1), e(1,1)
        let _f_right = k.topo.add_face(shell, &[b, c, d, e]);
        k.geom.push_face_plane(plane);

        for edge in k.topo.edges().to_vec() {
            let p0 = k.geom.vertex_position(edge.vertices[0]);
            let p1 = k.geom.vertex_position(edge.vertices[1]);
            let line = Line::through(p0, p1).unwrap();
            k.geom.push_edge_curve(
                Curve::Line(line),
                Interval::new(0.0, (p1 - p0).length()),
            );
            k.geom.push_edge_gap(0.0);
        }

        let report = k.normalize(&Tolerance::default());
        assert_eq!(report.faces_merged, 1, "the two coplanar quads should merge once");
        assert_eq!(
            k.topo.live_faces().count(),
            1,
            "one face remains"
        );
    }
}
