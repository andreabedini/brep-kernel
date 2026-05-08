use glam::DVec3;

use crate::Kernel;
use crate::geometry::EvaluateSurface;
use crate::topology::{FaceId, HalfEdgeId, LoopId};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Orientation {
    Ccw,
    Cw,
    Degenerate,
}

/// Outward unit normal of `face` from the attached surface geometry, evaluated at UV (0, 0).
///
/// For planar surfaces the normal is constant and this is exact. For curved surfaces
/// this returns the normal at the surface's parameter origin, which may not represent
/// the face's average normal.
pub fn face_normal(kernel: &Kernel, face: FaceId) -> DVec3 {
    kernel.geom.face_surface(face).normal_at(0.0, 0.0)
}

fn signed_area(kernel: &Kernel, loop_id: LoopId, normal: DVec3) -> f64 {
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
pub fn halfedge_direction(kernel: &Kernel, he: HalfEdgeId) -> DVec3 {
    let h = kernel.topo.halfedge(he);
    let start = kernel.geom.vertex_position(h.start);
    let end = kernel.geom.vertex_position(h.end);
    (end - start).normalize()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::shapes::cuboid;

    #[test]
    fn cuboid_face_normals_are_unit_length() {
        let kernel = cuboid([2.0, 2.0, 2.0]);
        for face in kernel.topo.live_faces() {
            let n = face_normal(&kernel, face.id);
            assert!(
                (n.length() - 1.0).abs() < 1e-12,
                "face {:?} normal length {}",
                face.id,
                n.length()
            );
        }
    }

    #[test]
    fn cuboid_face_normals_point_outward() {
        let kernel = cuboid([2.0, 2.0, 2.0]);
        for face in kernel.topo.live_faces() {
            let n = face_normal(&kernel, face.id);
            let verts = kernel
                .topo
                .loop_vertices(kernel.topo.face(face.id).outer_loop);
            let centroid = verts.iter().fold(DVec3::ZERO, |acc, &vid| {
                acc + kernel.geom.vertex_position(vid)
            }) / verts.len() as f64;
            assert!(
                n.dot(centroid) > 0.0,
                "face {:?} normal not outward",
                face.id
            );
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
            assert!(
                (d.length() - 1.0).abs() < 1e-12,
                "he {idx} direction length {}",
                d.length()
            );
        }
    }
}
