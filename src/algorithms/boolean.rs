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

/// Sutherland-Hodgman: clip `polygon` to the half-space where
/// `plane.signed_distance(p) <= tol` (the "inside" of the plane).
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

/// Clip `polygon` to the half-space where `plane.signed_distance(p) >= -tol`
/// (the "outside" of the plane).
pub(crate) fn clip_polygon_outside(polygon: &[Vec3], plane: Plane, tol: f64) -> Vec<Vec3> {
    let flipped = Plane { normal: -plane.normal, offset: -plane.offset };
    clip_polygon_inside(polygon, flipped, tol)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::{Plane, Vec3};

    #[test]
    fn clip_square_left_half() {
        let square = vec![
            Vec3::new(-1.0, -1.0, 0.0),
            Vec3::new( 1.0, -1.0, 0.0),
            Vec3::new( 1.0,  1.0, 0.0),
            Vec3::new(-1.0,  1.0, 0.0),
        ];
        // plane x=0, normal +X → signed_dist(p) = p.x; "inside" = x ≤ 0
        let plane = Plane::new(Vec3::X, Vec3::ZERO).unwrap();
        let clipped = clip_polygon_inside(&square, plane, 0.0);
        assert_eq!(clipped.len(), 4, "should be a quad");
        for p in &clipped {
            assert!(p.x <= 1e-10, "point {p:?} has x > 0");
        }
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
        // plane x=1 → inside = x ≤ 1 → all verts inside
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
        // plane x=1 → inside = x ≤ 1 → all verts are outside (x > 1)
        let plane = Plane::new(Vec3::X, Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let clipped = clip_polygon_inside(&tri, plane, 0.0);
        assert!(clipped.len() < 3, "fully outside should be clipped to nothing, got {} verts", clipped.len());
    }

    #[test]
    fn clip_outside_keeps_right_half() {
        let square = vec![
            Vec3::new(-1.0, -1.0, 0.0),
            Vec3::new( 1.0, -1.0, 0.0),
            Vec3::new( 1.0,  1.0, 0.0),
            Vec3::new(-1.0,  1.0, 0.0),
        ];
        // plane x=0, normal +X; outside = x ≥ 0
        let plane = Plane::new(Vec3::X, Vec3::ZERO).unwrap();
        let clipped = clip_polygon_outside(&square, plane, 0.0);
        assert_eq!(clipped.len(), 4, "right half should be a quad");
        for p in &clipped {
            assert!(p.x >= -1e-10, "point {p:?} has x < 0");
        }
    }
}
