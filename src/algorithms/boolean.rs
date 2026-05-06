// Boolean set operations for convex polyhedral bodies.
use std::collections::HashMap;
use crate::{
    Kernel,
    KernelError,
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

/// Collect clip planes for a kernel, derived from the actual vertex positions of each live face.
///
/// Using vertex positions (rather than the stored face plane) ensures that the clip planes
/// reflect any in-place geometry mutations (e.g., shifting vertex_positions without updating
/// the stored surface).  Falls back to the stored face plane when the polygon is degenerate.
fn face_planes(k: &Kernel) -> Vec<Plane> {
    k.topo
        .live_faces()
        .filter_map(|f| {
            let loop_id = k.topo.face(f.id).outer_loop;
            let verts = k.topo.loop_vertices(loop_id);
            if verts.len() >= 3 {
                let p0 = k.geom.vertex_position(verts[0]);
                let p1 = k.geom.vertex_position(verts[1]);
                let p2 = k.geom.vertex_position(verts[2]);
                Plane::from_points(p0, p1, p2).or_else(|| Some(k.geom.face_plane(f.id)))
            } else {
                Some(k.geom.face_plane(f.id))
            }
        })
        .collect()
}

/// Clip `polygon` through every plane in `clip_planes`.
/// `keep_inside` = true: keep where signed_dist <= tol (inside body).
/// `keep_inside` = false: keep where signed_dist >= -tol (outside body).
fn clip_by_all_planes(
    polygon: Vec<Vec3>,
    clip_planes: &[Plane],
    keep_inside: bool,
    tol: f64,
) -> Vec<Vec3> {
    let mut poly = polygon;
    for &plane in clip_planes {
        if poly.len() < 3 {
            break;
        }
        poly = if keep_inside {
            clip_polygon_inside(&poly, plane, tol)
        } else {
            clip_polygon_outside(&poly, plane, tol)
        };
    }
    poly
}

/// Returns the portion of `polygon` that lies inside body `clip_planes` (all planes in
/// "inside" mode).  Empty result (< 3 verts) means the polygon is entirely outside the body.
fn clip_inside_body(polygon: Vec<Vec3>, clip_planes: &[Plane], tol: f64) -> Vec<Vec3> {
    clip_by_all_planes(polygon, clip_planes, true, tol)
}

/// Returns true if two planes have the same normal direction and offset within a tight epsilon.
fn planes_equal(a: Plane, b: Plane) -> bool {
    const EPS: f64 = 1e-9;
    (a.normal.dot(b.normal) - 1.0).abs() < EPS && (a.offset - b.offset).abs() < EPS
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
    // Intersection: keep the part of each A face that is inside B (clip inside).
    // Union/Subtract: keep A faces that are (at least partially) outside B.
    //   - If the "inside B" clip is empty  → face is entirely outside B → keep original.
    //   - If the "inside B" clip is non-empty but smaller → face straddles B's boundary
    //     → keep original (conservative; boundary faces may slightly overlap for now).
    //   - If the "inside B" clip equals the original → face is entirely inside B → discard.
    for face in a.topo.live_faces() {
        let plane = a.geom.face_plane(face.id);
        let loop_id = a.topo.face(face.id).outer_loop;
        let polygon: Vec<Vec3> = a
            .topo
            .loop_vertices(loop_id)
            .iter()
            .map(|&v| a.geom.vertex_position(v))
            .collect();

        match op {
            BoolOp::Intersection => {
                let clipped = clip_inside_body(polygon, &b_planes, t);
                if clipped.len() >= 3 {
                    faces.push(NewFaceSpec { plane, vertices: clipped, origin: FaceOrigin::A(face.id) });
                }
            }
            BoolOp::Union | BoolOp::Subtract => {
                // Keep the face if it is not completely inside B.
                let inside_b = clip_inside_body(polygon.clone(), &b_planes, t);
                if inside_b.len() < 3 {
                    // Entirely outside B — keep the whole face.
                    faces.push(NewFaceSpec { plane, vertices: polygon, origin: FaceOrigin::A(face.id) });
                } else if inside_b.len() < polygon.len() {
                    // Partially inside B — face straddles B's boundary; keep original for now.
                    faces.push(NewFaceSpec { plane, vertices: polygon, origin: FaceOrigin::A(face.id) });
                }
                // else: inside_b.len() >= polygon.len() → face entirely inside B → discard.
            }
        }
    }

    // ── Faces from B ──────────────────────────────────────────────────────────
    // Intersection: keep the part of each B face that is inside A (clip inside).
    // Union:        keep B faces that are (at least partially) outside A.
    // Subtract:     keep B faces that are inside A, reversed winding (B caps the hole).
    for face in b.topo.live_faces() {
        let plane = b.geom.face_plane(face.id);
        let loop_id = b.topo.face(face.id).outer_loop;
        let polygon: Vec<Vec3> = b
            .topo
            .loop_vertices(loop_id)
            .iter()
            .map(|&v| b.geom.vertex_position(v))
            .collect();

        match op {
            BoolOp::Intersection => {
                let clipped = clip_inside_body(polygon, &a_planes, t);
                if clipped.len() < 3 { continue; }
                // Skip faces on a plane already covered by an A face.
                // Recompute plane from actual vertex positions (same as face_planes does).
                let plane_from_verts = {
                    let verts = b.topo.loop_vertices(loop_id);
                    if verts.len() >= 3 {
                        let p0 = b.geom.vertex_position(verts[0]);
                        let p1 = b.geom.vertex_position(verts[1]);
                        let p2 = b.geom.vertex_position(verts[2]);
                        Plane::from_points(p0, p1, p2).unwrap_or(plane)
                    } else {
                        plane
                    }
                };
                if faces.iter().any(|s| planes_equal(s.plane, plane_from_verts)) {
                    continue;
                }
                faces.push(NewFaceSpec { plane: plane_from_verts, vertices: clipped, origin: FaceOrigin::B(face.id) });
            }
            BoolOp::Union => {
                let inside_a = clip_inside_body(polygon.clone(), &a_planes, t);
                if inside_a.len() < 3 {
                    faces.push(NewFaceSpec { plane, vertices: polygon, origin: FaceOrigin::B(face.id) });
                } else if inside_a.len() < polygon.len() {
                    faces.push(NewFaceSpec { plane, vertices: polygon, origin: FaceOrigin::B(face.id) });
                }
                // else: entirely inside A → discard.
            }
            BoolOp::Subtract => {
                // Keep the part of B inside A, with reversed winding (B caps the hole).
                let clipped = clip_inside_body(polygon, &a_planes, t);
                if clipped.len() >= 3 {
                    let mut rev = clipped;
                    rev.reverse();
                    let flipped_plane = Plane { normal: -plane.normal, offset: -plane.offset };
                    faces.push(NewFaceSpec { plane: flipped_plane, vertices: rev, origin: FaceOrigin::B(face.id) });
                }
            }
        }
    }

    BooleanPlan { faces }
}

/// Build a new `Kernel` from a `BooleanPlan`, merging vertices within tolerance.
pub fn apply_boolean_plan(plan: &BooleanPlan, tol: &Tolerance) -> BooleanResult {
    use crate::geometry::{
        Interval,
        curve::{Curve, EvaluateCurve, Line},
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

        // Skip degenerate faces (fewer than 3 distinct vertices after deduplication).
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
            // Degenerate zero-length edge.
            kernel.geom.push_edge_curve(
                Curve::Line(Line { origin: p0, direction: Vec3::X }),
                Interval::new(0.0, 0.0),
            );
            kernel.geom.push_edge_gap(0.0);
        }
    }

    // Compute max face deviation.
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
            "boolean produced an empty result — bodies may not overlap (for intersection/subtract) or a body is degenerate".to_string(),
        ));
    }
    Ok(apply_boolean_plan(&plan, tol))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::{Plane, Vec3};
    use crate::geometry::shapes::cuboid;
    use crate::tolerance::Tolerance;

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

    #[test]
    fn intersection_plan_non_empty() {
        let a = cuboid([1.0, 1.0, 1.0]);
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

    #[test]
    fn union_plan_non_overlapping_has_all_faces() {
        let a = cuboid([1.0, 1.0, 1.0]);
        let mut b = cuboid([1.0, 1.0, 1.0]);
        for pos in b.geom.vertex_positions.iter_mut() {
            *pos += Vec3::new(10.0, 0.0, 0.0);
        }
        let tol = Tolerance::default();
        let plan = compute_boolean_plan(&a, &b, BoolOp::Union, &tol);
        // Non-overlapping cubes: all 12 faces survive
        assert_eq!(plan.faces.len(), 12, "union of non-overlapping cubes should have 12 faces, got {}", plan.faces.len());
    }
}
