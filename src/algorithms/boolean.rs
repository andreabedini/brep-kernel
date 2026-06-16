// Boolean set operations for convex polyhedral bodies.
use glam::DVec3;
use std::collections::HashMap;

use crate::{Kernel, KernelError, geometry::Plane, tolerance::Tolerance, topology::FaceId};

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
    pub vertices: Vec<DVec3>,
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
    /// Report from `Kernel::normalize` run after the boolean operation.
    pub normalization: crate::normalize::NormalizationReport,
}

/// Sutherland-Hodgman: clip `polygon` to the half-space where
/// `plane.signed_distance(p) <= tol` (the "inside" of the plane).
///
/// Returns the clipped polygon; empty (< 3 vertices) means fully clipped away.
pub(crate) fn clip_polygon_inside(polygon: &[DVec3], plane: Plane, tol: f64) -> Vec<DVec3> {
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
pub(crate) fn clip_polygon_outside(polygon: &[DVec3], plane: Plane, tol: f64) -> Vec<DVec3> {
    let flipped = Plane {
        normal: -plane.normal,
        offset: -plane.offset,
    };
    clip_polygon_inside(polygon, flipped, tol)
}

/// Compute a plane from a polygon by trying consecutive triplets until a non-degenerate one is found.
/// Falls back to `fallback` if all triplets are collinear.
fn plane_from_polygon(verts: &[DVec3], fallback: Plane) -> Plane {
    let n = verts.len();
    for i in 0..n {
        let p0 = verts[i];
        let p1 = verts[(i + 1) % n];
        let p2 = verts[(i + 2) % n];
        if let Some(plane) = Plane::from_points(p0, p1, p2) {
            return plane;
        }
    }
    fallback
}

/// Collect clip planes for a kernel, derived from the actual vertex positions of each live face.
///
/// Using vertex positions (rather than the stored face plane) ensures that the clip planes
/// reflect any in-place geometry mutations (e.g., shifting vertex_positions without updating
/// the stored surface).  Falls back to the stored face plane when the polygon is degenerate.
fn face_planes(k: &Kernel) -> Vec<Plane> {
    k.topo
        .live_faces()
        .map(|f| {
            let loop_id = k.topo.face(f.id).outer_loop;
            let vids = k.topo.loop_vertices(loop_id);
            let positions: Vec<DVec3> = vids.iter().map(|&v| k.geom.vertex_position(v)).collect();
            plane_from_polygon(&positions, k.geom.face_plane(f.id))
        })
        .collect()
}

/// Returns the portion of `polygon` that lies inside body `clip_planes` (all planes in
/// "inside" mode).  Empty result (< 3 verts) means the polygon is entirely outside the body.
fn clip_inside_body(polygon: Vec<DVec3>, clip_planes: &[Plane], tol: f64) -> Vec<DVec3> {
    let mut poly = polygon;
    for &plane in clip_planes {
        if poly.len() < 3 {
            break;
        }
        poly = clip_polygon_inside(&poly, plane, tol);
    }
    poly
}

/// Returns true if two planes have the same normal direction and offset within `tol`.
fn planes_equal(a: Plane, b: Plane, tol: f64) -> bool {
    (a.normal.dot(b.normal) - 1.0).abs() < tol && (a.offset - b.offset).abs() < tol
}

/// Returns the fragments of `polygon` that lie OUTSIDE convex body B
/// (defined by `b_planes`), correctly handling faces that lie exactly on B's boundary.
///
/// Uses an incremental complement decomposition: for each B plane Pi in order,
/// the part of the remaining polygon that's outside Pi is a valid result fragment;
/// the part inside Pi continues to the next plane. Faces exactly on Pi's boundary
/// are skipped (they're shared boundary, not "outside").
fn compute_outside_fragments(polygon: Vec<DVec3>, b_planes: &[Plane], tol: f64) -> Vec<Vec<DVec3>> {
    let mut fragments = Vec::new();
    let mut remaining = polygon;
    for &plane in b_planes {
        if remaining.len() < 3 {
            break;
        }
        // Skip planes where remaining is entirely on the boundary (coplanar face).
        let all_on_boundary = remaining
            .iter()
            .all(|&v| plane.signed_distance(v).abs() <= tol);
        if all_on_boundary {
            continue;
        }
        let outside = clip_polygon_outside(&remaining, plane, tol);
        remaining = clip_polygon_inside(&remaining, plane, tol);
        if outside.len() >= 3 {
            // Don't add a fragment that is entirely on Pi's boundary.
            let frag_all_boundary = outside
                .iter()
                .all(|&v| plane.signed_distance(v).abs() <= tol);
            if !frag_all_boundary {
                fragments.push(outside);
            }
        }
    }
    // `remaining` is now fully inside B — discard it.
    fragments
}

/// Compute the boolean plan without mutating any input.
pub fn compute_boolean_plan(a: &Kernel, b: &Kernel, op: BoolOp, tol: &Tolerance) -> BooleanPlan {
    let t = tol.vertex_merge;
    let a_planes = face_planes(a);
    let b_planes = face_planes(b);
    let mut faces = Vec::new();

    // ── Faces from A ──────────────────────────────────────────────────────────
    for face in a.topo.live_faces() {
        let plane = a.geom.face_plane(face.id);
        let loop_id = a.topo.face(face.id).outer_loop;
        let polygon: Vec<DVec3> = a
            .topo
            .loop_vertices(loop_id)
            .iter()
            .map(|&v| a.geom.vertex_position(v))
            .collect();

        match op {
            BoolOp::Intersection => {
                let clipped = clip_inside_body(polygon, &b_planes, t);
                if clipped.len() >= 3 {
                    faces.push(NewFaceSpec {
                        plane,
                        vertices: clipped,
                        origin: FaceOrigin::A(face.id),
                    });
                }
            }
            BoolOp::Union | BoolOp::Subtract => {
                // Keep only the part of this A face that is outside B.
                for fragment in compute_outside_fragments(polygon, &b_planes, t) {
                    faces.push(NewFaceSpec {
                        plane,
                        vertices: fragment,
                        origin: FaceOrigin::A(face.id),
                    });
                }
            }
        }
    }

    // ── Faces from B ──────────────────────────────────────────────────────────
    for face in b.topo.live_faces() {
        let loop_id = b.topo.face(face.id).outer_loop;
        // Recompute plane from actual vertex positions (handles in-place geometry mutations in tests).
        let verts = b.topo.loop_vertices(loop_id);
        let polygon: Vec<DVec3> = verts.iter().map(|&v| b.geom.vertex_position(v)).collect();
        let plane_from_verts = plane_from_polygon(&polygon, b.geom.face_plane(face.id));

        match op {
            BoolOp::Intersection => {
                let clipped = clip_inside_body(polygon, &a_planes, t);
                if clipped.len() < 3 {
                    continue;
                }
                // Skip B faces on a plane already covered by an A face (coplanar duplicate).
                if faces
                    .iter()
                    .any(|s| planes_equal(s.plane, plane_from_verts, tol.surface_distance))
                {
                    continue;
                }
                faces.push(NewFaceSpec {
                    plane: plane_from_verts,
                    vertices: clipped,
                    origin: FaceOrigin::B(face.id),
                });
            }
            BoolOp::Union => {
                // Keep only the part of this B face that is outside A.
                for fragment in compute_outside_fragments(polygon, &a_planes, t) {
                    faces.push(NewFaceSpec {
                        plane: plane_from_verts,
                        vertices: fragment,
                        origin: FaceOrigin::B(face.id),
                    });
                }
            }
            BoolOp::Subtract => {
                // Only include B faces that CUT INTO A (not coplanar with any A face).
                // These cap the hole left by removing B from A, and need reversed winding
                // so their outward normal points into the removed cavity.
                //
                // B faces coplanar with A faces are NOT included: the corresponding portion
                // of the result boundary is already covered by A's outside fragments.
                let coplanar_with_a = a_planes
                    .iter()
                    .any(|&ap| planes_equal(ap, plane_from_verts, tol.surface_distance));
                if coplanar_with_a {
                    continue;
                }
                let clipped = clip_inside_body(polygon, &a_planes, t);
                if clipped.len() < 3 {
                    continue;
                }
                let mut rev = clipped;
                rev.reverse();
                let flipped_plane = Plane {
                    normal: -plane_from_verts.normal,
                    offset: -plane_from_verts.offset,
                };
                faces.push(NewFaceSpec {
                    plane: flipped_plane,
                    vertices: rev,
                    origin: FaceOrigin::B(face.id),
                });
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
    let mut known_verts: Vec<(DVec3, VertexId)> = Vec::new();
    let t2 = tol.vertex_merge * tol.vertex_merge;

    for spec in &plan.faces {
        let vids: Vec<VertexId> = spec
            .vertices
            .iter()
            .map(|&pos| {
                if let Some(&(_, vid)) = known_verts
                    .iter()
                    .find(|(p, _)| (*p - pos).length_squared() <= t2)
                {
                    vid
                } else {
                    let vid = kernel.topo.add_vertex();
                    kernel.geom.push_vertex_position(pos);
                    known_verts.push((pos, vid));
                    vid
                }
            })
            .collect();

        // Skip degenerate faces (fewer than 3 distinct vertices after deduplication).
        let distinct: std::collections::HashSet<_> = vids.iter().copied().collect();
        if distinct.len() < 3 {
            continue;
        }

        let face_id = kernel.topo.add_face(shell, &vids);
        kernel.geom.push_face_plane(spec.plane);
        face_origins.insert(face_id, spec.origin);
    }

    // Attach Line curves and gaps to every edge.
    // Gap = |curve.point_at(interval.start) - vertex_position|.  For Line::through(p0, p1)
    // the origin IS p0, so gap is always 0.0 here; the measurement is kept for consistency
    // with Stage 6 where marching-based intersection curves will have non-zero residuals.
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
                Curve::Line(Line {
                    origin: p0,
                    direction: DVec3::X,
                }),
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
            let dev = plane
                .signed_distance(kernel.geom.vertex_position(vid))
                .abs();
            max_face_deviation = max_face_deviation.max(dev);
        }
    }

    BooleanResult {
        kernel,
        face_origins,
        max_gap,
        max_face_deviation,
        normalization: crate::normalize::NormalizationReport::default(),
    }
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
    let mut result = apply_boolean_plan(&plan, tol);
    let report = result.kernel.normalize(tol);
    result.max_gap = report.max_gap;
    result.max_face_deviation = report.max_face_deviation;
    result.normalization = report;
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Plane;
    use crate::geometry::shapes::cuboid;
    use crate::tolerance::Tolerance;

    #[test]
    fn clip_square_left_half() {
        let square = vec![
            DVec3::new(-1.0, -1.0, 0.0),
            DVec3::new(1.0, -1.0, 0.0),
            DVec3::new(1.0, 1.0, 0.0),
            DVec3::new(-1.0, 1.0, 0.0),
        ];
        // plane x=0, normal +X → signed_dist(p) = p.x; "inside" = x ≤ 0
        let plane = Plane::new(DVec3::X, DVec3::ZERO).unwrap();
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
            DVec3::new(-1.0, 0.0, 0.0),
            DVec3::new(0.0, -1.0, 0.0),
            DVec3::new(0.0, 1.0, 0.0),
        ];
        // plane x=1 → inside = x ≤ 1 → all verts inside
        let plane = Plane::new(DVec3::X, DVec3::new(1.0, 0.0, 0.0)).unwrap();
        let clipped = clip_polygon_inside(&tri, plane, 0.0);
        assert_eq!(clipped.len(), 3);
    }

    #[test]
    fn clip_fully_outside_empty() {
        let tri = vec![
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(3.0, 1.0, 0.0),
            DVec3::new(3.0, -1.0, 0.0),
        ];
        // plane x=1 → inside = x ≤ 1 → all verts are outside (x > 1)
        let plane = Plane::new(DVec3::X, DVec3::new(1.0, 0.0, 0.0)).unwrap();
        let clipped = clip_polygon_inside(&tri, plane, 0.0);
        assert!(
            clipped.len() < 3,
            "fully outside should be clipped to nothing, got {} verts",
            clipped.len()
        );
    }

    #[test]
    fn clip_outside_keeps_right_half() {
        let square = vec![
            DVec3::new(-1.0, -1.0, 0.0),
            DVec3::new(1.0, -1.0, 0.0),
            DVec3::new(1.0, 1.0, 0.0),
            DVec3::new(-1.0, 1.0, 0.0),
        ];
        // plane x=0, normal +X; outside = x ≥ 0
        let plane = Plane::new(DVec3::X, DVec3::ZERO).unwrap();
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
            *pos += DVec3::new(0.5, 0.0, 0.0);
        }
        let tol = Tolerance::default();
        let plan = compute_boolean_plan(&a, &b, BoolOp::Intersection, &tol);
        assert!(
            !plan.faces.is_empty(),
            "intersection of overlapping cubes must have faces"
        );
        for spec in &plan.faces {
            assert!(spec.vertices.len() >= 3, "degenerate face in plan");
        }
    }

    #[test]
    fn union_plan_non_overlapping_has_all_faces() {
        let a = cuboid([1.0, 1.0, 1.0]);
        let mut b = cuboid([1.0, 1.0, 1.0]);
        for pos in b.geom.vertex_positions.iter_mut() {
            *pos += DVec3::new(10.0, 0.0, 0.0);
        }
        let tol = Tolerance::default();
        let plan = compute_boolean_plan(&a, &b, BoolOp::Union, &tol);
        // Non-overlapping cubes: all 12 faces survive
        assert_eq!(
            plan.faces.len(),
            12,
            "union of non-overlapping cubes should have 12 faces, got {}",
            plan.faces.len()
        );
    }
}
