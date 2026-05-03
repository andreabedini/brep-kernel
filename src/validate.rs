use std::collections::HashSet;

use crate::{
    Kernel,
    tolerance::Tolerance,
    topology::{EdgeId, FaceId, HalfEdgeId, LoopId, ShellId, Topology, VertexId},
};

#[derive(Debug, Clone, PartialEq)]
pub enum ValidationError {
    EmptySolid,
    EmptyShell(ShellId),
    UnassignedHalfEdge(HalfEdgeId),
    BrokenTwin(EdgeId),
    BrokenLoopLink(HalfEdgeId),
    HalfEdgeLoopMismatch(HalfEdgeId),
    HalfEdgeFaceMismatch(HalfEdgeId),
    OpenEdge(EdgeId),
    DegenerateLoop(LoopId),
    EulerCharacteristic {
        actual: isize,
        expected: isize,
    },
    MissingVertexPosition(VertexId),
    MissingFacePlane(FaceId),
    NonPlanarVertex {
        face: FaceId,
        vertex: VertexId,
        distance: f64,
        tolerance: f64,
    },
}

/// Validates pure incidence structure: twin/next/prev linkage, loop closure,
/// Euler characteristic. Knows nothing about geometry.
pub fn validate_topology(topo: &Topology) -> Result<(), ValidationError> {
    if topo.shells().is_empty() {
        return Err(ValidationError::EmptySolid);
    }

    for shell in topo.shells() {
        if shell.faces.is_empty() {
            return Err(ValidationError::EmptyShell(shell.id));
        }
    }

    for edge in topo.live_edges() {
        let [a, b] = edge.halfedges;
        let ca = topo.halfedge(a);
        let cb = topo.halfedge(b);

        if ca.face.0 == usize::MAX {
            return Err(ValidationError::UnassignedHalfEdge(a));
        }
        if cb.face.0 == usize::MAX {
            return Err(ValidationError::OpenEdge(edge.id));
        }
        if ca.twin != b || cb.twin != a {
            return Err(ValidationError::BrokenTwin(edge.id));
        }
        if ca.start != cb.end || ca.end != cb.start {
            return Err(ValidationError::BrokenTwin(edge.id));
        }
    }

    for face in topo.live_faces() {
        validate_loop_linkage(topo, face.id, face.outer_loop)?;
        for &loop_id in &face.inner_loops {
            validate_loop_linkage(topo, face.id, loop_id)?;
        }
    }

    let expected = 2 * topo.shells().len() as isize;
    let actual = topo.euler_characteristic();
    if actual != expected {
        return Err(ValidationError::EulerCharacteristic { actual, expected });
    }

    Ok(())
}

fn validate_loop_linkage(
    topo: &Topology,
    face_id: FaceId,
    loop_id: LoopId,
) -> Result<(), ValidationError> {
    let loop_record = topo.loop_ref(loop_id);
    let halfedges = topo.loop_halfedges(loop_id);
    if halfedges.len() < 3 {
        return Err(ValidationError::DegenerateLoop(loop_id));
    }
    if loop_record.face != face_id {
        return Err(ValidationError::HalfEdgeFaceMismatch(
            loop_record.first_halfedge,
        ));
    }

    let mut seen = HashSet::with_capacity(halfedges.len());
    for halfedge_id in halfedges {
        if !seen.insert(halfedge_id) {
            return Err(ValidationError::DegenerateLoop(loop_id));
        }
        let halfedge = topo.halfedge(halfedge_id);
        if halfedge.loop_id != loop_id {
            return Err(ValidationError::HalfEdgeLoopMismatch(halfedge_id));
        }
        if halfedge.face != face_id {
            return Err(ValidationError::HalfEdgeFaceMismatch(halfedge_id));
        }
        if topo.halfedge(halfedge.next).prev != halfedge_id
            || topo.halfedge(halfedge.prev).next != halfedge_id
        {
            return Err(ValidationError::BrokenLoopLink(halfedge_id));
        }
        if topo.halfedge(halfedge.next).start != halfedge.end {
            return Err(ValidationError::BrokenLoopLink(halfedge_id));
        }
    }

    Ok(())
}

/// Validates that every live topology entity has geometry attached, and that
/// boundary vertices lie within tolerance of their face planes.
pub fn validate_geometry_attachment(
    kernel: &Kernel,
    tolerance: &Tolerance,
) -> Result<(), ValidationError> {
    let topo = &kernel.topo;
    let geom = &kernel.geom;

    for v in topo.live_vertices() {
        if v.id.0 >= geom.vertex_positions.len() {
            return Err(ValidationError::MissingVertexPosition(v.id));
        }
    }

    for face in topo.live_faces() {
        if face.id.0 >= geom.surfaces.len() {
            return Err(ValidationError::MissingFacePlane(face.id));
        }
        // Planarity check applies only to planar faces; curved faces are checked
        // against their own surface type in a later validation pass.
        let plane = geom.face_plane(face.id);
        for halfedge_id in topo.loop_halfedges(face.outer_loop) {
            let vid = topo.halfedge(halfedge_id).start;
            let pos = geom.vertex_position(vid);
            let dist = plane.signed_distance(pos).abs();
            if dist > tolerance.surface_distance {
                return Err(ValidationError::NonPlanarVertex {
                    face: face.id,
                    vertex: vid,
                    distance: dist,
                    tolerance: tolerance.surface_distance,
                });
            }
        }
    }

    Ok(())
}

/// Convenience: run both topology and geometry validators.
pub fn validate_kernel(kernel: &Kernel, tolerance: &Tolerance) -> Result<(), ValidationError> {
    validate_topology(&kernel.topo)?;
    validate_geometry_attachment(kernel, tolerance)?;
    Ok(())
}

// Keep the old name as an alias so callers don't break during the transition.
#[deprecated(note = "use validate_topology")]
#[allow(dead_code)]
pub fn validate_solid(topo: &Topology) -> Result<(), ValidationError> {
    validate_topology(topo)
}
