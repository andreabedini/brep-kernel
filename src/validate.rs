use std::collections::HashSet;

use crate::topology::*;

#[derive(Debug, Clone, PartialEq)]
pub enum ValidationError {
    EmptySolid,
    EmptyShell(ShellId),
    UnassignedCoedge(CoedgeId),
    BrokenTwin(EdgeId),
    BrokenLoopLink(CoedgeId),
    CoedgeLoopMismatch(CoedgeId),
    CoedgeFaceMismatch(CoedgeId),
    OpenEdge(EdgeId),
    DegenerateLoop(LoopId),
    NonPlanarVertex {
        face: FaceId,
        vertex: VertexId,
        /// Observed distance from vertex to face plane.
        distance: f64,
        /// Permitted tolerance for this face.
        tolerance: f64,
    },
    EulerCharacteristic {
        actual: isize,
        expected: isize,
    },
}

pub fn validate_solid(solid: &Solid) -> Result<(), ValidationError> {
    if solid.shells().is_empty() {
        return Err(ValidationError::EmptySolid);
    }

    for shell in solid.shells() {
        if shell.faces.is_empty() {
            return Err(ValidationError::EmptyShell(shell.id));
        }
    }

    for edge in solid.live_edges() {
        let [a, b] = edge.coedges;
        let ca = solid.coedge(a);
        let cb = solid.coedge(b);

        if ca.face.0 == usize::MAX {
            return Err(ValidationError::UnassignedCoedge(a));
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

    for face in solid.live_faces() {
        validate_loop(solid, face, face.outer_loop)?;
        for loop_id in &face.inner_loops {
            validate_loop(solid, face, *loop_id)?;
        }
    }

    let expected = 2 * solid.shells().len() as isize;
    let actual = solid.euler_characteristic();
    if actual != expected {
        return Err(ValidationError::EulerCharacteristic { actual, expected });
    }

    Ok(())
}

fn validate_loop(solid: &Solid, face: &Face, loop_id: LoopId) -> Result<(), ValidationError> {
    let loop_record = solid.loop_ref(loop_id);
    let coedges = solid.loop_coedges(loop_id);
    if coedges.len() < 3 {
        return Err(ValidationError::DegenerateLoop(loop_id));
    }
    if loop_record.face != face.id {
        return Err(ValidationError::CoedgeFaceMismatch(
            loop_record.first_coedge,
        ));
    }

    let mut seen = HashSet::with_capacity(coedges.len());
    for coedge_id in coedges {
        if !seen.insert(coedge_id) {
            return Err(ValidationError::DegenerateLoop(loop_id));
        }

        let coedge = solid.coedge(coedge_id);
        if coedge.loop_id != loop_id {
            return Err(ValidationError::CoedgeLoopMismatch(coedge_id));
        }
        if coedge.face != face.id {
            return Err(ValidationError::CoedgeFaceMismatch(coedge_id));
        }
        if solid.coedge(coedge.next).prev != coedge_id
            || solid.coedge(coedge.prev).next != coedge_id
        {
            return Err(ValidationError::BrokenLoopLink(coedge_id));
        }
        if solid.coedge(coedge.next).start != coedge.end {
            return Err(ValidationError::BrokenLoopLink(coedge_id));
        }

        let distance = face
            .plane
            .signed_distance(solid.vertex(coedge.start).position)
            .abs();
        if distance > face.tolerance {
            return Err(ValidationError::NonPlanarVertex {
                face: face.id,
                vertex: coedge.start,
                distance,
                tolerance: face.tolerance,
            });
        }
    }

    Ok(())
}
