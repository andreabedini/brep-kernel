use super::{Plane, Vec3};
use crate::topology::{EdgeId, FaceId, VertexId};

/// Geometry attached to topology entities via parallel Vecs indexed by entity ID.
///
/// Topology knows nothing about coordinates; all positional data lives here.
pub struct GeometryStore {
    /// One entry per vertex, indexed by `VertexId.0`.
    pub vertex_positions: Vec<Vec3>,
    /// One entry per face, indexed by `FaceId.0`.
    pub face_planes: Vec<Plane>,
    /// One entry per edge, indexed by `EdgeId.0`.
    /// `0.0` means the edge is watertight; positive values are observed gaps.
    pub edge_gaps: Vec<f64>,
}

impl GeometryStore {
    pub fn new() -> Self {
        Self {
            vertex_positions: Vec::new(),
            face_planes: Vec::new(),
            edge_gaps: Vec::new(),
        }
    }

    pub fn push_vertex_position(&mut self, pos: Vec3) -> VertexId {
        let id = VertexId(self.vertex_positions.len());
        self.vertex_positions.push(pos);
        id
    }

    pub fn push_face_plane(&mut self, plane: Plane) -> FaceId {
        let id = FaceId(self.face_planes.len());
        self.face_planes.push(plane);
        id
    }

    pub fn push_edge_gap(&mut self, gap: f64) -> EdgeId {
        let id = EdgeId(self.edge_gaps.len());
        self.edge_gaps.push(gap);
        id
    }

    pub fn vertex_position(&self, id: VertexId) -> Vec3 {
        self.vertex_positions[id.0]
    }

    pub fn face_plane(&self, id: FaceId) -> Plane {
        self.face_planes[id.0]
    }
}

impl Default for GeometryStore {
    fn default() -> Self {
        Self::new()
    }
}
