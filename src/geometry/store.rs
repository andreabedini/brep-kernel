use super::{Curve, Interval, Plane, Surface, Vec3};
use crate::topology::{EdgeId, FaceId, VertexId};

/// Geometry attached to topology entities via parallel Vecs indexed by entity ID.
///
/// Topology knows nothing about coordinates; all positional data lives here.
/// The three arenas (`surfaces`, `curves`) hold the actual geometry objects;
/// `face_surfaces` and `edge_curves` are per-entity indexes into those arenas.
pub struct GeometryStore {
    /// One entry per vertex, indexed by `VertexId.0`.
    pub vertex_positions: Vec<Vec3>,

    /// Indices into `surfaces`, one per face, indexed by `FaceId.0`.
    face_surfaces: Vec<usize>,
    /// Surface arena — shared objects referenced by face_surfaces.
    pub surfaces: Vec<Surface>,

    /// (curve_index, interval) per edge, indexed by `EdgeId.0`.
    edge_curves: Vec<(usize, Interval)>,
    /// Curve arena — shared objects referenced by edge_curves.
    pub curves: Vec<Curve>,

    /// Observed gap per edge, indexed by `EdgeId.0`.
    /// 0.0 means watertight; positive values are measured gaps.
    pub edge_gaps: Vec<f64>,
}

impl GeometryStore {
    pub fn new() -> Self {
        Self {
            vertex_positions: Vec::new(),
            face_surfaces: Vec::new(),
            surfaces: Vec::new(),
            edge_curves: Vec::new(),
            curves: Vec::new(),
            edge_gaps: Vec::new(),
        }
    }

    // ── Vertex ────────────────────────────────────────────────────────────────

    pub fn push_vertex_position(&mut self, pos: Vec3) -> VertexId {
        let id = VertexId(self.vertex_positions.len());
        self.vertex_positions.push(pos);
        id
    }

    pub fn vertex_position(&self, id: VertexId) -> Vec3 {
        self.vertex_positions[id.0]
    }

    // ── Face / surface ────────────────────────────────────────────────────────

    /// Attach a planar surface to the next face.
    pub fn push_face_plane(&mut self, plane: Plane) -> FaceId {
        self.push_face_surface(Surface::Plane(plane))
    }

    /// Attach an arbitrary surface to the next face.
    pub fn push_face_surface(&mut self, surface: Surface) -> FaceId {
        let surf_idx = self.surfaces.len();
        self.surfaces.push(surface);
        let id = FaceId(self.face_surfaces.len());
        self.face_surfaces.push(surf_idx);
        id
    }

    pub fn face_surface(&self, id: FaceId) -> &Surface {
        &self.surfaces[self.face_surfaces[id.0]]
    }

    /// Extract the `Plane` for a planar face.  Panics if the surface is not a plane.
    pub fn face_plane(&self, id: FaceId) -> Plane {
        match self.face_surface(id) {
            Surface::Plane(p) => *p,
            s => panic!("face {} does not have a planar surface (has {:?})", id.0, s),
        }
    }

    // ── Edge / curve ──────────────────────────────────────────────────────────

    /// Attach a curve and its parameter interval to the next edge.
    /// Returns the `EdgeId` this curve is attached to.
    pub fn push_edge_curve(&mut self, curve: Curve, interval: Interval) -> EdgeId {
        let curve_idx = self.curves.len();
        self.curves.push(curve);
        let id = EdgeId(self.edge_curves.len());
        self.edge_curves.push((curve_idx, interval));
        id
    }

    pub fn edge_curve(&self, id: EdgeId) -> (Curve, Interval) {
        let (curve_idx, interval) = self.edge_curves[id.0];
        (self.curves[curve_idx], interval)
    }

    pub fn push_edge_gap(&mut self, gap: f64) -> EdgeId {
        let id = EdgeId(self.edge_gaps.len());
        self.edge_gaps.push(gap);
        id
    }
}

impl Default for GeometryStore {
    fn default() -> Self {
        Self::new()
    }
}
