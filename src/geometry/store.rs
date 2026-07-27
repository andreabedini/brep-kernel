use glam::DVec3;
use std::collections::HashMap;

use super::{Curve, Curve2d, Interval, Plane, Surface};
use crate::topology::{EdgeId, FaceId, HalfEdgeId, LoopId, VertexId};

/// Per-half-edge geometric parameters on the edge curve and the adjacent face surface.
#[derive(Clone, Debug)]
pub struct HalfEdgeGeom {
    /// Parameter on the edge curve at the start vertex.
    pub t_start: f64,
    /// Parameter on the edge curve at the end vertex.
    pub t_end: f64,
    /// UV coordinate on the adjacent face surface at the start vertex.
    pub uv_start: (f64, f64),
    /// UV coordinate on the adjacent face surface at the end vertex.
    pub uv_end: (f64, f64),
    /// |curve.point_at(t_start) - vertex_position[start]| — how well the
    /// curve endpoint matches the stored vertex position.
    pub endpoint_residual: f64,
    /// Optional 2D p-curve in the face's UV space.
    pub pcurve: Option<Curve2d>,
}

/// Links a 2D p-curve in the face's UV space with a 3D edge curve over a parameter interval.
///
/// `tolerance` is the max |curve_3d.point_at(t) - surface.point_at(curve_2d.point_at(t))|
/// measured at construction time — it quantifies how well the two representations agree.
#[derive(Clone, Debug)]
pub struct TrimCurve {
    pub curve_2d: Curve2d,
    pub curve_3d: Curve,
    pub interval: Interval,
    /// Max 3D distance between curve_3d and the surface evaluated at curve_2d.
    pub tolerance: f64,
}

/// Geometry attached to topology entities via parallel Vecs indexed by entity ID.
///
/// Topology knows nothing about coordinates; all positional data lives here.
/// The three arenas (`surfaces`, `curves`) hold the actual geometry objects;
/// `face_surfaces` and `edge_curves` are per-entity indexes into those arenas.
#[derive(Clone, Debug)]
pub struct GeometryStore {
    /// One entry per vertex, indexed by `VertexId.0`.
    pub vertex_positions: Vec<DVec3>,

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

    /// Geometric parameters per half-edge, indexed by `HalfEdgeId.0`.
    halfedge_geom: Vec<Option<HalfEdgeGeom>>,

    /// Trim curves per loop: one Vec<TrimCurve> per loop, one TrimCurve per half-edge in order.
    trim_loops: HashMap<LoopId, Vec<TrimCurve>>,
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
            halfedge_geom: Vec::new(),
            trim_loops: HashMap::new(),
        }
    }

    // ── Vertex ────────────────────────────────────────────────────────────────

    pub fn push_vertex_position(&mut self, pos: DVec3) -> VertexId {
        let id = VertexId(self.vertex_positions.len());
        self.vertex_positions.push(pos);
        id
    }

    pub fn vertex_position(&self, id: VertexId) -> DVec3 {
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

    /// Replace the curve and interval attached to an existing edge.
    pub fn set_edge_curve(&mut self, id: EdgeId, curve: Curve, interval: Interval) {
        let curve_idx = self.curves.len();
        self.curves.push(curve);
        self.edge_curves[id.0] = (curve_idx, interval);
    }

    /// Replace the observed gap for an existing edge.
    pub fn set_edge_gap(&mut self, id: EdgeId, gap: f64) {
        self.edge_gaps[id.0] = gap;
    }

    // ── HalfEdge geometry ─────────────────────────────────────────────────────────

    pub fn set_halfedge_geom(&mut self, id: HalfEdgeId, geom: HalfEdgeGeom) {
        let idx = id.0;
        if self.halfedge_geom.len() <= idx {
            self.halfedge_geom.resize_with(idx + 1, || None);
        }
        self.halfedge_geom[idx] = Some(geom);
    }

    pub fn halfedge_geom(&self, id: HalfEdgeId) -> Option<&HalfEdgeGeom> {
        self.halfedge_geom.get(id.0)?.as_ref()
    }

    // ── Trim loops ────────────────────────────────────────────────────────────────

    pub fn set_trim_loop(&mut self, id: LoopId, trims: Vec<TrimCurve>) {
        self.trim_loops.insert(id, trims);
    }

    pub fn trim_loop(&self, id: LoopId) -> Option<&[TrimCurve]> {
        self.trim_loops.get(&id).map(Vec::as_slice)
    }
}

impl Default for GeometryStore {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use glam::DVec2;

    use super::*;
    use crate::topology::HalfEdgeId;

    #[test]
    fn push_halfedge_geom_roundtrip() {
        let mut store = GeometryStore::new();
        let he = HalfEdgeId(0);
        let geom = HalfEdgeGeom {
            t_start: 0.0,
            t_end: 1.0,
            uv_start: (0.0, 0.0),
            uv_end: (1.0, 0.0),
            endpoint_residual: 0.0,
            pcurve: None,
        };
        store.set_halfedge_geom(he, geom);
        let retrieved = store.halfedge_geom(he).expect("must be present");
        assert_eq!(retrieved.t_start, 0.0);
        assert_eq!(retrieved.t_end, 1.0);
        assert_eq!(retrieved.endpoint_residual, 0.0);
        assert!(retrieved.pcurve.is_none());
    }

    #[test]
    fn trim_loop_roundtrip() {
        use crate::geometry::{
            Interval,
            curve::{Curve, Line},
            curve2d::{Curve2d, Line2d},
        };
        use crate::topology::LoopId;

        let mut store = GeometryStore::new();
        let loop_id = LoopId(0);

        let tc = TrimCurve {
            curve_2d: Curve2d::Line(Line2d {
                origin: DVec2::ZERO,
                direction: DVec2::X,
            }),
            curve_3d: Curve::Line(Line {
                origin: DVec3::ZERO,
                direction: DVec3::X,
            }),
            interval: Interval::new(0.0, 1.0),
            tolerance: 1e-10,
        };

        store.set_trim_loop(loop_id, vec![tc]);
        let trims = store.trim_loop(loop_id).expect("must be present");
        assert_eq!(trims.len(), 1);
        assert!((trims[0].tolerance - 1e-10).abs() < 1e-20);
    }

    #[test]
    fn trimcurve_roundtrip_within_tolerance() {
        // Straight edge on the XY plane:
        //   3D: line from (0,0,0) to (1,0,0) along X
        //   surface: Z=0 plane with normal +Z
        //   2D p-curve: u=t, v=0 in the plane's UV space
        //
        // At any t in [0,1]: curve_3d(t) == surface(curve_2d(t)) == (t, 0, 0), so error is 0.
        use crate::geometry::{
            DVec3, EvaluateSurface, Interval, Plane, Surface,
            curve::{Curve, EvaluateCurve, Line},
            curve2d::{Curve2d, EvaluateCurve2d, Line2d},
        };

        let curve_3d = Curve::Line(Line {
            origin: DVec3::ZERO,
            direction: DVec3::X,
        });
        let curve_2d = Curve2d::Line(Line2d {
            origin: DVec2::ZERO,
            direction: DVec2::X,
        });
        let interval = Interval::new(0.0, 1.0);
        let surface = Surface::Plane(Plane::new(DVec3::Z, DVec3::ZERO).unwrap());

        // Compute tolerance by sampling 20 points over the interval.
        let n_samples = 20;
        let mut max_error = 0.0_f64;
        for i in 0..=n_samples {
            let t =
                interval.start + (interval.end - interval.start) * (i as f64 / n_samples as f64);
            let p3 = curve_3d.point_at(t);
            let uv = curve_2d.point_at(t);
            let p_surf = surface.point_at(uv.x, uv.y);
            max_error = max_error.max((p3 - p_surf).length());
        }

        let trim = TrimCurve {
            curve_2d,
            curve_3d,
            interval,
            tolerance: max_error + 1e-14,
        };

        // Round-trip: pick an interior point, evaluate both paths, check they agree.
        let t = 0.37;
        let uv = trim.curve_2d.point_at(t);
        let p3 = trim.curve_3d.point_at(t);
        let p_surf = surface.point_at(uv.x, uv.y);
        let error = (p3 - p_surf).length();
        assert!(
            error <= trim.tolerance,
            "round-trip error {error} exceeds tolerance {}",
            trim.tolerance
        );
    }
}
