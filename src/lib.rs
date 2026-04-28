//! A small scaffold for a planar-faced boundary representation kernel.
//!
//! The topology is an explicit half-edge structure. Each edge owns two
//! oppositely oriented coedges, each coedge belongs to one loop, each loop
//! belongs to one face, and faces are grouped into shells and solids.

pub mod math;
pub mod mesh;
pub mod topology;
pub mod validate;

pub use math::{Plane, Vec3};
pub use topology::{
    Coedge, CoedgeId, Edge, EdgeId, Face, FaceId, Loop, LoopId, Shell, ShellId, Solid, SolidId,
    Vertex, VertexId,
};
pub use validate::{ValidationError, validate_solid};

/// Construct example solids useful for tests and the viewer.
pub mod examples {
    use crate::math::{Plane, Vec3};
    use crate::topology::*;

    /// Builds a closed, outward-oriented cuboid centered at the origin.
    pub fn cuboid(size: Vec3) -> Solid {
        let hx = size.x * 0.5;
        let hy = size.y * 0.5;
        let hz = size.z * 0.5;

        let mut solid = Solid::new();
        let shell = solid.add_shell();

        let v = [
            solid.add_vertex(Vec3::new(-hx, -hy, -hz)),
            solid.add_vertex(Vec3::new(hx, -hy, -hz)),
            solid.add_vertex(Vec3::new(hx, hy, -hz)),
            solid.add_vertex(Vec3::new(-hx, hy, -hz)),
            solid.add_vertex(Vec3::new(-hx, -hy, hz)),
            solid.add_vertex(Vec3::new(hx, -hy, hz)),
            solid.add_vertex(Vec3::new(hx, hy, hz)),
            solid.add_vertex(Vec3::new(-hx, hy, hz)),
        ];

        // Every face cycle is counter-clockwise as seen from outside.
        let face_cycles = [
            [v[0], v[3], v[2], v[1]], // -Z
            [v[4], v[5], v[6], v[7]], // +Z
            [v[0], v[1], v[5], v[4]], // -Y
            [v[1], v[2], v[6], v[5]], // +X
            [v[2], v[3], v[7], v[6]], // +Y
            [v[3], v[0], v[4], v[7]], // -X
        ];

        for cycle in face_cycles {
            solid.add_planar_face(shell, &cycle);
        }

        solid
    }

    /// A single square lamina. This is intentionally not a closed solid, but
    /// is useful while developing face drawing and planar geometry code.
    pub fn square_lamina(size: f64) -> Solid {
        let mut solid = Solid::new();
        let shell = solid.add_shell();
        let h = size * 0.5;
        let cycle = [
            solid.add_vertex(Vec3::new(-h, -h, 0.0)),
            solid.add_vertex(Vec3::new(h, -h, 0.0)),
            solid.add_vertex(Vec3::new(h, h, 0.0)),
            solid.add_vertex(Vec3::new(-h, h, 0.0)),
        ];
        let plane = Plane::from_points(
            solid.vertex(cycle[0]).position,
            solid.vertex(cycle[1]).position,
            solid.vertex(cycle[2]).position,
        )
        .expect("square points are non-collinear");
        solid.add_face_with_plane(shell, &cycle, plane);
        solid
    }
}

#[cfg(test)]
mod tests {
    use crate::{Vec3, examples::cuboid, validate_solid};

    #[test]
    fn cuboid_is_valid_closed_manifold() {
        let solid = cuboid(Vec3::new(2.0, 3.0, 4.0));
        validate_solid(&solid).expect("cuboid should be topologically valid");

        assert_eq!(solid.vertices().len(), 8);
        assert_eq!(solid.edges().len(), 12);
        assert_eq!(solid.faces().len(), 6);
        assert_eq!(solid.euler_characteristic(), 2);
    }

    // -----------------------------------------------------------------------
    // Euler operator tests
    // -----------------------------------------------------------------------

    /// mev inserts a spike into a loop; kev is its exact inverse.
    #[test]
    fn mev_kev_roundtrip() {
        let mut solid = cuboid(Vec3::new(2.0, 2.0, 2.0));

        let face = solid.faces()[5].clone(); // top face (+Z)
        let after = solid.loop_ref(face.outer_loop).first_coedge;
        let loop_before = solid.loop_coedges(face.outer_loop).len();

        let (spike_v, spike_e) = solid.mev(after, Vec3::new(0.0, 0.0, 1.5));

        assert_eq!(solid.live_vertices().count(), 9);
        assert_eq!(solid.live_edges().count(), 13);
        assert_eq!(solid.live_faces().count(), 6);
        assert_eq!(solid.loop_coedges(face.outer_loop).len(), loop_before + 2);

        // The forward coedge of the spike ends at spike_v
        let c_fwd = solid
            .edge(spike_e)
            .coedges
            .iter()
            .copied()
            .find(|&c| solid.coedge(c).end == spike_v)
            .unwrap();

        solid.kev(c_fwd);

        assert_eq!(solid.live_vertices().count(), 8);
        assert_eq!(solid.live_edges().count(), 12);
        assert_eq!(solid.loop_coedges(face.outer_loop).len(), loop_before);
        validate_solid(&solid).expect("kev should restore a valid cuboid");
    }

    /// mef splits a quad face into two triangles; kef merges them back.
    #[test]
    fn mef_kef_roundtrip() {
        let mut solid = cuboid(Vec3::new(2.0, 2.0, 2.0));
        validate_solid(&solid).unwrap();

        let face = solid.faces()[0].clone(); // bottom face (-Z)
        let coedges = solid.loop_coedges(face.outer_loop);
        assert_eq!(coedges.len(), 4);

        // Split the quad diagonally: coedge[0].start → coedge[2].start
        let (split_edge, new_face) = solid.mef(coedges[0], coedges[2]);

        assert_eq!(solid.live_edges().count(), 13);
        assert_eq!(solid.live_faces().count(), 7);
        assert_eq!(solid.euler_characteristic(), 2);
        assert_eq!(solid.loop_coedges(solid.faces()[0].outer_loop).len(), 3);
        assert_eq!(solid.loop_coedges(solid.face(new_face).outer_loop).len(), 3);

        solid.kef(split_edge);

        assert_eq!(solid.live_edges().count(), 12);
        assert_eq!(solid.live_faces().count(), 6);
        assert_eq!(solid.euler_characteristic(), 2);
        validate_solid(&solid).expect("kef should restore a valid cuboid");
    }

    /// kemr splits a face's loop into outer + inner (a hole); mekr is its inverse.
    ///
    /// Setup: build a square face with a smaller inner square already attached
    /// as an inner loop (using `add_inner_loop`).  Then run mekr to bridge the
    /// two loops into one combined loop (a "slit").  Then run kemr to separate
    /// them back, restoring the inner loop.
    #[test]
    fn kemr_mekr_roundtrip() {
        use crate::{Vec3, topology::Solid};

        let mut solid = Solid::new();
        let shell = solid.add_shell();

        // Outer boundary (CCW from above): 4 × 4 square in the XY plane.
        let outer = [
            solid.add_vertex(Vec3::new(-2.0, -2.0, 0.0)),
            solid.add_vertex(Vec3::new( 2.0, -2.0, 0.0)),
            solid.add_vertex(Vec3::new( 2.0,  2.0, 0.0)),
            solid.add_vertex(Vec3::new(-2.0,  2.0, 0.0)),
        ];
        let face_id = solid.add_planar_face(shell, &outer);

        // Inner boundary (CW from above, i.e. reversed): 1 × 1 square.
        let inner = [
            solid.add_vertex(Vec3::new(-0.5,  0.5, 0.0)),
            solid.add_vertex(Vec3::new( 0.5,  0.5, 0.0)),
            solid.add_vertex(Vec3::new( 0.5, -0.5, 0.0)),
            solid.add_vertex(Vec3::new(-0.5, -0.5, 0.0)),
        ];
        let inner_loop = solid.add_inner_loop(face_id, &inner);

        assert_eq!(solid.faces()[0].inner_loops.len(), 1);
        let edge_count_before = solid.live_edges().count();

        // mekr: bridge outer loop to inner loop, absorbing the inner loop.
        let outer_rep = solid.loop_ref(solid.faces()[0].outer_loop).first_coedge;
        let inner_rep = solid.loop_ref(inner_loop).first_coedge;
        let v_outer = solid.coedge(outer_rep).start;
        let bridge_e = solid.mekr(outer_rep, inner_rep);

        assert!(solid.faces()[0].inner_loops.is_empty(), "mekr should kill the inner loop");
        assert_eq!(solid.live_edges().count(), edge_count_before + 1);

        // kemr: split the slit back into outer + inner.
        // The bridge edge's forward coedge starts at v_outer.
        let [b0, b1] = solid.edge(bridge_e).coedges;
        let c_kemr = if solid.coedge(b0).start == v_outer { b0 } else { b1 };
        let restored_loop = solid.kemr(c_kemr);

        assert_eq!(solid.faces()[0].inner_loops.len(), 1, "kemr should restore the inner loop");
        assert_eq!(solid.live_edges().count(), edge_count_before, "kemr should restore edge count");
        assert!(solid.faces()[0].inner_loops.contains(&restored_loop));
    }
}
