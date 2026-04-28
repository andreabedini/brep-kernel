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
    pub fn square_lamina(size: f32) -> Solid {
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
}
