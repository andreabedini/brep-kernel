use glam::DVec3;

use crate::{
    Kernel,
    geometry::{
        Interval, Plane,
        curve::{Curve, EvaluateCurve, Line},
    },
};

/// Builds a closed, outward-oriented cuboid centered at the origin.
///
/// `size` is `[width, height, depth]` in X/Y/Z.
pub fn cuboid(size: [f64; 3]) -> Kernel {
    let hx = size[0] * 0.5;
    let hy = size[1] * 0.5;
    let hz = size[2] * 0.5;

    let mut kernel = Kernel::new();
    let shell = kernel.topo.add_shell();

    // Add 8 vertices (geometry attached below).
    let v: [_; 8] = std::array::from_fn(|_| kernel.topo.add_vertex());

    // Positions — indexed so v[i].0 == i.
    let positions = [
        DVec3::new(-hx, -hy, -hz), // 0 left-front-bottom
        DVec3::new(hx, -hy, -hz),  // 1 right-front-bottom
        DVec3::new(hx, hy, -hz),   // 2 right-back-bottom
        DVec3::new(-hx, hy, -hz),  // 3 left-back-bottom
        DVec3::new(-hx, -hy, hz),  // 4 left-front-top
        DVec3::new(hx, -hy, hz),   // 5 right-front-top
        DVec3::new(hx, hy, hz),    // 6 right-back-top
        DVec3::new(-hx, hy, hz),   // 7 left-back-top
    ];
    for pos in positions {
        kernel.geom.push_vertex_position(pos);
    }

    // Face cycles — CCW when viewed from outside (outward normal by right-hand rule).
    let face_cycles: [[usize; 4]; 6] = [
        [0, 3, 2, 1], // -Z (bottom), normal = -Z
        [4, 5, 6, 7], // +Z (top),    normal = +Z
        [0, 1, 5, 4], // -Y (front),  normal = -Y
        [2, 3, 7, 6], // +Y (back),   normal = +Y
        [1, 2, 6, 5], // +X (right),  normal = +X
        [0, 4, 7, 3], // -X (left),   normal = -X
    ];

    for cycle_indices in face_cycles {
        let cycle: Vec<_> = cycle_indices.iter().map(|&i| v[i]).collect();
        let face_id = kernel.topo.add_face(shell, &cycle);

        let p0 = positions[cycle_indices[0]];
        let p1 = positions[cycle_indices[1]];
        let p2 = positions[cycle_indices[2]];
        let plane = Plane::from_points(p0, p1, p2).expect("face vertices must be non-collinear");
        debug_assert_eq!(face_id.0, kernel.geom.surfaces.len());
        kernel.geom.push_face_plane(plane);
    }

    // Attach a Line curve + gap to every edge (in EdgeId order).
    for edge in kernel.topo.edges() {
        let p0 = positions[edge.vertices[0].0];
        let p1 = positions[edge.vertices[1].0];
        let line = Line::through(p0, p1).expect("cuboid edges must be non-degenerate");
        let len = (p1 - p0).length();
        let interval = Interval::new(0.0, len);
        kernel.geom.push_edge_curve(Curve::Line(line), interval);
        let gap = (line.point_at(interval.start) - p0).length();
        kernel.geom.push_edge_gap(gap);
    }

    kernel
}

/// A single square lamina. Not a closed solid; useful while developing planar
/// geometry and face-drawing code.
pub fn square_lamina(size: f64) -> Kernel {
    let h = size * 0.5;

    let mut kernel = Kernel::new();
    let shell = kernel.topo.add_shell();

    let v: [_; 4] = std::array::from_fn(|_| kernel.topo.add_vertex());

    let positions = [
        DVec3::new(-h, -h, 0.0),
        DVec3::new(h, -h, 0.0),
        DVec3::new(h, h, 0.0),
        DVec3::new(-h, h, 0.0),
    ];
    for pos in positions {
        kernel.geom.push_vertex_position(pos);
    }

    let face_id = kernel.topo.add_face(shell, &v);

    // Use [2,0,1] ordering to get the correct +Z outward normal.
    let plane = Plane::from_points(positions[2], positions[0], positions[1])
        .expect("square lamina vertices are non-collinear");
    debug_assert_eq!(face_id.0, kernel.geom.surfaces.len());
    kernel.geom.push_face_plane(plane);

    for edge in kernel.topo.edges() {
        let p0 = positions[edge.vertices[0].0];
        let p1 = positions[edge.vertices[1].0];
        let line = Line::through(p0, p1).expect("lamina edges must be non-degenerate");
        let len = (p1 - p0).length();
        let interval = Interval::new(0.0, len);
        kernel.geom.push_edge_curve(Curve::Line(line), interval);
        kernel.geom.push_edge_gap(0.0);
    }

    kernel
}
