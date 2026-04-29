use crate::{Kernel, geometry::Vec3, topology::*};

#[derive(Clone, Debug, Default)]
pub struct DisplayMesh {
    pub vertices: Vec<Vec3>,
    pub triangles: Vec<[usize; 3]>,
    pub triangle_faces: Vec<FaceId>,
    pub segments: Vec<[usize; 2]>,
    pub segment_edges: Vec<EdgeId>,
}

impl DisplayMesh {
    pub fn from_kernel(kernel: &Kernel) -> Self {
        let topo = &kernel.topo;
        let geom = &kernel.geom;

        let vertices = topo
            .vertices()
            .iter()
            .map(|v| geom.vertex_position(v.id))
            .collect();

        let mut triangles = Vec::new();
        let mut triangle_faces = Vec::new();
        let mut segments = Vec::new();
        let mut segment_edges = Vec::new();

        for face in topo.faces() {
            let loop_vertices = topo.loop_vertices(face.outer_loop);
            if loop_vertices.len() >= 3 {
                let anchor = loop_vertices[0].0;
                for index in 1..loop_vertices.len() - 1 {
                    triangles.push([anchor, loop_vertices[index].0, loop_vertices[index + 1].0]);
                    triangle_faces.push(face.id);
                }
            }
        }

        for edge in topo.edges() {
            segments.push([edge.vertices[0].0, edge.vertices[1].0]);
            segment_edges.push(edge.id);
        }

        Self {
            vertices,
            triangles,
            triangle_faces,
            segments,
            segment_edges,
        }
    }
}
