#[allow(dead_code)]
#[derive(Clone, Copy, Debug)]
pub struct Tolerance {
    pub vertex_merge: f64,
    pub edge_collapse: f64,
    pub surface_distance: f64,
    /// Max (1 - n1·n2) for two face normals to count as coplanar.
    pub coplanar_normal: f64,
}

impl Default for Tolerance {
    fn default() -> Self {
        Self {
            vertex_merge: 1e-6,
            edge_collapse: 1e-6,
            surface_distance: 1e-6,
            coplanar_normal: 1e-6,
        }
    }
}
