pub mod geometry;
pub mod mesh;
pub mod tolerance;
pub mod topology;
pub mod validate;

use geometry::GeometryStore;
use topology::Topology;

/// The top-level kernel type: pure incidence topology + attached geometry.
pub struct Kernel {
    pub topo: Topology,
    pub geom: GeometryStore,
}

impl Kernel {
    pub fn new() -> Self {
        Self {
            topo: Topology::new(),
            geom: GeometryStore::new(),
        }
    }
}

impl Default for Kernel {
    fn default() -> Self {
        Self::new()
    }
}
