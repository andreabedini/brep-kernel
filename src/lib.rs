pub mod geometry;
pub mod io;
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

    /// Render the half-edge topology as a Graphviz DOT digraph string.
    ///
    /// See [`io::dot::dump_dot`] for output format details.
    pub fn dump_dot_topology(&self) -> String {
        io::dot::dump_dot(&self.topo)
    }
}

impl Default for Kernel {
    fn default() -> Self {
        Self::new()
    }
}
