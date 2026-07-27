pub mod algorithms;
pub mod error;
pub mod geometry;
pub mod io;
pub mod mesh;
pub mod normalize;
pub mod tolerance;
pub mod topology;
pub mod validate;

pub use error::KernelError;
pub use normalize::NormalizationReport;

use geometry::GeometryStore;
use topology::Topology;

/// The top-level kernel type: pure incidence topology + attached geometry.
#[derive(Clone, Debug)]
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

    /// Export as a Wavefront OBJ string for quick mesh inspection.
    pub fn export_obj_debug(&self) -> String {
        io::obj::export_obj(self)
    }

    /// Serialize the full kernel state as a JSON string for post-mortem analysis.
    pub fn export_json_debug(&self) -> String {
        io::json::export_json(self)
    }
}

impl Default for Kernel {
    fn default() -> Self {
        Self::new()
    }
}
