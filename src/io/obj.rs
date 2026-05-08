use std::collections::HashMap;
use std::fmt::Write;

use glam::DVec3;

use crate::Kernel;

/// Export `kernel` as a Wavefront OBJ string for quick mesh inspection.
///
/// Only live faces and their outer loops are emitted; inner loops (holes) are
/// not representable in the base OBJ format.  Vertex indices are remapped to
/// the 1-based scheme OBJ requires.  If a vertex has no position attached,
/// `0 0 0` is emitted as a safe fallback.
pub fn export_obj(kernel: &Kernel) -> String {
    let topo = &kernel.topo;
    let geom = &kernel.geom;
    let mut buf = String::new();

    writeln!(
        buf,
        "# kernel debug export  vertices={}  edges={}  faces={}",
        topo.live_vertices().count(),
        topo.live_edges().count(),
        topo.live_faces().count(),
    )
    .unwrap();

    // Emit live vertices; build a 1-based index remap for face listings.
    let mut vid_to_obj: HashMap<usize, usize> = HashMap::new();
    let mut next_obj = 1usize;
    for v in topo.live_vertices() {
        let p = geom
            .vertex_positions
            .get(v.id.0)
            .copied()
            .unwrap_or(DVec3::ZERO);
        writeln!(buf, "v {} {} {}", p.x, p.y, p.z).unwrap();
        vid_to_obj.insert(v.id.0, next_obj);
        next_obj += 1;
    }

    for face in topo.live_faces() {
        let verts = topo.loop_vertices(face.outer_loop);
        let indices: Vec<_> = verts.iter().map(|v| vid_to_obj[&v.0].to_string()).collect();
        writeln!(buf, "f {}", indices.join(" ")).unwrap();
    }

    buf
}
