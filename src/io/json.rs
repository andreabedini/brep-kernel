use std::fmt::Write;

use crate::{Kernel, geometry::surface::Surface};

/// Serialize the full kernel state as a JSON string for post-mortem analysis.
///
/// Topology and geometry are kept in separate top-level objects, mirroring the
/// code structure.  Dead entities are included with `"dead": true` so operator
/// bugs that fail to tombstone correctly are immediately visible.
pub fn export_json(kernel: &Kernel) -> String {
    let topo = &kernel.topo;
    let geom = &kernel.geom;
    let mut buf = String::new();

    writeln!(buf, "{{").unwrap();

    // ── topology ─────────────────────────────────────────────────────────────
    writeln!(buf, "  \"topology\": {{").unwrap();

    // vertices
    write!(buf, "    \"vertices\": [").unwrap();
    for (i, v) in topo.vertices().iter().enumerate() {
        let he = v
            .incident_halfedge
            .map(|h| h.0.to_string())
            .unwrap_or_else(|| "null".to_string());
        sep(&mut buf, i);
        write!(buf, "{{\"id\":{}, \"incident_halfedge\":{}}}", v.id.0, he).unwrap();
    }
    writeln!(buf, "],").unwrap();

    // edges
    write!(buf, "    \"edges\": [").unwrap();
    for (i, e) in topo.edges().iter().enumerate() {
        let dead = topo.is_dead_edge(e.id);
        sep(&mut buf, i);
        write!(
            buf,
            "{{\"id\":{}, \"dead\":{}, \"vertices\":[{},{}], \"halfedges\":[{},{}]}}",
            e.id.0,
            dead,
            e.vertices[0].0,
            e.vertices[1].0,
            e.halfedges[0].0,
            e.halfedges[1].0,
        )
        .unwrap();
    }
    writeln!(buf, "],").unwrap();

    // halfedges
    write!(buf, "    \"halfedges\": [").unwrap();
    for (i, he) in topo.halfedges().iter().enumerate() {
        let dead = topo.is_dead_edge(he.edge);
        sep(&mut buf, i);
        write!(
            buf,
            "{{\"id\":{}, \"dead\":{}, \"edge\":{}, \"start\":{}, \"end\":{}, \
             \"face\":{}, \"loop\":{}, \"twin\":{}, \"next\":{}, \"prev\":{}}}",
            i,
            dead,
            he.edge.0,
            he.start.0,
            he.end.0,
            opt(he.face.0),
            opt(he.loop_id.0),
            he.twin.0,
            he.next.0,
            he.prev.0,
        )
        .unwrap();
    }
    writeln!(buf, "],").unwrap();

    // loops
    write!(buf, "    \"loops\": [").unwrap();
    for (i, l) in topo.loops().iter().enumerate() {
        sep(&mut buf, i);
        write!(
            buf,
            "{{\"id\":{}, \"face\":{}, \"first_halfedge\":{}}}",
            i, l.face.0, l.first_halfedge.0,
        )
        .unwrap();
    }
    writeln!(buf, "],").unwrap();

    // faces
    write!(buf, "    \"faces\": [").unwrap();
    for (i, f) in topo.faces().iter().enumerate() {
        let dead = topo.is_dead_face(f.id);
        let inner: Vec<_> = f.inner_loops.iter().map(|l| l.0.to_string()).collect();
        sep(&mut buf, i);
        write!(
            buf,
            "{{\"id\":{}, \"dead\":{}, \"shell\":{}, \"outer_loop\":{}, \"inner_loops\":[{}]}}",
            f.id.0,
            dead,
            f.shell.0,
            f.outer_loop.0,
            inner.join(","),
        )
        .unwrap();
    }
    writeln!(buf, "],").unwrap();

    // shells
    write!(buf, "    \"shells\": [").unwrap();
    for (i, s) in topo.shells().iter().enumerate() {
        let faces: Vec<_> = s.faces.iter().map(|f| f.0.to_string()).collect();
        sep(&mut buf, i);
        write!(buf, "{{\"id\":{}, \"faces\":[{}]}}", s.id.0, faces.join(",")).unwrap();
    }
    writeln!(buf, "]").unwrap();

    writeln!(buf, "  }},").unwrap();

    // ── geometry ─────────────────────────────────────────────────────────────
    writeln!(buf, "  \"geometry\": {{").unwrap();

    write!(buf, "    \"vertex_positions\": [").unwrap();
    for (i, p) in geom.vertex_positions.iter().enumerate() {
        sep(&mut buf, i);
        write!(buf, "[{}, {}, {}]", p.x, p.y, p.z).unwrap();
    }
    writeln!(buf, "],").unwrap();

    write!(buf, "    \"surfaces\": [").unwrap();
    for (i, s) in geom.surfaces.iter().enumerate() {
        sep(&mut buf, i);
        write!(buf, "\"{}\"", surface_tag(s)).unwrap();
    }
    writeln!(buf, "],").unwrap();

    write!(buf, "    \"edge_gaps\": [").unwrap();
    for (i, g) in geom.edge_gaps.iter().enumerate() {
        sep(&mut buf, i);
        write!(buf, "{}", g).unwrap();
    }
    writeln!(buf, "]").unwrap();

    writeln!(buf, "  }}").unwrap();
    writeln!(buf, "}}").unwrap();
    buf
}

fn sep(buf: &mut String, i: usize) {
    if i == 0 {
        buf.push_str("\n      ");
    } else {
        buf.push_str(",\n      ");
    }
}

fn surface_tag(s: &Surface) -> &'static str {
    match s {
        Surface::Plane(_)    => "Plane",
        Surface::Cylinder(_) => "Cylinder",
        Surface::Cone(_)     => "Cone",
        Surface::Sphere(_)   => "Sphere",
        Surface::Torus(_)    => "Torus",
    }
}

fn opt(id: usize) -> String {
    if id == usize::MAX {
        "null".to_string()
    } else {
        id.to_string()
    }
}
