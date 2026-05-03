use std::collections::HashSet;
use std::fmt::Write;

use crate::topology::Topology;

/// Render `topo` as a Graphviz DOT digraph.
///
/// Nodes are half-edges, grouped into sub-clusters by loop and face.
/// Blue arrows = `next` chain; red dashed arrows = `twin` pairs.
/// Paste the output into <https://dreampuf.github.io/GraphvizOnline/> or run
/// `dot -Tsvg out.dot > out.svg` to inspect topology visually.
pub fn dump_dot(topo: &Topology) -> String {
    let mut buf = String::new();
    let mut live_he: HashSet<usize> = HashSet::new();

    writeln!(buf, "digraph topology {{").unwrap();
    writeln!(buf, r#"  graph [rankdir=LR fontname="monospace"];"#).unwrap();
    writeln!(
        buf,
        r#"  node  [shape=box fontname="monospace" fontsize=9];"#
    )
    .unwrap();
    writeln!(buf, r#"  edge  [fontname="monospace" fontsize=8];"#).unwrap();

    for face in topo.live_faces() {
        writeln!(buf, "\n  subgraph cluster_F{} {{", face.id.0).unwrap();
        writeln!(buf, r#"    label="F{}";"#, face.id.0).unwrap();
        writeln!(buf, "    style=dashed; color=gray50;").unwrap();

        let all_loops = std::iter::once(face.outer_loop).chain(face.inner_loops.iter().copied());
        for loop_id in all_loops {
            let is_outer = loop_id == face.outer_loop;
            let (kind, fill, border) = if is_outer {
                ("outer", "lightblue", "blue")
            } else {
                ("inner", "lightyellow", "orange")
            };

            writeln!(buf, "    subgraph cluster_L{} {{", loop_id.0).unwrap();
            writeln!(buf, r#"      label="L{} ({kind})";"#, loop_id.0).unwrap();
            writeln!(
                buf,
                r#"      style=filled; fillcolor={fill}; color={border};"#
            )
            .unwrap();

            for he_id in topo.loop_halfedges(loop_id) {
                let he = topo.halfedge(he_id);
                writeln!(
                    buf,
                    r#"      HE{} [label="HE{}\nV{}->V{}"];"#,
                    he_id.0, he_id.0, he.start.0, he.end.0
                )
                .unwrap();
                live_he.insert(he_id.0);
            }

            writeln!(buf, "    }}").unwrap();
        }

        writeln!(buf, "  }}").unwrap();
    }

    // Halfedges not in any live face (pending assignment or from dead faces).
    let orphans: Vec<usize> = (0..topo.halfedges().len())
        .filter(|i| !live_he.contains(i))
        .collect();
    if !orphans.is_empty() {
        writeln!(buf, "\n  subgraph cluster_orphan {{").unwrap();
        writeln!(buf, r#"    label="unassigned"; style=dotted; color=red;"#).unwrap();
        for i in &orphans {
            let he = &topo.halfedges()[*i];
            writeln!(
                buf,
                r#"    HE{} [label="HE{}\nV{}->V{}" color=red];"#,
                i, i, he.start.0, he.end.0
            )
            .unwrap();
        }
        writeln!(buf, "  }}").unwrap();
    }

    let mut live_sorted: Vec<usize> = live_he.iter().copied().collect();
    live_sorted.sort_unstable();

    writeln!(buf, "\n  // next chain").unwrap();
    for &i in &live_sorted {
        let next = topo.halfedges()[i].next.0;
        writeln!(buf, "  HE{} -> HE{} [color=blue];", i, next).unwrap();
    }

    writeln!(buf, "\n  // twin pairs").unwrap();
    let mut seen_twins: HashSet<(usize, usize)> = HashSet::new();
    for &i in &live_sorted {
        let twin = topo.halfedges()[i].twin.0;
        let key = if i < twin { (i, twin) } else { (twin, i) };
        if seen_twins.insert(key) {
            writeln!(
                buf,
                "  HE{} -> HE{} [color=red dir=both style=dashed constraint=false];",
                i, twin
            )
            .unwrap();
        }
    }

    writeln!(buf, "}}").unwrap();
    buf
}
