use kernel::{geometry::shapes::cuboid, topology::Topology, validate::validate_topology};

#[test]
fn dump_dot_topology_cuboid() {
    let kernel = cuboid([1.0, 1.0, 1.0]);
    let dot = kernel.dump_dot_topology();
    assert!(dot.starts_with("digraph topology {"));
    // 6 face clusters, 12 loop clusters (one per face), 24 half-edges in live set
    assert_eq!(dot.matches("subgraph cluster_F").count(), 6);
    assert_eq!(dot.matches("subgraph cluster_L").count(), 6);
    assert_eq!(dot.matches("[color=blue]").count(), 24);
    // 12 edges → 12 twin pairs
    assert_eq!(dot.matches("dir=both").count(), 12);
    assert!(
        !dot.contains("cluster_orphan"),
        "cuboid should have no unassigned halfedges"
    );
}

#[test]
fn cuboid_is_valid_closed_manifold() {
    let kernel = cuboid([2.0, 3.0, 4.0]);
    validate_topology(&kernel.topo).expect("cuboid should be topologically valid");

    assert_eq!(kernel.topo.vertices().len(), 8);
    assert_eq!(kernel.topo.edges().len(), 12);
    assert_eq!(kernel.topo.faces().len(), 6);
    assert_eq!(kernel.topo.euler_characteristic(), 2);
}

// ── Euler operator tests ─────────────────────────────────────────────────

/// mev inserts a spike into a loop; kev is its exact inverse.
#[test]
fn mev_kev_roundtrip() {
    let mut kernel = cuboid([2.0, 2.0, 2.0]);

    let face = kernel.topo.faces()[5].clone();
    let after = kernel.topo.loop_ref(face.outer_loop).first_halfedge;
    let loop_before = kernel.topo.loop_halfedges(face.outer_loop).len();

    let (spike_v, spike_e) = kernel.topo.mev(after);

    assert_eq!(kernel.topo.live_vertices().count(), 9);
    assert_eq!(kernel.topo.live_edges().count(), 13);
    assert_eq!(kernel.topo.live_faces().count(), 6);
    assert_eq!(
        kernel.topo.loop_halfedges(face.outer_loop).len(),
        loop_before + 2
    );

    let c_fwd = kernel
        .topo
        .edge(spike_e)
        .halfedges
        .iter()
        .copied()
        .find(|&c| kernel.topo.halfedge(c).end == spike_v)
        .unwrap();

    kernel.topo.kev(c_fwd);

    assert_eq!(kernel.topo.live_vertices().count(), 8);
    assert_eq!(kernel.topo.live_edges().count(), 12);
    assert_eq!(
        kernel.topo.loop_halfedges(face.outer_loop).len(),
        loop_before
    );
    validate_topology(&kernel.topo).expect("kev should restore a valid cuboid");
}

/// mef splits a quad face into two triangles; kef merges them back.
#[test]
fn mef_kef_roundtrip() {
    let mut kernel = cuboid([2.0, 2.0, 2.0]);
    validate_topology(&kernel.topo).unwrap();

    let face = kernel.topo.faces()[0].clone();
    let halfedges = kernel.topo.loop_halfedges(face.outer_loop);
    assert_eq!(halfedges.len(), 4);

    let (split_edge, new_face) = kernel.topo.mef(halfedges[0], halfedges[2]);

    assert_eq!(kernel.topo.live_edges().count(), 13);
    assert_eq!(kernel.topo.live_faces().count(), 7);
    assert_eq!(kernel.topo.euler_characteristic(), 2);
    assert_eq!(
        kernel
            .topo
            .loop_halfedges(kernel.topo.faces()[0].outer_loop)
            .len(),
        3
    );
    assert_eq!(
        kernel
            .topo
            .loop_halfedges(kernel.topo.face(new_face).outer_loop)
            .len(),
        3
    );

    kernel.topo.kef(split_edge);

    assert_eq!(kernel.topo.live_edges().count(), 12);
    assert_eq!(kernel.topo.live_faces().count(), 6);
    assert_eq!(kernel.topo.euler_characteristic(), 2);
    validate_topology(&kernel.topo).expect("kef should restore a valid cuboid");
}

/// kemr splits a face's loop into outer + inner; mekr is its inverse.
#[test]
fn kemr_mekr_roundtrip() {
    let mut topo = Topology::new();
    let shell = topo.add_shell();

    let outer = [
        topo.add_vertex(),
        topo.add_vertex(),
        topo.add_vertex(),
        topo.add_vertex(),
    ];
    let face_id = topo.add_face(shell, &outer);

    let inner = [
        topo.add_vertex(),
        topo.add_vertex(),
        topo.add_vertex(),
        topo.add_vertex(),
    ];
    let inner_loop = topo.add_inner_loop(face_id, &inner);

    assert_eq!(topo.faces()[0].inner_loops.len(), 1);
    let edge_count_before = topo.live_edges().count();

    let outer_rep = topo.loop_ref(topo.faces()[0].outer_loop).first_halfedge;
    let inner_rep = topo.loop_ref(inner_loop).first_halfedge;
    let v_outer = topo.halfedge(outer_rep).start;
    let bridge_e = topo.mekr(outer_rep, inner_rep);

    assert!(
        topo.faces()[0].inner_loops.is_empty(),
        "mekr should kill the inner loop"
    );
    assert_eq!(topo.live_edges().count(), edge_count_before + 1);

    let [b0, b1] = topo.edge(bridge_e).halfedges;
    let c_kemr = if topo.halfedge(b0).start == v_outer {
        b0
    } else {
        b1
    };
    let restored_loop = topo.kemr(c_kemr);

    assert_eq!(
        topo.faces()[0].inner_loops.len(),
        1,
        "kemr should restore the inner loop"
    );
    assert_eq!(
        topo.live_edges().count(),
        edge_count_before,
        "kemr should restore edge count"
    );
    assert!(topo.faces()[0].inner_loops.contains(&restored_loop));
}
