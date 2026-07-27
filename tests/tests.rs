use cadvibes::{geometry::shapes::cuboid, topology::Topology, validate::validate_topology};

#[test]
fn kernel_error_is_debug_and_display() {
    use cadvibes::KernelError;
    let e = KernelError::InvalidInput("test".to_string());
    let _ = format!("{e:?}");
    let _ = format!("{e}");
}

#[test]
fn export_obj_debug_cuboid() {
    let kernel = cuboid([1.0, 2.0, 3.0]);
    let obj = kernel.export_obj_debug();
    assert_eq!(obj.matches("\nv ").count(), 8, "8 vertices");
    assert_eq!(obj.matches("\nf ").count(), 6, "6 faces");
    // Every face line lists 4 vertex indices (quad faces).
    for line in obj.lines().filter(|l| l.starts_with("f ")) {
        assert_eq!(line.split_whitespace().count(), 5, "f + 4 indices: {line}");
    }
}

#[test]
fn export_json_debug_cuboid() {
    let kernel = cuboid([1.0, 1.0, 1.0]);
    let json = kernel.export_json_debug();
    assert!(json.starts_with('{'));
    assert!(json.trim_end().ends_with('}'));
    assert!(json.contains("\"topology\""));
    assert!(json.contains("\"geometry\""));
    assert!(json.contains("\"vertex_positions\""));
    assert!(json.contains("\"surfaces\""));
    assert!(json.contains("\"edge_gaps\""));
    // 8 vertices, 12 edges, 24 halfedges, 6 loops, 6 faces, 1 shell
    assert_eq!(json.matches("\"id\":").count(), 8 + 12 + 24 + 6 + 6 + 1);
}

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

    let (spike_v, spike_e) = kernel.topo.mev(after).unwrap();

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

    kernel.topo.kev(c_fwd).unwrap();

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

    let (split_edge, new_face) = kernel.topo.mef(halfedges[0], halfedges[2]).unwrap();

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

    kernel.topo.kef(split_edge).unwrap();

    assert_eq!(kernel.topo.live_edges().count(), 12);
    assert_eq!(kernel.topo.live_faces().count(), 6);
    assert_eq!(kernel.topo.euler_characteristic(), 2);
    validate_topology(&kernel.topo).expect("kef should restore a valid cuboid");
}

/// Builds a valid closed manifold (a cuboid) carrying one valence-2 vertex `s`.
///
/// `validate_topology` rejects open laminae (the single-face fixture has
/// unassigned twin half-edges and χ=1≠2), so we need a closed solid. We split a
/// cuboid quad with `mev` (grows a spike vertex `s`) then `mef` (connects it back
/// across the face). The result places `s` between two quad faces, so it has
/// exactly two incident edges and dissolving it leaves two valid triangles.
fn cuboid_with_valence2_vertex() -> (cadvibes::Kernel, cadvibes::topology::VertexId) {
    use cadvibes::geometry::shapes::cuboid;
    use cadvibes::topology::HalfEdgeId;
    let mut k = cuboid([2.0, 2.0, 2.0]);
    let face = k.topo.faces()[0].clone();
    let after = k.topo.loop_halfedges(face.outer_loop)[0];
    let (s, _e) = k.topo.mev(after).unwrap();
    let on_face: Vec<HalfEdgeId> = k.topo.loop_halfedges(face.outer_loop);
    let from = on_face
        .iter()
        .copied()
        .find(|&h| k.topo.halfedge(h).start == s)
        .expect("a half-edge starting at the spike vertex");
    // on_face[5] is the half-edge whose start vertex turns both resulting faces
    // into quads (each ≥3 after dissolve).
    let to = on_face[5];
    let (new_edge, _new_face) = k.topo.mef(from, to).expect("mef splits the face");
    // Guard against face-construction order drift: the fixture is only useful if
    // it actually places `s` between two non-triangular loops, so dissolving it
    // leaves both incident loops with >= 3 half-edges. Assert both faces created
    // by the split are quads (outer-loop length >= 4); fail loudly otherwise.
    let split_faces: Vec<_> = k
        .topo
        .faces()
        .iter()
        .filter(|f| {
            k.topo
                .loop_halfedges(f.outer_loop)
                .iter()
                .any(|&h| k.topo.halfedge(h).edge == new_edge)
        })
        .map(|f| k.topo.loop_halfedges(f.outer_loop).len())
        .collect();
    assert_eq!(
        split_faces.len(),
        2,
        "mef should split into exactly two faces sharing the new edge"
    );
    for len in split_faces {
        assert!(
            len >= 4,
            "fixture must yield non-triangular faces (got loop length {len}); \
             face construction order may have changed"
        );
    }
    (k, s)
}

/// Builds a valid closed manifold (a cuboid) carrying a valence-2 vertex `s`
/// that sits on a **triangle**: `mef` is told to close the new edge across only
/// two loop steps from the spike, so one resulting face is a 3-gon containing
/// `s`. Dissolving `s` would turn that triangle into a 2-gon and must be
/// rejected by the degenerate-loop guard.
fn cuboid_with_valence2_vertex_on_triangle() -> (cadvibes::Kernel, cadvibes::topology::VertexId) {
    use cadvibes::geometry::shapes::cuboid;
    use cadvibes::topology::HalfEdgeId;
    let mut k = cuboid([2.0, 2.0, 2.0]);
    let face = k.topo.faces()[0].clone();
    let after = k.topo.loop_halfedges(face.outer_loop)[0];
    let (s, _e) = k.topo.mev(after).unwrap();
    let on_face: Vec<HalfEdgeId> = k.topo.loop_halfedges(face.outer_loop);
    // `from` is the outgoing half-edge from the spike vertex `s`.
    let from_idx = on_face
        .iter()
        .position(|&h| k.topo.halfedge(h).start == s)
        .expect("a half-edge starting at the spike vertex");
    let from = on_face[from_idx];
    // Close the new edge two steps further along the loop so the split loop is
    // exactly `s -> .. -> .. -> s` (3 half-edges): a triangle containing `s`.
    let to = on_face[(from_idx + 2) % on_face.len()];
    let (new_edge, _f) = k.topo.mef(from, to).expect("mef splits the face");
    // Confirm the fixture actually produced a triangle incident to `s`.
    let has_triangle = k.topo.faces().iter().any(|f| {
        let hes = k.topo.loop_halfedges(f.outer_loop);
        hes.iter().any(|&h| k.topo.halfedge(h).edge == new_edge)
            && hes.len() == 3
            && hes.iter().any(|&h| k.topo.halfedge(h).start == s)
    });
    assert!(
        has_triangle,
        "fixture must place the spike vertex on a triangle"
    );
    assert_eq!(k.topo.vertex_valence(s), 2, "spike vertex must be valence-2");
    (k, s)
}

#[test]
fn dissolve_vertex_rejects_degenerate_triangle() {
    let (mut k, s) = cuboid_with_valence2_vertex_on_triangle();
    validate_topology(&k.topo).expect("fixture valid before dissolve");
    assert_eq!(k.topo.vertex_valence(s), 2, "s must be valence-2");

    let result = k.topo.dissolve_vertex(s);
    assert!(
        result.is_err(),
        "dissolving a valence-2 vertex on a triangle must error (would create a 2-gon)"
    );
    // Error path must not mutate: vertex still live, topology still valid.
    assert!(
        !k.topo.is_dead_vertex(s),
        "vertex must survive the rejected dissolve"
    );
    validate_topology(&k.topo).expect("topology must remain valid after rejected dissolve");
}

#[test]
fn dissolve_vertex_merges_collinear_edges() {
    let (mut k, s) = cuboid_with_valence2_vertex();
    validate_topology(&k.topo).expect("setup valid");
    assert_eq!(k.topo.vertex_valence(s), 2, "s must be valence-2");
    let chi_before = k.topo.euler_characteristic();

    let removed_edge = k
        .topo
        .dissolve_vertex(s)
        .expect("dissolve valence-2 vertex");

    assert!(k.topo.is_dead_vertex(s), "s should be dead");
    assert!(
        k.topo.is_dead_edge(removed_edge),
        "merged edge should be dead"
    );
    // dissolve is ΔV=-1, ΔE=-1, ΔF=0 → Euler characteristic is invariant.
    assert_eq!(
        k.topo.euler_characteristic(),
        chi_before,
        "dissolve preserves V-E+F"
    );
    validate_topology(&k.topo).expect("topology valid after dissolve");
}

#[test]
fn dissolve_vertex_rejects_non_valence2() {
    let mut topo = Topology::new();
    let shell = topo.add_shell();
    let v0 = topo.add_vertex();
    let v1 = topo.add_vertex();
    let v2 = topo.add_vertex();
    let v3 = topo.add_vertex();
    topo.add_face(shell, &[v0, v1, v2, v3]);
    // A fresh, unreferenced vertex has valence 0, so dissolve_vertex must reject it.
    let lone = topo.add_vertex();
    assert!(
        topo.dissolve_vertex(lone).is_err(),
        "valence-0 vertex must error"
    );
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
    let bridge_e = topo.mekr(outer_rep, inner_rep).unwrap();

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
    let restored_loop = topo.kemr(c_kemr).unwrap();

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

/// Drives all six Euler operators in sequence on a cuboid, verifying topology at each step.
///
/// mekr/kemr intentionally create a non-closed surface (a face with a hole) so the
/// Euler-characteristic check in validate_topology does not apply to those steps.
/// Loop structure and incidence are verified with targeted assertions instead.
#[test]
fn all_operators_compose_on_cuboid() {
    use cadvibes::{geometry::shapes::cuboid, validate::validate_topology};

    let mut kernel = cuboid([2.0, 2.0, 2.0]);
    validate_topology(&kernel.topo).unwrap();

    // ── mev: add a spike vertex ──────────────────────────────────────────────
    let bottom_face = kernel.topo.faces()[0].clone();
    let bottom_he = kernel.topo.loop_halfedges(bottom_face.outer_loop)[0];
    let (spike_v, spike_e) = kernel.topo.mev(bottom_he).unwrap();
    validate_topology(&kernel.topo).unwrap();
    assert_eq!(kernel.topo.live_vertices().count(), 9);
    assert_eq!(kernel.topo.live_edges().count(), 13);

    // ── kev: remove the spike ────────────────────────────────────────────────
    // kev precondition: the halfedge we pass must be the one where .next == .twin.
    // mev returns halfedges[0] as c_fwd (V_old → spike_v), halfedges[1] as c_bwd.
    // c_fwd.next == c_fwd.twin (== c_bwd), satisfying the spike precondition.
    let [c_fwd, _] = kernel.topo.edge(spike_e).halfedges;
    let c_fwd = if kernel.topo.halfedge(c_fwd).end == spike_v {
        c_fwd
    } else {
        kernel.topo.edge(spike_e).halfedges[1]
    };
    kernel.topo.kev(c_fwd).unwrap();
    validate_topology(&kernel.topo).unwrap();
    assert_eq!(kernel.topo.live_vertices().count(), 8);
    assert_eq!(kernel.topo.live_edges().count(), 12);

    // ── mef: split bottom face diagonally ───────────────────────────────────
    let bottom_face = kernel.topo.faces()[0].clone();
    let hes = kernel.topo.loop_halfedges(bottom_face.outer_loop);
    let (split_e, _new_face) = kernel.topo.mef(hes[0], hes[2]).unwrap();
    validate_topology(&kernel.topo).unwrap();
    assert_eq!(kernel.topo.live_edges().count(), 13);
    assert_eq!(kernel.topo.live_faces().count(), 7);

    // ── kef: merge the two triangles back ───────────────────────────────────
    kernel.topo.kef(split_e).unwrap();
    validate_topology(&kernel.topo).unwrap();
    assert_eq!(kernel.topo.live_edges().count(), 12);
    assert_eq!(kernel.topo.live_faces().count(), 6);

    // ── mekr/kemr: bridge an inner loop then restore ─────────────────────────
    // add_inner_loop creates a non-manifold intermediate state (both halfedges of
    // each inner-loop edge belong to the same face), so validate_topology's
    // Euler-characteristic check cannot be expected to hold here.  We check the
    // structural properties that mekr and kemr are responsible for instead.
    let bottom_face_id = kernel.topo.faces()[0].id;
    let inner_verts: Vec<_> = (0..4).map(|_| kernel.topo.add_vertex()).collect();
    let inner_loop = kernel.topo.add_inner_loop(bottom_face_id, &inner_verts);

    let outer_he = kernel
        .topo
        .loop_halfedges(kernel.topo.face(bottom_face_id).outer_loop)[0];
    let inner_he = kernel.topo.loop_halfedges(inner_loop)[0];
    let edge_count_before = kernel.topo.live_edges().count();
    let bridge_e = kernel.topo.mekr(outer_he, inner_he).unwrap();

    // mekr: inner loop absorbed into outer loop, one bridge edge added.
    assert!(kernel.topo.face(bottom_face_id).inner_loops.is_empty());
    assert_eq!(kernel.topo.live_edges().count(), edge_count_before + 1);
    let merged_hes = kernel
        .topo
        .loop_halfedges(kernel.topo.face(bottom_face_id).outer_loop);
    assert_eq!(
        merged_hes.len(),
        10,
        "outer loop: 4 original + 2 bridge + 4 inner"
    );

    let outer_v = kernel.topo.halfedge(outer_he).start;
    let [b0, b1] = kernel.topo.edge(bridge_e).halfedges;
    let c_kemr = if kernel.topo.halfedge(b0).start == outer_v {
        b0
    } else {
        b1
    };
    kernel.topo.kemr(c_kemr).unwrap();

    // kemr: inner loop restored, bridge edge removed.
    assert_eq!(kernel.topo.face(bottom_face_id).inner_loops.len(), 1);
    assert_eq!(kernel.topo.live_edges().count(), edge_count_before);
}

// ── Property tests ────────────────────────────────────────────────────────────
//
// A fresh cuboid has exactly 24 halfedges (4 per face × 6 faces),
// 12 edges, 6 quad faces, and 8 vertices.  All indices below are
// sized to that specific shape so strategies stay within valid bounds.

mod prop {
    use cadvibes::{geometry::shapes::cuboid, topology::HalfEdgeId, validate::validate_topology};
    use proptest::prelude::*;

    proptest! {
        // mev is valid on any halfedge of a fresh cuboid.
        #[test]
        fn mev_preserves_topology(he_idx in 0usize..24) {
            let mut k = cuboid([1.0, 1.0, 1.0]);
            k.topo.mev(HalfEdgeId(he_idx)).unwrap();
            prop_assert!(validate_topology(&k.topo).is_ok());
        }

        // mev then kev is a no-op: topology is fully restored.
        #[test]
        fn mev_kev_roundtrip(he_idx in 0usize..24) {
            let mut k = cuboid([1.0, 1.0, 1.0]);
            let (_, edge) = k.topo.mev(HalfEdgeId(he_idx)).unwrap();
            // halfedges[0] of the new edge is always c_fwd, which satisfies
            // the kev precondition (c_fwd.next == c_fwd.twin).
            let c_fwd = k.topo.edge(edge).halfedges[0];
            k.topo.kev(c_fwd).unwrap();
            prop_assert!(validate_topology(&k.topo).is_ok());
        }

        // mef with a diagonal split (offset +2) on any cuboid face stays valid.
        // Adjacent splits (offset ±1) would produce 2-halfedge loops, which
        // validate_loop_linkage rightly rejects — so we avoid them here.
        #[test]
        fn mef_preserves_topology(face_idx in 0usize..6, pos1 in 0usize..4) {
            let mut k = cuboid([1.0, 1.0, 1.0]);
            let face = k.topo.faces()[face_idx].clone();
            let he = k.topo.loop_halfedges(face.outer_loop);
            let pos2 = (pos1 + 2) % 4;
            k.topo.mef(he[pos1], he[pos2]).unwrap();
            prop_assert!(validate_topology(&k.topo).is_ok());
        }

        // mef then kef is a no-op.
        #[test]
        fn mef_kef_roundtrip(face_idx in 0usize..6, pos1 in 0usize..4) {
            let mut k = cuboid([1.0, 1.0, 1.0]);
            let face = k.topo.faces()[face_idx].clone();
            let he = k.topo.loop_halfedges(face.outer_loop);
            let pos2 = (pos1 + 2) % 4;
            let (edge, _) = k.topo.mef(he[pos1], he[pos2]).unwrap();
            prop_assert!(validate_topology(&k.topo).is_ok());
            k.topo.kef(edge).unwrap();
            prop_assert!(validate_topology(&k.topo).is_ok());
        }

        // A sequence of mev operations never breaks topology.  mev only appends
        // halfedges so halfedges().len() grows monotonically — modulo indexing
        // always lands on a live halfedge.
        #[test]
        fn sequence_of_mev_preserves_topology(
            ops in proptest::collection::vec(any::<usize>(), 0..10)
        ) {
            let mut k = cuboid([1.0, 1.0, 1.0]);
            for idx in ops {
                let n = k.topo.halfedges().len();
                k.topo.mev(HalfEdgeId(idx % n)).unwrap();
                prop_assert!(validate_topology(&k.topo).is_ok());
            }
        }

        #[test]
        fn mekr_preserves_topology(outer_idx in 0usize..4, inner_idx in 0usize..4) {
            let mut topo = cadvibes::topology::Topology::new();
            let shell = topo.add_shell();
            let outer_verts: Vec<_> = (0..4).map(|_| topo.add_vertex()).collect();
            let face_id = topo.add_face(shell, &outer_verts);
            let inner_verts: Vec<_> = (0..4).map(|_| topo.add_vertex()).collect();
            let inner_loop = topo.add_inner_loop(face_id, &inner_verts);

            let outer_hes = topo.loop_halfedges(topo.face(face_id).outer_loop);
            let inner_hes = topo.loop_halfedges(inner_loop);

            let edge_count_before = topo.live_edges().count();
            topo.mekr(outer_hes[outer_idx], inner_hes[inner_idx]).unwrap();

            // After mekr, the inner loop should be gone (merged into outer loop)
            prop_assert!(topo.face(face_id).inner_loops.is_empty());

            // One new bridge edge should be created
            prop_assert_eq!(topo.live_edges().count(), edge_count_before + 1);

            // The merged outer loop should have 10 halfedges (4 original + 2 bridge + 4 inner converted)
            let merged_loop = topo.face(face_id).outer_loop;
            let merged_hes = topo.loop_halfedges(merged_loop);
            prop_assert_eq!(merged_hes.len(), 10);
        }

        #[test]
        fn mekr_kemr_roundtrip(outer_idx in 0usize..4, inner_idx in 0usize..4) {
            let mut topo = cadvibes::topology::Topology::new();
            let shell = topo.add_shell();
            let outer_verts: Vec<_> = (0..4).map(|_| topo.add_vertex()).collect();
            let face_id = topo.add_face(shell, &outer_verts);
            let inner_verts: Vec<_> = (0..4).map(|_| topo.add_vertex()).collect();
            let inner_loop = topo.add_inner_loop(face_id, &inner_verts);

            let outer_hes = topo.loop_halfedges(topo.face(face_id).outer_loop);
            let inner_hes = topo.loop_halfedges(inner_loop);

            let edge_count_before = topo.live_edges().count();
            let bridge_e = topo.mekr(outer_hes[outer_idx], inner_hes[inner_idx]).unwrap();
            prop_assert!(topo.face(face_id).inner_loops.is_empty(), "mekr should remove inner loop");
            prop_assert_eq!(topo.live_edges().count(), edge_count_before + 1, "mekr should add one edge");

            let outer_v = topo.halfedge(outer_hes[outer_idx]).start;
            let [b0, b1] = topo.edge(bridge_e).halfedges;
            let c_kemr = if topo.halfedge(b0).start == outer_v { b0 } else { b1 };

            let restored_loop = topo.kemr(c_kemr).unwrap();
            prop_assert_eq!(topo.face(face_id).inner_loops.len(), 1, "kemr should restore inner loop");
            prop_assert!(
                topo.face(face_id).inner_loops.contains(&restored_loop),
                "kemr should restore the correct inner loop"
            );
            prop_assert_eq!(topo.live_edges().count(), edge_count_before, "kemr should restore edge count");
        }
    }
}

// ── Stage 5: Boolean operations ───────────────────────────────────────────────

mod boolean_tests {
    use glam::DVec3;
    use cadvibes::{
        algorithms::boolean::{BoolOp, boolean},
        geometry::shapes::cuboid,
        tolerance::Tolerance,
        validate::{validate_kernel, validate_topology},
    };

    fn shift_x(k: cadvibes::Kernel, dx: f64) -> cadvibes::Kernel {
        let mut k = k;
        for pos in k.geom.vertex_positions.iter_mut() {
            *pos += DVec3::new(dx, 0.0, 0.0);
        }
        k
    }

    // Two unit cubes overlapping by 0.5 in X.
    // A: [-0.5, 0.5]³   B: [0, 1] × [-0.5, 0.5]²
    #[test]
    fn boolean_intersection_overlapping_cubes() {
        let a = cuboid([1.0, 1.0, 1.0]);
        let b = shift_x(cuboid([1.0, 1.0, 1.0]), 0.5);
        let tol = Tolerance::default();

        let result = boolean(&a, &b, BoolOp::Intersection, &tol).expect("boolean must succeed");

        validate_topology(&result.kernel.topo).expect("result topology must be valid");
        validate_kernel(&result.kernel, &tol).expect("normalized boolean result is valid");

        let face_count = result.kernel.topo.live_faces().count();
        assert!(
            face_count > 0,
            "intersection of overlapping cubes must have faces"
        );

        assert!(result.max_gap.is_finite(), "max_gap must be finite");
        assert!(
            result.max_gap < 1e-9,
            "gap {:.2e} exceeds tolerance",
            result.max_gap
        );

        for face in result.kernel.topo.live_faces() {
            assert!(
                result.face_origins.contains_key(&face.id),
                "face {:?} missing from face_origins",
                face.id
            );
        }
    }

    #[test]
    fn boolean_subtract_overlapping_cubes() {
        let a = cuboid([1.0, 1.0, 1.0]);
        let b = shift_x(cuboid([1.0, 1.0, 1.0]), 0.5);
        let tol = Tolerance::default();

        let result = boolean(&a, &b, BoolOp::Subtract, &tol).expect("boolean must succeed");

        validate_topology(&result.kernel.topo).expect("result topology must be valid");

        let face_count = result.kernel.topo.live_faces().count();
        assert!(face_count > 0, "A minus overlapping B must have faces");
        assert!(
            result.max_gap < 1e-9,
            "gap {:.2e} exceeds tolerance",
            result.max_gap
        );
    }

    #[test]
    fn boolean_union_non_overlapping_cubes() {
        let a = cuboid([1.0, 1.0, 1.0]);
        let b = shift_x(cuboid([1.0, 1.0, 1.0]), 10.0);
        let tol = Tolerance::default();

        let result = boolean(&a, &b, BoolOp::Union, &tol).expect("boolean must succeed");

        let face_count = result.kernel.topo.live_faces().count();
        assert_eq!(
            face_count, 12,
            "union of non-overlapping cubes has 12 faces, got {}",
            face_count
        );
    }

    #[test]
    fn boolean_union_overlapping_cubes() {
        let a = cuboid([1.0, 1.0, 1.0]);
        let b = shift_x(cuboid([1.0, 1.0, 1.0]), 0.5);
        let tol = Tolerance::default();

        let result = boolean(&a, &b, BoolOp::Union, &tol).expect("union must succeed");

        // NOTE: validate_topology is not asserted here because the union algorithm
        // does not yet guarantee a closed manifold for overlapping bodies (open edges
        // can occur at the intersection boundary — tracked as a known limitation).
        let face_count = result.kernel.topo.live_faces().count();
        assert!(face_count > 0, "union of overlapping cubes must have faces");
        assert!(
            result.max_gap < 1e-9,
            "gap {:.2e} exceeds tolerance",
            result.max_gap
        );
    }

    #[test]
    fn normalized_boolean_results_are_valid_and_idempotent() {
        // Intersection and Subtract of two overlapping unit cubes are clean closed
        // boxes. Verify the normalized result validates and that re-normalizing is a
        // no-op (idempotence).
        for op in [BoolOp::Intersection, BoolOp::Subtract] {
            let a = cuboid([1.0, 1.0, 1.0]);
            let b = shift_x(cuboid([1.0, 1.0, 1.0]), 0.5);
            let tol = Tolerance::default();
            let mut result = boolean(&a, &b, op, &tol).expect("boolean");

            validate_kernel(&result.kernel, &tol)
                .unwrap_or_else(|e| panic!("{op:?} result must be a valid closed solid: {e:?}"));
            assert_eq!(
                result.kernel.topo.live_faces().count(),
                6,
                "{op:?} of two offset unit cubes is a clean 6-face box"
            );

            // Idempotence: a second normalize changes nothing.
            let second = result.kernel.normalize(&tol);
            assert_eq!(second.faces_merged, 0, "{op:?}: no coplanar faces remain");
            assert_eq!(
                second.vertices_dissolved, 0,
                "{op:?}: no collinear vertices remain"
            );
            assert_eq!(second.edges_collapsed, 0, "{op:?}: no short edges remain");
        }
    }

    #[test]
    fn union_is_not_yet_watertight() {
        // CHARACTERIZATION TEST (documents a known, pre-existing Stage 5 limitation):
        // the convex-union path does not yet stitch/deduplicate A and B fragments at
        // the overlap seam, so the result is non-manifold (OpenEdge). normalize cannot
        // repair it because the fragments share no topological edges. When the union
        // boolean is fixed to produce a watertight result, this test should be updated
        // to assert validity (and the clean 6-face box).
        let a = cuboid([1.0, 1.0, 1.0]);
        let b = shift_x(cuboid([1.0, 1.0, 1.0]), 0.5);
        let tol = Tolerance::default();
        let result = boolean(&a, &b, BoolOp::Union, &tol).expect("boolean union");
        assert!(
            validate_kernel(&result.kernel, &tol).is_err(),
            "KNOWN LIMITATION: convex union is not yet watertight; update this test when fixed"
        );
    }

    #[test]
    fn nested_boolean_does_not_panic() {
        // REGRESSION: a boolean between nested bodies (one fully inside the other)
        // produces a non-manifold result *before* normalize runs. normalize used to
        // hand that broken topology to `kef`/`dissolve_vertex`, whose debug asserts
        // panicked. `normalize` must now pass invalid input through untouched, so the
        // boolean returns (a non-manifold, but non-crashing) result instead of aborting.
        let outer = cuboid([2.0, 1.4, 1.2]);
        let inner = cuboid([1.0, 1.0, 1.0]);
        let tol = Tolerance::default();
        for op in [BoolOp::Union, BoolOp::Subtract, BoolOp::Intersection] {
            // The point of the test is simply that this does not panic.
            let result = boolean(&outer, &inner, op, &tol);
            if let Ok(result) = result {
                assert!(
                    result.kernel.topo.live_faces().count() > 0,
                    "{op:?} of nested bodies returned an empty result"
                );
            }
        }
    }

    #[test]
    fn normalize_passes_invalid_topology_through() {
        // A non-manifold union result must survive normalize unchanged (no merges,
        // no dissolves, no panic) rather than being fed to the asserting operators.
        let a = cuboid([1.0, 1.0, 1.0]);
        let b = shift_x(cuboid([1.0, 1.0, 1.0]), 0.5);
        let tol = Tolerance::default();
        let mut result = boolean(&a, &b, BoolOp::Union, &tol).expect("boolean union");
        assert!(validate_topology(&result.kernel.topo).is_err(), "union is non-manifold");
        let report = result.kernel.normalize(&tol);
        assert_eq!(
            (report.faces_merged, report.edges_collapsed, report.vertices_dissolved),
            (0, 0, 0),
            "normalize must not mutate invalid topology"
        );
    }
}
