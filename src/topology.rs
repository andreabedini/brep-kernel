use std::collections::{HashMap, HashSet};

use crate::math::{Plane, Vec3};

macro_rules! id_type {
    ($name:ident) => {
        #[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
        pub struct $name(pub usize);
    };
}

id_type!(VertexId);
id_type!(EdgeId);
id_type!(CoedgeId);
id_type!(LoopId);
id_type!(FaceId);
id_type!(ShellId);
id_type!(SolidId);

#[derive(Clone, Debug)]
pub struct Vertex {
    pub id: VertexId,
    pub position: Vec3,
    pub tolerance: f64,
    pub incident_coedge: Option<CoedgeId>,
}

#[derive(Clone, Debug)]
pub struct Edge {
    pub id: EdgeId,
    pub vertices: [VertexId; 2],
    pub coedges: [CoedgeId; 2],
    /// Euclidean distance between the geometric endpoints of the two coedges.
    /// Zero for a watertight edge; positive for a tolerant one.
    pub gap: f64,
    pub tolerance: f64,
}

#[derive(Clone, Debug)]
pub struct Coedge {
    pub id: CoedgeId,
    pub edge: EdgeId,
    pub start: VertexId,
    pub end: VertexId,
    pub face: FaceId,
    pub loop_id: LoopId,
    pub twin: CoedgeId,
    pub next: CoedgeId,
    pub prev: CoedgeId,
}

#[derive(Clone, Debug)]
pub struct Loop {
    pub id: LoopId,
    pub face: FaceId,
    pub first_coedge: CoedgeId,
}

#[derive(Clone, Debug)]
pub struct Face {
    pub id: FaceId,
    pub shell: ShellId,
    pub outer_loop: LoopId,
    pub inner_loops: Vec<LoopId>,
    pub plane: Plane,
    pub tolerance: f64,
}

#[derive(Clone, Debug)]
pub struct Shell {
    pub id: ShellId,
    pub faces: Vec<FaceId>,
}

#[derive(Clone, Debug)]
pub struct Solid {
    id: SolidId,
    pub model_tolerance: f64,
    vertices: Vec<Vertex>,
    edges: Vec<Edge>,
    coedges: Vec<Coedge>,
    loops: Vec<Loop>,
    faces: Vec<Face>,
    shells: Vec<Shell>,
    edge_lookup: HashMap<(VertexId, VertexId), EdgeId>,
    /// Entities killed by Euler operators. They remain in the Vec for stable
    /// ID addressing but are logically absent from the solid.
    dead_vertices: HashSet<VertexId>,
    dead_edges: HashSet<EdgeId>,
    dead_coedges: HashSet<CoedgeId>,
    dead_loops: HashSet<LoopId>,
    dead_faces: HashSet<FaceId>,
}

impl Solid {
    pub fn new() -> Self {
        Self {
            id: SolidId(0),
            model_tolerance: 1.0e-6,
            vertices: Vec::new(),
            edges: Vec::new(),
            coedges: Vec::new(),
            loops: Vec::new(),
            faces: Vec::new(),
            shells: Vec::new(),
            edge_lookup: HashMap::new(),
            dead_vertices: HashSet::new(),
            dead_edges: HashSet::new(),
            dead_coedges: HashSet::new(),
            dead_loops: HashSet::new(),
            dead_faces: HashSet::new(),
        }
    }

    pub fn id(&self) -> SolidId {
        self.id
    }

    pub fn add_vertex(&mut self, position: Vec3) -> VertexId {
        let id = VertexId(self.vertices.len());
        self.vertices.push(Vertex {
            id,
            position,
            tolerance: self.model_tolerance,
            incident_coedge: None,
        });
        id
    }

    pub fn add_shell(&mut self) -> ShellId {
        let id = ShellId(self.shells.len());
        self.shells.push(Shell {
            id,
            faces: Vec::new(),
        });
        id
    }

    pub fn add_planar_face(&mut self, shell: ShellId, cycle: &[VertexId]) -> FaceId {
        assert!(
            cycle.len() >= 3,
            "a planar face needs at least three vertices"
        );
        let plane = Plane::from_points(
            self.vertex(cycle[0]).position,
            self.vertex(cycle[1]).position,
            self.vertex(cycle[2]).position,
        )
        .expect("face cycle must start with three non-collinear vertices");
        self.add_face_with_plane(shell, cycle, plane)
    }

    pub fn add_face_with_plane(
        &mut self,
        shell: ShellId,
        cycle: &[VertexId],
        plane: Plane,
    ) -> FaceId {
        assert!(
            cycle.len() >= 3,
            "a face loop needs at least three vertices"
        );
        assert!(shell.0 < self.shells.len(), "shell id out of range");

        let face = FaceId(self.faces.len());
        let loop_id = LoopId(self.loops.len());
        let mut loop_coedges = Vec::with_capacity(cycle.len());

        self.faces.push(Face {
            id: face,
            shell,
            outer_loop: loop_id,
            inner_loops: Vec::new(),
            plane,
            tolerance: self.model_tolerance,
        });
        self.shells[shell.0].faces.push(face);

        for window in cycle
            .iter()
            .copied()
            .zip(cycle.iter().copied().cycle().skip(1))
            .take(cycle.len())
        {
            let coedge = self.upsert_directed_edge(window.0, window.1, face, loop_id);
            loop_coedges.push(coedge);
        }

        for index in 0..loop_coedges.len() {
            let current = loop_coedges[index];
            let next = loop_coedges[(index + 1) % loop_coedges.len()];
            let prev = loop_coedges[(index + loop_coedges.len() - 1) % loop_coedges.len()];
            self.coedges[current.0].next = next;
            self.coedges[current.0].prev = prev;
        }

        self.loops.push(Loop {
            id: loop_id,
            face,
            first_coedge: loop_coedges[0],
        });

        face
    }

    pub fn loop_vertices(&self, loop_id: LoopId) -> Vec<VertexId> {
        let first = self.loop_ref(loop_id).first_coedge;
        let mut vertices = Vec::new();
        let mut current = first;
        loop {
            let coedge = self.coedge(current);
            vertices.push(coedge.start);
            current = coedge.next;
            if current == first {
                break;
            }
        }
        vertices
    }

    pub fn loop_coedges(&self, loop_id: LoopId) -> Vec<CoedgeId> {
        let first = self.loop_ref(loop_id).first_coedge;
        let mut coedges = Vec::new();
        let mut current = first;
        loop {
            coedges.push(current);
            current = self.coedge(current).next;
            if current == first {
                break;
            }
        }
        coedges
    }

    pub fn euler_characteristic(&self) -> isize {
        let v = self.vertices.len() - self.dead_vertices.len();
        let e = self.edges.len() - self.dead_edges.len();
        let f = self.faces.len() - self.dead_faces.len();
        v as isize - e as isize + f as isize
    }

    /// Iterator over vertices that have not been killed by a Euler operator.
    pub fn live_vertices(&self) -> impl Iterator<Item = &Vertex> + '_ {
        self.vertices.iter().filter(|v| !self.dead_vertices.contains(&v.id))
    }

    /// Iterator over edges that have not been killed by a Euler operator.
    pub fn live_edges(&self) -> impl Iterator<Item = &Edge> + '_ {
        self.edges.iter().filter(|e| !self.dead_edges.contains(&e.id))
    }

    /// Iterator over faces that have not been killed by a Euler operator.
    pub fn live_faces(&self) -> impl Iterator<Item = &Face> + '_ {
        self.faces.iter().filter(|f| !self.dead_faces.contains(&f.id))
    }

    pub fn vertex(&self, id: VertexId) -> &Vertex {
        &self.vertices[id.0]
    }

    pub fn edge(&self, id: EdgeId) -> &Edge {
        &self.edges[id.0]
    }

    pub fn coedge(&self, id: CoedgeId) -> &Coedge {
        &self.coedges[id.0]
    }

    pub fn loop_ref(&self, id: LoopId) -> &Loop {
        &self.loops[id.0]
    }

    pub fn face(&self, id: FaceId) -> &Face {
        &self.faces[id.0]
    }

    pub fn vertices(&self) -> &[Vertex] {
        &self.vertices
    }

    pub fn edges(&self) -> &[Edge] {
        &self.edges
    }

    pub fn coedges(&self) -> &[Coedge] {
        &self.coedges
    }

    pub fn loops(&self) -> &[Loop] {
        &self.loops
    }

    pub fn faces(&self) -> &[Face] {
        &self.faces
    }

    pub fn shells(&self) -> &[Shell] {
        &self.shells
    }

    /// Add an inner (hole) loop to an existing face.
    ///
    /// `cycle` lists the vertices of the inner boundary in the order they
    /// should be traversed.  By convention, when the face's outer loop is
    /// counter-clockwise as seen from outside, the inner loop should be
    /// clockwise — but the kernel does not enforce this; callers are
    /// responsible for consistent orientation.
    pub fn add_inner_loop(&mut self, face_id: FaceId, cycle: &[VertexId]) -> LoopId {
        assert!(
            cycle.len() >= 3,
            "an inner loop needs at least three vertices"
        );
        let loop_id = LoopId(self.loops.len());
        let mut loop_coedges = Vec::with_capacity(cycle.len());

        for (start, end) in cycle
            .iter()
            .copied()
            .zip(cycle.iter().copied().cycle().skip(1))
            .take(cycle.len())
        {
            let coedge = self.upsert_directed_edge(start, end, face_id, loop_id);
            loop_coedges.push(coedge);
        }

        for index in 0..loop_coedges.len() {
            let current = loop_coedges[index];
            let next = loop_coedges[(index + 1) % loop_coedges.len()];
            let prev = loop_coedges[(index + loop_coedges.len() - 1) % loop_coedges.len()];
            self.coedges[current.0].next = next;
            self.coedges[current.0].prev = prev;
        }

        self.loops.push(Loop {
            id: loop_id,
            face: face_id,
            first_coedge: loop_coedges[0],
        });
        self.faces[face_id.0].inner_loops.push(loop_id);

        loop_id
    }

    // -----------------------------------------------------------------------
    // Euler operators
    //
    // Each operator maintains the half-edge invariants and updates
    // `edge_lookup`.  Kill operators mark entities dead rather than
    // removing them from their Vecs so that existing IDs remain valid.
    // -----------------------------------------------------------------------

    /// **mev** — Make Edge-Vertex.
    ///
    /// Inserts a new vertex at `position` and a new edge from `after.end`
    /// to that vertex, splicing both coedges of the edge into the loop
    /// immediately after `after`.
    ///
    /// ΔV = +1, ΔE = +1, ΔF = 0
    pub fn mev(&mut self, after: CoedgeId, position: Vec3) -> (VertexId, EdgeId) {
        let face_id = self.coedges[after.0].face;
        let loop_id = self.coedges[after.0].loop_id;
        let start_v = self.coedges[after.0].end;
        let old_next = self.coedges[after.0].next;

        let new_v = self.add_vertex(position);
        let edge_id = EdgeId(self.edges.len());
        let c_fwd = CoedgeId(self.coedges.len());
        let c_bwd = CoedgeId(self.coedges.len() + 1);

        self.edges.push(Edge {
            id: edge_id,
            vertices: [start_v, new_v],
            coedges: [c_fwd, c_bwd],
            gap: 0.0,
            tolerance: self.model_tolerance,
        });
        // c_fwd: start_v → new_v  (the "outbound" half)
        self.coedges.push(Coedge {
            id: c_fwd,
            edge: edge_id,
            start: start_v,
            end: new_v,
            face: face_id,
            loop_id,
            twin: c_bwd,
            prev: after,
            next: c_bwd,
        });
        // c_bwd: new_v → start_v  (the "return" half)
        self.coedges.push(Coedge {
            id: c_bwd,
            edge: edge_id,
            start: new_v,
            end: start_v,
            face: face_id,
            loop_id,
            twin: c_fwd,
            prev: c_fwd,
            next: old_next,
        });

        self.coedges[after.0].next = c_fwd;
        self.coedges[old_next.0].prev = c_bwd;

        self.edge_lookup.insert((start_v, new_v), edge_id);
        self.edge_lookup.insert((new_v, start_v), edge_id);
        self.vertices[new_v.0].incident_coedge = Some(c_fwd);

        (new_v, edge_id)
    }

    /// **mef** — Make Edge-Face.
    ///
    /// Splits the face containing `from_coedge` and `to_coedge` (which
    /// must be in the same loop) by inserting a new edge from
    /// `from_coedge.start` to `to_coedge.start`.
    ///
    /// The original face keeps the sub-loop containing the new forward
    /// coedge (which goes `from → to`).  A new face is created for the
    /// sub-loop containing the new backward coedge.
    ///
    /// ΔV = 0, ΔE = +1, ΔF = +1
    pub fn mef(&mut self, from_coedge: CoedgeId, to_coedge: CoedgeId) -> (EdgeId, FaceId) {
        debug_assert_ne!(from_coedge, to_coedge, "mef: from and to coedges must be distinct");

        let orig_face_id = self.coedges[from_coedge.0].face;
        let orig_loop_id = self.coedges[from_coedge.0].loop_id;
        debug_assert_eq!(
            self.coedges[to_coedge.0].face, orig_face_id,
            "mef: both coedges must be on the same face"
        );
        debug_assert!(
            self.faces[orig_face_id.0].inner_loops.is_empty(),
            "mef: splitting a face with inner loops is not yet supported"
        );

        let plane = self.faces[orig_face_id.0].plane;
        let shell = self.faces[orig_face_id.0].shell;
        let v_from = self.coedges[from_coedge.0].start;
        let v_to = self.coedges[to_coedge.0].start;
        let from_prev = self.coedges[from_coedge.0].prev;
        let to_prev = self.coedges[to_coedge.0].prev;

        let new_face_id = FaceId(self.faces.len());
        let new_loop_id = LoopId(self.loops.len());
        let edge_id = EdgeId(self.edges.len());
        let c_fwd = CoedgeId(self.coedges.len());   // v_from → v_to, in orig face
        let c_bwd = CoedgeId(self.coedges.len() + 1); // v_to → v_from, in new face

        self.edges.push(Edge {
            id: edge_id,
            vertices: [v_from, v_to],
            coedges: [c_fwd, c_bwd],
            gap: 0.0,
            tolerance: self.model_tolerance,
        });
        // Sub-loop 1 (orig): c_fwd → to_coedge → … → from_prev → c_fwd
        self.coedges.push(Coedge {
            id: c_fwd,
            edge: edge_id,
            start: v_from,
            end: v_to,
            face: orig_face_id,
            loop_id: orig_loop_id,
            twin: c_bwd,
            prev: from_prev,
            next: to_coedge,
        });
        // Sub-loop 2 (new): c_bwd → from_coedge → … → to_prev → c_bwd
        self.coedges.push(Coedge {
            id: c_bwd,
            edge: edge_id,
            start: v_to,
            end: v_from,
            face: new_face_id,
            loop_id: new_loop_id,
            twin: c_fwd,
            prev: to_prev,
            next: from_coedge,
        });

        // Re-link existing coedges
        self.coedges[from_prev.0].next = c_fwd;
        self.coedges[to_coedge.0].prev = c_fwd;
        self.coedges[to_prev.0].next = c_bwd;
        self.coedges[from_coedge.0].prev = c_bwd;

        // Move sub-loop 2 coedges to the new face/loop.
        // Traverse from c_bwd (already set) through to from_prev.
        let mut current = from_coedge;
        loop {
            self.coedges[current.0].face = new_face_id;
            self.coedges[current.0].loop_id = new_loop_id;
            if current == to_prev {
                break;
            }
            current = self.coedges[current.0].next;
        }

        // Update the original loop to start at c_fwd (always valid)
        self.loops[orig_loop_id.0].first_coedge = c_fwd;

        self.loops.push(Loop {
            id: new_loop_id,
            face: new_face_id,
            first_coedge: c_bwd,
        });
        self.faces.push(Face {
            id: new_face_id,
            shell,
            outer_loop: new_loop_id,
            inner_loops: Vec::new(),
            plane,
            tolerance: self.model_tolerance,
        });
        self.shells[shell.0].faces.push(new_face_id);

        self.edge_lookup.insert((v_from, v_to), edge_id);
        self.edge_lookup.insert((v_to, v_from), edge_id);

        (edge_id, new_face_id)
    }

    /// **kev** — Kill Edge-Vertex.
    ///
    /// Removes the spike whose forward coedge is `coedge`.  Precondition:
    /// `coedge.next == coedge.twin` (the vertex at `coedge.end` is only
    /// reachable via this edge).
    ///
    /// ΔV = -1, ΔE = -1, ΔF = 0
    pub fn kev(&mut self, coedge: CoedgeId) {
        let twin = self.coedges[coedge.0].twin;
        debug_assert_eq!(
            self.coedges[coedge.0].next, twin,
            "kev: coedge.next must equal its twin (spike precondition)"
        );

        let edge_id = self.coedges[coedge.0].edge;
        let dead_v = self.coedges[coedge.0].end;
        let prev = self.coedges[coedge.0].prev;
        let after = self.coedges[twin.0].next;

        // Re-link, skipping the spike
        self.coedges[prev.0].next = after;
        self.coedges[after.0].prev = prev;

        let v0 = self.coedges[coedge.0].start;
        let v1 = self.coedges[coedge.0].end;
        self.edge_lookup.remove(&(v0, v1));
        self.edge_lookup.remove(&(v1, v0));

        self.dead_coedges.insert(coedge);
        self.dead_coedges.insert(twin);
        self.dead_edges.insert(edge_id);
        self.dead_vertices.insert(dead_v);
    }

    /// **kef** — Kill Edge-Face.
    ///
    /// Merges the two faces adjacent to `edge` into a single face.  The
    /// face associated with `edge.coedges[1]` is removed; its boundary
    /// coedges are absorbed into the loop of `edge.coedges[0]`'s face.
    ///
    /// ΔV = 0, ΔE = -1, ΔF = -1
    pub fn kef(&mut self, edge: EdgeId) -> FaceId {
        let [c0, c1] = self.edges[edge.0].coedges;
        let face0 = self.coedges[c0.0].face;
        let face1 = self.coedges[c1.0].face;
        let loop0 = self.coedges[c0.0].loop_id;
        let loop1 = self.coedges[c1.0].loop_id;
        debug_assert_ne!(face0, face1, "kef: coedges must be on different faces");

        let c0_prev = self.coedges[c0.0].prev;
        let c0_next = self.coedges[c0.0].next;
        let c1_prev = self.coedges[c1.0].prev;
        let c1_next = self.coedges[c1.0].next;

        // Collect coedges from face1's loop (excluding c1) before re-linking.
        let mut face1_coedges: Vec<CoedgeId> = Vec::new();
        let mut cur = c1_next;
        loop {
            if cur == c1 {
                break;
            }
            face1_coedges.push(cur);
            cur = self.coedges[cur.0].next;
        }

        // Stitch: c0_prev → c1_next and c1_prev → c0_next
        self.coedges[c0_prev.0].next = c1_next;
        self.coedges[c1_next.0].prev = c0_prev;
        self.coedges[c1_prev.0].next = c0_next;
        self.coedges[c0_next.0].prev = c1_prev;

        // Re-assign the absorbed coedges to face0/loop0
        for &ce in &face1_coedges {
            self.coedges[ce.0].face = face0;
            self.coedges[ce.0].loop_id = loop0;
        }

        // Ensure loop0 doesn't point to the dying c0
        if self.loops[loop0.0].first_coedge == c0 {
            self.loops[loop0.0].first_coedge = c0_next;
        }

        let v0 = self.coedges[c0.0].start;
        let v1 = self.coedges[c0.0].end;
        self.edge_lookup.remove(&(v0, v1));
        self.edge_lookup.remove(&(v1, v0));

        let shell = self.faces[face0.0].shell;
        self.shells[shell.0].faces.retain(|&f| f != face1);

        self.dead_coedges.insert(c0);
        self.dead_coedges.insert(c1);
        self.dead_edges.insert(edge);
        self.dead_loops.insert(loop1);
        self.dead_faces.insert(face1);

        face1
    }

    /// **kemr** — Kill Edge Make Ring.
    ///
    /// Removes `coedge` (and its twin) from within a face, splitting that
    /// face's loop into an outer loop and a new inner loop (a hole).
    ///
    /// Precondition: both coedges of the edge must belong to the **same
    /// loop** of the **same face**.
    ///
    /// ΔV = 0, ΔE = -1, ΔF = 0, ΔLoops = +1
    pub fn kemr(&mut self, coedge: CoedgeId) -> LoopId {
        let twin = self.coedges[coedge.0].twin;
        let face_id = self.coedges[coedge.0].face;
        let outer_loop_id = self.coedges[coedge.0].loop_id;
        debug_assert_eq!(
            self.coedges[twin.0].face, face_id,
            "kemr: both coedges must share a face"
        );
        debug_assert_eq!(
            self.coedges[twin.0].loop_id, outer_loop_id,
            "kemr: both coedges must share a loop"
        );

        let edge_id = self.coedges[coedge.0].edge;
        let coedge_prev = self.coedges[coedge.0].prev;
        let coedge_next = self.coedges[coedge.0].next;
        let twin_prev = self.coedges[twin.0].prev;
        let twin_next = self.coedges[twin.0].next;

        // Outer loop: … → coedge_prev → twin_next → …
        // Inner loop: coedge_next → … → twin_prev → (wraps back)
        let inner_first = coedge_next;
        let new_loop_id = LoopId(self.loops.len());

        // Re-assign inner loop coedges BEFORE re-linking.  At this point the
        // inner chain still runs inner_first → … → twin_prev → twin, so the
        // traversal terminates cleanly at twin.
        let mut cur = inner_first;
        loop {
            self.coedges[cur.0].loop_id = new_loop_id;
            cur = self.coedges[cur.0].next;
            if cur == twin {
                break;
            }
        }

        // Re-link outer loop
        self.coedges[coedge_prev.0].next = twin_next;
        self.coedges[twin_next.0].prev = coedge_prev;

        // Re-link inner loop (close it into a ring)
        self.coedges[twin_prev.0].next = inner_first;
        self.coedges[inner_first.0].prev = twin_prev;

        // Update outer loop first_coedge if it pointed to one of the dead coedges
        if self.loops[outer_loop_id.0].first_coedge == coedge
            || self.loops[outer_loop_id.0].first_coedge == twin
        {
            self.loops[outer_loop_id.0].first_coedge = twin_next;
        }

        self.loops.push(Loop {
            id: new_loop_id,
            face: face_id,
            first_coedge: inner_first,
        });
        self.faces[face_id.0].inner_loops.push(new_loop_id);

        let v0 = self.coedges[coedge.0].start;
        let v1 = self.coedges[coedge.0].end;
        self.edge_lookup.remove(&(v0, v1));
        self.edge_lookup.remove(&(v1, v0));

        self.dead_coedges.insert(coedge);
        self.dead_coedges.insert(twin);
        self.dead_edges.insert(edge_id);

        new_loop_id
    }

    /// **mekr** — Make Edge Kill Ring.
    ///
    /// Connects an inner loop to the outer loop of the same face by
    /// inserting a new edge, absorbing the inner loop into the outer loop
    /// and removing it from the face's `inner_loops` list.
    ///
    /// `outer_coedge` must be on the outer loop; `inner_coedge` must be
    /// on the inner loop.  The new edge goes from `outer_coedge.start` to
    /// `inner_coedge.start`.
    ///
    /// ΔV = 0, ΔE = +1, ΔF = 0, ΔLoops = -1
    pub fn mekr(&mut self, outer_coedge: CoedgeId, inner_coedge: CoedgeId) -> EdgeId {
        let face_id = self.coedges[outer_coedge.0].face;
        let outer_loop_id = self.coedges[outer_coedge.0].loop_id;
        let inner_loop_id = self.coedges[inner_coedge.0].loop_id;
        debug_assert_ne!(outer_loop_id, inner_loop_id, "mekr: coedges must be on different loops");
        debug_assert_eq!(
            self.coedges[inner_coedge.0].face, face_id,
            "mekr: coedges must be on the same face"
        );

        let v_outer = self.coedges[outer_coedge.0].start;
        let v_inner = self.coedges[inner_coedge.0].start;
        let outer_prev = self.coedges[outer_coedge.0].prev;
        let inner_prev = self.coedges[inner_coedge.0].prev;

        let edge_id = EdgeId(self.edges.len());
        let c_fwd = CoedgeId(self.coedges.len());   // v_outer → v_inner
        let c_bwd = CoedgeId(self.coedges.len() + 1); // v_inner → v_outer

        self.edges.push(Edge {
            id: edge_id,
            vertices: [v_outer, v_inner],
            coedges: [c_fwd, c_bwd],
            gap: 0.0,
            tolerance: self.model_tolerance,
        });
        // Combined loop: … → outer_prev → c_fwd(A→B) → inner_coedge(B→…) → … → inner_prev → c_bwd(B→A) → outer_coedge(A→…) → …
        self.coedges.push(Coedge {
            id: c_fwd,
            edge: edge_id,
            start: v_outer,
            end: v_inner,
            face: face_id,
            loop_id: outer_loop_id,
            twin: c_bwd,
            prev: outer_prev,
            next: inner_coedge,
        });
        self.coedges.push(Coedge {
            id: c_bwd,
            edge: edge_id,
            start: v_inner,
            end: v_outer,
            face: face_id,
            loop_id: outer_loop_id,
            twin: c_fwd,
            prev: inner_prev,
            next: outer_coedge,
        });

        self.coedges[outer_prev.0].next = c_fwd;
        self.coedges[inner_coedge.0].prev = c_fwd;
        self.coedges[inner_prev.0].next = c_bwd;
        self.coedges[outer_coedge.0].prev = c_bwd;

        // Absorb inner loop coedges into the outer loop.
        // Traverse from inner_coedge following next links until we reach c_bwd.
        let mut cur = inner_coedge;
        loop {
            self.coedges[cur.0].loop_id = outer_loop_id;
            cur = self.coedges[cur.0].next;
            if cur == c_bwd {
                break;
            }
        }

        self.dead_loops.insert(inner_loop_id);
        self.faces[face_id.0].inner_loops.retain(|&l| l != inner_loop_id);

        self.edge_lookup.insert((v_outer, v_inner), edge_id);
        self.edge_lookup.insert((v_inner, v_outer), edge_id);

        edge_id
    }

    fn upsert_directed_edge(
        &mut self,
        start: VertexId,
        end: VertexId,
        face: FaceId,
        loop_id: LoopId,
    ) -> CoedgeId {
        assert_ne!(start, end, "zero-length topological edge");

        if let Some(edge) = self.edge_lookup.get(&(start, end)).copied() {
            for candidate in self.edge(edge).coedges {
                let record = self.coedge(candidate);
                if record.start == start && record.end == end {
                    assert!(
                        record.face.0 == usize::MAX,
                        "duplicate directed edge; adjacent face probably has the wrong orientation"
                    );
                    self.assign_coedge(candidate, start, end, face, loop_id);
                    return candidate;
                }
            }
            panic!("edge lookup is inconsistent with coedge endpoints");
        }

        let edge = EdgeId(self.edges.len());
        let coedge_forward = CoedgeId(self.coedges.len());
        let coedge_reverse = CoedgeId(self.coedges.len() + 1);

        self.edges.push(Edge {
            id: edge,
            vertices: [start, end],
            coedges: [coedge_forward, coedge_reverse],
            gap: 0.0,
            tolerance: self.model_tolerance,
        });
        self.coedges.push(Coedge {
            id: coedge_forward,
            edge,
            start,
            end,
            face,
            loop_id,
            twin: coedge_reverse,
            next: coedge_forward,
            prev: coedge_forward,
        });
        self.coedges.push(Coedge {
            id: coedge_reverse,
            edge,
            start: end,
            end: start,
            face: FaceId(usize::MAX),
            loop_id: LoopId(usize::MAX),
            twin: coedge_forward,
            next: coedge_reverse,
            prev: coedge_reverse,
        });
        self.edge_lookup.insert((start, end), edge);
        self.edge_lookup.insert((end, start), edge);

        if self.vertices[start.0].incident_coedge.is_none() {
            self.vertices[start.0].incident_coedge = Some(coedge_forward);
        }
        if self.vertices[end.0].incident_coedge.is_none() {
            self.vertices[end.0].incident_coedge = Some(coedge_reverse);
        }

        coedge_forward
    }

    fn assign_coedge(
        &mut self,
        coedge: CoedgeId,
        start: VertexId,
        end: VertexId,
        face: FaceId,
        loop_id: LoopId,
    ) {
        let record = &mut self.coedges[coedge.0];
        record.start = start;
        record.end = end;
        record.face = face;
        record.loop_id = loop_id;
    }
}

impl Default for Solid {
    fn default() -> Self {
        Self::new()
    }
}
