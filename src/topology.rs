use std::collections::{HashMap, HashSet};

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
/// Placeholder for when multiple shells become first-class entities.
#[allow(dead_code)]
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct SolidId(pub usize);

// ── Pure-incidence entity structs ────────────────────────────────────────────
// None of these know about coordinates, normals, planes, or tolerance values.

#[derive(Clone, Debug)]
pub struct Vertex {
    pub id: VertexId,
    pub incident_coedge: Option<CoedgeId>,
}

#[derive(Clone, Debug)]
pub struct Edge {
    pub id: EdgeId,
    pub vertices: [VertexId; 2],
    pub coedges: [CoedgeId; 2],
}

#[derive(Clone, Debug)]
pub struct Coedge {
    #[allow(dead_code)]
    pub edge: EdgeId, // used by kev/kemr Euler operators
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
    pub face: FaceId,
    pub first_coedge: CoedgeId,
}

#[derive(Clone, Debug)]
pub struct Face {
    pub id: FaceId,
    #[allow(dead_code)]
    pub shell: ShellId, // used by mef/kef Euler operators
    pub outer_loop: LoopId,
    pub inner_loops: Vec<LoopId>,
}

#[derive(Clone, Debug)]
pub struct Shell {
    pub id: ShellId,
    pub faces: Vec<FaceId>,
}

// ── Topology ─────────────────────────────────────────────────────────────────

/// Pure incidence structure: which entities exist and how they connect.
///
/// No coordinates, no normals, no gap values, no tolerance thresholds.
/// Geometry lives in `GeometryStore`; the two are combined in `Kernel`.
#[derive(Clone, Debug)]
pub struct Topology {
    vertices: Vec<Vertex>,
    edges: Vec<Edge>,
    coedges: Vec<Coedge>,
    loops: Vec<Loop>,
    faces: Vec<Face>,
    shells: Vec<Shell>,
    edge_lookup: HashMap<(VertexId, VertexId), EdgeId>,
    dead_vertices: HashSet<VertexId>,
    dead_edges: HashSet<EdgeId>,
    dead_faces: HashSet<FaceId>,
}

impl Topology {
    pub fn new() -> Self {
        Self {
            vertices: Vec::new(),
            edges: Vec::new(),
            coedges: Vec::new(),
            loops: Vec::new(),
            faces: Vec::new(),
            shells: Vec::new(),
            edge_lookup: HashMap::new(),
            dead_vertices: HashSet::new(),
            dead_edges: HashSet::new(),
            dead_faces: HashSet::new(),
        }
    }

    /// Add a vertex (no position — caller must attach geometry to GeometryStore).
    pub fn add_vertex(&mut self) -> VertexId {
        let id = VertexId(self.vertices.len());
        self.vertices.push(Vertex {
            id,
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

    /// Add a face by wiring `cycle` into a new outer loop.
    ///
    /// Pure topology only — caller must attach a plane to `GeometryStore`
    /// after this returns.
    pub fn add_face(&mut self, shell: ShellId, cycle: &[VertexId]) -> FaceId {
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
        });
        self.shells[shell.0].faces.push(face);

        for (start, end) in cycle
            .iter()
            .copied()
            .zip(cycle.iter().copied().cycle().skip(1))
            .take(cycle.len())
        {
            let coedge = self.upsert_directed_edge(start, end, face, loop_id);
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

    #[allow(dead_code)]
    pub fn live_vertices(&self) -> impl Iterator<Item = &Vertex> + '_ {
        self.vertices
            .iter()
            .filter(|v| !self.dead_vertices.contains(&v.id))
    }

    pub fn live_edges(&self) -> impl Iterator<Item = &Edge> + '_ {
        self.edges
            .iter()
            .filter(|e| !self.dead_edges.contains(&e.id))
    }

    pub fn live_faces(&self) -> impl Iterator<Item = &Face> + '_ {
        self.faces
            .iter()
            .filter(|f| !self.dead_faces.contains(&f.id))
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

    #[allow(dead_code)]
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

    pub fn faces(&self) -> &[Face] {
        &self.faces
    }

    pub fn shells(&self) -> &[Shell] {
        &self.shells
    }
}

// Euler operators and construction helpers — called today only from tests or
// future algorithm code, so suppress the dead_code lint on the whole block.
#[allow(dead_code)]
impl Topology {
    /// Add an inner (hole) loop to an existing face.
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
            face: face_id,
            first_coedge: loop_coedges[0],
        });
        self.faces[face_id.0].inner_loops.push(loop_id);

        loop_id
    }

    // ── Euler operators ───────────────────────────────────────────────────────

    /// **mev** — Make Edge-Vertex.
    ///
    /// Inserts a new vertex and a new edge from `after.end` to that vertex,
    /// splicing both coedges into the loop immediately after `after`.
    /// Caller must attach a position to the new vertex in `GeometryStore`.
    ///
    /// ΔV = +1, ΔE = +1, ΔF = 0
    pub fn mev(&mut self, after: CoedgeId) -> (VertexId, EdgeId) {
        let face_id = self.coedges[after.0].face;
        let loop_id = self.coedges[after.0].loop_id;
        let start_v = self.coedges[after.0].end;
        let old_next = self.coedges[after.0].next;

        let new_v = VertexId(self.vertices.len());
        self.vertices.push(Vertex {
            id: new_v,
            incident_coedge: None,
        });

        let edge_id = EdgeId(self.edges.len());
        let c_fwd = CoedgeId(self.coedges.len());
        let c_bwd = CoedgeId(self.coedges.len() + 1);

        self.edges.push(Edge {
            id: edge_id,
            vertices: [start_v, new_v],
            coedges: [c_fwd, c_bwd],
        });
        self.coedges.push(Coedge {
            edge: edge_id,
            start: start_v,
            end: new_v,
            face: face_id,
            loop_id,
            twin: c_bwd,
            prev: after,
            next: c_bwd,
        });
        self.coedges.push(Coedge {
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
    /// Splits the face containing `from_coedge` and `to_coedge` by inserting
    /// a new edge from `from_coedge.start` to `to_coedge.start`.
    /// Caller must attach a plane to the new face in `GeometryStore`.
    ///
    /// ΔV = 0, ΔE = +1, ΔF = +1
    pub fn mef(&mut self, from_coedge: CoedgeId, to_coedge: CoedgeId) -> (EdgeId, FaceId) {
        debug_assert_ne!(from_coedge, to_coedge, "mef: from and to must be distinct");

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

        let shell = self.faces[orig_face_id.0].shell;
        let v_from = self.coedges[from_coedge.0].start;
        let v_to = self.coedges[to_coedge.0].start;
        let from_prev = self.coedges[from_coedge.0].prev;
        let to_prev = self.coedges[to_coedge.0].prev;

        let new_face_id = FaceId(self.faces.len());
        let new_loop_id = LoopId(self.loops.len());
        let edge_id = EdgeId(self.edges.len());
        let c_fwd = CoedgeId(self.coedges.len());
        let c_bwd = CoedgeId(self.coedges.len() + 1);

        self.edges.push(Edge {
            id: edge_id,
            vertices: [v_from, v_to],
            coedges: [c_fwd, c_bwd],
        });
        self.coedges.push(Coedge {
            edge: edge_id,
            start: v_from,
            end: v_to,
            face: orig_face_id,
            loop_id: orig_loop_id,
            twin: c_bwd,
            prev: from_prev,
            next: to_coedge,
        });
        self.coedges.push(Coedge {
            edge: edge_id,
            start: v_to,
            end: v_from,
            face: new_face_id,
            loop_id: new_loop_id,
            twin: c_fwd,
            prev: to_prev,
            next: from_coedge,
        });

        self.coedges[from_prev.0].next = c_fwd;
        self.coedges[to_coedge.0].prev = c_fwd;
        self.coedges[to_prev.0].next = c_bwd;
        self.coedges[from_coedge.0].prev = c_bwd;

        let mut current = from_coedge;
        loop {
            self.coedges[current.0].face = new_face_id;
            self.coedges[current.0].loop_id = new_loop_id;
            if current == to_prev {
                break;
            }
            current = self.coedges[current.0].next;
        }

        self.loops[orig_loop_id.0].first_coedge = c_fwd;

        self.loops.push(Loop {
            face: new_face_id,
            first_coedge: c_bwd,
        });
        self.faces.push(Face {
            id: new_face_id,
            shell,
            outer_loop: new_loop_id,
            inner_loops: Vec::new(),
        });
        self.shells[shell.0].faces.push(new_face_id);

        self.edge_lookup.insert((v_from, v_to), edge_id);
        self.edge_lookup.insert((v_to, v_from), edge_id);

        (edge_id, new_face_id)
    }

    /// **kev** — Kill Edge-Vertex.
    ///
    /// Removes the spike whose forward coedge is `coedge`.
    /// Precondition: `coedge.next == coedge.twin`.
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

        self.coedges[prev.0].next = after;
        self.coedges[after.0].prev = prev;

        let v0 = self.coedges[coedge.0].start;
        let v1 = self.coedges[coedge.0].end;
        self.edge_lookup.remove(&(v0, v1));
        self.edge_lookup.remove(&(v1, v0));

        self.dead_edges.insert(edge_id);
        self.dead_vertices.insert(dead_v);
    }

    /// **kef** — Kill Edge-Face.
    ///
    /// Merges the two faces adjacent to `edge` into a single face.
    ///
    /// ΔV = 0, ΔE = -1, ΔF = -1
    pub fn kef(&mut self, edge: EdgeId) -> FaceId {
        let [c0, c1] = self.edges[edge.0].coedges;
        let face0 = self.coedges[c0.0].face;
        let face1 = self.coedges[c1.0].face;
        let loop0 = self.coedges[c0.0].loop_id;
        debug_assert_ne!(face0, face1, "kef: coedges must be on different faces");

        let c0_prev = self.coedges[c0.0].prev;
        let c0_next = self.coedges[c0.0].next;
        let c1_prev = self.coedges[c1.0].prev;
        let c1_next = self.coedges[c1.0].next;

        let mut face1_coedges: Vec<CoedgeId> = Vec::new();
        let mut cur = c1_next;
        loop {
            if cur == c1 {
                break;
            }
            face1_coedges.push(cur);
            cur = self.coedges[cur.0].next;
        }

        self.coedges[c0_prev.0].next = c1_next;
        self.coedges[c1_next.0].prev = c0_prev;
        self.coedges[c1_prev.0].next = c0_next;
        self.coedges[c0_next.0].prev = c1_prev;

        for &ce in &face1_coedges {
            self.coedges[ce.0].face = face0;
            self.coedges[ce.0].loop_id = loop0;
        }

        if self.loops[loop0.0].first_coedge == c0 {
            self.loops[loop0.0].first_coedge = c0_next;
        }

        let v0 = self.coedges[c0.0].start;
        let v1 = self.coedges[c0.0].end;
        self.edge_lookup.remove(&(v0, v1));
        self.edge_lookup.remove(&(v1, v0));

        let shell = self.faces[face0.0].shell;
        self.shells[shell.0].faces.retain(|&f| f != face1);

        self.dead_edges.insert(edge);
        self.dead_faces.insert(face1);

        face1
    }

    /// **kemr** — Kill Edge Make Ring.
    ///
    /// Removes `coedge` (and its twin) from within a face, splitting the loop
    /// into an outer loop and a new inner loop (hole).
    ///
    /// ΔV = 0, ΔE = -1, ΔF = 0, ΔLoops = +1
    pub fn kemr(&mut self, coedge: CoedgeId) -> LoopId {
        let twin = self.coedges[coedge.0].twin;
        let face_id = self.coedges[coedge.0].face;
        let outer_loop_id = self.coedges[coedge.0].loop_id;
        debug_assert_eq!(
            self.coedges[twin.0].face, face_id,
            "kemr: coedges must share a face"
        );
        debug_assert_eq!(
            self.coedges[twin.0].loop_id, outer_loop_id,
            "kemr: coedges must share a loop"
        );

        let edge_id = self.coedges[coedge.0].edge;
        let coedge_prev = self.coedges[coedge.0].prev;
        let coedge_next = self.coedges[coedge.0].next;
        let twin_prev = self.coedges[twin.0].prev;
        let twin_next = self.coedges[twin.0].next;

        let inner_first = coedge_next;
        let new_loop_id = LoopId(self.loops.len());

        let mut cur = inner_first;
        loop {
            self.coedges[cur.0].loop_id = new_loop_id;
            cur = self.coedges[cur.0].next;
            if cur == twin {
                break;
            }
        }

        self.coedges[coedge_prev.0].next = twin_next;
        self.coedges[twin_next.0].prev = coedge_prev;
        self.coedges[twin_prev.0].next = inner_first;
        self.coedges[inner_first.0].prev = twin_prev;

        if self.loops[outer_loop_id.0].first_coedge == coedge
            || self.loops[outer_loop_id.0].first_coedge == twin
        {
            self.loops[outer_loop_id.0].first_coedge = twin_next;
        }

        self.loops.push(Loop {
            face: face_id,
            first_coedge: inner_first,
        });
        self.faces[face_id.0].inner_loops.push(new_loop_id);

        let v0 = self.coedges[coedge.0].start;
        let v1 = self.coedges[coedge.0].end;
        self.edge_lookup.remove(&(v0, v1));
        self.edge_lookup.remove(&(v1, v0));

        self.dead_edges.insert(edge_id);

        new_loop_id
    }

    /// **mekr** — Make Edge Kill Ring.
    ///
    /// Connects an inner loop to the outer loop by inserting a new edge,
    /// absorbing the inner loop into the outer loop.
    /// Caller must attach a gap value to the new edge in `GeometryStore`.
    ///
    /// ΔV = 0, ΔE = +1, ΔF = 0, ΔLoops = -1
    pub fn mekr(&mut self, outer_coedge: CoedgeId, inner_coedge: CoedgeId) -> EdgeId {
        let face_id = self.coedges[outer_coedge.0].face;
        let outer_loop_id = self.coedges[outer_coedge.0].loop_id;
        let inner_loop_id = self.coedges[inner_coedge.0].loop_id;
        debug_assert_ne!(
            outer_loop_id, inner_loop_id,
            "mekr: coedges must be on different loops"
        );
        debug_assert_eq!(
            self.coedges[inner_coedge.0].face, face_id,
            "mekr: coedges must be on the same face"
        );

        let v_outer = self.coedges[outer_coedge.0].start;
        let v_inner = self.coedges[inner_coedge.0].start;
        let outer_prev = self.coedges[outer_coedge.0].prev;
        let inner_prev = self.coedges[inner_coedge.0].prev;

        let edge_id = EdgeId(self.edges.len());
        let c_fwd = CoedgeId(self.coedges.len());
        let c_bwd = CoedgeId(self.coedges.len() + 1);

        self.edges.push(Edge {
            id: edge_id,
            vertices: [v_outer, v_inner],
            coedges: [c_fwd, c_bwd],
        });
        self.coedges.push(Coedge {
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

        let mut cur = inner_coedge;
        loop {
            self.coedges[cur.0].loop_id = outer_loop_id;
            cur = self.coedges[cur.0].next;
            if cur == c_bwd {
                break;
            }
        }

        self.faces[face_id.0]
            .inner_loops
            .retain(|&l| l != inner_loop_id);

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
        });
        self.coedges.push(Coedge {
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

impl Default for Topology {
    fn default() -> Self {
        Self::new()
    }
}
