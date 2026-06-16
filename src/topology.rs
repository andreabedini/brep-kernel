use crate::KernelError;
use std::collections::{HashMap, HashSet};

macro_rules! id_type {
    ($name:ident) => {
        #[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
        pub struct $name(pub usize);
    };
}

id_type!(VertexId);
id_type!(EdgeId);
id_type!(HalfEdgeId);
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
    pub incident_halfedge: Option<HalfEdgeId>,
}

#[derive(Clone, Debug)]
pub struct Edge {
    pub id: EdgeId,
    pub vertices: [VertexId; 2],
    pub halfedges: [HalfEdgeId; 2],
}

#[derive(Clone, Debug)]
pub struct HalfEdge {
    #[allow(dead_code)]
    pub edge: EdgeId, // used by kev/kemr Euler operators
    pub start: VertexId,
    pub end: VertexId,
    pub face: FaceId,
    pub loop_id: LoopId,
    pub twin: HalfEdgeId,
    pub next: HalfEdgeId,
    pub prev: HalfEdgeId,
}

#[derive(Clone, Debug)]
pub struct Loop {
    pub face: FaceId,
    pub first_halfedge: HalfEdgeId,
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
    halfedges: Vec<HalfEdge>,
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
            halfedges: Vec::new(),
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
            incident_halfedge: None,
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
        let mut loop_halfedges = Vec::with_capacity(cycle.len());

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
            let halfedge = self.upsert_directed_edge(start, end, face, loop_id);
            loop_halfedges.push(halfedge);
        }

        for index in 0..loop_halfedges.len() {
            let current = loop_halfedges[index];
            let next = loop_halfedges[(index + 1) % loop_halfedges.len()];
            let prev = loop_halfedges[(index + loop_halfedges.len() - 1) % loop_halfedges.len()];
            self.halfedges[current.0].next = next;
            self.halfedges[current.0].prev = prev;
        }

        self.loops.push(Loop {
            face,
            first_halfedge: loop_halfedges[0],
        });

        face
    }

    pub fn loop_vertices(&self, loop_id: LoopId) -> Vec<VertexId> {
        let first = self.loop_ref(loop_id).first_halfedge;
        let mut vertices = Vec::new();
        let mut current = first;
        loop {
            let halfedge = self.halfedge(current);
            vertices.push(halfedge.start);
            current = halfedge.next;
            if current == first {
                break;
            }
        }
        vertices
    }

    pub fn loop_halfedges(&self, loop_id: LoopId) -> Vec<HalfEdgeId> {
        let first = self.loop_ref(loop_id).first_halfedge;
        let mut halfedges = Vec::new();
        let mut current = first;
        loop {
            halfedges.push(current);
            current = self.halfedge(current).next;
            if current == first {
                break;
            }
        }
        halfedges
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

    pub fn halfedge(&self, id: HalfEdgeId) -> &HalfEdge {
        &self.halfedges[id.0]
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

    pub fn halfedges(&self) -> &[HalfEdge] {
        &self.halfedges
    }

    pub fn faces(&self) -> &[Face] {
        &self.faces
    }

    pub fn loops(&self) -> &[Loop] {
        &self.loops
    }

    pub fn shells(&self) -> &[Shell] {
        &self.shells
    }

    pub fn is_dead_vertex(&self, id: VertexId) -> bool {
        self.dead_vertices.contains(&id)
    }

    pub fn is_dead_edge(&self, id: EdgeId) -> bool {
        self.dead_edges.contains(&id)
    }

    pub fn is_dead_face(&self, id: FaceId) -> bool {
        self.dead_faces.contains(&id)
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
        let mut loop_halfedges = Vec::with_capacity(cycle.len());

        for (start, end) in cycle
            .iter()
            .copied()
            .zip(cycle.iter().copied().cycle().skip(1))
            .take(cycle.len())
        {
            let halfedge = self.upsert_directed_edge(start, end, face_id, loop_id);
            // The twin of each inner-loop halfedge is the reverse direction of the
            // same boundary edge.  It belongs to the same face (not to an adjacent
            // face in a manifold sense), so assign it to face_id so that
            // validate_topology does not report it as an OpenEdge.  We use the
            // same loop_id as a placeholder; the twin is not linked into any loop
            // chain and will never be visited by loop traversal.
            let twin = self.halfedges[halfedge.0].twin;
            if self.halfedges[twin.0].face.0 == usize::MAX {
                self.halfedges[twin.0].face = face_id;
                self.halfedges[twin.0].loop_id = loop_id;
            }
            loop_halfedges.push(halfedge);
        }

        for index in 0..loop_halfedges.len() {
            let current = loop_halfedges[index];
            let next = loop_halfedges[(index + 1) % loop_halfedges.len()];
            let prev = loop_halfedges[(index + loop_halfedges.len() - 1) % loop_halfedges.len()];
            self.halfedges[current.0].next = next;
            self.halfedges[current.0].prev = prev;
        }

        self.loops.push(Loop {
            face: face_id,
            first_halfedge: loop_halfedges[0],
        });
        self.faces[face_id.0].inner_loops.push(loop_id);

        loop_id
    }

    // ── Euler operators ───────────────────────────────────────────────────────

    /// **mev** — Make Edge-Vertex.
    ///
    /// Inserts a new vertex and a new edge from `after.end` to that vertex,
    /// splicing both halfedges into the loop immediately after `after`.
    /// Caller must attach a position to the new vertex in `GeometryStore`.
    ///
    /// ΔV = +1, ΔE = +1, ΔF = 0
    pub fn mev(&mut self, after: HalfEdgeId) -> Result<(VertexId, EdgeId), KernelError> {
        let face_id = self.halfedges[after.0].face;
        let loop_id = self.halfedges[after.0].loop_id;
        let start_v = self.halfedges[after.0].end;
        let old_next = self.halfedges[after.0].next;

        let new_v = VertexId(self.vertices.len());
        self.vertices.push(Vertex {
            id: new_v,
            incident_halfedge: None,
        });

        let edge_id = EdgeId(self.edges.len());
        let c_fwd = HalfEdgeId(self.halfedges.len());
        let c_bwd = HalfEdgeId(self.halfedges.len() + 1);

        self.edges.push(Edge {
            id: edge_id,
            vertices: [start_v, new_v],
            halfedges: [c_fwd, c_bwd],
        });
        self.halfedges.push(HalfEdge {
            edge: edge_id,
            start: start_v,
            end: new_v,
            face: face_id,
            loop_id,
            twin: c_bwd,
            prev: after,
            next: c_bwd,
        });
        self.halfedges.push(HalfEdge {
            edge: edge_id,
            start: new_v,
            end: start_v,
            face: face_id,
            loop_id,
            twin: c_fwd,
            prev: c_fwd,
            next: old_next,
        });

        self.halfedges[after.0].next = c_fwd;
        self.halfedges[old_next.0].prev = c_bwd;

        self.edge_lookup.insert((start_v, new_v), edge_id);
        self.edge_lookup.insert((new_v, start_v), edge_id);
        self.vertices[new_v.0].incident_halfedge = Some(c_fwd);

        Ok((new_v, edge_id))
    }

    /// **mef** — Make Edge-Face.
    ///
    /// Splits the face containing `from_halfedge` and `to_halfedge` by inserting
    /// a new edge from `from_halfedge.start` to `to_halfedge.start`.
    /// Caller must attach a plane to the new face in `GeometryStore`.
    ///
    /// ΔV = 0, ΔE = +1, ΔF = +1
    pub fn mef(
        &mut self,
        from_halfedge: HalfEdgeId,
        to_halfedge: HalfEdgeId,
    ) -> Result<(EdgeId, FaceId), KernelError> {
        if from_halfedge == to_halfedge {
            return Err(KernelError::InvalidInput(
                "mef: from_halfedge and to_halfedge must be distinct".to_string(),
            ));
        }
        let orig_face_id = self.halfedges[from_halfedge.0].face;
        let orig_loop_id = self.halfedges[from_halfedge.0].loop_id;
        if self.halfedges[to_halfedge.0].face != orig_face_id {
            return Err(KernelError::InvalidInput(
                "mef: both halfedges must be on the same face".to_string(),
            ));
        }
        if !self.faces[orig_face_id.0].inner_loops.is_empty() {
            return Err(KernelError::InvalidInput(
                "mef: splitting a face with inner loops is not yet supported".to_string(),
            ));
        }

        let shell = self.faces[orig_face_id.0].shell;
        let v_from = self.halfedges[from_halfedge.0].start;
        let v_to = self.halfedges[to_halfedge.0].start;
        let from_prev = self.halfedges[from_halfedge.0].prev;
        let to_prev = self.halfedges[to_halfedge.0].prev;

        let new_face_id = FaceId(self.faces.len());
        let new_loop_id = LoopId(self.loops.len());
        let edge_id = EdgeId(self.edges.len());
        let c_fwd = HalfEdgeId(self.halfedges.len());
        let c_bwd = HalfEdgeId(self.halfedges.len() + 1);

        self.edges.push(Edge {
            id: edge_id,
            vertices: [v_from, v_to],
            halfedges: [c_fwd, c_bwd],
        });
        self.halfedges.push(HalfEdge {
            edge: edge_id,
            start: v_from,
            end: v_to,
            face: orig_face_id,
            loop_id: orig_loop_id,
            twin: c_bwd,
            prev: from_prev,
            next: to_halfedge,
        });
        self.halfedges.push(HalfEdge {
            edge: edge_id,
            start: v_to,
            end: v_from,
            face: new_face_id,
            loop_id: new_loop_id,
            twin: c_fwd,
            prev: to_prev,
            next: from_halfedge,
        });

        self.halfedges[from_prev.0].next = c_fwd;
        self.halfedges[to_halfedge.0].prev = c_fwd;
        self.halfedges[to_prev.0].next = c_bwd;
        self.halfedges[from_halfedge.0].prev = c_bwd;

        let mut current = from_halfedge;
        loop {
            self.halfedges[current.0].face = new_face_id;
            self.halfedges[current.0].loop_id = new_loop_id;
            if current == to_prev {
                break;
            }
            current = self.halfedges[current.0].next;
        }

        self.loops[orig_loop_id.0].first_halfedge = c_fwd;

        self.loops.push(Loop {
            face: new_face_id,
            first_halfedge: c_bwd,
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

        Ok((edge_id, new_face_id))
    }

    /// **kev** — Kill Edge-Vertex.
    ///
    /// Removes the spike whose forward halfedge is `halfedge`.
    /// Precondition: `halfedge.next == halfedge.twin`.
    ///
    /// ΔV = -1, ΔE = -1, ΔF = 0
    pub fn kev(&mut self, halfedge: HalfEdgeId) -> Result<(), KernelError> {
        let twin = self.halfedges[halfedge.0].twin;
        if self.halfedges[halfedge.0].next != twin {
            return Err(KernelError::InvalidInput(
                "kev: halfedge.next must equal its twin (spike precondition)".to_string(),
            ));
        }

        let edge_id = self.halfedges[halfedge.0].edge;
        let dead_v = self.halfedges[halfedge.0].end;
        let prev = self.halfedges[halfedge.0].prev;
        let after = self.halfedges[twin.0].next;

        self.halfedges[prev.0].next = after;
        self.halfedges[after.0].prev = prev;

        let v0 = self.halfedges[halfedge.0].start;
        let v1 = self.halfedges[halfedge.0].end;
        self.edge_lookup.remove(&(v0, v1));
        self.edge_lookup.remove(&(v1, v0));

        self.dead_edges.insert(edge_id);
        self.dead_vertices.insert(dead_v);

        Ok(())
    }

    /// **kef** — Kill Edge-Face.
    ///
    /// Merges the two faces adjacent to `edge` into a single face.
    ///
    /// ΔV = 0, ΔE = -1, ΔF = -1
    pub fn kef(&mut self, edge: EdgeId) -> Result<FaceId, KernelError> {
        let [c0, c1] = self.edges[edge.0].halfedges;
        let face0 = self.halfedges[c0.0].face;
        let face1 = self.halfedges[c1.0].face;
        let loop0 = self.halfedges[c0.0].loop_id;
        if face0 == face1 {
            return Err(KernelError::InvalidInput(
                "kef: both halfedges must be on different faces".to_string(),
            ));
        }

        let c0_prev = self.halfedges[c0.0].prev;
        let c0_next = self.halfedges[c0.0].next;
        let c1_prev = self.halfedges[c1.0].prev;
        let c1_next = self.halfedges[c1.0].next;

        let mut face1_halfedges: Vec<HalfEdgeId> = Vec::new();
        let mut cur = c1_next;
        loop {
            if cur == c1 {
                break;
            }
            face1_halfedges.push(cur);
            cur = self.halfedges[cur.0].next;
        }

        self.halfedges[c0_prev.0].next = c1_next;
        self.halfedges[c1_next.0].prev = c0_prev;
        self.halfedges[c1_prev.0].next = c0_next;
        self.halfedges[c0_next.0].prev = c1_prev;

        for &ce in &face1_halfedges {
            self.halfedges[ce.0].face = face0;
            self.halfedges[ce.0].loop_id = loop0;
        }

        if self.loops[loop0.0].first_halfedge == c0 {
            self.loops[loop0.0].first_halfedge = c0_next;
        }

        let v0 = self.halfedges[c0.0].start;
        let v1 = self.halfedges[c0.0].end;
        self.edge_lookup.remove(&(v0, v1));
        self.edge_lookup.remove(&(v1, v0));

        let shell = self.faces[face0.0].shell;
        self.shells[shell.0].faces.retain(|&f| f != face1);

        self.dead_edges.insert(edge);
        self.dead_faces.insert(face1);

        Ok(face1)
    }

    /// **kemr** — Kill Edge Make Ring.
    ///
    /// Removes `halfedge` (and its twin) from within a face, splitting the loop
    /// into an outer loop and a new inner loop (hole).
    ///
    /// ΔV = 0, ΔE = -1, ΔF = 0, ΔLoops = +1
    pub fn kemr(&mut self, halfedge: HalfEdgeId) -> Result<LoopId, KernelError> {
        let twin = self.halfedges[halfedge.0].twin;
        let face_id = self.halfedges[halfedge.0].face;
        let outer_loop_id = self.halfedges[halfedge.0].loop_id;
        if self.halfedges[twin.0].face != face_id {
            return Err(KernelError::InvalidInput(
                "kemr: halfedges must share a face".to_string(),
            ));
        }
        if self.halfedges[twin.0].loop_id != outer_loop_id {
            return Err(KernelError::InvalidInput(
                "kemr: halfedges must share a loop".to_string(),
            ));
        }

        let edge_id = self.halfedges[halfedge.0].edge;
        let halfedge_prev = self.halfedges[halfedge.0].prev;
        let halfedge_next = self.halfedges[halfedge.0].next;
        let twin_prev = self.halfedges[twin.0].prev;
        let twin_next = self.halfedges[twin.0].next;

        let inner_first = halfedge_next;
        let new_loop_id = LoopId(self.loops.len());

        let mut cur = inner_first;
        loop {
            self.halfedges[cur.0].loop_id = new_loop_id;
            cur = self.halfedges[cur.0].next;
            if cur == twin {
                break;
            }
        }

        self.halfedges[halfedge_prev.0].next = twin_next;
        self.halfedges[twin_next.0].prev = halfedge_prev;
        self.halfedges[twin_prev.0].next = inner_first;
        self.halfedges[inner_first.0].prev = twin_prev;

        if self.loops[outer_loop_id.0].first_halfedge == halfedge
            || self.loops[outer_loop_id.0].first_halfedge == twin
        {
            self.loops[outer_loop_id.0].first_halfedge = twin_next;
        }

        self.loops.push(Loop {
            face: face_id,
            first_halfedge: inner_first,
        });
        self.faces[face_id.0].inner_loops.push(new_loop_id);

        let v0 = self.halfedges[halfedge.0].start;
        let v1 = self.halfedges[halfedge.0].end;
        self.edge_lookup.remove(&(v0, v1));
        self.edge_lookup.remove(&(v1, v0));

        self.dead_edges.insert(edge_id);

        Ok(new_loop_id)
    }

    /// **mekr** — Make Edge Kill Ring.
    ///
    /// Connects an inner loop to the outer loop by inserting a new edge,
    /// absorbing the inner loop into the outer loop.
    /// Caller must attach a gap value to the new edge in `GeometryStore`.
    ///
    /// ΔV = 0, ΔE = +1, ΔF = 0, ΔLoops = -1
    pub fn mekr(
        &mut self,
        outer_halfedge: HalfEdgeId,
        inner_halfedge: HalfEdgeId,
    ) -> Result<EdgeId, KernelError> {
        let face_id = self.halfedges[outer_halfedge.0].face;
        let outer_loop_id = self.halfedges[outer_halfedge.0].loop_id;
        let inner_loop_id = self.halfedges[inner_halfedge.0].loop_id;
        if outer_loop_id == inner_loop_id {
            return Err(KernelError::InvalidInput(
                "mekr: halfedges must be on different loops".to_string(),
            ));
        }
        if self.halfedges[inner_halfedge.0].face != face_id {
            return Err(KernelError::InvalidInput(
                "mekr: halfedges must be on the same face".to_string(),
            ));
        }

        let v_outer = self.halfedges[outer_halfedge.0].start;
        let v_inner = self.halfedges[inner_halfedge.0].start;
        let outer_prev = self.halfedges[outer_halfedge.0].prev;
        let inner_prev = self.halfedges[inner_halfedge.0].prev;

        let edge_id = EdgeId(self.edges.len());
        let c_fwd = HalfEdgeId(self.halfedges.len());
        let c_bwd = HalfEdgeId(self.halfedges.len() + 1);

        self.edges.push(Edge {
            id: edge_id,
            vertices: [v_outer, v_inner],
            halfedges: [c_fwd, c_bwd],
        });
        self.halfedges.push(HalfEdge {
            edge: edge_id,
            start: v_outer,
            end: v_inner,
            face: face_id,
            loop_id: outer_loop_id,
            twin: c_bwd,
            prev: outer_prev,
            next: inner_halfedge,
        });
        self.halfedges.push(HalfEdge {
            edge: edge_id,
            start: v_inner,
            end: v_outer,
            face: face_id,
            loop_id: outer_loop_id,
            twin: c_fwd,
            prev: inner_prev,
            next: outer_halfedge,
        });

        self.halfedges[outer_prev.0].next = c_fwd;
        self.halfedges[inner_halfedge.0].prev = c_fwd;
        self.halfedges[inner_prev.0].next = c_bwd;
        self.halfedges[outer_halfedge.0].prev = c_bwd;

        let mut cur = inner_halfedge;
        loop {
            self.halfedges[cur.0].loop_id = outer_loop_id;
            cur = self.halfedges[cur.0].next;
            if cur == c_bwd {
                break;
            }
        }

        self.faces[face_id.0]
            .inner_loops
            .retain(|&l| l != inner_loop_id);

        self.edge_lookup.insert((v_outer, v_inner), edge_id);
        self.edge_lookup.insert((v_inner, v_outer), edge_id);

        Ok(edge_id)
    }

    /// Number of live outgoing half-edges from `v` (its edge valence in a manifold).
    pub fn vertex_valence(&self, v: VertexId) -> usize {
        if self.dead_vertices.contains(&v) {
            return 0;
        }
        self.halfedges
            .iter()
            .filter(|he| he.start == v && !self.dead_edges.contains(&he.edge))
            .count()
    }

    /// Distinct neighbor vertices reachable via one live edge from `v`.
    pub fn vertex_neighbors(&self, v: VertexId) -> Vec<VertexId> {
        let mut out = Vec::new();
        for he in self.halfedges.iter() {
            if he.start == v && !self.dead_edges.contains(&he.edge) && !out.contains(&he.end) {
                out.push(he.end);
            }
        }
        out
    }

    /// **dissolve_vertex** — merge the two edges meeting at a valence-2 vertex
    /// into a single edge, deleting the vertex.
    ///
    /// ΔV = -1, ΔE = -1, ΔF = 0. Errors unless `v` has exactly two incident edges.
    /// The caller is responsible for the geometric collinearity check; this operator
    /// only enforces the topological precondition.
    ///
    /// Returns the [`EdgeId`] that was retired.
    pub fn dissolve_vertex(&mut self, v: VertexId) -> Result<EdgeId, KernelError> {
        if self.vertex_valence(v) != 2 {
            return Err(KernelError::InvalidInput(
                "dissolve_vertex: vertex must have exactly two incident edges".to_string(),
            ));
        }

        // Naming (a manifold valence-2 vertex has exactly four half-edges):
        //   b  = an outgoing half-edge from v   (b.start == v, b.end == w)
        //   a  = b.prev                          (a.end == v,   a.start == u)  same loop as b
        //   ta = twin(a)  (ta.start == v, ta.end == u)   on the opposite loop
        //   tb = twin(b)  (tb.start == w, tb.end == v)   on the opposite loop
        // We KEEP edge e_a = edge(a) and stretch it to span u..w; we RETIRE
        // edge e_b = edge(b) and vertex v.
        let b = (0..self.halfedges.len())
            .map(HalfEdgeId)
            .find(|&h| {
                self.halfedges[h.0].start == v
                    && !self.dead_edges.contains(&self.halfedges[h.0].edge)
            })
            .expect("valence-2 vertex has an outgoing half-edge");
        let a = self.halfedges[b.0].prev;
        let ta = self.halfedges[a.0].twin;
        let tb = self.halfedges[b.0].twin;

        debug_assert_eq!(self.halfedges[a.0].end, v, "a must end at the dissolved vertex");
        debug_assert_eq!(self.halfedges[b.0].start, v, "b must start at the dissolved vertex");

        let e_a = self.halfedges[a.0].edge;
        let e_b = self.halfedges[b.0].edge;
        debug_assert_ne!(e_a, e_b, "the two incident edges must be distinct");

        let u = self.halfedges[a.0].start; // far end on the kept side
        let w = self.halfedges[b.0].end; // far end on the dropped side

        // Degenerate-loop pre-check (BEFORE any mutation): the forward loop
        // (containing a/b) loses b, and the opposite loop (containing ta/tb)
        // loses tb. A loop must keep >= 3 half-edges, so each incident loop
        // must currently have >= 4. Reject otherwise; mutating here would turn
        // a triangle into a 2-gon and leave invalid topology (the trailing
        // debug-only validate_topology is compiled out in release builds).
        let fwd_loop = self.halfedges[a.0].loop_id;
        let opp_loop = self.halfedges[ta.0].loop_id;
        if self.loop_halfedges(fwd_loop).len() < 4 || self.loop_halfedges(opp_loop).len() < 4 {
            return Err(KernelError::InvalidInput(
                "dissolve_vertex: would create a degenerate loop (fewer than 3 edges)".to_string(),
            ));
        }

        let b_next = self.halfedges[b.0].next;
        let tb_prev = self.halfedges[tb.0].prev;

        // Forward loop: a now goes u -> w, skipping v (was a -> b -> b_next).
        self.halfedges[a.0].end = w;
        self.halfedges[a.0].next = b_next;
        self.halfedges[b_next.0].prev = a;

        // Opposite loop: ta now goes w -> u (was tb -> ta), so ta.start = w.
        self.halfedges[ta.0].start = w;
        self.halfedges[ta.0].prev = tb_prev;
        self.halfedges[tb_prev.0].next = ta;

        // The surviving edge now connects u and w.
        self.edges[e_a.0].vertices = [u, w];

        // edge_lookup: drop every entry that referenced v; add the merged span.
        self.edge_lookup.retain(|&(p, q), _| p != v && q != v);
        self.edge_lookup.insert((u, w), e_a);
        self.edge_lookup.insert((w, u), e_a);

        // Repoint any loop that started at an absorbed half-edge (b or tb).
        for lp in self.loops.iter_mut() {
            if lp.first_halfedge == b {
                lp.first_halfedge = a;
            } else if lp.first_halfedge == tb {
                lp.first_halfedge = ta;
            }
        }

        // Keep surviving endpoints pointing at a live half-edge. Only w can be
        // affected: incident_halfedge always references a half-edge starting at
        // its vertex, and the only absorbed outgoing half-edges start at v (b)
        // and at w (tb). u's incident half-edge starts at u and is untouched.
        if self.vertices[w.0].incident_halfedge == Some(tb) {
            self.vertices[w.0].incident_halfedge = Some(ta);
        }

        self.dead_edges.insert(e_b);
        self.dead_vertices.insert(v);

        #[cfg(debug_assertions)]
        crate::validate::validate_topology(self).expect("dissolve_vertex broke topology");

        Ok(e_b)
    }

    fn upsert_directed_edge(
        &mut self,
        start: VertexId,
        end: VertexId,
        face: FaceId,
        loop_id: LoopId,
    ) -> HalfEdgeId {
        assert_ne!(start, end, "zero-length topological edge");

        if let Some(edge) = self.edge_lookup.get(&(start, end)).copied() {
            for candidate in self.edge(edge).halfedges {
                let record = self.halfedge(candidate);
                if record.start == start && record.end == end {
                    assert!(
                        record.face.0 == usize::MAX,
                        "duplicate directed edge; adjacent face probably has the wrong orientation"
                    );
                    self.assign_halfedge(candidate, start, end, face, loop_id);
                    return candidate;
                }
            }
            panic!("edge lookup is inconsistent with halfedge endpoints");
        }

        let edge = EdgeId(self.edges.len());
        let halfedge_forward = HalfEdgeId(self.halfedges.len());
        let halfedge_reverse = HalfEdgeId(self.halfedges.len() + 1);

        self.edges.push(Edge {
            id: edge,
            vertices: [start, end],
            halfedges: [halfedge_forward, halfedge_reverse],
        });
        self.halfedges.push(HalfEdge {
            edge,
            start,
            end,
            face,
            loop_id,
            twin: halfedge_reverse,
            next: halfedge_forward,
            prev: halfedge_forward,
        });
        self.halfedges.push(HalfEdge {
            edge,
            start: end,
            end: start,
            face: FaceId(usize::MAX),
            loop_id: LoopId(usize::MAX),
            twin: halfedge_forward,
            next: halfedge_reverse,
            prev: halfedge_reverse,
        });
        self.edge_lookup.insert((start, end), edge);
        self.edge_lookup.insert((end, start), edge);

        if self.vertices[start.0].incident_halfedge.is_none() {
            self.vertices[start.0].incident_halfedge = Some(halfedge_forward);
        }
        if self.vertices[end.0].incident_halfedge.is_none() {
            self.vertices[end.0].incident_halfedge = Some(halfedge_reverse);
        }

        halfedge_forward
    }

    fn assign_halfedge(
        &mut self,
        halfedge: HalfEdgeId,
        start: VertexId,
        end: VertexId,
        face: FaceId,
        loop_id: LoopId,
    ) {
        let record = &mut self.halfedges[halfedge.0];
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
