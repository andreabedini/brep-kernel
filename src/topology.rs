use std::collections::HashMap;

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
        self.vertices.len() as isize - self.edges.len() as isize + self.faces.len() as isize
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
