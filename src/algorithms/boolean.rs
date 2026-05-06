// Boolean set operations for convex polyhedral bodies.
use std::collections::HashMap;
use crate::{
    KernelError, Kernel,
    geometry::{Plane, Vec3},
    tolerance::Tolerance,
    topology::FaceId,
};

/// Set operation to perform.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoolOp {
    Union,
    Intersection,
    Subtract,
}

/// Records which original body/face a result face came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaceOrigin {
    A(FaceId),
    B(FaceId),
}

/// One face to add to the result kernel: a plane, ordered polygon vertices, and provenance.
#[derive(Clone, Debug)]
pub struct NewFaceSpec {
    pub plane: Plane,
    pub vertices: Vec<Vec3>,
    pub origin: FaceOrigin,
}

/// Inspectable plan produced by `compute_boolean_plan`.
///
/// Apply it with `apply_boolean_plan` to build the result `Kernel`.
#[derive(Clone, Debug)]
pub struct BooleanPlan {
    pub faces: Vec<NewFaceSpec>,
}

/// Result of a boolean operation.
pub struct BooleanResult {
    pub kernel: Kernel,
    /// Maps each result face back to its origin in A or B.
    pub face_origins: HashMap<FaceId, FaceOrigin>,
    /// Max edge gap across the result kernel (0.0 for exact Line edges).
    pub max_gap: f64,
    /// Max |vertex_position - face_plane| deviation for result faces.
    pub max_face_deviation: f64,
}
