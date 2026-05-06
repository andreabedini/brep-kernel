pub mod curve;
pub mod curve2d;
pub mod orientation;
pub mod shapes;
pub mod store;
pub mod surface;

pub use curve::{Curve, EvaluateCurve};
pub use curve2d::{Curve2d, EvaluateCurve2d};
pub use orientation::{Orientation, face_normal, halfedge_direction, loop_winding};
pub use store::GeometryStore;
pub use surface::{EvaluateSurface, Surface};

pub type Vec3 = glam::f64::DVec3;
pub type Vec2 = glam::f64::DVec2;

#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct CurveId(pub usize);

#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct Curve2dId(pub usize);

#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct SurfaceId(pub usize);

/// A closed parameter interval `[start, end]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Interval {
    pub start: f64,
    pub end: f64,
}

impl Interval {
    pub fn new(start: f64, end: f64) -> Self {
        debug_assert!(start <= end, "Interval: start ({start}) must be ≤ end ({end})");
        Self { start, end }
    }

    pub fn length(self) -> f64 {
        self.end - self.start
    }

    pub fn contains(self, t: f64) -> bool {
        t >= self.start && t <= self.end
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane {
    pub normal: Vec3,
    pub offset: f64,
}

impl Plane {
    pub fn new(normal: Vec3, point: Vec3) -> Option<Self> {
        Some(Self {
            normal: normal.try_normalize()?,
            offset: -normal.dot(point),
        })
    }

    pub fn from_points(a: Vec3, b: Vec3, c: Vec3) -> Option<Self> {
        Self::new((b - a).cross(c - a), a)
    }

    pub fn signed_distance(self, point: Vec3) -> f64 {
        self.normal.dot(point) + self.offset
    }
}
