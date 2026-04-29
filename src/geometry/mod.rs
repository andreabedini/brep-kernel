pub mod shapes;
pub mod store;
pub use store::GeometryStore;

pub type Vec3 = euclid::default::Vector3D<f64>;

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
