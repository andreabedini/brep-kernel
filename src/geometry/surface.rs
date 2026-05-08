use glam::DVec3;

use super::Plane;
use super::curve::perpendicular_axes;

/// Operations common to all parametric surfaces.
pub trait EvaluateSurface {
    /// Position at parameter `(u, v)`.
    fn point_at(&self, u: f64, v: f64) -> DVec3;
    /// Outward unit normal at parameter `(u, v)`.
    fn normal_at(&self, u: f64, v: f64) -> DVec3;
    /// Returns `(u, v, signed_distance)` — parameters and signed distance for
    /// the closest point on the surface to `p`.
    fn closest_point(&self, p: DVec3) -> (f64, f64, f64);
}

// ── Plane ─────────────────────────────────────────────────────────────────────

impl Plane {
    /// Local (origin, u-axis, v-axis) for this plane.
    /// The origin is the point on the plane closest to the world origin.
    fn local_frame(&self) -> (DVec3, DVec3, DVec3) {
        let origin = -self.offset * self.normal;
        let (u, v) = perpendicular_axes(self.normal);
        (origin, u, v)
    }
}

impl EvaluateSurface for Plane {
    fn point_at(&self, u: f64, v: f64) -> DVec3 {
        let (origin, u_axis, v_axis) = self.local_frame();
        origin + u * u_axis + v * v_axis
    }

    fn normal_at(&self, _u: f64, _v: f64) -> DVec3 {
        self.normal
    }

    fn closest_point(&self, p: DVec3) -> (f64, f64, f64) {
        let (origin, u_axis, v_axis) = self.local_frame();
        let dist = self.signed_distance(p);
        let proj = p - dist * self.normal - origin;
        (proj.dot(u_axis), proj.dot(v_axis), dist)
    }
}

// ── Cylinder ──────────────────────────────────────────────────────────────────

/// Right circular cylinder.
/// `u` = angle around axis (radians), `v` = position along axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cylinder {
    /// A point on the axis.
    pub axis_origin: DVec3,
    /// Unit direction of the axis.
    pub axis_dir: DVec3,
    pub radius: f64,
}

impl EvaluateSurface for Cylinder {
    fn point_at(&self, u: f64, v: f64) -> DVec3 {
        let (e1, e2) = perpendicular_axes(self.axis_dir);
        self.axis_origin + v * self.axis_dir + self.radius * (u.cos() * e1 + u.sin() * e2)
    }

    fn normal_at(&self, u: f64, _v: f64) -> DVec3 {
        let (e1, e2) = perpendicular_axes(self.axis_dir);
        u.cos() * e1 + u.sin() * e2
    }

    fn closest_point(&self, p: DVec3) -> (f64, f64, f64) {
        let (e1, e2) = perpendicular_axes(self.axis_dir);
        let to_p = p - self.axis_origin;
        let v = to_p.dot(self.axis_dir);
        let radial = to_p - v * self.axis_dir;
        let u = radial.dot(e2).atan2(radial.dot(e1));
        (u, v, radial.length() - self.radius)
    }
}

// ── Cone ──────────────────────────────────────────────────────────────────────

/// Right circular cone.
/// `u` = angle around axis (radians), `v` = distance from apex along axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cone {
    pub apex: DVec3,
    /// Unit axis direction (points toward the wide end).
    pub axis: DVec3,
    /// Half-angle in radians.
    pub half_angle: f64,
}

impl EvaluateSurface for Cone {
    fn point_at(&self, u: f64, v: f64) -> DVec3 {
        let (e1, e2) = perpendicular_axes(self.axis);
        let r = v * self.half_angle.tan();
        self.apex + v * self.axis + r * (u.cos() * e1 + u.sin() * e2)
    }

    fn normal_at(&self, u: f64, _v: f64) -> DVec3 {
        let (e1, e2) = perpendicular_axes(self.axis);
        let cos_a = self.half_angle.cos();
        let sin_a = self.half_angle.sin();
        (cos_a * (u.cos() * e1 + u.sin() * e2) - sin_a * self.axis).normalize()
    }

    fn closest_point(&self, p: DVec3) -> (f64, f64, f64) {
        let (e1, e2) = perpendicular_axes(self.axis);
        let to_p = p - self.apex;
        let v = to_p.dot(self.axis);
        let radial = to_p - v * self.axis;
        let u = radial.dot(e2).atan2(radial.dot(e1));
        let dist = radial.length() - v * self.half_angle.tan();
        (u, v, dist)
    }
}

// ── Sphere ────────────────────────────────────────────────────────────────────

/// Sphere. `u` = longitude (azimuth), `v` = latitude (elevation), both radians.
/// Uses the standard (Z-up) spherical coordinate convention.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sphere {
    pub centre: DVec3,
    pub radius: f64,
}

impl EvaluateSurface for Sphere {
    fn point_at(&self, u: f64, v: f64) -> DVec3 {
        let dir = DVec3::new(v.cos() * u.cos(), v.cos() * u.sin(), v.sin());
        self.centre + self.radius * dir
    }

    fn normal_at(&self, u: f64, v: f64) -> DVec3 {
        DVec3::new(v.cos() * u.cos(), v.cos() * u.sin(), v.sin())
    }

    fn closest_point(&self, p: DVec3) -> (f64, f64, f64) {
        let to_p = p - self.centre;
        let dist = to_p.length() - self.radius;
        let dir = to_p.normalize();
        let v = dir.z.clamp(-1.0, 1.0).asin();
        let u = dir.y.atan2(dir.x);
        (u, v, dist)
    }
}

// ── Torus ─────────────────────────────────────────────────────────────────────

/// Torus. `u` = angle around the major circle, `v` = angle around the tube.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Torus {
    pub centre: DVec3,
    /// Unit axis (normal to the major circle's plane).
    pub axis: DVec3,
    pub major_r: f64,
    pub minor_r: f64,
}

impl EvaluateSurface for Torus {
    fn point_at(&self, u: f64, v: f64) -> DVec3 {
        let (e1, e2) = perpendicular_axes(self.axis);
        let radial = u.cos() * e1 + u.sin() * e2;
        self.centre
            + (self.major_r + self.minor_r * v.cos()) * radial
            + self.minor_r * v.sin() * self.axis
    }

    fn normal_at(&self, u: f64, v: f64) -> DVec3 {
        let (e1, e2) = perpendicular_axes(self.axis);
        let radial = u.cos() * e1 + u.sin() * e2;
        (v.cos() * radial + v.sin() * self.axis).normalize()
    }

    fn closest_point(&self, p: DVec3) -> (f64, f64, f64) {
        let (e1, e2) = perpendicular_axes(self.axis);
        let to_p = p - self.centre;
        let u = to_p.dot(e2).atan2(to_p.dot(e1));
        let radial = u.cos() * e1 + u.sin() * e2;
        let major_pt = self.centre + self.major_r * radial;
        let to_tube = p - major_pt;
        let v = to_tube.dot(self.axis).atan2(to_tube.dot(radial));
        (u, v, to_tube.length() - self.minor_r)
    }
}

// ── Surface dispatch ──────────────────────────────────────────────────────────

/// Dispatch enum for all supported analytic surface types.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Surface {
    Plane(Plane),
    Cylinder(Cylinder),
    Cone(Cone),
    Sphere(Sphere),
    Torus(Torus),
}

impl EvaluateSurface for Surface {
    fn point_at(&self, u: f64, v: f64) -> DVec3 {
        match self {
            Surface::Plane(s) => s.point_at(u, v),
            Surface::Cylinder(s) => s.point_at(u, v),
            Surface::Cone(s) => s.point_at(u, v),
            Surface::Sphere(s) => s.point_at(u, v),
            Surface::Torus(s) => s.point_at(u, v),
        }
    }

    fn normal_at(&self, u: f64, v: f64) -> DVec3 {
        match self {
            Surface::Plane(s) => s.normal_at(u, v),
            Surface::Cylinder(s) => s.normal_at(u, v),
            Surface::Cone(s) => s.normal_at(u, v),
            Surface::Sphere(s) => s.normal_at(u, v),
            Surface::Torus(s) => s.normal_at(u, v),
        }
    }

    fn closest_point(&self, p: DVec3) -> (f64, f64, f64) {
        match self {
            Surface::Plane(s) => s.closest_point(p),
            Surface::Cylinder(s) => s.closest_point(p),
            Surface::Cone(s) => s.closest_point(p),
            Surface::Sphere(s) => s.closest_point(p),
            Surface::Torus(s) => s.closest_point(p),
        }
    }
}

// ── Tests ─────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Plane;

    #[test]
    fn plane_point_at_lies_on_plane() {
        let plane = Plane::from_points(DVec3::ZERO, DVec3::X, DVec3::Y).unwrap();
        for (u, v) in [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (3.0, -2.0)] {
            let p = plane.point_at(u, v);
            assert!(plane.signed_distance(p).abs() < 1e-12, "u={u} v={v}");
        }
    }

    #[test]
    fn plane_closest_point_roundtrip() {
        let plane = Plane::from_points(DVec3::ZERO, DVec3::X, DVec3::Y).unwrap();
        let p = DVec3::new(2.0, 3.0, 1.0);
        let (u, v, dist) = plane.closest_point(p);
        let reconstructed = plane.point_at(u, v);
        // reconstructed + dist * normal should equal p
        assert!((reconstructed + dist * plane.normal - p).length() < 1e-12);
    }

    #[test]
    fn cylinder_point_at_correct_radius() {
        let cyl = Cylinder {
            axis_origin: DVec3::ZERO,
            axis_dir: DVec3::Z,
            radius: 2.0,
        };
        for (u, v) in [(0.0, 0.0), (1.0, 5.0), (3.0, -1.0)] {
            let p = cyl.point_at(u, v);
            let radial = p - (p.dot(DVec3::Z) * DVec3::Z);
            assert!((radial.length() - 2.0).abs() < 1e-12, "u={u} v={v}");
        }
    }

    #[test]
    fn sphere_point_at_correct_radius() {
        let s = Sphere {
            centre: DVec3::ZERO,
            radius: 3.0,
        };
        for (u, v) in [(0.0, 0.0), (1.0, 0.5), (2.0, -0.3)] {
            let p = s.point_at(u, v);
            assert!((p.length() - 3.0).abs() < 1e-12, "u={u} v={v}");
        }
    }

    #[test]
    fn sphere_closest_point_on_surface() {
        let s = Sphere {
            centre: DVec3::ZERO,
            radius: 1.0,
        };
        let p = DVec3::new(2.0, 0.0, 0.0);
        let (u, v, dist) = s.closest_point(p);
        assert!((dist - 1.0).abs() < 1e-12);
        let closest = s.point_at(u, v);
        assert!((closest - DVec3::X).length() < 1e-12);
    }
}
