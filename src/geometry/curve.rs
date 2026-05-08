use glam::DVec3;

/// Operations common to all parametric curves.
pub trait EvaluateCurve {
    /// Position on the curve at parameter `t`.
    fn point_at(&self, t: f64) -> DVec3;
    /// Unit tangent vector at parameter `t`.
    fn tangent_at(&self, t: f64) -> DVec3;
    /// Returns `(t, distance)` — parameter and distance for the closest point
    /// on the curve to `p`.
    fn closest_point(&self, p: DVec3) -> (f64, f64);
}

// ── Line ──────────────────────────────────────────────────────────────────────

/// Infinite straight line. `t` is arc-length along `direction` from `origin`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    pub origin: DVec3,
    /// Unit direction vector.
    pub direction: DVec3,
}

impl Line {
    pub fn through(a: DVec3, b: DVec3) -> Option<Self> {
        Some(Self {
            origin: a,
            direction: (b - a).try_normalize()?,
        })
    }
}

impl EvaluateCurve for Line {
    fn point_at(&self, t: f64) -> DVec3 {
        self.origin + t * self.direction
    }

    fn tangent_at(&self, _t: f64) -> DVec3 {
        self.direction
    }

    fn closest_point(&self, p: DVec3) -> (f64, f64) {
        let t = (p - self.origin).dot(self.direction);
        (t, (p - self.point_at(t)).length())
    }
}

// ── Circle ────────────────────────────────────────────────────────────────────

/// Circle in 3-space. `t` is the angle in radians from the local u-axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle {
    pub centre: DVec3,
    /// Unit normal to the circle's plane (axis).
    pub normal: DVec3,
    pub radius: f64,
}

impl Circle {
    fn axes(&self) -> (DVec3, DVec3) {
        perpendicular_axes(self.normal)
    }
}

impl EvaluateCurve for Circle {
    fn point_at(&self, t: f64) -> DVec3 {
        let (u, v) = self.axes();
        self.centre + self.radius * (t.cos() * u + t.sin() * v)
    }

    fn tangent_at(&self, t: f64) -> DVec3 {
        let (u, v) = self.axes();
        -t.sin() * u + t.cos() * v
    }

    fn closest_point(&self, p: DVec3) -> (f64, f64) {
        let (u, v) = self.axes();
        let to_p = p - self.centre;
        let t = to_p.dot(v).atan2(to_p.dot(u));
        (t, (p - self.point_at(t)).length())
    }
}

// ── Ellipse ───────────────────────────────────────────────────────────────────

/// Ellipse in 3-space. `t` is the eccentric anomaly in radians.
/// `major` encodes the major-axis direction and major radius via its magnitude.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipse {
    pub centre: DVec3,
    /// Unit normal to the ellipse's plane.
    pub normal: DVec3,
    /// Major-axis direction × major radius.
    pub major: DVec3,
    pub minor_r: f64,
}

impl Ellipse {
    fn minor_axis(&self) -> DVec3 {
        self.normal.cross(self.major.normalize()).normalize()
    }
}

impl EvaluateCurve for Ellipse {
    fn point_at(&self, t: f64) -> DVec3 {
        let v = self.minor_axis();
        self.centre + t.cos() * self.major + t.sin() * self.minor_r * v
    }

    fn tangent_at(&self, t: f64) -> DVec3 {
        let v = self.minor_axis();
        (-t.sin() * self.major + t.cos() * self.minor_r * v).normalize()
    }

    fn closest_point(&self, p: DVec3) -> (f64, f64) {
        let u_axis = self.major.normalize();
        let v_axis = self.minor_axis();
        let to_p = p - self.centre;
        let local_u = to_p.dot(u_axis) / self.major.length();
        let local_v = to_p.dot(v_axis) / self.minor_r;
        let t = local_v.atan2(local_u);
        (t, (p - self.point_at(t)).length())
    }
}

// ── Curve dispatch ────────────────────────────────────────────────────────────

/// Dispatch enum for all supported analytic curve types.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Curve {
    Line(Line),
    Circle(Circle),
    Ellipse(Ellipse),
}

impl EvaluateCurve for Curve {
    fn point_at(&self, t: f64) -> DVec3 {
        match self {
            Curve::Line(c) => c.point_at(t),
            Curve::Circle(c) => c.point_at(t),
            Curve::Ellipse(c) => c.point_at(t),
        }
    }

    fn tangent_at(&self, t: f64) -> DVec3 {
        match self {
            Curve::Line(c) => c.tangent_at(t),
            Curve::Circle(c) => c.tangent_at(t),
            Curve::Ellipse(c) => c.tangent_at(t),
        }
    }

    fn closest_point(&self, p: DVec3) -> (f64, f64) {
        match self {
            Curve::Line(c) => c.closest_point(p),
            Curve::Circle(c) => c.closest_point(p),
            Curve::Ellipse(c) => c.closest_point(p),
        }
    }
}

// ── Shared helper ─────────────────────────────────────────────────────────────

/// Compute two unit vectors orthogonal to `axis` and to each other.
/// Stable for any non-zero unit `axis`.
pub(super) fn perpendicular_axes(axis: DVec3) -> (DVec3, DVec3) {
    let reference = if axis.z.abs() < 0.9 {
        DVec3::Z
    } else {
        DVec3::X
    };
    let u = axis.cross(reference).normalize();
    let v = axis.cross(u);
    (u, v)
}

// ── Tests ─────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Interval;

    #[test]
    fn line_point_at_origin_and_end() {
        let line = Line::through(DVec3::ZERO, DVec3::X).unwrap();
        assert!((line.point_at(0.0) - DVec3::ZERO).length() < 1e-12);
        assert!((line.point_at(1.0) - DVec3::X).length() < 1e-12);
    }

    #[test]
    fn line_closest_point_on_line() {
        let line = Line::through(DVec3::ZERO, DVec3::X).unwrap();
        let (t, dist) = line.closest_point(DVec3::new(2.0, 0.0, 0.0));
        assert!((t - 2.0).abs() < 1e-12);
        assert!(dist < 1e-12);
    }

    #[test]
    fn line_closest_point_off_line() {
        let line = Line::through(DVec3::ZERO, DVec3::X).unwrap();
        let (t, dist) = line.closest_point(DVec3::new(1.0, 1.0, 0.0));
        assert!((t - 1.0).abs() < 1e-12);
        assert!((dist - 1.0).abs() < 1e-12);
    }

    #[test]
    fn circle_point_at_returns_correct_radius() {
        let c = Circle {
            centre: DVec3::ZERO,
            normal: DVec3::Z,
            radius: 2.0,
        };
        for t in [0.0, 0.5, 1.0, 2.0, std::f64::consts::PI] {
            let p = c.point_at(t);
            assert!(
                (p.length() - 2.0).abs() < 1e-12,
                "radius at t={t}: {}",
                p.length()
            );
        }
    }

    #[test]
    fn circle_closest_point_on_circle() {
        let c = Circle {
            centre: DVec3::ZERO,
            normal: DVec3::Z,
            radius: 3.0,
        };
        let p = c.point_at(1.0);
        let (t, dist) = c.closest_point(p);
        assert!(dist < 1e-10);
        assert!((t - 1.0).abs() < 1e-10);
    }

    #[test]
    fn line_interval_edge_gap_is_zero_for_exact_endpoints() {
        // Simulates how cuboid() computes edge gaps.
        let p0 = DVec3::new(0.0, 0.0, 0.0);
        let p1 = DVec3::new(1.0, 0.0, 0.0);
        let line = Line::through(p0, p1).unwrap();
        let interval = Interval::new(0.0, (p1 - p0).length());
        let gap = (line.point_at(interval.start) - p0).length();
        assert!(gap < 1e-12);
    }
}
