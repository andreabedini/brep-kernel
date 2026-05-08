use glam::DVec2;

/// Operations common to all 2-D (UV-space) parametric curves.
pub trait EvaluateCurve2d {
    /// Position on the curve at parameter `t`.
    fn point_at(&self, t: f64) -> DVec2;
    /// Unit tangent vector at parameter `t`.
    fn tangent_at(&self, t: f64) -> DVec2;
    /// Returns `(t, distance)` — parameter and distance for the closest point on the curve to `p`.
    fn closest_point(&self, p: DVec2) -> (f64, f64);
}

// ── Line2d ────────────────────────────────────────────────────────────────────

/// Infinite straight line in UV space. `t` is arc-length along `direction` from `origin`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line2d {
    pub origin: DVec2,
    /// Unit direction vector.
    pub direction: DVec2,
}

impl Line2d {
    pub fn through(a: DVec2, b: DVec2) -> Option<Self> {
        Some(Self {
            origin: a,
            direction: (b - a).try_normalize()?,
        })
    }
}

impl EvaluateCurve2d for Line2d {
    fn point_at(&self, t: f64) -> DVec2 {
        self.origin + t * self.direction
    }

    fn tangent_at(&self, _t: f64) -> DVec2 {
        self.direction
    }

    fn closest_point(&self, p: DVec2) -> (f64, f64) {
        let t = (p - self.origin).dot(self.direction);
        (t, (p - self.point_at(t)).length())
    }
}

// ── Circle2d ──────────────────────────────────────────────────────────────────

/// Circle in UV space. `t` is the angle in radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle2d {
    pub centre: DVec2,
    pub radius: f64,
}

impl EvaluateCurve2d for Circle2d {
    fn point_at(&self, t: f64) -> DVec2 {
        self.centre + self.radius * DVec2::new(t.cos(), t.sin())
    }

    fn tangent_at(&self, t: f64) -> DVec2 {
        DVec2::new(-t.sin(), t.cos())
    }

    fn closest_point(&self, p: DVec2) -> (f64, f64) {
        let d = p - self.centre;
        let t = d.y.atan2(d.x);
        (t, (p - self.point_at(t)).length())
    }
}

// ── Ellipse2d ─────────────────────────────────────────────────────────────────

/// Axis-aligned ellipse in UV space. `t` is the eccentric anomaly in radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipse2d {
    pub centre: DVec2,
    pub semi_u: f64,
    pub semi_v: f64,
}

impl EvaluateCurve2d for Ellipse2d {
    fn point_at(&self, t: f64) -> DVec2 {
        self.centre + DVec2::new(self.semi_u * t.cos(), self.semi_v * t.sin())
    }

    fn tangent_at(&self, t: f64) -> DVec2 {
        DVec2::new(-self.semi_u * t.sin(), self.semi_v * t.cos()).normalize_or_zero()
    }

    fn closest_point(&self, p: DVec2) -> (f64, f64) {
        // Approximate: maps p into the normalised unit-circle space and uses atan2.
        // Exact closest-point on a non-circular ellipse requires solving a quartic;
        // this matches the approximation used in the 3D Ellipse counterpart.
        let d = p - self.centre;
        let t = (d.y / self.semi_v).atan2(d.x / self.semi_u);
        (t, (p - self.point_at(t)).length())
    }
}

// ── Curve2d dispatch ──────────────────────────────────────────────────────────

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Curve2d {
    Line(Line2d),
    Circle(Circle2d),
    Ellipse(Ellipse2d),
}

impl EvaluateCurve2d for Curve2d {
    fn point_at(&self, t: f64) -> DVec2 {
        match self {
            Curve2d::Line(c) => c.point_at(t),
            Curve2d::Circle(c) => c.point_at(t),
            Curve2d::Ellipse(c) => c.point_at(t),
        }
    }

    fn tangent_at(&self, t: f64) -> DVec2 {
        match self {
            Curve2d::Line(c) => c.tangent_at(t),
            Curve2d::Circle(c) => c.tangent_at(t),
            Curve2d::Ellipse(c) => c.tangent_at(t),
        }
    }

    fn closest_point(&self, p: DVec2) -> (f64, f64) {
        match self {
            Curve2d::Line(c) => c.closest_point(p),
            Curve2d::Circle(c) => c.closest_point(p),
            Curve2d::Ellipse(c) => c.closest_point(p),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line2d_point_at() {
        let l = Line2d {
            origin: DVec2::new(0.0, 0.0),
            direction: DVec2::new(1.0, 0.0),
        };
        let p = l.point_at(3.0);
        assert!((p.x - 3.0).abs() < 1e-12);
        assert!(p.y.abs() < 1e-12);
    }

    #[test]
    fn line2d_closest_point_on_line() {
        let l = Line2d {
            origin: DVec2::new(0.0, 0.0),
            direction: DVec2::new(1.0, 0.0),
        };
        let (t, dist) = l.closest_point(DVec2::new(2.0, 0.0));
        assert!((t - 2.0).abs() < 1e-12);
        assert!(dist < 1e-12);
    }

    #[test]
    fn line2d_closest_point_off_line() {
        let l = Line2d {
            origin: DVec2::new(0.0, 0.0),
            direction: DVec2::new(1.0, 0.0),
        };
        let (t, dist) = l.closest_point(DVec2::new(1.0, 1.0));
        assert!((t - 1.0).abs() < 1e-12);
        assert!((dist - 1.0).abs() < 1e-12);
    }

    #[test]
    fn circle2d_point_at_correct_radius() {
        let c = Circle2d {
            centre: DVec2::new(0.0, 0.0),
            radius: 2.0,
        };
        let p = c.point_at(0.0);
        assert!((p.x - 2.0).abs() < 1e-12 && p.y.abs() < 1e-12);
    }

    #[test]
    fn curve2d_dispatch_matches_line2d() {
        let l = Line2d {
            origin: DVec2::new(0.0, 0.0),
            direction: DVec2::new(1.0, 0.0),
        };
        let c = Curve2d::Line(l);
        let p = c.point_at(1.0);
        assert!((p.x - 1.0).abs() < 1e-12);
        assert!(p.y.abs() < 1e-12);
    }
}
