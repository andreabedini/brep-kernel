/// Operations common to all 2-D (UV-space) parametric curves.
pub trait EvaluateCurve2d {
    fn point_at(&self, t: f64) -> (f64, f64);
    fn tangent_at(&self, t: f64) -> (f64, f64);
    /// Returns `(t, distance)`.
    fn closest_point(&self, p: (f64, f64)) -> (f64, f64);
}

// ── Line2d ────────────────────────────────────────────────────────────────────

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line2d {
    pub origin: (f64, f64),
    /// Unit direction vector.
    pub direction: (f64, f64),
}

impl Line2d {
    pub fn through(a: (f64, f64), b: (f64, f64)) -> Option<Self> {
        let dx = b.0 - a.0;
        let dy = b.1 - a.1;
        let len = (dx * dx + dy * dy).sqrt();
        if len < f64::EPSILON {
            return None;
        }
        Some(Self { origin: a, direction: (dx / len, dy / len) })
    }
}

fn dot2(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1
}

fn len2(a: (f64, f64)) -> f64 {
    (a.0 * a.0 + a.1 * a.1).sqrt()
}

fn sub2(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 - b.0, a.1 - b.1)
}

fn add2(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 + b.0, a.1 + b.1)
}

fn scale2(s: f64, a: (f64, f64)) -> (f64, f64) {
    (s * a.0, s * a.1)
}

impl EvaluateCurve2d for Line2d {
    fn point_at(&self, t: f64) -> (f64, f64) {
        add2(self.origin, scale2(t, self.direction))
    }

    fn tangent_at(&self, _t: f64) -> (f64, f64) {
        self.direction
    }

    fn closest_point(&self, p: (f64, f64)) -> (f64, f64) {
        let t = dot2(sub2(p, self.origin), self.direction);
        let proj = self.point_at(t);
        (t, len2(sub2(p, proj)))
    }
}

// ── Circle2d ──────────────────────────────────────────────────────────────────

/// Circle in UV space. `t` is the angle in radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle2d {
    pub centre: (f64, f64),
    pub radius: f64,
}

impl EvaluateCurve2d for Circle2d {
    fn point_at(&self, t: f64) -> (f64, f64) {
        (self.centre.0 + self.radius * t.cos(), self.centre.1 + self.radius * t.sin())
    }

    fn tangent_at(&self, t: f64) -> (f64, f64) {
        (-t.sin(), t.cos())
    }

    fn closest_point(&self, p: (f64, f64)) -> (f64, f64) {
        let d = sub2(p, self.centre);
        let t = d.1.atan2(d.0);
        let proj = self.point_at(t);
        (t, len2(sub2(p, proj)))
    }
}

// ── Ellipse2d ─────────────────────────────────────────────────────────────────

/// Axis-aligned ellipse in UV space. `t` is the eccentric anomaly in radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipse2d {
    pub centre: (f64, f64),
    pub semi_u: f64,
    pub semi_v: f64,
}

impl EvaluateCurve2d for Ellipse2d {
    fn point_at(&self, t: f64) -> (f64, f64) {
        (self.centre.0 + self.semi_u * t.cos(), self.centre.1 + self.semi_v * t.sin())
    }

    fn tangent_at(&self, t: f64) -> (f64, f64) {
        let dx = -self.semi_u * t.sin();
        let dy = self.semi_v * t.cos();
        let l = (dx * dx + dy * dy).sqrt();
        (dx / l, dy / l)
    }

    fn closest_point(&self, p: (f64, f64)) -> (f64, f64) {
        let local_u = (p.0 - self.centre.0) / self.semi_u;
        let local_v = (p.1 - self.centre.1) / self.semi_v;
        let t = local_v.atan2(local_u);
        let proj = self.point_at(t);
        (t, len2(sub2(p, proj)))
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
    fn point_at(&self, t: f64) -> (f64, f64) {
        match self {
            Curve2d::Line(c)    => c.point_at(t),
            Curve2d::Circle(c)  => c.point_at(t),
            Curve2d::Ellipse(c) => c.point_at(t),
        }
    }

    fn tangent_at(&self, t: f64) -> (f64, f64) {
        match self {
            Curve2d::Line(c)    => c.tangent_at(t),
            Curve2d::Circle(c)  => c.tangent_at(t),
            Curve2d::Ellipse(c) => c.tangent_at(t),
        }
    }

    fn closest_point(&self, p: (f64, f64)) -> (f64, f64) {
        match self {
            Curve2d::Line(c)    => c.closest_point(p),
            Curve2d::Circle(c)  => c.closest_point(p),
            Curve2d::Ellipse(c) => c.closest_point(p),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line2d_point_at() {
        let l = Line2d { origin: (0.0, 0.0), direction: (1.0, 0.0) };
        assert_eq!(l.point_at(3.0), (3.0, 0.0));
    }

    #[test]
    fn line2d_closest_point_on_line() {
        let l = Line2d { origin: (0.0, 0.0), direction: (1.0, 0.0) };
        let (t, dist) = l.closest_point((2.0, 0.0));
        assert!((t - 2.0).abs() < 1e-12);
        assert!(dist < 1e-12);
    }

    #[test]
    fn line2d_closest_point_off_line() {
        let l = Line2d { origin: (0.0, 0.0), direction: (1.0, 0.0) };
        let (t, dist) = l.closest_point((1.0, 1.0));
        assert!((t - 1.0).abs() < 1e-12);
        assert!((dist - 1.0).abs() < 1e-12);
    }

    #[test]
    fn circle2d_point_at_correct_radius() {
        let c = Circle2d { centre: (0.0, 0.0), radius: 2.0 };
        let (x, y) = c.point_at(0.0);
        assert!((x - 2.0).abs() < 1e-12 && y.abs() < 1e-12);
    }

    #[test]
    fn curve2d_dispatch_matches_line2d() {
        let l = Line2d { origin: (0.0, 0.0), direction: (1.0, 0.0) };
        let c = Curve2d::Line(l);
        assert_eq!(c.point_at(1.0), (1.0, 0.0));
    }
}
