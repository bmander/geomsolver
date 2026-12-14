//! Offline interval check of a spline against a pair of rigid turns.
//! No dense reference net. On each knot box keep the dependence on
//! both parameters through degree five, including at a near miss.
use cad_kernel::{
    nurbs::Net,
    swept::tube::Tube,
    trajectory::{Screw, Trajectory},
    util::interval::{Interval, Iv as I},
};
use std::{
    array::from_fn,
    ops::{Add, Mul, Sub},
};

const ZERO: I = I(Some(Interval::ZERO));
const ONE: I = I(Some(Interval::ONE));
const N: usize = 21; // 1+2+...+6
fn plus(a: I, b: I) -> I {
    if a == ZERO {
        b
    } else if b == ZERO {
        a
    } else {
        a + b
    }
}
fn symmetric(x: I) -> I {
    I::new(-1., 1.) * x
}
fn scalar(x: f64) -> I {
    I::point(x)
}

// Polynomial in (u,v) on [-1,1]^2 plus an interval tail. Each
// homogeneous part is in increasing powers of v.
#[derive(Clone, Copy)]
struct Model {
    c: [I; N],
    tail: I,
}
fn index(degree: usize, v: usize) -> usize {
    degree * (degree + 1) / 2 + v
}
fn constant(x: I) -> Model {
    let mut c = [ZERO; N];
    c[0] = x;
    Model { c, tail: ZERO }
}
fn num(x: f64) -> Model {
    constant(scalar(x))
}
impl Model {
    fn variable([a, b]: [f64; 2], axis: usize) -> Self {
        let mut m = constant((scalar(a) + scalar(b)).times(0.5));
        m.c[1 + axis] = (scalar(b) - scalar(a)).times(0.5);
        m
    }
    fn polynomial(self) -> I {
        self.c[1..].iter().fold(
            self.c[0],
            |s, &a| if a == ZERO { s } else { s + symmetric(a) },
        )
    }
    fn range(self) -> I {
        self.polynomial() + self.tail
    }
    fn scale(self, x: I) -> Self {
        Self {
            c: self.c.map(|a| if a == ZERO { ZERO } else { a * x }),
            tail: self.tail * x,
        }
    }
    fn sin_cos(mut self) -> Option<(Model, Model)> {
        let (s, c) = self.c[0].0?.sin_cos_periodic().ok()?;
        let (s, c) = (I(Some(s)), I(Some(c)));
        self.c[0] = ZERO;
        let mut p = num(1.);
        let (mut sin, mut cos) = (constant(s), constant(c));
        for j in 1..=5 {
            p = (p * self).scale(ONE / scalar(j as f64));
            let (a, b) = [(s, c), (c, -s), (-s, -c), (-c, s)][j % 4];
            sin = sin + p.scale(a);
            cos = cos + p.scale(b);
        }
        // Lagrange remainder, |sixth derivative| <= 1.
        let rem = symmetric(p.range() * self.range() / scalar(6.));
        sin.tail = sin.tail + rem;
        cos.tail = cos.tail + rem;
        Some((sin, cos))
    }
}
impl Add for Model {
    type Output = Self;
    fn add(self, b: Self) -> Self {
        Self {
            c: from_fn(|i| plus(self.c[i], b.c[i])),
            tail: self.tail + b.tail,
        }
    }
}
impl Sub for Model {
    type Output = Self;
    fn sub(self, b: Self) -> Self {
        Self {
            c: from_fn(|i| plus(self.c[i], -b.c[i])),
            tail: self.tail - b.tail,
        }
    }
}
impl Mul for Model {
    type Output = Self;
    fn mul(self, b: Self) -> Self {
        let mut out = constant(ZERO);
        out.tail = self.tail * b.range() + b.tail * self.polynomial();
        for d in 0..=5 {
            for i in 0..=d {
                let a = self.c[index(d, i)];
                if a == ZERO {
                    continue;
                }
                for e in 0..=5 {
                    for j in 0..=e {
                        let v = b.c[index(e, j)];
                        if v == ZERO {
                            continue;
                        }
                        if d + e > 5 {
                            out.tail = out.tail + symmetric(a * v)
                        } else {
                            let k = index(d + e, i + j);
                            out.c[k] = out.c[k] + a * v
                        }
                    }
                }
            }
        }
        out
    }
}
type V = [Model; 3];
fn point(p: [f64; 3]) -> V {
    p.map(num)
}
fn add(a: V, b: V) -> V {
    from_fn(|i| a[i] + b[i])
}
fn sub(a: V, b: V) -> V {
    from_fn(|i| a[i] - b[i])
}
fn scale(a: V, s: Model) -> V {
    a.map(|x| x * s)
}
fn dot(a: V, b: V) -> Model {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V, b: V) -> V {
    from_fn(|i| {
        let (j, k) = ((i + 1) % 3, (i + 2) % 3);
        a[j] * b[k] - a[k] * b[j]
    })
}

// The analytical motion uses the exact unit direction of each
// specified axis. Enclose this normalization as well.
struct Rotation {
    axis: V,
    origin: V,
    rate: Model,
    s: Model,
    c: Model,
}
impl Rotation {
    fn new(turn: Screw, t: Model, inverse: bool) -> Option<Self> {
        if !turn.is_turn() {
            return None;
        }
        let a = turn.axis.map(scalar);
        let norm = I(Some(a.iter().fold(ZERO, |s, &x| s + x * x).0?.sqrt().ok()?));
        let rate = num(if inverse { -turn.ratio } else { turn.ratio });
        let (s, c) = (rate * t).sin_cos()?;
        Some(Self {
            axis: a.map(|x| constant(x / norm)),
            origin: point(turn.origin),
            rate,
            s,
            c,
        })
    }
    fn rotate(&self, v: V) -> V {
        add(
            add(scale(v, self.c), scale(cross(self.axis, v), self.s)),
            scale(self.axis, (num(1.) - self.c) * dot(self.axis, v)),
        )
    }
    fn apply(&self, p: V, th: V, t: V) -> (V, V, V) {
        let offset = self.rotate(sub(p, self.origin));
        (
            add(self.origin, offset),
            self.rotate(th),
            add(self.rotate(t), scale(cross(self.axis, offset), self.rate)),
        )
    }
}

fn core(tube: &Tube, theta: Model, t: Model) -> Option<(V, V)> {
    let Trajectory::Relative { source, observer } = tube.path else {
        return None;
    };
    let f = &tube.ring.frame;
    let (s, c) = theta.sin_cos()?;
    let x = scale(point(f.x), num(tube.radius));
    let y = scale(point(f.y), num(tube.radius));
    let o = add(point(f.o), scale(point(f.z), num(tube.height)));
    let p = add(o, add(scale(x, c), scale(y, s)));
    let tangent = sub(scale(y, c), scale(x, s));
    let (p, th, vt) = Rotation::new(source.screw()?, t, false)?.apply(p, tangent, point([0.; 3]));
    let (p, th, vt) = Rotation::new(observer.screw()?, t, true)?.apply(p, th, vt);
    Some((p, cross(th, vt)))
}

// De Boor on one closed knot span. Here the nets are polynomial quintics.
fn blend(mut p: [V; 6], knots: &[f64], span: usize, t: Model) -> V {
    for k in 1..=5 {
        for j in (k..=5).rev() {
            let i = span - 5 + j;
            let a = (t - num(knots[i])).scale(ONE / (scalar(knots[i + 6 - k]) - scalar(knots[i])));
            p[j] = add(p[j - 1], scale(sub(p[j], p[j - 1]), a));
        }
    }
    p[5]
}
fn spline(net: &Net, [i, j]: [usize; 2], u: Model, v: Model) -> V {
    let row = |a: usize| {
        blend(
            from_fn(|b| point(net.poles[i - 5 + a][j - 5 + b])),
            &net.vknots,
            j,
            v,
        )
    };
    blend(from_fn(row), &net.uknots, i, u)
}

pub struct Patch<'a> {
    pub tube: &'a Tube<'a>,
    pub side: f64,
    pub net: &'a Net,
    pub window: [f64; 2],
    pub centre: [f64; 2],
    pub slope: f64,
    pub width: f64,
    pub duration: f64,
}

// The bump is zero off the support. If a box straddles the
// cutoff, enclose the entire positive part to the fifth power.
fn bump(x: Model) -> Option<Model> {
    let b = num(1.) - x * x;
    let [lo, hi] = b.range().bounds()?;
    if hi <= 0. {
        return Some(num(0.));
    }
    if lo > 0. {
        return Some(b * b * b * b * b);
    }
    let r = I::new(0., hi);
    Some(constant(r * r * r * r * r))
}

impl Patch<'_> {
    fn bound(&self, span: [usize; 2], rect: [[f64; 2]; 2]) -> Option<f64> {
        let (u, v) = (Model::variable(rect[0], 0), Model::variable(rect[1], 1));
        let map = |x: Model, [a, b]: [f64; 2]| num(a) + x.scale(scalar(b) - scalar(a));
        let (theta, t) = (map(u, self.window), map(v, self.tube.roll));
        // Both crossed windows lift the centre by one full period.
        // Include real 2π and the rounded TAU used to wrap the row.
        let tau = std::f64::consts::TAU;
        let x = theta - num(self.centre[0]) - constant(I::new(tau.next_down(), tau.next_up()));
        // The two neighbouring lifts must lie outside the support.
        if x.range().lo() <= (scalar(self.width) - scalar(tau.next_down())).hi()
            || x.range().hi() >= (scalar(tau.next_down()) - scalar(self.width)).lo()
        {
            return None;
        }
        let y = t - num(self.centre[1]);
        let th = theta
            + y.scale(scalar(self.slope))
                * bump(x.scale(ONE / scalar(self.width)))?
                * bump(y.scale(ONE / scalar(self.duration)))?;
        let (p, n) = core(self.tube, th, t)?;
        let n = scale(n, num(self.side));
        let h = dot(n, n).range();
        // Exclude only boxes strictly inside the collar hole. For a
        // circular core |Sθ × St|² = R²(A²+B²). The reach condition
        // prevents excluding any part of the separate near miss.
        if let Some(pinch) = &self.tube.pinch {
            let (t0, theta0) = pinch.collar.at;
            let dt = (t - num(t0)).range();
            let dx = (th - num(theta0) - constant(I::new(tau.next_down(), tau.next_up()))).range();
            let r = scalar(self.tube.radius) * scalar(pinch.rho);
            if h.hi() < (r * r).lo()
                && dx.lo() > -pinch.reach[0]
                && dx.hi() < pinch.reach[0]
                && dt.lo() > -pinch.reach[1]
                && dt.hi() < pinch.reach[1]
            {
                return Some(0.);
            }
        }
        let q = sub(spline(self.net, span, u, v), p);
        let d = dot(q, n);
        if h.lo() <= 0. || d.range().lo() <= 0. {
            return None;
        }
        let s = I(Some(h.0?.sqrt().ok()?));
        let r = scalar(self.tube.r);
        let a = dot(q, q) + constant(r * r);
        let k = a.range() + (r * d.range()).times(2.) / s;
        if k.lo() <= 0. {
            return None;
        }
        // RowShift.position, using the exact polynomial cancellation
        // *before* taking ranges (especially important at small |N|).
        let residual = sub(scale(q, d.scale(scalar(2.))), scale(n, a));
        let mut sum = ZERO;
        for component in residual {
            sum = sum + I(Some(component.range().0?.square().ok()?))
        }
        // The lower endpoint can be a tiny negative from adding
        // zeros outward. Only the upper endpoint is needed.
        let upper = (sum / (h * k)).bounds()?[1];
        Some(Interval::point(upper).ok()?.sqrt().ok()?.bounds()[1])
    }
    fn verify(
        &self,
        span: [usize; 2],
        rect: [[f64; 2]; 2],
        eps: f64,
        depth: usize,
    ) -> Option<(usize, f64)> {
        if let Some(e) = self.bound(span, rect) {
            if e <= eps {
                return Some((usize::from(e > 0.), e));
            }
        }
        if depth >= 16 {
            return None;
        }
        let i = depth % 2;
        let [a, b] = rect[i];
        let (mut left, mut right) = (rect, rect);
        left[i][1] = 0.5 * (a + b);
        right[i][0] = left[i][1];
        let (n, x) = self.verify(span, left, eps, depth + 1)?;
        let (m, y) = self.verify(span, right, eps, depth + 1)?;
        Some((n + m, x.max(y)))
    }

    /// Return the number of boxes and worst upper bound. A missed
    /// tolerance or an invalid interval fails the entire rectangle.
    pub fn certify(&self, rect: [[f64; 2]; 2], eps: f64) -> Option<(usize, f64)> {
        // This audit uses the crossed fixture's unrotated ring frame.
        // The collar reduction assumes exact orthonormality.
        let f = &self.tube.ring.frame;
        if [f.x, f.y, f.z] != [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
            || !(self.tube.radius > 0. && self.tube.r > 0.)
            || (self.net.du, self.net.dv) != (5, 5)
            || self.net.weights.is_some()
            || !(eps > 0. && eps.is_finite() && self.side.abs() == 1.)
            || !(self.width > 0. && self.width < std::f64::consts::PI && self.duration > 0.)
            || !rect
                .iter()
                .zip(self.net.domain())
                .all(|(&[a, b], [lo, hi])| lo <= a && a < b && b <= hi)
        {
            return None;
        }
        let spans = |knots: &[f64], [a, b]: [f64; 2]| {
            knots
                .windows(2)
                .enumerate()
                .filter_map(|(i, k)| {
                    let (x, y) = (a.max(k[0]), b.min(k[1]));
                    (x < y).then_some((i, [x, y]))
                })
                .collect::<Vec<_>>()
        };
        let cols = spans(&self.net.uknots, rect[0]);
        let rows = spans(&self.net.vknots, rect[1]);
        let parts = cad_kernel::util::par::indices(cols.len(), |k| {
            let (i, x) = cols[k];
            let (mut count, mut worst) = (0, 0f64);
            for &(j, y) in &rows {
                let (n, e) = self.verify([i, j], [x, y], eps, 0)?;
                count += n;
                worst = worst.max(e);
            }
            Some((count, worst))
        });
        let (mut count, mut worst) = (0, 0f64);
        for result in parts {
            let (n, e) = result?;
            count += n;
            worst = worst.max(e);
        }
        (count > 0).then_some((count, worst))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn product_encloses_discarded_mixed_terms() {
        let x = Model::variable([-1., 1.], 0);
        let y = Model::variable([-1., 1.], 1);
        let m = x * x * x * y * y * y;
        let r = m.range().0.unwrap();
        assert!(r.contains(-1.) && r.contains(1.));
        let tail = (m + x) * (m - y);
        for i in -5..=5 {
            for j in -5..=5 {
                let (a, b) = (i as f64 / 5., j as f64 / 5.);
                let p = (a * b).powi(3);
                assert!(tail.range().0.unwrap().contains((p + a) * (p - b)));
            }
        }
    }

    #[test]
    fn bump_includes_the_cutoff_and_sine_includes_the_remainder() {
        let x = Model::variable([0.75, 1.25], 0);
        let r = bump(x).unwrap().range().0.unwrap();
        assert!(r.contains(0.) && r.contains((1. - 0.75f64.powi(2)).powi(5)));
        let x = Model::variable([-0.5, 0.5], 0);
        let (_, c) = x.sin_cos().unwrap();
        let fourth =
            num(1.) - (x * x).scale(ONE / scalar(2.)) + (x * x * x * x).scale(ONE / scalar(24.));
        let delta = (c - fourth).range().0.unwrap();
        assert!(delta.contains(0.5f64.cos() - (1. - 0.5f64.powi(2) / 2. + 0.5f64.powi(4) / 24.)));
    }
}
