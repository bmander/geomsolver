//! Charts across changes of the two incident source seams. Where
//! station cannot be solved from normal and time, solve for time
//! from station and normal on the first-harmonic chart instead.
use crate::util::fmath::Det;
use super::*;
use crate::enclose::Patch;
use crate::geom::{Box3, DefinedSurface, SurfaceDefinition};
use crate::jets::{self, Coef, S, S3};
use crate::util::interval::{Iv, Num};
use crate::KernelError;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Chart {
    Plane(usize, usize),
    Corner(usize),
    Cone(Span),
    Fan(Span),
    TimedFan(Span, f64),
    Station(usize, usize),
    Angle(usize),
    Saddle(usize, f64, Span),
}
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Support {
    law: Law,
    sign: V,
    chart: Chart,
    rates: [[V; 3]; 2],
    slope: V,
    time: Span,
    placement: Rigid,
    size: f64,
}

// The same source and pose equations evaluate first derivatives,
// interval bounds and the kernel's higher-order Taylor jets.
trait Read: Num {
    fn angle(self) -> Self;
}
impl Read for Iv {
    fn angle(self) -> Self {
        let f = crate::util::fmath::atan;
        Iv::new(f(self.lo()) - 2e-15, f(self.hi()) + 2e-15)
    }
}
// Value and two first partials for the point evaluator. Using the
// full cubic Taylor algebra here would dominate mass integration.
#[derive(Clone, Copy)]
struct Dual(f64, f64, f64);
use std::ops::{Add, Div, Mul, Neg, Sub};
impl Add for Dual {
    type Output = Self;
    fn add(self, x: Self) -> Self {
        Self(self.0 + x.0, self.1 + x.1, self.2 + x.2)
    }
}
impl Sub for Dual {
    type Output = Self;
    fn sub(self, x: Self) -> Self {
        Self(self.0 - x.0, self.1 - x.1, self.2 - x.2)
    }
}
impl Neg for Dual {
    type Output = Self;
    fn neg(self) -> Self {
        Self(-self.0, -self.1, -self.2)
    }
}
impl Mul for Dual {
    type Output = Self;
    fn mul(self, x: Self) -> Self {
        Self(self.0 * x.0, self.0 * x.1 + self.1 * x.0, self.0 * x.2 + self.2 * x.0)
    }
}
impl Div for Dual {
    type Output = Self;
    fn div(self, x: Self) -> Self {
        let y = self.0 / x.0;
        Self(y, (self.1 - y * x.1) / x.0, (self.2 - y * x.2) / x.0)
    }
}
impl Dual {
    fn map(self, v: f64, d: f64) -> Self {
        Self(v, d * self.1, d * self.2)
    }
}
impl Num for Dual {
    fn of(x: f64) -> Self {
        Self(x, 0., 0.)
    }
    fn sqrt(self) -> Self {
        let v = self.0.sqrt();
        self.map(v, 0.5 / v)
    }
    fn sin_cos(self) -> (Self, Self) {
        let (s, c) = Num::sin_cos(self.0);
        (self.map(s, c), self.map(c, -s))
    }
    fn real(self) -> Option<f64> {
        Some(self.0)
    }
    fn iv(self) -> Iv {
        Iv::point(self.0)
    }
    fn from_iv(x: Iv) -> Self {
        Self::of(0.5 * (x.lo() + x.hi()))
    }
}
impl Read for Dual {
    fn angle(self) -> Self {
        self.map(crate::util::fmath::atan(self.0), 1. / (1. + self.0 * self.0))
    }
}
impl<C: Coef> Read for S<C> {
    fn angle(self) -> Self {
        let x = self;
        let a = x.value();
        let angle = crate::util::fmath::atan;
        let value = if let Some(y) = a.real() {
            C::of(angle(y))
        } else {
            let y = a.iv();
            C::from_iv(Iv::new(angle(y.lo()) - 2e-15, angle(y.hi()) + 2e-15))
        };
        let mut dx = x;
        dx.c[0] = C::of(0.);
        let b = C::of(1.) / (C::of(1.) + a * a);
        let d = dx * S::constant(b);
        S::constant(value) + d - d * d * S::constant(a) + d * d * d * S::constant(a * a - C::of(1. / 3.))
    }
}
fn constant3<X: Num>(v: V) -> [X; 3] {
    v.map(X::of)
}
fn product<X: Num>(a: [X; 3], b: [X; 3]) -> X {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn rotate<X: Num>(s: Screw, t: X, x: [X; 3]) -> [X; 3] {
    let (sn, cs) = t.scaled(s.ratio).sin_cos();
    let v = [0, 1, 2].map(|i| x[i] - X::of(s.origin[i]));
    let along = product(v, constant3(s.axis)) * (X::of(1.) - cs);
    [0, 1, 2].map(|i| {
        let (j, k) = ((i + 1) % 3, (i + 2) % 3);
        X::of(s.origin[i])
            + along.scaled(s.axis[i])
            + v[i] * cs
            + (v[k].scaled(s.axis[j]) - v[j].scaled(s.axis[k])) * sn
    })
}
impl hull::Hull {
    // One orthonormal chart per feature. The frame origin lies on
    // its inset support. Station is the free coordinate of a cylinder.
    // Corner normals are written (1,s,w), solving w from tangency.
    pub(super) fn poly_support(
        &self,
        mut law: Law,
        k: Face,
        boundary: impl Iterator<Item = Option<(V, f64)>>,
    ) -> Option<Support> {
        let ids = &self.flags[k.0];
        let flag = |j: usize| self.poly.flags[j];
        let radius = law.r;
        let size = norm(law.h);
        let mid = law.roll.iter().sum::<f64>() * 0.5;
        let v = law.twist(mid);
        let (frame, sign, h, chart, axis) = match self.poly.surfaces[k.0] {
            Surface::Sphere(f, _) => {
                let x = unit(sub(f.o, self.poly.center));
                let w = v.velocity(f.o);
                let z = sub(w, scale(x, dot(x, w)));
                if norm(z) < 1e-10 {
                    return None;
                }
                let frame = Frame::new(f.o, z, x);
                let mut span = [f64::INFINITY, f64::NEG_INFINITY];
                for &id in ids {
                    let [a, b, _] = frame.dir_local(flag(id).n);
                    if a <= 0. {
                        return None;
                    }
                    span = [span[0].min(b / a), span[1].max(b / a)];
                }
                if span[0] >= span[1] {
                    return None;
                }
                (frame, [1.; 3], [0.; 3], Chart::Cone(span), None)
            }
            Surface::Cylinder(f, _) => {
                let mut lo = f64::INFINITY;
                let mut hi = f64::NEG_INFINITY;
                for &id in ids {
                    let z = f.local(flag(id).c)[2];
                    lo = lo.min(z);
                    hi = hi.max(z);
                }
                let o = add(f.o, scale(f.z, (lo + hi) / 2.));
                (
                    Frame::new(o, f.z, scale(f.x, -1.)),
                    [1., 1., 0.],
                    [0., 0., (hi - lo) * 0.5],
                    Chart::Station(2, 1),
                    Some(2),
                )
            }
            Surface::Plane(_) => {
                let n = flag(ids[0]).n;
                let slope = cross(n, v.omega);
                if norm(slope) < 1e-12 {
                    return None;
                }
                let o = scale(ids.iter().fold([0.; 3], |c, &id| add(c, flag(id).c)), 1. / ids.len() as f64);
                let frame = Frame::new(o, n, slope);
                let h = [0, 1, 2]
                    .map(|i| ids.iter().map(|&id| frame.local(flag(id).c)[i].abs()).fold(0., f64::max));
                (frame, [0., 0., 1.], [h[0], h[1], 0.], Chart::Plane(0, 1), Some(1))
            }
            _ => return None,
        };
        law.f = frame;
        law.h = h;
        let coefficients = super::super::events::coefficients(frame, law.screws, 0.);
        let at = |q| coefficients(frame.at(q));
        let mut q = h.map(|x| -x);
        let base = at(q);
        let slope = if matches!(chart, Chart::Plane(..)) {
            let top = at([h[0], -h[1], 0.]);
            scale(sub(top[2], base[2]), 0.5 / h[0])
        } else {
            [0.; 3]
        };
        if let Some(i) = axis {
            q[i] = h[i];
        }
        let s = Support {
            law,
            sign,
            chart,
            rates: [base, at(q)],
            slope,
            time: law.roll,
            placement: Rigid::identity(),
            size: size + radius,
        };
        if s.enclose(s.domain()).bounded() {
            return Some(s);
        }
        if !matches!(chart, Chart::Station(..)) {
            return None;
        }
        // If the transverse velocity can vanish, switch the independent
        // coordinate to the normal's slope in the bisector frame.
        let mut span = [f64::INFINITY, f64::NEG_INFINITY];
        for &id in ids {
            let [x, y, _] = frame.dir_local(flag(id).n);
            if !(x > 0.) {
                return None;
            }
            span = [span[0].min(y / x), span[1].max(y / x)];
        }
        if !(span[0] < span[1]) {
            return None;
        }
        let s = Support { chart: Chart::Fan(span), ..s };
        if s.enclose(s.domain()).bounded() {
            return Some(s);
        }
        if law.screws[0].ratio == 0. {
            return None;
        }
        // The two time roots have opposite derivative signs. Use a
        // point on the trim to choose the branch. The linear term
        // alone ignores both the normal slope and the station.
        let mut boundary = boundary.peekable();
        let (x, t) = (*boundary.peek()?)?;
        let q = frame.local(law.pose(t).inverse().point(x));
        let z = (1. + q[2] / h[2]) * 0.5;
        let rates = s.rates.map(|v| add(scale(v[0], q[0]), scale(v[1], q[1])));
        let [_, linear, quadratic] = add(scale(rates[0], 1. - z), scale(rates[1], z));
        let branch = (linear + 2. * quadratic * (0.5 * law.screws[0].ratio * t).dtan()).signum();
        let s = Support { chart: Chart::TimedFan(span, branch), time: [0., 1.], ..s };
        if s.enclose(s.domain()).bounded() {
            return Some(s);
        }
        // A separated sector of a cylinder can occupy just a small
        // part of the cone. The inverse time chart may have no real
        // roots beyond it. Bound the sector used by the trims and
        // still require an enclosure over the entire resulting chart.
        let [mut lo, mut hi] = [f64::INFINITY, f64::NEG_INFINITY];
        let mut time = [f64::INFINITY, f64::NEG_INFINITY];
        for state in boundary {
            let (x, t) = state?;
            let q = frame.local(law.pose(t).inverse().point(x));
            if !(q[0] > 0.) {
                return None;
            }
            time = [time[0].min(t), time[1].max(t)];
            let a = q[1] / q[0];
            lo = lo.min(a);
            hi = hi.max(a);
        }
        if !(lo < hi) {
            return None;
        }
        let pad = 0.02 * (span[1] - span[0]);
        let span = [span[0].max(lo - pad), span[1].min(hi + pad)];
        // The station, slope and time inversions have different singular
        // sets. A zero outside the exposed time and normal intervals
        // need not disqualify the whole supporting cylinder.
        let dt = 0.02 * (time[1] - time[0]);
        let time = [law.roll[0].max(time[0] - dt), law.roll[1].min(time[1] + dt)];
        for chart in [Chart::TimedFan(span, branch), Chart::Fan(span), chart] {
            let time = if matches!(chart, Chart::TimedFan(..)) { [0., 1.] } else { time };
            let candidate = Support { chart, time, ..s };
            if time[0] < time[1] && candidate.enclose(candidate.domain()).bounded() {
                return Some(candidate);
            }
        }
        None
    }
}
impl Core {
    pub(super) fn box_support(&self, law: Law, k: Face) -> Option<Support> {
        let sign = self.sign(k);
        let v = law.twist(0.);
        let center = v.v0;
        let dominant = (0..3).max_by(|&a, &b| center[a].abs().total_cmp(&center[b].abs()))?;
        let free: Vec<_> = (0..3).filter(|&i| sign[i] == 0.).collect();
        let mut key = (0..3).fold(0usize, |key, i| key + if sign[i] > 0. { 1 << i } else { 0 });
        let at = super::super::events::rates(self, law.screws, 0.);
        let mut time = law.roll;
        let (axis, chart) = match free[..] {
            [] => (None, Chart::Corner(dominant)),
            [i] if i != dominant => (Some(i), Chart::Station(i, dominant)),
            [i] => {
                let [j, l] = [(i + 1) % 3, (i + 2) % 3];
                let d = cross(v.omega, AXES[i]);
                if sign[j] * sign[l] * d[j] * d[l] > 0. {
                    (Some(i), Chart::Angle(i))
                } else {
                    time = [0., 1.];
                    let branch = (at[key][j][1] * sign[j]).signum();
                    (Some(i), Chart::Saddle(i, branch, [0., 1.]))
                }
            }
            [i, j] => {
                let rate = |k: usize| dot(sign, cross(v.omega, AXES[k])).abs();
                let (a, b) = if rate(i) > rate(j) { (i, j) } else { (j, i) };
                (Some(b), Chart::Plane(a, b))
            }
            _ => return None,
        };
        let rates = if let Some(i) = axis {
            if let Chart::Plane(a, _) = chart {
                // The station in b provides the base point. Use
                // rates from the lower end of the solved axis a.
                key &= !(1 << a);
            }
            [at[key], at[key | (1 << i)]]
        } else {
            [at[key]; 2]
        };
        let slope = if let Chart::Plane(a, _) = chart {
            [0, 1, 2].map(|i| {
                dot(sign, sub(at[key | (1 << a)].map(|v| v[i]), at[key].map(|v| v[i]))) / (2. * law.h[a])
            })
        } else {
            [0.; 3]
        };
        let mut support = Support {
            law,
            slope,
            sign,
            chart,
            rates,
            time,
            placement: Rigid::identity(),
            size: 4. * norm(law.h) + 2. * norm(center) * (law.roll[1] - law.roll[0]),
        };
        // Time inversion can lose its real branch outside the trim.
        // Restrict the angular domain to an interval with a bounded
        // chart. Sewing still checks the original spatial boundaries.
        if let Chart::Saddle(i, branch, _) = chart {
            for pad in [0., 0.0625, 0.125, 0.25] {
                for span in [[0., 1. - pad], [pad, 1.], [pad, 1. - pad]] {
                    support.chart = Chart::Saddle(i, branch, span);
                    if support.enclose(support.domain()).bounded() {
                        return Some(support);
                    }
                    if pad == 0. {
                        break;
                    }
                }
            }
            return None;
        }
        Some(support)
    }
}
impl Support {
    pub(super) fn uv(&self, x: V, t: f64) -> Span {
        let q = self.law.f.local(self.law.pose(t).inverse().point(x));
        let s = self.sign;
        let h = self.law.h;
        let station = |i: usize| 0.5 * (q[i] / h[i] + 1.);
        let angle = |i: usize| {
            let [a, b] = [(i + 1) % 3, (i + 2) % 3].map(|j| s[j] * q[j] - h[j]);
            b / (a + b)
        };
        match self.chart {
            Chart::Plane(_, i) | Chart::Station(i, _) => [station(i), t],
            Chart::Corner(i) | Chart::Angle(i) => [angle(i), t],
            Chart::Saddle(i, _, [l, r]) => [(angle(i) - l) / (r - l), station(i)],
            Chart::TimedFan([l, h], _) => [(q[1] / q[0] - l) / (h - l), station(2)],
            Chart::Cone([l, h]) | Chart::Fan([l, h]) => [(q[1] / q[0] - l) / (h - l), t],
        }
    }
    fn at<X: Read>(&self, u: X, mut t: X) -> [X; 3] {
        let law = self.law;
        let [a, b] = law.screws;
        let s = self.sign;
        let h = law.h;
        let mut c = constant3([0, 1, 2].map(|i| s[i] * h[i]));
        let mut n = constant3(s);
        let station = |i: usize, w: X| (w.scaled(2.) - X::of(1.)).scaled(h[i]);
        let u = match self.chart {
            Chart::Saddle(_, _, [l, r]) => X::of(l) + u.scaled(r - l),
            _ => u,
        };
        if let Chart::Corner(i) | Chart::Angle(i) | Chart::Saddle(i, ..) = self.chart {
            n[i] = X::of(0.);
            let [j, k] = [(i + 1) % 3, (i + 2) % 3];
            n[j] = (X::of(1.) - u).scaled(s[j]);
            n[k] = u.scaled(s[k]);
        }
        if let Chart::TimedFan([a, b], _) = self.chart {
            n = [X::of(1.), X::of(a) + u.scaled(b - a), X::of(0.)];
        }
        if let Chart::Saddle(_, branch, _) | Chart::TimedFan(_, branch) = self.chart {
            let i = match self.chart {
                Chart::Saddle(i, ..) => i,
                _ => 2,
            };
            c[i] = station(i, t);
            let [l, r] = self.rates.map(|m| [0, 1, 2].map(|j| product(n, constant3(m.map(|v| v[j])))));
            let [a0, a1, a2] = [0, 1, 2].map(|j| l[j] + t * (r[j] - l[j]));
            let disc = a1 * a1 - (a0 * a2).scaled(4.);
            let half = a0.scaled(-2.) / (a1 + disc.sqrt().scaled(branch));
            t = half.angle().scaled(2. / a.ratio);
        } else {
            let (sn, cs) = t.scaled(a.ratio).sin_cos();
            let rate = |[x, y, z]: V| X::of((x + z) * 0.5) + cs.scaled((x - z) * 0.5) + sn.scaled(y * 0.5);
            let [l, r] = self.rates.map(|m| m.map(rate));
            let v = [0, 1, 2].map(|i| l[i] + (r[i] - l[i]) * u);
            match self.chart {
                Chart::Fan([a, b]) => {
                    n = [X::of(1.), X::of(a) + u.scaled(b - a), X::of(0.)];
                    let (x, y) = (product(n, l), product(n, r));
                    c[2] = station(2, x / (x - y));
                }
                Chart::Cone([a, b]) => {
                    n = [X::of(1.), X::of(a) + u.scaled(b - a), X::of(0.)];
                    n[2] = -product(n, v) / v[2];
                }
                Chart::Corner(i) => n[i] = -product(n, v) / v[i],
                Chart::Station(i, d) => {
                    let j = 3 - i - d;
                    c[i] = station(i, u);
                    n[d] = -v[j].scaled(s[j]) / v[d];
                }
                Chart::Angle(i) => {
                    let (x, y) = (product(n, l), product(n, r));
                    c[i] = station(i, x / (x - y));
                }
                Chart::Plane(i, j) => {
                    c[j] = station(j, u);
                    let slope = rate(self.slope);
                    c[i] = X::of(-h[i]) - product(n, v) / slope;
                }
                Chart::Saddle(..) | Chart::TimedFan(..) => unreachable!(),
            }
        }
        let length = product(n, n).sqrt();
        let y = [0, 1, 2].map(|i| c[i] + (n[i] / length).scaled(law.r));
        let f = law.f;
        let x = [0, 1, 2]
            .map(|i| X::of(f.o[i]) + y[0].scaled(f.x[i]) + y[1].scaled(f.y[i]) + y[2].scaled(f.z[i]));
        let point = rotate(b, -t, rotate(a, t, x));
        [0, 1, 2].map(|i| X::of(self.placement.t[i]) + product(point, constant3(self.placement.r[i])))
    }
}
impl Support {
    fn eval(&self, [u, t]: Span) -> (V, V, V) {
        let p = self.at(Dual(u, 1., 0.), Dual(t, 0., 1.));
        (p.map(|x| x.0), p.map(|x| x.1), p.map(|x| x.2))
    }
    fn box_for(&self, over: [Span; 2], depth: u32) -> Box3 {
        let [u, v] = over.map(|[a, b]| Iv::new(a, b));
        let p = self.at(u, v);
        let span = [0, 1].map(|i| over[i][1] - over[i][0]);
        let axis = usize::from(span[1] > span[0] * (self.time[1] - self.time[0]));
        if depth < 16 && p.iter().any(|x| x.bounds().is_none() || x.hi() - x.lo() > 2. * norm(self.law.h)) {
            let [a, b] = over[axis];
            let m = (a + b) * 0.5;
            if a < m && m < b {
                let [(l, h), (r, s)] = [[a, m], [m, b]].map(|part| {
                    let mut small = over;
                    small[axis] = part;
                    self.box_for(small, depth + 1)
                });
                return ([0, 1, 2].map(|j| l[j].min(r[j])), [0, 1, 2].map(|j| h[j].max(s[j])));
            }
        }
        (p.map(Iv::lo), p.map(Iv::hi))
    }
    fn range(&self, over: [Span; 2], depth: u32) -> Patch<2> {
        let [u, t] = over.map(|[a, b]| Iv::new(a, b));
        let q = self.at(S::var(0, u), S::var(1, t));
        let mut p = Patch { at: q.map(|x| x.value()), d: [0, 1].map(|i| q.map(|x| x.d(i))), proved: true };
        if !p.bounded() && depth < 10 {
            let mut bounds = over;
            let i = usize::from(
                (over[1][1] - over[1][0]) > (over[0][1] - over[0][0]) * (self.time[1] - self.time[0]),
            );
            let [l, h] = over[i];
            let m = (l + h) * 0.5;
            if l < m && m < h {
                bounds[i] = [l, m];
                let a = self.range(bounds, depth + 1);
                bounds[i] = [m, h];
                let b = self.range(bounds, depth + 1);
                let hull = |a: [Iv; 3], b: [Iv; 3]| [0, 1, 2].map(|k| a[k].hull(b[k]));
                p = Patch { at: hull(a.at, b.at), d: [0, 1].map(|j| hull(a.d[j], b.d[j])), proved: true };
            }
        }
        p
    }
    fn clamp(&self, x: Span) -> Span {
        [x[0].clamp(0., 1.), x[1].clamp(self.time[0], self.time[1])]
    }
}

impl SurfaceDefinition for Support {
    fn spline_net(&self, tol: f64) -> Option<Result<(crate::nurbs::Net, f64), KernelError>> {
        Some(super::super::native::contact_net(self, true, tol))
    }
    fn kind(&self) -> &'static str {
        "rounded polyhedron contact"
    }
    fn domain(&self) -> [Span; 2] {
        [[0., 1.], self.time]
    }
    fn breaks(&self, _: usize, _: Span) -> Vec<f64> {
        Vec::new()
    }
    fn periods(&self) -> [Option<f64>; 2] {
        [None, None]
    }
    fn d1(&self, uv: Span) -> (V, V, V) {
        self.eval(self.clamp(uv))
    }
    fn jet(&self, u: jets::M, v: jets::M) -> Option<jets::M3> {
        Some(self.at(u, v))
    }
    fn jet_at(&self, u: S<f64>, v: S<f64>) -> Option<S3<f64>> {
        Some(self.at(u, v))
    }
    fn enclose(&self, over: [Span; 2]) -> Patch<2> {
        self.range(over, 0)
    }
    fn bounds(&self, over: [Span; 2]) -> Box3 {
        let domain = self.domain();
        self.box_for([0, 1].map(|i| over[i].map(|t| t.clamp(domain[i][0], domain[i][1]))), 0)
    }
    fn feature(&self) -> f64 {
        self.law.r
    }
    fn reach(&self) -> f64 {
        self.size
    }
    fn sheet(&self) -> bool {
        true
    }
    fn newton(&self, p: V, hint: Span) -> Span {
        let mut x = self.clamp(hint);
        for _ in 0..24 {
            let (q, du, dv) = self.eval(x);
            let step = crate::geom::solved(du, dv, sub(p, q));
            if !step.iter().all(|s| s.is_finite()) {
                break;
            }
            let mut h = 1.;
            let mut next = x;
            for _ in 0..12 {
                let y = self.clamp([0, 1].map(|i| x[i] + step[i] * h));
                if y == x {
                    break;
                }
                if norm(sub(self.eval(y).0, p)) < norm(sub(q, p)) {
                    next = y;
                    break;
                }
                h *= 0.5;
            }
            if next == x {
                break;
            }
            x = next;
        }
        x
    }
    fn inverse(&self, p: V) -> Span {
        let mut best = self.newton(p, [0.5, (self.time[0] + self.time[1]) * 0.5]);
        let mut d = norm(sub(self.eval(best).0, p));
        for u in [0., 1.] {
            for t in self.time {
                let q = self.newton(p, [u, t]);
                let e = norm(sub(self.eval(q).0, p));
                if e < d {
                    best = q;
                    d = e;
                }
            }
        }
        best
    }
    fn moved(&self, m: &Rigid) -> DefinedSurface {
        DefinedSurface::new(Self { placement: self.placement.then(m), ..self.clone() })
    }
    fn reflected(&self, _: &Frame, _: &Rigid) -> Result<(Surface, bool), KernelError> {
        Err(KernelError::refused("reflection of a rounded contact is unsupported"))
    }
}
