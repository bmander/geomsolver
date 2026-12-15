//! A certified cubic representation of a piecewise quintic ruled self-intersection.
//! z is the squared half-separation of the two local station times.
//! The implicit midpoint m(z) remains regular at many folded endpoints
//! where the four-parameter intersection Jacobian is singular.
use crate::family::{Run, Sheet};
use crate::nurbs::BSpline;
use crate::util::interval::{Iv, Num};
use std::ops::{Add, Div, Mul, Sub};
type V = [f64; 3];
type Net = [[Iv; 6]; 6];
type P<const N: usize> = [Series<N>; 3];
const I: fn(f64) -> Iv = Iv::point;

// Normalized Taylor coefficients (derivative / factorial) at an
// arbitrary point of an interval. Every operation rounds outwards.
#[derive(Clone, Copy)]
struct Series<const N: usize>([Iv; N]);

impl<const N: usize> Series<N> {
    fn constant(x: Iv) -> Self {
        let mut a = [I(0.); N];
        a[0] = x;
        Self(a)
    }
    fn variable(x: Iv) -> Self {
        let mut a = Self::constant(x);
        a.0[1] = I(1.);
        a
    }
}
impl<const N: usize> Add for Series<N> {
    type Output = Self;
    fn add(self, b: Self) -> Self {
        Self(std::array::from_fn(|i| self.0[i] + b.0[i]))
    }
}
impl<const N: usize> Sub for Series<N> {
    type Output = Self;
    fn sub(self, b: Self) -> Self {
        Self(std::array::from_fn(|i| self.0[i] - b.0[i]))
    }
}
impl<const N: usize> Mul for Series<N> {
    type Output = Self;
    fn mul(self, b: Self) -> Self {
        Self(std::array::from_fn(|i| {
            (0..=i).fold(I(0.), |a, k| a + self.0[k] * b.0[i - k])
        }))
    }
}
impl<const N: usize> Div for Series<N> {
    type Output = Self;
    fn div(self, b: Self) -> Self {
        let mut y = [I(0.); N];
        for i in 0..N {
            y[i] = (1..=i).fold(self.0[i], |a, k| a - b.0[k] * y[i - k]) / b.0[0];
        }
        Self(y)
    }
}

fn cross<const N: usize>(a: P<N>, b: P<N>) -> P<N> {
    std::array::from_fn(|i| {
        let (j, k) = ((i + 1) % 3, (i + 2) % 3);
        a[j] * b[k] - a[k] * b[j]
    })
}
fn dot<const N: usize>(a: P<N>, b: P<N>) -> Series<N> {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
// In a pair of different pieces, expand the same reference polynomial
// at m ± h. Only the residuals are divided by h. Evaluating each small
// residual in its own station coordinate avoids subtracting two large
// interval boxes and losing the derivative bounds in the cancellation.
struct Residual {
    local_origin: Iv,
    width: Iv,
    delta: Net,
}

impl Residual {
    fn new(reference: &Net, actual: &Net, [lo, hi]: [Iv; 2]) -> Self {
        let local_origin = (lo + hi).times(0.5);
        let width = (hi - lo).times(0.5);
        let delta = std::array::from_fn(|i| {
            // Compose reference(local_origin + width*x) by Horner.
            let mut p = [I(0.); 6];
            p[0] = reference[i][5];
            for (degree, &a) in reference[i][..5].iter().rev().enumerate() {
                for k in (1..=degree + 1).rev() {
                    p[k] = local_origin * p[k] + width * p[k - 1];
                }
                p[0] = a + local_origin * p[0];
            }
            std::array::from_fn(|k| actual[i][k] - p[k])
        });
        Self {
            local_origin,
            width,
            delta,
        }
    }
    fn at<const N: usize>(&self, t: Series<N>) -> [Series<N>; 6] {
        let x = (t - Series::constant(self.local_origin)) / Series::constant(self.width);
        self.delta.map(|row| {
            row[..5]
                .iter()
                .rev()
                .fold(Series::constant(row[5]), |a, &v| {
                    a * x + Series::constant(v)
                })
        })
    }
}

struct Chart {
    base: Net,
    residual: Option<[Residual; 2]>,
}

impl<const N: usize> Series<N> {
    // h²=z. Used only after the first station exit, strictly away from h=0.
    fn sqrt(self) -> Self {
        let mut h = [I(0.); N];
        h[0] = self.0[0].sqrt();
        for k in 1..N {
            let rest = (1..k).fold(self.0[k], |a, j| a - h[j] * h[k - j]);
            h[k] = rest / h[0].times(2.);
        }
        Self(h)
    }
}

struct Pair<const N: usize> {
    p: P<N>,
    q: P<N>,
    d: P<N>,
    e: P<N>,
}
impl<const N: usize> Pair<N> {
    fn at(c: &Chart, m: Series<N>, z: Series<N>) -> Self {
        let correction = c.residual.as_ref().map(|[left, right]| {
            let h = z.sqrt();
            (left.at(m - h), right.at(m + h), h)
        });
        let split = |i: usize| {
            let mut a = Series::constant(c.base[i][5]);
            let mut b = Series::constant(I(0.));
            for &k in c.base[i][..5].iter().rev() {
                (a, b) = (Series::constant(k) + m * a + z * b, a + m * b)
            }
            if let Some((left, right, h)) = &correction {
                let half = Series::constant(I(0.5));
                a = a + (left[i] + right[i]) * half;
                b = b + (right[i] - left[i]) * half / *h;
            }
            (a, b)
        };
        let ends = [0, 3].map(|i| {
            let xyz: [_; 3] = std::array::from_fn(|k| split(i + k));
            (xyz.map(|v| v.0), xyz.map(|v| v.1))
        });
        let [(p, q), (a, b)] = ends;
        Self {
            p,
            q,
            d: std::array::from_fn(|k| a[k] - p[k]),
            e: std::array::from_fn(|k| b[k] - q[k]),
        }
    }
    fn gap(&self) -> Series<N> {
        dot(self.q, cross(self.d, self.e))
    }
    fn position(&self, z: Series<N>, mixed: bool) -> Option<(P<N>, Series<N>, Series<N>)> {
        let n = cross(self.d, self.e);
        let nn = dot(n, n);
        if !(nn.0[0].lo() > 0.) {
            return None;
        }
        let a = cross(self.q, self.d);
        let b = cross(self.e, self.q);
        // At a root these numerators are r*n and w*n. Taking a single
        // nonzero component avoids repeated interval dependencies in
        // the higher derivatives of the residual corrections.
        let (r, w) = if mixed {
            let i =
                (0..3).max_by(|&a, &b| n[a].0[0].mid().abs().total_cmp(&n[b].0[0].mid().abs()))?;
            if n[i].0[0].has_zero() {
                return None;
            }
            (a[i] / n[i], b[i] / n[i])
        } else {
            (dot(a, n) / nn, dot(b, n) / nn)
        };
        Some((
            std::array::from_fn(|k| self.p[k] + self.d[k] * r + self.e[k] * (z * w)),
            r,
            w,
        ))
    }
}

fn gap(c: &Chart, m: Iv, z: Iv) -> [Iv; 2] {
    Pair::<2>::at(c, Series::variable(m), Series::constant(z))
        .gap()
        .0
}

// Strict scalar interval Newton inclusion for every z in the span.
// Use the same root at shared endpoints by including the endpoint
// brackets in the uniqueness interval.
fn root(c: &Chart, z: Iv, guess: f64, ends: Iv) -> Option<(Iv, Iv)> {
    isolate(|m| gap(c, m, z), guess, ends)
}
fn isolate(eval: impl Fn(Iv) -> [Iv; 2], guess: f64, ends: Iv) -> Option<(Iv, Iv)> {
    let [g, d] = eval(I(guess));
    if d.has_zero() {
        return None;
    }
    let mut radius = (2. * (g / d).mag()).max(1e-13);
    for _ in 0..4 {
        if !radius.is_finite() || radius > 2. {
            return None;
        }
        let domain = Iv::new(guess - radius, guess + radius).hull(ends);
        let slope = eval(domain)[1];
        if slope.has_zero() {
            return None;
        }
        let image = I(guess) - g / slope;
        if image.lo() > domain.lo() && image.hi() < domain.hi() {
            return Some((image, slope));
        }
        radius *= 2.;
    }
    None
}

// Differentiate G(m(z),z) = 0 one coefficient at a time. With
// m_k temporarily zero the remaining coefficient is the known term.
fn implicit<const N: usize>(c: &Chart, m: Iv, z: Iv, d: Iv) -> Series<N> {
    let mut x = Series::constant(m);
    for k in 1..N {
        let g = Pair::at(c, x, Series::variable(z)).gap();
        x.0[k] = -g.0[k] / d;
    }
    x
}

#[derive(Clone, Copy)]
struct End {
    z: Iv,
    m: Iv,
    p: P<2>,
    point: V,
    u: [Iv; 2],
}
fn endpoint(c: &Chart, z: f64, mut m: f64, point: Option<V>) -> Option<End> {
    for _ in 0..6 {
        let [g, d] = gap(c, I(m), I(z));
        let delta = (g / d).mid();
        m -= delta;
        if delta.abs() < 1e-13 {
            break;
        }
    }
    let (m, slope) = root(c, I(z), m, I(m))?;
    end(c, I(z), m, slope, point)
}
fn end(c: &Chart, z: Iv, m: Iv, slope: Iv, point: Option<V>) -> Option<End> {
    let x = implicit::<2>(c, m, z, slope);
    let v = Series::variable(z);
    let (p, r, w) = Pair::at(c, x, v).position(v, c.residual.is_some())?;
    let point = point.unwrap_or_else(|| p.map(|a| a.0[0].mid()));
    let h = z.sqrt();
    Some(End {
        z,
        m,
        p,
        point,
        u: [r.0[0] - h * w.0[0], r.0[0] + h * w.0[0]],
    })
}

fn span(c: &Chart, l: End, b: End, budget: f64, multi: bool) -> Option<([V; 4], f64)> {
    let range = l.z.hull(b.z);
    let (mid, slope) = root(c, range, 0.5 * (l.m.mid() + b.m.mid()), l.m.hull(b.m))?;
    let h = range.sqrt();
    if !multi && ((mid - h).lo() < -1. || (mid + h).hi() > 1.) {
        return None;
    }
    let m = implicit::<5>(c, mid, range, slope);
    // On multiple pieces require m-h to decrease and m+h to
    // increase, so the certified endpoint events bound both times.
    if multi && (h * m.0[1]).times(2.).mag() >= 1. {
        return None;
    }
    let z = Series::variable(range);
    let (p, r, w) = Pair::at(c, m, z).position(z, c.residual.is_some())?;
    // At an edge exit direct interval evaluation often straddles
    // the boundary. A fixed derivative sign in h makes the endpoint
    // enclosures sufficient even though du/dz is singular at z = 0.
    for (k, sign) in [-1., 1.].into_iter().enumerate() {
        let du = (h * r.0[1]).times(2.) + (w.0[0] + (range * w.0[1]).times(2.)).times(sign);
        let u = if du.lo() > 0. || du.hi() < 0. {
            l.u[k].hull(b.u[k])
        } else {
            r.0[0] + (h * w.0[0]).times(sign)
        };
        if u.lo() < 0. || u.hi() > 1. {
            return None;
        }
    }
    let dz = b.z - l.z;
    let half2 = dz.times(0.5) * dz.times(0.5);
    let mut poles = [l.point, [0.; 3], [0.; 3], b.point];
    let mut squared = I(0.);
    let mut pinned = I(0.);
    for k in 0..3 {
        let [a, da] = l.p[k].0;
        let [d, dd] = b.p[k].0;
        let ideal = [a, a + dz * da / I(3.), d - dz * dd / I(3.), d];
        poles[1][k] = ideal[1].mid();
        poles[2][k] = ideal[2].mid();
        // de Casteljau is convex. Separate the existing B-rep corner
        // from the fitting error; also bound the *actual* pinned curve.
        let error = |j: usize| (ideal[j] - I(poles[j][k])).mag();
        let rounding = (1..4).map(error).fold(0., f64::max);
        let remainder = I(p[k].0[4].mag()) * half2 * half2;
        let total = I(rounding.max(error(0))) + remainder;
        pinned = pinned + total * total;
        let err = I(rounding) + remainder;
        squared = squared + err * err;
    }
    let err = I(squared.hi()).sqrt().hi();
    let bound = I(pinned.hi()).sqrt().hi();
    let allowance = if l.z.hi() == 0. {
        crate::tolerant::ON_CURVE * budget
    } else {
        0.5 * budget
    };
    (err <= 0.5 * budget && bound <= allowance).then_some((poles, bound))
}

// Solve on the station itself. Fixing m-h or m+h leaves just the
// separation h unknown. Certify each one-sided endpoint separately.
fn event(c: &Chart, side: usize, station: Iv, other: [Iv; 2], mut guess: f64) -> Option<End> {
    let sign = if side == 0 { 1. } else { -1. };
    let on_edge = |v: Iv| {
        let h = Series::<2>::variable(v);
        let m = Series::constant(station) + h * Series::constant(I(sign));
        Pair::at(c, m, h * h).gap().0
    };
    for _ in 0..8 {
        if !(guess > 0.) {
            return None;
        }
        let [g, d] = on_edge(I(guess));
        let step = (g / d).mid();
        guess -= step;
        if step.abs() < 1e-13 {
            break;
        }
    }
    let (h, _) = isolate(on_edge, guess, I(guess))?;
    let m = station + h.times(sign);
    let t = station + h.times(2. * sign);
    if h.lo() <= 0. || t.lo() < other[0].hi() || t.hi() > other[1].lo() {
        return None;
    }
    let z = h * h;
    let slope = gap(c, m, z)[1];
    if slope.has_zero() {
        return None;
    }
    end(c, z, m, slope, None)
}

// A narrow interval may be needed to prove a derivative bound even
// when a single cubic fits many such intervals. Check a proposed
// replacement against the certified cubics by Bézier restriction.
struct Leaf {
    l: End,
    r: End,
    poles: [V; 4],
    bound: f64,
}

fn compact(leaves: &[Leaf], budget: f64) -> Option<([V; 4], f64)> {
    let l = leaves.first()?.l;
    let r = leaves.last()?.r;
    let dz = r.z - l.z;
    let mut poles = [l.point, [0.; 3], [0.; 3], r.point];
    for k in 0..3 {
        let [a, da] = l.p[k].0;
        let [b, db] = r.p[k].0;
        poles[1][k] = (a + dz * da / I(3.)).mid();
        poles[2][k] = (b - dz * db / I(3.)).mid();
    }
    // The polar form of the cubic in the power basis. Its values
    // at (s,s,s), (s,s,t), (s,t,t), (t,t,t) are the controls on
    // [s,t]. Evaluate differences before multiplying by intervals.

    let mut worst = 0f64;
    let mut s = I(0.);
    for (i, leaf) in leaves.iter().enumerate() {
        let t = if i + 1 == leaves.len() {
            I(1.)
        } else {
            (leaf.r.z - l.z) / dz
        };
        for j in 0..4 {
            let [a, b, c] = std::array::from_fn(|k| if k < j { t } else { s });
            let linear = a + b + c;
            let quadratic = a * b + b * c + c * a;
            let cubic = a * b * c;
            let mut sq = I(0.);
            for k in 0..3 {
                let [p, q, r, w] = poles.map(|v| I(v[k]));
                let (d, e, f) = (q - p, r - q, w - r);
                let diff = (p - I(leaf.poles[j][k]))
                    + linear * d
                    + quadratic * (e - d)
                    + cubic * ((f - e) - (e - d));
                sq = sq + diff * diff;
            }
            let total = I(leaf.bound) + I(sq.hi()).sqrt();
            if total.hi() > 0.5 * budget {
                return None;
            }
            worst = worst.max(total.hi());
        }
        s = t;
    }
    Some((poles, worst))
}
struct Fit {
    knots: Vec<f64>,
    poles: Vec<V>,
    bound: f64,
    work: usize,
}
impl Fit {
    fn append(&mut self, c: &Chart, mut l: End, r: End, budget: f64, multi: bool) -> Option<()> {
        if l.z.hi() >= r.z.lo() {
            return None;
        }
        if multi && l.z.hi() == 0. {
            l.point = l.p.map(|x| x.0[0].mid());
        }
        let mut stack = vec![(l, r, 0)];
        let mut leaves = vec![];
        let limit = if multi { 56 } else { 16 };
        while let Some((l, r, depth)) = stack.pop() {
            if let Some((poles, bound)) = span(c, l, r, budget, multi) {
                self.work += 1;
                if self.work > limit || multi && bound > 0.5 * budget {
                    return None;
                }
                leaves.push(Leaf { l, r, poles, bound })
            } else {
                if depth >= if multi { 11 } else { 7 } || self.work + stack.len() + 2 > limit {
                    return None;
                }
                let z = 0.5 * (l.z.mid() + r.z.mid());
                if !(l.z.hi() < z && z < r.z.lo()) {
                    return None;
                }
                let mid = endpoint(c, z, 0.5 * (l.m.mid() + r.m.mid()), None)?;
                stack.push((mid, r, depth + 1));
                stack.push((l, mid, depth + 1));
            }
        }
        let mut rest = &leaves[..];
        while let Some(first) = rest.first() {
            let mut n = 1;
            let (mut poles, mut err) = (first.poles, first.bound);
            if multi {
                for size in 2..=rest.len() {
                    let Some(candidate) = compact(&rest[..size], budget) else {
                        break;
                    };
                    n = size;
                    (poles, err) = candidate;
                }
                if first.l.z.hi() == 0. {
                    let mut sq = I(0.);
                    for k in 0..3 {
                        let d = I(poles[0][k]) - I(self.poles[0][k]);
                        sq = sq + d * d;
                    }
                    err = (I(err) + I(sq.hi()).sqrt()).hi();
                    if err > crate::tolerant::ON_CURVE * budget {
                        return None;
                    }
                }
            }
            let knot = rest[n - 1].r.z.mid();
            if knot <= *self.knots.last()? || self.poles.len() / 3 >= 16 {
                return None;
            }
            self.bound = self.bound.max(err);
            self.knots.extend([knot; 3]);
            self.poles.extend_from_slice(&poles[1..]);
            rest = &rest[n..];
        }
        Some(())
    }
}
/// Construct a regular branch of a piecewise quintic ruled sheet.
/// The caller supplies the pinch (fraction, time), the two exit times
/// and the two vertices already chosen by topology. The spline parameter
/// runs from zero to the squared local half-gap at exit. Within
/// each span identify equal Bézier fractions in the stored knot
/// interval and the exact (possibly irrational) event interval.
///
/// The returned Euclidean error bounds the whole pinned spline against
/// the one-sided intersections of the stored polynomial rails. At
/// joins the same control must meet the bound for both limits. This
/// does not assume exact continuity between separately rounded rail
/// polynomials. The fit uses half
/// the model tolerance. Only the first control may use the existing
/// ON_CURVE corner allowance. This does not bound the original motion's
/// approximation by the rails, prove that the exit is maximal, or certify
/// any subsequent trimming. Refuse if any span cannot be enclosed.
pub fn certified(
    sheet: &Sheet,
    [u, at]: [f64; 2],
    [left, right]: [f64; 2],
    [start, stop]: [V; 2],
    budget: f64,
) -> Option<(BSpline, f64)> {
    if !matches!(sheet.run, Run::Line) || sheet.is_ring() || sheet.closed {
        return None;
    }
    let spans = &sheet.stations.spans;
    let index = |s: f64| spans.partition_point(|v| v[1] < s);
    let j = index(at);
    let &[a, b] = spans.get(j)?;
    if !(left < at && at < right && a < at && at < b && budget.is_finite() && budget > 0.) {
        return None;
    }
    let target = [index(left), index(right)];
    if target[1] >= spans.len() || left < spans[0][0] || target[1] - target[0] >= 16 {
        return None;
    }
    let h = (right - left) / (b - a);
    if !(h * h > 0.)
        || crate::util::space::distance(start, stop) <= crate::tolerant::ON_CURVE * budget
    {
        return None;
    }

    // Use the pinch piece's coordinate throughout, including the knots
    // of the final spline. Only the residual evaluators change chart.
    let net = |i: usize| -> Option<Net> { sheet.coefficients(i).try_into().ok() };
    let local = |s: f64| (I(s).times(2.) - I(a) - I(b)) / (I(b) - I(a));
    let domain = |i: usize| spans[i].map(local);
    let mut c = Chart {
        base: net(j)?,
        residual: None,
    };
    let mut pieces = [j, j];
    let multi = pieces != target;
    let mut l = endpoint(&c, 0., (2. * at - a - b) / (b - a), Some(start))?;
    let nearby = |m: Iv, t: f64| (m - I(t)).mag() <= 1e-5;
    if !nearby(l.u[0], u) || !nearby(l.m, (2. * at - a - b) / (b - a)) || l.m.mag() >= 1. {
        return None;
    }
    let mut fit = Fit {
        knots: vec![0.; 4],
        poles: vec![start],
        bound: 0.,
        work: 0,
    };
    let reference = c.base.map(|row| row.map(|v| I(v.mid())));

    while pieces != target {
        let boundary = [domain(pieces[0])[0], domain(pieces[1])[1]];
        // A candidate is accepted only if its opposite time is still
        // in the opposite piece. Strict monotonicity on every fitted
        // span then proves no station was skipped.
        let (side, r) = (0..2).filter(|&k| pieces[k] != target[k]).find_map(|k| {
            let guess = (boundary[k].mid() - l.m.mid()).abs();
            let r = event(&c, k, boundary[k], domain(pieces[1 - k]), guess)?;
            (r.z.lo() > l.z.hi()).then_some((k, r))
        })?;
        fit.append(&c, l, r, budget, true)?;
        if side == 0 {
            pieces[0] -= 1
        } else {
            pieces[1] += 1
        }
        let residual = |i| Some(Residual::new(&reference, &net(i)?, domain(i)));
        c = Chart {
            base: reference,
            residual: Some([residual(pieces[0])?, residual(pieces[1])?]),
        };
        l = event(
            &c,
            side,
            boundary[side],
            domain(pieces[1 - side]),
            r.z.mid().sqrt(),
        )?;
        if !nearby(l.m, r.m.mid()) || (0..2).any(|k| !nearby(l.u[k], r.u[k].mid())) {
            return None;
        }
        // Both one-sided enclosures must fit the same stored pole.
        l.point = r.point;
    }
    let r = endpoint(&c, h * h, (left + right - a - b) / (b - a), Some(stop))?;
    if !nearby(r.m, (left + right - a - b) / (b - a)) {
        return None;
    }
    if multi {
        let h = r.z.sqrt();
        if (r.m - h).lo() < domain(pieces[0])[0].hi() || (r.m + h).hi() > domain(pieces[1])[1].lo()
        {
            return None;
        }
    }
    fit.append(&c, l, r, budget, multi)?;
    fit.knots.push(r.z.mid());
    Some((BSpline::new(3, fit.knots, fit.poles).ok()?, fit.bound))
}
