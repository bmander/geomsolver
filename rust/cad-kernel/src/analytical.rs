//! Compile analytical solids admitting an ordered foliation by
//! star-shaped disk sections, shrinking to a point at each end.
use crate::util::{
    fmath::Det,
    par,
    space::{add, cross, distance, dot, norm, scale, sub},
};
use crate::{
    BSpline, Brep, Coedge, Curve, EdgeCurve, Editor, Face, Frame, KernelError, Kind, Net, Pcurve, Surface, V,
};
use std::f64::consts::TAU;
use std::sync::Arc;

/// An oriented plane through an interior point. The radius function
/// receives a unit direction in the two axes and an absolute accuracy.
pub struct RadialSection<'a> {
    /// Interior point.
    pub origin: V,
    /// Orthonormal directions. Their cross product points towards
    /// increasing station.
    pub axes: [V; 2],
    /// Distance to the unique exit in this section.
    pub radius: Box<dyn Fn([f64; 2], f64) -> Result<f64, KernelError> + 'a>,
}

/// A single family of disjoint disks. The axes must vary continuously.
pub trait RadialSolid: Sync {
    /// Section at an interior station.
    fn section(&self, station: f64) -> Result<RadialSection<'_>, KernelError>;
}

fn fail(s: &str) -> KernelError {
    KernelError::new(Kind::Unproved, s)
}
fn mix(a: V, b: V, t: f64) -> V {
    add(a, scale(sub(b, a), t))
}
fn pole(a: V, b: V, c: V) -> V {
    sub(scale(b, 2.), scale(add(a, c), 0.5))
}
fn quad([a, b, c]: [V; 3], t: f64) -> V {
    mix(mix(a, b, t), mix(b, c, t), t)
}
fn segment(p: V, a: V, b: V) -> f64 {
    let d = sub(b, a);
    let u = dot(d, d);
    if u == 0. {
        return distance(p, a);
    }
    distance(p, mix(a, b, (dot(sub(p, a), d) / u).clamp(0., 1.)))
}

impl RadialSection<'_> {
    fn trace(&self, eps: f64) -> Result<Vec<V>, KernelError> {
        let [x, y] = self.axes;
        if !self.origin.iter().chain(&x).chain(&y).all(|v| v.is_finite())
            || (norm(x) - 1.).abs().max((norm(y) - 1.).abs()).max(dot(x, y).abs()) > 1e-10
        {
            return Err(KernelError::failed("invalid analytical section frame"));
        }
        let at = |t: f64| {
            let (s, c) = (TAU * t).dsin_cos();
            let r = (self.radius)([c, s], eps * 0.01)?;
            if !r.is_finite() || r <= 0. {
                return Err(fail("invalid analytical section radius"));
            }
            Ok(add(self.origin, add(scale(x, c * r), scale(y, s * r))))
        };
        let first = at(0.)?;
        let mut out = vec![first];
        let mut stack = vec![(0., 1., first, first)];
        while let Some((a, b, p, q)) = stack.pop() {
            let m = 0.5 * (a + b);
            let r = at(m)?;
            if b - a > 1. / 128.
                || segment(r, p, q) > eps
                || (distance(p, q) > eps * 15.
                    && (segment(at(0.5 * (a + m))?, p, r) > eps || segment(at(0.5 * (m + b))?, r, q) > eps))
            {
                if b - a < 1e-12 || out.len() > 4096 {
                    return Err(fail("unresolved analytical section"));
                }
                stack.push((m, b, r, q));
                stack.push((a, m, p, r));
            } else {
                out.push(q)
            }
        }
        Ok(out)
    }
}

// Use length around the wire, registering its phase by the first
// Fourier coefficient. This removes any dependence on the choice of
// interior point. Keep the strongest turns at span boundaries.
struct Wire {
    points: Vec<V>,
    lengths: Vec<f64>,
    length: f64,
    zero: f64,
}

impl Wire {
    fn new(section: RadialSection<'_>, eps: f64) -> Result<Self, KernelError> {
        let points = section.trace(eps)?;
        let mut lengths = vec![0.];
        let mut length = 0.;
        for w in points.windows(2) {
            length += distance(w[0], w[1]);
            lengths.push(length);
        }
        if !(length > 0. && length.is_finite()) {
            return Err(fail("empty analytical section"));
        }
        let (mut a, mut b) = (0., 0.);
        for (i, w) in points.windows(2).enumerate() {
            let (s, c) = (TAU * 0.5 * (lengths[i] + lengths[i + 1]) / length).dsin_cos();
            let [x, y] = section.axes.map(|v| dot(v, sub(w[1], w[0])));
            a += c * y - s * x;
            b -= s * y + c * x;
        }
        let zero = -b.datan2(a) / TAU;
        Ok(Self { points, lengths, length, zero })
    }

    fn at(&self, u: f64) -> V {
        let d = self.length * (u + self.zero).rem_euclid(1.);
        let i = self.lengths.partition_point(|&x| x <= d).clamp(1, self.points.len() - 1);
        let h = self.lengths[i] - self.lengths[i - 1];
        if h == 0. {
            return self.points[i];
        }
        mix(self.points[i - 1], self.points[i], (d - self.lengths[i - 1]) / h)
    }

    // Split a wire at the largest discrepancy, checking the trace's
    // own vertices as well as the interior of each quadratic.
    fn fit(&self, tol: f64) -> Result<Profile, KernelError> {
        let mut u: Vec<_> = self.lengths.iter().map(|d| (d / self.length - self.zero).rem_euclid(1.)).collect();
        u.sort_by(f64::total_cmp);
        let mut knots = vec![0.];
        let mut poles = vec![self.at(0.)];
        let mut stack = vec![(0.5, 1.), (0., 0.5)];
        while let Some((a, b)) = stack.pop() {
            let p = [self.at(a), pole(self.at(a), self.at(0.5 * (a + b)), self.at(b)), self.at(b)];
            let mut worst = 0.;
            let mut split = 0.5 * (a + b);
            let mut check = |t: f64| {
                let err = distance(self.at(t), quad(p, (t - a) / (b - a)));
                if err > worst {
                    worst = err;
                    split = t;
                }
            };
            for &t in &u[u.partition_point(|x| *x <= a)..u.partition_point(|x| *x < b)] {
                check(t)
            }
            for f in [0.125, 0.25, 0.75, 0.875] {
                check(a + (b - a) * f)
            }
            if worst > tol || dot(sub(p[1], p[0]), sub(p[2], p[1])) <= 0. {
                if b - a < 1e-8 || knots.len() > 1024 {
                    return Err(fail("section spline did not converge"));
                }
                let m = split.clamp(a + 0.05 * (b - a), b - 0.05 * (b - a));
                stack.push((m, b));
                stack.push((a, m));
            } else {
                knots.push(b);
                poles.extend([p[1], p[2]]);
            }
        }
        *poles.last_mut().unwrap() = poles[0];
        Ok(Profile { knots, poles })
    }
}

struct Profile {
    knots: Vec<f64>,
    poles: Vec<V>,
}

impl Profile {
    fn tip(p: V) -> Self {
        Self { knots: vec![0., 0.5, 1.], poles: vec![p; 5] }
    }
    fn at(&self, u: f64) -> V {
        let i = self.knots.partition_point(|&x| x <= u).clamp(1, self.knots.len() - 1) - 1;
        let t = (u - self.knots[i]) / (self.knots[i + 1] - self.knots[i]);
        quad([0, 1, 2].map(|j| self.poles[2 * i + j]), t)
    }
    fn turns(&self) -> Vec<(f64, f64)> {
        let mut out = Vec::new();
        for (i, &u) in self.knots.iter().enumerate().skip(1).take(self.knots.len() - 2) {
            let [p, q, r] = [2 * i - 1, 2 * i, 2 * i + 1].map(|j| self.poles[j]);
            let (a, b) = (sub(q, p), sub(r, q));
            let k = 1. - dot(a, b) / (norm(a) * norm(b));
            if k > 0.002 {
                out.push((u, k))
            }
        }
        out
    }
}

// A piecewise affine change of perimeter parameter. Match changes of
// tangent in order, keeping the two longitudinal seams fixed.
struct Map(Vec<[f64; 2]>);
impl Map {
    fn new(a: &Profile, b: &Profile, align: bool) -> Self {
        let mut knots = vec![[0., 0.], [0.5, 0.5], [1., 1.]];
        let mut pairs = Vec::new();
        if !align {
            return Self(knots);
        }
        let turns = b.turns();
        for (x, k) in a.turns() {
            for &(y, l) in &turns {
                let d = (x - y).abs();
                if d < 0.05 && k.min(l) > 0.1 * k.max(l) {
                    pairs.push((k.min(l) / (0.003 + d), x, y));
                }
            }
        }
        pairs.sort_by(|a, b| b.0.total_cmp(&a.0));
        for (_, x, y) in pairs {
            let i = knots.partition_point(|p| p[0] < x);
            let ok = |p: [f64; 2]| {
                let q = (p[1] - y) / (p[0] - x);
                (0.25..4.).contains(&q)
            };
            if ok(knots[i - 1]) && ok(knots[i]) {
                knots.insert(i, [x, y]);
            }
        }
        Self(knots)
    }
    fn at(&self, u: f64, k: usize) -> f64 {
        let i = self.0.partition_point(|p| p[k] < u).clamp(1, self.0.len() - 1);
        let (a, b) = (self.0[i - 1], self.0[i]);
        a[1 - k] + (b[1 - k] - a[1 - k]) * ((u - a[k]) / (b[k] - a[k]))
    }
}

struct Strip {
    knots: Vec<f64>,
    rows: Vec<[V; 3]>,
    maps: [Map; 2],
}

impl Strip {
    fn new(a: &Profile, m: &Profile, b: &Profile, align: bool) -> Self {
        let maps = [a, b].map(|p| Map::new(m, p, align));
        let mut knots = m.knots.clone();
        for (p, f) in [a, b].iter().zip(&maps) {
            knots.extend(p.knots.iter().map(|&u| f.at(u, 1)));
        }
        for u in &mut knots {
            for seam in [0., 0.5, 1.] {
                if (*u - seam).abs() < 1e-11 {
                    *u = seam
                }
            }
        }
        knots.sort_by(f64::total_cmp);
        knots.dedup_by(|x, y| (*x - *y).abs() < 1e-11);
        let row = |u: f64| {
            let (p, q) = (a.at(maps[0].at(u, 0)), b.at(maps[1].at(u, 0)));
            [p, pole(p, m.at(u), q), q]
        };
        let mut rows = vec![row(0.)];
        for w in knots.windows(2) {
            let p = *rows.last().unwrap();
            let q = row(0.5 * (w[0] + w[1]));
            let r = row(w[1]);
            rows.push([0, 1, 2].map(|i| pole(p[i], q[i], r[i])));
            rows.push(r);
        }
        Self { knots, rows, maps }
    }

    // On each knot rectangle du and dv have bidegrees (1,2)
    // and (2,1). Multiply in the Bernstein basis, ignoring only
    // positive factors. Keeping all coefficients of the projected
    // Jacobian positive excludes a fold anywhere on this span.
    // At an intentional pole the entire first or last row vanishes.
    fn regular(&self) -> bool {
        for p in self.rows.windows(3).step_by(2) {
            let mut jac = [[[0.; 3]; 4]; 4];
            for i in 0..2 {
                for j in 0..3 {
                    let u = sub(p[i + 1][j], p[i][j]);
                    for k in 0..3 {
                        for l in 0..2 {
                            let v = sub(p[k][l + 1], p[k][l]);
                            let weight = if j == 1 { 2. } else { 1. };
                            let d = scale(cross(u, v), if k == 1 { 2. * weight } else { weight });
                            jac[i + k][j + l] = add(jac[i + k][j + l], d);
                        }
                    }
                }
            }
            let normal = jac
                .iter()
                .flatten()
                .copied()
                .filter(|&v| norm(v) > 0.)
                .map(|v| scale(v, 1. / norm(v)))
                .fold([0.; 3], add);
            for row in jac {
                for (j, c) in row.iter().enumerate() {
                    if j % 3 == 0 && self.rows.iter().all(|r| r[2 * j / 3] == self.rows[0][2 * j / 3]) {
                        continue;
                    }
                    if !(dot(normal, *c) > 0.) {
                        return false;
                    }
                }
            }
        }
        true
    }

    fn miss(&self, q: &Profile, v: f64) -> f64 {
        let section: Vec<_> = self.rows.iter().map(|&row| quad(row, v)).collect();
        deviation(&section, &q.poles).max(deviation(&q.poles, &section))
    }
}

// Compare the curves as sets. Parameter speed can change at a
// generator switch even on a straight stretch of the profile.
fn deviation(a: &[V], b: &[V]) -> f64 {
    let mut error = 0f64;
    for w in a.windows(3).step_by(2) {
        for t in [0., 0.25, 0.5, 0.75] {
            let p = quad([w[0], w[1], w[2]], t);
            let mut best = f64::INFINITY;
            for q in b.windows(3).step_by(2) {
                if (0..3).any(|i| {
                    p[i] < q[0][i].min(q[1][i]).min(q[2][i]) - best
                        || p[i] > q[0][i].max(q[1][i]).max(q[2][i]) + best
                }) {
                    continue;
                }
                let d = sub(q[2], q[0]);
                let mut u = (dot(sub(p, q[0]), d) / dot(d, d)).clamp(0., 1.);
                let at = |u| quad([q[0], q[1], q[2]], u);
                for _ in 0..4 {
                    let tangent = scale(mix(sub(q[1], q[0]), sub(q[2], q[1]), u), 2.);
                    let next = (u + dot(tangent, sub(p, at(u))) / dot(tangent, tangent)).clamp(0., 1.);
                    if (next - u).abs() < 1e-9 {
                        break;
                    }
                    u = next;
                }
                best = best.min(distance(p, at(u)));
                if best <= error {
                    break;
                }
            }
            error = error.max(best);
        }
    }
    error
}

fn interior(source: &impl RadialSolid, t: f64, tol: f64) -> Result<Profile, KernelError> {
    Wire::new(source.section(t)?, tol * 0.08)?.fit(tol * 0.22)
}

// A section is defined only in the open interval between the tips.
// Even finite stations can overflow when added or have no float between them.
fn between(a: f64, b: f64) -> Result<f64, KernelError> {
    let t = a.midpoint(b);
    if a < t && t < b {
        Ok(t)
    } else {
        Err(fail("no representable interior station for section refinement"))
    }
}

fn refine(
    source: &impl RadialSolid,
    tol: f64,
    ab: [f64; 2],
    ends: [&Profile; 3],
    depth: usize,
    out: &mut Vec<Strip>,
) -> Result<(), KernelError> {
    if out.len() > 4096 {
        return Err(fail("section refinement budget exhausted"));
    }
    let [a, b] = ab;
    let [p, m, q] = ends;
    let c = between(a, b)?;
    let l = interior(source, between(a, c)?, tol)?;
    let r = interior(source, between(c, b)?, tol)?;
    for align in [true, false] {
        let mut strip = Strip::new(p, m, q, align);
        if strip.regular() {
            let d = strip.miss(&l, 0.25).max(strip.miss(&r, 0.75));
            if d <= tol * 0.65 {
                out.push(strip);
                return Ok(());
            }
        }
        // Close to a changing corner, quadratic interpolation in the
        // station can overshoot. Try the chord with the same checks.
        for row in &mut strip.rows {
            row[1] = mix(row[0], row[2], 0.5)
        }
        if strip.regular() {
            let d = strip.miss(m, 0.5).max(strip.miss(&l, 0.25)).max(strip.miss(&r, 0.75));
            if d <= tol * 0.65 {
                out.push(strip);
                return Ok(());
            }
        }
    }
    if depth == 0 {
        return Err(fail(&format!("could not resolve a regular strip over {ab:?} at the requested deflection")));
    }
    refine(source, tol, [a, c], [p, &l, m], depth - 1, out)?;
    refine(source, tol, [c, b], [m, &r, q], depth - 1, out)
}

/// Compile one closed shell from analytical cross sections.
///
/// Supply increasing stations including both tips. Put a station at
/// each known change of support and resolve the fastest oscillation.
/// The supplied end points replace the two collapsed sections. The
/// family must describe one embedded solid with no branching or holes.
///
/// `tol` is a positive length target for adaptive spline approximation.
/// Error checks sample the section curves and intervening stations.
/// They do not certify a global Hausdorff bound or absence of distant
/// self-intersections. Failure to resolve a span returns an error.
/// The resulting splines can be written with [crate::exchange::Fit::Exact].
pub fn compile_sections(
    source: &impl RadialSolid,
    stations: &[f64],
    ends: [V; 2],
    tol: f64,
) -> Result<Brep, KernelError> {
    if stations.len() < 2
        || stations.len() > 4096
        || stations.iter().any(|t| !t.is_finite())
        || stations.windows(2).any(|w| w[1] <= w[0])
        || ends.iter().flatten().any(|x| !x.is_finite())
        || !(tol > 0. && tol.is_finite())
    {
        return Err(KernelError::failed(
            "expected increasing finite stations, finite tips and a positive deflection",
        ));
    }

    let sections = par::indices(stations.len(), |i| {
        if i == 0 || i + 1 == stations.len() {
            return Ok(Profile::tip(ends[usize::from(i > 0)]));
        }
        interior(source, stations[i], tol)
    })
    .into_iter()
    .collect::<Result<Vec<_>, KernelError>>()?;
    let strips = par::indices(stations.len() - 1, |i| {
        let (a, b) = (stations[i], stations[i + 1]);
        let mid = interior(source, between(a, b)?, tol)?;
        let mut out = Vec::new();
        refine(source, tol, [a, b], [&sections[i], &mid, &sections[i + 1]], 12, &mut out)?;
        Ok(out)
    })
    .into_iter()
    .collect::<Result<Vec<_>, KernelError>>()?
    .into_iter()
    .flatten()
    .collect::<Vec<_>>();
    assemble(&strips)
}

// Full multiplicity at internal breaks allows a true change of
// tangent. A shared cross section has its own length parameter.
fn quadratic(t: &[f64]) -> Vec<f64> {
    let mut knots = vec![0.];
    for &u in t {
        knots.extend([u, u])
    }
    knots.push(1.);
    knots
}

fn curve(t: &[f64], p: Vec<V>) -> Result<EdgeCurve, KernelError> {
    Ok(EdgeCurve::Curve(Curve::BSpline(Arc::new(BSpline::new(2, quadratic(t), p)?))))
}

impl Map {
    fn image(&self, k: usize, v: f64) -> Result<Pcurve, KernelError> {
        let mut t = vec![0.];
        let mut p = Vec::new();
        for &[x, y] in &self.0 {
            let u = 2. * x - k as f64;
            if (0.0..=1.).contains(&u) {
                t.push(2. * y - k as f64);
                p.push([u, v, 0.])
            }
        }
        t.push(1.);
        if p.len() == 2 {
            return Ok(Pcurve::Line { a: [0., v], b: [1., v] });
        }
        Ok(Pcurve::Curve(Arc::new(Curve::BSpline(Arc::new(BSpline::new(1, t, p)?)))))
    }
}

// A station placed solely to refine a loft need not be a B-rep edge.
// Transport each break through the shared perimeter maps. Between
// consecutive transported breaks every change of parameter is affine,
// so quadratic subdivision puts all strips in a common basis without
// moving their geometry. Averaging corresponding parameters avoids
// favouring a compressed interval at either end of the group.
struct Chart {
    knots: Vec<f64>,
    rows: Vec<Vec<V>>,
    maps: [Map; 2],
    stations: Vec<f64>,
}

impl Strip {
    fn at(&self, u: f64) -> [V; 3] {
        let i = self.knots.partition_point(|&x| x <= u).clamp(1, self.knots.len() - 1) - 1;
        let t = (u - self.knots[i]) / (self.knots[i + 1] - self.knots[i]);
        [0, 1, 2].map(|k| quad([0, 1, 2].map(|j| self.rows[2 * i + j][k]), t))
    }
}

fn join(strips: &[Strip]) -> Result<Chart, KernelError> {
    let n = strips.len();
    let mut tracks = Vec::new();
    for (i, s) in strips.iter().enumerate() {
        for &u in &s.knots {
            let mut p = vec![u; n];
            for j in (0..i).rev() {
                let t = strips[j + 1].maps[0].at(p[j + 1], 0);
                p[j] = strips[j].maps[1].at(t, 1);
            }
            for j in i + 1..n {
                let t = strips[j - 1].maps[1].at(p[j - 1], 0);
                p[j] = strips[j].maps[0].at(t, 1);
            }
            let key = p.iter().sum::<f64>() / n as f64;
            tracks.push((key, p));
        }
    }
    tracks.sort_by(|a, b| a.0.total_cmp(&b.0));
    tracks.dedup_by(|a, b| a.1.iter().zip(&b.1).all(|(x, y)| (x - y).abs() < 1e-11));
    if tracks.windows(2).any(|w| w[0].0 >= w[1].0 || w[0].1.iter().zip(&w[1].1).any(|(x, y)| y <= x)) {
        return Err(fail("ill-conditioned parameter map between section strips"));
    }
    let maps = [0, 1].map(|k| {
        let j = k * (n - 1);
        Map(tracks.iter().map(|(t, p)| [*t, strips[j].maps[k].at(p[j], 0)]).collect())
    });
    let row = |a: &[f64], b: &[f64]| {
        let mut v = Vec::with_capacity(2 * n + 1);
        for (j, s) in strips.iter().enumerate() {
            let q = s.at(0.5 * (a[j] + b[j]));
            if j == 0 {
                v.push(q[0])
            }
            v.extend([q[1], q[2]]);
        }
        v
    };
    let mut rows = vec![row(&tracks[0].1, &tracks[0].1)];
    for w in tracks.windows(2) {
        let m = row(&w[0].1, &w[1].1);
        let end = row(&w[1].1, &w[1].1);
        let start = rows.last().unwrap();
        rows.push((0..end.len()).map(|i| pole(start[i], m[i], end[i])).collect());
        rows.push(end);
    }
    let stations = (0..=n).map(|i| i as f64 / n as f64).collect();
    Ok(Chart { knots: tracks.into_iter().map(|(t, _)| t).collect(), rows, maps, stations })
}

fn assemble(strips: &[Strip]) -> Result<Brep, KernelError> {
    // Split each closed profile at half perimeter. Both halves use
    // the same rail IDs. Each upper edge is the next lower edge, even
    // if their incident surfaces carry different knots. Only the
    // intentional tip edges collapse to a vertex.
    let mut b = Editor::default();
    let mut previous: Option<Vec<crate::EdgeId>> = None;
    let mut vertices = [b.vertex(strips[0].rows[0][0]); 2];
    // Bound the extra poles from the common knot basis. Joining an
    // entire long loft at once would use quadratic storage.
    const MAX_STRIPS: usize = 12;
    let mut rest = strips;
    while !rest.is_empty() {
        let mut n = rest.len().min(MAX_STRIPS);
        // If transporting close knots across a group loses order,
        // preserve a seam instead of collapsing that interval.
        let s = loop {
            match join(&rest[..n]) {
                Ok(s) => break s,
                Err(e) if n == 1 => return Err(e),
                Err(_) => n /= 2,
            }
        };
        rest = &rest[n..];
        let last = rest.is_empty();
        let hi = 2 * n;
        let mid = s.knots.partition_point(|&u| u < 0.5);
        let split = [0, mid, s.knots.len() - 1];
        let end = if last { [b.vertex(s.rows[0][hi]); 2] } else { [0, mid].map(|j| b.vertex(s.rows[2 * j][hi])) };
        let mut rails = Vec::new();
        for k in 0..2 {
            let c = curve(&s.stations, s.rows[2 * split[k]].to_vec())?;
            rails.push(b.edge(c, [0., 1.], [vertices[k], end[k]]));
        }
        let mut next = Vec::new();
        for k in 0..2 {
            let (a, z) = (split[k], split[k + 1]);
            let rows = &s.rows[2 * a..=2 * z];
            let knots = &s.knots[a..=z];
            let lower = match &previous {
                Some(v) => v[k],
                None => b.edge(EdgeCurve::Degenerate, [0., 1.], [vertices[k]; 2]),
            };
            let top = if last {
                EdgeCurve::Degenerate
            } else {
                let t: Vec<_> = knots.iter().map(|&u| 2. * s.maps[1].at(u, 0) - k as f64).collect();
                curve(&t, rows.iter().map(|row| row[hi]).collect())?
            };
            let upper = b.edge(top, [0., 1.], [end[k], end[1 - k]]);
            next.push(upper);
            let line = |x| Pcurve::Line { a: [x, 0.], b: [x, 1.] };
            let cycle = vec![
                Coedge { edge: lower, reversed: false, pcurve: s.maps[0].image(k, 0.)? },
                Coedge { edge: rails[1 - k], reversed: false, pcurve: line(1.) },
                Coedge { edge: upper, reversed: true, pcurve: s.maps[1].image(k, 1.)? },
                Coedge { edge: rails[k], reversed: true, pcurve: line(0.) },
            ];
            let u: Vec<_> = knots.iter().map(|&u| 2. * u - k as f64).collect();
            let net = Net::of(2, 2, quadratic(&u), quadratic(&s.stations), rows.to_vec(), None);
            b.face(Face {
                surface: Surface::BSpline(Frame::about([0.; 3], [0., 0., 1.]), Arc::new(net)),
                loops: vec![cycle],
                reversed: false,
                name: Default::default(),
            });
        }
        previous = Some(next);
        vertices = end;
    }
    b.certify_single_shell()?;
    let b = b.finish();
    b.check(crate::tolerance(b.size()))?;
    let volume = crate::volume(&b);
    if !volume.is_finite() || volume <= 0. {
        return Err(fail("section family has no positive oriented volume"));
    }
    Ok(b)
}
