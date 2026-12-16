//! The two source trims, carried as functions of time. Differentiate
//! the same equations for faces, isoparametric edges and enclosures.
use super::events::{rates, signs, AXES};
use super::*;
use crate::enclose::Patch;
use crate::geom::{Box3, Curve, CurveDefinition, Defined, DefinedSurface, Rigid, Surface, SurfaceDefinition};
use crate::jets::{self, Coef, S, S3};
use crate::trajectory::Screw;
use crate::util::{
    interval::{Iv, Num},
    taylor::{constant3, dot as product},
};
use crate::KernelError;

type Span = [f64; 2];

// Each seam interpolates two flags. They differ in the inset corner
// (round/flat) or in the normal (round/sphere), never in both.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Flag {
    c: V,
    n: V,
    rate: V,
    velocity: [V; 3],
}
#[derive(Clone, Debug, PartialEq)]
struct Sheet {
    screws: [Screw; 2],
    frame: Frame,
    radius: f64,
    time: Span,
    flags: [[Flag; 2]; 2],
    axis: Option<usize>,
    orientation: f64,
    placement: Rigid,
    size: f64,
}

impl RoundedEnvelope {
    /// A native analytic surface in (section parameter, time). The
    /// source seams are its two sides. This is a candidate surface,
    /// including any buried parts. Singular charts can return None.
    /// The panel's time range can be narrowed to a regular subspan.
    pub fn panel_surface(&self, panel: &RoundedPanel) -> Option<Surface> {
        if !(panel.time[0] < panel.time[1])
            || !self.panels()?.iter().any(|p| {
                p.face == panel.face
                    && p.neighbors == panel.neighbors
                    && p.time[0] <= panel.time[0]
                    && panel.time[1] <= p.time[1]
            })
        {
            return None;
        }
        self.native(panel)
    }

    fn sheet(&self, panel: &RoundedPanel) -> Option<Sheet> {
        let core = &self.core;
        let screws = self.field()?.screws;
        let p = rates(core, screws, 0.);
        let sign = |i| core.faces.iter().position(|&j| j == i).map(signs);
        let s = sign(panel.face)?;
        let dim = |x: V| x.iter().filter(|&&a| a != 0.).count();
        let flags = panel.neighbors.map(|i| {
            let b = sign(i)?;
            let (round, other) = if dim(s) == 2 { (s, b) } else { (b, s) };
            let free = round.iter().position(|&v| v == 0.)?;
            let axes = [(free + 1) % 3, (free + 2) % 3];
            Some([0, 1].map(|j| {
                let mut v = other;
                let mut n = other;
                let axis = if dim(other) == 1 {
                    v = round;
                    v[free] = 2. * j as f64 - 1.;
                    other.iter().position(|&x| x != 0.).unwrap()
                } else {
                    n = scale(AXES[axes[j]], other[axes[j]]);
                    axes[j]
                };
                let k = (0..3).fold(0, |k, i| k + (usize::from(v[i] > 0.) << i));
                Flag { c: [0, 1, 2].map(|i| v[i] * core.half[i]), n, rate: scale(p[k][axis], n[axis]), velocity: p[k] }
            }))
        });
        let axis = if dim(s) == 2 { s.iter().position(|&x| x == 0.) } else { None };
        let mut orientation = 1.;
        if let Some(i) = axis {
            let t = panel.time.iter().sum::<f64>() * 0.5;
            let x = self.panel_section(panel, t)?.at([0.5, 0.])?;
            let q = core.frame.local(x.source);
            let d = core.displacement(q);
            let (j, k) = ((i + 1) % 3, (i + 2) % 3);
            let w = sub(q, d);
            let vel = self.body_velocity(t)?.1.velocity(w);
            orientation = (vel[j] * d[k] - vel[k] * d[j]).signum();
        }
        Some(Sheet {
            screws,
            frame: core.frame,
            radius: core.radius,
            time: panel.time,
            flags: [flags[0]?, flags[1]?],
            axis,
            orientation,
            placement: Rigid::identity(),
            size: norm(core.half) + core.radius,
        })
    }
    fn native(&self, panel: &RoundedPanel) -> Option<Surface> {
        let sheet = self.sheet(panel)?;
        let t = panel.time.iter().sum::<f64>() / 2.;
        let p = self.panel_section(panel, t)?.at([0.5, 0.])?;
        if !sheet.enclose(sheet.domain()).bounded() {
            return None;
        }
        Some(Surface::Defined(Frame::about(p.point, p.normal), DefinedSurface::new(sheet)))
    }
}

impl Sheet {
    fn at<C: Coef>(&self, u: S<C>, t: S<C>) -> S3<C> {
        let [a, b] = self.screws;
        let (sn, cs) = t.scaled(a.ratio).sin_cos();
        let rate = |[x, y, z]: V| S::of((x + z) * 0.5) + cs.scaled((x - z) * 0.5) + sn.scaled(y * 0.5);
        let lerp = |a: S3<C>, b: S3<C>, s: S<C>| [0, 1, 2].map(|i| a[i] + (b[i] - a[i]) * s);
        let ends = self.flags.map(|[l, h]| {
            if self.radius == 0. {
                return (constant3(l.c), constant3(l.n));
            }
            let (x, y) = (rate(l.rate), rate(h.rate));
            let s = x / (x - y);
            let c = lerp(constant3(l.c), constant3(h.c), s);
            let n = lerp(constant3(l.n), constant3(h.n), s);
            (c, n)
        });
        let c = lerp(ends[0].0, ends[1].0, u);
        let mut n = lerp(ends[0].1, ends[1].1, u);
        if let Some(i) = self.axis {
            // Affine transverse velocity before normalization.
            let [j, k] = [(i + 1) % 3, (i + 2) % 3];
            let v = |axis: usize| {
                let [v0, v1] = self.flags.map(|pair| {
                    let [lo, hi] = pair.map(|f| rate(f.rate));
                    let weight = lo / (lo - hi);
                    let [x, y] = pair.map(|f| rate(f.velocity[axis]));
                    x + (y - x) * weight
                });
                v0 + (v1 - v0) * u
            };
            let (x, y) = (v(j), v(k));
            n = [S::of(0.); 3];
            n[j] = y.scaled(-self.orientation);
            n[k] = x.scaled(self.orientation);
        }
        let length = if self.radius == 0. { S::of(1.) } else { product(n, n).sqrt() };
        let source = jets::frame_at(&self.frame, [0, 1, 2].map(|i| c[i] + (n[i] / length).scaled(self.radius)));
        let turn = |s| Trajectory::Twist(s);
        let (ra, pa) = jets::motion(&turn(a), t).unwrap();
        let (rb, pb) = jets::motion(&turn(b), t).unwrap();
        let d = [0, 1, 2].map(|i| product(ra[i], source) + pa[i] - pb[i]);
        let point = [0, 1, 2].map(|i| (0..3).fold(S::of(0.), |x, j| x + rb[j][i] * d[j]));
        [0, 1, 2].map(|i| (0..3).fold(S::of(self.placement.t[i]), |x, j| x + point[j].scaled(self.placement.r[i][j])))
    }
}

impl Sheet {
    fn eval(&self, [u, t]: Span) -> (V, V, V) {
        let p = self.at(S::var(0, u), S::var(1, t));
        (p.map(|x| x.value()), p.map(|x| x.d(0)), p.map(|x| x.d(1)))
    }
    fn range(&self, over: [Span; 2], depth: u32) -> Patch<2> {
        let [u, t] = over.map(|[a, b]| Iv::new(a, b));
        let q = self.at(S::var(0, u), S::var(1, t));
        let mut p = Patch { at: q.map(|x| x.value()), d: [0, 1].map(|i| q.map(|x| x.d(i))), proved: true };
        if !p.bounded() && depth < 10 {
            let mut bounds = over;
            let i = usize::from((over[1][1] - over[1][0]) > (over[0][1] - over[0][0]) * (self.time[1] - self.time[0]));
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

impl SurfaceDefinition for Sheet {
    fn spline_net(&self, tol: f64) -> Option<Result<(crate::nurbs::Net, f64), KernelError>> {
        Some(contact_net(self, false, tol))
    }
    fn kind(&self) -> &'static str {
        if self.radius == 0. { "swept edge" } else { "rounded polyhedron contact" }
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
        let p = self.enclose(over).at;
        (p.map(Iv::lo), p.map(Iv::hi))
    }
    fn feature(&self) -> f64 {
        self.radius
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

#[derive(Clone, Debug, PartialEq)]
struct Iso {
    sheet: Sheet,
    fixed: usize,
    value: f64,
    speed: f64,
}
impl Iso {
    fn at<C: Coef>(&self, x: S<C>) -> S3<C> {
        let v = S::of(self.value);
        if self.fixed == 0 {
            self.sheet.at(v, x)
        } else {
            self.sheet.at(x, v)
        }
    }
    fn eval(&self, x: f64) -> (V, V, V) {
        let q = self.at(S::var(0, x));
        (q.map(|y| y.value()), q.map(|y| y.d(0)), q.map(|y| y.partial(0).d(0)))
    }
}

impl CurveDefinition for Iso {
    fn kind(&self) -> &'static str {
        "rounded contact seam"
    }
    fn whose(&self) -> &'static str {
        "a rounded sweep's"
    }
    fn d2(&self, t: f64) -> (V, V, V) {
        self.eval(t)
    }
    fn jet(&self, t: jets::M) -> Option<jets::M3> {
        Some(self.at(t))
    }
    fn jet_at(&self, t: S<f64>) -> Option<S3<f64>> {
        Some(self.at(t))
    }
    fn enclose(&self, span: Span) -> Patch<1> {
        let mut over = [span; 2];
        over[self.fixed] = [self.value; 2];
        let p = self.sheet.range(over, 0);
        Patch { at: p.at, d: [p.d[1 - self.fixed]], proved: p.proved }
    }
    fn domain(&self) -> Option<Span> {
        Some(self.sheet.domain()[1 - self.fixed])
    }
    fn period(&self) -> Option<f64> {
        None
    }
    fn breaks(&self, _: Span) -> Vec<f64> {
        Vec::new()
    }
    fn bounds(&self, span: Span) -> Box3 {
        let p = self.enclose(span).at;
        (p.map(Iv::lo), p.map(Iv::hi))
    }
    fn speed(&self) -> f64 {
        self.speed
    }
    fn size(&self) -> f64 {
        self.sheet.size
    }
    fn inverse(&self, p: V) -> f64 {
        let [l, h] = self.domain().unwrap();
        let mut t = (l + h) * 0.5;
        let dist = |u| norm(sub(self.eval(u).0, p));
        for _ in 0..24 {
            let (x, v, a) = self.eval(t);
            let d = sub(p, x);
            let step = dot(v, d) / (dot(v, v) - dot(a, d)).max(dot(v, v) * 0.5);
            let next = (t + step).clamp(l, h);
            if !next.is_finite() || next == t {
                break;
            }
            t = next
        }
        [t, l, h].into_iter().min_by(|&a, &b| dist(a).total_cmp(&dist(b))).unwrap()
    }
    fn moved(&self, m: &Rigid) -> Curve {
        let mut c = self.clone();
        c.sheet.placement = c.sheet.placement.then(m);
        Curve::Defined(Defined::new(c))
    }
    fn reflected(&self, m: &Rigid) -> Result<Curve, KernelError> {
        Ok(self.moved(m))
    }
}

impl Sheet {
    fn edge(&self, fixed: usize, value: f64) -> Option<Curve> {
        let mut c = Iso { sheet: self.clone(), fixed, value, speed: 0. };
        let [l, h] = c.domain()?;
        for i in 0..8 {
            let p = c.enclose([i, i + 1].map(|k| l + (h - l) * k as f64 / 8.));
            if !p.bounded() {
                return None;
            }
            c.speed = c.speed.max(norm(p.d[0].map(|x| x.lo().abs().max(x.hi().abs()))));
        }
        Some(Curve::Defined(Defined::new(c)))
    }
}

pub(in crate::swept::arranged::rounded) mod solid;

// STEP has no entity for this two-turn contact. Keep native patches
// through construction. Interpolate only at interchange, retaining
// their UV and reporting the measured miss like the other face nets.
pub(super) fn contact_net(
    d: &dyn SurfaceDefinition,
    continued: bool,
    tol: f64,
) -> Result<(crate::nurbs::Net, f64), KernelError> {
    let [l, h] = d.domain()[1];
    // The inverse time charts may turn sharply near an end.
    // Cluster samples there, retaining the native UV coordinates.
    let (start, degree) = if continued { (12, 9) } else { (8, 5) };
    let mut nu = start;
    let mut nv = start;
    let node = |i: usize, n: usize| {
        let x = i as f64 / (2 * n) as f64;
        if continued {
            0.5 - 0.5 * crate::util::fmath::cos(std::f64::consts::PI * x)
        } else {
            x
        }
    };
    loop {
        let u = |i| node(i, nu);
        let t = |i: usize| if i == 2 * nv { h } else { l + (h - l) * node(i, nv) };
        let us = (0..=nu).map(|i| u(2 * i)).collect::<Vec<_>>();
        let ts = (0..=nv).map(|i| t(2 * i)).collect::<Vec<_>>();
        let net = crate::nurbs::interpolate_grid(&us, &ts, degree, |i, j| d.d1([us[i], ts[j]]).0)
            .ok_or_else(|| KernelError::failed("cannot interpolate a rounded sweep contact"))?;
        let mut err = [0_f64; 3];
        for i in 0..=2 * nu {
            for j in 0..=2 * nv {
                let (a, b) = (u(i), t(j));
                let e = norm(sub(d.d1([a, b]).0, net.point(a, b)));
                if !e.is_finite() {
                    return Err(KernelError::failed("nonfinite rounded sweep fit"));
                }
                let k = if j % 2 == 0 {
                    0
                } else if i % 2 == 0 {
                    1
                } else {
                    2
                };
                err[k] = err[k].max(e);
            }
        }
        let miss = err.into_iter().fold(0_f64, f64::max);
        if miss <= tol {
            return Ok((net, miss));
        }
        if err[0] >= err[1] {
            nu *= 2
        } else {
            nv *= 2
        }
        // An oblique contact can vary sharply in one direction.
        // Allow anisotropic refinement within the original grid budget.
        if nu > 384 || nv > 384 || nu * nv > 128 * 128 {
            return Err(KernelError::refused("a rounded sweep exceeds the STEP fitting tolerance"));
        }
    }
}
