//! Independent line/parameter-box audit of the sampled search. The
//! certificate concerns the untrimmed equations on the supplied domains.
//! Keep support roots even when numerical source clipping rejects them.
use super::*;
use crate::{
    enclose::{add3, c3, cross3, dot3, scale3, sub3, Enclosed, Patch as Source, I3},
    geom::Curve,
    trajectory::{MotionJet, Path},
    util::{
        bvh::{Bounds, Bvh},
        interval::{Iv, Num},
        isolate::{self, System},
    },
};
use Generator::*;
type Span = [f64; 2];
type Box3 = [Span; 3];

/// Parameters use the same order as Hit::args, with fixed coordinates
/// represented by singleton intervals.
#[derive(Clone, Copy, Debug)]
pub struct SearchBox {
    pub generator: Generator,
    /// For a spline cut by a cylinder, parameters are spline (u,v)
    /// and time. The optional Hit still uses the edge parameter.
    pub on_sheet: bool,
    pub args: Box3,
}

#[derive(Clone, Copy, Debug)]
pub struct RootBox {
    /// Exactly one support root in this box, assuming the enclosure contracts.
    pub unique: SearchBox,
    /// A smaller enclosure of that root.
    pub within: Box3,
    /// Existing numerical source trim, flow and orientation checks.
    /// None does not disprove a support root.
    pub hit: Option<Hit>,
}

#[derive(Default, Debug)]
pub struct SectionReport {
    pub roots: Vec<RootBox>,
    /// Includes unavailable enclosures, boundary roots and exhausted work.
    pub unresolved: Vec<SearchBox>,
    pub tested: usize,
}

/// A second index, independent of the sampled Newton starts. Reuse for
/// multiple lines. Every initial box is excluded, indexed or deferred.
pub struct SectionIndex<'e, 'a> {
    env: &'e Envelope<'a>,
    path: &'a dyn Path,
    tree: Bvh<3>,
    boxes: Vec<SearchBox>,
    deferred: Vec<SearchBox>,
}

fn iv([l, h]: Span) -> Iv {
    Iv::new(l, h)
}
fn zero() -> I3 {
    c3([0.; 3])
}
fn matrix(m: [I3; 3], x: I3) -> I3 {
    m.map(|r| dot3(r, x))
}

struct Pose {
    r: [I3; 3],
    dr: [I3; 3],
    ddr: [I3; 3],
    origin: I3,
    c: I3,
    dc: I3,
    ddc: I3,
}
impl From<MotionJet> for Pose {
    fn from(j: MotionJet) -> Self {
        Self {
            r: j.turn.map(|r| r.map(|x| x.v)),
            dr: j.turn.map(|r| r.map(|x| x.d)),
            ddr: j.turn.map(|r| r.map(|x| x.dd)),
            origin: c3(j.origin),
            c: j.center.map(|x| x.v),
            dc: j.center.map(|x| x.d),
            ddc: j.center.map(|x| x.dd),
        }
    }
}
impl Pose {
    fn point(&self, p: I3) -> I3 {
        add3(self.c, matrix(self.r, sub3(p, self.origin)))
    }
    fn velocity(&self, p: I3) -> I3 {
        add3(self.dc, matrix(self.dr, sub3(p, self.origin)))
    }
}

// A trace may only carry a measured fit. On a cylinder and a
// spline sheet, eliminate the trace parameter entirely. Keep the
// cylinder in the same local frame as Surface::implicit.
struct Cut<'a> {
    sheet: &'a Surface,
    curve: &'a Curve,
    frame: &'a crate::geom::Frame,
    radius: f64,
}
fn cut<'a>(env: &'a Envelope, g: Generator) -> Option<Cut<'a>> {
    let Edge(i) = g else { return None };
    let EdgeCurve::Curve(curve @ Curve::Traced(tr)) = &env.tool.edge(env.edges[i]).curve else {
        return None;
    };
    let (sheet, frame, radius) = match (&tr.a, &tr.b) {
        (s @ Surface::BSpline(..), Surface::Cylinder(f, r))
        | (Surface::Cylinder(f, r), s @ Surface::BSpline(..)) => (s, f, *r),
        _ => return None,
    };
    Some(Cut {
        sheet,
        curve,
        frame,
        radius,
    })
}
impl Cut<'_> {
    fn equation(&self, p: &Source<2>) -> (Iv, I3) {
        let rel = sub3(p.at, c3(self.frame.o));
        let [a, b] = [self.frame.x, self.frame.y].map(c3);
        let [x, y] = [a, b].map(|axis| dot3(axis, rel));
        let dr = |v| (x * dot3(a, v) + y * dot3(b, v)).times(2.);
        let r = Iv::point(self.radius);
        (
            x * x + y * y - r * r,
            [dr(p.d[0]), dr(p.d[1]), Iv::point(0.)],
        )
    }
}

// Preserve the distinction between measured and enclosed curves.
fn source(env: &Envelope, g: Generator, [u, v, _]: Box3) -> Option<Source<2>> {
    let p = match g {
        Edge(i) => {
            let EdgeCurve::Curve(c) = &env.tool.edge(env.edges[i]).curve else {
                return None;
            };
            if let Some(section) = cut(env, g) {
                section.sheet.enclose([u, v])
            } else {
                let q = c.enclose([u]);
                Source {
                    at: q.at,
                    d: [q.d[0], zero()],
                    proved: q.proved,
                }
            }
        }
        Knot(i, k, bits) => {
            let fixed = [f64::from_bits(bits); 2];
            let q =
                env.tool.faces()[i]
                    .surface
                    .enclose(if k == 0 { [fixed, u] } else { [u, fixed] });
            Source {
                at: q.at,
                d: [q.d[1 - k], zero()],
                proved: q.proved,
            }
        }
        Face(i) | Start(i) | End(i) => env.tool.faces()[i].surface.enclose([u, v]),
    };
    (p.proved && p.at.iter().all(|x| x.0.is_some())).then_some(p)
}

// Second partials are used only for the normal-speed row. Differentiate
// in the stored frame so no exact orthogonality of floating axes is needed.
fn second(s: &Surface, [u, v, _]: Box3, p: &Source<2>) -> Option<[I3; 3]> {
    let (su, cu) = iv(u).sin_cos();
    let f = s.frame();
    let radial = add3(scale3(c3(f.x), cu), scale3(c3(f.y), su));
    let along = add3(scale3(c3(f.x), -su), scale3(c3(f.y), cu));
    let z = zero();
    let round = |r: Iv, d: Iv, dd: I3| [scale3(radial, -r), scale3(along, d), dd];
    Some(match s {
        Surface::Plane(_) => [z; 3],
        Surface::Cylinder(_, r) => round(Iv::point(*r), Iv::point(0.), z),
        Surface::Cone(_, r, a) => {
            let sa = Iv::point(*a).sin_cos().0;
            round(Iv::point(*r) + iv(v) * sa, sa, z)
        }
        Surface::Sphere(_, _) | Surface::Torus(..) => {
            let (big, r) = match s {
                Surface::Torus(_, a, b) => (*a, *b),
                Surface::Sphere(_, r) => (0., *r),
                _ => unreachable!(),
            };
            let (sv, cv) = iv(v).sin_cos();
            round(
                Iv::point(big) + cv.times(r),
                sv.times(-r),
                add3(scale3(radial, cv.times(-r)), scale3(c3(f.z), sv.times(-r))),
            )
        }
        Surface::BSpline(_, n) => n.second_partials(u, v, p)?,
        Surface::Extrusion(_, c) => {
            let a = match &**c {
                Curve::Line { .. } => z,
                Curve::BSpline(n) => n.acceleration(u, c.enclose([u]).at, p.d[0])?,
                Curve::Circle(h, _) | Curve::Ellipse(h, ..) => sub3(c3(h.o), c.enclose([u]).at),
                _ => return None,
            };
            [a, z, z]
        }
        _ => return None,
    })
}

// Exact line equations even for oblique queries. A computed orthonormal
// pair would define a slightly different line. Eliminate the parameter
// using the largest nonzero direction component.
struct Projection {
    origin: I3,
    dir: I3,
    k: usize,
}
impl Projection {
    fn project(&self, p: I3) -> [Iv; 2] {
        let k = self.k;
        [(k + 1) % 3, (k + 2) % 3].map(|i| self.dir[k] * p[i] - self.dir[i] * p[k])
    }
    fn residual(&self, p: I3) -> [Iv; 2] {
        self.project(sub3(p, self.origin))
    }
}

struct Equations<'s, 'e, 'a> {
    index: &'s SectionIndex<'e, 'a>,
    line: &'s Projection,
    cell: SearchBox,
    poses: &'s std::cell::RefCell<std::collections::HashMap<[u64; 2], Pose>>,
}
impl Equations<'_, '_, '_> {
    fn read(&self, x: Box3) -> Option<(I3, [I3; 3])> {
        let env = self.index.env;
        let g = self.cell.generator;
        let p = source(env, g, x)?;
        let mut poses = self.poses.borrow_mut();
        let key = x[2].map(f64::to_bits);
        if poses.len() >= 4096 {
            poses.clear()
        }
        let m = match poses.entry(key) {
            std::collections::hash_map::Entry::Occupied(entry) => entry.into_mut(),
            std::collections::hash_map::Entry::Vacant(entry) => {
                entry.insert(Pose::from(self.index.path.motion_jet(iv(x[2]).0?)?))
            }
        };
        let [a, b] = p.d;
        let point = m.point(p.at);
        let [rx, ry] = self.line.residual(point);
        let vel = m.velocity(p.at);
        let da = matrix(m.r, a);
        let db = matrix(m.r, b);
        let jac = [da, db, vel].map(|q| self.line.project(q));
        let mut value = [rx, ry, Iv::point(0.)];
        let mut j = [jac.map(|q| q[0]), jac.map(|q| q[1]), zero()];
        if let Face(i) = g {
            let n = cross3(a, b);
            let nw = matrix(m.r, n);
            value[2] = dot3(nw, vel);
            if value.iter().all(|x| x.has_zero()) {
                let [aa, ab, bb] =
                    second(&env.tool.faces()[i].surface, x, &p).unwrap_or([[Iv::ANY; 3]; 3]);
                let partial = |q, dn| dot3(matrix(m.r, dn), vel) + dot3(nw, matrix(m.dr, q));
                let acc = add3(m.ddc, matrix(m.ddr, sub3(p.at, m.origin)));
                j[2] = [
                    partial(a, add3(cross3(aa, b), cross3(a, ab))),
                    partial(b, add3(cross3(ab, b), cross3(a, bb))),
                    dot3(matrix(m.dr, n), vel) + dot3(nw, acc),
                ];
            }
        }
        if self.cell.on_sheet {
            (value[2], j[2]) = cut(env, g)?.equation(&p);
        }
        Some((value, j))
    }
    fn lift<const N: usize>(&self, bx: [[f64; 2]; N]) -> Box3 {
        let mut x = self.cell.args;
        for (i, k) in self.cell.axes().into_iter().take(N).enumerate() {
            x[k] = bx[i];
        }
        x
    }
}
impl SearchBox {
    fn axes(self) -> [usize; 3] {
        if !self.on_sheet && matches!(self.generator, Edge(_) | Knot(..)) {
            [0, 2, 1]
        } else {
            [0, 1, 2]
        }
    }
}
impl<const N: usize> System<N> for Equations<'_, '_, '_> {
    fn at(&self, x: [f64; N]) -> ([f64; N], [[f64; N]; N]) {
        let (f, j) = self.over(&x.map(|t| [t, t]));
        (f.map(Iv::mid), j.map(|r| r.map(Iv::mid)))
    }
    fn value(&self, x: [f64; N]) -> [Iv; N] {
        self.over(&x.map(|t| [t, t])).0
    }
    fn over(&self, bx: &[Span; N]) -> ([Iv; N], [[Iv; N]; N]) {
        let (f, j) = self
            .read(self.lift(*bx))
            .unwrap_or(([Iv::ANY; 3], [[Iv::ANY; 3]; 3]));
        let axes = self.cell.axes();
        (
            std::array::from_fn(|i| f[i]),
            std::array::from_fn(|i| std::array::from_fn(|k| j[i][axes[k]])),
        )
    }
}

impl<'a> Envelope<'a> {
    /// Cover the entire UV rectangles from the source domains, source
    /// edges, cap rectangles and possible C0 knot lines. This audit does
    /// not assume the sampled contact index found every component.
    pub fn section_index(&self, bins: usize) -> Result<SectionIndex<'_, 'a>, KernelError> {
        let Trajectory::General(path) = self.path else {
            return Err(KernelError::failed("no motion jet for this trajectory"));
        };
        if !(1..=16384).contains(&bins) {
            return Err(KernelError::failed("invalid section bin count"));
        }
        let [start, end] = self.span;
        let mut boxes = Vec::new();
        let mut bounds = Vec::new();
        let mut deferred = Vec::new();
        let pose = |t| path.motion_jet(iv(t).0?).map(Pose::from);
        let cuts: Vec<_> = (0..=bins)
            .map(|i| {
                if i == bins {
                    end
                } else {
                    start + (end - start) * (i as f64 / bins as f64)
                }
            })
            .collect();
        let times: Vec<_> = cuts
            .windows(2)
            .map(|x| [x[0], x[1]])
            .chain([[start; 2], [end; 2]])
            .map(|t| {
                pose(t)
                    .map(|m| (t, m))
                    .ok_or_else(|| KernelError::failed("path cannot enclose motion jet"))
            })
            .collect::<Result<_, _>>()?;
        let mut cover = |g: Generator, u: Span, v: Span| {
            let range = match g {
                Start(_) => bins..bins + 1,
                End(_) => bins + 1..bins + 2,
                _ => 0..bins,
            };
            let mut cell = SearchBox {
                generator: g,
                on_sheet: cut(self, g).is_some(),
                args: [u, v, [times[range.start].0[0], times[range.end - 1].0[1]]],
            };
            let Some(p) = source(self, g, cell.args) else {
                deferred.push(cell);
                return;
            };
            if cut(self, g).is_some_and(|c| !c.equation(&p).0.has_zero()) {
                return;
            }
            let n = cross3(p.d[0], p.d[1]);
            for (t, m) in &times[range] {
                cell.args[2] = *t;
                if matches!(g, Face(_)) && !dot3(matrix(m.r, n), m.velocity(p.at)).has_zero() {
                    continue;
                }
                let x = m.point(p.at);
                if x.iter().any(|c| c.0.is_none()) {
                    deferred.push(cell);
                    continue;
                }
                bounds.push(Bounds {
                    lo: x.map(Iv::lo),
                    hi: x.map(Iv::hi),
                });
                boxes.push(cell);
            }
        };
        for (i, f) in self.tool.faces().iter().enumerate() {
            let s = &f.surface;
            let d = &self.domains[i];
            let [u, v] = [0, 1].map(|k| {
                let (mut lo, mut hi) = (d.lo[k], d.hi[k]);
                if let Surface::BSpline(_, n) = s {
                    let domain = n.domain()[k];
                    lo = lo.max(domain[0]);
                    hi = hi.min(domain[1]);
                }
                let mut vals = vec![lo];
                vals.extend(s.breaks(k, [lo, hi]));
                vals.push(hi);
                vals
            });
            if u.first() >= u.last() || v.first() >= v.last() {
                return Err(KernelError::failed("empty face domain"));
            }
            for x in u.windows(2) {
                for y in v.windows(2) {
                    for g in [Face(i), Start(i), End(i)] {
                        cover(g, [x[0], x[1]], [y[0], y[1]])
                    }
                }
            }
            for (k, knots, other) in [(0, &u, &v), (1, &v, &u)] {
                for &t in &knots[1..knots.len() - 1] {
                    // A simple interior knot of a cubic cannot be a crease.
                    let smooth = |p: usize, ks: &[f64]| ks.iter().filter(|&&x| x == t).count() < p;
                    match s {
                        Surface::BSpline(_, n)
                            if if k == 0 {
                                smooth(n.du, &n.uknots)
                            } else {
                                smooth(n.dv, &n.vknots)
                            } =>
                        {
                            continue
                        }
                        Surface::Extrusion(_, c) if matches!(&**c,Curve::BSpline(n) if smooth(n.degree,&n.knots)) => {
                            continue
                        }
                        _ => {}
                    }
                    for w in other.windows(2) {
                        cover(Knot(i, k, t.to_bits()), [w[0], w[1]], [0.; 2])
                    }
                }
            }
        }
        for (i, &id) in self.edges.iter().enumerate() {
            let e = self.tool.edge(id);
            let EdgeCurve::Curve(c) = &e.curve else {
                continue;
            };
            if let Some(cut) = cut(self, Edge(i)) {
                let Surface::BSpline(_, net) = cut.sheet else {
                    unreachable!()
                };
                let [u, v] = [0, 1].map(|k| {
                    let d = net.domain()[k];
                    let mut spans = vec![d[0]];
                    spans.extend(net.breaks(k, d));
                    spans.push(d[1]);
                    spans
                });
                for x in u.windows(2) {
                    for y in v.windows(2) {
                        cover(Edge(i), [x[0], x[1]], [y[0], y[1]])
                    }
                }
                continue;
            }
            let mut vals = vec![e.t[0]];
            vals.extend(c.breaks(e.t));
            vals.push(e.t[1]);
            for w in vals.windows(2) {
                cover(Edge(i), [w[0], w[1]], [0.; 2])
            }
        }
        Ok(SectionIndex {
            env: self,
            path: path.as_ref(),
            tree: Bvh::new(bounds.into_iter()),
            boxes,
            deferred,
        })
    }
}

impl SectionIndex<'_, '_> {
    /// Audit a whole line. The work limit counts interval tests on this
    /// line, excluding the reusable broad phase. No tolerance merges.
    pub fn isolate(&self, origin: V, dir: V, limit: usize) -> Result<SectionReport, KernelError> {
        let line =
            Line::new(origin, dir).ok_or_else(|| KernelError::failed("invalid section line"))?;
        let k = (0..3)
            .max_by(|&a, &b| dir[a].abs().total_cmp(&dir[b].abs()))
            .unwrap();
        let proj = Projection {
            origin: c3(origin),
            dir: c3(dir),
            k,
        };
        let mut report = SectionReport {
            unresolved: self.deferred.clone(),
            ..Default::default()
        };
        let poses = Default::default();
        self.tree.query(
            |b| {
                let p = std::array::from_fn(|i| Iv::new(b.lo[i], b.hi[i]));
                proj.residual(p).iter().all(|x| x.has_zero())
            },
            |i| {
                let cell = self.boxes[i];
                let sys = Equations {
                    index: self,
                    line: &proj,
                    poses: &poses,
                    cell,
                };
                if cell.on_sheet || matches!(cell.generator, Face(_)) {
                    sys.search::<3>(line, limit, &mut report)
                } else {
                    sys.search::<2>(line, limit, &mut report)
                }
            },
        );
        Ok(report)
    }
}

impl Equations<'_, '_, '_> {
    fn classify(&self, unique: SearchBox, within: Box3, line: Line) -> Option<Hit> {
        let env = self.index.env;
        let g = unique.generator;
        let args = within.map(|[a, b]| a * 0.5 + b * 0.5);
        if let Some(c) = cut(env, g) {
            let [u, v, t] = args;
            let point = c.sheet.point([u, v]);
            let s = c.curve.inverse(point);
            let seed = index::Seed::local(env, g)?;
            if !(seed.lo[0]..=seed.hi[0]).contains(&s) {
                return None;
            }
            let h = env.solve(&seed, line, [s, 0., t])?;
            return ((unique.args[2][0]..=unique.args[2][1]).contains(&h.args[2])
                && norm(sub(c.curve.point(h.args[0]), point)) <= env.source_threshold())
            .then_some(h);
        }
        let seed = index::Seed::at(g, unique.args);
        env.solve(&seed, line, args).filter(|h| {
            (0..3).all(|i| (unique.args[i][0]..=unique.args[i][1]).contains(&h.args[i]))
        })
    }

    fn search<const N: usize>(&self, line: Line, limit: usize, report: &mut SectionReport) {
        let axes = self.cell.axes();
        let initial: [Span; N] = std::array::from_fn(|i| self.cell.args[axes[i]]);
        let width = |[a, b]: Span| b - a;
        let relative = |x: [Span; N], i: usize| width(x[i]) / width(initial[i]);
        let cell = |b| SearchBox {
            args: self.lift(b),
            ..self.cell
        };
        let mut stack = vec![(initial, 0)];
        while let Some((x, depth)) = stack.pop() {
            if report.tested >= limit || depth >= 80 {
                report.unresolved.push(cell(x));
                continue;
            }
            report.tested += 1;
            let mut next = x;
            match isolate::krawczyk(self, &x) {
                Ok(None) => continue,
                Ok(Some(k)) => {
                    if (0..N).any(|i| k[i].hi() < x[i][0] || k[i].lo() > x[i][1]) {
                        continue;
                    }
                    if (0..N).all(|i| k[i].lo() > x[i][0] && k[i].hi() < x[i][1]) {
                        let unique = cell(x);
                        let mut inner = k.map(|a| [a.lo(), a.hi()]);
                        // A sheet root may lie on a different component of
                        // the same intersection. Contract before inversion.
                        if unique.on_sheet {
                            for _ in 0..4 {
                                let Ok(Some(q)) = isolate::krawczyk(self, &inner) else {
                                    break;
                                };
                                let smaller = std::array::from_fn(|i| {
                                    [inner[i][0].max(q[i].lo()), inner[i][1].min(q[i].hi())]
                                });
                                if smaller.iter().any(|w| w[0] > w[1]) {
                                    break;
                                }
                                inner = smaller;
                            }
                        }
                        let within = self.lift(inner);
                        let hit = self.classify(unique, within, line);
                        report.roots.push(RootBox {
                            unique,
                            within,
                            hit,
                        });
                        continue;
                    }
                    // Keep slack in axes already resolved while another
                    // axis still needs contraction. Rounding a linear
                    // coordinate to its enclosure too early can make the
                    // next strict inclusion impossible. Never expand X.
                    next = std::array::from_fn(|i| {
                        let slack =
                            (width(x[i]) / 256.).max(f64::EPSILON.sqrt() * width(initial[i]));
                        [
                            (k[i].lo() - slack).max(x[i][0]),
                            (k[i].hi() + slack).min(x[i][1]),
                        ]
                    });
                    if (0..N).any(|i| width(next[i]) < width(x[i]) * 0.5) {
                        stack.push((next, depth + 1));
                        continue;
                    }
                }
                Err(()) => {}
            }
            // Avoid cutting symmetric angular domains at cardinal
            // directions. A knot interval only one ulp wide may
            // still be excluded by refining another coordinate.
            let split = |i: usize| {
                let [l, h] = next[i];
                let m = l + (h - l) * (31. / 64.);
                (l < m && m < h && relative(next, i) >= 1e-12).then_some((i, m))
            };
            let Some((i, m)) = (0..N)
                .filter_map(split)
                .max_by(|&(i, _), &(j, _)| relative(next, i).total_cmp(&relative(next, j)))
            else {
                report.unresolved.push(cell(next));
                continue;
            };
            let mut left = next;
            left[i][1] = m;
            next[i][0] = m;
            stack.push((next, depth + 1));
            stack.push((left, depth + 1));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;

    fn translation() -> Trajectory {
        Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [1., 0., 0.], [2., 0., 0.], [3., 0., 0.]],
            [0.; 3],
        )
        .unwrap()
    }

    #[test]
    fn sphere_on_a_line_has_two_contacts_independent_of_seed_count() {
        let b = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path = translation();
        let env = Envelope::new(&b, &path, [0., 1.], 3).unwrap();
        let origin = [1.33, 0., 0.21];
        for bins in [7, 16] {
            let index = env.section_index(bins).unwrap();
            for dir in [[0., 1., 0.], [0., -2., 0.]] {
                let report = index.isolate(origin, dir, 8000).unwrap();
                assert!(report.unresolved.is_empty(), "{report:?}");
                let mut y = Vec::new();
                for root in &report.roots {
                    if let Some(h) = root.hit {
                        assert_eq!(h.generator, Face(0));
                        let [l, r] = root.within[2];
                        assert!(l <= origin[0] / 3. && origin[0] / 3. <= r);
                        y.push(h.point[1]);
                    }
                }
                y.sort_by(f64::total_cmp);
                assert_eq!(y.len(), 2, "{report:?}");
                let a = (1. - origin[2].powi(2)).sqrt();
                assert!((y[0] + a).abs() < 1e-8 && (y[1] - a).abs() < 1e-8);
            }
        }
    }

    #[test]
    fn no_false_completion_at_a_time_boundary_or_on_budget_stop() {
        let b = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path = translation();
        let env = Envelope::new(&b, &path, [0., 1.], 8).unwrap();
        let index = env.section_index(8).unwrap();
        let dir = [0., 1., 0.];
        // Both exact solutions have t=1/2, a shared slab boundary.
        // Strict inclusion cannot choose either owner.
        for limit in [0, 5000] {
            let report = index.isolate([1.5, 0., 0.1], dir, limit).unwrap();
            assert!(report.tested <= limit);
            assert!(report
                .unresolved
                .iter()
                .any(|q| q.generator == Face(0) && q.args[2][0] <= 0.5 && q.args[2][1] >= 0.5));
        }
        let empty = index.isolate([10., 0., 0.1], dir, 0).unwrap();
        assert!(empty.unresolved.is_empty() && empty.roots.is_empty());
        assert!(index.isolate([0.; 3], [0.; 3], 100).is_err());
        assert!(env.section_index(0).is_err());
    }

    #[test]
    fn tilted_lines_through_a_tumbling_block() {
        let b = build::block([-1.; 3], [1.; 3]).unwrap();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [1., 0., 0.], [2., 1., 2.], [3., 1., 2.]],
            [1., -0.7, 0.4],
        )
        .unwrap();
        let env = Envelope::new(&b, &path, [0., 1.], 64).unwrap();
        let index = env.section_index(16).unwrap();
        for origin in [[0.2, 0.4, 0.3], [1.2, 0.6, 1.1], [2.7, 0.8, 1.9]] {
            let dir = [0.18, 1., -0.12];
            let old = env.events(origin, dir).unwrap();
            let report = index.isolate(origin, dir, 5000).unwrap();
            assert!(report.unresolved.is_empty(), "{report:?}");
            assert!(!old.is_empty());
            for h in old {
                assert!(report
                    .roots
                    .iter()
                    .filter_map(|q| q.hit)
                    .any(|q| h.generator == q.generator && norm(sub(q.point, h.point)) < 1e-7));
            }
        }
    }

    #[test]
    fn spline_acceleration_contains_the_analytic_derivative() {
        let s = crate::nurbs::BSpline::new(
            2,
            vec![0., 0., 0., 1., 1., 1.],
            vec![[0.; 3], [1., 2., 0.], [3., 1., 0.]],
        )
        .unwrap();
        let t = [0.12, 0.67];
        let p = s.enclose([t]);
        let a = s.acceleration(t, p.at, p.d[0]).unwrap();
        for (q, x) in a.into_iter().zip([2., -6., 0.]) {
            assert!(q.0.unwrap().contains(x) && q.hi() - q.lo() < 1e-10, "{q:?}");
        }
    }
}
