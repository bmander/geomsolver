use super::*;
use first::{Instant, Starts};
use index::Seed;
use Generator::*;

/// A surface's point, its two tangents, and its second partials uu, uv, vv.
pub(in crate::swept) fn derivatives(s: &Surface, [u, v]: Uv) -> Option<[V; 6]> {
    if let Surface::BSpline(_, net) = s {
        return Some(net.d2(u, v));
    }
    if let Surface::Affine(m) = s {
        let [p, rates @ ..] = derivatives(&m.of, [u, v])?;
        let [a, b, aa, ab, bb] = rates.map(|d| m.map.vector(d));
        return Some([m.map.point(p), a, b, aa, ab, bb]);
    }
    let (p, a, b) = s.d1([u, v]);
    let zero = [0.; 3];
    let z = s.frame().z;
    let (aa, ab, bb) = match s {
        Surface::Plane(_) => (zero, zero, zero),
        Surface::Cylinder(..) => (cross(z, a), zero, zero),
        Surface::Cone(..) => (cross(z, a), cross(z, b), zero),
        Surface::Extrusion(_, c) => (c.d2(u).2, zero, zero),
        Surface::Sphere(f, _) => (cross(z, a), cross(z, b), sub(f.o, p)),
        Surface::Revolution(f, c) => {
            let (l, (x, y)) = (f.dir_local(c.d2(v).2), (u.cos(), u.sin()));
            (cross(z, a), cross(z, b), f.dir([l[0] * x - l[1] * y, l[0] * y + l[1] * x, l[2]]))
        }
        Surface::Torus(f, r, _) => (
            cross(z, a),
            cross(z, b),
            sub(
                add(
                    f.o,
                    scale(add(scale(f.x, u.cos()), scale(f.y, u.sin())), *r),
                ),
                p,
            ),
        ),
        _ => return None,
    };
    Some([p, a, b, aa, ab, bb])
}

/// When a Newton solve is done: at its goal, or within the tolerance and no
/// longer closing in. The goal can lie under the rounding of the surfaces it
/// reads, where a residual gets by luck or never.
pub(super) struct Settling(f64);
impl Default for Settling {
    fn default() -> Self {
        Self(f64::INFINITY)
    }
}
impl Settling {
    pub fn done(&mut self, residual: f64, [goal, tol]: [f64; 2]) -> bool {
        let before = std::mem::replace(&mut self.0, residual);
        residual < goal || (residual < tol && residual > 0.5 * before)
    }
}

/// Where a search in a range starts from `x`. A corner is solved to a
/// tolerance, so one on the end of the range falls to either side of it by
/// chance: a start past the end by no more than that is put on it. What the
/// search finds is tested against the range itself.
pub(super) fn start_in([lo, hi]: [f64; 2], x: f64) -> Option<f64> {
    let room = 1e-9 * (hi - lo);
    (lo - room <= x && x <= hi + room).then(|| x.clamp(lo, hi))
}

// A regular closed edge may have a nonperiodic spline representation.
// Continue through its endpoint only if the source vertex is shared
// and the one-sided tangents agree.
pub(super) fn unwrap_edge(e: &crate::topo::Edge, t: f64) -> f64 {
    let [a, b] = e.t;
    if !(a..=b).contains(&t) && e.closed() && a < b {
        if let EdgeCurve::Curve(c) = &e.curve {
            if dot(unit(c.d1(a).1), unit(c.d1(b).1)) > 1. - 1e-10 {
                return a + (t - a).rem_euclid(b - a);
            }
        }
    }
    t
}

/// What `solve` evaluates first, at a start shared by many cells: the pose
/// by all of a time slab, the source by all slabs of a patch or a curve.
#[derive(Clone, Copy)]
pub(super) struct Known<'a> {
    pub pose: &'a Motion,
    pub source: Option<&'a Source>,
}
#[derive(Clone, Copy)]
pub(super) enum Source {
    /// Position with first and second derivatives.
    Patch([V; 6]),
    /// Position and tangent.
    Curve(V, V),
    /// Position and tangents, of a patch at either end of the motion.
    Flat(V, V, V),
}

// Whether a step of Newton's method from `prior` to `x` contracts on the
// `root` fast enough that it goes on to it and to no other. An error cut
// to a tenth puts any root nearby at eight times the distance. That holds
// where the function is as its second derivative has it, so both ends must
// be near the root. See lean/NewtonBasin.lean.
fn settles(seed: &Seed, (g, root): (Generator, V), prior: V, x: V) -> bool {
    if g != seed.g {
        return false;
    }
    let error = |x: V| {
        (0..3).fold(0f64, |m, k| {
            let size = seed.hi[k] - seed.lo[k];
            let d = (x[k] - root[k]).abs();
            m.max(if size > 0. { d / size } else { 0. })
        })
    };
    let was = error(prior);
    was < 0.05 && error(x) <= 0.1 * was
}

/// Where a source is not followed past its ends: an edge, a time and a
/// spline patch are read there as they are at the end itself.
type Ends = [[f64; 2]; 3];

/// How the last step was held back, if both it and the one before were.
#[derive(Default)]
struct Held {
    sides: [i8; 3],
    step: Option<V>,
}
impl Held {
    /// Whether the last two steps to `x` show that it never comes back from
    /// the ends it is held at. The unknowns still free go on to a limit, a
    /// tenth as far at each step, and the steps out past the ends hardly
    /// change with them, so there they stay. See lean/HeldStep.lean.
    fn for_good(&mut self, ends: Ends, size: V, x: V, step: V) -> bool {
        let sides = std::array::from_fn(|k| {
            let [lo, hi] = ends[k];
            i8::from(x[k] >= hi && step[k] < 0.) - i8::from(x[k] <= lo && step[k] > 0.)
        });
        let known = sides == self.sides && sides != [0; 3];
        let last = std::mem::replace(self, Self { sides, step: known.then_some(step) }).step;
        let Some(last) = last.filter(|_| known) else { return false };
        let free = |step: V| {
            let count = |k: usize| sides[k] == 0 && size[k] > 0.;
            (0..3).filter(|&k| count(k)).fold(0f64, |m, k| m.max((step[k] / size[k]).abs()))
        };
        free(step) <= 0.1 * free(last)
            && (0..3).filter(|&k| sides[k] != 0).all(|k| {
                (step[k] - last[k]).abs() <= 0.1 * step[k].abs() && step[k].abs() > 1e-6 * size[k]
            })
    }
}

/// Where the starts of a cell lie across it: two by its corners, or four in
/// the middle of as many parts.
pub(super) fn start(lo: f64, hi: f64, n: usize, i: usize) -> f64 {
    lo + (hi - lo) * if n == 2 { [0.08, 0.92][i] } else { (i as f64 + 0.5) / n as f64 }
}

/// Every cell of a time slab is restarted from the same instants.
pub(super) struct Slab {
    over: [f64; 2],
    pub at: [Vec<Instant>; 2],
}
impl Slab {
    pub fn new(path: &Trajectory, over: [f64; 2]) -> Result<Self, KernelError> {
        let at = |n: usize| {
            (0..n)
                .map(|i| Instant::new(path, start(over[0], over[1], n, i)))
                .collect::<Result<_, _>>()
        };
        Ok(Self {
            over,
            at: [at(2)?, at(4)?],
        })
    }
}

/// The solutions on a line that turned out to be no root, as where a source
/// face does not reach. A start that closes in on one has nothing to add.
pub(super) type Spurious = std::cell::RefCell<Vec<(Generator, V)>>;

/// The foot of a point on a surface next to parameters it is near, on the
/// same turn of a chart that goes round.
pub(super) fn foot_beside(on: &Surface, p: V, near: V) -> [f64; 2] {
    let mut uv = on.inverse_near(p, [near[0], near[1]]);
    for (k, period) in on.periods().into_iter().enumerate() {
        if let Some(p) = period {
            uv[k] -= p * ((uv[k] - near[k]) / p).round();
        }
    }
    uv
}

impl Envelope<'_> {
    /// Newton's method from `n` starts a side of a cell, in order, on past
    /// those that leave it at once. `f` adds a root to those found.
    pub(super) fn restart(
        &self,
        s: &Seed,
        line: Line,
        n: usize,
        (found, spurious): (&mut Vec<Hit>, &Spurious),
        f: impl Fn(&mut Vec<Hit>, Hit),
    ) {
        let at = |k: usize, i: usize| start(s.lo[k], s.hi[k], n, i);
        let last = [0, 1, 2].map(|k| if s.hi[k] == s.lo[k] { 1 } else { n });
        let starts = self.index.starts(self, s).map(|v| &v[n / 4]);
        let slab = self.slab(s).map(|v| &v.at[n / 4]);
        for j in 0..last[2] {
            let t = at(2, j);
            let now = slab.map(|v| &v[j]);
            let Some(pose) = now.map(|v| v.pose).or_else(|| self.pose(t)) else {
                continue;
            };
            let staying = starts.map_or(u32::MAX, |v| v.staying(s, line, &pose, now, t, self.tol));
            for i in 0..last[0] * last[1] {
                if staying & (1 << i) == 0 {
                    continue;
                }
                let known = Known {
                    pose: &pose,
                    source: starts.map(|v| &v.sources[i]),
                };
                let x = [at(0, i % last[0]), at(1, i / last[0]), t];
                if let Some(h) = self.solve_from(s, line, x, Some(known), (found, spurious)) {
                    f(found, h)
                }
            }
        }
    }
    /// The starts of a cell on its source, `n` a side.
    pub(super) fn starts(&self, s: &Seed, n: usize) -> Option<Starts> {
        let last = [0, 1].map(|k| if s.hi[k] == s.lo[k] { 1 } else { n });
        let at: Vec<_> = (0..last[0] * last[1])
            .map(|i| {
                [(0, i % last[0]), (1, i / last[0])]
                    .map(|(k, i)| start(s.lo[k], s.hi[k], n, i))
            })
            .collect();
        let sources = at.iter().map(|&uv| self.source(s.g, uv)).collect::<Option<_>>()?;
        Some(Starts::new(sources, at))
    }
    fn source(&self, g: Generator, uv: Uv) -> Option<Source> {
        Some(match g {
            Slid(_) => return None,
            Face(i) => Source::Patch(derivatives(&self.tool.faces()[i].surface, uv)?),
            Edge(i) => match &self.tool.edge(self.edges[i]).curve {
                EdgeCurve::Curve(c) => {
                    let (p, a) = c.d1(uv[0]);
                    Source::Curve(p, a)
                }
                _ => return None,
            },
            Knot(i, k, bits) => {
                let c = f64::from_bits(bits);
                let at = if k == 0 { [c, uv[0]] } else { [uv[0], c] };
                let (p, a, b) = self.tool.faces()[i].surface.d1(at);
                Source::Curve(p, if k == 0 { b } else { a })
            }
            Start(i) | End(i) => {
                let (p, a, b) = self.tool.faces()[i].surface.d1(uv);
                Source::Flat(p, a, b)
            }
        })
    }
    pub(super) fn slab(&self, s: &Seed) -> Option<&Slab> {
        let [a, b] = self.span;
        let n = self.slabs.len();
        let mid = 0.5 * (s.lo[2] + s.hi[2]);
        self.slabs
            .get(((mid - a) / (b - a) * n as f64) as usize)
            .filter(|v| v.over == [s.lo[2], s.hi[2]])
    }

    pub(super) fn unwrap_face(&self, i: usize, x: &mut V) {
        let dom = &self.domains[i];
        for (k, period) in self.tool.faces()[i]
            .surface
            .periods()
            .into_iter()
            .enumerate()
        {
            if let Some(p) = period {
                let lo = dom.lo[k];
                let hi = dom.hi[k];
                if (hi - lo - p).abs() <= 1e-8 * p && !(lo..=hi).contains(&x[k]) {
                    x[k] = lo + (x[k] - lo).rem_euclid(p);
                }
            }
        }
    }

    pub(super) fn edge_flow(&self, i: usize, u: f64, w: Twist, p: V) -> Option<[f64; 2]> {
        let id = self.edges[i];
        let mut speed = [0.; 2];
        let vel = w.velocity(p);
        for side in self.tool.edge_uses(id) {
            let f = self.tool.face(side.face);
            let c = &f.loops[side.lp][side.at];
            let uv = c
                .pcurve
                .at(u, self.tool.edge(id), &f.surface, self.tool.vertices());
            speed[usize::from(c.reversed)] =
                dot(f.surface.normal(uv)?, vel) * if f.reversed { -1. } else { 1. };
        }
        Some(speed)
    }

    pub(super) fn contact(&self, i: usize, params: V, m: Motion) -> Option<(V, V, V, V, V)> {
        let [u, v, t] = params;
        let f = &self.tool.faces()[i];
        self.contact_at(derivatives(&f.surface, [u, v])?, t, m)
    }
    #[inline]
    pub(super) fn contact_at(
        &self,
        [p, a, b, aa, ab, bb]: [V; 6],
        t: f64,
        m: Motion,
    ) -> Option<(V, V, V, V, V)> {
        let w = Twist::body(m);
        let vel = w.velocity(p);
        let n = cross(a, b);
        let du = dot(add(cross(aa, b), cross(a, ab)), vel) + dot(n, cross(w.omega, a));
        let dv = dot(add(cross(ab, b), cross(a, bb)), vel) + dot(n, cross(w.omega, b));
        let dt = dot(n, self.path.body_velocity_rate(t, p)?);
        Some((p, a, b, vel, [du, dv, dt]))
    }

    /// Whether a contact is at rest: its velocity `w` along the normal `n` is
    /// `g / |n|`, and the Newton step it still asks for is `step` (mm). The
    /// speed is a difference of products near `|w|`, so below their rounding
    /// its digits are noise and a converged solve would only draw them again.
    /// There the step it asks for has to be within the spatial tolerance.
    pub(super) fn at_rest(&self, g: f64, n: V, w: V, step: f64) -> bool {
        let g = g.abs() / norm(n);
        g < self.tol || g < 1e-10 * norm(w) && step < self.tol
    }

    // The hit at a solution, where the source has a boundary of the sweep.
    // Otherwise whether that is plain, or for all we know another start may
    // round to a hit there.
    fn accept(
        &self,
        g: Generator,
        x: V,
        m: Motion,
        (p, a, b, w, grad): (V, V, V, V, V),
        line: Line,
    ) -> Result<Hit, bool> {
        // How far from zero a sign is trusted, against its terms.
        const PLAIN: f64 = 1e-6;
        let [u, v, _] = x;
        let point = m.point(p);
        let n = cross(a, b);
        let normal = match g {
            Slid(_) => return Err(false),
            Edge(i) => {
                let [l, r] = self.edge_flow(i, u, Twist::body(m), p).ok_or(false)?;
                if (l > 0.) == (r > 0.) {
                    return Err(l.abs().min(r.abs()) > PLAIN * norm(b));
                }
                if let Some(j) = self.twins[i] {
                    let [a, b] = self.edge_flow(j, u, Twist::body(m), p).ok_or(false)?;
                    if (a > 0.) != (b > 0.) && (a > 0.) != (l > 0.) {
                        return Err(false);
                    }
                }
                scale(n, if l > 0. { 1. } else { -1. })
            }
            Knot(i, k, bits) => {
                let f = &self.tool.faces()[i];
                let c = f64::from_bits(bits);
                let uv = |z| if k == 0 { [z, u] } else { [u, z] };
                if !self.domains[i].contains(self.tool, i, uv(c)) {
                    return Err(false);
                }
                let left = dot(f.surface.normal(uv(c.next_down())).ok_or(false)?, b);
                let right = dot(f.surface.normal(uv(c.next_up())).ok_or(false)?, b);
                if (left > 0.) == (right > 0.) {
                    return Err(left.abs().min(right.abs()) > PLAIN * norm(b));
                }
                scale(n, if (left > 0.) == (k == 0) { 1. } else { -1. })
            }
            Face(i) | Start(i) | End(i) => {
                let f = &self.tool.faces()[i];
                let out = if f.reversed { -1. } else { 1. };
                let normal = scale(n, out);
                if let Surface::BSpline(_, net) = &f.surface {
                    let [[l, r], [a, b]] = net.domain();
                    if !(l <= u && u <= r && a <= v && v <= b) {
                        return Err(self.domains[i].beyond(self.tool, i, [u, v]));
                    }
                }
                if !self.domains[i].contains(self.tool, i, [u, v]) {
                    return Err(self.domains[i].beyond(self.tool, i, [u, v]));
                }
                if matches!(g, Face(_)) {
                    if self.touches(i, p, n) || self.ridge(i, p).is_some() {
                        return Err(false);
                    }
                    let fold = theta::scaled_theta(a, b, n, w, grad, out);
                    if fold == 0. {
                        return Err(false);
                    }
                    scale(normal, fold.signum())
                } else {
                    let speed = dot(normal, Twist::body(m).velocity(p));
                    if matches!(g, Start(_)) == (speed > 0.) {
                        let w = Twist::body(m).velocity(p);
                        return Err(speed.abs() > PLAIN * norm(n) * norm(w));
                    }
                    normal
                }
            }
        };
        Ok(Hit {
            generator: g,
            point,
            args: x,
            distance: dot(sub(point, line.origin), line.dir),
            normal: normalised(m.vector(normal)).ok_or(false)?,
        })
    }

    /// The ends `solve` holds a cell's unknowns at.
    fn bounds(&self, seed: &Seed) -> Ends {
        const NONE: [f64; 2] = [f64::NEG_INFINITY, f64::INFINITY];
        let time = if seed.lo[2] < seed.hi[2] && !self.turns() { self.span } else { NONE };
        match seed.g {
            Edge(i) => [self.tool.edge(self.edges[i]).t, NONE, time],
            Start(i) | End(i) | Face(i) => match &self.tool.faces()[i].surface {
                Surface::BSpline(_, net) => {
                    let [u, v] = net.domain();
                    [u, v, time]
                }
                _ => [NONE, NONE, time],
            },
            Knot(..) | Slid(_) => [NONE, NONE, time],
        }
    }

    pub(super) fn solve(&self, seed: &Seed, line: Line, x: V) -> Option<Hit> {
        self.solve_from(seed, line, x, None, (&[], &Spurious::default()))
    }

    /// `solve`, with what it would evaluate at `x` if already known. None
    /// also where it closes in on one of the roots `found` on this line,
    /// which would only be found again, or on what was no root before.
    pub(super) fn solve_from(
        &self,
        seed: &Seed,
        line: Line,
        mut x: V,
        mut known: Option<Known>,
        (found, spurious): (&[Hit], &Spurious),
    ) -> Option<Hit> {
        let size = sub(seed.hi, seed.lo);
        // Only the first Newton iterate can use the exact midpoint.
        // Local continuation seeds carry no entry in either table.
        let mut center = if seed.center != usize::MAX && x == scale(add(seed.lo, seed.hi), 0.5) {
            seed.center
        } else {
            usize::MAX
        };
        // A step depends on where it is taken from alone, so one that comes
        // back to where it was goes round for ever.
        let mut mark = x;
        let bounds = self.bounds(seed);
        let mut held = Held::default();
        for step in 0..22u32 {
            if step.is_power_of_two() {
                mark = x;
            }
            let [u, v, t] = x;
            let known = known.take();
            let fresh;
            let m = match known.map(|k| k.pose).or_else(|| self.saved_pose(t)) {
                Some(m) => *m,
                None => {
                    fresh = self.path.at(t).ok()?;
                    fresh
                }
            };
            let edge = matches!(seed.g, Edge(_) | Knot(..));
            let source = known.and_then(|k| k.source);
            let (p, a, b, w, grad) = match (seed.g, source) {
                (Face(_), Some(Source::Patch(jet))) => self.contact_at(*jet, t, m)?,
                (Start(_) | End(_), Some(&Source::Flat(p, a, b))) => {
                    (p, a, b, [0.; 3], [0.; 3])
                }
                (Edge(_) | Knot(..), Some(&Source::Curve(p, a))) => {
                    (p, a, Twist::body(m).velocity(p), [0.; 3], [0.; 3])
                }
                _ => match seed.g {
                    Slid(_) => return None,
                    Face(i) => match self.index.contacts.get(center) {
                        Some(&(spatial, vel, grad)) => {
                            let (p, a, b) = self.index.first[spatial];
                            (p, a, b, vel, grad)
                        }
                        None => self.contact(i, x, m)?,
                    },
                    Knot(i, k, bits) => {
                        let c = f64::from_bits(bits);
                        let uv = if k == 0 { [c, u] } else { [u, c] };
                        let (p, a, b) = self
                            .index
                            .first
                            .get(center)
                            .copied()
                            .unwrap_or_else(|| self.tool.faces()[i].surface.d1(uv));
                        (
                            p,
                            if k == 0 { b } else { a },
                            Twist::body(m).velocity(p),
                            [0.; 3],
                            [0.; 3],
                        )
                    }
                    Edge(i) => {
                        let e = self.tool.edge(self.edges[i]);
                        let EdgeCurve::Curve(c) = &e.curve else {
                            return None;
                        };
                        let (p, a) = self
                            .index
                            .first
                            .get(center)
                            .map_or_else(|| c.d1(u), |&(p, a, _)| (p, a));
                        (p, a, Twist::body(m).velocity(p), [0.; 3], [0.; 3])
                    }
                    Start(i) | End(i) => {
                        let (p, a, b) = self
                            .index
                            .first
                            .get(center)
                            .copied()
                            .unwrap_or_else(|| self.tool.faces()[i].surface.d1([u, v]));
                        (p, a, b, [0.; 3], [0.; 3])
                    }
                },
            };
            center = usize::MAX;
            let point = m.point(p);
            let diff = sub(point, line.origin);
            let n = cross(a, b);
            let residual = [dot(line.x, diff), dot(line.y, diff), dot(n, w)];
            let ma = m.vector(a);
            let mb = m.vector(b);
            let ax = dot(line.x, ma);
            let ay = dot(line.y, ma);
            let bx = dot(line.x, mb);
            let by = dot(line.y, mb);
            // Only face contact has a third unknown. On an endpoint
            // the second column is the v tangent, on a swept edge or
            // knot it is the time velocity (projectedStep in Lean).
            let (det, change) = if matches!(seed.g, Face(_)) {
                let mw = m.vector(w);
                let xrow = [ax, bx, dot(line.x, mw)];
                let yrow = [ay, by, dot(line.y, mw)];
                let cofactor = cross(yrow, grad);
                let det = dot(xrow, cofactor);
                (
                    det,
                    add(
                        add(
                            scale(cofactor, residual[0]),
                            scale(cross(grad, xrow), residual[1]),
                        ),
                        scale(cross(xrow, yrow), residual[2]),
                    ),
                )
            } else {
                (
                    ax * by - bx * ay,
                    [
                        by * residual[0] - bx * residual[1],
                        ax * residual[1] - ay * residual[0],
                        0.,
                    ],
                )
            };
            if det == 0. || !det.is_finite() {
                return None;
            }
            let rest = || {
                let [u, v, t] = change.map(|c| (c / det).abs());
                self.at_rest(residual[2], n, w, u * norm(a) + v * norm(b) + t * norm(w))
            };
            if residual[0].abs() + residual[1].abs() < self.tol && (residual[2] == 0. || rest()) {
                let hit = self.accept(seed.g, x, m, (p, a, b, w, grad), line);
                if matches!(hit, Err(true)) {
                    spurious.borrow_mut().push((seed.g, x));
                }
                return hit.ok();
            }
            let change = scale(change, 1. / det);
            let delta = if edge {
                [change[0], 0., change[1]]
            } else {
                change
            };
            let prior = x;
            for k in 0..3 {
                if size[k] == 0. {
                    continue;
                }
                x[k] -= delta[k];
                if !x[k].is_finite()
                    || x[k] < seed.lo[k] - size[k] * 0.75
                    || x[k] > seed.hi[k] + size[k] * 0.75
                {
                    return None;
                }
            }
            x[2] = self.held(x[2]);
            if !self.during(x[2]) {
                return None;
            }
            if let Edge(i) = seed.g {
                let [lo, hi] = self.tool.edge(self.edges[i]).t;
                if size[0] == hi - lo {
                    x[0] = unwrap_edge(self.tool.edge(self.edges[i]), x[0]);
                }
                x[0] = x[0].clamp(lo, hi);
            } else if let Start(i) | End(i) | Face(i) = seed.g {
                if size[0] == self.domains[i].hi[0] - self.domains[i].lo[0] {
                    self.unwrap_face(i, &mut x);
                }
            }
            if held.for_good(bounds, size, x, delta) {
                return None;
            }
            if x == prior
                || x == mark
                || found.iter().any(|h| {
                    // Beside a line that grazes, two roots can be as near as
                    // each start comes.
                    h.generator == seed.g
                        && dot(h.normal, line.dir).abs() > 1e-3
                        && settles(seed, (h.generator, h.args), prior, x)
                })
                || spurious.borrow().iter().any(|&root| settles(seed, root, prior, x)) {
                return None;
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FREE: [f64; 2] = [f64::NEG_INFINITY, f64::INFINITY];

    // The steps of a solve past the end of an edge at 1, and then in time.
    fn stops(steps: &[[f64; 2]]) -> Option<usize> {
        let mut held = Held::default();
        let ends = [[0., 1.], FREE, [0., 9.]];
        let mut t = 4.;
        steps.iter().position(|&[out, dt]| {
            t -= dt;
            let x = [if out < 0. { 1. } else { 1. - out }, 0., t];
            held.for_good(ends, [1., 0., 1.], x, [out, 0., dt])
        })
    }

    #[test]
    fn a_solve_held_at_an_end_stops_once_it_settles_there() {
        // It lands at the end at the first step and is read there twice.
        assert_eq!(stops(&[[-0.7, 0.4], [-0.2, 3e-2], [-0.2, 6e-4], [-0.2, 1e-5]]), Some(2));
        // The time still moves by as much, the way out still changes, the
        // way out is no more than rounding, or it came away from the end.
        assert_eq!(stops(&[[-0.7, 0.4], [-0.2, 3e-2], [-0.2, 2e-2]]), None);
        assert_eq!(stops(&[[-0.7, 0.4], [-0.2, 3e-2], [-0.1, 6e-4]]), None);
        assert_eq!(stops(&[[-0.7, 0.4], [-1e-8, 3e-2], [-1e-8, 6e-4]]), None);
        assert_eq!(stops(&[[-0.7, 0.4], [-0.2, 3e-2], [0.2, 6e-4]]), None);
    }

    // A normal speed at the rounding of its own terms counts as none only
    // where the place it leaves open is within the spatial tolerance.
    #[test]
    fn a_contact_rests_once_its_speed_is_rounding_and_its_step_is_nothing() {
        let tool = crate::build::block([-100.; 3], [100.; 3]).unwrap();
        let along = [[0.; 3], [70., 0., 0.], [140., 0., 0.], [200., 0., 0.]];
        let path = Trajectory::bezier_tumble([0.; 3], along, [0.; 3]).unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
        let (n, w) = ([0., 0., 3.], [200., 0., 0.]);
        let noise = 1e-9 * norm(n);
        assert!(noise > env.tol * norm(n));
        assert!(env.at_rest(noise, n, w, 1e-13) && env.at_rest(-noise, n, w, 1e-13));
        assert!(!env.at_rest(noise, n, w, 1e-6));
        assert!(!env.at_rest(1e-6 * norm(n), n, w, 1e-13));
        assert!(env.at_rest(0.5 * env.tol * norm(n), n, w, 1.));
    }

    // Every start of a cell whose edge ends beside the line, against Newton's
    // method run to its own end on the same equations.
    #[test]
    fn a_line_past_the_end_of_an_edge_meets_nothing_and_one_before_it_does() {
        let tool = crate::build::block([-1.; 3], [1.; 3]).unwrap();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [1., 0., 0.], [2., 1., 2.], [3., 1., 2.]],
            [1., -0.7, 0.4],
        )
        .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 32).unwrap();
        let mut met = [0; 2];
        for i in 0..env.edges.len() {
            let e = tool.edge(env.edges[i]);
            let EdgeCurve::Curve(c) = &e.curve else { continue };
            let [a, b] = e.t;
            let seed = Seed::local(&env, Edge(i)).unwrap();
            for (k, along) in [0.02, -0.02].into_iter().enumerate() {
                for t in [0.21, 0.5, 0.83] {
                    let m = path.at(t).unwrap();
                    let (p, d) = c.d1(b);
                    let p = m.point(add(p, scale(d, along * (b - a))));
                    let w = m.velocity(c.d1(b).0);
                    let Some(n) = normalised(cross(m.vector(d), w)) else { continue };
                    let line = Line::new(p, n).unwrap();
                    let start = [0.5 * (a + b), 0., t + 0.05];
                    if let Some(h) = env.solve(&seed, line, start) {
                        met[k] += (h.distance.abs() < 1e-9) as usize;
                    }
                }
            }
        }
        assert_eq!(met[0], 0);
        assert!(met[1] > 8, "{met:?}");
    }

    #[test]
    fn a_solve_settles_at_the_rounding_it_reads_through_and_no_sooner() {
        let goals = [1e-14, 1e-11];
        let run = |r: &[f64]| {
            let mut s = Settling::default();
            r.iter().position(|&x| s.done(x, goals))
        };
        assert_eq!(run(&[1e-3, 1e-7, 1e-15]), Some(2));
        // still closing in, then not
        assert_eq!(run(&[1e-3, 9e-12, 2e-12, 1.9e-12]), Some(3));
        // stalled, but nowhere near
        assert_eq!(run(&[1e-3, 1e-7, 1e-7, 1e-7]), None);
        // a first residual within the tolerance has settled nothing
        assert_eq!(run(&[9e-12]), None);
    }

    #[test]
    fn a_start_a_rounding_past_the_end_is_put_on_it() {
        assert_eq!(start_in([0., 1.], 1. + 1e-15), Some(1.));
        assert_eq!(start_in([0., 1.], -1e-15), Some(0.));
        assert_eq!(start_in([0., 1.], 0.3), Some(0.3));
        assert_eq!(start_in([0., 1.], 1.001), None);
        assert_eq!(start_in([0., 1.], f64::NAN), None);
    }
}
