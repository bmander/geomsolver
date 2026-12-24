use super::*;
use index::Seed;
use Generator::*;

pub(super) fn derivatives(s: &Surface, [u, v]: Uv) -> Option<[V; 6]> {
    if let Surface::BSpline(_, net) = s {
        return Some(net.d2(u, v));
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
}

// Whether a step of Newton's method from `prior` to `x` contracts on the
// root `h` fast enough that it goes on to it and to no other. An error cut
// to a tenth puts any root nearby at eight times the distance. See
// lean/NewtonBasin.lean.
fn settles(seed: &Seed, h: &Hit, prior: V, x: V) -> bool {
    let error = |x: V| {
        (0..3).fold(0f64, |m, k| {
            let size = seed.hi[k] - seed.lo[k];
            let d = (x[k] - h.args[k]).abs();
            m.max(if size > 0. { d / size } else { 0. })
        })
    };
    h.generator == seed.g && {
        let now = error(x);
        now < 0.05 && now <= 0.1 * error(prior)
    }
}

/// How far across a cell its corner starts lie.
const CORNERS: [f64; 2] = [0.08, 0.92];
pub(super) fn corner(lo: f64, hi: f64, side: usize) -> f64 {
    lo + (hi - lo) * CORNERS[side]
}

impl Envelope<'_> {
    /// Newton's method from each corner of a cell, in order. `f` adds a
    /// root to those found.
    pub(super) fn solve_corners(
        &self,
        s: &Seed,
        line: Line,
        found: &mut Vec<Hit>,
        f: impl Fn(&mut Vec<Hit>, Hit),
    ) {
        let sources = self.index.corners(s);
        let poses = self.corner_poses(s);
        for i in 0..8 {
            if (0..3).any(|k| s.lo[k] == s.hi[k] && i & (1 << k) != 0) {
                continue;
            }
            let x = [0, 1, 2].map(|k| corner(s.lo[k], s.hi[k], i >> k & 1));
            let known = poses.map(|poses| Known {
                pose: &poses[i >> 2],
                source: sources.get(i & 3),
            });
            if let Some(h) = self.solve_from(s, line, x, known, found) {
                f(found, h)
            }
        }
    }
    /// The same from the centres of 64 parts of a cell. The roots found
    /// may repeat.
    pub(super) fn solve_parts(&self, s: &Seed, line: Line, known: &[Hit]) -> Vec<Hit> {
        const N: usize = 4;
        let mut found = known.to_vec();
        let at = |k: usize, i: usize| {
            s.lo[k] + (s.hi[k] - s.lo[k]) * (i as f64 + 0.5) / N as f64
        };
        let last = [0, 1, 2].map(|k| if s.hi[k] == s.lo[k] { 1 } else { N });
        // The poses and sources are shared among the starts.
        let poses = (0..last[2])
            .map(|i| self.pose(at(2, i)))
            .collect::<Option<Vec<_>>>();
        let Some(poses) = poses else {
            return vec![];
        };
        let mut sources = Vec::with_capacity(N * N);
        for j in 0..last[1] {
            for i in 0..last[0] {
                sources.push(self.source(s.g, [at(0, i), at(1, j)]));
            }
        }
        for (t, pose) in poses.iter().enumerate() {
            for (i, source) in sources.iter().enumerate() {
                let x = [at(0, i % last[0]), at(1, i / last[0]), at(2, t)];
                let known = Known {
                    pose,
                    source: source.as_ref(),
                };
                found.extend(self.solve_from(s, line, x, Some(known), &found));
            }
        }
        found.split_off(known.len())
    }
    fn source(&self, g: Generator, uv: Uv) -> Option<Source> {
        match g {
            Face(i) => derivatives(&self.tool.faces()[i].surface, uv).map(Source::Patch),
            Edge(i) => match &self.tool.edge(self.edges[i]).curve {
                EdgeCurve::Curve(c) => {
                    let (p, a) = c.d1(uv[0]);
                    Some(Source::Curve(p, a))
                }
                _ => None,
            },
            _ => None,
        }
    }
    fn corner_poses(&self, s: &Seed) -> Option<&[Motion; 2]> {
        let [a, b] = self.span;
        let n = self.corners.len();
        let mid = 0.5 * (s.lo[2] + s.hi[2]);
        let (lo, poses) = self.corners.get(((mid - a) / (b - a) * n as f64) as usize)?;
        (*lo == [s.lo[2], s.hi[2]]).then_some(poses)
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

    pub(super) fn solve(&self, seed: &Seed, line: Line, x: V) -> Option<Hit> {
        self.solve_from(seed, line, x, None, &[])
    }

    /// `solve`, with what it would evaluate at `x` if already known. None
    /// also where it closes in on one of the roots `found` on this line,
    /// which would only be found again.
    pub(super) fn solve_from(
        &self,
        seed: &Seed,
        line: Line,
        mut x: V,
        mut known: Option<Known>,
        found: &[Hit],
    ) -> Option<Hit> {
        let size = sub(seed.hi, seed.lo);
        // Only the first Newton iterate can use the exact midpoint.
        // Local continuation seeds carry no entry in either table.
        let mut center = if seed.center != usize::MAX && x == scale(add(seed.lo, seed.hi), 0.5) {
            seed.center
        } else {
            usize::MAX
        };
        for _ in 0..22 {
            let [u, v, t] = x;
            let known = known.take();
            let m = match known {
                Some(Known { pose, .. }) => *pose,
                None => self.pose(t)?,
            };
            let edge = matches!(seed.g, Edge(_) | Knot(..));
            let source = known.and_then(|k| k.source);
            let (p, a, b, w, grad) = match (seed.g, source) {
                (Face(_), Some(Source::Patch(jet))) => self.contact_at(*jet, t, m)?,
                (Edge(_) | Knot(..), Some(&Source::Curve(p, a))) => {
                    (p, a, Twist::body(m).velocity(p), [0.; 3], [0.; 3])
                }
                _ => match seed.g {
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
            if residual[0].abs() + residual[1].abs() < self.tol
                && residual[2].abs() < self.tol * norm(n)
            {
                let normal = match seed.g {
                    Edge(i) => {
                        let [l, r] = self.edge_flow(i, u, Twist::body(m), p)?;
                        if (l > 0.) == (r > 0.) {
                            return None;
                        }
                        if let Some(j) = self.twins[i] {
                            let [a, b] = self.edge_flow(j, u, Twist::body(m), p)?;
                            if (a > 0.) != (b > 0.) && (a > 0.) != (l > 0.) {
                                return None;
                            }
                        }
                        scale(n, if l > 0. { 1. } else { -1. })
                    }
                    Knot(i, k, bits) => {
                        let f = &self.tool.faces()[i];
                        let c = f64::from_bits(bits);
                        let uv = |z| if k == 0 { [z, u] } else { [u, z] };
                        if !self.domains[i].contains(self.tool, i, uv(c)) {
                            return None;
                        }
                        let left = dot(f.surface.normal(uv(c.next_down()))?, b);
                        let right = dot(f.surface.normal(uv(c.next_up()))?, b);
                        if (left > 0.) == (right > 0.) {
                            return None;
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
                                return None;
                            }
                        }
                        if !self.domains[i].contains(self.tool, i, [u, v]) {
                            return None;
                        }
                        if matches!(seed.g, Face(_)) {
                            let fold = theta::scaled_theta(a, b, n, w, grad, out);
                            if fold == 0. {
                                return None;
                            }
                            scale(normal, fold.signum())
                        } else {
                            let speed = dot(normal, Twist::body(m).velocity(p));
                            if matches!(seed.g, Start(_)) == (speed > 0.) {
                                return None;
                            }
                            normal
                        }
                    }
                };
                return Some(Hit {
                    generator: seed.g,
                    point,
                    args: x,
                    distance: dot(diff, line.dir),
                    normal: normalised(m.vector(normal))?,
                });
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
            x[2] = x[2].clamp(self.span[0], self.span[1]);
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
            if x == prior || found.iter().any(|h| settles(seed, h, prior, x)) {
                return None;
            }
        }
        None
    }
}
