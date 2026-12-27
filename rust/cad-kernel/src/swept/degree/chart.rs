//! Regular charts of the moving surfaces and transverse intersections.
//! Parameterise by orthogonal projection to a fixed tangent plane.
//! Solving back on the original generator keeps its (u,v,t) witness.
use super::*;

/// A local analytical chart. May end at a fold, trim or projection singularity.
pub struct Patch<'e, 'a> {
    env: &'e Envelope<'a>,
    base: Hit,
    frame: [V; 2],
}

/// Value and exact first partials of a regular chart.
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub hit: Hit,
    pub du: V,
    pub dv: V,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SeamKind {
    /// Two regular generators intersect at different times.
    Crossing,
    /// Smooth contact reaches the trim of its source face.
    Tangent,
    /// Two contacts agree along a smooth source edge.
    Smooth,
    /// A contact reaches the initial or final pose.
    Cap,
    /// An original edge at an endpoint, or a moving source vertex.
    Boundary,
}

/// Both parameter-space witnesses of one transverse intersection.
#[derive(Clone, Copy, Debug)]
pub struct Seam {
    pub kind: SeamKind,
    pub sides: [Hit; 2],
    pub point: V,
    pub tangent: V,
}

impl Seam {
    /// Where two visits meet, running along both of their sheets.
    pub(super) fn between(a: Hit, b: Hit, kind: SeamKind) -> Self {
        Self { kind, sides: [a, b], point: a.point, tangent: cross(a.normal, b.normal) }
    }
}

impl Patch<'_, '_> {
    /// Local coordinates in model units. Returns None outside the
    /// source domain, where the branch is hidden or if the lift fails.
    pub fn eval(&self, [u, v]: [f64; 2]) -> Result<Option<Sample>, KernelError> {
        let [x, y] = self.frame;
        let p = add(self.base.point, add(scale(x, u), scale(y, v)));
        let d = self.base.normal;
        let Some(hit) = self.env.lift(self.base, p, d) else {
            return Ok(None);
        };
        // Global clipping must also distinguish multiple contacts of
        // the same face at different times.
        if !self.env.section(p, d)?.iter().any(|q| {
            q.generator == hit.generator
                && norm(sub(q.point, hit.point)) < self.env.tol * 1000.
                && (q.args[2] - hit.args[2]).abs() < 1e-7
        }) {
            return Ok(None);
        }
        let partial = |axis| sub(axis, scale(d, dot(axis, hit.normal) / dot(d, hit.normal)));
        Ok(Some(Sample {
            hit,
            du: partial(x),
            dv: partial(y),
        }))
    }
}

impl<'a> Envelope<'a> {
    /// Make a surface chart around a regular boundary point of this sweep.
    pub fn patch(&self, base: Hit) -> Patch<'_, 'a> {
        let (x, y) = across(base.normal);
        Patch {
            env: self,
            base,
            frame: [x, y],
        }
    }

    pub(super) fn lift(&self, base: Hit, p: V, d: V) -> Option<Hit> {
        let seed = index::Seed::local(self, base.generator)?;
        let mut x = base.args;
        for k in 0..3 {
            x[k] = solve::start_in([seed.lo[k], seed.hi[k]], x[k])?;
        }
        let q = self.solve(&seed, Line::new(p, d)?, x)?;
        (dot(q.normal, d) > 1e-6 && dot(q.normal, base.normal) > 0.).then_some(q)
    }

    /// Find the visible intersection of two nearby regular sheets in
    /// the plane through 'p' perpendicular to their initial tangent.
    /// A failed correction, tangency or hidden intersection yields None.
    pub fn intersect(&self, sides: [Hit; 2], p: V) -> Result<Option<Seam>, KernelError> {
        self.intersect_in(sides, p, None)
    }

    pub(super) fn short_crossing(
        &self,
        sides: [Hit; 2],
        p: V,
        width: f64,
    ) -> Result<Option<Seam>, KernelError> {
        if norm(cross(sides[0].normal, sides[1].normal)) < 1e-6 {
            return Ok(self.plane_return(sides));
        }
        self.intersect_in(sides, p, Some(width))
    }

    // At the cap an incident line is already in the plane. Remove
    // that root from the signed height equation by integrating the
    // normal speed over the time interval. The average is affine in
    // the line parameter, even for a rotating frame. Use only on a
    // short bracket and verify both witnesses on the actual charts.
    fn plane_return(&self, mut sides: [Hit; 2]) -> Option<Seam> {
        use Generator::{Edge, End, Start};
        let k = usize::from(!matches!(sides[0].generator, Edge(_)));
        let edge = sides[k];
        let cap = sides[1 - k];
        let Edge(i) = edge.generator else { return None };
        let (Start(j) | End(j)) = cap.generator else {
            return None;
        };
        let f = self.tool.faces().get(j)?;
        let id = *self.edges.get(i)?;
        if !matches!(f.surface, Surface::Plane(_))
            || !self.tool.edge_uses(id).iter().any(|s| s.face.index() == j)
        {
            return None;
        }
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(c @ crate::geom::Curve::Line { .. }) = &e.curve else {
            return None;
        };
        let t = cap.args[2];
        let h = edge.args[2] - t;
        if !(1e-11..1e-4).contains(&(h.abs() / (self.span[1] - self.span[0]))) {
            return None;
        }
        let (p, d) = c.d1(edge.args[0]);
        let mut samples = [[0.; 2]; 5];
        for (i, s) in samples.iter_mut().enumerate() {
            let m = self.path.at(t + h * (i as f64 * 0.25)).ok()?;
            *s = [
                dot(cap.normal, m.velocity(p)),
                dot(cap.normal, m.vector(cross(Twist::body(m).omega, d))),
            ];
        }
        let root = |weights: [f64; 5]| {
            let avg = |k: usize| {
                samples
                    .iter()
                    .zip(weights)
                    .map(|(s, w)| w * s[k])
                    .sum::<f64>()
            };
            edge.args[0] - avg(0) / avg(1)
        };
        let coarse = root([1., 0., 4., 0., 1.]);
        let u = root([1., 4., 2., 4., 1.]);
        if !coarse.is_finite()
            || !(e.t[0]..=e.t[1]).contains(&u)
            || norm(d) * (u - coarse).abs() > self.tol * 100.
        {
            return None;
        }
        let p = c.d1(u).0;
        let end = self.path.at(t).ok()?;
        let point = self.path.at(t + h).ok()?.point(p);
        if dot(cap.normal, sub(point, end.point(p))).abs() > self.tol * 8. {
            return None;
        }
        sides[k].args[0] = u;
        for side in &mut sides {
            *side = self.lift(*side, point, side.normal)?;
            if norm(sub(side.point, point)) > self.tol * 8. {
                return None;
            }
        }
        let [a, b] = sides.map(|s| s.normal);
        let tangent = normalised(cross(a, b))?;
        let dir = add(a, b);
        let cut = self.probe(point, dir, tangent).ok()?;
        cut.iter()
            .any(|q| {
                q.distance.abs() < self.tol * 1000.
                    && dot(q.normal, dir) > 0.
                    && sides
                        .iter()
                        .any(|s| q.generator == s.generator && (q.args[2] - s.args[2]).abs() < 1e-7)
            })
            .then_some(Seam {
                kind: SeamKind::Crossing,
                sides,
                point,
                tangent,
            })
    }

    pub(super) fn witness(&self, s: &Seam, h: &Hit, relative: f64) -> Option<usize> {
        s.sides.iter().position(|q| {
            q.generator == h.generator
                && dot(q.normal, h.normal) > 0.999
                && (q.args[2] - h.args[2]).abs() < relative * (self.span[1] - self.span[0])
        })
    }

    // Handle only two distinct interior visits. At cap transitions,
    // nearly parallel tangents or a returning visit, keep the full
    // section. The two local jumps must both lead outwards and all
    // more distant components must cancel when traversed backwards.
    fn exterior_crossing(&self, s: &Seam, d: V, forward: &mut Forward) -> bool {
        let [a, b] = s.sides;
        let window = 0.001 * (self.span[1] - self.span[0]);
        if dot(a.normal, b.normal).abs() > 0.995
            || (a.args[2] - b.args[2]).abs() <= window
            || s.sides
                .iter()
                .any(|q| q.args[2] - self.span[0] <= window || self.span[1] - q.args[2] <= window)
        {
            return false;
        }
        let Ok(hits) = self.forward_events(s.point, d, forward) else {
            return false;
        };
        let radius = self.tol * 1000.;
        let mut mask = 0;
        let mut depth = 0;
        for h in hits.iter().rev() {
            if h.distance <= -radius {
                break;
            }
            if h.distance >= radius {
                depth += if dot(h.normal, d) > 0. { 1 } else { -1 };
                if depth < 0 {
                    return false;
                }
            } else {
                if depth != 0 || dot(h.normal, d) <= 0. {
                    return false;
                }
                let Some(k) = self.witness(s, h, 1e-7) else {
                    return false;
                };
                if mask & (1 << k) != 0 {
                    return false;
                }
                mask |= 1 << k;
            }
        }
        mask == 3
    }

    fn intersect_in(
        &self,
        sides: [Hit; 2],
        p: V,
        width: Option<f64>,
    ) -> Result<Option<Seam>, KernelError> {
        let Some(axis) = normalised(cross(sides[0].normal, sides[1].normal)) else {
            return Ok(None);
        };
        let Some(seam) = self.untrimmed_crossing(sides, p, axis) else {
            return Ok(None);
        };
        self.visible_crossing(seam, axis, width)
    }

    pub(super) fn visible_crossing(
        &self,
        seam: Seam,
        axis: V,
        width: Option<f64>,
    ) -> Result<Option<Seam>, KernelError> {
        let d = add(seam.sides[0].normal, seam.sides[1].normal);
        let seen = self.crossing_exposed(&seam, d, axis);
        // Where the sheets are nearly tangent a line can miss one of them
        // whichever way it leans. The motion itself still tells.
        if seen.is_err() {
            if self.engulfed(seam.point) {
                return Ok(None);
            }
            if self.clear_above(&seam) {
                return Ok(Some(seam));
            }
        }
        match seen {
            Ok(false) => Ok(None),
            Ok(true) if self.has_poles => {
                // A line on a swept pole can lose both crossings of an
                // occluder. Tilting along the seam may stay on that same
                // locus. Skew across it while keeping both signs positive
                // (TraceVisibility.skew). Require independent agreement.
                let [a, b] = seam.sides.map(|h| h.normal);
                let skew = add(d, scale(sub(a, b), 0.25 * (1. + dot(a, b))));
                Ok(self.crossing_exposed(&seam, skew, axis)?.then_some(seam))
            }
            Ok(true) => Ok(Some(seam)),
            Err(err) => match width {
                Some(w) => self.visible_join_in(seam, w),
                None => Err(err),
            },
        }
    }

    /// Whether a crossing lies on the outer boundary along one direction.
    pub(super) fn crossing_exposed(&self, seam: &Seam, d: V, axis: V) -> Result<bool, KernelError> {
        let on = |cut: &[Hit], dir| {
            cut.iter().any(|h| h.distance.abs() < self.tol * 1000. && dot(h.normal, dir) > 0.)
        };
        let mut forward = Forward::default();
        if self.exterior_crossing(seam, d, &mut forward) {
            return Ok(true);
        }
        // A line passes through both sides here. One that does not show
        // the two of them is not whole, however well it balances.
        let whole = |hits: &[Hit]| {
            seam.sides.iter().all(|s| {
                hits.iter()
                    .any(|h| h.generator == s.generator && h.distance.abs() < self.tol * 1000.)
            })
        };
        let tilts = [0., 0.27, -0.49].map(|k| add(d, scale(axis, k)));
        let mut first = None;
        for (i, dir) in tilts.into_iter().enumerate() {
            let pass = self.midpoints(seam.point, dir, (i == 0).then_some(&forward))?;
            if let Some(cut) = self.trim(&pass.hits, dir) {
                let on = on(&cut, dir);
                if on || whole(&pass.hits) {
                    return Ok(on);
                }
            }
            if i == 0 {
                first = Some(pass);
            }
        }
        // What one line shows cheaply is not searched for on another.
        let read = |hits: &[Hit], dir| {
            let cut = self.trim(hits, dir).filter(|_| whole(hits))?;
            Some(on(&cut, dir))
        };
        let mut left = vec![];
        for dir in tilts {
            let pass = self.through(seam.point, dir, &seam.sides, self.tol * 1000.)?;
            if let Some(on) = read(&pass.hits, dir) {
                return Ok(on);
            }
            left.push((pass, dir));
        }
        for (pass, dir) in left {
            if let Some(on) = read(&self.exhaust(pass, dir, &seam.sides), dir) {
                return Ok(on);
            }
        }
        Ok(on(&self.section_from(seam.point, d, first)?, d))
    }

    pub(super) fn untrimmed_crossing(&self, mut sides: [Hit; 2], p: V, axis: V) -> Option<Seam> {
        use Generator::{Edge, End, Start};
        // Two faces at one endpoint can only meet along their
        // inherited source boundary. They have no independent visit.
        let pair = sides.map(|q| q.generator);
        if matches!(pair, [Start(_), Start(_)] | [End(_), End(_)]) {
            return None;
        }
        let mut x = p;
        for _ in 0..14 {
            // Intersect the two tangent planes and the fixed section
            // plane. A new lift updates each of the two normals.
            let [a, b] = sides.map(|s| s.normal);
            let t = cross(a, b);
            let det = dot(t, axis);
            if det < 1e-6 {
                return None;
            }
            let delta = scale(
                add(
                    scale(cross(b, axis), dot(a, sub(sides[0].point, x))),
                    scale(cross(axis, a), dot(b, sub(sides[1].point, x))),
                ),
                1. / det,
            );
            x = add(x, delta);
            for side in &mut sides {
                let Some(q) = self.lift(*side, x, side.normal) else {
                    return None;
                };
                *side = q;
            }
            if sides.iter().all(|s| norm(sub(s.point, x)) < self.tol * 8.) {
                // At equal time the inverse motion is injective. A
                // coedge on its own cap, or the vertex common to two
                // edge charts, already has an inherited boundary.
                // Keep independent returns of the same pair.
                if (sides[0].args[2] - sides[1].args[2]).abs()
                    <= 1e-11 * (self.span[1] - self.span[0])
                {
                    match pair {
                        [Start(f) | End(f), Edge(e)] | [Edge(e), Start(f) | End(f)]
                            if self
                                .tool
                                .edge_uses(self.edges[e])
                                .iter()
                                .any(|s| s.face.index() == f) =>
                        {
                            return None;
                        }
                        [Edge(i), Edge(j)] if i != j => {
                            // Each curve holds the vertex only to the
                            // source uncertainty. Two that overshoot it
                            // cross again beside the inherited boundary.
                            let edges = [i, j].map(|k| self.tool.edge(self.edges[k]));
                            let reach = self.source_threshold();
                            if edges[0].v.iter().any(|v| {
                                edges.iter().zip(sides).all(|(edge, h)| {
                                    let EdgeCurve::Curve(c) = &edge.curve else {
                                        return false;
                                    };
                                    edge.v.iter().zip(edge.t).any(|(w, u)| {
                                        w == v
                                            && ((h.args[0] - u).abs()
                                                <= 1e-10 * (edge.t[1] - edge.t[0])
                                                || norm(sub(c.point(h.args[0]), c.point(u)))
                                                    <= reach)
                                    })
                                })
                            }) {
                                return None;
                            }
                        }
                        _ => {}
                    }
                }
                let [l, r] = sides.map(|s| s.normal);

                let tangent = cross(l, r);
                if dot(tangent, axis) < 1e-6 {
                    return None;
                }
                let seam = Seam {
                    kind: SeamKind::Crossing,
                    sides,
                    point: x,
                    tangent: unit(tangent),
                };
                return Some(seam);
            }
        }
        None
    }

    /// Continue by a signed distance along the current tangent, then
    /// correct in its normal plane. Reject an apparent branch jump.
    pub fn advance(&self, s: Seam, step: f64) -> Result<Option<Seam>, KernelError> {
        let p = add(s.point, scale(s.tangent, step));
        let [a, b] = s.sides;
        let next = match s.kind {
            SeamKind::Cap => self.cap_contact(a, p)?,
            SeamKind::Smooth => self.smooth([a, b], p)?,
            SeamKind::Tangent => self.join(a, b, p)?,
            SeamKind::Boundary => self.boundary([a, b], p)?,
            SeamKind::Crossing => self.intersect([a, b], p)?,
        };
        Ok(next.filter(|q| self.follows(s, q, p, step)))
    }

    // Whether a station found from p is the next of the same branch.
    fn follows(&self, s: Seam, q: &Seam, p: V, step: f64) -> bool {
        dot(q.tangent, s.tangent) > 0.8 && norm(sub(q.point, p)) <= step.abs() * 0.5 + self.tol * 16.
    }

    /// `advance` where it finds nothing exposed. The lines it looks along
    /// can lose a sheet where a trim is thinnest. This only solves for the
    /// next station, and whether a pose holds it is left to ask.
    pub(super) fn advance_unseen(&self, s: Seam, step: f64) -> Option<Seam> {
        let p = add(s.point, scale(s.tangent, step));
        let [a, b] = s.sides;
        let contact = |edge: Hit, face: usize, other| {
            let Generator::Edge(i) = edge.generator else { return None };
            self.restrict_contact(i, edge.args[0], edge.args[2], face, other, p).ok()?
        };
        let next = match (s.kind, a.generator, b.generator) {
            (SeamKind::Cap, ..) => self.cap_station(a, p).ok()?,
            (SeamKind::Boundary, ..) => self.untrimmed_boundary([a, b], p).ok()?,
            (SeamKind::Crossing, ..) => self.untrimmed_crossing([a, b], p, normalised(cross(a.normal, b.normal))?),
            (SeamKind::Tangent, _, Generator::Face(j)) => contact(a, j, None),
            (SeamKind::Smooth, Generator::Face(j), Generator::Face(k)) => {
                let through = self.path.at(a.args[2]).ok()?.inverse().point(p);
                let shared = self.tool.faces()[j].loops.iter().flatten().map(|c| c.edge);
                let shared = shared.filter(|&e| self.tool.edge_uses(e).iter().any(|u| u.face.index() == k));
                let near = shared.filter_map(|e| Some((e.index(), boundary::nearest(self.tool.edge(e), through)?)));
                let off = |q: V| norm(sub(q, p));
                near.filter_map(|(i, (u, _))| self.restrict_contact(i, u, a.args[2], j, Some(k), p).ok()?)
                    .min_by(|x, y| off(x.point).total_cmp(&off(y.point)))
            }
            _ => None,
        };
        next.filter(|q| {
            self.follows(s, q, p, step) && (q.kind == SeamKind::Crossing || !self.no_trim(q))
        })
    }
}

#[test]
fn near_cap_line_return() {
    // On y=z=1 rotate about Y and translate by (0,-t,t²).
    // Returning to z=1 requires x=(cos(t)-1+t²)/sin(t).
    // Evaluate the reference with a half-angle to avoid cancellation.
    let tool = crate::build::block([-1.; 3], [1.; 3]).unwrap();
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        std::array::from_fn(|i| [0., -(i as f64) / 3., [0., 0., 1. / 3., 1.][i]]),
        [0., 1., 0.],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
    let (i, e) = tool
        .edges()
        .iter()
        .enumerate()
        .find(|(_, e)| {
            e.v.iter().all(|&v| {
                let [_, y, z] = tool.vertex(v).point();
                y == 1. && z == 1.
            })
        })
        .unwrap();
    let (j, f) = tool
        .faces()
        .iter()
        .enumerate()
        .find(|(_, f)| f.surface.frame().o[2] == 1. && f.surface.frame().z[2].abs() == 1.)
        .unwrap();
    let [l, r] = e.t.map(|u| e.point(u, tool.vertices())[0]);
    for t in [2e-7_f64, 5e-8] {
        let x = (t * t - 2. * (t * 0.5).sin().powi(2)) / t.sin();
        let p = path.at(t).unwrap().point([x, 1., 1.]);
        let [a, b] = f.surface.inverse(p);
        let u = e.t[0] + (e.t[1] - e.t[0]) * (x + 1e-8 - l) / (r - l);
        let cap = Hit {
            generator: Generator::Start(j),
            args: [a, b, 0.],
            point: p,
            normal: [0., 0., 1.],
            distance: 0.,
        };
        let edge = Hit {
            generator: Generator::Edge(i),
            args: [u, 0., t],
            ..cap
        };
        let seam = env.plane_return([edge, cap]).unwrap();
        assert!(norm(sub(seam.point, p)) < 1e-12);
        assert!(env
            .plane_return([
                Hit {
                    args: [u, 0., 0.],
                    ..edge
                },
                cap
            ])
            .is_none());
    }
}
