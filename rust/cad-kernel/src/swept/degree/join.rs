//! At a change from an edge sweep to smooth contact on one of its
//! incident faces the two normals coincide. Use the source coedge,
//! restricting g to (edge parameter, time), to get a regular system.
use super::*;

/// The sine between two faces' normals under which they are one surface:
/// the edge between them sweeps nothing wider than this times the tool.
const FLAT: f64 = 1e-8;

impl Envelope<'_> {
    /// The visible tangent join of an edge sheet and an incident smooth
    /// contact sheet. The first witness is always the edge's.
    pub fn join(&self, edge: Hit, face: Hit, through: V) -> Result<Option<Seam>, KernelError> {
        self.join_in(edge, face, through, f64::INFINITY)
    }

    pub(super) fn join_in(
        &self,
        edge: Hit,
        face: Hit,
        through: V,
        width: f64,
    ) -> Result<Option<Seam>, KernelError> {
        let (Generator::Edge(i), Generator::Face(j)) = (edge.generator, face.generator) else {
            return Ok(None);
        };
        let Some(s) = self.restrict_contact(
            i,
            edge.args[0],
            mean(edge.args[2], face.args[2]),
            j,
            None,
            through,
        )?
        else {
            return Ok(None);
        };
        // Nor has a face's own seam an edge sheet, where it closes smoothly.
        if self.closes_smoothly(i, s.sides[0].args[0]) {
            return Ok(None);
        }
        // A smooth split has only one contact. Reuse exactly the
        // smooth-coedge test at this material station before asking
        // for an additional, extremely thin edge sheet.
        if let Some(other) = self
            .tool
            .edge_uses(self.edges[i])
            .iter()
            .find(|u| u.face.index() != j)
        {
            let [u, _, t] = s.sides[0].args;
            let k = Some(other.face.index());
            // Under a translation a station touches always or never, and
            // has no time to be solved for.
            let q = match self.coedge_contact(i, u, t, j, k, None)? {
                None => self.coedge_contact(i, u, t, j, k, Some(s.point))?,
                q => q,
            };
            if let Some(q) = q {
                // Where the faces are one smooth surface there is no edge
                // sheet at all, seen from there or not.
                let [m, n] = q.sides.map(|h| h.normal);
                let one = dot(m, n) > 0. && norm(cross(m, n)) <= FLAT;
                if norm(sub(q.point, s.point)) <= self.source_threshold()
                    && (one || self.visible_join_in(q, width)?.is_some())
                {
                    return Ok(None);
                }
            }
        }
        self.visible_join_in(s, width)
    }

    /// Whether both sides of an edge are one face, with one normal at `u`.
    fn closes_smoothly(&self, i: usize, u: f64) -> bool {
        let id = self.edges[i];
        let [a, b] = self.tool.edge_uses(id) else { return false };
        if a.face != b.face {
            return false;
        }
        let f = self.tool.face(a.face);
        let [m, n] = [a, b].map(|s| {
            let uv = f.loops[s.lp][s.at].pcurve.at(u, self.tool.edge(id), &f.surface, self.tool.vertices());
            let (_, du, dv) = f.surface.d1(uv);
            normalised(cross(du, dv)).unwrap_or([0.; 3])
        });
        dot(m, n) > 0. && norm(cross(m, n)) <= FLAT
    }

    /// Continue smooth contact across the coedge of two adjacent faces.
    /// The contact equation restricted to that edge is regular even
    /// when the two incident normal fields coincide along the join.
    pub fn smooth(&self, [a, b]: [Hit; 2], through: V) -> Result<Option<Seam>, KernelError> {
        let (Generator::Face(j), Generator::Face(k)) = (a.generator, b.generator) else {
            return Ok(None);
        };
        let Some(f) = self.tool.faces().get(j) else {
            return Ok(None);
        };
        if j == k {
            return Ok(None);
        }
        let t = mean(a.args[2], b.args[2]);
        let mut best = None;
        let mut distance = f64::INFINITY;
        for c in f.loops.iter().flatten() {
            let e = self.tool.edge(c.edge);
            if !self
                .tool
                .edge_uses(c.edge)
                .iter()
                .any(|s| s.face.index() == k)
            {
                continue;
            }

            let q = self.path.at(t)?.inverse().point(through);
            let Some((u, _)) = boundary::nearest(e, q) else {
                continue;
            };
            if let Some(s) = self.restrict_contact(c.edge.index(), u, t, j, Some(k), through)? {
                let Some(s) = self.visible_join(s)? else {
                    continue;
                };
                let d = norm(sub(s.point, through));
                if d < distance {
                    best = Some(s);
                    distance = d
                }
            }
        }
        Ok(best)
    }

    pub(super) fn restrict_contact(
        &self,
        i: usize,
        u: f64,
        t: f64,
        j: usize,
        other: Option<usize>,
        through: V,
    ) -> Result<Option<Seam>, KernelError> {
        self.coedge_contact(i, u, t, j, other, Some(through))
    }

    // Without a spatial section, keep u fixed and solve for time.
    // This chart can pass through a stationary contact time.
    pub(super) fn coedge_contact(
        &self,
        i: usize,
        u: f64,
        t: f64,
        j: usize,
        other: Option<usize>,
        through: Option<V>,
    ) -> Result<Option<Seam>, KernelError> {
        // An edge in a surface the motion keeps has no sheet to end one at.
        if self.lying[0][i] {
            return Ok(None);
        }
        self.section_contact(i, [u, t], j, other, through, None)
    }

    // Use one common spatial section when comparing the two incident
    // contact curves. Their own tangent planes need not coincide.
    pub(super) fn section_contact(
        &self,
        i: usize,
        [mut u, mut t]: [f64; 2],
        j: usize,
        other: Option<usize>,
        through: Option<V>,
        section: Option<V>,
    ) -> Result<Option<Seam>, KernelError> {
        let Some(&id) = self.edges.get(i) else {
            return Ok(None);
        };
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(c) = &e.curve else {
            return Ok(None);
        };
        let Some(side) = self.tool.edge_uses(id).iter().find(|s| s.face.index() == j) else {
            return Ok(None);
        };
        let f = self.tool.face(side.face);
        let pc = &f.loops[side.lp][side.at].pcurve;

        let mut axis = section;
        for _ in 0..16 {
            if !(e.t[0]..=e.t[1]).contains(&u) || !self.during(t) {
                return Ok(None);
            }
            let m = self.path.at(t)?;
            let [a, b] = pc.at(u, e, &f.surface, self.tool.vertices());
            let [da, db] = pc.derivative(u, e, &f.surface, self.tool.vertices());
            let Some((p, fu, fv, w, [ga, gb, gt])) = self.contact(j, [a, b, t], m) else {
                return Ok(None);
            };
            let n = cross(fu, fv);
            let g = dot(n, w);
            let gu = ga * da + gb * db;
            let (q, qu) = c.d1(u);
            let x = m.point(q);
            let xu = m.vector(qu);
            let xt = m.vector(Twist::body(m).velocity(q));
            let Some(tangent) = normalised(sub(scale(xu, gt), scale(xt, gu))) else {
                return Ok(None);
            };
            let d = *axis.get_or_insert(tangent);
            let (h, hu, ht) = match through {
                Some(q) => (dot(sub(x, q), d), dot(xu, d), dot(xt, d)),
                None => (0., 1., 0.),
            };
            let det = hu * gt - ht * gu;
            if !det.is_finite() || det == 0. {
                return Ok(None);
            }
            let du = (h * gt - g * ht) / det;
            let dt = (g * hu - h * gu) / det;
            // Near short spline spans a smooth join is held to a wider
            // step, under the same angular check.
            let step = du.abs() * norm(xu) + dt.abs() * norm(xt);
            let small_step = (other.is_some() || section.is_some())
                && g.abs() < 1e-10 * norm(n) * norm(w)
                && step < crate::geom::tolerance(self.size) * 0.01;
            if h.abs() < self.tol && (self.at_rest(g, n, w, step) || small_step) {
                let normal = scale(unit(m.vector(n)), if f.reversed { -1. } else { 1. });
                let gap = norm(sub(p, q));
                if gap > self.threshold(id) {
                    return Ok(None);
                }
                let mut sides = [
                    Hit {
                        generator: Generator::Edge(i),
                        args: [u, 0., t],
                        normal,
                        point: x,
                        distance: 0.,
                    },
                    Hit {
                        generator: Generator::Face(j),
                        args: [a, b, t],
                        normal,
                        point: m.point(p),
                        distance: 0.,
                    },
                ];
                let kind = if let Some(k) = other {
                    let Some(side) = self.tool.edge_uses(id).iter().find(|s| s.face.index() == k)
                    else {
                        return Ok(None);
                    };
                    let f = self.tool.face(side.face);
                    let [l, r] =
                        f.loops[side.lp][side.at]
                            .pcurve
                            .at(u, e, &f.surface, self.tool.vertices());
                    let (p, du, dv) = f.surface.d1([l, r]);
                    let Some(n) = normalised(cross(du, dv)) else {
                        return Ok(None);
                    };
                    let w = Twist::body(m).velocity(p);
                    let second = scale(m.vector(n), if f.reversed { -1. } else { 1. });
                    if norm(sub(p, q)) > self.threshold(id) {
                        return Ok(None);
                    }
                    sides[0] = sides[1];
                    sides[1] = Hit {
                        generator: Generator::Face(k),
                        args: [l, r, t],
                        normal: second,
                        point: m.point(p),
                        distance: 0.,
                    };
                    if (norm(sub(second, normal)) > 1e-6 || dot(n, w).abs() > 1e-6 * norm(w))
                        && self.supported_contact(id, x, sides).is_none()
                    {
                        return Ok(None);
                    }
                    SeamKind::Smooth
                } else {
                    SeamKind::Tangent
                };
                return Ok(Some(Seam {
                    kind,
                    sides,
                    point: x,
                    tangent,
                }));
            }
            u = solve::unwrap_edge(e, u - du);
            t -= dt;
        }
        Ok(None)
    }

    /// Smooth contact at the start or end of a sweep. Fix time and
    /// continue the zero of the contact function in the source face.
    pub fn cap_contact(&self, cap: Hit, through: V) -> Result<Option<Seam>, KernelError> {
        let Some(s) = self.cap_station(cap, through)? else {
            return Ok(None);
        };
        self.visible_join(s)
    }
    pub(super) fn cap_station(&self, cap: Hit, through: V) -> Result<Option<Seam>, KernelError> {
        let (j, t) = match cap.generator {
            Generator::Start(i) => (i, self.span[0]),
            Generator::End(i) => (i, self.span[1]),
            _ => return Ok(None),
        };
        let Some(f) = self.tool.faces().get(j) else {
            return Ok(None);
        };
        let m = self.path.at(t)?;
        let dom = &self.domains[j];
        let start = |x: V| {
            let within = |k: usize| solve::start_in([dom.lo[k], dom.hi[k]], x[k]);
            Some([within(0)?, within(1)?])
        };
        // A step along the contact goes over the cut of a face that closes on
        // itself, and starts on the other side of it.
        let round = || {
            let mut x = cap.args;
            self.unwrap_face(j, &mut x);
            start(x)
        };
        let Some([mut u, mut v]) = start(cap.args).or_else(round) else {
            return Ok(None);
        };
        let mut axis = None;
        for _ in 0..16 {
            if !(dom.lo[0]..=dom.hi[0]).contains(&u) || !(dom.lo[1]..=dom.hi[1]).contains(&v) {
                return Ok(None);
            }
            let Some((p, fu, fv, w, [gu, gv, _])) = self.contact(j, [u, v, t], m) else {
                return Ok(None);
            };
            let n = cross(fu, fv);
            let g = dot(n, w);
            let x = m.point(p);
            let Some(tangent) = normalised(m.vector(sub(scale(fu, gv), scale(fv, gu)))) else {
                return Ok(None);
            };
            let d = *axis.get_or_insert(tangent);
            let h = dot(sub(x, through), d);
            let hu = dot(m.vector(fu), d);
            let hv = dot(m.vector(fv), d);
            let det = hu * gv - hv * gu;
            if !det.is_finite() || det == 0. {
                return Ok(None);
            }
            let du = (h * gv - g * hv) / det;
            let dv = (g * hu - h * gu) / det;
            let step = du.abs() * norm(fu) + dv.abs() * norm(fv);
            if h.abs() < self.tol && self.at_rest(g, n, w, step) {
                if !dom.contains(self.tool, j, [u, v]) {
                    return Ok(None);
                }
                let normal = scale(unit(m.vector(n)), if f.reversed { -1. } else { 1. });
                let a = Hit {
                    generator: cap.generator,
                    normal,
                    args: [u, v, t],
                    point: x,
                    distance: 0.,
                };
                let b = Hit {
                    generator: Generator::Face(j),
                    ..a
                };
                return Ok(Some(Seam {
                    kind: SeamKind::Cap,
                    sides: [a, b],
                    point: x,
                    tangent,
                }));
            }
            u -= du;
            v -= dv;
            let mut args = [u, v, t];
            self.unwrap_face(j, &mut args);
            [u, v, _] = args;
        }
        Ok(None)
    }
}

impl Envelope<'_> {
    /// First completed circuit of a regular contact on a closed
    /// source edge. A winding brackets a return. Correct in the
    /// section through the start and verify both source visits.
    /// Keep `path[..n]` and append `path[0]` for a single closed trace.
    ///
    /// A contact that winds on no closed edge of the source is closed too
    /// where it comes back through its own first station: a ball's, or two
    /// sheets' crossing that meets no third.
    pub fn circuit_end(&self, path: &[Seam]) -> Option<usize> {
        self.edge_circuit(path).or_else(|| self.free_circuit(path))
    }

    /// The first station past which `path` goes through its own start again.
    fn free_circuit(&self, path: &[Seam]) -> Option<usize> {
        let &first = path.first()?;
        let labels = |s: &Seam| s.sides.map(|h| h.generator);
        if path.iter().any(|s| s.kind != first.kind || labels(s) != labels(&first)) {
            return None;
        }
        // Behind the start at one station and past it at the next, both
        // within a chord of it: solve there.
        let ahead = |s: &Seam| dot(sub(s.point, first.point), first.tangent);
        let far = |s: &Seam| norm(sub(s.point, first.point));
        for (k, pair) in path.windows(2).enumerate().skip(1) {
            let (a, b) = (pair[0], pair[1]);
            let chord = norm(sub(b.point, a.point));
            let turn = ahead(&path[1]);
            if ahead(&a) * turn > 0. || ahead(&b) * turn < 0. || far(&a).max(far(&b)) > 1.1 * chord {
                continue;
            }
            let seed = if far(&a) < far(&b) { a } else { b };
            if self.comes_back(seed, first) {
                let drop = usize::from(far(&a) <= self.tol * 20.);
                return Some(k + 1 - drop);
            }
        }
        None
    }

    /// Whether the contact through `seed`, solved in the section through
    /// `first`, is `first` itself, taken the same way and at its time.
    pub(super) fn comes_back(&self, seed: Seam, first: Seam) -> bool {
        use SeamKind::{Boundary, Cap, Crossing, Smooth, Tangent};
        let solved = match first.kind {
            Tangent => self.join(seed.sides[0], seed.sides[1], first.point),
            Smooth => self.smooth(seed.sides, first.point),
            Boundary => self.boundary(seed.sides, first.point),
            Cap => self.cap_contact(seed.sides[0], first.point),
            Crossing => self.intersect(seed.sides, first.point),
        };
        let Ok(Some(mut back)) = solved else { return false };
        if back.sides[0].generator != first.sides[0].generator {
            back.sides.swap(0, 1);
        }
        // Two sheets place the point they cross at the less sharply the
        // nearer they are to one another there.
        let [a, b] = first.sides.map(|h| h.normal);
        let sharp = if first.kind == Crossing { norm(cross(a, b)).clamp(1e-4, 1.) } else { 1. };
        let room = self.tol * 20. / sharp;
        back.sides.map(|h| h.generator) == first.sides.map(|h| h.generator)
            && norm(sub(back.point, first.point)) <= room
            && dot(back.tangent, first.tangent) >= 0.999999
            && back.sides.iter().zip(first.sides).all(|(h, q)| {
                lag(h.args[2], q.args[2]).abs() <= 1e-9 * (self.span[1] - self.span[0])
                    && norm(sub(h.point, q.point)) <= room
            })
    }

    fn edge_circuit(&self, path: &[Seam]) -> Option<usize> {
        let &first = path.first()?;
        use Generator::{Edge, End, Face, Start};
        use SeamKind::{Boundary, Smooth, Tangent};
        let id = match (first.kind, first.sides.map(|h| h.generator)) {
            (Tangent, [Edge(i), _]) => *self.edges.get(i)?,
            (Smooth, [Face(i), Face(j)]) | (Boundary, [Start(i), Start(j)] | [End(i), End(j)])
                if i != j =>
            {
                // A smooth split and a cap rim also wind on a material
                // coedge. Select a unique closed edge by source identity.
                let mut candidates = self
                    .tool
                    .faces()
                    .get(i)?
                    .loops
                    .iter()
                    .flatten()
                    .filter(|c| {
                        self.tool.edge(c.edge).closed() && self.material_coedge(c.edge, j).is_some()
                    });
                let id = candidates.next()?.edge;
                if candidates.next().is_some() {
                    return None;
                }
                id
            }
            _ => return None,
        };
        let e = self.tool.edge(id);
        if !e.closed() {
            return None;
        }
        let parameter = |s: Seam| {
            if first.kind == Tangent {
                return Some(s.sides[0].args[0]);
            }
            let p = self.pose(s.sides[0].args[2])?.inverse().point(s.point);
            let (u, d) = boundary::nearest(e, p)?;
            (d <= self.threshold(id)).then_some(u)
        };
        let mut prev = parameter(first)?;
        let period = e.t[1] - e.t[0];
        let mut winding = 0.;
        for (k, pair) in path.windows(2).enumerate() {
            let (a, b) = (pair[0], pair[1]);
            if b.kind != first.kind
                || b.sides.map(|h| h.generator) != first.sides.map(|h| h.generator)
            {
                return None;
            }
            let next = parameter(b)?;
            let step = (next - prev) / period;
            prev = next;
            let d = step - step.round();
            if d.abs() > 0.25 || winding * d < 0. {
                return None;
            }
            winding += d;
            if winding.abs() < 1. - 1e-12 {
                continue;
            }
            let [before, after] = [a, b].map(|s| norm(sub(s.point, first.point)));
            // Once round the edge can be at another time, and a solve from
            // there may find the start from any distance.
            let near = before.max(after) <= 1.1 * norm(sub(b.point, a.point));
            let seed = if before < after { a } else { b };
            if !near || !self.comes_back(seed, first) {
                return None;
            }
            let drop = usize::from(before <= self.tol * 20.);
            return Some(k + 1 - drop);
        }
        None
    }
}

#[test]
fn trace_at_constant_contact_time() {
    let tool = crate::build::block([-1.; 3], [1.; 3]).unwrap();
    // The top face translates by (0,t,-(t-1/2)^2). Its contact
    // covers an entire source edge at exactly one time.
    let z = [-0.25, 1. / 12., 1. / 12., -0.25];
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        std::array::from_fn(|i| [0., i as f64 / 3., z[i]]),
        [0.; 3],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
    let id = tool
        .edge_ids()
        .find(|&i| {
            tool.edge(i)
                .v
                .iter()
                .all(|&v| tool.vertex(v).p[1..] == [1., 1.])
        })
        .unwrap();
    let face = tool
        .edge_uses(id)
        .iter()
        .find(|s| tool.face(s.face).surface.frame().z[2].abs() > 0.99)
        .unwrap()
        .face;
    let e = tool.edge(id);
    for t in [0.2, 0.7] {
        for a in [0.01, 0.25, 0.5, 0.75, 0.99] {
            let u = e.t[0] + a * (e.t[1] - e.t[0]);
            let s = env
                .coedge_contact(id.index(), u, t, face.index(), None, None)
                .unwrap()
                .unwrap();
            let expected = path.at(0.5).unwrap().point(e.point(u, tool.vertices()));
            assert!((s.sides[0].args[2] - 0.5).abs() < 1e-10);
            assert!(norm(sub(s.point, expected)) < 1e-9);
            assert!(s.tangent[0].abs() > 0.999999);
        }
    }
}

#[test]
fn cap_circuit_requires_a_complete_material_winding() {
    let tool = crate::build::cone([0.; 3], [0., 0., 1.], 1., 2., 2.).unwrap();
    let path =
        Trajectory::bezier_tumble([0.; 3], [0., 1., 2., 3.].map(|t| [0., 0., t]), [0.; 3]).unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
    let first = env
        .cap_seeds(&[])
        .into_iter()
        .find(|s| {
            matches!(
                s.sides.map(|h| h.generator),
                [Generator::Start(_), Generator::Start(_)]
            )
        })
        .unwrap();
    for sign in [-1., 1.] {
        let mut trace = vec![first];
        for k in 1..=18 {
            let (sn, cs) = (sign * k as f64 * std::f64::consts::TAU / 16.5).sin_cos();
            let [x, y, z] = first.point;
            trace.push(
                env.boundary(first.sides, [x * cs - y * sn, x * sn + y * cs, z])
                    .unwrap()
                    .unwrap(),
            );
        }
        assert!(env.circuit_end(&trace[..17]).is_none());
        assert_eq!(env.circuit_end(&trace), Some(17));
        let mut backtrack = trace[..12].to_vec();
        backtrack.extend(trace[..11].iter().rev().copied());
        assert!(env.circuit_end(&backtrack).is_none());
    }
}

// Normal support of a common source edge. See lean/ContactSupport.lean.
// The two restricted contact equations can vanish at slightly different
// times on fitted incident faces. Only the normal component of inverse
// motion changes the height over the tangent plane to first order.
impl Envelope<'_> {
    fn supported_contact(&self, id: crate::topo::EdgeId, point: V, sides: [Hit; 2]) -> Option<()> {
        self.support_bracket(self.allowed(id), point, sides, self.support_loss(id, point, sides)?)
    }

    /// The same for a point where neither side is at rest itself: a junction solved on a third
    /// face. Each side's own contact is bracketed there.
    pub(super) fn supported_by_both(
        &self,
        id: crate::topo::EdgeId,
        point: V,
        [a, mut b]: [Hit; 2],
    ) -> Option<()> {
        b.args[2] = a.args[2];
        let loss = self.support_loss(id, point, [a, b])?;
        let budget = self.allowed(id);
        self.support_bracket(budget, point, [a, b], loss)?;
        self.support_bracket(budget, point, [b, a], loss)
    }

    // The height the two tangent planes of a fitted edge can lose of
    // each other at a common time, if within the source's allowance.
    fn support_loss(&self, id: crate::topo::EdgeId, point: V, sides: [Hit; 2]) -> Option<f64> {
        use crate::topo::Pcurve;
        let budget = self.allowed(id);
        let [a, b] = sides;
        if budget <= 0.
            || a.args[2] != b.args[2]
            || !matches!(
                self.tool.edge(id).curve,
                EdgeCurve::Curve(crate::geom::Curve::BSpline(_))
            )
            || !sides.iter().any(|h| {
                matches!(h.generator, Generator::Face(i) if self.material_coedge(id, i)
                    .is_some_and(|c| matches!(c.pcurve, Pcurve::Inverse {..})))
            })
        {
            return None;
        }
        let gap = norm(sub(a.point, b.point))
            .max(norm(sub(a.point, point)))
            .max(norm(sub(b.point, point)));
        let tilt = norm(sub(a.normal, b.normal));
        let loss = gap + 0.5 * self.size * tilt * tilt;
        (loss < budget).then_some(loss)
    }

    fn support_bracket(&self, budget: f64, point: V, sides: [Hit; 2], loss: f64) -> Option<()> {
        use crate::util::interval::Interval;
        let b = sides[1];
        let t = b.args[2];
        let inv = self.pose(t)?.inverse();
        let v = inv.velocity(point);
        let speed = sides.map(|h| dot(inv.vector(h.normal), v).abs());
        // Bracket the opposite contact at its own fixed material point.
        // A Newton prediction is only a search interval. Require an actual
        // sign change, rejecting stationary or distant alternatives.
        let p = inv.point(b.point);
        let n = inv.vector(b.normal);
        let value = |r| Some(dot(n, Twist::body(self.pose(r)?).velocity(p)));
        let g = value(t)?;
        if g == 0. {
            return Some(());
        }
        let derivative = dot(n, self.path.body_velocity_rate(t, p)?);
        let r = t - 2. * g / derivative;
        if !self.during(r) || !(value(r)? * g <= 0.) {
            return None;
        }
        let dt = (t - r).abs();
        let interval = Interval::new(t.min(r), t.max(r)).ok()?;
        let acc = self
            .path
            .inverse_point_acceleration_bound(point, interval)
            .ok()?;
        let bend = 0.5 * acc * dt * dt;
        let drift = norm(v) * dt + bend;
        (drift * drift <= self.size * budget && loss + dt * speed[0].max(speed[1]) + bend <= budget)
            .then_some(())
    }
}

#[test]
fn second_contact_must_be_local_and_fit_the_remaining_support_budget() {
    let tool = crate::build::block([-1.; 3], [1.; 3]).unwrap();
    // Motion (t-t², t, 0). The two normal velocities vanish at
    // 1/2 and (1+tilt)/2. The drift along Y is first order in tilt.
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        std::array::from_fn(|i| {
            [
                if matches!(i, 1 | 2) { 1. / 3. } else { 0. },
                i as f64 / 3.,
                0.,
            ]
        }),
        [0.; 3],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 8)
        .unwrap()
        .with_source_uncertainty(5e-7)
        .unwrap();
    let point = path.at(0.5).unwrap().point([0.; 3]);
    let hit = |tilt| Hit {
        point,
        args: [0., 0., 0.5],
        normal: unit([1., tilt, 0.]),
        generator: Generator::Face(0),
        distance: 0.,
    };
    for tilt in [-2e-6, 2e-6] {
        let pair = [hit(0.), hit(tilt)];
        assert!(env.support_bracket(5e-7, point, pair, 1e-9).is_some());
        assert!(env.support_bracket(5e-7, point, pair, 5e-7 - 1e-13).is_none());
        // A real sharp, straight edge is ineligible regardless of drift.
        assert!(env.supported_contact(env.edges[0], point, pair).is_none());
    }
    assert!(env
        .support_bracket(5e-7, point, [hit(0.), hit(0.1)], 0.)
        .is_none());
    let stationary = Hit {
        normal: [0., 1., 0.],
        ..hit(0.)
    };
    assert!(env
        .support_bracket(5e-7, point, [hit(0.), stationary], 0.)
        .is_none());
}
