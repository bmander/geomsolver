//! A returning two-face contact can terminate at a one-sided
//! fold even if all four endpoint visits are regular. See
//! lean/EdgeTransition.lean. This is a tolerance-based continuation
//! test on isolated ends, not a completeness test for a contact set.
use super::*;
use crate::topo::EdgeId;
use Generator::Face;
use SeamKind::{Crossing, Smooth};

#[path = "knot_fold.rs"]
mod knot_fold;

/// Steps from the end of a smooth trim to its fold. The trim can turn right
/// round on the way.
const STEPS: usize = 32;

struct Transition {
    smooth: Vec<Seam>,
    crossing: Vec<Seam>,
}

// At a clipped station a stationary normal must actually exist in
// the incident normal cone. Small speed by itself is insufficient.
fn brackets_contact(a: f64, b: f64) -> bool {
    a.is_finite() && b.is_finite() && ((a <= 0. && b >= 0.) || (a >= 0. && b <= 0.))
}

impl Envelope<'_> {
    // Walk the restricted contact equation in material arclength
    // order. Projected world distance need not be monotone here.
    pub(super) fn fold_limit(
        &self,
        id: EdgeId,
        start: f64,
        a: Seam,
        dir: V,
        reach: f64,
        opposite: bool,
    ) -> Option<Vec<Seam>> {
        let [Face(i), Face(j)] = a.sides.map(|h| h.generator) else {
            return None;
        };
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let t = a.sides[0].args[2];
        let contact = |u| {
            self.section_contact(id.index(), [u, t], i, None, None, Some(dir))
                .ok()
                .flatten()
        };
        let base = contact(start)?;
        // The face fixing the coedge time need not be the one that
        // folds. In that case evaluate the opposite jet at that very
        // station. Solving the two speed equations separately can
        // shift the event significantly on a nearly smooth edge.
        let theta = |s: Seam| {
            if opposite {
                let [u, _, t] = s.sides[0].args;
                self.contact_theta(
                    self.coedge_contact(id.index(), u, t, i, Some(j), None)
                        .ok()??
                        .sides[1],
                )
            } else {
                self.contact_theta(s.sides[1])
            }
        };
        let initial = theta(base)?;
        if initial <= 0. || norm(sub(base.point, a.point)) > self.source_threshold() {
            return None;
        }
        let speed = norm(c.d1(start).1);
        if !speed.is_finite() || speed <= 0. {
            return None;
        }
        let step = reach / (1024. * speed);
        let diff = sub(contact(start + step)?.point, contact(start - step)?.point);
        let sign = dot(normalised(diff)?, dir);
        if !(sign.abs() > 0.95) {
            return None;
        }
        let mut lo = start;
        let mut far = None;
        for k in 0..48 {
            let u = start + sign.signum() * step * 1.2_f64.powi(k);
            let s = contact(u)?;
            if norm(sub(s.point, a.point)) > reach {
                return None;
            }
            if theta(s)? <= 0. {
                far = Some(u);
                break;
            }
            lo = u;
        }
        let mut hi = far?;
        for _ in 0..48 {
            let mid = (lo + hi) * 0.5;
            if mid == lo || mid == hi {
                break;
            }
            if theta(contact(mid)?)? > 0. {
                lo = mid
            } else {
                hi = mid
            }
        }
        // A curvature jump across a knot can also change sign.
        // Require a vanishing one-sided limit, not just a bracket.
        if theta(contact(lo)?)? > initial * 1e-5 {
            return None;
        }
        let mut out = vec![a];
        let width = speed * (lo - start).abs();
        for k in 1..=STEPS {
            let s = contact(start + (lo - start) * (k as f64 / STEPS as f64))?;
            let u = s.sides[0].args[0];
            let z = self
                .coedge_contact(id.index(), u, s.sides[0].args[2], i, Some(j), None)
                .ok()?
                .or_else(|| self.edge_station(id, s, j, width))
                .or_else(|| self.balanced_edge(id, s, j, width))?;
            if self.contact_theta(z.sides[usize::from(!opposite)])? <= 0.
                || (k < STEPS && self.contact_theta(z.sides[usize::from(opposite)])? <= 0.)
                || norm(sub(z.point, a.point)) > reach
                || (z.sides[0].args[2] - t).abs() > 0.001 * (self.span[1] - self.span[0])
            {
                return None;
            }
            out.push(z);
        }
        Some(out)
    }
}

// At equal time the two normals coincide. The height row of the
// ordinary intersection Jacobian vanishes. Use two tangent-plane
// rows, prescribe the time difference and hold the longitudinal
// coordinate of the regular face. Check the omitted height in 3D.
impl Envelope<'_> {
    fn split_station(
        &self,
        sides: [Hit; 2],
        along: V,
        trim: Option<(EdgeId, f64)>,
    ) -> Option<Seam> {
        self.split_with_defect(sides, along, trim, [0.; 3])
    }

    // A nonzero correction is confined to the inverse coedge chart
    // in knot_fold. Use the native Jacobian as a quasi-Newton step,
    // testing the corrected residual and the original surface points.
    fn split_with_defect(
        &self,
        mut sides: [Hit; 2],
        along: V,
        trim: Option<(EdgeId, f64)>,
        defect: V,
    ) -> Option<Seam> {
        use crate::util::linalg::lu_solve;
        let [Face(i), Face(j)] = sides.map(|h| h.generator) else {
            return None;
        };
        let [mut a, mut b] = sides;
        // Near the fold the regular visit may reach its trim first.
        // In that chart fix both of its coordinates on the coedge.
        let boundary = if let Some((id, u)) = trim {
            let uv = |k: usize| {
                Some(self.material_coedge(id, k)?.pcurve.at(
                    u,
                    self.tool.edge(id),
                    &self.tool.faces()[k].surface,
                    self.tool.vertices(),
                ))
            };
            let r = uv(j)?;
            b.args[0] = r[0];
            b.args[1] = r[1];
            Some(uv(i)?)
        } else {
            None
        };
        let (xx, yy) = across(a.normal);
        let across_uv = [-along[1], along[0], 0.];
        for _ in 0..20 {
            if [a, b]
                .iter()
                .any(|h| !(self.span[0]..=self.span[1]).contains(&h.args[2]))
            {
                return None;
            }
            let [m, n] = [self.pose(a.args[2])?, self.pose(b.args[2])?];
            let (p, u, v, w, g) = self.contact(i, a.args, m)?;
            let (q, l, r, y, h) = self.contact(j, b.args, n)?;
            let (na, nb) = (cross(u, v), cross(l, r));
            a.point = m.point(p);
            b.point = n.point(q);
            let diff = sub(a.point, b.point);
            let cols = [
                m.vector(u),
                m.vector(v),
                scale(
                    n.vector(add(scale(l, across_uv[0]), scale(r, across_uv[1]))),
                    -1.,
                ),
                sub(m.vector(w), n.vector(y)),
            ];
            let mut mat = [
                cols.map(|v| dot(v, xx)),
                cols.map(|v| dot(v, yy)),
                [g[0], g[1], 0., g[2]],
                [0., 0., dot(h, across_uv), h[2]],
            ];
            let speed = dot(na, w) - norm(na) * dot(defect, w);
            let mut step = [dot(diff, xx), dot(diff, yy), speed, dot(nb, y)];
            if boundary.is_some() {
                mat[3] = [0., 0., 1., 0.];
                step[3] = 0.;
            }
            if !lu_solve(4, mat.as_flattened_mut(), &mut step) {
                return None;
            }
            let [du, dv, ds, dt] = step;
            let change = norm(scale(u, du))
                + norm(scale(v, dv))
                + norm(scale(cols[2], ds))
                + (norm(w) + norm(y)) * dt.abs();
            if change < self.tol * 32. {
                if norm(diff) > crate::geom::tolerance(self.size)
                    || speed.abs() > 1e-10 * norm(na) * norm(w)
                    || (boundary.is_none() && dot(nb, y).abs() > 1e-10 * norm(nb) * norm(y))
                {
                    return None;
                }
                for (f, x, normal) in [(i, &mut a, m.vector(na)), (j, &mut b, n.vector(nb))] {
                    let [u, v, t] = x.args;
                    if !(self.span[0]..=self.span[1]).contains(&t)
                        || ((f == i || boundary.is_none())
                            && !self.domains[f].contains(self.tool, f, [u, v]))
                    {
                        return None;
                    }
                    if let Surface::BSpline(_, net) = &self.tool.faces()[f].surface {
                        let [[l, r], [a, b]] = net.domain();
                        if !(l..=r).contains(&u) || !(a..=b).contains(&v) {
                            return None;
                        }
                    }
                    x.normal = scale(
                        normalised(normal)?,
                        if self.tool.faces()[f].reversed {
                            -1.
                        } else {
                            1.
                        },
                    );
                    if self.contact_theta(*x)? <= 0. {
                        return None;
                    }
                }
                if let Some(uv) = boundary {
                    // Retain the actual face normal. Its lost support and
                    // speed must fit the two incident source jets.
                    let f = &self.tool.faces()[i];
                    let other = scale(
                        n.vector(f.surface.normal(uv)?),
                        if f.reversed { -1. } else { 1. },
                    );
                    let tilt = norm(sub(other, b.normal));
                    let velocity = n.vector(y);
                    let speed = dot(b.normal, velocity);
                    if !brackets_contact(speed, dot(other, velocity)) {
                        return None;
                    }
                    let gap = norm(diff) + norm(sub(f.surface.point(uv), q));
                    if !(gap + 0.5 * self.size * tilt * tilt <= crate::geom::tolerance(self.size)
                        && tilt <= 2e-6
                        && speed.abs() <= (tilt + 1e-10) * norm(y))
                    {
                        return None;
                    }
                }
                sides = [a, b];
                return Some(Seam {
                    point: scale(add(a.point, b.point), 0.5),
                    sides,
                    kind: Crossing,
                    tangent: normalised(cross(a.normal, b.normal))?,
                });
            }
            a.args = sub(a.args, [du, dv, dt]);
            b.args = sub(b.args, add(scale(across_uv, ds), [0., 0., dt]));
            if !a.args.into_iter().chain(b.args).all(f64::is_finite) {
                return None;
            }
        }
        None
    }

    fn balanced_edge(&self, id: EdgeId, s: Seam, j: usize, width: f64) -> Option<Seam> {
        let [edge, h] = s.sides;
        let [u, _, t] = edge.args;
        let m = self.pose(t)?;
        let f = &self.tool.faces()[j];
        let uv = self.material_coedge(id, j)?.pcurve.at(
            u,
            self.tool.edge(id),
            &f.surface,
            self.tool.vertices(),
        );
        let normal = scale(
            m.vector(f.surface.normal(uv)?),
            if f.reversed { -1. } else { 1. },
        );
        let point = m.point(f.surface.point(uv));
        let tilt = norm(sub(h.normal, normal));
        let gap = norm(sub(h.point, point))
            .max(norm(sub(edge.point, point)))
            .max(norm(sub(edge.point, h.point)));
        let mean = normalised(add(h.normal, normal))?;
        let vel = m.velocity(f.surface.point(uv));
        if norm(sub(mean, h.normal)) > 1e-6
            || dot(mean, vel).abs() > 1e-6 * norm(vel)
            || gap + width * tilt + 0.5 * self.size * tilt * tilt
                > crate::geom::tolerance(self.size)
        {
            return None;
        }
        Some(Seam {
            kind: Smooth,
            sides: [
                h,
                Hit {
                    generator: Face(j),
                    args: [uv[0], uv[1], t],
                    normal,
                    point,
                    distance: 0.,
                },
            ],
            ..s
        })
    }

    pub(super) fn split_arm(&self, id: EdgeId, b: Seam, event: Seam) -> Option<Vec<Seam>> {
        let h = event.sides[1];
        let Face(j) = h.generator else { return None };
        let e = self.tool.edge(id);
        let u = boundary::nearest(e, self.pose(h.args[2])?.inverse().point(h.point))?.0;
        let [x, y] = self.material_coedge(id, j)?.pcurve.derivative(
            u,
            e,
            &self.tool.faces()[j].surface,
            self.tool.vertices(),
        );
        let along = normalised([x, y, 0.])?;
        let start = boundary::nearest(
            e,
            self.pose(b.sides[1].args[2])?
                .inverse()
                .point(b.sides[1].point),
        )?
        .0;
        let gap = b.sides[0].args[2] - b.sides[1].args[2];
        if !(gap.abs() > 1e-10 * (self.span[1] - self.span[0])) {
            return None;
        }
        let mut arm = vec![b];
        let mut end = event;
        end.kind = Crossing;
        for k in 1..16 {
            let r = k as f64 / 16.;
            let mut sides = b.sides;
            for (s, z) in sides.iter_mut().zip(event.sides) {
                s.args = add(scale(s.args, 1. - r), scale(z.args, r));
            }
            let q = self.split_station(sides, along, None).or_else(|| {
                self.split_station(sides, along, Some((id, start + (u - start) * r)))
            })?;
            if ((q.sides[0].args[2] - q.sides[1].args[2]) - gap * (1. - r)).abs() > gap.abs() * 1e-4
            {
                return None;
            }
            arm.push(q);
        }
        arm.push(end);
        Some(arm)
    }

    pub(super) fn transition_clear(&self, q: Seam) -> bool {
        let e = self.source_threshold();
        let source = self.located();
        let Some(d) = normalised(add(q.sides[0].normal, q.sides[1].normal)) else {
            return false;
        };
        let probe = add(q.point, scale(d, 4. * e));
        let Some(m) = self.pose(q.sides[0].args[2]) else {
            return false;
        };
        let inside = m.inverse().point(sub(q.point, scale(d, 4. * e)));
        if !source.signed_near(inside, 8. * e).is_some_and(|v| v < -e)
            || source.solid_place(inside) != crate::query::Place::In
        {
            return false;
        }
        crate::swept::member::Depth::default().clears(
            source,
            self.path,
            self.span,
            probe,
            e,
            q.sides[0].args[2],
        )
    }

    pub(super) fn transition_edge(&self, a: Seam) -> Option<(EdgeId, f64)> {
        let [Face(i), Face(j)] = a.sides.map(|h| h.generator) else {
            return None;
        };
        let t = a.sides[0].args[2];
        let p = self.pose(t)?.inverse().point(a.point);
        let mut choices = self.tool.faces()[i]
            .loops
            .iter()
            .flatten()
            .filter_map(|co| {
                self.material_coedge(co.edge, j)?;
                let (u, d) = boundary::nearest(self.tool.edge(co.edge), p)?;
                (d <= self.source_threshold()).then_some((co.edge, u))
            });
        let (id, start) = choices.next()?;
        if choices.next().is_some() {
            return None;
        }
        Some((id, start))
    }

    // Either face can have fixed the time of the smooth trim. The one that
    // folds is the first of `a` when `traced` is set, and the second when not:
    // near its fold the two speed equations are too far apart to change over.
    fn transition(
        &self,
        a: Seam,
        mut b: Seam,
        [da, db]: [V; 2],
        reach: f64,
        traced: bool,
    ) -> Option<Transition> {
        let (id, start) = self.transition_edge(a)?;
        let smooth = self.fold_limit(id, start, a, da, reach, !traced)?;
        let mut event = *smooth.last()?;
        if !traced {
            event.sides.swap(0, 1);
            b.sides.swap(0, 1);
        }
        if b.sides.iter().any(|h| {
            (event.sides[0].args[2] - h.args[2]).abs() > 0.001 * (self.span[1] - self.span[0])
        }) {
            return None;
        }
        let mut crossing = self.split_arm(id, b, event)?;
        if !traced {
            for q in &mut crossing {
                q.sides.swap(0, 1);
            }
        }
        self.check_transition(smooth, crossing, da, db, reach)
    }

    fn check_transition(
        &self,
        mut smooth: Vec<Seam>,
        mut crossing: Vec<Seam>,
        da: V,
        db: V,
        reach: f64,
    ) -> Option<Transition> {
        let (a, b, event) = (smooth[0], crossing[0], *smooth.last()?);
        // Endpoint hits must be on regular outgoing patches too.
        for h in a.sides.into_iter().chain(b.sides) {
            if self.contact_theta(h)? <= 0. {
                return None;
            }
        }
        for (arm, dir) in [(&mut smooth, da), (&mut crossing, db)] {
            let first = arm[0].point;
            let len = norm(sub(first, event.point));
            if len > reach || len < 8. * self.source_threshold() {
                return None;
            }
            order::direct(arm)?;
            if dot(arm[0].tangent, dir) < 0.9 {
                return None;
            }
            let along = arm.windows(2).map(|w| norm(sub(w[0].point, w[1].point))).sum::<f64>();
            for pair in arm.windows(2) {
                let [l, r] = [pair[0], pair[1]];
                if norm(sub(l.point, r.point)) > 4. * along / (arm.len() - 1) as f64
                    || dot(l.tangent, r.tangent) < 0.
                    || norm(sub(r.point, first)) > reach
                    || l.sides
                        .iter()
                        .zip(r.sides)
                        .any(|(a, b)| dot(a.normal, b.normal) < 0.999)
                {
                    return None;
                }
            }
        }
        let stations = smooth
            .iter()
            .skip(STEPS / 8)
            .step_by(STEPS / 8)
            .chain(crossing[1..crossing.len() - 1].iter())
            .copied()
            .collect::<Vec<_>>();
        if !crate::util::par::all_in_order(&stations, |&q| self.transition_clear(q)) {
            return None;
        }
        Some(Transition { smooth, crossing })
    }

    // See ContactCut in lean/ContactSupport.lean.
    // The last samples of a smooth edge trace can lie on the
    // negative side of a fold. Do not start a regular continuation
    // there. Walk back only the terminal negative run, on one
    // monotone material interval, then solve both arms anew.
    fn overshoot(
        &self,
        paths: &[Vec<Seam>],
        u: EndUse,
        v: EndUse,
        reach: f64,
        traced: bool,
    ) -> Option<(usize, Transition)> {
        let tip = end_seam(paths, u);
        let b = end_seam(paths, v);
        let (id, end) = self.transition_edge(tip)?;
        let path = &paths[u.arc];
        let mut negative = end;
        let mut dir = 0.;
        let mut hidden = None;
        for n in 0..path.len() - 1 {
            let mut a = path[if u.last { path.len() - 1 - n } else { n }];
            if u.side != 0 {
                a.sides.swap(0, 1);
            }
            if a.kind != Smooth
                || a.sides.map(|h| h.generator) != tip.sides.map(|h| h.generator)
                || norm(sub(a.point, tip.point)) > reach
            {
                return None;
            }
            let (edge, start) = self.transition_edge(a)?;
            if edge != id {
                return None;
            }
            if n == 1 {
                dir = start - end;
            }
            if n > 0 && !((start - negative) * dir > 0.) {
                return None;
            }
            let [x, y] = a.sides;
            let (l, r) = (self.contact_theta(x)?, self.contact_theta(y)?);
            if l > 0. && r > 0. {
                if n == 0 {
                    return None;
                }
                let da = outward(a, u);
                let db = outward(b, v);
                let q = self
                    .transition(a, b, [da, db], reach, traced)
                    .or_else(|| self.knot_fold(a, b, da, db).filter(|_| traced))?;
                let event = *q.smooth.last()?;
                let (edge, root) = self.transition_edge(event)?;
                return (edge == id
                    && inside_fold(start, root, negative)
                    && norm(sub(event.point, b.point)) <= reach)
                    .then_some((n, q));
            }
            if !(l > 0. && r < 0. || r > 0. && l < 0.) {
                return None;
            }
            if hidden.replace(l < 0.).is_some_and(|side| side != (l < 0.)) {
                return None;
            }
            negative = start;
        }
        None
    }

    pub(super) fn recover_folds(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        if self.source_uncertainty <= 0. {
            return net;
        }
        for (u, v) in transition_pairs(paths, &net, 2. * reach) {
            let found = [true, false].into_iter().find_map(|traced| {
                let mut found = [(u, v), (u.other(), v.other())].into_iter().filter_map(|(a, b)| {
                    self.overshoot(paths, a, b, 2. * reach, traced)
                        .map(|(n, q)| (a, b, n, q))
                });
                found.next().map(|q| (q, found.next().is_none()))
            });
            let Some(((a, b, n, q), true)) = found else {
                continue;
            };
            // Assembly can fail. Replace the sampled suffix only on success.
            let old = paths[a.arc].clone();
            let p = &mut paths[a.arc];
            if a.last {
                p.truncate(p.len() - n);
            } else {
                p.drain(..n);
            }
            q.attach(paths, &mut net, a, b);
            if net.is_open(a) {
                paths[a.arc] = old;
            }
        }
        net
    }
    pub(super) fn edge_transitions(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        for (u, v) in transition_pairs(paths, &net, reach) {
            let orders = [(u, v), (u.other(), v.other())];
            let mut coupled = orders.into_iter().filter_map(|(u, v)| {
                let a = end_seam(paths, u);
                let b = end_seam(paths, v);
                self.coupled(a, b, outward(a, u), outward(b, v), reach)
                    .map(|q| (u, v, q))
            });
            if let Some((u, v, q)) = coupled.next() {
                if coupled.next().is_none() {
                    if let Some(next) = q.sew(paths, &net, u, v, reach) {
                        net = next
                    }
                }
                continue;
            }
            let found = [true, false].into_iter().find_map(|traced| {
                let mut found = orders.iter().filter_map(|&(u, v)| {
                    let (a, b) = (end_seam(paths, u), end_seam(paths, v));
                    self.transition(a, b, [outward(a, u), outward(b, v)], reach, traced)
                        .map(|q| (u, v, q))
                });
                found.next().map(|q| (q, found.next().is_none()))
            });
            let Some(((u, v, q), true)) = found else {
                continue;
            };
            q.attach(paths, &mut net, u, v);
        }
        net
    }
}

fn inside_fold(start: f64, root: f64, end: f64) -> bool {
    (start < root && root < end) || (end < root && root < start)
}

fn transition_pairs(paths: &[Vec<Seam>], net: &Network, reach: f64) -> Vec<(EndUse, EndUse)> {
    let open = |i: usize| net.ends[i / 2][i % 2].is_none();
    // A third unresolved end inside either neighbourhood makes
    // the local two-sector model ambiguous.
    let near = neighbours(paths, reach);
    let unique = |i: usize| {
        let mut others = near[i].iter().copied().filter(|&k| open(k));
        let j = others.next()?;
        others.next().is_none().then_some(j)
    };
    let mut pairs = vec![];
    for i in 0..near.len() {
        if !open(i) {
            continue;
        }
        let Some(j) = unique(i) else { continue };
        if unique(j) != Some(i) || i / 2 == j / 2 {
            continue;
        }
        let (u, mut v) = (EndUse::at(i, 0), EndUse::at(j, 0));
        let a = end_seam(paths, u);
        if a.kind != Smooth {
            continue;
        }
        if end_seam(paths, v).sides[0].generator != a.sides[0].generator {
            v = v.other()
        }
        let b = end_seam(paths, v);
        if b.kind != Crossing
            || a.sides.map(|h| h.generator) != b.sides.map(|h| h.generator)
            || a.sides[0].generator == a.sides[1].generator
            || b.sides[0].args[2] == b.sides[1].args[2]
        {
            continue;
        }
        pairs.push((u, v));
    }
    pairs
}

impl Transition {
    fn attach(self, paths: &mut Vec<Vec<Seam>>, net: &mut Network, u: EndUse, v: EndUse) {
        let corner = Junction::at(*self.smooth.last().unwrap());
        let tails = [
            (u, self.smooth[1..].to_vec()),
            (v, self.crossing[1..].to_vec()),
        ];
        net.graft(paths, [(corner, vec![u, v.other()])], [], tails);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_cut_must_replace_only_the_sign_changing_interval() {
        for (a, b) in [(1., 3.), (3., 1.)] {
            assert!(inside_fold(a, 2., b));
            for outside in [0., a, b, 4., f64::NAN] {
                assert!(!inside_fold(a, outside, b));
            }
        }
    }

    // Two moving unit spheres have analytic cylinder contacts.
    // Translation x=8t² makes their relative longitudinal velocity
    // nonzero, so the time difference is a regular section.
    fn cylinders(check: impl FnOnce(&Envelope<'_>, [Hit; 2], V)) {
        let ball = |x, y| crate::build::sphere([x, y, 0.], [0., 0., 1.], 1.).unwrap();
        let tool = ball(-4.5, 0.5).joined(&ball(-0.5, -0.5));
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [0.; 3], [8. / 3., 0., 0.], [8., 0., 0.]],
            [0.; 3],
        )
        .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
        let point = [0., 0., 0.75_f64.sqrt()];
        let sides = [0.75, 0.25].map(|t| {
            let p = path.at(t).unwrap().inverse().point(point);
            let (i, uv) = tool
                .faces()
                .iter()
                .enumerate()
                .find_map(|(i, f)| {
                    let uv = f.surface.inverse(p);
                    (norm(sub(f.surface.point(uv), p)) < 1e-10
                        && env.domains[i].contains(&tool, i, uv))
                    .then_some((i, uv))
                })
                .unwrap();
            let f = &tool.faces()[i];
            Hit {
                point,
                normal: scale(
                    f.surface.normal(uv).unwrap(),
                    if f.reversed { -1. } else { 1. },
                ),
                generator: Face(i),
                args: [uv[0], uv[1], t + 1e-5],
                distance: 0.,
            }
        });
        check(&env, sides, point);
    }

    #[test]
    fn time_gap_survives_both_visit_orders() {
        cylinders(|env, mut sides, p| {
            for _ in 0..2 {
                let q = env.split_station(sides, [0., 1., 0.], None).unwrap();
                assert!(norm(sub(q.point, p)) < 1e-9);
                let [a, b] = q.sides;
                assert!(((a.args[2] - b.args[2]).abs() - 0.5).abs() < 1e-14);
                sides.swap(0, 1);
            }
        });
    }

    #[test]
    fn projected_coincidence_requires_height_agreement() {
        cylinders(|env, mut sides, _| {
            sides[1].args[1] += 1e-4;
            assert!(env.split_station(sides, [0., 1., 0.], None).is_none());
        });
    }

    #[test]
    fn active_edge_requires_a_stationary_normal() {
        assert!(brackets_contact(1e-7, -3e-8));
        assert!(brackets_contact(-3e-8, 1e-7));
        assert!(!brackets_contact(1e-9, 1e-10));
        assert!(!brackets_contact(-1e-200, -1e-200));
        assert!(!brackets_contact(f64::NAN, 1.));
    }
}
