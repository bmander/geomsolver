//! Recover cut wall crossings through moving material vertices.
//! See lean/CornerFan.lean for the one-sided section test.
use super::*;
use Generator::{Edge, Face};
use SeamKind::{Boundary, Crossing, Smooth};

fn between(a: Hit, b: Hit, kind: SeamKind) -> Seam {
    Seam {
        point: a.point,
        sides: [a, b],
        kind,
        tangent: cross(a.normal, b.normal),
    }
}

// Orient E_u into the material edge at the vertex. For a section
// increasing along D the rate of u is b/(b*c-a*d). Require a
// resolved, strictly inward derivative on each outgoing crossing.
fn inward(n: V, u: V, v: V, dir: V) -> bool {
    let b = dot(n, v);
    let det = b * dot(dir, u) - dot(n, u) * dot(dir, v);
    b.abs() > 1e-7 && det.abs() > 1e-7 && b * det > 0.
}

impl Envelope<'_> {
    pub(super) fn enters_wall(&self, wall: Hit, cut: Hit, d: V) -> Option<()> {
        let Edge(i) = wall.generator else { return None };
        let edge = self.tool.edge(self.edges[i]);
        let EdgeCurve::Curve(c) = &edge.curve else {
            return None;
        };
        let [u, _, t] = wall.args;
        let m = self.pose(t)?;
        let (p, tangent) = c.d1(u);
        let sign = if (edge.t[0] - u).abs() < (edge.t[1] - u).abs() {
            1.
        } else {
            -1.
        };
        let du = scale(normalised(m.vector(tangent))?, sign);
        inward(cut.normal, du, normalised(m.velocity(p))?, normalised(d)?).then_some(())
    }

    // Continue in world sections, keeping the two inverse visits
    // separated. Reject jumps and folds before installing the arc.
    pub(super) fn corner_arc(&self, from: [Hit; 2], to: [Hit; 2], n: usize) -> Option<Vec<Seam>> {
        let d = sub(to[0].point, from[0].point);
        let axis = normalised(d)?;
        let step = norm(d) / n as f64;
        let mut arc = vec![between(from[0], from[1], Crossing)];
        let sign = dot(cross(from[0].normal, from[1].normal), axis).signum();
        for k in 1..=n {
            let last = *arc.last()?;
            let q = if k == n {
                between(to[0], to[1], Crossing)
            } else {
                let p = add(from[0].point, scale(d, k as f64 / n as f64));
                self.untrimmed_crossing(last.sides, p, scale(axis, sign))?
            };
            let [a, b] = q.sides;
            if dot(cross(a.normal, b.normal), axis) * sign < 1e-6
                || (a.args[2] - b.args[2]) * (from[0].args[2] - from[1].args[2]) <= 0.
                || norm(sub(q.point, last.point)) > 1.1 * step
                || last.sides.into_iter().zip(q.sides).any(|(x, y)| {
                    x.generator != y.generator
                        || dot(x.normal, y.normal) < 0.97
                        || (x.args[2] - y.args[2]).abs() > 0.002 * (self.span[1] - self.span[0])
                })
            {
                return None;
            }
            arc.push(q);
        }
        order::direct(&mut arc)?;
        Some(arc)
    }

    // A preliminary trace on an inherited orbit may have stepped
    // through an independent contact. Require a rising lift, the
    // correct time order and a bracket before trimming any samples.
    fn corner_prefix(
        &self,
        paths: &[Vec<Seam>],
        u: EndUse,
        j: &Junction,
        reach: f64,
    ) -> Option<Vec<Seam>> {
        let [cut, x, y] = j.sectors[..] else {
            return None;
        };
        let mut p = multi_visit::towards(paths, u);
        let mut last = f64::INFINITY;
        let mut removed = 0;
        loop {
            let q = *p.last()?;
            let h = self.lift(cut, q.point, cut.normal)?;
            if self.contact_theta(h)? <= 0.
                || dot(h.normal, q.tangent) >= -1e-6
                || (q.sides[0].args[2] - h.args[2]) * (x.args[2] - cut.args[2]) <= 0.
                || h.distance >= last
            {
                return None;
            }
            if h.distance < -self.source_threshold() {
                if !self.wall_exposed(q) {
                    return None;
                }
                break;
            }
            if h.distance <= self.source_threshold() || self.wall_exposed(q) {
                return None;
            }
            last = h.distance;
            removed += 1;
            p.pop();
        }
        let prev = *p.last()?;
        if removed == 0 || norm(sub(prev.point, j.point)) > reach {
            return None;
        }
        let root = Seam {
            point: j.point,
            ..between(x, y, Boundary)
        };
        p.extend(self.wall_extension(prev, EndUse::at(1, 0), root, reach)?);
        multi_visit::restore(p, u)
    }

    fn probe_direction(&self, q: Seam, n: V) -> Option<()> {
        let h = 4. * self.source_threshold();
        if self.contains(add(q.point, scale(n, h))).ok()? {
            return None;
        }
        [h, h / 2., h / 4., h / 8.]
            .into_iter()
            .any(|r| {
                r > crate::geom::tolerance(self.size)
                    && matches!(self.contains(sub(q.point, scale(n, r))), Ok(true))
            })
            .then_some(())
    }
    fn corner_exposed(&self, q: Seam) -> bool {
        if q.kind != SeamKind::Tangent {
            return self.wall_exposed(q);
        }
        self.contact_theta(q.sides[1]).is_some_and(|v| v > 0.)
            && self.probe_direction(q, q.sides[1].normal).is_some()
    }

    fn wedge_probe(&self, q: Seam, opposite: Hit) -> Option<()> {
        let n = normalised(add(q.sides[0].normal, q.sides[1].normal))?;
        let distance = dot(sub(q.point, opposite.point), opposite.normal);
        let h = (distance * 0.4).min(4. * self.source_threshold());
        if h <= 64. * self.tol || dot(n, opposite.normal) >= 0. {
            return None;
        }
        // The projected clearance bounds the probe against the tangent
        // plane only. Require actual sweep membership at both scales.
        for r in [h, h * 0.5] {
            if self.contains(add(q.point, scale(n, r))).ok()?
                || !self.contains(sub(q.point, scale(n, r))).ok()?
            {
                return None;
            }
        }
        Some(())
    }

    fn corner_pair(&self, paths: &[Vec<Seam>], ends: [EndUse; 4], reach: f64) -> Option<Proposal> {
        let [a, b, c, d] = ends.map(|u| end_seam(paths, u));
        let solve = |l: Seam, r: Seam, limit: f64| {
            self.junction(&[l, r, between(r.sides[1], l.sides[0], Crossing)], limit)
        };
        let left = solve(a, b, reach)?;
        let right = solve(c, d, self.size * 0.005)?;
        let [f, x, y] = left.sectors[..] else {
            return None;
        };
        let [g, z, w] = right.sectors[..] else {
            return None;
        };
        if left.gap > self.source_threshold() || right.gap > self.source_threshold() {
            return None;
        }
        let out = |s: Seam, u: EndUse| scale(s.tangent, if u.last { -1. } else { 1. });
        let gap = sub(right.point, left.point);
        for (p, q, r, dir) in [
            (f, x, y, out(a, ends[0])),
            (x, y, f, out(b, ends[1])),
            (y, f, x, unit(gap)),
        ] {
            if dot(coupled::exterior(coupled::pair(p, q)?, r)?, dir) < 0.95 {
                return None;
            }
        }
        self.enters_wall(z, g, out(c, ends[2]))?;
        self.enters_wall(w, g, scale(gap, -1.))?;
        let mut prop = Proposal::new(paths);
        let arc = self.corner_arc([y, f], [w, g], 64)?;
        let link = prop.add(arc);
        prop.patch(ends[3], self.corner_prefix(paths, ends[3], &right, reach)?);
        for (u, h, k, j) in [
            (ends[0], f, x, &left),
            (ends[1], x, y, &left),
            (ends[2], g, z, &right),
        ] {
            let before = prop.checks.len();
            prop.extend(
                self,
                paths,
                u,
                Seam {
                    point: j.point,
                    ..between(h, k, Crossing)
                },
                reach,
            )?;
            // The ordinary probe can pass right through the opposing
            // sheet at a narrow triple. Measure clearance against the
            // opposing tangent plane before choosing a smaller probe.
            if u == ends[1] {
                for q in prop.checks.drain(before..) {
                    self.wedge_probe(q, f)?;
                }
            }
        }
        prop.stars.push((left, vec![ends[0], ends[1], link]));
        prop.stars
            .push((right, vec![ends[2], ends[3], link.opposite()]));
        Some(prop)
    }
    // Follow an independent crossing until it reaches the first
    // regular smooth coedge. Both input charts must be on the same
    // moving edge and the contact must stay on the selected time sheet.
    fn approach_coedge(
        &self,
        paths: &[Vec<Seam>],
        u: EndUse,
        axis: V,
        limit: f64,
    ) -> Option<(Junction, Vec<Seam>)> {
        let mut p = multi_visit::towards(paths, u);
        let first = *p.last()?;
        let Face(i) = first.sides[0].generator else {
            return None;
        };
        let step = self.size * 0.00014;
        if dot(first.tangent, axis) < 0.9 {
            return None;
        }
        let sign = dot(cross(first.sides[0].normal, first.sides[1].normal), axis).signum();
        for _ in 0..512 {
            let q = *p.last()?;
            let [a, b] = q.sides;
            let t = a.args[2];
            let m = self.pose(t)?;
            let x = m.inverse().point(q.point);
            let mut candidate = None;
            for co in self.tool.faces()[i].loops.iter().flatten() {
                let e = self.tool.edge(co.edge);
                let Some((v, d)) = boundary::nearest(e, x) else {
                    continue;
                };
                if d > 0.05 * step {
                    continue;
                }
                let Some(other) = self
                    .tool
                    .edge_uses(co.edge)
                    .iter()
                    .find(|c| c.face.index() != i)
                else {
                    continue;
                };
                let Some(sm) = self
                    .coedge_contact(co.edge.index(), v, t, i, Some(other.face.index()), None)
                    .ok()
                    .flatten()
                else {
                    continue;
                };
                let Some(j) = self.junction(
                    &[
                        sm,
                        between(sm.sides[1], b, Crossing),
                        between(b, a, Crossing),
                    ],
                    step * 3.,
                ) else {
                    continue;
                };
                let delta = sub(j.point, q.point);
                if dot(delta, axis) <= 0.9 * norm(delta) || norm(delta) > step * 1.6 {
                    continue;
                }
                if candidate.is_some() {
                    return None;
                }
                candidate = Some(j);
            }
            if let Some(j) = candidate {
                let [a, _, b] = j.sectors[..] else {
                    return None;
                };
                let last = Seam {
                    point: j.point,
                    ..between(a, b, Crossing)
                };
                p.push(last);
                return Some((j, p));
            }
            let tangent = scale(normalised(cross(a.normal, b.normal))?, sign);
            let next = [1., 0.5, 0.25, 0.125].into_iter().find_map(|f| {
                self.untrimmed_crossing(
                    q.sides,
                    add(q.point, scale(tangent, step * f)),
                    scale(axis, sign),
                )
            })?;
            if norm(sub(next.point, q.point)) > step * 1.12
                || norm(sub(next.point, first.point)) > limit
                || (next.sides[0].args[2] - next.sides[1].args[2]) * (t - b.args[2]) <= 0.
            {
                return None;
            }
            p.push(next);
        }
        None
    }
    // The same edge can leave a contact face and return to it after
    // cutting its smooth neighbour. The new crossing and the exposed
    // part of the smooth join must have the same two endpoints.
    fn smooth_loop(&self, paths: &[Vec<Seam>], a: EndUse, b: EndUse) -> Option<Proposal> {
        let d = sub(end_seam(paths, b).point, end_seam(paths, a).point);
        let axis = normalised(d)?;
        let (l, near) = self.approach_coedge(paths, a, axis, norm(d))?;
        let (r, far) = self.approach_coedge(paths, b, scale(axis, -1.), norm(d))?;
        let [f, g, h] = l.sectors[..] else {
            return None;
        };
        let [x, y, z] = r.sectors[..] else {
            return None;
        };
        if g.generator != y.generator || dot(sub(r.point, l.point), axis) <= 0. {
            return None;
        }
        let Face(i) = f.generator else { return None };
        let Face(j) = g.generator else { return None };
        let start = between(f, g, Smooth);
        let end = between(x, y, Smooth);
        let (id, mut u) = self.transition_edge(start)?;
        if self.transition_edge(end)?.0 != id {
            return None;
        }
        let mut t = f.args[2];
        let mut sm = vec![start];
        let delta = sub(r.point, l.point);
        let dir = normalised(delta)?;
        let n = ((norm(delta) / (self.size * 0.0006)).ceil() as usize).clamp(32, 512);
        for k in 1..n {
            let p = add(l.point, scale(delta, k as f64 / n as f64));
            let q = self
                .section_contact(id.index(), [u, t], i, Some(j), Some(p), Some(dir))
                .ok()??;
            if dot(q.tangent, dir).abs() < 0.9 {
                return None;
            }
            let (chart, next) = self.transition_edge(q)?;
            if chart != id {
                return None;
            }
            u = next;
            t = q.sides[0].args[2];
            sm.push(q);
        }
        sm.push(end);
        if sm
            .windows(2)
            .any(|w| norm(sub(w[0].point, w[1].point)) > 1.15 * norm(delta) / n as f64)
        {
            return None;
        }
        order::direct(&mut sm)?;
        for (q, wall, sense) in [(sm[0], h, 1.), (*sm.last()?, z, -1.)] {
            if dot(q.tangent, wall.normal) * sense <= 1e-6 {
                return None;
            }
        }
        let arc = self.corner_arc([g, h], [y, z], n)?;
        let mut prop = Proposal::new(paths);
        for (u, p, dir) in [
            (a, near, arc[0].tangent),
            (b, far, scale(arc.last()?.tangent, -1.)),
        ] {
            prop.checks
                .extend_from_slice(&p[paths[u.arc].len()..p.len() - 1]);
            let p = multi_visit::restore(p, u)?;
            let tip = if u.last {
                p.last()?.tangent
            } else {
                scale(p[0].tangent, -1.)
            };
            if dot(dir, tip) < 0.99 {
                return None;
            }
            prop.patch(u, p);
        }
        let join = prop.add(sm);
        let cross = prop.add(arc);
        prop.stars.push((l, vec![join, cross, a.other()]));
        prop.stars
            .push((r, vec![join.opposite(), cross.opposite(), b.other()]));
        Some(prop)
    }
    pub(super) fn corner_fans(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let mut free = vec![];
        for (k, v) in net.ends.iter().flatten().enumerate() {
            if v.is_none() {
                for side in 0..2 {
                    free.push(EndUse::at(k, side))
                }
            }
        }
        for &a in &free {
            let open = |u: EndUse| net.ends[u.arc][u.last as usize].is_none();
            let s = |u| end_seam(paths, u);
            let gen = |u| s(u).sides.map(|h| h.generator);
            let [f @ Face(_), x @ Edge(_)] = gen(a) else {
                continue;
            };
            if !open(a) || s(a).kind != Crossing {
                continue;
            }
            let mut options = vec![];
            for &u in &free {
                if !open(u) || u.arc == a.arc || gen(u) != [f, x] || s(u).kind != Crossing {
                    continue;
                }
                let gap = norm(sub(s(a).point, s(u).point));
                if gap > reach && gap < self.size * 0.2 {
                    if let Some(p) = self.smooth_loop(paths, a, u) {
                        options.push(p)
                    }
                }
            }
            for &b in &free {
                let [other, y @ Edge(_)] = gen(b) else {
                    continue;
                };
                if !open(b)
                    || s(b).kind != Crossing
                    || other != x
                    || x == y
                    || norm(sub(s(a).point, s(b).point)) > reach
                {
                    continue;
                }
                for &c in &free {
                    let [face, z @ Edge(_)] = gen(c) else {
                        continue;
                    };
                    if !open(c)
                        || face != f
                        || z == x
                        || z == y
                        || s(c).kind != Crossing
                        || norm(sub(s(c).point, s(a).point)) > self.size * 0.005
                    {
                        continue;
                    }
                    for &d in &free {
                        if !open(d)
                            || s(d).kind != Boundary
                            || gen(d) != [z, y]
                            || norm(sub(s(c).point, s(d).point)) > self.size * 0.005
                        {
                            continue;
                        }
                        if let Some(p) = self.corner_pair(paths, [a, b, c, d], reach) {
                            options.push(p)
                        }
                    }
                }
            }
            if options.len() == 1 {
                options.pop().unwrap().apply(self, paths, &mut net);
            }
        }
        // Enumerate a bounded strip by walking the existing uses.
        // Both ends of the central crossing must be free.
        for &xf in &free {
            let open = |u: EndUse| net.ends[u.arc][u.last as usize].is_none();
            let s = |u| end_seam(paths, u);
            let gen = |u| s(u).sides.map(|h| h.generator);
            let [x @ Edge(_), f @ Face(_)] = gen(xf) else {
                continue;
            };
            if !open(xf) || s(xf).kind != Crossing {
                continue;
            }
            let mut options = vec![];
            for &fy in &free {
                let [ff, y @ Edge(_)] = gen(fy) else { continue };
                if ff != f
                    || x == y
                    || !open(fy)
                    || !open(fy.opposite())
                    || s(fy).kind != Crossing
                    || norm(sub(s(fy).point, s(xf).point)) > reach
                {
                    continue;
                }
                for &fw in &free {
                    let [face, w @ Edge(_)] = gen(fw) else {
                        continue;
                    };
                    if face != f || x == w || y == w || !open(fw) || s(fw).kind != Crossing {
                        continue;
                    }
                    let far = s(fy.opposite());
                    if norm(sub(far.point, s(fw).point)) > 0.1 * self.size {
                        continue;
                    }
                    let bound = |u| {
                        open(u)
                            && s(u).kind == Boundary
                            && norm(sub(s(u).point, s(xf).point)) < 0.01 * self.size
                    };
                    for &zw in &free {
                        let [z, ww] = gen(zw);
                        if ww != w || !bound(zw) {
                            continue;
                        }
                        for &bz in &free {
                            let [l, zz] = gen(bz);
                            if zz != z
                                || l == w
                                || !bound(bz)
                                || norm(sub(s(bz).point, s(zw).point)) > reach
                            {
                                continue;
                            }
                            for &xb in &free {
                                if !bound(xb) || gen(xb) != [x, l] {
                                    continue;
                                }
                                let uses = [xf, fy, fw, bz, zw, xb];
                                if uses
                                    .iter()
                                    .enumerate()
                                    .any(|(i, u)| uses[..i].iter().any(|v| u.arc == v.arc))
                                {
                                    continue;
                                }
                                if let Some(p) = self.contact_strip(paths, uses, reach) {
                                    options.push(p)
                                }
                            }
                        }
                    }
                }
            }
            if options.len() == 1 {
                options.pop().unwrap().apply(self, paths, &mut net);
            }
        }
        net
    }
}
pub(super) struct Proposal {
    base: usize,
    pub(super) stars: Vec<(Junction, Vec<EndUse>)>,
    added: Vec<Vec<Seam>>,
    edits: Vec<(EndUse, Vec<Seam>)>,
    checks: Vec<Seam>,
}
impl Proposal {
    pub(super) fn new(paths: &[Vec<Seam>]) -> Self {
        Self {
            base: paths.len(),
            stars: vec![],
            added: vec![],
            edits: vec![],
            checks: vec![],
        }
    }
    pub(super) fn add(&mut self, arc: Vec<Seam>) -> EndUse {
        let u = EndUse::at(2 * (self.base + self.added.len()), 0);
        self.checks.extend_from_slice(&arc[1..arc.len() - 1]);
        self.added.push(arc);
        u
    }
    fn patch(&mut self, u: EndUse, p: Vec<Seam>) {
        self.edits.push((u, p))
    }
    pub(super) fn extend(
        &mut self,
        env: &Envelope<'_>,
        paths: &[Vec<Seam>],
        u: EndUse,
        last: Seam,
        reach: f64,
    ) -> Option<()> {
        let mut p = multi_visit::towards(paths, u);
        let tip = *p.last()?;
        if norm(sub(tip.point, last.point)) < env.source_threshold() {
            p.pop();
            p.push(last);
        } else {
            let more = env.wall_extension(tip, EndUse::at(1, 0), last, reach)?;
            self.checks.extend_from_slice(&more[..more.len() - 1]);
            p.extend(more);
        }
        self.patch(u, multi_visit::restore(p, u)?);
        Some(())
    }
    fn apply(
        self,
        env: &Envelope<'_>,
        paths: &mut Vec<Vec<Seam>>,
        net: &mut Network,
    ) -> Option<()> {
        self.apply_with(env, paths, net, |q| env.corner_exposed(q))
    }
    pub(super) fn apply_with(
        self,
        env: &Envelope<'_>,
        paths: &mut Vec<Vec<Seam>>,
        net: &mut Network,
        exposed: impl Fn(Seam) -> bool + Sync,
    ) -> Option<()> {
        if self.base != paths.len()
            || self
                .stars
                .iter()
                .any(|(j, _)| j.gap > env.source_threshold())
        {
            return None;
        }
        // Reject reused ends and mismatched cyclic orders before
        // assembly. The two ends of every added arc must be consumed.
        let mut used = std::collections::BTreeSet::new();
        for (j, fan) in &self.stars {
            if j.sectors.len() != fan.len() {
                return None;
            }
            for (k, &u) in fan.iter().enumerate() {
                if !used.insert(u.end()) {
                    return None;
                }
                let path = if u.arc < self.base {
                    if net.ends[u.arc][u.last as usize].is_some() {
                        return None;
                    }
                    &paths[u.arc]
                } else {
                    self.added.get(u.arc - self.base)?
                };
                let q = if u.last { path.last()? } else { path.first()? };
                if q.sides[u.side].generator != j.sectors[k].generator
                    || q.sides[1 - u.side].generator != j.sectors[(k + 1) % fan.len()].generator
                {
                    return None;
                }
            }
        }
        if !(2 * self.base..2 * (self.base + self.added.len())).all(|k| used.contains(&k)) {
            return None;
        }
        if !crate::util::par::map_in_order(&self.checks, |&q| exposed(q))
            .into_iter()
            .all(|ok| ok)
        {
            return None;
        }
        let mut vertices = net.vertices.clone();
        vertices.extend(self.stars);
        paths.extend(self.added);
        let Ok(next) = Network::assemble(paths, vertices) else {
            paths.truncate(self.base);
            return None;
        };
        for (u, p) in self.edits {
            paths[u.arc] = p
        }
        *net = next;
        Some(())
    }
}

// Positive contact may cross two faces and both ends of their common
// coedge without leaving any initial trace on either face. Recover
// the intervening contact strip from its surrounding wall uses.
impl Envelope<'_> {
    // Evaluate on the trimmed side of a B-spline knot. An inverse
    // pcurve may straddle a repeated knot by roundoff, changing the
    // second derivative used to classify the same material edge.
    fn interior_limit(&self, mut h: Hit) -> Option<Hit> {
        let Face(i) = h.generator else { return None };
        let Surface::BSpline(_, net) = &self.tool.faces()[i].surface else {
            return Some(h);
        };
        let domain = &self.domains[i];
        for (axis, knots) in [&net.uknots, &net.vknots].into_iter().enumerate() {
            let u = h.args[axis];
            let span = domain.hi[axis] - domain.lo[axis];
            let k = knots.partition_point(|&v| v < u);
            for &v in &knots[k.saturating_sub(1)..(k + 1).min(knots.len())] {
                if (v - u).abs() > span * 1e-7 {
                    continue;
                }
                let support = |sign: f64| {
                    let mut uv = [h.args[0], h.args[1]];
                    uv[axis] = v + sign * span * 1e-6;
                    domain.contains(self.tool, i, uv)
                };
                let sign = match (support(-1.), support(1.)) {
                    (true, false) => -1.,
                    (false, true) => 1.,
                    _ => continue,
                };
                h.args[axis] = v + sign * span * 1e-11;
                let m = self.pose(h.args[2])?;
                let (p, x, y, w, _) = self.contact(i, h.args, m)?;
                let n = normalised(cross(x, y))?;
                if norm(sub(m.point(p), h.point)) > self.source_threshold()
                    || dot(n, w).abs() > norm(w) * 1e-7
                    || dot(m.vector(n), h.normal).abs() < 0.999999
                {
                    return None;
                }
                break;
            }
        }
        Some(h)
    }

    fn material_arc(
        &self,
        id: usize,
        j: usize,
        other: Option<usize>,
        start: Seam,
        end: Seam,
    ) -> Option<Vec<Seam>> {
        let param = |q: Seam| match other {
            None => Some(q.sides[0].args[0]),
            Some(_) => {
                let (e, u) = self.transition_edge(q)?;
                (e.index() == id).then_some(u)
            }
        };
        let (u, v) = (param(start)?, param(end)?);
        let d = sub(end.point, start.point);
        let dir = normalised(d)?;
        let mut arc = vec![start];
        for k in 1..=32 {
            let prev = *arc.last()?;
            let mut q = if k == 32 {
                end
            } else {
                self.coedge_contact(
                    id,
                    u + (v - u) * (k as f64 / 32.),
                    prev.sides[0].args[2],
                    j,
                    other,
                    None,
                )
                .ok()??
            };
            if k < 32 && other.is_none() {
                q.sides[1] = self.interior_limit(q.sides[1])?
            }
            let step = sub(q.point, prev.point);
            if dot(step, dir) < 0.95 * norm(step) || norm(step) > norm(d) / 12. {
                return None;
            }
            arc.push(q);
        }
        order::direct(&mut arc)?;
        Some(arc)
    }

    // A contact strip I,J between a pair of wall crossings. The
    // cutting wall Y follows X into I, then crosses the smooth I/J
    // seam and reaches J at the common vertex of Y and W.
    fn contact_strip(
        &self,
        paths: &[Vec<Seam>],
        uses: [EndUse; 6],
        reach: f64,
    ) -> Option<Proposal> {
        let [xf, fy, fw, bz, zw, xb] = uses;
        let [s, q, p, a, b, r] = uses.map(|u| end_seam(paths, u));
        let [Edge(x), Face(_), Edge(y), Edge(w), Edge(l), Edge(z)] = [
            s.sides[0], s.sides[1], q.sides[1], p.sides[1], a.sides[0], a.sides[1],
        ]
        .map(|h| h.generator) else {
            return None;
        };
        let edge = |i: usize| self.tool.edge(self.edges[i]);
        let incident = |i: usize, j: usize| self.material_coedge(self.edges[i], j).is_some();
        let common = |i: usize, j: usize| {
            let mut c = edge(i).v.into_iter().filter(|v| edge(j).v.contains(v));
            let v = c.next()?;
            c.next().is_none().then_some(v)
        };
        let origin = common(l, w)?;
        let split = common(l, x)?;
        let tip = common(w, y)?;
        if origin == split || origin == tip || split == tip || !edge(z).v.contains(&origin) {
            return None;
        }
        let mut faces = self
            .tool
            .edge_uses(self.edges[l])
            .iter()
            .map(|co| co.face.index())
            .filter(|&j| incident(w, j));
        let j = faces.next()?;
        if faces.next().is_some() {
            return None;
        }
        let mut joins = self.tool.faces()[j]
            .loops
            .iter()
            .flatten()
            .filter_map(|co| {
                if !self.tool.edge(co.edge).v.contains(&split) || co.edge == self.edges[l] {
                    return None;
                }
                let i = self
                    .tool
                    .edge_uses(co.edge)
                    .iter()
                    .find(|c| c.face.index() != j)?
                    .face
                    .index();
                (incident(x, i) && co.edge != self.edges[x]).then_some((co.edge.index(), i))
            });
        let (id, i) = joins.next()?;
        if joins.next().is_some() {
            return None;
        }
        let param = |k: usize, v| edge(k).t[usize::from(edge(k).v[0] != v)];
        let contact = |k, v, t, f, other| {
            self.coedge_contact(k, param(k, v), t, f, other, None)
                .ok()
                .flatten()
        };
        let t = a.sides[0].args[2];
        let origin_j = self.junction(
            &[
                a,
                b,
                contact(w, origin, t, j, None)?,
                rev(contact(l, origin, t, j, None)?),
            ],
            reach,
        )?;
        let t = r.sides[0].args[2];
        let split_j = self.junction(
            &[
                r,
                contact(l, split, t, j, None)?,
                contact(id, split, t, j, Some(i))?,
                rev(contact(x, split, t, i, None)?),
            ],
            reach,
        )?;
        let triple = self.junction(&[s, q, between(q.sides[1], s.sides[0], Crossing)], reach)?;
        let [xx, _, yy] = triple.sectors[..] else {
            return None;
        };
        let size = self.size * 0.01;
        let eta = self
            .coedge_contact(x, xx.args[0], xx.args[2], i, None, None)
            .ok()??;
        let cut = self.junction(
            &[
                between(xx, yy, Crossing),
                between(yy, eta.sides[1], Crossing),
                rev(eta),
            ],
            size,
        )?;
        let [_, yc, ic] = cut.sectors[..] else {
            return None;
        };
        let (u, _) = boundary::nearest(edge(id), self.pose(ic.args[2])?.inverse().point(ic.point))?;
        let smooth = self
            .coedge_contact(id, u, ic.args[2], i, Some(j), None)
            .ok()??;
        let cross = self.junction(
            &[
                smooth,
                between(smooth.sides[1], yc, Crossing),
                between(yc, smooth.sides[0], Crossing),
            ],
            size,
        )?;
        let far = end_seam(paths, fy.opposite());
        let wall = |k: usize, t| {
            let u = param(k, tip);
            self.rim_witness(
                k,
                u,
                t,
                self.pose(t)?,
                edge(k).point(u, self.tool.vertices()),
            )
        };
        let ww = wall(w, far.sides[1].args[2])?;
        let switch = self.junction(
            &[
                far,
                between(far.sides[1], ww, Boundary),
                between(ww, far.sides[0], Crossing),
            ],
            reach,
        )?;
        let finish = contact(w, tip, cross.sectors[1].args[2], j, None)?;
        let ry = wall(y, finish.sides[0].args[2])?;
        // At the last contact both times coincide. Use the known
        // material vertex instead of imposing a singular crossing row.
        let point = finish.point;
        let last = Junction {
            point,
            sectors: vec![finish.sides[1], finish.sides[0], ry],
            gap: norm(sub(point, ry.point)).max(norm(sub(point, finish.sides[1].point))),
        };
        let mut prop = Proposal::new(paths);
        let [l0, _, w0, j0] = origin_j.sectors[..] else {
            return None;
        };
        let [x1, l1, j1, i1] = split_j.sectors[..] else {
            return None;
        };
        let [xc, _, _] = cut.sectors[..] else {
            return None;
        };
        let [id1, jd, yd] = cross.sectors[..] else {
            return None;
        };
        let [fh, yh, wh] = switch.sectors[..] else {
            return None;
        };
        let [jb, wb, yb] = last.sectors[..] else {
            return None;
        };
        let tangent = |a, b| between(a, b, SeamKind::Tangent);
        let wj = prop.add(self.material_arc(w, j, None, tangent(w0, j0), finish)?);
        let lj = prop.add(self.material_arc(l, j, None, tangent(l0, j0), tangent(l1, j1))?);
        let xi = prop.add(self.material_arc(x, i, None, tangent(x1, i1), tangent(xc, ic))?);
        let ji = prop.add(self.material_arc(
            id,
            j,
            Some(i),
            between(j1, i1, Smooth),
            between(jd, id1, Smooth),
        )?);
        let xy = prop.add(self.corner_arc([xx, yy], [xc, yc], 32)?);
        let iy = prop.add(self.corner_arc([id1, yd], [ic, yc], 32)?);
        let jy = prop.add(self.pinch_wall([jd, yd], [jb, yb])?);
        let mut orbit = vec![between(yb, wb, Boundary)];
        for k in 1..=48 {
            let t = yb.args[2] + (yh.args[2] - yb.args[2]) * k as f64 / 48.;
            let station = between(wall(y, t)?, wall(w, t)?, Boundary);
            orbit.push(station);
        }
        order::direct(&mut orbit)?;
        let yw = prop.add(orbit);
        for (u, joint, k) in [
            (xb, &split_j, 0),
            (bz, &origin_j, 0),
            (zw, &origin_j, 1),
            (xf, &triple, 0),
            (fy.opposite(), &switch, 0),
        ] {
            let end = Seam {
                point: joint.point,
                sides: [joint.sectors[k], joint.sectors[k + 1]],
                ..end_seam(paths, u)
            };
            let before = prop.checks.len();
            prop.extend(self, paths, u, end, reach)?;
            if u == fy.opposite() {
                // The old bisector can hit the neighbouring wall
                // immediately. Probe inside the common exterior cone.
                for sample in prop.checks.drain(before..) {
                    let [a, b] = sample.sides.map(|h| h.normal);
                    let d = normalised(add(a, wh.normal))?;
                    if [a, b, wh.normal].into_iter().any(|n| dot(d, n) <= 1e-5) {
                        return None;
                    }
                    self.probe_direction(sample, d)?;
                }
            }
        }
        // The other end of FY already coincides with the triple.
        if norm(sub(q.point, triple.point)) > self.source_threshold() {
            return None;
        }
        if norm(sub(p.point, switch.point)) > self.size * 0.1 {
            return None;
        }
        let arc = self.corner_arc([fh, wh], p.sides, 128)?;
        self.enters_wall(wh, fh, arc[0].tangent)?;
        self.enters_wall(yh, fh, sub(far.point, switch.point))?;
        let mut path = multi_visit::towards(paths, fw);
        let dir = path.last()?.tangent;
        if dot(dir, arc.last()?.tangent) > -0.99 {
            return None;
        }
        prop.checks.extend_from_slice(&arc[1..arc.len() - 1]);
        for mut s in arc.into_iter().rev().skip(1) {
            s.tangent = scale(s.tangent, -1.);
            path.push(s)
        }
        prop.patch(fw, multi_visit::restore(path, fw)?);
        prop.stars.extend([
            (origin_j, vec![bz, zw, wj, lj.other()]),
            (split_j, vec![xb, lj.opposite(), ji, xi.other()]),
            (triple, vec![xf, fy, xy.other()]),
            (
                cut,
                vec![xy.opposite(), iy.opposite().other(), xi.opposite().other()],
            ),
            (cross, vec![ji.opposite().other(), jy, iy.other()]),
            (
                last,
                vec![wj.opposite().other(), yw.other(), jy.opposite().other()],
            ),
            (switch, vec![fy.opposite(), yw.opposite(), fw.other()]),
        ]);
        Some(prop)
    }
    pub(super) fn pinch_wall(&self, start: [Hit; 2], end: [Hit; 2]) -> Option<Vec<Seam>> {
        let axis = normalised(sub(end[0].point, start[0].point))?;
        let gap = |[a, b]: [Hit; 2]| a.args[2] - b.args[2];
        let mut arc = vec![between(start[0], start[1], Crossing)];
        for k in 1..32 {
            let s = arc.last()?.sides;
            let p = add(
                start[0].point,
                scale(sub(end[0].point, start[0].point), k as f64 / 32.),
            );
            let q = self.untrimmed_crossing(
                s,
                p,
                scale(axis, dot(cross(s[0].normal, s[1].normal), axis).signum()),
            )?;
            let r = gap(q.sides) / gap(s);
            if !(r > 0. && r < 1.) {
                return None;
            }
            arc.push(q);
        }
        arc.push(between(end[0], end[1], Crossing));
        order::direct(&mut arc)?;
        Some(arc)
    }
}
fn rev(mut q: Seam) -> Seam {
    q.sides.swap(0, 1);
    q
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn material_half_is_independent_of_normal_or_motion_sign() {
        let n = [0., 0., 1.];
        let u = [1., 0., 0.];
        let v = unit([0., 1., 1.]);
        for sign in [-1., 1.] {
            assert!(inward(n, u, scale(v, sign), u));
            assert!(inward(scale(n, sign), u, v, u));
            assert!(!inward(n, u, v, scale(u, -1.)));
            assert!(!inward(n, scale(u, -1.), v, u));
        }
        assert!(!inward(n, u, v, v));
        assert!(!inward(n, u, [0., 1., 0.], u));
    }

    #[test]
    fn probe_can_clear_a_third_plane_even_when_pair_bisector_cannot() {
        let a = [0., 0., 1.];
        let b = unit([0.1, 0., 1.]);
        let c = unit([0.04, 0., -1.]);
        assert!(dot(add(a, b), c) < 0.);
        let d = unit(add(a, c));
        assert!([a, b, c].iter().all(|&n| dot(n, d) > 1e-5));
    }
}
