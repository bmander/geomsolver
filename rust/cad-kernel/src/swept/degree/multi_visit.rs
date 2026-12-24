//! Continue a crossing bounded by two different visits to one face.
//! A loose end can be on the *buried* side of a triple. Match visits
//! in time and recover the exposed interval. See lean/MultiVisit.lean.
use super::coupled::{exterior, pair};
use super::*;
use Generator::Face;
use SeamKind::{Crossing, Smooth};

// Reorient a copy with its loose tip last, preserving the source
// order of its two charts in that direction.
pub(super) fn towards(paths: &[Vec<Seam>], u: EndUse) -> Vec<Seam> {
    let mut p = paths[u.arc].clone();
    if !u.last {
        p.reverse();
        for q in &mut p {
            q.tangent = scale(q.tangent, -1.);
        }
    }
    if u.side != 0 {
        for q in &mut p {
            q.sides.swap(0, 1);
        }
    }
    p
}
pub(super) fn restore(mut p: Vec<Seam>, u: EndUse) -> Option<Vec<Seam>> {
    let n = p.len().checked_sub(2)?;
    p[n + 1].tangent = normalised(sub(p[n + 1].point, p[n].point))?;
    if !u.last {
        p.reverse();
        for q in &mut p {
            q.tangent = scale(q.tangent, -1.);
        }
    }
    if u.side != 0 {
        for q in &mut p {
            q.sides.swap(0, 1);
        }
    }
    Some(p)
}

fn gap(q: Seam) -> f64 {
    q.sides[0].args[2] - q.sides[1].args[2]
}

fn same_visits(q: Seam, end: Seam, limit: f64) -> bool {
    q.sides.into_iter().zip(end.sides).all(|(a, b)| {
        a.generator == b.generator
            && dot(a.normal, b.normal) > 0.99
            && (a.args[2] - b.args[2]).abs() < limit
    })
}

impl Envelope<'_> {
    // The other visit is lifted along a fixed outward ray. h>0
    // places the station below the other sheet. Check identity and
    // the sign of h' against the actual tangent at each station.
    fn relative_height(&self, q: Seam, h: Hit, limit: f64) -> Option<f64> {
        let lift = self.lift(h, q.point, h.normal)?;
        if (lift.args[2] - h.args[2]).abs() >= limit
            || self.contact_theta(lift)? <= 0.
            || dot(q.tangent, lift.normal) >= -1e-6
        {
            return None;
        }
        Some(lift.distance)
    }

    // Find the single terminal bracket of a transverse crossing.
    // Short overshoots may be buried by less than the source allowance.
    // Use the contact residual and orientation, never distance alone.
    fn clip_visit(
        &self,
        paths: &[Vec<Seam>],
        u: EndUse,
        root: Seam,
        other: Hit,
        limit: f64,
        reach: f64,
    ) -> Option<Vec<Seam>> {
        let mut p = towards(paths, u);
        let outward = exterior(root, other)?;
        let mut prev = f64::INFINITY;
        let tol = self.tol * 16.;
        loop {
            let q = *p.last()?;
            let d = sub(q.point, root.point);
            if !same_visits(q, root, limit) || dot(q.tangent, outward) > -0.99 {
                return None;
            }
            if dot(d, outward) > tol {
                if self.relative_height(q, other, limit)? >= 0. || !self.transition_clear(q) {
                    return None;
                }
                break;
            }
            if norm(d) > reach || p.len() <= 1 {
                return None;
            }
            if norm(d) > tol {
                let z = self.relative_height(q, other, limit)?;
                if !(z > self.tol && z < prev) {
                    return None;
                }
                prev = z;
            }
            p.pop();
        }
        p.push(root);
        restore(p, u)
    }

    // On a triple with three independent times the two equal face
    // labels do not tell us which endpoints to match. Try each order
    // and insist on disjoint time neighbourhoods and a unique fan.
    fn visit_triple(
        &self,
        paths: &[Vec<Seam>],
        ends: [EndUse; 3],
        reach: f64,
    ) -> Option<(Junction, [Vec<Seam>; 3])> {
        let [a, b, c] = ends.map(|u| end_seam(paths, u));
        let [x, y] = a.sides;
        let [v, z] = b.sides;
        if (y.args[2] - v.args[2]).abs() > gap(b).abs() * 0.25 {
            return None;
        }
        let j = self.junction(&[a, b, pair(z, x)?], reach)?;
        let [l, m, n] = j.sectors[..] else {
            return None;
        };
        let limit = separation(l, m, n)?;
        let roots = [pair(l, m)?, pair(m, n)?, pair(n, l)?];
        if !same_visits(c, roots[2], limit) {
            return None;
        }
        for h in [l, m, n] {
            if self.contact_theta(h)? <= 0. {
                return None;
            }
        }
        let mut arms = std::array::from_fn(|_| Vec::new());
        for k in 0..3 {
            arms[k] = self.clip_visit(
                paths,
                ends[k],
                roots[k],
                j.sectors[(k + 2) % 3],
                limit,
                reach * 8.,
            )?;
        }
        Some((j, arms))
    }

    fn multi_cuts(&self, paths: &mut [Vec<Seam>], mut net: Network, reach: f64) -> Network {
        let loose = loose_visits(&net);
        for &b in &loose {
            let open = |u: EndUse| net.ends[u.arc][u.last as usize].is_none();
            let q = end_seam(paths, b);
            let [Face(i), Face(j)] = q.sides.map(|h| h.generator) else {
                continue;
            };
            if !open(b) || q.kind != Crossing || i != j {
                continue;
            }
            let oriented = |u: EndUse| {
                let q = end_seam(paths, u);
                if !open(u) || q.kind != Crossing {
                    return None;
                }
                match q.sides.map(|h| h.generator) {
                    [Face(x), Face(y)] if x != y && y == i => Some(u),
                    [Face(x), Face(y)] if x != y && x == i => Some(u.other()),
                    _ => None,
                }
            };
            let mut pairs = loose
                .iter()
                .copied()
                .filter_map(oriented)
                .filter(|&u| norm(sub(end_seam(paths, u).point, q.point)) <= reach);
            let Some(a) = pairs.next() else { continue };
            if pairs.next().is_some() {
                continue;
            }
            let s = end_seam(paths, a);
            let mut matches = vec![];
            for &u in &loose {
                let Some(z) = oriented(u) else {
                    continue;
                };
                if z.arc == a.arc {
                    continue;
                }
                let r = end_seam(paths, z);
                if r.sides[0].generator != s.sides[0].generator
                    || norm(sub(r.point, s.point)) > 8. * reach
                {
                    continue;
                }
                for v in [b, b.other()] {
                    let ends = [a, v, z.other()];
                    if let Some((j, arms)) = self.visit_triple(paths, ends, reach) {
                        matches.push((j, arms, ends));
                    }
                }
            }
            if matches.len() != 1 {
                continue;
            }
            let (j, arms, ends) = matches.pop().unwrap();
            let mut vertices = net.vertices.clone();
            vertices.push((j, ends.to_vec()));
            if let Ok(next) = Network::assemble(paths, vertices) {
                for (u, arm) in ends.into_iter().zip(arms) {
                    paths[u.arc] = arm
                }
                net = next;
            }
        }
        net
    }

    // Approach a C2 knot using world sections. The gap can be
    // ill-conditioned as a Newton row far from the pinch. A separate
    // two-sided solve supplies the limiting point. Finish with small
    // sections and a strictly decreasing signed gap.
    pub(super) fn visit_tail(&self, seed: Seam, dir: V, step: f64) -> Option<(Vec<Seam>, Junction)> {
        let Face(i) = seed.sides[0].generator else {
            return None;
        };
        let mut arc = vec![seed];
        for _ in 0..96 {
            let q = *arc.last()?;
            if let Some(end) = self.solve_knot_pinch(i, q, step * 2., 2) {
                let d = sub(end.point, q.point);
                if dot(d, dir) < 0.98 * norm(d) {
                    return None;
                }
                self.outward_cubics(end.sectors[0], gap(q).abs())?;
                // The section Jacobian loses rank at the pinch. Match
                // the normal station spacing and use the independently
                // solved limit instead of driving the section into it.
                let n = (norm(d) / step).ceil() as usize;
                for k in 1..n {
                    let p = add(q.point, scale(d, k as f64 / n as f64));
                    let last = *arc.last()?;
                    let next = self.contact_cut(last, p, dir)?;
                    check_progress(self, last, next, dir)?;
                    arc.push(next);
                }
                arc.push(Seam {
                    kind: Crossing,
                    point: end.point,
                    sides: [end.sectors[0]; 2],
                    tangent: dir,
                });
                order::direct(&mut arc)?;
                return Some((arc, end));
            }
            let next = self.contact_cut(q, add(q.point, scale(dir, step)), dir)?;
            check_progress(self, q, next, dir)?;
            arc.push(next);
        }
        None
    }

    // Trace the returning visit until the other face reaches the smooth
    // material edge. Solve the three sectors together before leaving
    // the trimmed chart, then verify the root lies ahead on this branch.
    fn visit_link(&self, start: Seam, dir: V, s: Seam, step: f64) -> Option<(Vec<Seam>, Junction)> {
        let [Face(i), Face(j)] = s.sides.map(|h| h.generator) else {
            return None;
        };
        let (id, _) = self.transition_edge(s)?;
        let mut arc = vec![start];
        for _ in 0..96 {
            let q = *arc.last()?;
            let [b, h] = q.sides;
            if dot(sub(q.point, s.point), dir) > 0. {
                let time = b.args[2];
                let x = self.pose(time)?.inverse().point(q.point);
                let (u, _) = boundary::nearest(self.tool.edge(id), x)?;
                let sm = self
                    .coedge_contact(id.index(), u, time, i, Some(j), None)
                    .ok()??;
                if let Some(end) = self.junction(&[sm, q, pair(h, sm.sides[0])?], step * 3.) {
                    let d = sub(end.point, q.point);
                    if norm(d) <= 2. * step {
                        let [a, b, k] = end.sectors[..] else {
                            return None;
                        };
                        let root = pair(b, k)?;
                        if dot(dir, d) <= 0.99 * norm(d)
                            || end.gap > self.source_threshold()
                            || !same_visits(root, q, gap(q).abs() * 0.5)
                            || (a.args[2] - b.args[2]).abs() > 1e-9
                        {
                            return None;
                        }
                        arc.push(Seam {
                            point: end.point,
                            ..root
                        });
                        order::direct(&mut arc)?;
                        return Some((arc, end));
                    }
                }
            }
            let next = self.contact_cut(q, add(q.point, scale(dir, step)), dir)?;
            if !same_visits(next, q, gap(q).abs() * 0.5)
                || dot(sub(next.point, q.point), dir) < 0.99 * step
            {
                return None;
            }
            for h in next.sides {
                if self.contact_theta(h)? <= 0. {
                    return None;
                }
            }
            arc.push(next);
        }
        None
    }

    // The first sample on the old smooth trace may be far outside the
    // returning chart. Test the exposed side locally, then follow the
    // other minimum over the entire material interval to be removed.
    fn clip_smooth_visit(
        &self,
        paths: &[Vec<Seam>],
        u: EndUse,
        end: &Junction,
    ) -> Option<Vec<Seam>> {
        let mut p = towards(paths, u);
        let s = *p.last()?;
        let [Face(i), Face(j)] = s.sides.map(|h| h.generator) else {
            return None;
        };
        let (id, stop) = self.transition_edge(s)?;
        let [a, b, k] = end.sectors[..] else {
            return None;
        };
        let mut root = Seam {
            kind: Smooth,
            point: end.point,
            sides: [a, b],
            tangent: s.tangent,
        };
        let (other, start) = self.transition_edge(root)?;
        if other != id || start == stop {
            return None;
        }
        let contact = |x, t| {
            self.coedge_contact(id.index(), x, t, i, Some(j), None)
                .ok()
                .flatten()
        };
        let d = contact(start, a.args[2])?.tangent;
        root.tangent = scale(d, dot(d, s.tangent).signum());
        if !edge_return::switches([b.normal, a.normal, k.normal], scale(root.tangent, -1.)) {
            return None;
        }
        let mut prev = f64::INFINITY;
        loop {
            let q = *p.last()?;
            let (edge, t) = self.transition_edge(q)?;
            let f = (t - start) / (stop - start);
            if edge != id || f >= prev || dot(root.tangent, q.tangent) < 0.99 {
                return None;
            }
            if f < 0. {
                break;
            }
            prev = f;
            p.pop();
        }
        let mut seed = k;
        let mut time = a.args[2];
        let mut last = 0.;
        for l in -1..=24 {
            if l == 0 {
                continue;
            }
            let q = contact(start + (stop - start) * l as f64 / 24., time)?;
            let z = self.lift(seed, q.point, k.normal)?;
            let tangent = scale(q.tangent, dot(q.tangent, root.tangent).signum());
            if self.contact_theta(z)? <= 0.
                || dot(tangent, z.normal) >= -1e-6
                || (z.args[2] - seed.args[2]).abs() > (seed.args[2] - time).abs() * 0.5
                || (z.args[2] - q.sides[0].args[2]) * (k.args[2] - a.args[2]) <= 0.
            {
                return None;
            }
            if l < 0 {
                if z.distance >= -self.tol || !self.transition_clear(q) {
                    return None;
                }
            } else {
                if z.distance <= last + self.tol {
                    return None;
                }
                last = z.distance;
                seed = z;
                time = q.sides[0].args[2];
            }
        }
        p.push(root);
        restore(p, u)
    }

    fn visit_fan(
        &self,
        paths: &[Vec<Seam>],
        ue: EndUse,
        ua: EndUse,
        reach: f64,
    ) -> Option<VisitFan> {
        let e = end_seam(paths, ue);
        let s = end_seam(paths, ua);
        let mid = self.middle_visit(e, 0.01)?;
        let [l, h] = e.sides;
        let j = self.junction(&[e, pair(h, mid)?, pair(mid, l)?], reach)?;
        let [r, t, k] = j.sectors[..] else {
            return None;
        };
        if j.gap > self.source_threshold() {
            return None;
        }
        for hit in [r, t, k] {
            if self.contact_theta(hit)? <= 0. {
                return None;
            }
        }
        let cross_arm = self.clip_visit(paths, ue, pair(r, t)?, k, separation(r, t, k)?, reach)?;
        let step = self.size * 0.00016;
        let start = pair(t, k)?;
        let dir = exterior(start, r)?;
        if dot(sub(s.point, j.point), dir) <= 0. {
            return None;
        }
        let (link, end) = self.visit_link(start, dir, s, step)?;
        let smooth = self.clip_smooth_visit(paths, ua, &end)?;
        let first = pair(k, r)?;
        let (left, tip) = self.visit_tail(first, exterior(first, t)?, step)?;
        let [a, _, b] = end.sectors[..] else {
            return None;
        };
        let second = pair(b, a)?;
        let d = link.last()?.tangent;
        let heading = scale(second.tangent, dot(second.tangent, d).signum());
        if dot(heading, d) < 0.99 {
            return None;
        }
        let (right, finish) = self.visit_tail(second, heading, step)?;
        let stations = link
            .iter()
            .chain(&left)
            .chain(&right)
            .copied()
            .collect::<Vec<_>>();
        if !crate::util::par::map_in_order(&stations, |&q| self.transition_clear(q))
            .into_iter()
            .all(|ok| ok)
        {
            return None;
        }
        Some(VisitFan {
            roots: [j, end, tip, finish],
            arms: [link, left, right],
            cross_arm,
            smooth,
        })
    }

    pub(super) fn multi_visits(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        net: Network,
        reach: f64,
    ) -> Network {
        let mut net = self.multi_cuts(paths, net, reach);
        let loose = loose_visits(&net);
        for &e in &loose {
            let open = |u: EndUse| net.ends[u.arc][u.last as usize].is_none();
            let s = end_seam(paths, e);
            let [Face(i), Face(j)] = s.sides.map(|h| h.generator) else {
                continue;
            };
            if !open(e) || s.kind != Crossing || i == j {
                continue;
            }
            let mut choices = vec![];
            for &u in &loose {
                if !open(u) || u.arc == e.arc {
                    continue;
                }
                let a = end_seam(paths, u);
                if a.kind != Smooth || norm(sub(s.point, a.point)) > self.size * 0.01 {
                    continue;
                }
                let u = match a.sides.map(|h| h.generator) {
                    [Face(x), Face(y)] if (x, y) == (i, j) => u,
                    [Face(x), Face(y)] if (x, y) == (j, i) => u.other(),
                    _ => continue,
                };
                for (ue, ua) in [(e, u), (e.other(), u.other())] {
                    if let Some(fan) = self.visit_fan(paths, ue, ua, reach) {
                        choices.push((ue, ua, fan))
                    }
                }
            }
            if choices.len() != 1 {
                continue;
            }
            let (ue, ua, fan) = choices.pop().unwrap();
            let [j, end, tip, finish] = fan.roots;
            let [link, first, second] = [0, 1, 2].map(|n| EndUse::at(2 * (paths.len() + n), 0));
            let mut vertices = net.vertices.clone();
            vertices.extend([
                (j, vec![ue, link, first]),
                (end, vec![ua, link.opposite(), second]),
                (tip, vec![first.opposite()]),
                (finish, vec![second.opposite()]),
            ]);
            paths.extend(fan.arms);
            if let Ok(next) = Network::assemble(paths, vertices) {
                paths[ue.arc] = fan.cross_arm;
                paths[ua.arc] = fan.smooth;
                net = next;
            } else {
                paths.truncate(link.arc)
            }
        }
        net
    }
}
// Avoid building proximity lists for the already sewn bulk of a sweep.
fn loose_visits(net: &Network) -> Vec<EndUse> {
    net.ends
        .iter()
        .flatten()
        .enumerate()
        .filter_map(|(idx, v)| v.is_none().then_some(EndUse::at(idx, 0)))
        .collect()
}

struct VisitFan {
    roots: [Junction; 4],
    arms: [Vec<Seam>; 3],
    cross_arm: Vec<Seam>,
    smooth: Vec<Seam>,
}
fn separation(a: Hit, b: Hit, c: Hit) -> Option<f64> {
    let [x, y, z] = [a, b, c].map(|h| h.args[2]);
    let gap = (x - y).abs().min((y - z).abs()).min((z - x).abs());
    (gap > 1e-10).then_some(gap * 0.25)
}
fn check_progress(env: &Envelope<'_>, prev: Seam, next: Seam, dir: V) -> Option<()> {
    let f = gap(next) / gap(prev);
    let d = sub(next.point, prev.point);
    if !(f > 0. && f < 1. && dot(d, dir) > 0.98 * norm(d)) {
        return None;
    }
    for h in next.sides {
        if env.contact_theta(h)? <= 0. {
            return None;
        }
    }
    Some(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn visit(time: f64) -> Hit {
        Hit {
            generator: Face(7),
            args: [0., 0., time],
            point: [0.; 3],
            normal: [0., 0., 1.],
            distance: 0.,
        }
    }

    #[test]
    fn identical_faces_require_disjoint_visit_times() {
        let [a, b, c] = [0.4, 0.41, 0.43].map(visit);
        let limit = separation(a, b, c).unwrap();
        assert!(separation(a, b, a).is_none());
        let q = Seam {
            point: a.point,
            kind: Crossing,
            sides: [a, b],
            tangent: [1., 0., 0.],
        };
        assert!(same_visits(
            q,
            Seam {
                sides: [visit(0.401), visit(0.409)],
                ..q
            },
            limit
        ));
        assert!(!same_visits(q, Seam { sides: [b, a], ..q }, limit));
        assert!(!same_visits(q, Seam { sides: [a, c], ..q }, limit));
    }

    #[test]
    fn trimming_front_preserves_opposite_end_and_side_order() {
        let path = [0., 1., 2.].map(|x| Seam {
            kind: Crossing,
            point: [x, 0., 0.],
            tangent: unit([1., x, 0.]),
            sides: [visit(0.3), visit(0.4)],
        });
        let u = EndUse::at(0, 1);
        let mut p = towards(&[path.to_vec()], u);
        assert!(gap(p[0]) > 0.);
        p.last_mut().unwrap().point = [0.5, 0., 0.];
        let back = restore(p, u).unwrap();
        assert_eq!(back[2].tangent, path[2].tangent);
        assert_eq!(back[2].point, path[2].point);
        assert_eq!(back[0].tangent, [1., 0., 0.]);
        assert_eq!(gap(back[0]), gap(path[0]));
    }
}
