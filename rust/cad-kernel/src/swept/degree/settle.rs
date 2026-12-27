//! What every other closer leaves loose, taken spot by spot.
//!
//! The ends of one corner are not always beside each other. Trims that run
//! almost the same way go on for a while under a cover too thin to be seen,
//! and one can pass the corner by many times the reach that corners are looked
//! for in. And beside a fold a tip can stand where its sheet turns faster than
//! any step from there resolves, when from a little further back it does not.
//! So the ends left at a spot are sewn from further apart, and then all that is
//! tried on a sweep is tried on the spot alone, from stations further back.
//! Neither makes a corner that the usual ones would not accept.
use super::*;
use std::collections::{BTreeMap, BTreeSet};

/// How far apart the loose ends of one spot are at most, of the usual reach.
const WIDE: f64 = 10.;
/// How far back the ends of a spot are set, of the usual reach.
const BACK: [f64; 4] = [0.1, 0.3, 0.6, 1.5];
/// The most loose ends that are taken for one spot.
const MANY: usize = 12;

impl Envelope<'_> {
    pub(in crate::swept::degree) fn settle(&self, paths: &mut Vec<Vec<Seam>>, net: Network, reach: f64) -> Result<Network, KernelError> {
        let net = self.without_creases(paths, net)?;
        let net = self.spliced(paths, net);
        let net = self.turned(paths, net, reach);
        let net = self.run_over(paths, net, reach)?;
        let net = self.far_corners(paths, net, WIDE * reach);
        let net = self.set_back(paths, net, reach)?;
        let net = self.knot_ends(paths, net, reach);
        let net = self.end_rims(paths, net, reach);
        let net = self.bridged(paths, net, WIDE * reach);
        let net = self.without_lenses(paths, net, reach)?;
        self.without_slivers(paths, net, reach)
    }

    /// Whether a contact that leaves a face over its edge is one of a crease
    /// that the source is not known to have: the contacts of the two faces run
    /// so near, and turn so little between them, that a smooth one lies within
    /// what the source is known to.
    fn faint_crease(&self, path: &[Seam], reach: f64) -> bool {
        let faint = |s: &Seam| {
            let (edge, face) = match s.sides.map(|h| h.generator) {
                [Generator::Edge(_), Generator::Face(j)] => (s.sides[0], j),
                [Generator::Face(j), Generator::Edge(_)] => (s.sides[1], j),
                _ => return None,
            };
            let Generator::Edge(i) = edge.generator else { return None };
            let other = self.tool.edge_uses(self.edges[i]).iter().map(|u| u.face.index()).find(|&k| k != face)?;
            let [u, _, t] = edge.args;
            let at = |k| self.coedge_contact(i, u, t, k, None, None).ok()?;
            let (a, b): (Seam, Seam) = (at(face)?, at(other)?);
            let apart = norm(sub(a.point, b.point));
            let turn = norm(sub(a.sides[1].normal, b.sides[1].normal));
            Some(apart < reach && turn < 1e-4 && apart * turn < self.source_threshold())
        };
        path[0].kind == SeamKind::Tangent && path.iter().all(|s| faint(s) == Some(true))
    }

    /// Without the trims of such creases that meet nothing at either end.
    fn without_creases(&self, paths: &mut Vec<Vec<Seam>>, net: Network) -> Result<Network, KernelError> {
        let lost = |i: &usize| net.ends[*i] == [None; 2] && self.faint_crease(&paths[*i], 0.01);
        let lost = (0..paths.len()).filter(lost).collect::<Vec<_>>();
        if lost.is_empty() {
            return Ok(net);
        }
        Network::without(paths, net.vertices, &lost)
    }

    /// Without the trims of such creases that come back to the corner they left.
    /// What else came there, and to the corners within reach, is sewn again.
    fn without_lenses(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network, reach: f64) -> Result<Network, KernelError> {
        let short = |p: &[Seam]| p.iter().all(|s| norm(sub(s.point, p[0].point)) < 0.1 * reach);
        let corner = |net: &Network, i: usize| net.ends[i][0].filter(|_| net.ends[i][0] == net.ends[i][1]);
        let mut i = 0;
        while i < paths.len() {
            let lens = corner(&net, i).filter(|_| short(&paths[i]) && self.faint_crease(&paths[i], reach));
            i += 1;
            let Some(at) = lens.map(|c| net.vertices[c].0.point) else { continue };
            let (mut some, mut kept) = (paths.clone(), net.vertices.clone());
            kept.retain(|(j, _)| norm(sub(j.point, at)) >= reach);
            let opened = Network::without(&mut some, kept, &[i - 1])?;
            let next = self.set_back(&mut some, opened, reach)?;
            if next.open_ends().len() <= net.open_ends().len() {
                (*paths, net) = (some, next);
                i = 0;
            }
        }
        Ok(net)
    }

    /// One trim that was followed from two starts, neither of them all the
    /// way, is one again: each part ends on the other.
    fn spliced(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network) -> Network {
        let same = |a: Seam, b: Seam| {
            a.kind == b.kind && (0..2).all(|k| a.sides[k].generator == b.sides[k].generator)
        };
        for u in net.open_ends() {
            for v in net.open_uses() {
                let (a, b) = (end_seam(paths, u), end_seam(paths, v));
                if u.arc == v.arc || !same(a, b) || !net.is_open(u) || !net.is_open(v) {
                    continue;
                }
                if !tracing::on(&paths[v.arc], &a) {
                    continue;
                }
                let path = &paths[u.arc];
                let Some(m) = path.windows(2).position(|w| tracing::on(w, &b)) else { continue };
                let step = scale(sub(path[m + 1].point, path[m].point), if u.last { 1. } else { -1. });
                if dot(step, outward(b, v)) > -0.8 * norm(step) {
                    continue;
                }
                let mut part = path.clone();
                if u.last {
                    part.truncate(m + 1);
                } else {
                    part.drain(..=m);
                }
                if part.is_empty() {
                    continue;
                }
                let old = std::mem::replace(&mut paths[u.arc], part);
                let corner = (Junction::at(b), vec![u, v.other()]);
                if !net.graft(paths, [corner], [], [(u, vec![b])]) {
                    paths[u.arc] = old;
                }
            }
        }
        net
    }

    /// A smooth trim that comes to rest, and goes on another way, is followed
    /// there by where it is on its edge: that has no turn.
    fn turned(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network, reach: f64) -> Network {
        let near = neighbours(paths, reach);
        for u in net.open_ends() {
            if end_seam(paths, u).kind != SeamKind::Smooth || !net.is_open(u) {
                continue;
            }
            let ends = near[u.end()].iter().flat_map(|&e| [EndUse::at(e, 0), EndUse::at(e, 1)]);
            let ends = ends.filter(|v| v.arc != u.arc && net.is_open(*v)).collect::<Vec<_>>();
            if let Some((v, arc)) = ends.into_iter().find_map(|v| Some((v, self.turn(paths, u, v, reach)?))) {
                net.join(paths, u, v, &arc);
            }
        }
        net
    }

    /// The stations of an edge's smooth contact between two loose ends of it.
    fn turn(&self, paths: &[Vec<Seam>], u: EndUse, v: EndUse, reach: f64) -> Option<Vec<Seam>> {
        const N: usize = 32;
        let (a, b) = (end_seam(paths, u), end_seam(paths, v));
        let names = a.sides.map(|h| h.generator);
        let [Generator::Face(i), Generator::Face(j)] = names else { return None };
        if b.kind != SeamKind::Smooth || b.sides.map(|h| h.generator) != names {
            return None;
        }
        // How far along its edge each end is, and that it comes from beyond.
        let along = |z: EndUse, s: Seam| {
            let p = &paths[z.arc];
            let before = p[if z.last { p.len() - 2 } else { 1 }];
            let ((id, x), (other, y)) = (self.transition_edge(s)?, self.transition_edge(before)?);
            (id == other).then_some((id, x, x - y))
        };
        let ((id, l, from), (other, r, back)) = (along(u, a)?, along(v, b)?);
        if id != other || !((r - l) * from > 0. && (l - r) * back > 0.) {
            return None;
        }
        let at = |k: usize| {
            let w = k as f64 / N as f64;
            let t = a.sides[0].args[2] * (1. - w) + b.sides[0].args[2] * w;
            let q = self.coedge_contact(id.index(), l + (r - l) * w, t, i, Some(j), None).ok()??;
            let clear = q.sides.iter().all(|&h| self.contact_theta(h).is_some_and(|x| x > 0.)) && self.transition_clear(q);
            (clear && q.sides[1].generator == names[1]).then_some(q)
        };
        let mut arc = vec![a];
        for q in crate::util::par::indices(N - 1, |k| at(k + 1)) {
            arc.push(q?);
        }
        arc.push(b);
        let steps = arc.windows(2).map(|w| norm(sub(w[1].point, w[0].point)));
        let len = steps.clone().sum::<f64>();
        let steady = |w: &[Seam]| {
            let turn = (0..2).map(|k| dot(w[0].sides[k].normal, w[1].sides[k].normal)).fold(1., f64::min);
            turn > 0.999 && (w[0].sides[0].args[2] - w[1].sides[0].args[2]).abs() < 1e-4 * (self.span[1] - self.span[0])
        };
        if len > reach || steps.fold(0., f64::max) > 8. * len / N as f64 || !arc.windows(2).all(steady) {
            return None;
        }
        order::direct(&mut arc)?;
        Some(arc)
    }

    /// A smooth trim that ends at a faint crease goes on over it where another
    /// trace of it did.
    fn run_over(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network, reach: f64) -> Result<Network, KernelError> {
        for spot in spots(paths, &net, reach) {
            let ends = Self::left_at(paths, &net, &spot);
            let some = ends.iter().map(|u| u.arc).collect::<BTreeSet<_>>();
            let some = some.into_iter().map(|i| paths[i].clone()).collect::<Vec<_>>();
            if some.is_empty() {
                continue;
            }
            let local = self.sew_with_returns(&some, reach, 8. * reach)?;
            let mut starts = self.departures(&some, &local, reach);
            starts.extend(ends.iter().flat_map(|&u| self.reveal(end_seam(paths, u), reach)));
            starts.retain(|s| s.kind == SeamKind::Smooth);
            let mut led = Vec::<Seam>::new();
            for s in starts {
                let known = |q: &Seam| {
                    let names = |q: &Seam| q.sides.map(|h| h.generator);
                    let [a, b] = names(q);
                    (names(&s) == [a, b] || names(&s) == [b, a]) && norm(sub(q.point, s.point)) < reach
                };
                if !led.iter().any(known) {
                    led.push(s);
                }
            }
            for v in tracing::followed(self, &led) {
                if let Some((p, n)) = self.over_crease(paths, &net, &v, reach) {
                    (*paths, net) = (p, n);
                }
            }
        }
        Ok(net)
    }

    fn over_crease(&self, paths: &[Vec<Seam>], net: &Network, v: &[Seam], reach: f64) -> Option<tracing::Tracing> {
        let names = v[0].sides.map(|h| h.generator);
        for u in (0..4 * paths.len()).map(|k| EndUse::at(k / 2, k % 2)) {
            let s = end_seam(paths, u);
            if net.is_open(u) || s.kind != v[0].kind || s.sides.map(|h| h.generator) != names {
                continue;
            }
            // Where the trace comes past the end, and where it was before.
            let path = &paths[u.arc];
            let back = |k: usize| &path[if u.last { path.len() - 1 - k } else { k }];
            let before = (0..path.len()).map(back).find(|q| norm(sub(q.point, s.point)) > 4. * reach);
            let past = |w: &[Seam]| {
                let d = sub(w[1].point, w[0].point);
                let q = (dot(sub(s.point, w[0].point), d) / dot(d, d)).clamp(0., 1.);
                let near = norm(sub(s.point, add(w[0].point, scale(d, q)))) < 0.05 * norm(d) + 0.1 * reach;
                near && (w[0].sides[0].args[2] - s.sides[0].args[2]).abs() < 1e-3 * (self.span[1] - self.span[0])
            };
            let Some(m) = v.windows(2).position(past) else { continue };
            let Some(l) = before.and_then(|q| v.windows(2).position(|w| tracing::on(w, q))) else { continue };
            let off = |q: &&Seam| norm(sub(q.point, s.point)) > 0.1 * reach;
            let part = match l <= m {
                true => v[m + 1..].iter().skip_while(|q| !off(q)).copied().collect::<Vec<_>>(),
                false => v[..=m].iter().rev().skip_while(|q| !off(q)).copied().collect(),
            };
            if part.is_empty() {
                continue;
            }
            // All that meets the end there, and what that meets.
            let mut lost = BTreeSet::new();
            let mut corners = BTreeSet::from([net.ends[u.arc][usize::from(u.last)]?]);
            let mut next = corners.clone();
            while let Some(c) = next.pop_first() {
                for z in &net.vertices[c].1 {
                    if (z.arc, z.last) != (u.arc, u.last) && lost.insert(z.arc) {
                        let more = net.ends[z.arc].iter().flatten().filter(|c| corners.insert(**c));
                        next.extend(more.copied().collect::<Vec<_>>());
                    }
                }
                if lost.len() > 4 {
                    break;
                }
            }
            if lost.contains(&u.arc) || lost.len() > 4 || !lost.iter().all(|&i| self.faint_crease(&paths[i], reach)) {
                continue;
            }
            let mut all = paths.to_vec();
            extend_path(&mut all, u, part);
            let kept = net.vertices.iter().enumerate().filter(|(c, _)| !corners.contains(c));
            let kept = kept.map(|(_, x)| x.clone()).collect();
            let lost = lost.into_iter().collect::<Vec<_>>();
            let Ok(next) = Network::without(&mut all, kept, &lost) else { continue };
            if tracing::improves(net, &next) {
                return Some((all, next));
            }
        }
        None
    }

    /// Corners of loose ends that are up to `reach` apart.
    fn far_corners(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network, reach: f64) -> Network {
        let mut near = neighbours(paths, reach);
        near.iter_mut().for_each(|v| v.retain(|&e| net.is_open(EndUse::at(e, 0))));
        let open = net.open_ends();
        let found = crate::util::par::indices(open.len(), |i| {
            let u = open[i];
            let mut search = FanSearch { env: self, paths, reach, budget: 256, found: vec![] };
            search.visit(&mut vec![u], &near[u.end()]);
            search.found
        });
        let mut found = found.into_iter().flatten().collect::<Vec<_>>();
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (_, corner, fan) in found {
            let fits = (0..fan.len()).all(|k| self.ends_at(paths, &corner, &fan, k, reach / WIDE));
            if fits && fan.iter().all(|&u| net.is_open(u)) {
                net.graft_clipped(paths, [(corner, fan)], []);
            }
        }
        net
    }

    /// Whether arm k of a fan comes to its corner along itself: on over an
    /// exposed stretch, or back over one that another sector covers.
    /// Nothing more is asked of one that is no more than `near` short of it.
    fn ends_at(&self, paths: &[Vec<Seam>], corner: &Junction, fan: &[EndUse], k: usize, near: f64) -> bool {
        let s = end_seam(paths, fan[k]);
        let d = sub(corner.point, s.point);
        let along = dot(d, outward(s, fan[k]));
        if norm(d) <= self.source_threshold() {
            return true;
        }
        if along.abs() < 0.95 * norm(d) {
            return false;
        }
        if along > 0. {
            let shown = |k: usize| {
                let q = self.advance_unseen(s, 0.25 * k as f64 * dot(d, s.tangent));
                q.is_some_and(|q| !self.over(q.point))
            };
            return along <= near || (1..4).all(shown);
        }
        // The tip is under a sheet that goes through the corner.
        let n = corner.sectors.len();
        let covers = |c: usize| {
            let h = corner.sectors[c];
            let apart = |own: usize| (h.args[2] - corner.sectors[own].args[2]).abs() > 1e-9;
            c != k && c != (k + 1) % n && apart(k) && apart((k + 1) % n) && dot(h.normal, d) > 0.
        };
        (0..n).any(covers)
    }

    /// Where the contact of a sheet comes to an inner knot of it just at the
    /// first or the last pose, the sheet turns back there with no fold: how it
    /// bends changes at the knot. The rim of the face and the crossing that
    /// goes on from it end where the knot has the contact at that pose.
    fn knot_ends(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network, reach: f64) -> Network {
        let near = neighbours(paths, reach);
        for u in net.open_uses() {
            if end_seam(paths, u).kind != SeamKind::Cap || !net.is_open(u) {
                continue;
            }
            let ends = near[u.end()].iter().flat_map(|&e| [EndUse::at(e, 0), EndUse::at(e, 1)]);
            let ends = ends.filter(|&v| net.is_open(v)).collect::<Vec<_>>();
            let found = ends.into_iter().find_map(|v| Some((v, self.knot_end(paths, u, v)?)));
            if let Some((v, corner)) = found {
                let tail = |z: EndUse| {
                    let s = end_seam(paths, z);
                    let at = if s.sides[0].generator == corner.sides[0].generator { corner.sides } else { [corner.sides[1], corner.sides[0]] };
                    (z, vec![Seam { point: corner.point, sides: at, ..s }])
                };
                let tails = [tail(u), tail(v.other())];
                net.graft(paths, [(Junction::at(corner), vec![u, v.other()])], [], tails);
            }
        }
        net
    }

    fn knot_end(&self, paths: &[Vec<Seam>], u: EndUse, v: EndUse) -> Option<Seam> {
        let (a, b) = (end_seam(paths, u), end_seam(paths, v));
        let names = a.sides.map(|h| h.generator);
        let ([Generator::Face(i), Generator::Start(j) | Generator::End(j)], SeamKind::Crossing) = (names, b.kind) else {
            return None;
        };
        if i != j || b.sides.map(|h| h.generator) != names {
            return None;
        }
        let Surface::BSpline(_, net) = &self.tool.faces()[i].surface else { return None };
        let (h, t) = (a.sides[0], a.sides[0].args[2]);
        let m = self.pose(t)?;
        let knots = [&net.uknots, &net.vknots];
        let on = |k: usize| {
            let near = |x: f64| knots[k].iter().copied().min_by(|p, q| (p - x).abs().total_cmp(&(q - x).abs()));
            let range = knots[k].last()? - knots[k].first()?;
            let knot = near(h.args[k])?;
            let at = [a, b].iter().all(|s| (s.sides[0].args[k] - knot).abs() < 1e-5 * range);
            (at && knot > *knots[k].first()? && knot < *knots[k].last()?).then_some((k, knot, range))
        };
        let (k, knot, range) = on(0).or_else(|| on(1))?;
        // Just on either side of the knot, where the contact is at that pose.
        let side = |sign: f64| {
            let mut args = h.args;
            args[k] = knot + sign * 1e-9 * range;
            for _ in 0..20 {
                let (p, x, y, w, g) = self.contact(i, args, m)?;
                let step = dot(cross(x, y), w) / g[1 - k];
                args[1 - k] -= step;
                if !step.is_finite() {
                    return None;
                }
                if step.abs() * norm([x, y][1 - k]) < self.tol {
                    let hit = Hit { args, point: m.point(p), ..h };
                    return Some((hit, self.contact_theta(hit)?));
                }
            }
            None
        };
        let ((l, x), (r, y)) = (side(-1.)?, side(1.)?);
        let gap = norm(sub(l.point, r.point));
        let ahead = |s: Seam, z: EndUse| {
            let d = sub(l.point, s.point);
            norm(d) < 2. * self.source_threshold() || dot(d, outward(s, z)) > 0.9 * norm(d)
        };
        // One side can have the contact further along the knot, but no higher.
        let rise = dot(sub(l.point, r.point), h.normal).abs();
        if x * y >= 0. || rise > self.source_threshold() || gap > 1e-4 || !ahead(a, u) || !ahead(b, v) {
            return None;
        }
        let point = scale(add(l.point, r.point), 0.5);
        let cap = self.lift(Hit { args: [l.args[0], l.args[1], t], ..a.sides[1] }, point, a.sides[1].normal)?;
        Some(Seam { point, sides: [l, cap], ..a })
    }

    /// At the first and the last pose two faces side by side share the whole of
    /// their edge, and what shows of it can be shorter than any step. So where
    /// loose ends come to such an edge, it is laid between them.
    fn end_rims(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network, reach: f64) -> Network {
        for spot in spots(paths, &net, 2. * reach) {
            let ends = Self::left_at(paths, &net, &spot);
            if ends.len() < 3 || ends.len() > MANY {
                continue;
            }
            let tips = ends.iter().map(|&u| end_seam(paths, u)).collect::<Vec<_>>();
            let mut caps = BTreeMap::new();
            for h in tips.iter().flat_map(|s| s.sides) {
                if matches!(h.generator, Generator::Start(_) | Generator::End(_)) {
                    caps.entry(h.generator).or_insert(h);
                }
            }
            let caps = caps.into_values().collect::<Vec<_>>();
            let pairs = (0..caps.len()).flat_map(|i| (0..i).map(move |j| (j, i)));
            let rims = pairs.flat_map(|(i, j)| self.rims_between([caps[i], caps[j]], &tips, reach));
            let rims = rims.filter(|p| !paths.iter().any(|q| same_pair(q, p) && tracing::on(q, &p[p.len() / 2])));
            let rims = rims.collect::<Vec<_>>();
            if rims.is_empty() || rims.len() > 4 {
                continue;
            }
            // All of them, then ever fewer.
            let mut some = (1..1_usize << rims.len()).collect::<Vec<_>>();
            some.sort_by_key(|k| std::cmp::Reverse(k.count_ones()));
            let sewn = some.into_iter().find_map(|k| {
                let more = (0..rims.len()).filter(|i| k >> i & 1 == 1).map(|i| rims[i].clone()).collect();
                self.sewn_from(paths, &net, &ends, more, 0., reach)
            });
            if let Some((p, n)) = sewn {
                (*paths, net) = (p, n);
            }
        }
        net
    }

    /// What shows of the edges two faces share at one end of the motion, from
    /// each of the `tips` that comes to one to the next.
    fn rims_between(&self, caps: [Hit; 2], tips: &[Seam], reach: f64) -> Vec<Vec<Seam>> {
        const N: usize = 8;
        let faces = caps.map(|h| match h.generator {
            Generator::Start(i) | Generator::End(i) => i,
            _ => unreachable!("only faces at the ends of the motion"),
        });
        let Some(m) = self.pose(caps[0].args[2]).filter(|_| caps[0].args[2] == caps[1].args[2]) else { return vec![] };
        let edges = self.tool.faces()[faces[0]].loops.iter().flatten().map(|c| c.edge);
        let edges = edges.filter(|&e| self.tool.edge_uses(e).iter().any(|u| u.face.index() == faces[1]));
        let mut out = vec![];
        for id in edges.collect::<BTreeSet<_>>() {
            let e = self.tool.edge(id);
            let EdgeCurve::Curve(c) = &e.curve else { continue };
            let at = |s: &Seam| boundary::nearest(e, m.inverse().point(s.point)).filter(|x| x.1 < 0.1 * reach).map(|x| x.0);
            let mut stops = tips.iter().filter_map(at).collect::<Vec<_>>();
            stops.sort_by(f64::total_cmp);
            for w in stops.windows(2) {
                let point = |k: usize| m.point(c.d1(w[0] + (w[1] - w[0]) * (k as f64 / N as f64)).0);
                if norm(sub(point(N), point(0))) < 0.01 * reach {
                    continue;
                }
                let station = |k| {
                    let q = self.untrimmed_boundary(caps, point(k)).ok()??;
                    (k == 0 || k == N || !self.over(q.point)).then_some(q)
                };
                let rim = (0..=N).map(station).collect::<Option<Vec<_>>>();
                out.extend(rim.and_then(|mut p| order::direct(&mut p).map(|()| p)));
            }
        }
        out
    }

    /// Two loose ends of one trim that face each other, joined where nothing
    /// covers what is between them. The lines that a step looks along can fail
    /// to tell what they pass where two sheets lie almost along each other.
    fn bridged(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network, reach: f64) -> Network {
        let near = neighbours(paths, reach);
        for u in net.open_ends() {
            let ends = near[u.end()].iter().flat_map(|&e| [EndUse::at(e, 0), EndUse::at(e, 1)]);
            for v in ends.collect::<Vec<_>>() {
                if !net.is_open(u) || !net.is_open(v) {
                    continue;
                }
                if let Some(arc) = self.bridge(end_seam(paths, u), u, end_seam(paths, v), v) {
                    net.join(paths, u, v, &arc);
                }
            }
        }
        net
    }

    fn bridge(&self, a: Seam, u: EndUse, b: Seam, v: EndUse) -> Option<Vec<Seam>> {
        let d = sub(b.point, a.point);
        let len = norm(d);
        if a.kind != b.kind
            || (0..2).any(|k| a.sides[k].generator != b.sides[k].generator)
            || dot(d, outward(a, u)) < 0.9 * len
            || dot(d, outward(b, v)) > -0.9 * len
        {
            return None;
        }
        let n = ((len / 0.004).ceil() as usize).max(4);
        let step = len / n as f64 * if u.last { 1. } else { -1. };
        let mut arc = vec![a];
        for _ in 1..n {
            let s = *arc.last()?;
            let q = self.advance_unseen(s, step)?;
            if self.over(q.point) || dot(q.tangent, s.tangent) < 0.9 {
                return None;
            }
            arc.push(q);
        }
        let last = arc.last()?;
        if norm(sub(b.point, last.point)) > 1.5 * step.abs() || !tracing::same_visit(last, &b) {
            return None;
        }
        arc.push(b);
        Some(arc)
    }

    /// Without the short trims that nothing meets at either end, with no other
    /// loose end near, where they rise above another sheet by no more than the
    /// source is known to.
    fn without_slivers(&self, paths: &mut Vec<Vec<Seam>>, net: Network, reach: f64) -> Result<Network, KernelError> {
        let near = neighbours(paths, reach);
        let faint = |s: &Seam| {
            let up = normalised(add(s.sides[0].normal, s.sides[1].normal))?;
            let sheets = self.events(s.point, up).ok()?;
            Some(sheets.iter().any(|h| {
                let own = |q: &Hit| q.generator == h.generator && (q.args[2] - h.args[2]).abs() < 1e-7 * (self.span[1] - self.span[0]);
                h.distance.abs() < 4. * self.source_threshold() && !s.sides.iter().any(own)
            }))
        };
        let sliver = |i: &usize| {
            let mut others = near[2 * i].iter().chain(&near[2 * i + 1]).filter(|&&e| e / 2 != *i);
            net.ends[*i] == [None; 2]
                && paths[*i].windows(2).map(|w| norm(sub(w[1].point, w[0].point))).sum::<f64>() < reach
                && !others.any(|&e| net.is_open(EndUse::at(e, 0)))
                && paths[*i].iter().all(|s| faint(s) == Some(true))
        };
        let lost = (0..paths.len()).filter(sliver).collect::<Vec<_>>();
        if lost.is_empty() {
            return Ok(net);
        }
        Network::without(paths, net.vertices, &lost)
    }

    /// Each spot with loose ends sewn alone, from stations further back.
    fn set_back(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network, reach: f64) -> Result<Network, KernelError> {
        for spot in spots(paths, &net, WIDE * reach) {
            let ends = Self::left_at(paths, &net, &spot);
            if ends.len() < 2 || ends.len() > MANY {
                continue;
            }
            for back in BACK {
                if let Some((p, n)) = self.sewn_from(paths, &net, &ends, vec![], back * reach, reach) {
                    (*paths, net) = (p, n);
                    break;
                }
            }
        }
        Ok(net)
    }

    /// The loose ends that a spot has left. Closing an earlier one may have
    /// given the arcs other numbers.
    fn left_at(paths: &[Vec<Seam>], net: &Network, spot: &[V]) -> Vec<EndUse> {
        let mut ends = net.open_ends();
        ends.retain(|&u| spot.contains(&end_seam(paths, u).point));
        ends
    }

    /// The network with the loose `ends`, and the trims `more`, closed by what
    /// they come to when the ends are first set back.
    fn sewn_from(
        &self,
        paths: &[Vec<Seam>],
        net: &Network,
        ends: &[EndUse],
        more: Vec<Vec<Seam>>,
        back: f64,
        reach: f64,
    ) -> Option<tracing::Tracing> {
        let mut arcs = BTreeMap::new();
        for u in ends {
            let p = arcs.entry(u.arc).or_insert_with(|| paths[u.arc].clone());
            if back > 0. {
                *p = self.eased(p, u.last, back)?;
            }
        }
        let some = arcs.values().cloned().chain(more).collect::<Vec<_>>();
        let (sewn, local) = tracing::sewn(self, some, reach).ok()?;
        // Only the far ends of the arcs are loose, and each is still there.
        let near = ends.iter().map(|u| (u.arc, u.last)).collect::<BTreeSet<_>>();
        let far = arcs.keys().flat_map(|&i| [(i, false), (i, true)]).filter(|e| !near.contains(e));
        let mut left = local.open_ends();
        let mut moved = BTreeMap::new();
        let first = paths.len() - arcs.len();
        for (i, last) in far {
            let s = end_seam(paths, EndUse { arc: i, last, side: 0 });
            let names = s.sides.map(|h| h.generator);
            let same = |u: &EndUse| {
                let q = end_seam(&sewn, *u);
                let turned = q.sides.map(|h| h.generator) != names;
                let q = if turned { end_seam(&sewn, u.other()) } else { q };
                (q.point == s.point && q.kind == s.kind && q.sides.map(|h| (h.generator, h.args)) == s.sides.map(|h| (h.generator, h.args)))
                    .then_some(turned)
            };
            let k = left.iter().position(|u| same(u).is_some())?;
            let u = left.swap_remove(k);
            moved.insert((i, last), (EndUse { arc: first + u.arc, ..u }, same(&u)?));
        }
        if !left.is_empty() && back > 0. {
            return None;
        }
        let kept = (0..paths.len()).filter(|i| !arcs.contains_key(i)).collect::<Vec<_>>();
        let mut vertices = net.vertices.clone();
        for u in vertices.iter_mut().flat_map(|(_, fan)| fan) {
            *u = match moved.get(&(u.arc, u.last)) {
                Some(&(v, turned)) => EndUse { side: u.side ^ usize::from(turned), ..v },
                None => EndUse { arc: kept.binary_search(&u.arc).ok()?, ..*u },
            };
        }
        vertices.extend(local.vertices.into_iter().map(|(j, fan)| {
            (j, fan.into_iter().map(|u| EndUse { arc: first + u.arc, ..u }).collect())
        }));
        let mut all = kept.iter().map(|&i| paths[i].clone()).collect::<Vec<_>>();
        all.extend(sewn);
        let sew = |v: &[(Junction, Vec<EndUse>)]| {
            let next = Network::assemble(&all, v.to_vec()).ok()?;
            tracing::improves(net, &next).then_some(next)
        };
        let next = sew(&vertices).or_else(|| {
            // At a pinch both visits of a sheet are at one place, and nothing
            // there tells which of them is beside which arm. The rest does.
            let own = |u: &EndUse| end_seam(&all, *u).sides.map(|h| h.generator);
            let turns = (net.vertices.len()..vertices.len()).flat_map(|v| (0..vertices[v].1.len()).map(move |k| (v, k)));
            turns.filter(|&(v, k)| matches!(own(&vertices[v].1[k]), [a, b] if a == b)).find_map(|(v, k)| {
                let mut other = vertices.clone();
                other[v].1[k].side ^= 1;
                sew(&other)
            })
        })?;
        Some((all, next))
    }

    /// An arc that ends `back` short of its first or last station.
    fn eased(&self, path: &[Seam], last: bool, back: f64) -> Option<Vec<Seam>> {
        let mut p = path.to_vec();
        if !last {
            p.reverse();
        }
        let sign = if last { 1. } else { -1. };
        let tip = p.last()?.point;
        let off = |s: &Seam| norm(sub(s.point, tip));
        while p.len() > 1 && off(p.last()?) < back {
            p.pop();
        }
        for _ in 0..40 {
            let s = *p.last()?;
            let left = off(&s) - back;
            if left < 0.1 * back {
                break;
            }
            let steps = (0..12).map(|k| left * 0.5_f64.powi(k));
            let next = steps.map(|ds| self.advance(s, sign * ds)).find_map(|q| q.ok().flatten())?;
            if off(&next) >= off(&s) {
                break;
            }
            p.push(next);
        }
        if p.len() < 2 || off(p.last()?) < 0.5 * back {
            return None;
        }
        if !last {
            p.reverse();
        }
        Some(p)
    }
}

/// Whether two arcs are between the same two sheets.
fn same_pair(p: &[Seam], q: &[Seam]) -> bool {
    let [a, b] = p[0].sides.map(|h| h.generator);
    let names = q[0].sides.map(|h| h.generator);
    names == [a, b] || names == [b, a]
}

/// The loose ends within reach of each other, from one to the next.
fn spots(paths: &[Vec<Seam>], net: &Network, reach: f64) -> Vec<Vec<V>> {
    let near = neighbours(paths, reach);
    let open = |e: usize| net.is_open(EndUse::at(e, 0));
    let mut seen = vec![false; near.len()];
    let mut out = vec![];
    for i in 0..near.len() {
        if seen[i] || !open(i) {
            continue;
        }
        seen[i] = true;
        let mut spot = vec![i];
        let mut k = 0;
        while k < spot.len() {
            for &j in &near[spot[k]] {
                if open(j) && !std::mem::replace(&mut seen[j], true) {
                    spot.push(j);
                }
            }
            k += 1;
        }
        out.push(spot.into_iter().map(|e| end_seam(paths, EndUse::at(e, 0)).point).collect());
    }
    out
}
