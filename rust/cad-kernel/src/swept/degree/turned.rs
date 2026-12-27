//! Where the sheet of a moving edge turns over.
//!
//! At the pinch of an edge's crossing with itself the motion runs along the
//! edge, so neither of its faces moves through itself there and the contact
//! of each with the edge passes through that very point. Beyond it the edge
//! sweeps with its two faces exchanged. The sheet is therefore two regions
//! that touch at the pinch, never one with a neck, and an exposed contact
//! has to be parted there. See lean/Swallowtail.lean.
//!
//! Where the edge's sheet does not cross itself in sight, both contacts are
//! exposed through the point, and nothing else is there: two trims cross on one
//! sheet. It shows where one of its faces goes forward and the other back, and
//! that is in two opposite quarters about the point.
use super::resolve::split_at;
use super::*;
use Generator::{Edge, Face};
use SeamKind::{Boundary, Crossing, Tangent};

impl Envelope<'_> {
    /// Part every contact at the pinch it passes through.
    pub(in crate::swept::degree) fn part_at_pinches(&self, (mut paths, mut net): Tracing) -> Result<Tracing, KernelError> {
        for id in 0..net.vertices.len() {
            let next = match net.vertices[id].1.len() {
                1 => self.part_pinch(&paths, &net, id),
                2 => self.part_corner(&paths, &net, id),
                _ => None,
            };
            let Some((p, vertices)) = next else { continue };
            if let Ok(n) = Network::assemble(&p, vertices) {
                if n.wires.iter().all(|w| w.closed) {
                    (paths, net) = (p, n);
                }
            }
        }
        while let Some((p, n)) = self.part_crossed(&paths, &net) {
            (paths, net) = (p, n);
        }
        Ok((net.clipped(&paths)?, net))
    }

    /// Two contacts of one edge parted where they cross, the edge going along
    /// itself there, and its sheet with them.
    fn part_crossed(&self, paths: &[Vec<Seam>], net: &Network) -> Option<Tracing> {
        let contact = |p: &[Seam]| match p[0].sides.map(|h| h.generator) {
            [Edge(i), Face(j)] if p[0].kind == Tangent => Some((i, j)),
            _ => None,
        };
        let on: Vec<_> = paths.iter().enumerate().filter_map(|(a, p)| Some((a, contact(p)?))).collect();
        for (n, &(a, (i, j))) in on.iter().enumerate() {
            for &(b, (e, k)) in &on[n + 1..] {
                if e != i || k == j {
                    continue;
                }
                for [u, t] in self.chart_crossings(i, &paths[a], &paths[b]) {
                    let parted = self.part_both(paths, net, [a, b], (i, u, t));
                    if parted.is_some() {
                        return parted;
                    }
                }
            }
        }
        None
    }

    /// Where two contacts of an edge cross in its own parameter and time.
    fn chart_crossings(&self, i: usize, a: &[Seam], b: &[Seam]) -> Vec<[f64; 2]> {
        let e = self.tool.edge(self.edges[i]);
        let period = e.t[1] - e.t[0];
        let mut out = vec![];
        for v in a.windows(2) {
            let near = |u: f64, to: f64| u - if e.closed() { period * ((u - to) / period).round() } else { 0. };
            let [p, q] = [v[0], v[1]].map(|s| s.sides[0].args);
            let q = [near(q[0], p[0]), q[2]];
            for w in b.windows(2) {
                let [r, s] = [w[0], w[1]].map(|s| [near(s.sides[0].args[0], p[0]), s.sides[0].args[2]]);
                let side = |x: [f64; 2], from: [f64; 2], to: [f64; 2]| {
                    (to[0] - from[0]) * (x[1] - from[1]) - (to[1] - from[1]) * (x[0] - from[0])
                };
                let p = [p[0], p[2]];
                let (x, y) = (side(r, p, q), side(s, p, q));
                if x * y < 0. && side(p, r, s) * side(q, r, s) < 0. {
                    let f = x / (x - y);
                    out.push([r[0] + f * (s[0] - r[0]), r[1] + f * (s[1] - r[1])]);
                }
            }
        }
        out
    }

    fn part_both(&self, paths: &[Vec<Seam>], net: &Network, arcs: [usize; 2], (i, u, t): (usize, f64, f64)) -> Option<Tracing> {
        let (u, t, point) = self.along_itself(i, u, t)?;
        // One that ends there is parted already.
        let ends = |a: usize| [paths[a][0], paths[a][paths[a].len() - 1]];
        if arcs.into_iter().flat_map(ends).any(|s| norm(sub(s.point, point)) < self.shortest_pinch(true)) {
            return None;
        }
        let own = paths[arcs[0]][0].sides[0];
        let pinch = Hit { point, args: [u, 0., t], distance: 0., ..own };
        let [x, y] = arcs.map(|a| self.contact_through(&paths[a], pinch));
        let ((k, x), (l, y)) = (x?, y?);
        let [a, b] = [(arcs[0], k), (arcs[1], l)].map(|(a, k)| [paths[a][k], paths[a][k + 1]]);
        // On the contact of either face the other goes forward on one side of
        // the point and back on the other, and the sheet is between the halves
        // where the two do not do the same.
        let [a0, a1, b0, b1] = self.speed_orders([a[0], a[1], b[0], b[1]])?;
        if !(a0 * a1 < 0. && b0 * b1 < 0.) {
            return None;
        }
        let (mut paths, mut net) = (paths.to_vec(), net.clone());
        let a = split_at(&mut paths, &mut net, arcs[0], k, x);
        net = Network::assemble(&paths, net.vertices).ok()?;
        let b = split_at(&mut paths, &mut net, arcs[1], l, y);
        let beside = usize::from(a0 * b0 < 0.);
        let hit = |s: Seam| Hit { normal: s.sides[0].normal, ..pinch };
        let sectors = vec![hit(paths[arcs[0]][k]), x.sides[1], hit(paths[a[1].arc][1]), y.sides[1]];
        let fan = vec![a[0], a[1].other(), b[1 - beside], b[beside].other()];
        let gap = [x, y].map(|s| norm(sub(s.point, point))).into_iter().fold(0., f64::max);
        net.vertices.push((Junction { point, sectors, gap }, fan));
        let net = Network::assemble(&paths, net.vertices).ok()?;
        net.wires.iter().all(|w| w.closed).then_some((paths, net))
    }

    /// The contact of an edge at a pinch of its own, and the station of the
    /// trace it comes after.
    fn contact_through(&self, path: &[Seam], pinch: Hit) -> Option<(usize, Seam)> {
        let [Edge(i), Face(j)] = path[0].sides.map(|h| h.generator) else { return None };
        if path[0].kind != Tangent || Edge(i) != pinch.generator {
            return None;
        }
        let [u, _, t] = pinch.args;
        let near = 0.01 * (self.span[1] - self.span[0]);
        let e = self.tool.edge(self.edges[i]);
        // Two stations of a closed edge are the short way round from one another.
        let past = |v: f64| {
            let period = e.t[1] - e.t[0];
            v - u - if e.closed() { period * ((v - u) / period).round() } else { 0. }
        };
        let k = path.windows(2).position(|w| {
            let [a, b] = [w[0], w[1]].map(|s| s.sides[0].args);
            let (x, y) = (past(a[0]), past(b[0]));
            let short = !e.closed() || (x - y).abs() < 0.5 * (e.t[1] - e.t[0]);
            let about = (a[2] - t).abs().max((b[2] - t).abs()) < near || (a[2] - t) * (b[2] - t) <= 0.;
            x * y <= 0. && x != y && short && about
        })?;
        let mut s = self.coedge_contact(i, u, t, j, None, None).ok()??;
        if norm(sub(s.point, pinch.point)) > self.shortest_pinch(true) {
            return None;
        }
        s.kind = Tangent;
        let way = sub(path[k + 1].point, path[k].point);
        s.tangent = scale(s.tangent, if dot(s.tangent, way) < 0. { -1. } else { 1. });
        for (h, old) in s.sides.iter_mut().zip(path[k].sides) {
            h.normal = scale(h.normal, if dot(h.normal, old.normal) < 0. { -1. } else { 1. });
        }
        Some((k, s))
    }

    fn part_pinch(&self, paths: &[Vec<Seam>], net: &Network, id: usize) -> Option<Parted> {
        let (joint, fan) = &net.vertices[id];
        let c = fan[0];
        let line = &paths[c.arc];
        if line[0].kind != Crossing || line[0].sides[0].generator != line[0].sides[1].generator {
            return None;
        }
        let pinch = joint.sectors[0];
        let (arc, (k, s)) = paths.iter().enumerate().find_map(|(i, p)| Some((i, self.contact_through(p, pinch)?)))?;
        // Each half of the contact bounds the visit that has the same face
        // in front.
        let beside = line[if c.last { line.len() - 2 } else { 1 }];
        let mut turned = beside;
        turned.sides.swap(0, 1);
        let [x, y, v, w] = self.speed_orders([paths[arc][k], paths[arc][k + 1], beside, turned])?;
        if !(x * y < 0. && v * w < 0.) {
            return None;
        }
        let small = usize::from(x * v > 0.);
        let (mut paths, mut net) = (paths.to_vec(), net.clone());
        let halves = split_at(&mut paths, &mut net, arc, k, s);
        let hit = |side: usize| Hit { normal: beside.sides[side].normal, ..pinch };
        let sectors = vec![hit(1 - small), s.sides[1], hit(small)];
        let fan = vec![halves[0], halves[1].other(), EndUse { side: small, ..c }];
        let gap = norm(sub(s.point, pinch.point));
        net.vertices[id] = (Junction { point: joint.point, sectors, gap }, fan);
        Some((paths, net.vertices))
    }

    /// The same where the pinch cannot be told from the corner that the
    /// edge ends in. The turned part of its sheet is then nothing between
    /// the corner's path and the contact, and only its two sides are left.
    fn part_corner(&self, paths: &[Vec<Seam>], net: &Network, id: usize) -> Option<Parted> {
        let fan = &net.vertices[id].1;
        let at = |kind| fan.iter().copied().find(|u| paths[u.arc][0].kind == kind);
        let (link, cross) = (at(Boundary)?, at(Crossing)?);
        let far = net.ends[link.arc][usize::from(!link.last)]?;
        let (joint, around) = &net.vertices[far];
        if far == id || around.len() != 3 {
            return None;
        }
        // The edge that turns has its contact at the path's other end.
        let (seat, contact, own) = around.iter().enumerate().find_map(|(k, &u)| {
            let s = paths[u.arc][0];
            let own = (0..2).find(|&j| paths[link.arc][0].sides[j].generator == s.sides[0].generator)?;
            (s.kind == Tangent).then_some((k, u, own))
        })?;
        let tip = |u: EndUse| if u.last { paths[u.arc].len() - 1 } else { 0 };
        let end = paths[link.arc][tip(link)];
        let line = &paths[cross.arc];
        let before = line[if cross.last { line.len() - 2 } else { 1 }];
        let cover = before.sides.into_iter().find(|h| h.generator == end.sides[own].generator)?;
        let reach = 8. * norm(sub(end.point, joint.point));
        let start = Seam { kind: Crossing, sides: [cover, end.sides[own]], ..end };
        let pinch = self.pinch(start, reach)?.sectors[0];
        if norm(sub(pinch.point, end.point)) > self.shortest_pinch(true) {
            return None;
        }
        let (k, s) = self.contact_through(&paths[contact.arc], pinch)?;
        let mut paths = paths.to_vec();
        let path = &mut paths[contact.arc];
        // What is left of the contact bounds the edge's sheet. What is cut
        // off bounds the other edge's, along the path of the corner.
        let mut off = if contact.last {
            let off = path.split_off(k + 1);
            path.push(s);
            off
        } else {
            let mut off = path.drain(..=k).collect::<Vec<_>>();
            path.insert(0, s);
            off.reverse();
            off
        };
        off.insert(0, s);
        let (from, to) = (end.sides[1 - own], paths[link.arc][tip(link.opposite())].sides[1 - own]);
        let length = norm(sub(off[off.len() - 1].point, s.point));
        for z in &mut off {
            let f = (norm(sub(z.point, s.point)) / length).min(1.);
            let mix = |a: V, b: V| add(scale(a, 1. - f), scale(b, f));
            let other = Hit { args: mix(from.args, to.args), point: z.point, ..from };
            z.sides = [other, z.sides[1]];
        }
        let way = normalised(sub(off[off.len() - 1].point, s.point))?;
        off.iter_mut().for_each(|z| z.tangent = way);
        // It runs from the pinch, as the path does only where it starts there.
        paths[link.arc] = off;
        let [near, away] = [0, 1].map(|e| EndUse::at(2 * link.arc + e, 0));
        let mut vertices = net.vertices.clone();
        let own_hit = Hit { normal: end.sides[own].normal, ..pinch };
        let side = (0..2).find(|&j| before.sides[j].generator == from.generator)?;
        vertices[id] = (
            Junction { point: pinch.point, sectors: vec![own_hit, s.sides[1], from], gap: norm(sub(s.point, end.point)) },
            vec![EndUse { side: 0, ..contact }, near.other(), EndUse { side, ..cross }],
        );
        let last = (0..3).find(|&j| j != seat && around[j].arc != link.arc)?;
        let u = around[last];
        let face = joint.sectors.iter().find(|h| h.generator == s.sides[1].generator)?;
        let other = joint.sectors.iter().find(|h| h.generator == from.generator)?;
        let first = paths[u.arc][0].sides.iter().position(|h| h.generator == from.generator)?;
        vertices[far] = (
            Junction { sectors: vec![*face, *other], ..joint.clone() },
            vec![away.other(), EndUse { side: first, ..u }],
        );
        Some((paths, vertices))
    }
}

type Parted = (Vec<Vec<Seam>>, Vec<(Junction, Vec<EndUse>)>);
