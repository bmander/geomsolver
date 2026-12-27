//! Resolve incomplete intervals after reconciling independent traces.
//! See lean/TrimOverlap.lean for the conditional ordering arguments.
use super::*;
use Generator::*;
use SeamKind::*;

fn reverse(p: &mut [Seam]) {
    p.reverse();
    for s in p {
        s.tangent = scale(s.tangent, -1.);
    }
}

impl Envelope<'_> {
    /// Join a smooth contact again where it was parted by a lens of no width.
    /// Where two faces all but share their normals along an edge, the trims of
    /// the edge between them can solve to one point at both of their ends.
    /// Such an edge sweeps nothing there, and the contact goes on across it.
    pub(in crate::swept::degree) fn close_lenses(&self, (mut paths, mut net): Tracing) -> Result<Tracing, KernelError> {
        while let Some(next) = (0..paths.len()).find_map(|i| self.joined_over(&paths, &net, i)) {
            (paths, net) = next;
        }
        Ok((paths, net))
    }

    /// The network with the lens gone that arc i is a side of.
    fn joined_over(&self, paths: &[Vec<Seam>], net: &Network, i: usize) -> Option<Tracing> {
        let [Some(v), Some(w)] = net.ends[i] else { return None };
        let near = 4. * crate::geom::tolerance(self.size);
        let at = net.vertices[v].0.point;
        let thin = |j: usize| paths[j].iter().all(|s| norm(sub(s.point, at)) < near);
        if v == w || !thin(i) {
            return None;
        }
        // Each corner has the two sides of the lens and what goes on from it.
        let fan = |corner: usize| {
            let fan = &net.vertices[corner].1;
            let across = |j: &usize| net.ends[*j] == [Some(v), Some(w)] || net.ends[*j] == [Some(w), Some(v)];
            let mut sides = fan.iter().map(|u| u.arc).filter(across).collect::<Vec<_>>();
            sides.sort();
            let on = fan.iter().find(|u| !sides.contains(&u.arc))?;
            (fan.len() == 3 && sides.len() == 2 && sides.contains(&i)).then_some((sides, *on))
        };
        let ((lens, a), (_, b)) = (fan(v)?, fan(w)?);
        let (x, y) = (end_seam(paths, a), end_seam(paths, b));
        let swapped = x.sides[0].generator != y.sides[0].generator;
        if a.arc == b.arc
            || !lens.iter().all(|&j| thin(j))
            || [x.kind, y.kind] != [Smooth; 2]
            || (0..2).any(|k| x.sides[k].generator != y.sides[k ^ usize::from(swapped)].generator)
        {
            return None;
        }
        let mut paths = paths.to_vec();
        let mut first = std::mem::take(&mut paths[a.arc]);
        let mut second = std::mem::take(&mut paths[b.arc]);
        if !a.last {
            reverse(&mut first);
        }
        if b.last {
            reverse(&mut second);
        }
        if swapped {
            second.iter_mut().for_each(|s| s.sides.swap(0, 1));
        }
        // One of the two stations at the lens is enough.
        first.extend(second.into_iter().skip(1));
        paths[a.arc] = first;
        let mut vertices = net.vertices.clone();
        for u in vertices.iter_mut().flat_map(|(_, fan)| fan) {
            if u.arc == a.arc {
                u.last = false;
            } else if u.arc == b.arc {
                *u = EndUse { arc: a.arc, last: true, side: u.side ^ usize::from(swapped) };
            }
        }
        for k in [v.max(w), v.min(w)] {
            vertices.remove(k);
        }
        let mut gone = [lens[0], lens[1], b.arc];
        gone.sort();
        let net = Network::without(&mut paths, vertices, &gone).ok()?;
        net.wires.iter().all(|w| w.closed).then_some((paths, net))
    }

    // Orient both traces from the first sewn star to the second.
    // Each must be a graph over the chord. Re-solve the other trace
    // through every station in the overlap, including both loose ends.
    fn overlap(&self, paths: &[Vec<Seam>], a: EndUse, b: EndUse) -> Option<EndUse> {
        let path = |u: EndUse| &paths[u.arc];
        let x = end_seam(paths, a);
        let y = end_seam(paths, b);
        if x.kind != y.kind
            || !matches!(x.kind, Crossing | Tangent)
            || path(a).len() < 4
            || path(b).len() < 4
        {
            return None;
        }
        let [l, r] = x.sides.map(|s| s.generator);
        let b = match y.sides.map(|s| s.generator) {
            [u, v] if l != r && l == u && r == v => b,
            [u, v] if l != r && l == v && r == u => b.other(),
            _ => return None,
        };
        let start = end_seam(paths, a.opposite()).point;
        let d = sub(end_seam(paths, b.opposite()).point, start);
        let axis = normalised(d)?;
        let pos = |s: Seam| dot(axis, sub(s.point, start));
        let tol = self.source_threshold();
        if pos(y) < 0. || pos(x) > norm(d) || pos(x) - pos(y) < 8. * tol {
            return None;
        }
        for (u, sign) in [(a, 1.), (b, -1.)] {
            let p = path(u);
            let sense = if u.last { sign } else { -sign };
            if p.windows(2).any(|w| sense * (pos(w[1]) - pos(w[0])) <= 0.) {
                return None;
            }
            let other = if u == a { b } else { a };
            let limit = pos(end_seam(paths, other));
            let outside = |s: &Seam| sign * (pos(*s) - limit) < 0.;
            let samples = if u.last {
                let inner = &p[1..];
                &inner[inner.partition_point(outside)..]
            } else {
                let inner = &p[..p.len() - 1];
                &inner[..inner.partition_point(|s| !outside(s))]
            };
            if samples.len() < 3 || !self.retraced(samples, path(other)) {
                return None;
            }
        }
        Some(b)
    }
    // Splice mutual unique matches, retaining the two outer stars.
    // A duplicate may have one sewn end if it is a standalone pinch.
    fn unify(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network) -> Result<Network, KernelError> {
        let mut remove = Vec::new();
        let half: Vec<_> = net
            .open_ends()
            .into_iter()
            .filter(|u| net.ends[u.arc][!u.last as usize].is_some())
            .collect();
        let unique = |a| {
            let mut choices = half
                .iter()
                .filter(|&&b| a != b)
                .filter_map(|&b| self.overlap(paths, a, b));
            let b = choices.next()?;
            choices.next().is_none().then_some(b)
        };
        let pairs: Vec<_> = half
            .iter()
            .filter_map(|&a| {
                let b = unique(a)?;
                (a.arc < b.arc && unique(EndUse { side: 0, ..b })?.arc == a.arc).then_some((a, b))
            })
            .collect();
        for (a, b) in pairs {
            let mut p = paths[a.arc].clone();
            if !a.last {
                reverse(&mut p);
            }
            let mut q = paths[b.arc].clone();
            if b.last {
                reverse(&mut q);
            }
            if b.side == 1 {
                for s in &mut q {
                    s.sides.swap(0, 1)
                }
            }
            let axis = sub(q.last().unwrap().point, p[0].point);
            let mid = scale(add(p.last().unwrap().point, q[0].point), 0.5);
            let after = |s: &Seam| dot(sub(s.point, mid), axis) > 0.;
            p.retain(|s| !after(s));
            p.extend(q.into_iter().filter(after));
            if !a.last {
                reverse(&mut p);
            }
            paths[a.arc] = p;
            let k = net.ends[b.arc][!b.last as usize].unwrap();
            for u in &mut net.vertices[k].1 {
                if u.arc == b.arc {
                    u.arc = a.arc;
                    u.last = a.last;
                    u.side ^= b.side;
                }
            }
            net.ends[a.arc][a.last as usize] = Some(k);
            remove.push(b.arc);
        }
        for (i, p) in paths.iter().enumerate() {
            let isolated = net.ends[i].contains(&None)
                && net.ends[i]
                    .iter()
                    .flatten()
                    .all(|&k| net.vertices[k].1.len() == 1);
            if isolated
                && p[0].kind == Crossing
                && paths
                    .iter()
                    .enumerate()
                    .any(|(k, q)| !net.ends[k].contains(&None) && self.retraced(p, q))
            {
                remove.push(i);
            }
        }
        remove.sort_unstable();
        // A spliced half with a singleton outer star may also be retraced.
        remove.dedup();
        net.vertices
            .retain(|(_, fan)| !fan.iter().any(|u| remove.binary_search(&u.arc).is_ok()));
        Network::without(paths, net.vertices, &remove)
    }
}

pub(super) type Star = (Junction, Vec<EndUse>);
fn orient(paths: &[Vec<Seam>], u: EndUse, g: Generator) -> Option<EndUse> {
    let s = end_seam(paths, u);
    if s.sides[0].generator == g {
        Some(u)
    } else if s.sides[1].generator == g {
        Some(u.other())
    } else {
        None
    }
}
impl Envelope<'_> {
    fn next_strip(
        &self,
        paths: &[Vec<Seam>],
        net: &Network,
    ) -> Option<(Vec<Vec<Seam>>, Vec<Star>)> {
        let tips = net.open_ends();
        for &u in &tips {
            let a = end_seam(paths, u);
            if a.kind != Smooth {
                continue;
            }
            let [l, r] = a.sides.map(|h| h.generator);
            let mut choices = tips
                .iter()
                .copied()
                .filter(|&v| end_seam(paths, v).kind == Crossing)
                .filter_map(|v| orient(paths, v, r))
                .filter(|&v| end_seam(paths, v).sides[1].generator == l);
            let Some(v) = choices.next() else {
                continue;
            };
            if choices.next().is_some() {
                continue;
            }
            if let Some(strip) = self
                .return_strip(paths, u, v)
                .or_else(|| self.return_strip(paths, u.other(), v.other()))
            {
                return Some(strip);
            }
        }
        None
    }
    pub(super) fn refine(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
    ) -> Result<Network, KernelError> {
        // Resolve one return at a time, since each adds two new
        // self-intersections. Each successful step consumes two tips.
        while let Some((more, stars)) = self.next_strip(paths, &net) {
            paths.extend(more);
            net.vertices.extend(stars);
            net = Network::assemble(paths, net.vertices)?;
            *paths = net.clipped(paths)?;
        }
        loop {
            let tips = net.open_ends();
            let Some((more, stars)) = tips.iter().find_map(|&u| {
                self.cap_loop(paths, &tips, u)
                    .or_else(|| self.cap_loop(paths, &tips, u.other()))
            }) else {
                break;
            };
            paths.extend(more);
            net.vertices.extend(stars);
            net = Network::assemble(paths, net.vertices)?;
            *paths = net.clipped(paths)?;
        }
        let reach = self.size * 5e-5;
        let tips = net.open_ends();
        let mut stars = vec![];
        let aligned = |s: Seam, p: V| {
            let d = sub(p, s.point);
            norm(d) < self.source_threshold() || dot(d, s.tangent).abs() > 0.98 * norm(d)
        };
        let get = |u| end_seam(paths, u);
        for &u in &tips {
            let a = get(u);
            let [l, r] = a.sides.map(|h| h.generator);
            let close: Vec<_> = tips
                .iter()
                .copied()
                .filter(|&v| v.arc != u.arc && norm(sub(get(v).point, a.point)) < reach)
                .collect();
            if a.kind == Boundary {
                let mut options = vec![];
                for &v in &close {
                    let Some(v) = orient(paths, v, r) else {
                        continue;
                    };
                    let b = get(v);
                    for &w in &close {
                        if v.arc == w.arc {
                            continue;
                        }
                        let Some(w) = orient(paths, w, b.sides[1].generator) else {
                            continue;
                        };
                        let c = get(w);
                        if c.sides[1].generator != l
                            || [u, v, w]
                                .iter()
                                .any(|h| net.ends[h.arc][!h.last as usize].is_none())
                        {
                            continue;
                        }
                        // One cap and two edge sweeps may meet at the
                        // common material vertex. Use only the cap-first
                        // ordering. The edge/edge tie requires a shared
                        // source vertex, even across a periodic cut.
                        let corner = matches!([l, r, b.sides[1].generator],
                            [Start(_) | End(_), Edge(i), Edge(j)] if i != j)
                            && b.kind == Boundary
                            && c.kind == Boundary;
                        if !corner
                            && !matches!(
                                [a.kind, b.kind, c.kind],
                                [Boundary, Boundary, Crossing]
                                    | [Boundary, Crossing, Boundary]
                                    | [Boundary, Tangent, Cap]
                                    | [Boundary, Cap, Tangent]
                            )
                        {
                            continue;
                        }
                        let Some(j) = self.junction(&[a, b, c], reach) else {
                            continue;
                        };

                        if [a, b, c].iter().all(|&s| aligned(s, j.point)) {
                            options.push((j, vec![u, v, w]));
                        }
                    }
                }
                if options.len() == 1 {
                    stars.push(options.pop().unwrap());
                }
            }
            if matches!(a.kind, Boundary | Smooth) {
                let mut choices = tips
                    .iter()
                    .copied()
                    .filter(|&v| v.arc != u.arc && get(v).kind == Crossing)
                    .filter_map(|v| orient(paths, v, r))
                    .filter(|&v| get(v).sides[1].generator == l);
                let Some(v) = choices.next() else {
                    continue;
                };
                if choices.next().is_some() {
                    continue;
                }
                let b = get(v);
                let len = norm(sub(a.point, b.point));
                if len > self.size * 0.01 {
                    continue;
                }
                let j = if a.kind == Smooth {
                    self.junction(&[a, b], len * 1.1)
                } else {
                    self.return_cap(a, b, len)
                };
                if let Some(j) = j {
                    if aligned(a, j.point) && aligned(b, j.point) {
                        stars.push((j, vec![u, v]));
                    }
                }
            }
        }
        let merged: Vec<_> = stars
            .iter()
            .filter_map(|s| self.cap_star(paths, s, &stars))
            .collect();
        // Use the cap/edge speed zero only as an independent witness
        // for the full corner. The two edge sectors must remain distinct.
        let stars = merged.into_iter().chain(
            stars
                .into_iter()
                .filter(|(_, fan)| fan.len() != 2 || get(fan[0]).kind == Smooth),
        );
        let mut ends = net.ends.clone();
        for (j, uses) in stars {
            if uses.iter().any(|u| ends[u.arc][u.last as usize].is_some()) {
                continue;
            }
            for u in &uses {
                ends[u.arc][u.last as usize] = Some(net.vertices.len());
            }
            net.vertices.push((j, uses));
        }
        net = Network::assemble(paths, net.vertices)?;
        *paths = net.clipped(paths)?;
        for u in net.open_ends() {
            if end_seam(paths, u).kind != Boundary {
                continue;
            }
            if let Some((path, mut fans)) = self.vertex_strip(paths, &net, u, reach) {
                paths.push(path);
                net.vertices.append(&mut fans);
                net = Network::assemble(paths, net.vertices)?;
                *paths = net.clipped(paths)?;
            }
        }
        let net = self.unify(paths, net)?;
        let net = self.finish_tangent(paths, net)?;
        Ok(self.clip_returns(paths, net))
    }
    fn return_cap(&self, a: Seam, b: Seam, len: f64) -> Option<Junction> {
        let (edge, cap) = if matches!(a.sides[0].generator, Edge(_)) {
            (a.sides[0], a.sides[1])
        } else {
            (a.sides[1], a.sides[0])
        };
        let Edge(i) = edge.generator else { return None };
        let (Start(j) | End(j)) = cap.generator else {
            return None;
        };
        self.material_coedge(self.edges[i], j)?;
        let h = b.sides.iter().find(|s| s.generator == edge.generator)?;
        let (point, _) = self.speed_zero(cap, *h, 0.001)?;
        if norm(sub(point, b.point)) > len * 0.02
            || (h.args[2] - cap.args[2]).abs() > 1e-5 * (self.span[1] - self.span[0])
        {
            return None;
        }
        let mut q = self.untrimmed_boundary(a.sides, point).ok()??;
        if q.sides[0].generator != a.sides[0].generator {
            q.sides.swap(0, 1);
        }
        let gap = q
            .sides
            .iter()
            .map(|s| norm(sub(s.point, point)))
            .fold(0., f64::max);

        (gap < self.source_threshold()).then_some(Junction {
            sectors: q.sides.to_vec(),
            point,
            gap,
        })
    }
    // Four tangencies and one moving vertex bound two distinct
    // events. The existing vertex trace determines which material
    // edge remains active between the two solved contact times.
    fn vertex_strip(
        &self,
        paths: &[Vec<Seam>],
        net: &Network,
        u: EndUse,
        reach: f64,
    ) -> Option<(Vec<Seam>, Vec<Star>)> {
        let get = |u| end_seam(paths, u);
        let s = get(u);
        let [Edge(_), Edge(_)] = s.sides.map(|h| h.generator) else {
            return None;
        };
        let near: Vec<_> = net
            .open_ends()
            .into_iter()
            .filter(|&v| v.arc != u.arc && norm(sub(s.point, get(v).point)) < reach)
            .collect();
        if near.len() != 4 || near.iter().any(|&v| get(v).kind != Tangent) {
            return None;
        }
        let mut chain = vec![u];
        for _ in 0..4 {
            let g = get(*chain.last()?).sides[1].generator;
            let mut opts = near
                .iter()
                .filter(|v| !chain.iter().any(|w| w.arc == v.arc))
                .filter_map(|&v| orient(paths, v, g));
            let v = opts.next()?;
            if opts.next().is_some() {
                return None;
            }
            chain.push(v);
        }
        if get(chain[4]).sides[1].generator != s.sides[0].generator {
            return None;
        }
        let mut candidates = vec![];
        for rev in [false, true] {
            let [a, b, c, d, e] = if rev {
                [u, chain[4], chain[3], chain[2], chain[1]].map(EndUse::other)
            } else {
                [u, chain[1], chain[2], chain[3], chain[4]]
            };
            let [r, x, y, z, w] = [a, b, c, d, e].map(get);
            let border = Seam {
                kind: Boundary,
                sides: [y.sides[1], r.sides[0]],
                ..r
            };
            let back = Seam {
                sides: [r.sides[0], y.sides[1]],
                ..border
            };
            let Some(l) = self.junction(&[r, x, y, border], reach) else {
                continue;
            };
            let Some(h) = self.junction(&[z, w, back], reach) else {
                continue;
            };
            let t = r.sides[0].args[2];
            let p = l.sectors[0].args[2];
            let q = h.sectors[0].args[2];

            if (t - p) * (q - p) >= 0. {
                continue;
            }
            let Some(path) = self.short_arc(
                [l.sectors[3], l.sectors[0]],
                [h.sectors[0], h.sectors[2]],
                Boundary,
                reach,
            ) else {
                continue;
            };
            let start = EndUse::at(2 * paths.len(), 0);
            candidates.push((
                path,
                vec![
                    (l, vec![a, b, c, start]),
                    (h, vec![d, e, start.other().opposite()]),
                ],
            ));
        }
        (candidates.len() == 1).then(|| candidates.pop().unwrap())
    }
}
impl Envelope<'_> {
    // Two apparent corners at the same cap time may be a single
    // five-sector event. Re-solve all incidences simultaneously.
    fn cap_star(&self, paths: &[Vec<Seam>], (a, first): &Star, stars: &[Star]) -> Option<Star> {
        if first.len() != 3 {
            return None;
        }
        let mut u = first.clone();
        let get = |u| end_seam(paths, u);
        let k = u.iter().position(|&s| get(s).kind == Boundary)?;
        u.rotate_left(k);
        if get(u[1]).kind == Tangent {
            u = [u[0], u[2], u[1]].map(EndUse::other).to_vec();
        }
        if get(u[1]).kind != Cap || get(u[2]).kind != Tangent {
            return None;
        }
        let s = get(u[0]);
        let [Edge(i), cap] = s.sides.map(|h| h.generator) else {
            return None;
        };
        let mut opts = stars.iter().filter_map(|(b, second)| {
            if second.len() != 2 || norm(sub(a.point, b.point)) > self.source_threshold() {
                return None;
            }
            let v = orient(paths, second[0], Edge(i))?;
            let w = orient(paths, second[1], Edge(i))?.other();
            if get(v).kind != Boundary || get(v).sides[1].generator == cap {
                return None;
            }
            let mut fan = u.clone();
            fan.extend([v, w]);
            let j = self.junction(
                &fan.iter().copied().map(get).collect::<Vec<_>>(),
                0.005 * self.size,
            )?;
            (norm(sub(j.point, a.point)) < self.source_threshold()).then_some((j, fan))
        });
        let m = opts.next()?;
        opts.next().is_none().then_some(m)
    }
    // A regular interval and a rank reversal have different
    // permutations. For a reversal require the independently solved
    // pinch of the edge and match its two inverse visits in time.
    fn finish_tangent(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
    ) -> Result<Network, KernelError> {
        let mut groups = std::collections::BTreeMap::new();
        for mut u in net.open_ends() {
            let s = end_seam(paths, u);
            if s.kind != Tangent {
                continue;
            }
            if !matches!(s.sides[0].generator, Edge(_)) {
                u = u.other();
            }
            let [Edge(i), Face(j)] = end_seam(paths, u).sides.map(|h| h.generator) else {
                continue;
            };
            groups.entry((i, j)).or_insert_with(Vec::new).push(u);
        }
        for ((i, j), pair) in groups {
            let &[u, v] = pair.as_slice() else {
                continue;
            };
            let [a, b] = [u, v].map(|z| end_seam(paths, z));
            let d = sub(b.point, a.point);
            let len = norm(d);
            if len > self.size * 0.01 || len < 64. * self.source_threshold() || u.arc == v.arc {
                continue;
            }
            let toward = |q: Seam, h: EndUse| dot(q.tangent, d) * (if h.last { 1. } else { -1. });
            if toward(a, u) < 0.98 * len || toward(b, v) > -0.98 * len {
                continue;
            }
            let rank = |s: Seam| -> Option<f64> {
                let [p, _, t] = s.sides[0].args;
                let EdgeCurve::Curve(c) = &self.tool.edge(self.edges[i]).curve else {
                    return None;
                };
                let m = self.path.at(t).ok()?;
                let (x, du) = c.d1(p);
                Some(dot(
                    s.sides[0].normal,
                    m.vector(cross(du, Twist::body(m).velocity(x))),
                ))
            };
            let (Some(l), Some(r)) = (rank(a), rank(b)) else {
                continue;
            };
            let extend = |h: EndUse, p: &mut Vec<Seam>, mut tail: Vec<Seam>| {
                if h.side == 1 {
                    for s in &mut tail {
                        s.sides.swap(0, 1)
                    }
                }
                if !h.last {
                    tail.reverse();
                }
                let t = if h.last { p.last().unwrap() } else { &p[0] };
                for s in &mut tail {
                    if dot(t.tangent, s.tangent) < 0. {
                        s.tangent = scale(s.tangent, -1.);
                    }
                }
                if h.last {
                    p.extend(tail);
                } else {
                    p.splice(0..0, tail);
                }
            };
            if l * r > 0. {
                let Some(path) = self.regular(a, b, true) else {
                    continue;
                };
                if path.iter().any(|&s| !rank(s).is_some_and(|z| z * l > 0.)) {
                    continue;
                }
                let n = path.len() / 2;
                let s = path[n];
                extend(u, &mut paths[u.arc], path[..=n].to_vec());
                extend(
                    v,
                    &mut paths[v.arc],
                    path[n..].iter().rev().copied().collect(),
                );
                net.vertices.push((Junction::at(s), vec![u, v.other()]));
            } else if l * r < 0. {
                let mut candidates = net.vertices.iter().enumerate().filter_map(|(k, (p, fan))| {
                    let &[x] = fan.as_slice() else {
                        return None;
                    };
                    let h = p.sectors[0];
                    if h.generator != Edge(i)
                        || norm(sub(p.point, a.point)) >= len
                        || norm(sub(p.point, b.point)) >= len
                    {
                        return None;
                    }
                    let t = h.args[2];
                    let da = a.sides[0].args[2] - t;
                    let db = b.sides[0].args[2] - t;
                    if da * db >= 0. {
                        return None;
                    }
                    let mut near = paths[x.arc][if x.last { paths[x.arc].len() - 2 } else { 1 }];
                    if x.side == 1 {
                        near.sides.swap(0, 1);
                    }
                    let [dl, dr] = near.sides.map(|h| h.args[2] - t);
                    if dl * dr >= 0. {
                        return None;
                    }
                    let c = self.coedge_contact(i, h.args[0], t, j, None, None).ok()??;
                    if rank(c)?.abs() > 1e-7 * l.abs().max(r.abs())
                        || norm(sub(c.sides[1].point, p.point)) > self.source_threshold()
                    {
                        return None;
                    }
                    if norm(sub(c.point, p.point)) > self.source_threshold() {
                        return None;
                    }
                    let mut left = self.regular(a, c, true)?;
                    let mut right = self.regular(b, c, true)?;

                    left.push(c);
                    right.push(c);
                    let (from, to) = if da * dr > 0. { (u, v) } else { (v, u) };
                    let [e, f] = c.sides;
                    Some((
                        k,
                        left,
                        right,
                        (
                            Junction {
                                point: p.point,
                                gap: norm(sub(p.point, f.point)).max(norm(sub(p.point, e.point))),
                                sectors: vec![e, e, f],
                            },
                            vec![x, from, to.other()],
                        ),
                    ))
                });
                let Some((k, left, right, star)) = candidates.next() else {
                    continue;
                };
                if candidates.next().is_some() {
                    continue;
                }
                extend(u, &mut paths[u.arc], left);
                extend(v, &mut paths[v.arc], right);
                net.vertices[k] = star;
            }
        }
        Network::assemble(paths, net.vertices)
    }
}

#[cfg(test)]
mod lens_tests {
    use super::*;

    #[test]
    fn a_lens_of_no_width_is_closed_and_a_wider_one_kept() {
        let tool = crate::build::block([-1.; 3], [1.; 3]).unwrap();
        let ends = [[0.; 3], [1., 0., 0.], [2., 0., 0.], [3., 0., 0.]];
        let path = Trajectory::bezier_tumble([0.; 3], ends, [0.; 3]).unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
        let hit = |generator, point| Hit { generator, args: [0.; 3], normal: [0., 0., 1.], point, distance: 0. };
        let arc = |kind, [a, b]: [Generator; 2], from: V, to: V| {
            let tangent = normalised(sub(to, from)).unwrap();
            [from, to].map(|point| Seam { kind, sides: [hit(a, point), hit(b, point)], point, tangent }).to_vec()
        };
        let at = |arc, last, side| EndUse { arc, last, side };
        for (width, left) in [(1e-10, 1), (1e-3, 4)] {
            let (far, v, w) = ([5., 0., 0.], [0.; 3], [width, 0., 0.]);
            // A smooth loop between two faces, the edge between them let in.
            let paths = vec![
                arc(Smooth, [Face(1), Face(2)], far, v),
                arc(Tangent, [Edge(3), Face(2)], v, w),
                arc(Tangent, [Edge(3), Face(1)], v, w),
                arc(Smooth, [Face(2), Face(1)], w, far),
            ];
            let corner = |point| Junction { point, sectors: vec![], gap: 0. };
            let vertices = vec![
                (corner(v), vec![at(0, true, 0), at(1, false, 1), at(2, false, 0)]),
                (corner(w), vec![at(1, true, 0), at(3, false, 0), at(2, true, 1)]),
                (corner(far), vec![at(0, false, 1), at(3, true, 1)]),
            ];
            let net = Network::assemble(&paths, vertices).unwrap();
            assert!(net.wires.iter().all(|w| w.closed));
            let (paths, net) = env.close_lenses((paths, net)).unwrap();
            assert_eq!(paths.len(), left);
            assert!(net.wires.iter().all(|w| w.closed));
            // Its sheets are on the same sides all the way.
            for p in &paths {
                assert!(p.iter().all(|s| s.sides.map(|h| h.generator) == p[0].sides.map(|h| h.generator)));
            }
        }
    }
}
