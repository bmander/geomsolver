//! Resolve small features bounded by existing analytic trim paths.
use super::*;

impl Envelope<'_> {
    /// Four nearby free ends can be two triple points separated by a
    /// short exposed arc. Test both diagonals of the cyclic sector order.
    /// Accept only a unique solution with regular interior stations.
    /// Also recover shallow concave creases whose two endpoint fans
    /// determine short transitions into a common contact intersection.
    pub fn bridge_short_trims(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Result<Network, KernelError> {
        if !reach.is_finite()
            || reach <= 0.
            || paths.len() != net.ends.len()
            || paths.iter().any(|p| p.len() < 2)
        {
            return Err(KernelError::failed("invalid short trim search"));
        }
        let free = |e: usize| net.ends[e / 2][e % 2].is_none();
        let mut near = neighbours(paths, reach);
        for v in &mut near {
            v.retain(|&e| free(e))
        }
        let mut groups = Vec::new();
        for (i, v) in near.iter().enumerate() {
            if free(i)
                && v.len() == 3
                && v.iter().all(|&e| {
                    e > i && near[e].len() == 3 && near[e].iter().all(|&k| k == i || v.contains(&k))
                })
            {
                groups.push([i, v[0], v[1], v[2]])
            }
        }
        for mut group in groups {
            let mut fan = group.map(|e| EndUse::at(e, 0));
            let mut unique = true;
            for i in 1..4 {
                // One sheet can be in several of them, at different times.
                let h = end_seam(paths, fan[i - 1]).sides[1];
                let mut choices = (i..4)
                    .flat_map(|k| (0..2).map(move |s| (k, s)))
                    .filter_map(|(k, s)| {
                        let q = end_seam(paths, EndUse::at(group[k], s)).sides[0];
                        (q.generator == h.generator).then(|| ((q.args[2] - h.args[2]).abs(), k, s))
                    })
                    .collect::<Vec<_>>();
                choices.sort_by(|a, b| a.0.total_cmp(&b.0));
                let (k, s) = match choices[..] {
                    [(_, k, s)] => (k, s),
                    [a, b, ..] if a.0 < 0.1 * b.0 => (a.1, a.2),
                    _ => {
                        unique = false;
                        break;
                    }
                };
                group.swap(i, k);
                fan[i] = EndUse::at(group[i], s);
            }
            if !unique
                || end_seam(paths, fan[3]).sides[1].generator
                    != end_seam(paths, fan[0]).sides[0].generator
            {
                continue;
            }
            let mut options = Vec::new();
            for _ in 0..2 {
                for kind in [SeamKind::Boundary, SeamKind::Crossing] {
                    if let Some((path, joints)) =
                        self.diagonal(fan.map(|u| end_seam(paths, u)), kind, reach)
                    {
                        options.push((path, joints, fan))
                    }
                }
                fan.rotate_left(1);
            }
            if options.is_empty() {
                // Orient the unique independent trim from edge to cap.
                if let Some(k) = fan
                    .iter()
                    .position(|&u| end_seam(paths, u).kind == SeamKind::Crossing)
                {
                    fan.rotate_left(k);
                    if !matches!(
                        end_seam(paths, fan[0]).sides[0].generator,
                        Generator::Edge(_)
                    ) {
                        fan = [fan[0], fan[3], fan[2], fan[1]].map(EndUse::other);
                    }
                    fan.rotate_left(2);
                    if let Some((arcs, [a, b, c])) = self.corner_triangle(paths, fan, reach) {
                        let start = paths.len();
                        let l = |i| EndUse::at(2 * (start + i), 0);
                        let r = |i| EndUse::at(2 * (start + i) + 1, 1);
                        let corners = [
                            (a, vec![fan[0], fan[1], l(0), r(2)]),
                            (b, vec![fan[2], l(1), r(0)]),
                            (c, vec![fan[3], l(2), r(1)]),
                        ];
                        net.graft(paths, corners, arcs, []);
                    }
                }
            }
            if options.len() != 1 {
                continue;
            }
            let (path, joints, fan) = options.pop().unwrap();
            let arc = paths.len();
            let corners = joints.into_iter().enumerate().map(|(i, j)| {
                (j, vec![fan[i * 2], fan[i * 2 + 1], EndUse::at(2 * arc + i, i)])
            });
            net.graft(paths, corners, [path], []);
        }
        let net = timed("bridge_creases", || self.bridge_creases(paths, net, reach));
        let net = timed("bridge_pinches", || self.bridge_pinches(paths, net, reach));
        let net = timed("corner_paths", || self.corner_paths(paths, net, reach));
        let net = timed("swallowtails", || self.swallowtails(paths, net, reach));
        // A newly recovered pinch can lie inside an existing contact.
        // Separate its two edge sectors before walking the panels.
        let net = timed("splice_returns", || self.splice_returns(paths, net))?;
        let net = timed("cap_pinches", || self.cap_pinches(paths, net, reach));
        let net = timed("edge_reentries", || self.edge_reentries(paths, net, reach));
        let net = timed("fold_contacts", || self.fold_contacts(paths, net, reach));
        let net = timed("plane_returns", || self.plane_returns(paths, net, reach));
        let net = timed("cap_returns", || self.cap_returns(paths, net, reach));
        let net = timed("contact_returns", || self.contact_returns(paths, net, reach));
        let net = timed("continue_returns", || self.continue_returns(paths, net, reach));
        Ok(timed("clip_occlusions", || self.clip_occlusions(paths, net, reach)))
    }

    // At an edge/face contact, a second visit to the same face
    // can cut the edge sheet. The third sector is a self-intersection
    // of the moving face. Its two inverse visits terminate together
    // at a pinch, not at the fold of the original edge contact.
    fn bridge_pinches(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network, reach: f64) -> Network {
        for (i, candidates) in neighbours(paths, reach).iter().enumerate() {
            if net.ends[i / 2][i % 2].is_some() {
                continue;
            }
            // Regular sewing defers a pinch when other tips
            // are nearby. Check again after assigning those tips.
            let u = EndUse::at(i, 0);
            let s = end_seam(paths, u);
            if s.kind == SeamKind::Crossing
                && matches!(s.sides[0].generator, Generator::Edge(_))
                && s.sides[0].generator == s.sides[1].generator
                && net.ends[u.arc][1 - i % 2].is_some()
                && candidates.iter().all(|&j| net.ends[j / 2][j % 2].is_some())
            {
                let sign = if u.last { 1. } else { -1. };
                let traced = self.trace_pinch(s.sides, s.point, reach);
                let Some((mut link, end)) = traced.or_else(|| self.beside_pinch(s, sign, reach)) else {
                    continue;
                };
                if sign * dot(link[0].tangent, s.tangent) <= 0.99 {
                    continue;
                }
                let mut vertices = net.vertices.clone();
                vertices.push((end, vec![u]));
                let Ok(next) = Network::assemble(paths, vertices) else {
                    continue;
                };
                link.remove(0);
                if u.last {
                    paths[u.arc].extend(link);
                } else {
                    for t in &mut link {
                        t.tangent = scale(t.tangent, -1.)
                    }
                    paths[u.arc].splice(0..0, link.into_iter().rev());
                }
                net = next;
                continue;
            }
            let u = EndUse::at(i, 1);
            let a = end_seam(paths, u);
            if a.kind != SeamKind::Tangent {
                continue;
            }
            let mut choices = candidates.iter().filter_map(|&j| {
                if net.ends[j / 2][j % 2].is_some() {
                    return None;
                }
                let mut v = EndUse::at(j, 0);
                if end_seam(paths, v).sides[0].generator != a.sides[1].generator {
                    v = v.other();
                }
                let b = end_seam(paths, v);
                if b.kind != SeamKind::Crossing
                    || b.sides[1].generator != a.sides[0].generator
                    || b.sides[0].generator != a.sides[1].generator
                {
                    return None;
                }
                let (path, corner, end) = self.face_return(a, b, reach)?;
                for (t, s) in [(u, a), (v, b)] {
                    let d = sub(corner.point, s.point);
                    let sign = if t.last { 1. } else { -1. };
                    if sign * dot(d, s.tangent) < 0.98 * norm(d) {
                        return None;
                    }
                }
                Some((v, path, corner, end))
            });
            let Some((v, path, corner, end)) = choices.next() else {
                continue;
            };
            if choices.next().is_some() {
                continue;
            }
            let arc = paths.len();
            let mut vertices = net.vertices.clone();
            vertices.push((corner, vec![u, v, EndUse::at(2 * arc, 0)]));
            vertices.push((end, vec![EndUse::at(2 * arc + 1, 0)]));
            paths.push(path);
            if let Ok(next) = Network::assemble(paths, vertices) {
                net = next
            } else {
                paths.pop();
            }
        }
        net
    }

    /// End a sheet's crossing with itself where the notch between its two
    /// visits is thinner than the source is known to. The rest of it follows a
    /// knot across which the source's face is smooth to no more than that, and
    /// has no end of its own. Many a trim runs so faint for a while before a
    /// corner, so this is for one that nothing else could end, with no other
    /// loose end beside it.
    pub(in crate::swept::degree) fn faint_ends(
        &self,
        paths: &mut [Vec<Seam>],
        mut net: Network,
        reach: f64,
    ) -> Network {
        let faint = |s: &Seam| {
            let [a, b] = s.sides.map(|h| Some(self.pose(h.args[2])?.inverse().point(s.point)));
            let (Some(a), Some(b)) = (a, b) else { return false };
            let angle = norm(cross(s.sides[0].normal, s.sides[1].normal));
            angle * norm(sub(a, b)) < self.source_threshold()
        };
        for (i, beside) in neighbours(paths, reach).iter().enumerate() {
            let u = EndUse::at(i, 0);
            let s = end_seam(paths, u);
            let [a, b] = s.sides;
            if !net.is_open(u)
                || beside.iter().any(|&j| net.is_open(EndUse::at(j, 0)))
                || s.kind != SeamKind::Crossing
                || !matches!(a.generator, Generator::Face(_))
                || a.generator != b.generator
                || dot(a.normal, b.normal) < 0.
            {
                continue;
            }
            let old = paths[u.arc].clone();
            let mut path = old.clone();
            if !u.last {
                path.reverse();
            }
            while path.len() > 1 && faint(&path[path.len() - 2]) {
                path.pop();
            }
            let last = path.len() - 1;
            if !faint(&path[last]) || path.len() < 3 {
                continue;
            }
            // Both visits come to the one point.
            let hit = path[last].sides[0];
            path[last].sides = [hit; 2];
            let point = path[last].point;
            if !u.last {
                path.reverse();
            }
            paths[u.arc] = path;
            let mut vertices = net.vertices.clone();
            let end = Junction { point, sectors: vec![hit], gap: norm(sub(hit.point, point)) };
            vertices.push((end, vec![u]));
            match Network::assemble(paths, vertices) {
                Ok(next) => net = next,
                Err(_) => paths[u.arc] = old,
            }
        }
        net
    }

    fn face_return(&self, a: Seam, b: Seam, reach: f64) -> Option<(Vec<Seam>, Junction, Junction)> {
        let kind = SeamKind::Crossing;
        let c = Seam {
            kind,
            sides: [b.sides[1], a.sides[0]],
            point: scale(add(a.point, b.point), 0.5),
            tangent: [0.; 3],
        };
        let corner = self.junction(&[a, b, c], reach)?;
        let sides = [corner.sectors[2], corner.sectors[0]];
        let (path, end) = self.trace_pinch(sides, corner.point, 8. * reach)?;
        Some((path, corner, end))
    }

    /// The least distance from a corner to a pinch that is still an arc.
    pub(super) fn shortest_pinch(&self, edge: bool) -> f64 {
        64. * if edge { crate::geom::tolerance(self.size) } else { self.source_threshold() }
    }

    /// The last step of an edge's crossing with itself to a pinch too near
    /// for stations on the way: the two visits all but touch there, and a
    /// station lies sideways by the rounding over the angle between them.
    fn beside_pinch(&self, mut s: Seam, sign: f64, reach: f64) -> Option<(Vec<Seam>, Junction)> {
        let end = self.pinch(s, reach)?;
        let d = sub(end.point, s.point);
        s.tangent = scale(s.tangent, sign);
        let short = norm(d) < self.shortest_pinch(true);
        if !short && (norm(d) > 200. * self.source_threshold() || dot(d, s.tangent) < 0.95 * norm(d)) {
            return None;
        }
        let last = Seam { point: end.point, sides: [end.sectors[0]; 2], ..s };
        Some((vec![s, last], end))
    }

    pub(super) fn trace_pinch(
        &self,
        mut sides: [Hit; 2],
        point: V,
        reach: f64,
    ) -> Option<(Vec<Seam>, Junction)> {
        let kind = SeamKind::Crossing;
        if let Generator::Face(i) = sides[0].generator {
            let bounds = &self.domains[i];
            // A constrained coedge solve can round just outside a knot
            // interval. Bound only the Newton seed. The accepted endpoints
            // still come from the simultaneous junction equations.
            for h in &mut sides {
                for k in 0..2 {
                    let x = h.args[k].clamp(bounds.lo[k], bounds.hi[k]);
                    if (x - h.args[k]).abs() > 1e-9 * (bounds.hi[k] - bounds.lo[k]) {
                        return None;
                    }
                    h.args[k] = x;
                }
            }
        }
        let tangent = normalised(cross(sides[0].normal, sides[1].normal))?;
        let mut s = Seam {
            kind,
            sides,
            tangent,
            point,
        };
        let end = self.pinch(s, reach)?;
        let delta = sub(end.point, s.point);
        // Edge pinches solve on one space curve. No inherited
        // pcurve discrepancy enters their separation test.
        let edge = matches!(sides[0].generator, Generator::Edge(_));
        let steps = if edge { 8 } else { 16 };
        if norm(delta) < self.shortest_pinch(edge) {
            return None;
        }
        let sign = dot(delta, tangent).signum();
        s.tangent = scale(tangent, sign);
        let chord = self.chord_to_pinch(s, &end, steps, sign);
        let path = chord.or_else(|| self.visits_to_pinch(s, &end, steps).filter(|_| edge))?;
        Some((path, end))
    }

    /// The stations of a crossing up to its pinch, found from points along the
    /// chord.
    fn chord_to_pinch(&self, mut s: Seam, end: &Junction, steps: usize, sign: f64) -> Option<Vec<Seam>> {
        let point = s.point;
        let delta = sub(end.point, point);
        let mut path = vec![s];
        // The separation of the two times is first order in the
        // square root of distance to an ordinary pinch.
        let time = |s: Seam| s.sides[0].args[2] - s.sides[1].args[2];
        for k in 1..steps {
            let t = 1. - (1. - k as f64 / steps as f64).powi(2);
            let p = add(point, scale(delta, t));
            let mut q = self.intersect(s.sides, p).ok()??;
            q.tangent = scale(q.tangent, sign);
            if !(0.0..1.).contains(&(time(q) / time(s)))
                || time(q) == 0.
                || norm(sub(q.point, p)) > 0.02 * norm(delta)
                || dot(q.tangent, s.tangent) < 0.99
                || dot(sub(q.point, s.point), q.tangent) <= 0.
                || dot(sub(end.point, q.point), q.tangent) <= 0.
            {
                return None;
            }
            path.push(q);
            s = q;
        }
        if (time(s) / time(path[0])).abs() > 1.6 / steps as f64 {
            return None;
        }
        path.push(Seam {
            point: end.point,
            sides: [end.sectors[0]; 2],
            ..s
        });
        Some(path)
    }

    /// The stations of an edge's crossing with itself up to its pinch, one for
    /// each of so many shares of the time between its two visits. The place on
    /// the edge and the time half way between the visits are regular in that
    /// up to the pinch and at it, however the crossing bends, and so is how far
    /// along the edge one visit is from the other, over the time between them.
    fn visits_to_pinch(&self, s: Seam, end: &Junction, steps: usize) -> Option<Vec<Seam>> {
        use crate::util::linalg::lu_solve;
        let [a, b] = s.sides;
        let Generator::Edge(i) = a.generator else { return None };
        let e = self.tool.edge(*self.edges.get(i)?);
        let EdgeCurve::Curve(c) = &e.curve else { return None };
        let whole = a.args[2] - b.args[2];
        let mut apart = a.args[0] - b.args[0];
        if e.closed() {
            let period = e.t[1] - e.t[0];
            apart -= period * (apart / period).round();
        }
        let mut x = [apart / whole, b.args[0] + 0.5 * apart, 0.5 * (a.args[2] + b.args[2])];
        let mut path = vec![s];
        for k in 1..steps {
            let dt = whole * (1. - k as f64 / steps as f64);
            let mut found = None;
            for _ in 0..16 {
                let visit = |sign: f64| {
                    let (u, t) = (x[1] + 0.5 * sign * x[0] * dt, x[2] + 0.5 * sign * dt);
                    let v = solve::unwrap_edge(e, u);
                    if !(e.t[0]..=e.t[1]).contains(&v) || !(self.span[0]..=self.span[1]).contains(&t) {
                        return None;
                    }
                    let m = self.path.at(t).ok()?;
                    let (p, d) = c.d1(v);
                    Some((m.point(p), m.vector(d), m.velocity(p), [v, 0., t]))
                };
                let (l, r) = (visit(1.)?, visit(-1.)?);
                let gap = sub(l.0, r.0);
                let cols = [scale(add(l.1, r.1), 0.5 * dt), sub(l.1, r.1), sub(l.2, r.2)];
                let mut mat = [0, 1, 2].map(|k| cols.map(|c| c[k]));
                let mut step = gap;
                if !lu_solve(3, mat.as_flattened_mut(), &mut step) {
                    return None;
                }
                let moved = norm(l.1) * (step[1].abs() + (step[0] * dt).abs()) + norm(l.2) * step[2].abs();
                if norm(gap) < self.tol && moved < self.tol * 32. {
                    found = Some((l, r));
                    break;
                }
                x = sub(x, step);
                if !x.iter().all(|x| x.is_finite()) {
                    return None;
                }
            }
            let (l, r) = found?;
            let prev = *path.last()?;
            let side = |h: Hit, (p, d, w, args): (V, V, V, V)| {
                let n = normalised(cross(d, w))?;
                Some(Hit { args, point: p, normal: scale(n, dot(n, h.normal).signum()), ..h })
            };
            let sides = [side(prev.sides[0], l)?, side(prev.sides[1], r)?];
            let point = scale(add(l.0, r.0), 0.5);
            let tangent = normalised(cross(sides[0].normal, sides[1].normal))?;
            let tangent = scale(tangent, dot(tangent, prev.tangent).signum());
            let went = sub(point, prev.point);
            if dot(went, tangent) < 0.9 * norm(went)
                || dot(went, prev.tangent) < 0.9 * norm(went)
                || norm(sub(end.point, point)) >= norm(sub(end.point, prev.point))
                || self.over(point)
            {
                return None;
            }
            path.push(Seam { point, sides, tangent, ..prev });
        }
        let last = *path.last()?;
        // What is left goes with the square of the time.
        let left = norm(sub(end.point, last.point)) / norm(sub(end.point, s.point));
        if left > 4. / (steps * steps) as f64 || dot(sub(end.point, last.point), last.tangent) <= 0. {
            return None;
        }
        path.push(Seam { point: end.point, sides: [end.sectors[0]; 2], ..last });
        Some(path)
    }

    fn diagonal(
        &self,
        [a, b, c, d]: [Seam; 4],
        kind: SeamKind,
        reach: f64,
    ) -> Option<(Vec<Seam>, [Junction; 2])> {
        let corner = |x: Seam, y: Seam| {
            let s = Seam {
                kind,
                sides: [y.sides[1], x.sides[0]],
                ..x
            };
            let j = self.junction(&[x, y, s], reach)?;
            for (i, t) in [x, y].iter().enumerate() {
                let ends = [j.sectors[i], j.sectors[i + 1]];
                for (p, q) in t.sides.iter().zip(ends) {
                    // An edge's sheet can turn far in the last of a trim.
                    if (p.args[2] - q.args[2]).abs() > 0.01 * (self.span[1] - self.span[0])
                        || (dot(p.normal, q.normal) < 0.8 && !self.approaches(*t, ends, j.point))
                    {
                        return None;
                    }
                }
            }
            Some(j)
        };
        let l = corner(a, b)?;
        let r = corner(c, d)?;
        let left = [l.sectors[2], l.sectors[0]];
        let right = [r.sectors[0], r.sectors[2]];
        let path = self.short_arc(left, right, kind, reach)?;
        Some((path, [l, r]))
    }

    // A short source edge can contribute an entire three-sided
    // patch without any of the original lines hitting its interior.
    // In cyclic order A,B,D are cap faces and C is a moving edge.
    // The missing sheet M connects the ABC corner to the other two
    // corners. Require material incidence at both ends of M.
    fn corner_triangle(
        &self,
        paths: &[Vec<Seam>],
        fan: [EndUse; 4],
        reach: f64,
    ) -> Option<([Vec<Seam>; 3], [Junction; 3])> {
        use Generator::{Edge, End, Start};
        use SeamKind::{Boundary, Crossing};
        let [x, y, z, w] = fan.map(|u| end_seam(paths, u));
        if [x, y, z, w].map(|s| s.kind) != [Boundary, Boundary, Crossing, Boundary] {
            return None;
        }
        let [a, _, c, d] = [x, y, z, w].map(|s| s.sides[0]);
        let (i, j, k) = match [a.generator, y.sides[0].generator, c.generator, d.generator] {
            [Start(i), Start(_), Edge(k), Start(j)] | [End(i), End(_), Edge(k), End(j)] => {
                (i, j, k)
            }
            _ => return None,
        };
        let incoming = self.tool.edge(self.edges[k]);
        let mut candidates = self.tool.faces()[i]
            .loops
            .iter()
            .flatten()
            .filter_map(|co| {
                let e = self.tool.edge(co.edge);
                let first = e.v.iter().position(|v| incoming.v.contains(v))?;
                let last = e.v[1 - first];
                (co.edge != self.edges[k]
                    && self.tool.faces()[j]
                        .loops
                        .iter()
                        .flatten()
                        .any(|c| self.tool.edge(c.edge).v.contains(&last)))
                .then_some(co.edge)
            });
        let id = candidates.next()?;
        if candidates.next().is_some() {
            return None;
        }
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(curve) = &e.curve else {
            return None;
        };
        let u = (e.t[0] + e.t[1]) * 0.5;
        let (p, v) = curve.d1(u);
        let t = a.args[2];
        let m = self.path.at(t).ok()?;
        let twist = Twist::body(m);
        let [l, r] = self.edge_flow(id.index(), u, twist, p)?;
        if (l > 0.) == (r > 0.) || l == 0. || r == 0. {
            return None;
        }
        let normal = normalised(m.vector(cross(v, twist.velocity(p))))?;
        let mid = Hit {
            point: m.point(p),
            args: [u, 0., t],
            normal: scale(normal, l.signum()),
            generator: Edge(id.index()),
            distance: 0.,
        };
        let link = |a, b, kind| Seam {
            sides: [a, b],
            point: mid.point,
            tangent: [0.; 3],
            kind,
        };
        let j0 = self.junction(
            &[x, y, link(c, mid, Boundary), link(mid, a, Boundary)],
            reach,
        )?;
        let j1 = self.junction(&[z, link(d, mid, Crossing), link(mid, c, Boundary)], reach)?;
        let j2 = self.junction(&[w, link(a, mid, Boundary), link(mid, d, Crossing)], reach)?;
        let (s, q, r) = (&j0.sectors, &j1.sectors, &j2.sectors);
        let paths = [
            self.short_arc([s[2], s[3]], [q[0], q[2]], Boundary, reach)?,
            self.short_arc([q[1], q[2]], [r[0], r[2]], Crossing, reach)?,
            self.short_arc([r[1], r[2]], [s[0], s[3]], Boundary, reach)?,
        ];
        Some((paths, [j0, j1, j2]))
    }

    pub(super) fn short_arc(
        &self,
        left: [Hit; 2],
        right: [Hit; 2],
        kind: SeamKind,
        reach: f64,
    ) -> Option<Vec<Seam>> {
        let start = scale(add(left[0].point, left[1].point), 0.5);
        let end = scale(add(right[0].point, right[1].point), 0.5);
        let delta = sub(end, start);
        let length = norm(delta);
        if length > reach || length < 16. * self.source_threshold() {
            return None;
        }
        let axis = unit(delta);
        let mut sides = left;
        let mut path = Vec::new();
        for t in [0.25, 0.5, 0.75] {
            let p = add(start, scale(delta, t));
            let mut s = match kind {
                SeamKind::Boundary => self.boundary_in(sides, p, length / 32.),
                SeamKind::Crossing => {
                    let mut guess = left;
                    for (h, g) in guess.iter_mut().zip(right) {
                        h.args = add(h.args, scale(sub(g.args, h.args), t));
                        h.normal = normalised(add(h.normal, scale(sub(g.normal, h.normal), t)))?;
                        h.point = p;
                    }
                    self.short_crossing(guess, p, length / 32.)
                }
                _ => return None,
            }
            .ok()??;
            if dot(s.tangent, axis) < 0. {
                s.tangent = scale(s.tangent, -1.)
            }
            if dot(s.tangent, axis) < 0.99 || norm(sub(s.point, p)) > length * 0.05 {
                return None;
            }
            if path.is_empty() {
                path.push(Seam {
                    point: start,
                    sides: left,
                    ..s
                })
            }
            sides = s.sides;
            path.push(s);
        }
        path.push(Seam {
            point: end,
            sides: right,
            ..*path.last()?
        });
        for p in path.windows(2) {
            for (a, b) in p[0].sides.iter().zip(p[1].sides) {
                if a.generator != b.generator
                    || dot(a.normal, b.normal) < 0.99
                    || (a.args[2] - b.args[2]).abs() > 0.001 * (self.span[1] - self.span[0])
                {
                    return None;
                }
            }
        }
        Some(path)
    }
}

impl Envelope<'_> {
    // Two contact boundaries can cross inside an edge chart. Their
    // restriction to the common coedge has just two unknowns (u,t).
    // Solve both contact equations, including the derivative of each
    // pcurve, instead of intersecting nearly coincident 3D curves.
    pub(super) fn contact_crossing(&self, a: &[Seam], b: &[Seam]) -> Option<[(usize, Seam); 2]> {
        let Generator::Edge(i) = a[0].sides[0].generator else {
            return None;
        };
        let id = *self.edges.get(i)?;
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let period = (e.t[1] - e.t[0]) * if e.closed() { 1. } else { 4. };
        let side = |s: Seam| {
            let Generator::Face(j) = s.sides[1].generator else {
                return None;
            };
            let co = self
                .tool
                .edge_uses(id)
                .iter()
                .find(|s| s.face.index() == j)?;
            let f = self.tool.face(co.face);
            Some((j, &f.surface, &f.loops[co.lp][co.at].pcurve))
        };
        let incident = [side(a[0])?, side(b[0])?];
        if incident[0].0 == incident[1].0 {
            return None;
        }
        let uv = |s: Seam| {
            let [u, _, t] = s.sides[0].args;
            [u, t]
        };
        let det = |[x, y]: Uv, [v, w]: Uv| x * w - y * v;
        let minus = |x: Uv, y: Uv| [x[0] - y[0], x[1] - y[1]];
        for (l, pair) in a.windows(2).enumerate() {
            let x = uv(pair[0]);
            let dx = minus(uv(pair[1]), x);
            if dx[0].abs() > period * 0.5 {
                continue;
            }
            for (r, other) in b.windows(2).enumerate() {
                let y = uv(other[0]);
                let dy = minus(uv(other[1]), y);
                if dy[0].abs() > period * 0.5 {
                    continue;
                }
                let d = det(dx, dy);
                if d == 0. {
                    continue;
                }
                let z = minus(y, x);
                let s = det(z, dy) / d;
                let t = det(z, dx) / d;
                if !(0.0..=1.).contains(&s) || !(0.0..=1.).contains(&t) {
                    continue;
                }
                let q = [x[0] + s * dx[0], x[1] + s * dx[1]];
                let correct = |[u, t]: Uv| {
                    if !(e.t[0]..=e.t[1]).contains(&u)
                        || !(self.span[0]..=self.span[1]).contains(&t)
                    {
                        return None;
                    }
                    let m = self.path.at(t).ok()?;
                    let row = |(j, surface, pc): (_, _, &crate::topo::Pcurve)| {
                        let [x, y] = pc.at(u, e, surface, self.tool.vertices());
                        let [du, dv] = pc.derivative(u, e, surface, self.tool.vertices());
                        let (_, fu, fv, w, [a, b, gt]) = self.contact(j, [x, y, t], m)?;
                        Some(([du * a + dv * b, gt], dot(cross(fu, fv), w)))
                    };
                    let (a, g) = row(incident[0])?;
                    let (b, h) = row(incident[1])?;
                    let d = det(a, b);
                    if d.abs() <= 1e-10 * (a[0].abs() * b[1].abs() + a[1].abs() * b[0].abs()) {
                        return None;
                    }
                    Some([u - (g * b[1] - h * a[1]) / d, t - (a[0] * h - b[0] * g) / d])
                };
                let Some([u, t]) = (0..8).try_fold(q, |q, _| correct(q)) else {
                    continue;
                };
                if !u.is_finite() || !t.is_finite() {
                    continue;
                }
                let Some(m) = self.path.at(t).ok() else {
                    continue;
                };
                if !(e.t[0]..=e.t[1]).contains(&u) {
                    continue;
                }
                let hit = Hit {
                    point: m.point(c.d1(u).0),
                    args: [u, 0., t],
                    ..pair[0].sides[0]
                };
                let cut = |p: &[Seam], k: usize| {
                    let (_, s) = self.cut_contact(&p[k..=k + 1], hit, period)?;
                    if [p[k], p[k + 1]]
                        .iter()
                        .any(|q| norm(sub(q.point, s.point)) < self.source_threshold())
                    {
                        return None;
                    }
                    Some((k, s))
                };
                if let (Some(a), Some(b)) = (cut(a, l), cut(b, r)) {
                    return Some([a, b]);
                }
            }
        }
        None
    }

    /// Resolve crossings of two tangent traces on a common edge chart.
    /// Split the edge wire into lobes, preserving traversal of both
    /// incident face wires and every previously sewn endpoint.
    pub fn split_contacts(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
    ) -> Result<Network, KernelError> {
        let mut clipped = net.clipped(paths)?;
        net = Network::assemble(&clipped, net.vertices)?;
        // Independent circuits on the same sheet can both wind around
        // the source edge. At the first crossing they become one walk.
        // A second crossing then separates the two exposed lobes.
        let mut exhausted = std::collections::BTreeSet::new();
        loop {
            let mut split = None;
            let mut contacts = std::collections::BTreeMap::<usize, Vec<(usize, EndUse)>>::new();
            'search: for (wire, w) in net.wires.iter().enumerate() {
                let Generator::Edge(i) = w.generator else {
                    continue;
                };
                let other = contacts.entry(i).or_default();
                for mut a in w
                    .uses
                    .iter()
                    .copied()
                    .filter(|u| u.side == 0 && clipped[u.arc][0].kind == SeamKind::Tangent)
                {
                    for &(j, b) in other.iter() {
                        let key = (a.arc.min(b.arc), a.arc.max(b.arc));
                        if exhausted.contains(&key) {
                            continue;
                        }
                        let Some(cuts) = self.contact_crossing(&clipped[a.arc], &clipped[b.arc])
                        else {
                            exhausted.insert(key);
                            continue;
                        };
                        if wire != j {
                            // Adjacent halves of an exposed sector share
                            // the same speed order.
                            let half = |u: EndUse, k: usize| clipped[u.arc][k + u.last as usize];
                            let Some([x, y, v, z]) = self.speed_orders([
                                half(a, cuts[0].0),
                                half(a.opposite(), cuts[0].0),
                                half(b, cuts[1].0),
                                half(b.opposite(), cuts[1].0),
                            ]) else {
                                continue;
                            };
                            if !(x * y < 0. && v * z < 0.) {
                                continue;
                            }
                            if x * z < 0. {
                                a = a.opposite()
                            }
                        }
                        split = Some(([a, b], cuts));
                        break 'search;
                    }
                    other.push((wire, a));
                }
            }
            let Some((uses, cuts)) = split else { break };
            let mut sectors = Vec::new();
            let mut fan = Vec::new();
            let mut gap: f64 = 0.;
            for (u, (k, s)) in uses.into_iter().zip(cuts) {
                let mut halves = split_at(&mut clipped, &mut net, u.arc, k, s);
                if u.last {
                    halves.reverse()
                }
                fan.extend([halves[0], halves[1].other()]);
                sectors.extend(s.sides);
                gap = gap.max(norm(sub(s.point, s.sides[1].point)));
            }
            net.vertices.push((
                Junction {
                    point: cuts[0].1.point,
                    sectors,
                    gap,
                },
                fan,
            ));
            net = Network::assemble(&clipped, net.vertices)?;
        }
        net = self.finish_contacts(&mut clipped, net)?;
        *paths = clipped;
        Ok(net)
    }

    // Transverse visibility probes can lose the edge on *both*
    // approaches to a rank loss. Use an independently traced contact
    // on the opposite face to bracket and solve the missing crossing.
    fn finish_contacts(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
    ) -> Result<Network, KernelError> {
        let tips: Vec<_> = net
            .ends
            .iter()
            .enumerate()
            .flat_map(|(i, e)| {
                (0..2).filter_map(move |k| e[k].is_none().then_some(EndUse::at(2 * i + k, 0)))
            })
            .filter(|u| paths[u.arc][0].kind == SeamKind::Tangent)
            .collect();
        for (i, &a) in tips.iter().enumerate() {
            if !net.is_open(a) {
                continue;
            }
            let l = end_seam(paths, a);
            let mut options = Vec::new();
            for &b in &tips[i + 1..] {
                if a.arc == b.arc || !net.is_open(b) {
                    continue;
                }
                let r = end_seam(paths, b);
                if l.sides.map(|h| h.generator) != r.sides.map(|h| h.generator)
                    || norm(sub(l.point, r.point)) > self.size * 0.005
                    || (l.sides[0].args[2] - r.sides[0].args[2]).abs()
                        > 0.005 * (self.span[1] - self.span[0])
                {
                    continue;
                }
                for (j, path) in paths.iter().enumerate() {
                    if path[0].kind != SeamKind::Tangent
                        || path[0].sides[0].generator != l.sides[0].generator
                    {
                        continue;
                    }
                    let Some([(_, root), (k, cut)]) = self.contact_crossing(&[l, r], path) else {
                        continue;
                    };
                    let Some(left) = self.approach_contact(a, l, root) else {
                        continue;
                    };
                    let Some(right) = self.approach_contact(b, r, root) else {
                        continue;
                    };
                    let Some([x, y, v, w]) = self.speed_orders([l, r, path[k], path[k + 1]]) else {
                        continue;
                    };
                    if x * y < 0. && v * w < 0. {
                        options.push((b, j, k, root, cut, left, right, x * w < 0.))
                    }
                }
            }
            if options.len() != 1 {
                continue;
            }
            let (b, j, k, root, cut, left, right, reverse) = options.pop().unwrap();
            for (u, extension) in [(a, left), (b, right)] {
                if u.last {
                    paths[u.arc].extend(extension)
                } else {
                    paths[u.arc].splice(0..0, extension.into_iter().rev());
                }
            }
            let mut halves = split_at(paths, &mut net, j, k, cut);
            if reverse {
                halves.reverse();
            }
            let joint = Junction {
                point: root.point,
                sectors: vec![root.sides[0], root.sides[1], cut.sides[0], cut.sides[1]],
                gap: [root, cut]
                    .map(|s| norm(sub(s.point, s.sides[1].point)))
                    .into_iter()
                    .fold(0., f64::max),
            };
            net.vertices
                .push((joint, vec![a, b.other(), halves[0], halves[1].other()]));
            net = Network::assemble(paths, net.vertices)?;
        }
        Ok(net)
    }

    pub(super) fn speed_orders(&self, stations: [Seam; 4]) -> Option<[f64; 4]> {
        let Generator::Edge(i) = stations[0].sides[0].generator else {
            return None;
        };
        let EdgeCurve::Curve(c) = &self.tool.edge(self.edges[i]).curve else {
            return None;
        };
        let mut out = [0.; 4];
        for (x, s) in out.iter_mut().zip(stations) {
            let [u, _, t] = s.sides[0].args;
            let [l, r] = self.edge_flow(i, u, Twist::body(self.path.at(t).ok()?), c.d1(u).0)?;
            *x = l - r;
        }
        Some(out)
    }

    fn approach_contact(&self, u: EndUse, tip: Seam, root: Seam) -> Option<Vec<Seam>> {
        self.approach_contact_in(u, tip, root, false)
    }

    fn approach_contact_in(
        &self,
        u: EndUse,
        tip: Seam,
        mut root: Seam,
        cap_pinch: bool,
    ) -> Option<Vec<Seam>> {
        let delta = sub(root.point, tip.point);
        let dir = normalised(delta)?;
        let sign = if u.last { 1. } else { -1. };
        if sign * dot(dir, tip.tangent) < 0.99 || norm(delta) < 16. * self.source_threshold() {
            return None;
        }
        let [edge, face] = tip.sides;
        let mut out = Vec::new();
        for t in [0.25, 0.5, 0.75] {
            let p = add(tip.point, scale(delta, t));
            let mut s = if cap_pinch {
                let (Generator::Edge(i), Generator::Face(j)) = (edge.generator, face.generator)
                else {
                    return None;
                };
                let raw = self
                    .restrict_contact(i, edge.args[0], edge.args[2], j, None, p)
                    .ok()??;
                let [l, r] = raw.sides;
                let offset = normalised(cross(raw.tangent, r.normal))?;
                let gap = norm(sub(l.point, r.point));
                let exposed = |width| {
                    let eps: f64 = self.tol * width;
                    if eps <= gap * 6. {
                        return false;
                    }
                    let mask = |h: Hit, d: f64| {
                        self.exterior_visit(
                            add(raw.point, scale(offset, d * eps)),
                            r.normal,
                            raw.tangent,
                            h,
                            eps,
                        )
                        .ok()
                    };
                    matches!(
                        [mask(l, 1.), mask(r, 1.), mask(l, -1.), mask(r, -1.)],
                        [Some(true), Some(false), Some(false), Some(true)]
                            | [Some(false), Some(true), Some(true), Some(false)]
                    )
                };
                if ![500., 50.].into_iter().any(exposed) {
                    return None;
                }
                raw
            } else {
                self.join_in(edge, face, p, self.tol * 500.).ok()??
            };
            if norm(sub(s.point, p)) > 0.02 * norm(delta)
                || dot(s.tangent, dir).abs() < 0.99
                || s.sides
                    .iter()
                    .zip(tip.sides)
                    .any(|(x, y)| dot(x.normal, y.normal) < 0.99)
            {
                return None;
            }
            s.tangent = scale(s.tangent, sign * dot(s.tangent, dir).signum());
            out.push(s);
        }
        root.tangent = scale(root.tangent, sign * dot(root.tangent, dir).signum());
        out.push(root);
        Some(out)
    }
}

pub(super) fn split_at(
    paths: &mut Vec<Vec<Seam>>,
    net: &mut Network,
    index: usize,
    k: usize,
    s: Seam,
) -> [EndUse; 2] {
    let arc = paths.len();
    let mut tail = paths[index].split_off(k + 1);
    paths[index].push(s);
    tail.insert(0, s);
    paths.push(tail);
    if let Some(id) = net.ends[index][1] {
        for old in &mut net.vertices[id].1 {
            if old.arc == index && old.last {
                old.arc = arc
            }
        }
    }
    [EndUse::at(2 * index + 1, 0), EndUse::at(2 * arc, 0)]
}

impl Envelope<'_> {
    // A pinching edge can interrupt a tangent all the way back to
    // the cap. Look for a fan Edge -> Face -> Cap -> Cap -> Edge.
    // The stationary time at the pinch must lie strictly between
    // the other two visits on the contact. Splice the two lobes
    // only after both halves have been verified independently.
    fn cap_pinches(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network, reach: f64) -> Network {
        let free = (0..2 * paths.len())
            .filter(|&i| net.ends[i / 2][i % 2].is_none())
            .map(|i| EndUse::at(i, 0))
            .collect::<Vec<_>>();
        for &tip in &free {
            let s = end_seam(paths, tip);
            if s.kind != SeamKind::Tangent || !net.is_open(tip) {
                continue;
            }
            let Generator::Edge(i) = s.sides[0].generator else {
                continue;
            };
            let edge = self.tool.edge(self.edges[i]);
            let period = (edge.t[1] - edge.t[0]) * if edge.closed() { 1. } else { 4. };
            let pinches = net
                .vertices
                .iter()
                .enumerate()
                .filter_map(|(id, (j, fan))| {
                    let h = j.sectors[0];
                    (fan.len() == 1
                        && h.generator == s.sides[0].generator
                        && norm(sub(h.point, s.point)) < reach * 32.)
                        .then_some((id, h))
                })
                .collect::<Vec<_>>();
            let [(id, pinch)] = pinches.as_slice() else {
                continue;
            };
            let pick = |kind: SeamKind, from: Generator, point: V, r: f64| {
                let mut choices = free.iter().flat_map(|&u| [u, u.other()]).filter(|&u| {
                    let a = end_seam(paths, u);
                    net.is_open(u)
                        && a.kind == kind
                        && a.sides[0].generator == from
                        && norm(sub(a.point, point)) <= r
                });
                let a = choices.next()?;
                choices.next().is_none().then_some(a)
            };
            let Some(b) = pick(SeamKind::Cap, s.sides[1].generator, s.point, reach * 32.) else {
                continue;
            };
            let y = end_seam(paths, b);
            let Some(c) = pick(SeamKind::Boundary, y.sides[1].generator, y.point, reach) else {
                continue;
            };
            let z = end_seam(paths, c);
            let Some(d) = pick(SeamKind::Boundary, s.sides[0].generator, y.point, reach) else {
                continue;
            };
            let d = d.other();
            let fan = [tip, b, c, d];
            let w = end_seam(paths, d);
            if w.sides[0].generator != z.sides[1].generator
                || !matches!(
                    (z.sides[0].generator, z.sides[1].generator),
                    (Generator::Start(_), Generator::Start(_))
                        | (Generator::End(_), Generator::End(_))
                )
            {
                continue;
            }
            let Some(j) = self.junction(&[s, y, z, w], reach * 32.) else {
                continue;
            };
            let root = Seam {
                point: j.point,
                sides: [j.sectors[0], j.sectors[1]],
                ..s
            };
            if fan.iter().any(|&u| {
                let a = end_seam(paths, u);
                let delta = sub(j.point, a.point);
                let sign = if u.last { 1. } else { -1. };
                (u != tip && norm(delta) > reach)
                    || sign * dot(delta, a.tangent) < 0.98 * norm(delta)
            }) {
                continue;
            }
            let t = pinch.args[2];
            if (t - root.sides[0].args[2]) * (t - s.sides[0].args[2]) >= 0. {
                continue;
            }
            let Some((_, mut mid)) = self.cut_contact(&[s, root], *pinch, period) else {
                continue;
            };
            // At rank loss the edge normal depends on the approach.
            // Along this tangent trim its limit is the face normal.
            mid.sides[0].normal = mid.sides[1].normal;
            let Some(mut link) = self.approach_contact_in(tip, s, mid, true) else {
                continue;
            };
            let Some(tail) = self.approach_contact_in(tip, mid, root, true) else {
                continue;
            };
            link.pop(); // splice_returns inserts the exact pinch.
            link.extend(tail);
            let mut vertices = net.vertices.clone();
            vertices.push((j, fan.to_vec()));
            let Ok(next) = Network::assemble(paths, vertices) else {
                continue;
            };
            let mut trial = paths.clone();
            if tip.last {
                trial[tip.arc].extend(link)
            } else {
                trial[tip.arc].splice(0..0, link.into_iter().rev());
            }
            // Validate the actual splice before committing this fan.
            // A second contact can make the choice ambiguous.
            let Ok(joined) = self.splice_returns(&mut trial, next) else {
                continue;
            };
            if joined.vertices[*id].1.len() != 3
                || !joined.vertices[*id].1.iter().any(|u| u.arc == tip.arc)
            {
                continue;
            }
            *paths = trial;
            net = joined;
        }
        net
    }
}

#[test]
fn contact_crossing_on_a_rotating_block() {
    let tool = crate::build::block([-1.; 3], [1.; 3]).unwrap();
    let z = [0.25, -1. / 12., -1. / 12., 0.25];
    let path = Trajectory::bezier_tumble(
        [0., 1., 1.],
        std::array::from_fn(|i| [i as f64 / 3., 1. + z[i], 1. + z[i]]),
        [0., 0., 1.],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    let edge = tool
        .edge_ids()
        .find(|&id| {
            tool.edge(id)
                .v
                .iter()
                .all(|&v| tool.vertex(v).p[1..] == [1., 1.])
        })
        .unwrap();
    // For the y=1 contact x=sin(t)-2(t-1/2)cos(t). The z=1
    // restriction instead fixes t=1/2 across the whole edge.
    let branch = |axis: usize| {
        let face = tool
            .edge_uses(edge)
            .iter()
            .find(|s| tool.face(s.face).surface.frame().z[axis].abs() > 0.99)
            .unwrap()
            .face;
        [-0.05_f64, 0.04].map(|dt| {
            let (x, t) = if axis == 1 {
                let t = 0.5 + dt;
                (t.sin() - 2. * dt * t.cos(), t)
            } else {
                (0.5_f64.sin() + dt, 0.5)
            };
            let p = [x, 1., 1.];
            let m = path.at(t).unwrap();
            let point = m.point(p);
            let normal = m.vector(tool.face(face).surface.frame().z);
            let (u, _) = boundary::nearest(tool.edge(edge), p).unwrap();
            let hit = Hit {
                point,
                normal,
                generator: Generator::Edge(edge.index()),
                args: [u, 0., t],
                distance: 0.,
            };
            let [a, b, _] = tool.face(face).surface.frame().local(p);
            Seam {
                kind: SeamKind::Tangent,
                point,
                tangent: m.vector([1., 0., 0.]),
                sides: [
                    hit,
                    Hit {
                        generator: Generator::Face(face.index()),
                        args: [a, b, t],
                        ..hit
                    },
                ],
            }
        })
    };
    let (a, b) = (branch(1), branch(2));
    let expected = path.at(0.5).unwrap().point([0.5_f64.sin(), 1., 1.]);
    for (_, s) in env.contact_crossing(&a, &b).unwrap() {
        assert!(norm(sub(s.point, expected)) < 1e-10);
        assert!((s.sides[0].args[2] - 0.5).abs() < 1e-10);
    }
    assert!(env.contact_crossing(&a, &a).is_none());
}

#[test]
fn recover_small_triangular_edge_sheet() {
    use crate::build;
    // The short horizontal ledge in this stepped profile moves by
    // (-t,-t,-t). The top ledge edge contributes a triangle bounded
    // by t=0, x_source=w and x_source=t on the other wall.
    let w = 3e-5;
    let points = [
        [-1., -1., 0.],
        [0., -1., 0.],
        [0.; 3],
        [w, 0., 0.],
        [w, 1., 0.],
        [-1., 1., 0.],
    ];
    let profile = build::Profile {
        origin: points[0],
        normal: [0., 0., 1.],
        names: vec![],
        loops: vec![(0..6)
            .map(|i| build::ProfileEdge::Line {
                a: points[i],
                b: points[(i + 1) % 6],
            })
            .collect()],
    };
    let tool = build::prism(&profile, -1., 1.).unwrap();
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        std::array::from_fn(|i| [-(i as f64) / 3.; 3]),
        [0.; 3],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    let cap = |axis: usize, h: f64| {
        let mut n = [0.; 3];
        n[axis] = 1.;
        let (i, f) = tool
            .faces()
            .iter()
            .enumerate()
            .find(|(_, f)| {
                let frame = f.surface.frame();
                (frame.o[axis] - h).abs() < 1e-10 && frame.z[axis].abs() > 0.99
            })
            .unwrap();
        let point = [w, 0., 1.];
        let [u, v] = f.surface.inverse(point);
        Hit {
            generator: Generator::Start(i),
            point,
            args: [u, v, 0.],
            normal: n,
            distance: 0.,
        }
    };
    let (i, e) = tool
        .edges()
        .iter()
        .enumerate()
        .find(|(_, e)| {
            e.v.iter().all(|&v| {
                let [x, y, _] = tool.vertex(v).point();
                (x - w).abs() < 1e-10 && y == 0.
            })
        })
        .unwrap();
    let [l, r] = e.t.map(|u| e.point(u, tool.vertices())[2]);
    let at = |h: f64, t: f64| Hit {
        generator: Generator::Edge(i),
        args: [e.t[0] + (e.t[1] - e.t[0]) * (h - l) / (r - l), 0., t],
        normal: unit([1., -1., 0.]),
        point: [w - t, -t, h - t],
        distance: 0.,
    };
    let [a, b, d] = [cap(2, 1.), cap(0, w), cap(0, 0.)];
    let mut paths: Vec<Vec<_>> = (0..4).map(|_| Vec::new()).collect();
    for h in [0.0002, 0.1] {
        let z = at(1. - h, w);
        let dp = Hit {
            point: z.point,
            ..d
        };
        let s = [
            env.boundary([a, b], [w, h, 1.]).unwrap().unwrap(),
            env.boundary([b, at(1. - h, 0.)], [w, 0., 1. - h])
                .unwrap()
                .unwrap(),
            env.intersect([z, dp], z.point).unwrap().unwrap(),
            env.boundary([d, a], [0., -h, 1.]).unwrap().unwrap(),
        ];
        for (p, q) in paths.iter_mut().zip(s) {
            p.push(q)
        }
    }
    let net = Network::assemble(&paths, vec![]).unwrap();
    let net = env.bridge_short_trims(&mut paths, net, 0.001).unwrap();
    assert_eq!(net.vertices.len(), 3);
    assert_eq!(paths.len(), 7);
    let ring = net.wires.iter().find(|w| w.closed).unwrap();
    assert_eq!(ring.uses.len(), 3);
    assert!(net
        .vertices
        .iter()
        .any(|(j, _)| norm(sub(j.point, [0., -w, 1. - w])) < 1e-9));
    net.clipped(&paths).unwrap();
}

#[test]
fn continue_self_contact_to_pinch() {
    use crate::build;
    let (s, c) = 2.5_f64.sin_cos();
    let n = [-s, 0., c];
    let tool = build::prism(&build::disc([0.; 3], n, 2.), 0., 1.).unwrap();
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        [0.25, -1. / 12., -1. / 12., 0.25].map(|v| [-s * v * 25., c * v * 25., 0.]),
        [0., 5., 5.],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
    let (i, f) = tool
        .faces()
        .iter()
        .enumerate()
        .find(|(_, f)| f.surface.kind() == "plane" && norm(f.surface.frame().o) < 1e-10)
        .unwrap();
    // In coordinates rotated back by 2.5 radians about z, the
    // normal is (sin h cos h, sin² h, cos h) and origin (0,h²,0).
    // Requiring double contact at ±h determines y and z. They tend
    // to zero as the two stationary plane visits coalesce.
    let h = 0.02_f64;
    let (u, v) = h.sin_cos();
    let d = 2. * h * u * u / (2. * u * v + u * u * u / v);
    let y = h * h + d;
    let point = [-s * y, c * y, -d * u * u / v];
    let sides = [0.5 - h / 5., 0.5 + h / 5.].map(|t| {
        let m = path.at(t).unwrap();
        let [a, b, z] = f.surface.frame().local(m.inverse().point(point));
        assert!(z.abs() < 1e-12);
        Hit {
            generator: Generator::Face(i),
            point,
            normal: m.vector(scale(n, -1.)),
            distance: 0.,
            args: [a, b, t],
        }
    });

    let (samples, end) = env.trace_pinch(sides, point, 0.001).unwrap();
    assert!(norm(end.point) < 1e-9);
    assert!(env.trace_pinch(sides, point, 1e-6).is_none());
    for sample in &samples[1..samples.len() - 1] {
        let h = 5. * (sample.sides[1].args[2] - 0.5);
        let (u, v) = h.sin_cos();
        let d = 2. * h * u * u / (2. * u * v + u * u * u / v);
        let y = h * h + d;
        assert!(norm(sub(sample.point, [-s * y, c * y, -d * u * u / v])) < 1e-7);
    }
}
