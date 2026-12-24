use super::*;
use Generator::*;
use SeamKind::*;

impl Envelope<'_> {
    // A short strip of double coverage can separate two visible
    // contacts on the same material edge. Locate the second visit
    // by taking an outward section at a predicted hidden contact.
    fn double_fold(&self, a: Seam, b: Seam, reach: f64) -> Option<(Vec<Seam>, Vec<Junction>)> {
        let [Edge(i), Face(j)] = a.sides.map(|h| h.generator) else {
            return None;
        };
        let old = a.sides[0];
        let [u, _, t] = scale(add(old.args, b.sides[0].args), 0.5);
        let mid = scale(add(a.point, b.point), 0.5);
        let q = self.restrict_contact(i, u, t, j, None, mid).ok()??;
        let hits = self.section(q.point, q.sides[1].normal).ok()?;
        let remote = hits.iter().find(|h| {
            h.generator == Face(j) && h.distance > self.source_threshold() && h.distance < reach
        })?;
        let seed = self.intersect([q.sides[0], *remote], q.point).ok()??;
        if norm(sub(seed.point, q.point)) > reach {
            return None;
        }
        let path = self.rim_path(seed, reach);
        if path.len() < 5 {
            return None;
        }
        let mut corners = Vec::new();
        for &s in [path.first()?, path.last()?] {
            let tangent = Seam {
                kind: Tangent,
                sides: [s.sides[1], s.sides[0]],
                ..s
            };
            let j = self.junction(&[s, tangent], reach)?;
            if norm(sub(j.point, s.point)) > reach {
                return None;
            }
            corners.push(j);
        }
        Some((path, corners))
    }

    // A ray exactly through a smooth contact can count two almost
    // coincident hits. Test both transverse offsets instead.
    // The occluder must be a distinct visit to the same smooth face.
    fn covered_tangent(&self, path: &[Seam]) -> bool {
        if path.len() < 3 || path[0].kind != SeamKind::Tangent {
            return false;
        }
        path.iter().all(|s| {
            let [_, face] = s.sides;
            if !matches!(face.generator, Face(_)) {
                return false;
            }
            let d = face.normal;
            let Some(y) = normalised(cross(d, s.tangent)) else {
                return false;
            };
            let eps = self.tol * 8.;
            [-1., 1.].into_iter().all(|sign| {
                let x = add(s.point, scale(y, sign * 2. * self.source_threshold()));
                self.section(x, d).is_ok_and(|hits| {
                    hits.chunks_exact(2).any(|pair| {
                        let h = pair[1];
                        pair[0].distance < -eps
                            && h.distance > eps
                            && h.generator == face.generator
                            && (h.args[2] - face.args[2]).abs()
                                > 1e-6 * (self.span[1] - self.span[0])
                    })
                })
            })
        })
    }
    pub(super) fn regular(&self, a: Seam, b: Seam, restart: bool) -> Option<Vec<Seam>> {
        let delta = sub(b.point, a.point);
        let dir = normalised(delta)?;
        let n = ((norm(delta) / (self.size * 5e-4)).ceil() as usize).max(8);
        let mut path = Vec::new();
        for k in 1..n {
            let f = k as f64 / n as f64;
            let p = add(a.point, scale(delta, f));
            let mut q = match a.kind {
                Boundary => self.untrimmed_boundary(a.sides, p).ok()??,
                Tangent => {
                    let [Edge(i), Face(j)] = a.sides.map(|h| h.generator) else {
                        return None;
                    };
                    let [u, _, t] = add(
                        a.sides[0].args,
                        scale(sub(b.sides[0].args, a.sides[0].args), f),
                    );
                    self.restrict_contact(i, u, t, j, None, p).ok()??
                }
                _ => return None,
            };
            if dot(q.tangent, dir).abs() < 0.99 || norm(sub(q.point, p)) > norm(delta) * 0.02 {
                return None;
            }
            if q.sides[0].generator != a.sides[0].generator {
                q.sides.swap(0, 1);
            }
            if q.sides
                .iter()
                .zip(a.sides.into_iter().zip(b.sides))
                .any(|(r, (x, y))| {
                    r.generator != x.generator
                        || (r.args[2] - (x.args[2] * (1. - f) + y.args[2] * f)).abs()
                            > 1e-4 * (self.span[1] - self.span[0])
                })
            {
                return None;
            }
            let ok = [
                1e-4, 5e-5, 1e-5, 5e-6, 1e-6, 5e-7, 1e-7, 5e-8, 1e-8, 5e-9, 1e-9,
            ]
            .into_iter()
            .any(|w| {
                if self.visible_join_in(q, w).ok().flatten().is_some() {
                    return true;
                }
                if !(restart && q.kind == Tangent)
                    && (q.kind != Boundary || dot(q.sides[0].normal, q.sides[1].normal) > -0.98)
                {
                    return false;
                }
                [-1., 1.].into_iter().any(|sign| {
                    q.sides.iter().enumerate().all(|(i, h)| {
                        let offset = cross(h.normal, q.tangent);
                        let p = add(
                            q.point,
                            scale(offset, if i == 0 { sign * w } else { -sign * w }),
                        );
                        self.exterior_visit(p, h.normal, q.tangent, *h, w)
                            .unwrap_or(false)
                    })
                })
            });
            if !ok {
                return None;
            }
            path.push(q);
        }
        Some(path)
    }

    // At an edge/cap return the crossing and the material boundary
    // have equal position at every coedge parameter when t = t_cap.
    // The missing scalar constraint is zero normal speed.
    fn cap_limit(&self, a: Seam, b: Seam, reach: f64) -> Option<Junction> {
        let [p, q] = a.sides;
        let (edge, cap) = if matches!(p.generator, Edge(_)) {
            (p, q)
        } else {
            (q, p)
        };
        let Edge(i) = edge.generator else { return None };
        let (Start(j) | End(j)) = cap.generator else {
            return None;
        };
        self.material_coedge(self.edges[i], j)?;
        let (pt, _) = self.speed_zero(cap, edge, 0.005)?;
        if [a, b].iter().any(|s| {
            norm(sub(s.point, pt)) > reach
                || s.sides.iter().any(|h| {
                    (h.args[2] - cap.args[2]).abs() > 0.001 * (self.span[1] - self.span[0])
                })
        }) {
            return None;
        }
        let mut z = self.untrimmed_boundary(a.sides, pt).ok()??;
        if z.sides[0].generator != a.sides[0].generator {
            z.sides.swap(0, 1);
        }
        let [x, y] = z.sides;
        let gap = norm(sub(pt, x.point)).max(norm(sub(pt, y.point)));
        if gap > self.source_threshold() || dot(x.normal, y.normal) < 0.999 {
            return None;
        }
        Some(Junction {
            point: pt,
            gap,
            sectors: z.sides.to_vec(),
        })
    }

    // Near a one-sided fold, the smooth contact may have been traced
    // past the end of a crossing. The two branches coincide to first
    // order, so the length to cut back can dwarf the search radius.
    // Require a bracket on the *existing* smooth path. Only the
    // crossing can advance, by at most the original reach.
    pub(super) fn smooth_cut(
        &self,
        paths: &[Vec<Seam>],
        a: EndUse,
        mut b: EndUse,
        reach: f64,
    ) -> Option<(Junction, EndUse, EndUse)> {
        let x = end_seam(paths, a);
        let mut y = end_seam(paths, b);
        if x.kind != Crossing || y.kind != Smooth {
            return None;
        }
        if x.sides[0].generator == y.sides[0].generator {
            b = b.other();
            y = end_seam(paths, b);
        }
        let outward = |u: EndUse, s: Seam| scale(s.tangent, if u.last { 1. } else { -1. });
        let (dx, dy) = (outward(a, x), outward(b, y));
        let delta = sub(y.point, x.point);
        let distance = norm(delta);
        if distance > self.size * 0.04
            || dot(dx, dy) > -0.98
            || dot(dy, delta) < 0.98 * distance
            || (0..2).any(|k| {
                (x.sides[k].args[2] - y.sides[1 - k].args[2]).abs()
                    > 0.01 * (self.span[1] - self.span[0])
            })
        {
            return None;
        }
        // junction enforces a single fold bracket, common material
        // edge, common time, and both one-sided contact equations.
        let j = self.junction(&[x, y], distance + reach)?;
        let advance = sub(j.point, x.point);
        if norm(advance) > reach
            || dot(advance, dx) < 0.98 * norm(advance)
            || dot(sub(y.point, j.point), dy) <= 0.
        {
            return None;
        }
        let path = &paths[b.arc];
        for k in 1..path.len() {
            let q = path[if b.last { path.len() - 1 - k } else { k }];
            let d = outward(b, q);
            if dot(d, dy) < 0.98 {
                return None;
            }
            let to_cut = sub(j.point, q.point);
            if dot(to_cut, d) > 0. {
                return (dot(to_cut, dy) > 0.).then_some((j, a, b));
            }
        }
        None
    }

    /// Last round of local continuation after independent tracings.
    /// Each gap must have a unique opposite tip on the same charts.
    pub fn close_intervals(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Result<Network, KernelError> {
        net.check_tracing(paths)?;
        if !reach.is_finite() || reach <= 0. {
            return Err(KernelError::failed("invalid continuation reach"));
        }
        net = timed("clip_intervals", || self.clip_intervals(paths, net, reach, true));
        net = timed("continue_interior", || self.continue_interior(paths, net, reach))?;
        let loose: Vec<_> = (0..paths.len() * 2)
            .map(|k| EndUse::at(k, 0))
            .filter(|u| net.ends[u.arc][u.last as usize].is_none())
            .collect();
        let mut pairs = std::collections::BTreeMap::new();
        for u in loose {
            let mut pair = end_seam(paths, u).sides.map(|q| q.generator);
            pair.sort();
            pairs.entry(pair).or_insert_with(Vec::new).push(u);
        }
        // A face pair may have several disjoint returns. Accept only
        // mutually unique solutions, independently of enumeration order.
        let mut cuts = Vec::new();
        let mut degree = vec![0; paths.len() * 2];
        for tips in pairs.values() {
            for &a in tips {
                if end_seam(paths, a).kind != Crossing {
                    continue;
                }
                for &b in tips {
                    if self.smooth_cut(paths, a, b, reach).is_some() {
                        degree[a.end()] += 1;
                        degree[b.end()] += 1;
                        cuts.push((a, b));
                    }
                }
            }
        }
        for (a, b) in cuts {
            if degree[a.end()] != 1 || degree[b.end()] != 1 {
                continue;
            }
            // Clipping the opposite end can consume the bracket.
            // Recheck against the stations actually retained.
            let Some((j, a, b)) = self.smooth_cut(paths, a, b, reach) else {
                continue;
            };
            let mut vertices = net.vertices.clone();
            vertices.push((j, vec![a, b]));
            if let Ok(next) = Network::assemble(paths, vertices) {
                if let Ok(clipped) = next.clipped(paths) {
                    net = next;
                    *paths = clipped;
                }
            }
        }
        for tips in pairs.values() {
            if tips
                .iter()
                .any(|u| net.ends[u.arc][u.last as usize].is_some())
            {
                continue;
            }
            let &[mut u, mut v] = tips.as_slice() else {
                continue;
            };
            if u.arc == v.arc {
                continue;
            }
            if end_seam(paths, u).kind == Crossing {
                std::mem::swap(&mut u, &mut v);
            }
            let a = end_seam(paths, u);
            if a.sides[0].generator != end_seam(paths, v).sides[0].generator {
                v = v.other();
            }
            let b = end_seam(paths, v);
            let d = sub(b.point, a.point);
            let len = norm(d);
            let Some(dir) = normalised(d) else {
                continue;
            };
            if len > self.size * 0.04 || len < 16. * self.source_threshold() {
                continue;
            }
            let toward = |u: EndUse, s: Seam| dot(dir, s.tangent) * (if u.last { 1. } else { -1. });
            if b.kind == Crossing {
                // Initialize the rank-losing solve from the independent
                // branch. A visible cap trace can overshoot this limit.
                let joint = match a.kind {
                    Cap if toward(u, a) < -0.97 && toward(v, b) > 0.97 => {
                        let x = Seam {
                            kind: Cap,
                            sides: [b.sides[1], b.sides[0]],
                            ..b
                        };
                        self.junction(&[b, x], reach).filter(|j| {
                            norm(sub(j.point, b.point)) < reach
                                && dot(sub(j.point, a.point), dir) > 0.
                        })
                    }
                    Boundary if toward(u, a) > 0.98 && toward(v, b) > 0.98 => {
                        self.cap_limit(a, b, reach)
                    }
                    _ => None,
                };
                if let Some(j) = joint {
                    let mut vertices = net.vertices.clone();
                    vertices.push((j, vec![u, v.other()]));
                    if let Ok(next) = Network::assemble(paths, vertices) {
                        if let Ok(clipped) = next.clipped(paths) {
                            net = next;
                            *paths = clipped;
                        }
                    }
                }
                continue;
            }
            if a.kind != b.kind || toward(u, a) < 0.98 || toward(v, b) > -0.98 {
                continue;
            }
            if matches!(a.kind, Boundary | Tangent) {
                if let Some(path) = self.regular(a, b, false) {
                    let n = path.len() / 2;
                    let mid = path[n];
                    let mut vertices = net.vertices.clone();
                    vertices.push((
                        Junction {
                            sectors: mid.sides.to_vec(),
                            gap: norm(sub(mid.sides[0].point, mid.sides[1].point)),
                            point: mid.point,
                        },
                        vec![u, v.other()],
                    ));
                    if let Ok(next) = Network::assemble(paths, vertices) {
                        for (z, side) in [(u, &path[..=n]), (v, &path[n..])] {
                            let mut side = side.to_vec();
                            if z == v {
                                side.reverse();
                            }
                            if z.side == 1 {
                                for s in &mut side {
                                    s.sides.swap(0, 1);
                                }
                            }
                            let t = &mut paths[z.arc];
                            if dot(
                                if z.last { t.last().unwrap() } else { &t[0] }.tangent,
                                side[0].tangent,
                            ) < 0.
                            {
                                for s in &mut side {
                                    s.tangent = scale(s.tangent, -1.);
                                }
                            }
                            if z.last {
                                t.extend(side);
                            } else {
                                t.splice(..0, side.into_iter().rev());
                            }
                        }
                        net = next;
                        continue;
                    }
                }
            }
            if a.kind == Tangent {
                if let Some((path, corners)) = self.double_fold(a, b, reach) {
                    let tips = if dot(sub(corners[1].point, corners[0].point), dir) > 0. {
                        [u, v]
                    } else {
                        [v, u]
                    };
                    if tips.iter().zip(&corners).any(|(&tip, j)| {
                        let x = end_seam(paths, tip);
                        let delta = sub(j.point, x.point);
                        norm(delta) > 0.25 * len
                            || (if tip.last { 1. } else { -1. }) * dot(delta, x.tangent)
                                > -0.98 * norm(delta)
                    }) {
                        continue;
                    }
                    let mut vertices = net.vertices.clone();
                    for (k, (j, x)) in corners.into_iter().zip(tips).enumerate() {
                        vertices.push((
                            j,
                            vec![
                                EndUse {
                                    arc: paths.len(),
                                    last: k == 1,
                                    side: 0,
                                },
                                x.other(),
                            ],
                        ));
                    }
                    paths.push(path);
                    if let Ok(next) = Network::assemble(paths, vertices) {
                        if let Ok(clipped) = next.clipped(paths) {
                            net = next;
                            *paths = clipped;
                            continue;
                        }
                    }
                    paths.pop();
                }
            }
        }
        let mut remove = Vec::new();
        for (i, p) in paths.iter().enumerate() {
            if net.ends[i] == [None, None]
                && (self.covered_cap(p) || self.sewn_retrace(p, paths, &net))
            {
                remove.push(i);
                continue;
            }
            if net.ends[i] == [None, None]
                && self.covered_tangent(p)
                && paths.iter().enumerate().any(|(j, q)| {
                    if q[0].kind != Crossing || net.ends[j].contains(&None) {
                        return false;
                    }
                    let mut a = p[0].sides.map(|h| h.generator);
                    a.sort();
                    let mut b = q[0].sides.map(|h| h.generator);
                    b.sort();
                    a == b
                        && p.iter().all(|s| {
                            q.windows(2).any(|w| {
                                let d = sub(w[1].point, w[0].point);
                                let t = dot(sub(s.point, w[0].point), d) / dot(d, d);
                                (0.0..=1.).contains(&t)
                                    && norm(sub(s.point, add(w[0].point, scale(d, t)))) < reach
                            })
                        })
                })
            {
                remove.push(i);
            }
        }
        for (_, fan) in &mut net.vertices {
            for u in fan {
                u.arc -= remove.partition_point(|&i| i < u.arc);
            }
        }
        for i in remove.into_iter().rev() {
            paths.remove(i);
        }
        net = Network::assemble(paths, net.vertices)?;
        net = timed("missing_branches", || self.missing_branches(paths, net, reach));
        net = timed("one_sided", || self.one_sided(paths, net, reach));
        net = timed("edge_transitions", || self.edge_transitions(paths, net, reach));
        net = timed("cap_regions", || self.cap_regions(paths, net, reach));
        net = timed("wall_links", || self.wall_links(paths, net, reach));
        net = timed("contact_spans", || self.contact_spans(paths, net, reach));
        net = timed("orbit_bridges", || self.orbit_bridges(paths, net, reach));
        net = timed("chart_seams", || self.chart_seams(paths, net, reach));
        net = timed("split_contacts", || self.split_contacts(paths, net))?;
        net = timed("close_triples", || self.close_triples(paths, net, reach));
        net = timed("edge_returns", || self.edge_returns(paths, net, reach));
        net = timed("multi_visits", || self.multi_visits(paths, net, reach));
        net = timed("corner_fans", || self.corner_fans(paths, net, reach));
        net = timed("cap_chains", || self.cap_chains(paths, net, reach));
        net = timed("wall_visits", || self.wall_visits(paths, net, reach));
        net = timed("smooth_spans", || self.smooth_spans(paths, net, reach));
        net = timed("knot_caps", || self.knot_caps(paths, net, reach));
        net = timed("knot_folds", || self.knot_folds(paths, net));
        net = timed("recover_folds", || self.recover_folds(paths, net, reach));
        // What the steps between have continued can now bound a trim.
        Ok(timed("clip_intervals", || self.clip_intervals(paths, net, reach, true)))
    }
}

impl Envelope<'_> {
    // A graph match is usable only if the original smooth trim owns
    // both sectors at both ends. Never redirect a fan to the duplicate.
    fn sewn_retrace(&self, branch: &[Seam], paths: &[Vec<Seam>], net: &Network) -> bool {
        if branch[0].kind != Crossing {
            return false;
        }
        let pair = branch[0].sides.map(|h| h.generator);
        if !matches!(pair,[Face(i),Face(j)] if i!=j) {
            return false;
        }
        let mut found = false;
        for (i, p) in paths.iter().enumerate() {
            let [Some(a), Some(b)] = net.ends[i] else {
                continue;
            };
            if p[0].kind != Smooth {
                continue;
            }
            let sides = p[0].sides.map(|h| h.generator);
            if sides != pair && sides != [pair[1], pair[0]] {
                continue;
            }
            if self.contact_retrace(branch, p).is_none() {
                continue;
            }
            if found {
                return false;
            }
            for (v, last) in [(a, false), (b, true)] {
                let (junction, fan) = &net.vertices[v];
                let q = p[if last { p.len() - 1 } else { 0 }];
                if q.point != junction.point
                    || !fan.iter().any(|u| u.arc == i && u.last == last)
                    || pair.iter().any(|g| {
                        junction
                            .sectors
                            .iter()
                            .filter(|s| s.generator == *g)
                            .count()
                            != 1
                    })
                {
                    return false;
                }
            }
            found = true;
        }
        found
    }
}
