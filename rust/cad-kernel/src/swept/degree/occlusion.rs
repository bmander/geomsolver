//! Classify triple junctions on traced seams (TripleVisibility.lean).
//! The third seam may end at the junction, extend beyond it, or
//! cross two junctions between successive continuation stations.
use super::*;
use crate::{query::Located, swept::member::Depth};
use std::collections::BTreeMap;
use SeamKind::{Boundary, Cap, Crossing, Tangent};

struct Cut {
    tips: [EndUse; 2],
    joint: Junction,
    fraction: f64,
}

impl Envelope<'_> {
    // Continuation can supply the last member of an isolated triple.
    // Reuse the simultaneous solve and visit checks from sewing. Require
    // that all three traces approach the root from their retained side.
    pub(in crate::swept::degree) fn close_triples(
        &self,
        paths: &[Vec<Seam>],
        mut net: Network,
        reach: f64,
    ) -> Network {
        if net.ends.iter().flatten().all(Option::is_some) {
            return net;
        }
        let mut near = neighbours(paths, reach);
        for v in &mut near {
            v.retain(|&i| net.ends[i / 2][i % 2].is_none());
        }
        for (i, v) in near.iter().enumerate() {
            let &[j, k] = v.as_slice() else { continue };
            if net.ends[i / 2][i % 2].is_some()
                || [j, k].iter().any(|&e| e <= i || near[e].len() != 2)
                || !near[j].contains(&k)
                || j / 2 == k / 2
                || j / 2 == i / 2
                || k / 2 == i / 2
            {
                continue;
            }
            let mut search = FanSearch {
                env: self,
                paths,
                reach,
                slow: true,
                budget: 32,
                found: vec![],
            };
            search.visit(&mut vec![EndUse::at(i, 0)], v);
            let [(_, joint, fan)] = search.found.as_slice() else {
                continue;
            };
            if fan.len() != 3
                || fan.iter().any(|&u| {
                    let s = end_seam(paths, u);
                    let d = sub(joint.point, s.point);
                    let advance = dot(d, s.tangent) * if u.last { 1. } else { -1. };
                    if norm(d) <= self.source_threshold() {
                        return false;
                    }
                    if advance < 0.98 * norm(d) {
                        return true;
                    }
                    let p = scale(add(joint.point, s.point), 0.5);
                    let q = match s.kind {
                        Crossing => self.intersect(s.sides, p).ok().flatten(),
                        Boundary | Cap | Tangent => self
                            .material_station(s.kind, s.sides, p)
                            .and_then(|w| self.visible_join_in(w, advance / 32.).ok().flatten()),
                        SeamKind::Smooth => self.smooth(s.sides, p).ok().flatten(),
                    };
                    q.is_none_or(|q| norm(sub(q.point, p)) > 0.05 * advance)
                })
            {
                continue;
            }
            let mut vertices = net.vertices.clone();
            vertices.push((joint.clone(), fan.clone()));
            if let Ok(next) = Network::assemble(paths, vertices) {
                net = next;
            }
        }
        net
    }

    pub(super) fn clip_occlusions(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        net: Network,
        reach: f64,
    ) -> Network {
        self.clip_intervals(paths, net, reach, false)
    }

    pub(super) fn clip_intervals(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
        narrow: bool,
    ) -> Network {
        let free = |i: usize| net.ends[i / 2][i % 2].is_none();
        // The cuts at each end, gathered in the order of the ends.
        let near = neighbours(paths, reach);
        let at_ends = crate::util::par::indices(near.len(), |i| {
            let mut found = Vec::new();
            if !free(i) {
                return found;
            }
            for &j in &near[i] {
                if i / 2 == j / 2 || !free(j) {
                    continue;
                }
                for l in 0..2 {
                    let a = EndUse::at(i, l);
                    let x = end_seam(paths, a);
                    for r in 0..2 {
                        let b = EndUse::at(j, r);
                        let y = end_seam(paths, b);
                        // The third may be the contact an edge's sheet ends at.
                        let kinds = [x.kind, y.kind];
                        if !kinds.contains(&Crossing)
                            || kinds.iter().any(|k| !matches!(k, Crossing | Tangent))
                            || x.sides[1].generator != y.sides[0].generator
                            || lag(x.sides[1].args[2], y.sides[0].args[2]).abs()
                                > 0.01 * (self.span[1] - self.span[0])
                        {
                            continue;
                        }
                        let sides = [y.sides[1], x.sides[0]];
                        // A sheet may cross itself, but at two instants.
                        if sides[0].generator == sides[1].generator
                            && lag(sides[0].args[2], sides[1].args[2]).abs()
                                <= 0.01 * (self.span[1] - self.span[0])
                        {
                            continue;
                        }
                        for (id, path) in paths.iter().enumerate() {
                            if id == a.arc
                                || id == b.arc
                                || !(matches!(path[0].kind, Crossing | Boundary)
                                    || narrow && matches!(path[0].kind, Cap | Tangent))
                                || path[0].sides.map(|h| h.generator) != sides.map(|h| h.generator)
                                || kinds.contains(&Tangent) && path[0].kind != Crossing
                            {
                                continue;
                            }
                            if let Some((k, cut)) = self.cut_station([a, b], [x, y], path, reach) {
                                found.push(((id, k), cut));
                            }
                        }
                    }
                }
            }
            found
        });
        let mut cuts = BTreeMap::<(usize, usize), Vec<Cut>>::new();
        for (at, cut) in at_ends.into_iter().flatten() {
            cuts.entry(at).or_default().push(cut);
        }
        // A terminal cut consumes an open end of the supporting trace.
        // Reject competing brackets or multiple uses of either crossing.
        let mut count = vec![0; paths.len()];
        let mut uses = vec![0; paths.len() * 2];
        for (&(id, _), group) in &cuts {
            count[id] += group.len();
            for cut in group {
                for u in cut.tips {
                    uses[u.end()] += 1;
                }
            }
        }
        // Descending order keeps indices valid after splitting a path.
        for ((id, k), mut pair) in cuts.into_iter().rev() {
            if narrow
                && count[id] == 1
                && pair.len() == 1
                && pair[0]
                    .tips
                    .iter()
                    .all(|u| uses[u.end()] == 1 && net.is_open(*u))
                && paths[id][0].kind != SeamKind::Smooth
            {
                let cut = pair.pop().unwrap();
                if let Some((last, path)) =
                    self.terminal_cut(&paths[id], net.ends[id], k, &cut, reach, self.located())
                {
                    let end = EndUse {
                        arc: id,
                        last,
                        side: 0,
                    };
                    let corner = (cut.joint, vec![cut.tips[0], cut.tips[1], end]);
                    if net.graft(paths, [corner], [], []) {
                        paths[id] = path;
                    }
                }
                continue;
            }
            if pair.len() != 2
                || (matches!(paths[id][0].kind, Cap | Tangent)
                    && pair
                        .iter()
                        .any(|c| c.tips.iter().any(|u| uses[u.end()] != 1)))
                || pair.iter().flat_map(|p| p.tips).any(|u| !net.is_open(u))
            {
                continue;
            }
            pair.sort_by(|a, b| a.fraction.total_cmp(&b.fraction));
            let left = pair.remove(0);
            let right = pair.remove(0);
            if left
                .tips
                .iter()
                .any(|u| right.tips.iter().any(|v| u.end() == v.end()))
            {
                continue;
            }
            let parted = [&left, &right].iter().any(|c| c.tips.iter().any(|&u| end_seam(paths, u).kind == Tangent));
            let w = &paths[id][k..=k + 1];
            let gap = norm(sub(left.joint.point, right.joint.point));
            let probe = |cut: &Cut, j: usize| -> Option<Seam> {
                let p = cut.joint.point;
                let sides = [cut.joint.sectors[2], cut.joint.sectors[0]];
                let dir = normalised(add(sides[0].normal, sides[1].normal))?;
                let step = (reach * 0.3)
                    .min(gap * 0.2)
                    .min(norm(sub(w[j].point, p)) * 0.25);
                // Distinguish separation of two solved cuts from the
                // probe displacement inside their common bracket. Keep
                // the eight-uncertainty clearance test on every ray.
                let min_step = if narrow { 16. } else { 64. };
                if gap < 64. * self.source_threshold() || step < min_step * self.source_threshold()
                {
                    return None;
                }
                let chord = normalised(sub(w[1].point, w[0].point))?;
                if matches!(w[0].kind, Cap | Tangent) {
                    // The normals agree here. Use the restricted contact
                    // equation instead of their vanishing cross product.
                    let root = self.material_root(cut, w[0].kind, chord, j == 1, step)?;
                    // Re-section closer to the root only if Newton did
                    // not resolve the station. Never retry a depth veto.
                    let delta = scale(root.tangent, if j == 0 { -step } else { step });
                    let inside = [1., 0.75, 0.5].into_iter().find_map(|f| {
                        let y = sub(p, scale(delta, f));
                        let q = self.material_station(root.kind, sides, y)?;
                        (norm(sub(y, q.point)) < step * f * 0.1).then_some(q)
                    })?;
                    self.buried_visit(
                        self.located(),
                        &mut Depth::default(),
                        inside.point,
                        cut.joint.sectors[1],
                    )?;
                    return Some(root);
                }
                // Along the arc as it is at the corner, whose stations may be
                // far off, on the other side of a bend.
                let along = match w[0].kind {
                    Crossing => normalised(cross(sides[0].normal, sides[1].normal)).unwrap_or(chord),
                    _ => chord,
                };
                let onward = if j == 0 { sub(p, w[0].point) } else { sub(w[1].point, p) };
                let along = scale(along, dot(along, onward).signum());
                let delta = scale(along, if j == 0 { -step } else { step });
                let x = add(p, delta);
                let solve = |x| {
                    match w[0].kind {
                        Boundary => self.boundary(sides, x),
                        _ => self.intersect(sides, x),
                    }
                    .ok()
                };
                let out = solve(x)??;
                let y = sub(p, delta);
                // Where the arc bends at once, the station is told by its
                // visits, each on the way to the next station's.
                let off = norm(sub(out.point, x));
                let bent = off > step * 0.1;
                let on_the_way = || {
                    (0..2).all(|k| {
                        let from = sides[k].args[2];
                        let [at, to] = [out, w[j]].map(|s| lag(s.sides[k].args[2], from));
                        at * to >= 0. && at.abs() <= to.abs()
                    })
                };
                if bent && !(off < step && on_the_way()) || solve(y)?.is_some() {
                    return None;
                }
                // A failed continuation is insufficient. A pose over this
                // point, or a section, must independently show it covered.
                let other = cut.joint.sectors[1];
                if self.buried_visit(self.located(), &mut Depth::default(), y, other).is_none() {
                    let hits = self.section(y, dir).ok()?;
                    if hits
                        .iter()
                        .any(|h| h.distance.abs() < 8. * self.source_threshold())
                        || hits.partition_point(|h| h.distance < 0.) % 2 != 1
                    {
                        return None;
                    }
                }
                // The way the path runs, or against it where its stations do.
                let way = if bent { along } else { out.tangent };
                Some(Seam {
                    point: p,
                    sides,
                    tangent: scale(way, (dot(way, along) * dot(w[j].tangent, onward)).signum()),
                    ..out
                })
            };
            let (Some(l), Some(r)) = (probe(&left, 0), probe(&right, 1)) else {
                continue;
            };
            // An edge's sheet ends at its contact with a face, and the arc
            // does with it. It went over to another part of the sheet, and
            // has no interval between the two corners.
            if !parted && self.hidden_interval(l, r, (self.located(), left.joint.sectors[1])).is_none() {
                continue;
            }
            let mut vertices = net.vertices.clone();
            let tail = paths.len();
            if let Some(v) = net.ends[id][1] {
                for u in &mut vertices[v].1 {
                    if u.arc == id && u.last {
                        u.arc = tail
                    }
                }
            }
            for (cut, u) in [
                (left, EndUse::at(id * 2 + 1, 0)),
                (right, EndUse::at(tail * 2, 0)),
            ] {
                vertices.push((cut.joint, vec![cut.tips[0], cut.tips[1], u]));
            }
            let mut rest = paths[id].split_off(k + 1);
            paths[id].push(l);
            rest.insert(0, r);
            paths.push(rest);
            if let Ok(next) = Network::assemble(paths, vertices) {
                net = next;
            } else {
                let rest = paths.pop().unwrap();
                paths[id].pop();
                paths[id].extend_from_slice(&rest[1..]);
            }
        }
        net
    }

    fn cut_station(
        &self,
        [a, b]: [EndUse; 2],
        [x, y]: [Seam; 2],
        path: &[Seam],
        reach: f64,
    ) -> Option<(usize, Cut)> {
        let sides = [y.sides[1], x.sides[0]];
        let z = Seam {
            kind: path[0].kind,
            point: scale(add(x.point, y.point), 0.5),
            sides,
            tangent: [0.; 3],
        };
        let joint = self.junction(&[x, y, z], reach)?;
        let valid = |u: EndUse, s: Seam| {
            let d = sub(joint.point, s.point);
            let sign = if u.last { 1. } else { -1. };
            norm(d) < self.source_threshold() || sign * dot(s.tangent, d) > 0.98 * norm(d)
        };
        if !valid(a, x) || !valid(b, y) {
            return None;
        }
        let mut brackets = path.windows(2).enumerate().filter_map(|(k, w)| {
            let v = sub(w[1].point, w[0].point);
            let d = sub(joint.point, w[0].point);
            let t = dot(d, v) / dot(v, v);
            if !(0. < t && t < 1.) {
                return None;
            }
            // Off the chord by no more than the arc bends, and else between
            // the two stations on both sheets.
            let off = norm(sub(d, scale(v, t)));
            let bent = off > reach;
            if bent && off > 0.25 * norm(v) {
                return None;
            }
            for (s, h) in [joint.sectors[2], joint.sectors[0]].iter().enumerate() {
                let [from, to] = [0, 1].map(|j| w[j].sides[s].args[2]);
                let (along, at) = (lag(to, from), lag(h.args[2], from));
                let within = 0.001 * (self.span[1] - self.span[0]);
                let straight = (at - along * t).abs() <= within;
                let between = at.min(at - along) <= 0. && at.max(at - along) >= 0.;
                if !(straight && !bent || between)
                    || w.iter().any(|p| dot(h.normal, p.sides[s].normal) < 0.95)
                {
                    return None;
                }
            }
            Some((k, t))
        });

        let (k, fraction) = brackets.next()?;
        brackets.next().is_none().then_some((
            k,
            Cut {
                tips: [a, b],
                joint,
                fraction,
            },
        ))
    }

    pub(in crate::swept::degree) fn material_station(&self, kind: SeamKind, sides: [Hit; 2], p: V) -> Option<Seam> {
        let mut q = match kind {
            Boundary => self.untrimmed_boundary(sides, p).ok()??,
            Cap => self
                .cap_station(
                    sides
                        .into_iter()
                        .find(|h| matches!(h.generator, Generator::Start(_) | Generator::End(_)))?,
                    p,
                )
                .ok()??,
            Tangent => {
                let (e, f) = edge_face(sides)?;
                let (Generator::Edge(i), Generator::Face(j)) = (e.generator, f.generator) else {
                    return None;
                };
                self.restrict_contact(i, e.args[0], e.args[2], j, None, p)
                    .ok()??
            }
            Crossing => self.untrimmed_crossing(sides, p, normalised(cross(sides[0].normal, sides[1].normal))?)?,
            SeamKind::Smooth => return None,
        };
        if q.sides[0].generator != sides[0].generator {
            q.sides.swap(0, 1);
        }
        (q.sides.map(|h| h.generator) == sides.map(|h| h.generator)).then_some(q)
    }

    fn material_root(
        &self,
        cut: &Cut,
        kind: SeamKind,
        chord: V,
        forward: bool,
        step: f64,
    ) -> Option<Seam> {
        let p = cut.joint.point;
        let sides = [cut.joint.sectors[2], cut.joint.sectors[0]];
        let q = self.material_station(kind, sides, p)?;
        let tol = self.source_threshold();
        if norm(sub(q.point, p)) > tol || dot(q.tangent, chord).abs() < 0.98 {
            return None;
        }
        let tangent = scale(q.tangent, dot(q.tangent, chord).signum());
        let rate = dot(tangent, cut.joint.sectors[1].normal);
        if !outward(rate, forward, step, tol) {
            return None;
        }
        let x = add(p, scale(tangent, if forward { step } else { -step }));
        let out = self.material_station(kind, sides, x)?;
        if norm(sub(out.point, x)) > step * 0.05 {
            return None;
        }
        self.visible_join_in(out, step / 16.).ok()??;
        Some(Seam {
            point: p,
            sides,
            tangent,
            kind,
        })
    }

    // A ray through two nearly coincident sheets can report the
    // original seam at distance zero. Instead require a distinct pose
    // placing this station strictly inside the original solid.
    fn buried_visit(&self, source: &Located, depth: &mut Depth, p: V, other: Hit) -> Option<()> {
        depth
            .cover(
                source,
                self.path,
                self.span,
                p,
                8. * self.source_threshold(),
                other.args[2],
            )
            .ok()??;
        Some(())
    }

    // The two crossings meet a material seam that has been traced
    // beyond the change of visibility. Cut only an unbranched suffix
    // with a unique bracket, one sewn end and a visible retained side.
    fn terminal_cut(
        &self,
        path: &[Seam],
        ends: [Option<usize>; 2],
        k: usize,
        cut: &Cut,
        reach: f64,
        source: &Located,
    ) -> Option<(bool, Vec<Seam>)> {
        let last = match ends {
            [Some(_), None] => true,
            [None, Some(_)] => false,
            _ => return None,
        };
        let p = cut.joint.point;
        let kind = path[0].kind;
        let dir = normalised(sub(path[k + 1].point, path[k].point))?;
        let visible = path[k + usize::from(!last)];
        let tip = if last { *path.last()? } else { path[0] };
        let length = norm(sub(tip.point, p));
        let step = (reach * 0.5)
            .min(norm(sub(visible.point, p)) * 0.5)
            .min(length * 0.5);
        // Every interval of the suffix is shown buried below. Its length
        // only bounds what that may cost.
        if length > reach * 64. {
            return None;
        }
        let root = self.material_root(cut, kind, dir, !last, step)?;
        let tangent = root.tangent;
        let mut prev = root;
        let steps = if last { path.len() - k - 1 } else { k + 1 };
        for i in 0..steps {
            let s = path[if last { k + 1 + i } else { k - i }];
            let v = sub(s.point, prev.point);
            if dot(v, tangent) * (if last { 1. } else { -1. }) < 0.98 * norm(v) {
                return None;
            }
            let other = cut.joint.sectors[1];
            self.hidden_interval(prev, s, (source, other))?;
            // What covers it may start from nothing at the loose end.
            let fold = || (i + 1 == steps).then(|| self.beside_a_fold(prev, s)).flatten();
            self.buried_visit(source, &mut Depth::default(), s.point, other).or_else(fold)?;
            prev = s;
        }
        let mut keep = if last {
            path[..=k].to_vec()
        } else {
            path[k + 1..].to_vec()
        };
        if last {
            keep.push(root)
        } else {
            keep.insert(0, root)
        }
        Some((last, keep))
    }

    /// A contact is under its own face where that comes over it a moment
    /// before or after, however little.
    fn under_its_face(&self, s: &Seam) -> Option<()> {
        (self.fold_rate(s)? < 0.).then_some(())
    }

    /// Whether the contact from `a` is under its face right up to its end `b`.
    fn beside_a_fold(&self, a: Seam, b: Seam) -> Option<()> {
        if !matches!(b.kind, Cap | Tangent) {
            return None;
        }
        let near = add(b.point, scale(sub(a.point, b.point), 1. / 64.));
        self.under_its_face(&self.material_station(b.kind, b.sides, near)?)
    }

    // Independently reconstruct the two witnesses at interior
    // stations, before applying the global section test.
    fn hidden_interval(&self, l: Seam, r: Seam, (source, other): (&Located, Hit)) -> Option<()> {
        let v = sub(r.point, l.point);
        // The stations are independent. Every one has to be hidden.
        let hidden = |i: usize| {
            let p = add(l.point, scale(v, i as f64 / 8.));
            let h = if i < 4 { l.sides } else { r.sides };
            // The opposite end gives a different transverse plane for the
            // same branch.
            let far = if i < 4 { r.sides } else { l.sides };
            let station = |h: [Hit; 2]| match l.kind {
                Boundary | Cap | Tangent => self.material_station(l.kind, h, p),
                SeamKind::Crossing => {
                    self.untrimmed_crossing(h, p, normalised(cross(h[0].normal, h[1].normal))?)
                }
                _ => None,
            };
            let s = station(h).or_else(|| station(far))?;

            if norm(sub(s.point, p)) > norm(v) * 0.05 {
                return None;
            }
            // One pose over it is enough, whatever else a line there meets.
            let buried = self.buried_visit(source, &mut Depth::default(), s.point, other);
            let crossing = matches!(l.kind, Boundary | SeamKind::Crossing);
            let under = || if crossing { self.hidden_station(s) } else { self.under_its_face(&s) };
            buried.or_else(under)
        };
        crate::util::par::indices(7, |i| hidden(i + 1))
            .into_iter()
            .collect()
    }

    fn hidden_station(&self, s: Seam) -> Option<()> {
        let dir = normalised(add(s.sides[0].normal, s.sides[1].normal))?;
        // Tilt away from the trim plane on both sides. A cut
        // through a symmetry axis can pass through the pole of
        // another chart and miss an entire occluder.
        for k in [-0.27, 0.27] {
            // Only retry unresolved sections. A successfully resolved
            // ray with exterior material vetoes the cut immediately.
            let hits = [1., 0.95, 1.05, 0.9, 1.1].into_iter().find_map(|scale_k| {
                self.section(s.point, add(dir, scale(s.tangent, k * scale_k)))
                    .ok()
            })?;
            if hits
                .iter()
                .any(|h| h.distance.abs() < 8. * self.source_threshold())
                || hits.partition_point(|h| h.distance < 0.) % 2 != 1
            {
                return None;
            }
        }
        Some(())
    }
}

fn edge_face([a, b]: [Hit; 2]) -> Option<(Hit, Hit)> {
    match (a.generator, b.generator) {
        (Generator::Edge(_), Generator::Face(_)) => Some((a, b)),
        (Generator::Face(_), Generator::Edge(_)) => Some((b, a)),
        _ => None,
    }
}

// TripleVisibility.sides gives the sign under a secant error bound.
// Use the derivative as a filter only. Inverse poses check actual coverage.
fn outward(rate: f64, forward: bool, step: f64, tol: f64) -> bool {
    (if forward { rate } else { -rate }) * step > 8. * tol
}

#[cfg(test)]
mod tests {
    use super::*;
    use Generator::{End, Face};

    // Two disjoint unit spheres translate three units along X. The
    // second cylinder cuts the first sphere's end contact circle at
    // x=3, y=d/2, z=±sqrt(1-y²). Neither crossing is a sampled station.
    #[test]
    fn third_visit_clips_a_contact_circle() {
        let y = 0.998_f64;
        let z = (1. - y * y).sqrt();
        let d = 2. * y;
        let ball = |p| crate::build::sphere(p, [1., 2., 3.], 1.).unwrap();
        let tool = ball([0.; 3]).joined(&ball([2.5, d, 0.]));
        let motion = Trajectory::bezier_tumble(
            [0.; 3],
            std::array::from_fn(|i| [i as f64, 0., 0.]),
            [0.; 3],
        )
        .unwrap();
        let env = Envelope::new(&tool, &motion, [0., 1.], 16).unwrap();
        let hit = |point: V, i: usize, t: f64| {
            let q = sub(point, [3. * t, 0., 0.]);
            let [u, v] = tool.faces()[i].surface.inverse(q);
            Hit {
                point,
                normal: if i == 0 { q } else { sub(q, [2.5, d, 0.]) },
                generator: Face(i),
                args: [u, v, t],
                distance: 0.,
            }
        };
        let contact = |h: f64| {
            let p = [3., (1. - h * h).sqrt(), h];
            let a = hit(p, 0, 1.);
            Seam {
                kind: Cap,
                point: p,
                tangent: [0., -h, p[1]],
                sides: [
                    Hit {
                        generator: End(0),
                        ..a
                    },
                    a,
                ],
            }
        };
        let crossing = |sign: f64, x: f64| {
            let u = x.max(0.);
            let v = y - u * u / (2. * d);
            let p = [3. + x, v, sign * (1. - v * v - u * u).sqrt()];
            let a = hit(p, 0, 1. + x.min(0.) / 3.);
            let b = hit(p, 1, (0.5 + x) / 3.);
            let mut tangent = unit(cross(a.normal, b.normal));
            tangent = scale(tangent, tangent[0].signum());
            Seam {
                kind: Crossing,
                point: p,
                tangent,
                sides: if x < 0. {
                    [a, b]
                } else {
                    [
                        b,
                        Hit {
                            generator: End(0),
                            ..a
                        },
                    ]
                },
            }
        };
        let mut paths = vec![vec![contact(-0.09), contact(0.09)]];
        for sign in [-1., 1.] {
            paths.push(vec![crossing(sign, -0.01), crossing(sign, -0.001)]);
            paths.push(vec![crossing(sign, 0.001), crossing(sign, 0.01)]);
        }
        // If the cap trace stopped just before the triple instead,
        // the three independent ends should give the same cut.
        let mut loose = paths[..3].to_vec();
        loose[0][1] = contact(-z - 0.001);
        let assemble =
            |p: &[Vec<Seam>]| env.close_triples(p, Network::assemble(p, vec![]).unwrap(), 0.005);
        let joined = assemble(&loose);
        assert_eq!(joined.vertices.len(), 1);
        assert!((joined.vertices[0].0.point[2] + z).abs() < 1e-8);
        // A coincident competing crossing leaves the cluster ambiguous.
        loose.push(loose[1].clone());
        assert!(assemble(&loose).vertices.is_empty());

        let net = Network::assemble(&paths, vec![]).unwrap();
        let net = env.clip_intervals(&mut paths, net, 0.005, true);
        assert_eq!(net.vertices.len(), 2);
        assert_eq!(paths.len(), 6);
        for (j, fan) in &net.vertices {
            assert_eq!(fan.len(), 3);
            assert!((j.point[2].abs() - z).abs() < 1e-8);
        }
        net.clipped(&paths).unwrap();

        // The same event with one trailing end inside the other sweep.
        // Reverse path order as well as which end is fixed.
        let source = Located::new(&tool, 1e-10);
        for reversed in [false, true] {
            let mut p = vec![contact(-0.09), contact(-0.04), contact(0.)];
            let pair = [EndUse::at(3, 0), EndUse::at(4, 0)];
            if reversed {
                p.reverse();
                for s in &mut p {
                    s.tangent = scale(s.tangent, -1.);
                }
            }
            let ends = if reversed {
                [None, Some(0)]
            } else {
                [Some(0), None]
            };
            let (k, cut) = env
                .cut_station(pair, pair.map(|u| end_seam(&paths, u)), &p, 0.01)
                .unwrap();
            let (last, keep) = env.terminal_cut(&p, ends, k, &cut, 0.01, &source).unwrap();
            assert_ne!(last, reversed);
            assert!((keep[usize::from(last)].point[2] + z).abs() < 1e-8);
            assert!(env
                .terminal_cut(&p, [Some(0), Some(1)], k, &cut, 0.01, &source)
                .is_none());
            assert!(env
                .terminal_cut(&p, [ends[1], ends[0]], k, &cut, 0.01, &source)
                .is_none());
        }
    }
}
