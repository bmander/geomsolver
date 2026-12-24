//! Last regular intersections and one-sided limits after branch ordering.
//! See lean/TerminalCrossing.lean.
use super::*;
use Generator::{Edge, Face};
use SeamKind::Crossing;

fn outward(s: Seam, u: EndUse) -> V {
    scale(s.tangent, if u.last { 1. } else { -1. })
}

fn between(x: f64, a: f64, b: f64) -> bool {
    x > a.min(b) && x < a.max(b)
}

impl Envelope<'_> {
    // At a narrow exterior wedge the central ray can miss the entire
    // gap. Require the two offset sections to see the two distinct
    // material visits, with both clocks ordered through the join.
    fn wedge(&self, a: Seam, b: Seam, da: V, db: V) -> Option<Vec<Seam>> {
        let delta = sub(b.point, a.point);
        let axis = normalised(delta)?;
        let len = norm(delta);
        if !(len > 32. * self.source_threshold()
            && len < 0.002 * self.size
            && dot(da, axis) > 0.99
            && dot(db, axis) < -0.99)
        {
            return None;
        }
        let cut = normalised(cross(a.sides[0].normal, a.sides[1].normal))?;
        let separation = |q: Seam| q.sides[0].args[2] - q.sides[1].args[2];
        if !(dot(cut, axis).abs() > 0.99 && separation(a) * separation(b) > 0.) {
            return None;
        }
        let mut arm = vec![a];
        for k in 1..16 {
            let f = k as f64 / 16.;
            let p = add(a.point, scale(delta, f));
            let mut sides = a.sides;
            for (h, y) in sides.iter_mut().zip(b.sides) {
                h.point = p;
                h.args = add(h.args, scale(sub(y.args, h.args), f));
            }
            let q = self.untrimmed_crossing(sides, p, cut)?;
            let last = *arm.last()?;
            if !(dot(q.tangent, cut) > 0.99
                && norm(sub(q.point, p)) < 0.01 * len
                && separation(a) * separation(q) > 0.
                && self.contact_theta(q.sides[0])? > 0.
                && (0..2).all(|r| {
                    between(
                        q.sides[r].args[2],
                        last.sides[r].args[2],
                        b.sides[r].args[2],
                    ) && dot(q.sides[r].normal, last.sides[r].normal) > 0.999
                        && dot(q.sides[r].normal, b.sides[r].normal) > 0.999
                }))
            {
                return None;
            }
            self.visible_join_in(q, self.source_threshold() * 2.)
                .ok()??;
            arm.push(q);
        }
        arm.push(b);
        order::direct(&mut arm)?;
        Some(arm)
    }

    pub(super) fn terminal_crossings(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
    ) -> Network {
        let open: Vec<_> = net
            .ends
            .iter()
            .flatten()
            .enumerate()
            .filter_map(|(k, v)| v.is_none().then_some(EndUse::at(k, 0)))
            .collect();
        for &u in &open {
            if net.ends[u.arc][u.last as usize].is_some() {
                continue;
            }
            let u = if matches!(end_seam(paths, u).sides[0].generator, Edge(_)) {
                u.other()
            } else {
                u
            };
            let a = end_seam(paths, u);
            if a.kind != Crossing {
                continue;
            }
            let gens = a.sides.map(|h| h.generator);
            if let [Edge(i), Edge(j)] = gens {
                if i == j && net.ends[u.arc][!u.last as usize].is_some() {
                    let p = &paths[u.arc];
                    let mut prev = p[if u.last { p.len() - 2 } else { 1 }];
                    if u.side == 1 {
                        prev.sides.swap(0, 1);
                    }
                    if let Some((arm, end)) = self.edge_tip(a, prev, outward(a, u)) {
                        let mut stars = net.vertices.clone();
                        stars.push((end, vec![u]));
                        if let Ok(next) = Network::assemble(paths, stars) {
                            interior::extend_path(paths, u, &mut arm[1..].to_vec());
                            net = next;
                        }
                    }
                }
            }
            if let [Face(i), Face(j)] = gens {
                if i == j {
                    if let Some((out, next)) = self.third_visit(paths, &net, u, i) {
                        *paths = out;
                        net = next;
                        continue;
                    }
                    if let Some((id, arm)) = self.cap_third(paths, &net, u, i) {
                        let mut stars = net.vertices.clone();
                        let (joint, fan) = &mut stars[id];
                        let remote = end_seam(paths, fan[1]).sides[0];
                        let z = if arm.last().unwrap().sides[1].args == remote.args {
                            u
                        } else {
                            u.other()
                        };
                        joint.sectors.push(remote);
                        fan.insert(1, z);
                        if let Ok(next) = Network::assemble(paths, stars) {
                            interior::extend_path(paths, u, &mut arm[1..].to_vec());
                            net = next;
                        }
                    }
                }
            }
            if !matches!(gens, [Face(_), Edge(_)]) {
                continue;
            }
            let mut mates = open.iter().copied().filter_map(|v| {
                let b = end_seam(paths, v);
                if u.arc == v.arc
                    || b.kind != Crossing
                    || norm(sub(a.point, b.point)) >= self.size * 0.002
                {
                    return None;
                }
                [v, v.other()]
                    .into_iter()
                    .find(|&w| end_seam(paths, w).sides.map(|h| h.generator) == gens)
            });
            let Some(v) = mates.next() else { continue };
            if mates.next().is_some() || net.ends[v.arc][v.last as usize].is_some() {
                continue;
            }
            let b = end_seam(paths, v);
            if open.iter().any(|&w| {
                w.end() != u.end() && w.end() != v.end() && {
                    let p = end_seam(paths, w).point;
                    norm(sub(p, a.point)).min(norm(sub(p, b.point))) <= norm(sub(a.point, b.point))
                }
            }) {
                continue;
            }
            let Some(arm) = self.wedge(a, b, outward(a, u), outward(b, v)) else {
                continue;
            };
            let mid = arm.len() / 2;
            let q = arm[mid];
            let mut stars = net.vertices.clone();
            stars.push((
                Junction {
                    point: q.point,
                    sectors: q.sides.to_vec(),
                    gap: norm(sub(q.sides[0].point, q.sides[1].point)),
                },
                vec![u, v.other()],
            ));
            if let Ok(next) = Network::assemble(paths, stars) {
                interior::extend_path(paths, u, &mut arm[1..=mid].to_vec());
                interior::extend_path(
                    paths,
                    v,
                    &mut arm[mid..arm.len() - 1].iter().rev().copied().collect(),
                );
                net = next;
            }
        }
        net
    }
}

impl Envelope<'_> {
    // A cap and a crossing can already share the same cap hit while
    // carrying two distinct moving visits. Insert the missing sector
    // between them only after reproducing both visits from the open arm.
    fn cap_third(
        &self,
        paths: &[Vec<Seam>],
        net: &Network,
        u: EndUse,
        i: usize,
    ) -> Option<(usize, Vec<Seam>)> {
        let a = end_seam(paths, u);
        let Surface::BSpline(_, surface) = &self.tool.faces()[i].surface else {
            return None;
        };
        let cut = knot_cap::Cut::between(surface, a.sides[0].args, a.sides[1].args)?;
        let offset = |h: Hit| h.args[cut.axis] - cut.value;
        let mut candidates = net
            .vertices
            .iter()
            .enumerate()
            .filter_map(|(id, (j, fan))| {
                let [cap, crossing] = fan[..] else {
                    return None;
                };
                let c = end_seam(paths, cap);
                let r = end_seam(paths, crossing);
                if c.kind != SeamKind::Cap
                    || r.kind != Crossing
                    || !matches!(c.sides[0].generator,Generator::Start(k)|Generator::End(k) if i==k)
                    || c.sides[1].generator != Face(i)
                    || r.sides[0].generator != Face(i)
                    || r.sides[1].generator != c.sides[0].generator
                    || c.point != j.point
                    || r.point != j.point
                    || c.sides[0].args != r.sides[1].args
                    || c.sides[1].args[2] == r.sides[0].args[2]
                {
                    return None;
                }
                let mut sides = [c.sides[1], r.sides[0]];
                if offset(sides[0]) * offset(a.sides[0]) < 0. {
                    sides.swap(0, 1)
                }
                let d = sub(j.point, a.point);
                if !(norm(d) < 0.002 * self.size
                    && norm(d) > 32. * self.source_threshold()
                    && dot(outward(a, u), d) > 0.99 * norm(d)
                    && (0..2).all(|k| {
                        offset(sides[k]) * offset(a.sides[k]) > 0.
                            && (sides[k].args[2] - a.sides[k].args[2]).abs()
                                < 0.001 * (self.span[1] - self.span[0])
                    }))
                {
                    return None;
                }
                Some((
                    id,
                    Seam {
                        point: j.point,
                        sides,
                        ..a
                    },
                ))
            });
        let (id, b) = candidates.next()?;
        if candidates.next().is_some() {
            return None;
        }
        let d = sub(b.point, a.point);
        let axis = normalised(cross(a.sides[0].normal, a.sides[1].normal))?;
        let mut path = vec![a];
        for k in 1..16 {
            let f = k as f64 / 16.;
            let p = add(a.point, scale(d, f));
            let mut seed = a;
            for (x, y) in seed.sides.iter_mut().zip(b.sides) {
                x.args = add(x.args, scale(sub(y.args, x.args), f));
            }
            // A plane section can become ill conditioned as the two
            // inverse visits approach one another. Either monotone visit
            // time can instead serve as the sixth equation. Retain all
            // the spatial, branch and visibility checks on that solution.
            let last = path.last()?;
            let q = [None, Some(0), Some(1)].into_iter().find_map(|clock| {
                let time = clock.map(|r: usize| (r, seed.sides[r].args[2]));
                let q = self.contact_station(seed, p, axis, time)?;
                ((0..2).all(|r| {
                    let h = q.sides[r];
                    offset(h) * offset(a.sides[r]) > 0.
                        && between(h.args[2], last.sides[r].args[2], b.sides[r].args[2])
                        && self.contact_theta(h).is_some_and(|v| v > 0.)
                }) && norm(sub(q.point, p)) < 0.01 * norm(d)
                    && dot(axis, q.tangent) > 0.99
                    && (q.sides[0].args[2] - q.sides[1].args[2])
                        * (b.sides[0].args[2] - b.sides[1].args[2])
                        > 0.
                    && self.transition_clear(q))
                .then_some(q)
            })?;
            path.push(q);
        }
        path.push(b);
        order::direct(&mut path)?;
        Some((id, path))
    }
}

impl Envelope<'_> {
    // At a moving-edge pinch the two visits approach the same
    // rank loss from opposite sides. Sections equally spaced in
    // sqrt(distance) retain separation until the last regular lift.
    fn edge_tip(&self, a: Seam, prev: Seam, dir: V) -> Option<(Vec<Seam>, Junction)> {
        let dt = |q: Seam| q.sides[0].args[2] - q.sides[1].args[2];
        if !between(dt(a), 0., dt(prev)) {
            return None;
        }
        let reach = self.size * 1e-4;
        let mut end = self.pinch(a, reach)?;
        let check = self.pinch(prev, 2. * reach)?;
        let delta = sub(end.point, a.point);
        let len = norm(delta);
        if !(len > 64. * self.source_threshold()
            && dot(dir, delta) > 0.99 * len
            && norm(sub(end.point, check.point)) < crate::geom::tolerance(self.size))
        {
            return None;
        }
        let root = end.sectors[0].args;
        let mut path = vec![a];
        for k in (1..16).rev() {
            let f = k as f64 / 16.;
            let last = *path.last()?;
            let axis = normalised(cross(last.sides[0].normal, last.sides[1].normal))?;
            let p = sub(end.point, scale(delta, f * f));
            let q = self.untrimmed_crossing(last.sides, p, axis)?;
            if !(norm(sub(q.point, p)) < 0.01 * f * f * len
                && between(dt(q), 0., dt(last))
                && (dt(q) / dt(a) - f).abs() < 0.1 * f
                && q.sides.iter().zip(last.sides).all(|(h, b)| {
                    dot(h.normal, b.normal) > 0.999
                        && [0, 2]
                            .iter()
                            .all(|&j| between(h.args[j], b.args[j], root[j]))
                }))
            {
                return None;
            }
            path.push(q);
        }
        let last = *path.last()?;
        end.sectors[0].normal = normalised(add(last.sides[0].normal, last.sides[1].normal))?;
        let tip = Seam {
            point: end.point,
            sides: [end.sectors[0]; 2],
            ..a
        };
        path.push(tip);
        // Every station must clear the sweep, seen from either visit.
        let mut checks = vec![tip];
        for &q in &path[1..path.len() - 1] {
            let [a, b] = q.sides;
            checks.extend([q, Seam { sides: [b, a], ..q }]);
        }
        if !crate::util::par::map_in_order(&checks, |&q| self.span_clear(q) == Some(true))
            .into_iter()
            .all(|clear| clear)
        {
            return None;
        }
        order::direct(&mut path)?;
        Some((path, end))
    }
}

impl Envelope<'_> {
    // Solve the two moving contacts in sections through the chord.
    // A visit ordering change *between* the two halves is intentional,
    // but no such exchange is allowed along either half.
    fn third_arm(&self, start: Seam, stop: Seam) -> Option<Vec<Seam>> {
        let d = sub(stop.point, start.point);
        let axis = normalised(d)?;
        let mut samples = vec![start];
        for k in 1..8 {
            let f = k as f64 / 8.;
            let point = add(start.point, scale(d, f));
            let mut seed = start;
            for (x, y) in seed.sides.iter_mut().zip(stop.sides) {
                x.args = add(x.args, scale(sub(y.args, x.args), f));
            }
            let q = self.contact_cut(seed, point, axis)?;
            if !(norm(sub(q.point, point)) < 0.04 * norm(d)
                && dot(axis, q.tangent).abs() > 0.9)
            {
                return None;
            }
            samples.push(q);
        }
        samples.push(stop);
        for pair in samples.windows(2) {
            if !(dot(sub(pair[1].point, pair[0].point), axis) > 0.
                && pair[0].sides.iter().zip(pair[1].sides).all(|(h, k)| {
                    dot(h.normal, k.normal) > 0.99
                        && self.contact_theta(k).is_some_and(|t| t > 0.)
                        && (h.args[2] - k.args[2]).abs() < 0.001 * (self.span[1] - self.span[0])
                }))
            {
                return None;
            }
        }
        let inner = &samples[1..samples.len() - 1];
        if !crate::util::par::map_in_order(inner, |&q| self.transition_clear(q))
            .into_iter()
            .all(|clear| clear)
        {
            return None;
        }
        order::direct(&mut samples)?;
        Some(samples)
    }

    // An occluding face can change the visit followed by a regular
    // crossing inside one existing step. Search only in the direction
    // in which the returning branch disappears behind that face. Past
    // the corner the ray leaves the solid through that face. Where it
    // closes a gap over the crossing nothing is exposed past the
    // corner, and the face lies just ahead of the last station.
    fn third_visit(
        &self,
        paths: &[Vec<Seam>],
        net: &Network,
        u: EndUse,
        i: usize,
    ) -> Option<(Vec<Vec<Seam>>, Network)> {
        let a = end_seam(paths, u);
        let dir = outward(a, u);
        let reach = self.size * 5e-5;
        let q = self.contact_cut(a, add(a.point, scale(dir, reach)), dir)?;
        let n = normalised(add(a.sides[0].normal, a.sides[1].normal))?;
        let near = |p: V, sign: f64| -> Option<Vec<Hit>> {
            let mut hits = self.probe(p, n, q.tangent).ok()?;
            hits.retain(|h| {
                matches!(h.generator,Face(k) if k!=i)
                    && h.distance > self.source_threshold()
                    && h.distance < reach
                    && dot(h.normal, n) * sign > 0.
            });
            Some(hits)
        };
        let mut covers = near(q.point, 1.)?;
        if covers.is_empty() {
            covers = near(a.point, -1.)?;
        }
        let mut covers = covers.into_iter();
        let h = covers.next()?;
        if covers.next().is_some() {
            return None;
        }
        let [x, y] = a.sides;
        let j = self.junction(
            &[a, Seam { sides: [y, h], ..a }, Seam { sides: [h, x], ..a }],
            reach,
        )?;
        let [x, y, z] = j.sectors[..] else {
            return None;
        };
        let d = sub(j.point, a.point);
        if !(norm(d) < reach
            && norm(d) > 4. * self.source_threshold()
            && dot(d, dir) > 0.99 * norm(d)
            && dot(z.normal, dir) < 0.
            && dot(x.normal, y.normal) < 0.9999
            && (x.args[2] - y.args[2]) * (a.sides[0].args[2] - a.sides[1].args[2]) > 0.
            && [x, y, z]
                .iter()
                .all(|&h| self.contact_theta(h).is_some_and(|v| v > 0.)))
        {
            return None;
        }
        let tip = Seam {
            point: j.point,
            sides: [x, y],
            ..a
        };
        let tail = self.third_arm(a, tip)?;
        let mut candidate = None;
        for (arc, path) in paths.iter().enumerate() {
            if path[0].kind != Crossing || net.ends[arc].contains(&None) {
                continue;
            }
            let side = usize::from(path[0].sides[0].generator != Face(i));
            if path[0].sides[side].generator != Face(i)
                || path[0].sides[1 - side].generator != z.generator
            {
                continue;
            }
            for (k, pair) in path.windows(2).enumerate() {
                let [l, r] = [pair[0], pair[1]];
                let chord = sub(r.point, l.point);
                let len = norm(chord);
                let t = dot(sub(j.point, l.point), chord) / dot(chord, chord);
                if !(t > 0.
                    && t < 1.
                    && len < self.size * 0.005
                    && norm(sub(add(l.point, scale(chord, t)), j.point)) < 0.15 * len
                    && between(
                        z.args[2],
                        l.sides[1 - side].args[2],
                        r.sides[1 - side].args[2],
                    ))
                {
                    continue;
                }
                let closer = |q: Seam| dot(q.sides[side].normal, sub(x.normal, y.normal));
                if !(closer(l) * closer(r) < 0.) {
                    continue;
                }
                if candidate.replace((arc, k, side, closer(l) < 0.)).is_some() {
                    return None;
                }
            }
        }
        let (arc, k, side, swap) = candidate?;
        let mut out = paths.to_vec();
        let mut staged = Network::assemble(paths, net.vertices.clone()).ok()?;
        let cut = |h| Seam {
            point: j.point,
            sides: if side == 0 { [h, z] } else { [z, h] },
            ..paths[arc][k]
        };
        let [l, r] = if swap { [y, x] } else { [x, y] };
        let left = self.third_arm(cut(l), paths[arc][k])?;
        let right = self.third_arm(cut(r), paths[arc][k + 1])?;
        let mut halves = resolve::split_at(&mut out, &mut staged, arc, k, cut(l));
        let new = out.len() - 1;
        out[arc].truncate(k);
        out[arc].extend(left.into_iter().rev());
        out[new].splice(..2, right);
        order::direct(&mut out[arc])?;
        order::direct(&mut out[new])?;
        if swap {
            halves.reverse();
        }
        let [left, right] = halves.map(|v| EndUse { side, ..v });
        interior::extend_path(&mut out, u, &mut tail[1..].to_vec());
        staged.vertices.push((j, vec![u, right, left.other()]));
        let next = Network::assemble(&out, staged.vertices).ok()?;
        next.check_tracing(&out).ok()?;
        Some((out, next))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;

    // Translation sweeps a sphere into a cylinder and the ridge of a
    // triangular prism into a plane. The exposed intersection is a line
    // at (x, sqrt(3)/2, 1/2) with two known, distinct material clocks.
    #[test]
    fn cylinder_meets_a_swept_ridge_in_both_directions() {
        let pts = [[-0.5, 0., 0.5], [0., 0., -0.5], [-1., 0., -0.5]];
        let profile = build::Profile {
            origin: pts[0],
            normal: [0., 1., 0.],
            names: vec![],
            loops: vec![(0..3)
                .map(|i| build::ProfileEdge::Line {
                    a: pts[i],
                    b: pts[(i + 1) % 3],
                })
                .collect()],
        };
        let ball = build::sphere([-4.5, 0., 0.], [0., 0., 1.], 1.).unwrap();
        let tool = ball.joined(&build::prism(&profile, -2., 2.).unwrap());
        let motion = Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [0.; 3], [8. / 3., 0., 0.], [8., 0., 0.]],
            [0.; 3],
        )
        .unwrap();
        let env = Envelope::new(&tool, &motion, [0., 1.], 12).unwrap();
        let y = 0.75_f64.sqrt();
        let (i, uv) = tool
            .faces()
            .iter()
            .enumerate()
            .find_map(|(i, f)| {
                let p = [-4.5, y, 0.5];
                let uv = f.surface.inverse(p);
                (norm(sub(f.surface.point(uv), p)) < 1e-10 && env.domains[i].contains(&tool, i, uv))
                    .then_some((i, uv))
            })
            .unwrap();
        let (j, u) = env
            .edges
            .iter()
            .enumerate()
            .find_map(|(j, &id)| {
                let (u, d) = boundary::nearest(tool.edge(id), [-0.5, y, 0.5])?;
                (d < 1e-10).then_some((j, u))
            })
            .unwrap();
        let at = |x: f64| {
            let point = [x, y, 0.5];
            let h = Hit {
                generator: Face(i),
                point,
                normal: [0., y, 0.5],
                args: [uv[0], uv[1], ((4.5 + x) / 8.).sqrt()],
                distance: 0.,
            };
            let e = Hit {
                generator: Edge(j),
                normal: [0., 0., 1.],
                args: [u, 0., ((0.5 + x) / 8.).sqrt()],
                ..h
            };
            Seam {
                kind: Crossing,
                sides: [h, e],
                point,
                tangent: [1., 0., 0.],
            }
        };
        for (a, b) in [(at(0.), at(0.003)), (at(0.003), at(0.))] {
            let dir = unit(sub(b.point, a.point));
            let arm = env.wedge(a, b, dir, scale(dir, -1.)).unwrap();
            for q in arm {
                let r = at(q.point[0]);
                assert!(norm(sub(q.point, r.point)) < 1e-9);
                for (x, y) in q.sides.into_iter().zip(r.sides) {
                    assert!((x.args[2] - y.args[2]).abs() < 1e-9);
                }
            }
            assert!(env.wedge(a, b, dir, dir).is_none());
            let mut wrong = b;
            wrong.sides[1].args[2] = wrong.sides[0].args[2];
            assert!(env.wedge(a, wrong, dir, scale(dir, -1.)).is_none());
        }
    }
}
