//! An untraced seam between two incomplete three-sector fans.
//! See MissingBranch.lean for incidence balance and transverse pivots.
use super::*;
use std::collections::BTreeMap;
use Generator::{Edge, Face};
use SeamKind::{Crossing, Tangent};

struct Root {
    tips: [EndUse; 2],
    joint: Junction,
}
impl Root {
    fn sides(&self) -> [Hit; 2] {
        [self.joint.sectors[0], self.joint.sectors[2]]
    }
}

impl Envelope<'_> {
    // A→B, B→C forces C→A under the single missing incidence
    // hypothesis. Keep A,C sorted so both ends use the same charts.
    fn missing_root(
        &self,
        paths: &[Vec<Seam>],
        tips: [EndUse; 2],
        kind: SeamKind,
        reach: f64,
    ) -> Option<Root> {
        let [a, b] = tips.map(|u| end_seam(paths, u));
        let c = Seam {
            kind,
            sides: [b.sides[1], a.sides[0]],
            point: scale(add(a.point, b.point), 0.5),
            tangent: [0.; 3],
        };
        let joint = self.junction(&[a, b, c], reach)?;
        for (i, s) in [a, b].iter().enumerate() {
            let d = sub(joint.point, s.point);
            let forward = dot(d, s.tangent) * if tips[i].last { 1. } else { -1. };
            if norm(d) > self.source_threshold() && forward < 0.98 * norm(d) {
                return None;
            }
            for (h, target) in s.sides.iter().zip(&joint.sectors[i..]) {
                if dot(h.normal, target.normal) < 0.98
                    || lag(h.args[2], target.args[2]).abs() > 0.001 * (self.span[1] - self.span[0])
                {
                    return None;
                }
            }
        }
        Some(Root { tips, joint })
    }

    // Group before solving. A pair of endpoints local to one junction
    // does not set a search radius for the length of the missing trim.
    pub(super) fn missing_branches(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        if net
            .ends
            .iter()
            .flatten()
            .filter(|e| e.is_none())
            .take(4)
            .count()
            < 4
        {
            return net;
        }
        // A pair met already is the same trim only at the same visits, near
        // here: one face may cross another edge's sheet at any number.
        let mut known = BTreeMap::<_, Vec<usize>>::new();
        for (i, p) in paths.iter().enumerate() {
            let mut pair = p[0].sides.map(|h| h.generator);
            pair.sort();
            known.entry(pair).or_default().push(i);
        }
        let span = self.span[1] - self.span[0];
        let near = 0.001 * span;
        let together = |a: [f64; 2], b: [f64; 2]| (0..2).all(|k| lag(a[k], b[k]).abs() < near);
        let traced = |pair: &[Generator; 2], visits: [f64; 2], p: V| {
            known.get(pair).into_iter().flatten().any(|&i| {
                paths[i].iter().any(|s| {
                    let mut sides = s.sides;
                    if sides[0].generator != pair[0] {
                        sides.swap(0, 1);
                    }
                    together(sides.map(|h| h.args[2]), visits) && norm(sub(s.point, p)) < reach
                })
            })
        };
        // One face at two instants is two sheets.
        let same_visit = |a: Hit, b: Hit| {
            a.generator == b.generator && lag(a.args[2], b.args[2]).abs() < 0.001 * span
        };
        // The options for each pair, by their two visits.
        type Group = ([f64; 2], Vec<[EndUse; 2]>);
        let mut candidates = BTreeMap::<_, Vec<Group>>::new();
        let free = |i: usize| net.ends[i / 2][i % 2].is_none();
        for (i, near) in neighbours(paths, reach).iter().enumerate() {
            if !free(i) {
                continue;
            }
            for &j in near {
                if i / 2 == j / 2 || !free(j) {
                    continue;
                }
                for l in 0..2 {
                    let u = EndUse::at(i, l);
                    let a = end_seam(paths, u);
                    for r in 0..2 {
                        let v = EndUse::at(j, r);
                        let b = end_seam(paths, v);
                        let pair = [a.sides[0].generator, b.sides[1].generator];
                        if pair[0] >= pair[1]
                            || a.sides[1].generator != b.sides[0].generator
                            || [a.sides[0], b.sides[1]].iter().any(|h| same_visit(*h, a.sides[1]))
                            || (a.kind != Crossing && b.kind != Crossing)
                            || lag(a.sides[1].args[2], b.sides[0].args[2]).abs()
                                > 0.001 * (self.span[1] - self.span[0])
                        {
                            continue;
                        }
                        let visits = [a.sides[0].args[2], b.sides[1].args[2]];
                        if traced(&pair, visits, scale(add(a.point, b.point), 0.5)) {
                            continue;
                        }
                        let groups = candidates.entry(pair).or_default();
                        match groups.iter_mut().find(|g| together(g.0, visits)) {
                            Some(g) => g.1.push([u, v]),
                            None => groups.push((visits, vec![[u, v]])),
                        }
                    }
                }
            }
        }
        let mut solutions = vec![];
        let mut uses = vec![0; paths.len() * 2];
        // The instants go on along an arc, and are not the same at its ends.
        // They only tell which two go together where there are more.
        let apart = |(pair, groups): ([Generator; 2], Vec<Group>)| {
            let mut options = groups.into_iter().map(|g| g.1).collect::<Vec<_>>();
            if options.iter().map(Vec::len).sum::<usize>() == 2 {
                options = vec![options.concat()];
            }
            options.into_iter().map(move |o| (pair, o))
        };
        for (pair, options) in candidates.into_iter().flat_map(apart) {
            let [left, right] = options.as_slice() else {
                continue;
            };
            if left.iter().any(|u| right.iter().any(|v| v.arc == u.arc)) {
                continue;
            }
            let mut kinds = vec![Crossing];
            if let [Edge(i), Face(j)] = pair {
                if self.material_coedge(self.edges[i], j).is_some() {
                    kinds.push(Tangent);
                }
            }
            for kind in kinds {
                let Some(a) = self.missing_root(paths, *left, kind, reach) else {
                    continue;
                };
                let Some(b) = self.missing_root(paths, *right, kind, reach) else {
                    continue;
                };
                let pinched = || (kind == Crossing).then(|| self.pinched_arc(&a, &b)).flatten();
                let Some(arc) = self.missing_arc(&a, &b, kind).or_else(pinched) else {
                    continue;
                };
                for u in left.iter().chain(right) {
                    uses[u.end()] += 1;
                }
                solutions.push((arc, [a, b]));
            }
        }
        for (arc, roots) in solutions {
            if roots
                .iter()
                .flat_map(|q| q.tips)
                .any(|u| uses[u.end()] != 1)
            {
                continue;
            }
            let old = paths.len();
            let corners = roots.into_iter().enumerate().map(|(k, q)| {
                (
                    q.joint,
                    vec![q.tips[0], q.tips[1], EndUse::at(2 * old + k, 1)],
                )
            });
            net.graft(paths, corners, [arc], []);
        }
        net
    }

    /// The same beside a pinch, where the edge moves nearly along itself:
    /// its sheet turns from one face to the other over a few nanometres,
    /// and only the edge's own instants say how far along the arc a station
    /// is. At each of them the edge goes through the face's sheet once.
    fn pinched_arc(&self, a: &Root, b: &Root) -> Option<Vec<Seam>> {
        const STATIONS: usize = 16;
        let (left, right) = (a.sides(), b.sides());
        let [Edge(i), Face(j)] = left.map(|h| h.generator) else { return None };
        let held = self.tool.edge(self.edges[i]);
        let EdgeCurve::Curve(curve) = &held.curve else { return None };
        let source = &self.tool.faces()[j];
        let out = if source.reversed { -1. } else { 1. };
        let span = self.span[1] - self.span[0];
        let step = [0, 1].map(|k| sub(right[k].args, left[k].args));
        let along = |k: usize, f: f64| add(left[k].args, scale(step[k], f));
        let apart = |k: usize, f: f64| along(k, f)[2];
        if (apart(0, 1.) - apart(0, 0.)).abs() < 1e-9 * span {
            return None;
        }
        let mut arc = vec![];
        for k in 0..=STATIONS {
            if k == 0 || k == STATIONS {
                let (root, sides) = if k == 0 { (a, left) } else { (b, right) };
                arc.push(Seam { kind: Crossing, point: root.joint.point, sides, tangent: [0.; 3] });
                continue;
            }
            let f = k as f64 / STATIONS as f64;
            let ([mut u, _, t], [a, b, mut over]) = (along(0, f), along(1, f));
            let m = self.pose(t)?;
            // The height of the edge over the face at another instant, and
            // the rate it changes at, both nought on the face's sheet.
            let read = |u: f64, over: f64| {
                let p = m.point(curve.d1(u).0);
                let other = self.pose(over)?;
                let q = other.inverse().point(p);
                let foot = solve::foot_beside(&source.surface, q, [a, b, 0.]);
                let n = scale(normalised(source.surface.normal(foot)?)?, out);
                let height = dot(n, sub(q, source.surface.point(foot)));
                Some(([height, -dot(n, Twist::body(other).velocity(q))], foot, other.vector(n), p))
            };
            let (du, dt) = (1e-6 * (held.t[1] - held.t[0]), 1e-6 * span);
            for _ in 0..12 {
                let z = read(u, over)?.0;
                let (by_u, by_t) = (read(u + du, over)?.0, read(u, over + dt)?.0);
                let [p, q] = [0, 1].map(|e| (by_u[e] - z[e]) / du);
                let [r, s] = [0, 1].map(|e| (by_t[e] - z[e]) / dt);
                let det = p * s - q * r;
                let step = [(z[0] * s - z[1] * r) / det, (p * z[1] - q * z[0]) / det];
                if !step.iter().all(|x| x.is_finite()) {
                    return None;
                }
                (u, over) = (u - step[0], over - step[1]);
                if step[1].abs() < 1e-13 * span {
                    break;
                }
            }
            let (z, foot, normal, point) = read(u, over)?;
            let inside = (held.t[0]..=held.t[1]).contains(&u)
                && (over - apart(1, f)).abs() < 0.001 * span
                && !self.domains[j].beyond(self.tool, j, foot);
            if z[0].abs() > self.tol || !inside {
                return None;
            }
            let edge = self.rim_witness(i, u, t, m, curve.d1(u).0)?;
            let face = Hit { args: [foot[0], foot[1], over], point, normal, ..left[1] };
            let hidden = crate::swept::member::Depth::default().cover(
                self.located(),
                self.path,
                self.span,
                point,
                8. * self.source_threshold(),
                t,
            );
            if !matches!(hidden, Ok(None)) {
                return None;
            }
            arc.push(Seam { kind: Crossing, point, sides: [edge, face], tangent: [0.; 3] });
        }
        order::direct(&mut arc)?;
        Some(arc)
    }

    fn missing_arc(&self, a: &Root, b: &Root, kind: SeamKind) -> Option<Vec<Seam>> {
        let delta = sub(b.joint.point, a.joint.point);
        let length = norm(delta);
        if length < 64. * self.source_threshold() {
            return None;
        }
        let axis = normalised(delta)?;
        let left = a.sides();
        let right = b.sides();
        let span = self.span[1] - self.span[0];
        let pair = left.map(|h| h.generator);
        let separate = |s: [Hit; 2]| lag(s[0].args[2], s[1].args[2]);
        if kind == Crossing
            && (separate(left) * separate(right) <= 0.
                || separate(left).abs().min(separate(right).abs()) < 1e-10 * span)
        {
            return None;
        }
        let n = ((length / (self.size * 0.001)).ceil() as usize).max(8);
        if n > 64 {
            return None;
        }
        let mut arc = Vec::with_capacity(n + 1);
        for i in 0..=n {
            let f = i as f64 / n as f64;
            let p = add(a.joint.point, scale(delta, f));
            let seed: [Hit; 2] = std::array::from_fn(|j| {
                let (x, y) = (left[j], right[j]);
                Hit {
                    args: add(x.args, scale(sub(y.args, x.args), f)),
                    point: p,
                    ..x
                }
            });
            let mut q = match kind {
                Crossing => {
                    let dir = normalised(cross(seed[0].normal, seed[1].normal))?;
                    let dir = scale(axis, dot(dir, axis).signum());
                    if i == 0 || i == n {
                        let sides = if i == 0 { left } else { right };
                        let tangent = normalised(cross(sides[0].normal, sides[1].normal))?;
                        Seam {
                            kind,
                            point: p,
                            sides,
                            tangent,
                        }
                    } else {
                        self.untrimmed_crossing(seed, p, dir)?
                    }
                }
                Tangent => {
                    let [Edge(u), Face(v)] = pair else {
                        return None;
                    };
                    let [s, _, t] = seed[0].args;
                    self.restrict_contact(u, s, t, v, None, p).ok()??
                }
                _ => return None,
            };
            let projection = dot(q.tangent, axis);
            if projection.abs() < 0.98 || norm(sub(q.point, p)) > length * 0.03 {
                return None;
            }
            q.tangent = scale(q.tangent, projection.signum());
            if i == 0 || i == n {
                let (root, sign) = if i == 0 { (a, 1.) } else { (b, -1.) };
                // Each proposed end must depart toward positive signed
                // height of the blocking sector (TripleVisibility.sides).
                let rate = dot(q.tangent, root.joint.sectors[1].normal) * sign;
                if rate * length <= 8. * self.source_threshold()
                    || norm(sub(q.point, p)) > self.source_threshold()
                {
                    return None;
                }
                q.point = p;
                q.sides = root.sides();
            }
            if kind == Crossing && separate(q.sides) * separate(left) <= 0. {
                return None;
            }
            arc.push(q);
        }
        for w in arc.windows(2) {
            let step = dot(sub(w[1].point, w[0].point), axis);
            if !(0.5..1.5).contains(&(step * n as f64 / length)) {
                return None;
            }
            for (a, b) in w[0].sides.iter().zip(w[1].sides) {
                if dot(a.normal, b.normal) < 0.98 || lag(a.args[2], b.args[2]).abs() > 0.01 * span {
                    return None;
                }
            }
        }
        // A junction solve does not imply exposure between the roots.
        // Require separate visible visits on opposite sides of the
        // trim and veto any station with an interior inverse pose.
        let tol = self.source_threshold();
        let source = self.located();
        let checks = crate::util::par::map_in_order(&arc[1..n], |&q| {
            let mut depth = crate::swept::member::Depth::default();
            // exterior_visit uses asymmetric tilts. Reversing the tangent
            // gives a second pair of rays through the same two sectors.
            let flipped = Seam {
                tangent: scale(q.tangent, -1.),
                ..q
            };
            if !(self.exposed_split(q) || self.exposed_split(flipped))
                || depth
                    .cover(
                        source,
                        self.path,
                        self.span,
                        q.point,
                        8. * tol,
                        q.sides[0].args[2],
                    )
                    .ok()?
                    .is_some()
            {
                return None;
            }
            Some(())
        });
        checks.into_iter().all(|x| x.is_some()).then_some(arc)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use Generator::{End, Start};

    // Two unit spheres translate eight units along X. Their swept
    // cylinders meet along y=0,z=±0.6. Two other spheres cut the upper
    // line at x=5 and x=5.5. Supply only their four crossing traces.
    #[test]
    fn missing_cylinder_crossing_between_caps() {
        let ball = |p| crate::build::sphere(p, [1., 2., 3.], 1.).unwrap();
        let centres = [
            [0., -0.8, 0.],
            [2., 0.8, 0.],
            [-4., 0., 0.6],
            [6.5, 0., 0.6],
        ];
        let tool = ball(centres[0])
            .joined(&ball(centres[1]))
            .joined(&ball(centres[2]))
            .joined(&ball(centres[3]));
        let motion = Trajectory::bezier_tumble(
            [0.; 3],
            std::array::from_fn(|i| [i as f64 * 8. / 3., 0., 0.]),
            [0.; 3],
        )
        .unwrap();
        let env = Envelope::new(&tool, &motion, [0., 1.], 16).unwrap();
        let station = |cap: usize, cyl: usize, h: f64| {
            let sign = if cap == 2 { 1. } else { -1. };
            let t = if cap == 2 { 1. } else { 0. };
            let y = centres[cyl][1] * h;
            let z = (1. - (y - centres[cyl][1]).powi(2)).sqrt();
            let x = centres[cap][0] + 8. * t + sign * (1. - y * y - (z - 0.6).powi(2)).sqrt();
            let point = [x, y, z];
            let hit = |i: usize, time, generator| {
                let p = sub(point, [8. * time, 0., 0.]);
                let [u, v] = tool.faces()[i].surface.inverse(p);
                Hit {
                    generator,
                    args: [u, v, time],
                    point,
                    normal: sub(p, centres[i]),
                    distance: 0.,
                }
            };
            let a = hit(cyl, (x - centres[cyl][0]) / 8., Face(cyl));
            let b = hit(cap, t, if cap == 2 { End(cap) } else { Start(cap) });
            let dir = unit(cross(a.normal, b.normal));
            let tangent = scale(dir, (dir[1] * y).signum());
            Seam {
                point,
                tangent,
                sides: [a, b],
                kind: Crossing,
            }
        };
        let mut paths = vec![];
        for cap in [2, 3] {
            for cyl in [0, 1] {
                paths.push(vec![station(cap, cyl, 0.0001), station(cap, cyl, 0.02)]);
            }
        }
        let discover = |p: &mut Vec<Vec<Seam>>| {
            let net = Network::assemble(p, vec![]).unwrap();
            env.missing_branches(p, net, 0.001)
        };
        let mut ambiguous = paths.clone();
        ambiguous.push(paths[0].clone());
        assert!(discover(&mut ambiguous).vertices.is_empty());
        // A disjoint fifth sphere sweeps over the entire missing line.
        // The same incidence evidence and exact roots no longer suffice.
        let covered = tool.joined(&ball([1., 0., 1.55]));
        let hidden = Envelope::new(&covered, &motion, [0., 1.], 16).unwrap();
        let mut blocked = paths.clone();
        let empty = Network::assemble(&blocked, vec![]).unwrap();
        let refused = hidden.missing_branches(&mut blocked, empty, 0.001);
        assert!(refused.vertices.is_empty());
        assert_eq!(blocked.len(), 4);
        // Reverse one trace and swap an independent seam's sector order.
        paths[1].reverse();
        for q in &mut paths[1] {
            q.tangent = scale(q.tangent, -1.);
        }
        for q in &mut paths[2] {
            q.sides.swap(0, 1);
        }
        let net = discover(&mut paths);
        assert_eq!(paths.len(), 5);
        assert_eq!(net.vertices.len(), 2);
        assert!(net.ends[4].iter().all(Option::is_some));
        let solved = net.clipped(&paths).unwrap();
        let arc = &solved[4];
        assert!((arc[0].point[0] - 5.).abs() < 1e-8);
        assert!((arc.last().unwrap().point[0] - 5.5).abs() < 1e-8);
        for q in arc {
            assert_eq!(q.sides.map(|h| h.generator), [Face(0), Face(1)]);
            assert!(q.point[1].abs() < 1e-8 && (q.point[2] - 0.6).abs() < 1e-8);
            assert!((lag(q.sides[0].args[2], q.sides[1].args[2]) - 0.25).abs() < 1e-9);
        }
        let n = paths.len();
        let _ = env.missing_branches(&mut paths, net, 0.001);
        assert_eq!(paths.len(), n);
    }
}
