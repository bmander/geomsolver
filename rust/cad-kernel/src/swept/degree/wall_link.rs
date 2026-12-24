//! Two edge walls X,Y cut one another and an independent contact Z.
//! At the other ends the visits can coalesce on material trims.
//! See lean/WallLink.lean.
use super::*;
use Generator::{Edge, Face};
use SeamKind::{Boundary, Crossing, Smooth, Tangent};

type Star = (Junction, Vec<EndUse>);
struct Link {
    corners: [Star; 4],
    arcs: [Vec<Seam>; 3],
    extensions: Vec<(EndUse, Vec<Seam>)>,
}

fn seam(a: Hit, b: Hit, kind: SeamKind) -> Seam {
    Seam {
        kind,
        sides: [a, b],
        point: a.point,
        tangent: cross(a.normal, b.normal),
    }
}

fn mix(a: Hit, b: Hit, f: f64) -> Hit {
    let blend = |x, y| add(x, scale(sub(y, x), f));
    Hit {
        args: blend(a.args, b.args),
        point: blend(a.point, b.point),
        normal: unit(blend(a.normal, b.normal)),
        ..a
    }
}

// At the triple the branch leaving the cut must move out of the
// third sheet. The signed triple product is invariant under cyclic
// permutations. Reject grazing, reversed and unresolved departures.
fn leaves([a, b]: [Hit; 2], other: Hit, out: V) -> bool {
    let tangent = cross(a.normal, b.normal);
    let along = dot(tangent, out);
    let height = dot(tangent, other.normal);
    along * height > 0.
        && along.abs() > 0.25 * norm(tangent) * norm(out)
        && height.abs() > 1e-6 * norm(tangent)
}

impl Envelope<'_> {
    // Project both true charts in the same spatial section. A small
    // gap can mask a large tangential error at shallow incidence.
    fn wall_section(&self, mut pair: [Hit; 2], p: V, axis: V) -> Option<Seam> {
        let [a, b] = pair;
        let sign = dot(cross(a.normal, b.normal), axis).signum();
        let d = scale(axis, sign);
        for _ in 0..4 {
            let s = self.untrimmed_crossing(pair, p, d)?;
            let [a, b] = s.sides;
            let det = dot(cross(a.normal, b.normal), d);
            if norm(sub(a.point, b.point)) < det * crate::geom::tolerance(self.size)
                && dot(axis, sub(s.point, p)).abs() < self.tol
            {
                return Some(s);
            }
            pair = s.sides;
        }
        None
    }

    fn wall_arc(
        &self,
        start: [Hit; 2],
        end: [Hit; 2],
        third: Hit,
        reach: f64,
    ) -> Option<Vec<Seam>> {
        let chord = sub(end[0].point, start[0].point);
        let axis = normalised(chord)?;
        if norm(chord) > reach
            || norm(chord) < 16. * self.source_threshold()
            || !leaves(end, third, scale(axis, -1.))
        {
            return None;
        }
        // Only the order of the two visits is invariant. Either time
        // may have an interior extremum along a regular spatial cut.
        let delta = end[0].args[2] - end[1].args[2];
        let mut arc = vec![seam(start[0], start[1], Crossing)];
        let n = 32;
        for i in 1..n {
            let f = i as f64 / n as f64;
            let pair = std::array::from_fn(|j| mix(start[j], end[j], f));
            let p = add(start[0].point, scale(chord, f));
            let q = self.wall_section(pair, p, axis)?;
            let [a, b] = q.sides;
            if (a.args[2] - b.args[2]) * delta <= 0. || dot(axis, q.tangent).abs() < 0.25 {
                return None;
            }
            arc.push(q);
        }
        arc.push(seam(end[0], end[1], Crossing));
        for w in arc.windows(2) {
            let d = sub(w[1].point, w[0].point);
            if dot(d, axis) < 0.25 * norm(d) || norm(d) > 4. * norm(chord) / n as f64 {
                return None;
            }
            for k in 0..2 {
                let h = w[0].sides[k];
                let g = w[1].sides[k];
                if dot(h.normal, g.normal) < 0.999 {
                    return None;
                }
                if matches!(h.generator, Edge(_))
                    && (g.args[0] - h.args[0]) * (end[k].args[0] - start[k].args[0]) <= 0.
                {
                    return None;
                }
            }
        }
        for w in arc.windows(3) {
            let before = sub(w[1].point, w[0].point);
            let after = sub(w[2].point, w[1].point);
            if dot(before, after) <= 0. || norm(sub(before, after)) > 2. * self.source_threshold() {
                return None;
            }
        }
        order::direct(&mut arc)?;
        Some(arc)
    }

    pub(super) fn wall_extension(
        &self,
        tip: Seam,
        u: EndUse,
        last: Seam,
        reach: f64,
    ) -> Option<Vec<Seam>> {
        let chord = sub(last.point, tip.point);
        let axis = normalised(chord)?;
        if norm(chord) > reach || dot(axis, tip.tangent) * (if u.last { 1. } else { -1. }) < 0.98 {
            return None;
        }
        let transition = if tip.kind == Smooth {
            Some(self.transition_edge(tip)?)
        } else {
            None
        };
        let mut arm = vec![tip];
        for i in 1..8 {
            let f = i as f64 / 8.;
            let p = add(tip.point, scale(chord, f));
            let h = std::array::from_fn(|j| mix(tip.sides[j], last.sides[j], f));
            let mut q = match (tip.kind, h.map(|h| h.generator)) {
                (SeamKind::Boundary, _) => self.untrimmed_boundary(h, p).ok()??,
                (Crossing, _) => self.wall_section(h, p, axis)?,
                (Smooth, [Face(j), Face(k)]) => {
                    let (id, u) = transition?;
                    self.section_contact(
                        id.index(),
                        [u, h[0].args[2]],
                        j,
                        Some(k),
                        Some(p),
                        Some(axis),
                    )
                    .ok()??
                }
                (Tangent, [Edge(i), Face(j)]) | (Tangent, [Face(j), Edge(i)]) => {
                    let edge = h.iter().find(|a| a.generator == Edge(i))?;
                    self.section_contact(
                        i,
                        [edge.args[0], edge.args[2]],
                        j,
                        None,
                        Some(p),
                        Some(axis),
                    )
                    .ok()??
                }
                _ => return None,
            };
            if q.sides[0].generator != h[0].generator {
                q.sides.swap(0, 1);
            }
            if norm(sub(q.point, p)) > 0.02 * norm(chord) || dot(q.tangent, axis).abs() < 0.98 {
                return None;
            }
            arm.push(q);
        }
        arm.push(last);
        order::direct(&mut arm)?;
        arm.remove(0);
        Some(arm)
    }

    fn wall_link(&self, paths: &[Vec<Seam>], uses: [EndUse; 5], reach: f64) -> Option<Link> {
        let [a, b, c, d, e] = uses;
        let s = |u| end_seam(paths, u);
        // In cyclic order the existing fans read X F Y, Y F G Z
        // and X G Z. The two occurrences of the Y F and G Z trims
        // are opposite ends of the same two paths.
        let y = b.opposite().other();
        let z = d.opposite();
        let fill = |ss: &[Seam], kind| {
            let mut fan = ss.to_vec();
            fan.push(seam(ss.last()?.sides[1], ss[0].sides[0], kind));
            self.junction(&fan, reach)
        };
        // Only the limiting point has a common material vertex.
        // Away from it, X and Y have different times.
        let l = fill(&[s(a), s(b)], Boundary)?;
        let m = fill(&[s(y), s(c), s(d)], Crossing)?;
        let r = fill(&[s(e), s(z)], Crossing)?;
        let [x0, _, y0] = l.sectors[..] else {
            return None;
        };
        let [y1, _, _, z0] = m.sectors[..] else {
            return None;
        };
        let [x1, _, z1] = r.sectors[..] else {
            return None;
        };
        let solve = |f| {
            let [x, y, z] = [(x0, x1), (y0, y1), (z1, z0)].map(|(a, b)| mix(a, b, f));
            self.junction(
                &[
                    seam(x, y, Crossing),
                    seam(y, z, Crossing),
                    seam(z, x, Crossing),
                ],
                reach,
            )
        };
        let center = solve(0.5)?;
        let [x, y, z2] = center.sectors[..] else {
            return None;
        };
        for q in [solve(0.25)?, solve(0.75)?] {
            if norm(sub(q.point, center.point)) > crate::geom::tolerance(self.size)
                || q.sectors.iter().zip(&center.sectors).any(|(h, g)| {
                    (h.args[2] - g.args[2]).abs() > 1e-8 * (self.span[1] - self.span[0])
                })
            {
                return None;
            }
        }
        let arcs = [
            self.wall_arc([x0, y0], [x, y], z2, reach)?,
            self.wall_arc([y1, z0], [y, z2], x, reach)?,
            self.wall_arc([x1, z1], [x, z2], y, reach)?,
        ];
        let [xy, yz, xz] = [0, 1, 2].map(|j| EndUse::at(2 * (paths.len() + j), 0));
        let corners = [
            (l, vec![a, b, xy.other()]),
            (m, vec![b.opposite().other(), c, d, yz.other()]),
            (r, vec![e, z, xz.other()]),
            (
                center,
                vec![xy.opposite(), yz.opposite(), xz.opposite().other()],
            ),
        ];
        let mut extensions = vec![];
        for (j, fan) in &corners[..3] {
            for (k, &u) in fan[..fan.len() - 1].iter().enumerate() {
                let tip = s(u);
                let last = Seam {
                    point: j.point,
                    sides: [j.sectors[k], j.sectors[k + 1]],
                    ..tip
                };
                extensions.push((u, self.wall_extension(tip, u, last, reach)?));
            }
        }
        Some(Link {
            corners,
            arcs,
            extensions,
        })
    }

    pub(super) fn wall_exposed(&self, q: Seam) -> bool {
        for h in q.sides {
            if matches!(h.generator, Face(_)) && !self.contact_theta(h).is_some_and(|v| v > 0.) {
                return false;
            }
        }
        let Some(n) = normalised(add(q.sides[0].normal, q.sides[1].normal)) else {
            return false;
        };
        // The inward offset may lie outside both generating poses at
        // a sharp edge. Test membership over the whole time interval.
        let offset = scale(n, 4. * self.source_threshold());
        matches!(self.contains(add(q.point, offset)), Ok(false))
            && matches!(self.contains(sub(q.point, offset)), Ok(true))
    }

    pub(super) fn wall_links(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let mut free = vec![];
        for (i, ends) in net.ends.iter().enumerate() {
            for (k, v) in ends.iter().enumerate() {
                if v.is_none() {
                    if !matches!(paths[i][0].kind, Tangent | Smooth | Crossing) {
                        continue;
                    }
                    for side in 0..2 {
                        free.push(EndUse::at(2 * i + k, side));
                    }
                }
            }
        }
        let mut proposals = vec![];
        let mut count = vec![0; 2 * paths.len()];
        let s = |u| end_seam(paths, u);
        let gen = |u| s(u).sides.map(|h| h.generator);
        // Walk the two complete free trims B and D. Match both
        // ends of each by generator identity before any refinement.
        let find = |at: EndUse, kind, g| {
            let p = s(at).point;
            free.iter().copied().filter(move |&u| {
                s(u).kind == kind && gen(u)[0] == g && norm(sub(p, s(u).point)) < reach
            })
        };
        for &b in &free {
            let [f @ Face(_), Edge(j)] = gen(b) else {
                continue;
            };
            if s(b).kind != Tangent || net.ends[b.arc] != [None, None] {
                continue;
            }
            for a in find(b, Tangent, f).map(EndUse::other) {
                let [x @ Edge(i), _] = gen(a) else { continue };
                if i == j
                    || !self
                        .tool
                        .edge(self.edges[i])
                        .v
                        .iter()
                        .any(|v| self.tool.edge(self.edges[j]).v.contains(v))
                {
                    continue;
                }
                for c in find(b.opposite(), Smooth, f) {
                    let g = gen(c)[1];
                    for d in find(c, Smooth, g) {
                        if d.arc == c.arc || net.ends[d.arc] != [None, None] || gen(d)[1] == f {
                            continue;
                        }
                        for e in find(d.opposite(), Crossing, x) {
                            if gen(e)[1] != g {
                                continue;
                            }
                            if let Some(q) = self.wall_link(paths, [a, b, c, d, e], reach) {
                                for (u, _) in &q.extensions {
                                    count[u.end()] += 1;
                                }
                                proposals.push(q);
                            }
                        }
                    }
                }
            }
        }
        for q in proposals {
            if q.extensions.iter().any(|(u, _)| count[u.end()] != 1) {
                continue;
            }
            let stations = q
                .arcs
                .iter()
                .flat_map(|p| &p[1..p.len() - 1])
                .chain(q.extensions.iter().flat_map(|(_, p)| &p[..p.len() - 1]))
                .copied()
                .collect::<Vec<_>>();
            if !crate::util::par::map_in_order(&stations, |&s| self.wall_exposed(s))
                .into_iter()
                .all(|v| v)
            {
                continue;
            }
            let mut vertices = net.vertices.clone();
            vertices.extend(q.corners);
            paths.extend(q.arcs);
            if let Ok(next) = Network::assemble(paths, vertices) {
                for (u, mut p) in q.extensions {
                    interior::extend_path(paths, u, &mut p);
                }
                net = next;
            } else {
                paths.truncate(net.ends.len());
            }
        }
        net
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plane(n: V) -> Hit {
        Hit {
            generator: Face(0),
            normal: n,
            point: [0.; 3],
            args: [0.; 3],
            distance: 0.,
        }
    }

    #[test]
    fn third_sheet_selects_the_outgoing_half_branch() {
        let x = plane([1., 0., 0.]);
        let y = plane([0., 1., 0.]);
        let z = plane([0., 0., 1.]);
        for pair in [[x, y], [y, x]] {
            assert!(leaves(pair, z, z.normal));
            assert!(!leaves(pair, z, scale(z.normal, -1.)));
            assert!(!leaves(pair, x, z.normal));
            assert!(!leaves(pair, z, x.normal));
        }
        assert!(!leaves([x, x], z, z.normal));
    }

    #[test]
    fn moving_ball_and_lip_have_independent_visit_times() {
        // Translation (0,2t,2t). The top front lip sweeps z=y+1.
        // The sphere centre follows that plane half a unit ahead in y.
        // The negative-X intersection is exactly x=1/2, s=t-1/4.
        let block = crate::build::block([0.1, 0., 0.], [0.9, 1., 1.]).unwrap();
        let sphere = crate::build::sphere([1., 0.5, 1.5], [0., 0., 1.], 0.5).unwrap();
        let j = block.faces().len();
        let tool = block.joined(&sphere);
        let i = tool
            .edges()
            .iter()
            .position(|e| {
                e.v.iter().all(|v| {
                    let [_, y, z] = tool.vertex(*v).point();
                    y == 0. && z == 1.
                })
            })
            .unwrap();
        let point = [0.5, 0., 1.];
        let u = boundary::nearest(&tool.edges()[i], point).unwrap().0;
        let [a, b] = tool.faces()[j].surface.inverse([0.5, 0.5, 1.5]);
        for reverse in [false, true] {
            let time = |t: f64| if reverse { 1. - t } else { t };
            let path = Trajectory::bezier_tumble(
                [0.; 3],
                [0., 1. / 3., 2. / 3., 1.].map(|t| [0., 2. * time(t), 2. * time(t)]),
                [0.; 3],
            )
            .unwrap();
            let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
            for t in [0.3, 0.5, 0.8] {
                let p = [0.5, 2. * t, 1. + 2. * t];
                let start = time(t + 0.0001);
                let wall = env
                    .rim_witness(i, u, start, env.pose(start).unwrap(), point)
                    .unwrap();
                let ball = Hit {
                    generator: Face(j),
                    args: [a + 0.0001, b, time(t - 0.2501)],
                    normal: [-1., 0., 0.],
                    point: p,
                    distance: 0.,
                };
                let q = env
                    .wall_section([wall, ball], p, unit([0., 1., 1.]))
                    .unwrap();
                assert!(norm(sub(q.point, p)) < 1e-9);
                assert!((q.sides[0].args[2] - time(t)).abs() < 1e-9);
                assert!((q.sides[1].args[2] - time(t - 0.25)).abs() < 1e-9);
                assert!(env.wall_section([wall, ball], p, wall.normal).is_none());
            }
        }
    }
}
