//! A moving vertex can run under another visit of one of its own edges.
//! The edge turns past the direction of the motion beside the vertex, so
//! it sweeps over the point the vertex has just left. The corner has three
//! sectors, the two edges and that visit, and its third arc is the edge's
//! crossing with itself, which is short and ends at a pinch. The sheets
//! are nearly tangent there. A start from the ends of the two traces can
//! miss the corner, but the section at the vertex path's end shows the
//! covering visit. See lean/Swallowtail.lean.
use super::*;
use crate::util::linalg::{min_norm_solve, Mat};
use Generator::Edge;
use SeamKind::{Boundary, Crossing};

impl Envelope<'_> {
    /// The contact of a face can reach a corner of its trim just before the
    /// corner runs under another visit of an edge. Of the corner's path only
    /// the short stretch between shows, where every sheet is tangent and no
    /// line tells one from another. What proves it is that both of its ends
    /// solve, and that a ball above it stays clear of the whole motion.
    pub(super) fn corner_paths(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let near = neighbours(paths, reach);
        for (i, near) in near.iter().enumerate() {
            let free = |net: &Network, i: usize| net.ends[i / 2][i % 2].is_none();
            let tips = |k: usize, kind: SeamKind| {
                (free(&net, k) && paths[k / 2][0].kind == kind)
                    .then(|| [EndUse::at(k, 0), EndUse::at(k, 1)])
                    .into_iter()
                    .flatten()
            };
            // The contact with one edge, and round the face with the other.
            let first = tips(i, SeamKind::Tangent)
                .find(|&u| matches!(end_seam(paths, u).sides[0].generator, Edge(_)));
            let Some(u) = first else { continue };
            let [a, face] = end_seam(paths, u).sides;
            let mut found = near.iter().flat_map(|&j| tips(j, SeamKind::Tangent)).filter(|&v| {
                let [f, b] = end_seam(paths, v).sides.map(|h| h.generator);
                f == face.generator && matches!(b, Edge(_)) && b != a.generator
            });
            let (Some(v), None) = (found.next(), found.next()) else { continue };
            drop(found);
            let b = end_seam(paths, v).sides[1];
            let mut found = near.iter().flat_map(|&j| tips(j, Crossing)).filter(|&w| {
                end_seam(paths, w).sides.map(|h| h.generator) == [a.generator, b.generator]
            });
            let (Some(w), None) = (found.next(), found.next()) else { continue };
            drop(found);
            let Some((corner, link)) = self.corner_path(paths, [u, v, w], reach) else { continue };
            let arc = EndUse::at(2 * paths.len(), 0);
            let mut vertices = net.vertices.clone();
            vertices.push((corner, vec![u, v, arc]));
            paths.push(link);
            // The far end has to be the corner that `swallowtails` closes.
            let tail = [w, w.other()]
                .into_iter()
                .flat_map(|w| [arc.opposite(), arc.opposite().other()].map(|x| [x, w]))
                .find_map(|uses| self.swallowtail(paths, uses, reach));
            match Network::assemble(paths, vertices) {
                Ok(next) if tail.is_some() => net = next,
                _ => {
                    paths.pop();
                }
            }
        }
        net
    }

    fn corner_path(
        &self,
        paths: &[Vec<Seam>],
        [u, v, w]: [EndUse; 3],
        reach: f64,
    ) -> Option<(Junction, Vec<Seam>)> {
        let [x, y, toward] = [u, v, w].map(|u| end_seam(paths, u));
        let sides = [y.sides[1], x.sides[0]];
        let start = Seam { kind: Boundary, sides, ..x };
        let corner = self.junction(&[x, y, start], reach)?;
        let sides = [corner.sectors[2], corner.sectors[0]];
        let at = |p| self.untrimmed_boundary(sides, p).ok()?;
        let a = Seam { point: corner.point, ..at(corner.point)? };
        // The crossing ends beside the path. Go a part of the way to it.
        let along = dot(sub(toward.point, a.point), a.tangent);
        if along.abs() < 16. * self.source_threshold() || along.abs() > reach {
            return None;
        }
        let b = at(add(a.point, scale(a.tangent, 0.25 * along)))?;
        let tangent = normalised(sub(b.point, a.point))?;
        let mid = at(scale(add(a.point, b.point), 0.5))?;
        if ![mid, b].iter().all(|s| self.clear_above(s)) {
            return None;
        }
        Some((corner, [a, mid, b].map(|s| Seam { tangent, ..s }).to_vec()))
    }

    // Whether nothing of the motion reaches further over a point than the
    // source is known to.
    pub(super) fn clear_above(&self, s: &Seam) -> bool {
        let e = self.source_threshold();
        let Some(d) = normalised(add(s.sides[0].normal, s.sides[1].normal)) else {
            return false;
        };
        let source = self.located();
        [256., 64., 16.].into_iter().any(|k| {
            let centre = add(s.point, scale(d, k * e));
            crate::swept::member::Depth::default().clears(
                source,
                self.path,
                self.span,
                centre,
                (k - 2.) * e,
                s.sides[0].args[2],
            )
        })
    }

    pub(super) fn swallowtails(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        for (i, near) in neighbours(paths, reach).iter().enumerate() {
            let free = |net: &Network, i: usize| net.ends[i / 2][i % 2].is_none();
            if paths[i / 2][0].kind != Boundary || !free(&net, i) {
                continue;
            }
            let crossings = near.iter().flat_map(|&j| [EndUse::at(j, 0), EndUse::at(j, 1)]);
            let crossings = crossings
                .filter(|v| free(&net, v.end()) && paths[v.arc][0].kind == Crossing)
                .collect::<Vec<_>>();
            let mut choices = [0, 1].into_iter().flat_map(|side| {
                let u = EndUse::at(i, side);
                let a = end_seam(paths, u);
                let turned = [a.sides[1].generator, a.sides[0].generator];
                let paths = &*paths;
                crossings
                    .iter()
                    .filter(move |&&v| end_seam(paths, v).sides.map(|h| h.generator) == turned)
                    .filter_map(move |&v| Some((u, v, self.swallowtail(paths, [u, v], reach)?)))
            });
            let Some((u, v, tail)) = choices.next() else {
                continue;
            };
            if choices.next().is_some() {
                continue;
            }
            drop(choices);
            // The third arc may be traced already, when it is long enough.
            let traced = self.third_traced(paths, &tail.corner, crossings.iter().copied());
            let count = paths.len();
            let arc = traced.unwrap_or_else(|| EndUse::at(2 * count, 0));
            let mut vertices = net.vertices.clone();
            if traced.is_none() && tail.point {
                // The two visits are one point, and the two traces meet in it.
                let mut corner = tail.corner;
                corner.sectors.truncate(2);
                vertices.push((corner, vec![u, v]));
            } else if traced.is_some() {
                vertices.push((tail.corner, vec![u, v, arc]));
            } else {
                vertices.push((tail.corner, vec![u, v, arc]));
                let Some((link, pinch)) = tail.link else { continue };
                vertices.push((pinch, vec![arc.opposite()]));
                paths.push(link);
            }
            if let Ok(next) = Network::assemble(paths, vertices) {
                net = next;
                paths[v.arc] = tail.crossing;
            } else {
                paths.truncate(count);
            }
        }
        net
    }

    /// Of some loose ends the one that is there already of the third arc of a
    /// corner, between its last sector and its first.
    pub(super) fn third_traced(
        &self,
        paths: &[Vec<Seam>],
        corner: &Junction,
        mut ends: impl Iterator<Item = EndUse>,
    ) -> Option<EndUse> {
        let own = [2, 0].map(|k| corner.sectors[k]);
        let gap = lag(own[0].args[2], own[1].args[2]).abs();
        ends.find(|&w| {
            let s = end_seam(paths, w);
            norm(sub(s.point, corner.point)) < self.source_threshold()
                && s.sides.iter().zip(own).all(|(h, k)| {
                    h.generator == k.generator && lag(h.args[2], k.args[2]).abs() < 0.1 * gap
                })
        })
    }

    fn swallowtail(&self, paths: &[Vec<Seam>], [u, v]: [EndUse; 2], reach: f64) -> Option<Tail> {
        let [a, b] = [u, v].map(|u| end_seam(paths, u));
        let [Edge(_), Edge(_)] = a.sides.map(|h| h.generator) else {
            return None;
        };
        let own = a.sides[0];
        let span = self.span[1] - self.span[0];
        let apart = |h: &Hit| lag(h.args[2], own.args[2]).abs() > 1e-7 * span;
        // The visits of the edge the vertex passes under, nearest first.
        let dir = normalised(add(a.sides[0].normal, a.sides[1].normal))?;
        let mut covers = self.events(a.point, dir).ok()?;
        covers.retain(|h| {
            h.generator == own.generator
                && dot(h.normal, own.normal) > 0.9
                && h.distance.abs() < reach
                && lag(h.args[2], own.args[2]).abs() < 0.01 * span
                && apart(h)
        });
        covers.sort_by(|a, b| a.distance.abs().total_cmp(&b.distance.abs()));
        let corner = covers.into_iter().chain([b.sides[1]]).find_map(|cover| {
            // The other edge meets it at the vertex too, whose place is known.
            let b = Seam { sides: [a.sides[1], cover], point: a.point, ..b };
            let c = Seam { sides: [cover, own], ..b };
            self.junction(&[a, b, c], reach).filter(|j| apart(&j.sectors[2]))
        })?;
        // The vertex path has to end there as it is traced.
        let shift = sub(corner.point, a.point);
        let ahead = dot(shift, a.tangent) * if u.last { 1. } else { -1. };
        if norm(shift) > self.source_threshold() && ahead.abs() < 0.98 * norm(shift) {
            return None;
        }
        let mut crossing = multi_visit::towards(paths, v);
        let last = Seam { point: corner.point, sides: [corner.sectors[1], corner.sectors[2]], ..b };
        crossing.extend(self.thread(*crossing.last()?, last)?);
        let crossing = multi_visit::restore(crossing, v)?;
        let sides = [corner.sectors[2], corner.sectors[0]];
        let link = self.trace_pinch(sides, corner.point, 8. * reach);
        let start = Seam { kind: Crossing, sides, point: corner.point, ..b };
        let point = link.is_none()
            && self.pinch(start, 8. * reach).is_some_and(|end| {
                norm(sub(end.point, corner.point)) < self.shortest_pinch(true)
            });
        Some(Tail { corner, link, point, crossing })
    }

    // Follow the crossing of two moving edges between two of its stations
    // in the edges' own parameters and times. A section in space loses the
    // point where the two sheets are nearly tangent. The difference of the
    // two positions keeps its rank there.
    fn thread(&self, from: Seam, to: Seam) -> Option<Vec<Seam>> {
        const STEPS: usize = 8;
        let sheet = |h: Hit, u: f64, t: f64| {
            let Edge(i) = h.generator else { return None };
            let EdgeCurve::Curve(c) = &self.tool.edge(self.edges[i]).curve else {
                return None;
            };
            let (p, d) = c.d1(u);
            let m = self.pose(t)?;
            Some((m.point(p), m.vector(d), m.vector(Twist::body(m).velocity(p))))
        };
        let args = |s: Seam| {
            let [a, b] = s.sides.map(|h| h.args);
            [a[0], a[2], b[0], b[2]]
        };
        let (x0, x1) = (args(from), args(to));
        // Weigh each unknown by how far it moves its point.
        let mut size = [0.; 4];
        for k in 0..2 {
            let (_, d, w) = sheet(from.sides[k], x0[2 * k], x0[2 * k + 1])?;
            (size[2 * k], size[2 * k + 1]) = (norm(d), norm(w));
        }
        let chord: [f64; 4] = std::array::from_fn(|k| (x1[k] - x0[k]) * size[k]);
        let length = chord.iter().map(|x| x * x).sum::<f64>().sqrt();
        if !(length > 0.) {
            return None;
        }
        let mut out = vec![from];
        for step in 1..STEPS {
            let f = step as f64 / STEPS as f64;
            let start: [f64; 4] = std::array::from_fn(|k| x0[k] + (x1[k] - x0[k]) * f);
            let mut x = start;
            let mut done = None;
            for _ in 0..12 {
                let [a, b] = [0, 1].map(|k| sheet(from.sides[k], x[2 * k], x[2 * k + 1]));
                let ((p, da, wa), (q, db, wb)) = (a?, b?);
                let gap = sub(p, q);
                let mut rows = Vec::with_capacity(16);
                for k in 0..3 {
                    let row = [da[k], wa[k], -db[k], -wb[k]];
                    rows.extend(row.iter().zip(size).map(|(r, s)| r / s));
                }
                rows.extend(chord.iter().map(|c| c / length));
                let along = (0..4).map(|k| (x[k] - start[k]) * size[k] * chord[k] / length).sum();
                let rhs = [gap[0], gap[1], gap[2], along];
                if norm(gap) < self.tol {
                    done = Some((scale(add(p, q), 0.5), [da, db], [wa, wb]));
                    break;
                }
                let (d, rank) = min_norm_solve(&Mat::from_vec(4, 4, rows), &rhs, 1e-12);
                if rank != 4 {
                    return None;
                }
                for k in 0..4 {
                    x[k] -= d[k] / size[k];
                }
            }
            let (point, d, w) = done?;
            let last = *out.last()?;
            let mut sides = last.sides;
            for k in 0..2 {
                let Edge(i) = sides[k].generator else { return None };
                let range = self.tool.edge(self.edges[i]).t;
                let n = normalised(cross(d[k], w[k]))?;
                if !(range[0]..=range[1]).contains(&x[2 * k]) {
                    return None;
                }
                sides[k] = Hit {
                    point,
                    args: [x[2 * k], 0., x[2 * k + 1]],
                    normal: scale(n, dot(n, sides[k].normal).signum()),
                    distance: 0.,
                    ..sides[k]
                };
            }
            // One smooth stretch, in order and exposed.
            let axis = normalised(sub(point, last.point))?;
            let q = Seam { point, sides, tangent: axis, ..from };
            if dot(sides[0].normal, last.sides[0].normal) < 0.97
                || dot(sides[1].normal, last.sides[1].normal) < 0.97
                || (step > 1 && dot(axis, last.tangent) < 0.5)
                || self.visible_crossing(q, axis, None).ok().flatten().is_none()
            {
                return None;
            }
            out.push(q);
        }
        out.push(to);
        out.remove(0);
        Some(out)
    }
}

struct Tail {
    corner: Junction,
    /// The edge's crossing with itself, from the corner to its pinch.
    link: Option<(Vec<Seam>, Junction)>,
    /// Whether that crossing is too short to be an arc.
    point: bool,
    /// The other crossing, brought to the corner.
    crossing: Vec<Seam>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build::{prism, Profile, ProfileEdge};
    use crate::geom::Frame;

    // A plate with an arc of radius R, whose lowest point is the origin,
    // and a line that meets it at (-h, y) a little before that point. The
    // plate moves by (V s, 0, Q s²), s = t - 1/2.
    const R: f64 = 2.5;
    const V: f64 = 5.;
    const Q: f64 = 5.;
    // The slope of the other edge, a little past the arc's own.
    const KINK: f64 = 0.016;
    const TURN: f64 = 0.006;

    fn plate() -> (crate::topo::Brep, Trajectory) {
        let (h, y) = (R * TURN.sin(), R * (1. - TURN.cos()));
        let line = |a: [f64; 2], b: [f64; 2]| ProfileEdge::Line {
            a: [a[0], a[1], 0.],
            b: [b[0], b[1], 0.],
        };
        let arc = ProfileEdge::Arc {
            frame: Frame { o: [0., R, 0.], x: [0., -1., 0.], y: [1., 0., 0.], z: [0., 0., 1.] },
            r: R,
            span: Some([-TURN, std::f64::consts::FRAC_PI_2]),
        };
        let far = [-2., y + KINK * (2. - h)];
        let edges = vec![arc, line([R, R], [-2., R]), line([-2., R], far), line(far, [-h, y])];
        let profile =
            Profile { origin: [0.; 3], normal: [0., 0., 1.], loops: vec![edges], names: vec![] };
        let tool = prism(&profile, -1., 0.).unwrap();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [0., 1., 2., 3.].map(|k| {
                [V * (k / 3. - 0.5), 0., Q * (0.25 - if k % 3. == 0. { 0. } else { 1. / 3. })]
            }),
            [0.; 3],
        )
        .unwrap();
        (tool, path)
    }

    fn witness(env: &Envelope, path: &Trajectory, p: V, i: usize, time: f64) -> Hit {
        let m = path.at(time).unwrap();
        let e = env.tool.edge(env.edges[i]);
        let u = boundary::nearest(e, m.inverse().point(p)).unwrap().0;
        let EdgeCurve::Curve(c) = &e.curve else { unreachable!() };
        let n = cross(c.d1(u).1, [V, 0., 2. * Q * (time - 0.5)]);
        Hit {
            generator: Edge(i),
            args: [u, 0., time],
            point: p,
            normal: scale(unit(n), -n[1].signum()),
            distance: 0.,
        }
    }

    // The arc meets itself where two of its points are a chord apart in
    // x, at opposite s. The corner runs under it at s = h/V, x = 0.
    #[test]
    fn a_vertex_runs_under_a_second_visit_of_its_edge() {
        let (tool, path) = plate();
        let (h, y) = (R * TURN.sin(), R * (1. - TURN.cos()));
        let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
        let find = |p: [f64; 2]| {
            let at = |e: &crate::topo::Edge| {
                let EdgeCurve::Curve(c) = &e.curve else { return false };
                let q = c.point(0.5 * (e.t[0] + e.t[1]));
                norm(sub(q, [p[0], p[1], 0.])) < 1e-9
            };
            env.edges.iter().position(|&e| at(tool.edge(e))).unwrap()
        };
        let far = [-2., y + KINK * (2. - h)];
        let mid: f64 = 0.5 * (std::f64::consts::FRAC_PI_2 - TURN);
        let own = find([R * mid.sin(), R * (1. - mid.cos())]);
        let other = find([0.5 * (far[0] - h), 0.5 * (far[1] + y)]);
        let s = h / V;
        let hit = |p: V, i: usize, time: f64| witness(&env, &path, p, i, time);
        // The corner's path, traced to a little short of the arc's cover.
        let vertex = [2., 1.5, 1.05].map(|k| {
            let p = [V * s * k - h, y, Q * s * s * k * k];
            let sides = [own, other].map(|i| hit(p, i, 0.5 + s * k));
            env.boundary(sides, p).unwrap().unwrap()
        });
        // The line meets the arc's second visit at equal height, so at
        // opposite times, a distance d from the corner on the line.
        let meet = |d: f64| {
            let sine = (1. - (1. - (y + KINK * d) / R).powi(2)).sqrt();
            let time = (h + d + R * sine) / (2. * V);
            ([V * time - h - d, y + KINK * d, Q * time * time], time)
        };
        let crossing = [3e-2, 5e-3, 5e-4].map(|d| {
            let (p, time) = meet(d);
            env.intersect([hit(p, other, 0.5 + time), hit(p, own, 0.5 - time)], p)
                .unwrap()
                .unwrap()
        });
        for flip in [false, true] {
            let mut paths = vec![vertex.to_vec(), crossing.to_vec()];
            for q in &mut paths {
                if (dot(sub(q[2].point, q[0].point), q[0].tangent) < 0.) != flip {
                    q.reverse();
                }
            }
            let net = Network::assemble(&paths, vec![]).unwrap();
            let net = env.swallowtails(&mut paths, net, 1.3e-3);
            assert_eq!((paths.len(), net.vertices.len()), (3, 2));
            let corner = [0., y, Q * s * s];
            for (end, count) in [(corner, 3), ([0.; 3], 1)] {
                let v = net.vertices.iter().find(|(j, _)| norm(sub(j.point, end)) < 1e-9);
                assert_eq!(v.unwrap().1.len(), count);
            }
            net.clipped(&paths).unwrap();
            // Every added station of the crossing is where the line and
            // the arc meet, and the arc's own meet a chord apart.
            assert!(paths[1].len() > crossing.len());
            for q in &paths[1] {
                let line = q.sides.iter().find(|h| h.generator == Edge(other)).unwrap();
                let d = V * (line.args[2] - 0.5) - h - q.point[0];
                assert!(norm(sub(meet(d).0, q.point)) < 1e-9);
            }
            for q in &paths[2] {
                let [a, b] = q.sides.map(|h| h.args);
                assert!((a[2] + b[2] - 1.).abs() < 1e-7 && q.point[0].abs() < 1e-7);
            }
        }
    }

    // A trace of the arc's crossing with itself can stop closer to its
    // pinch than one more station needs. The pinch then takes its end.
    #[test]
    fn a_trace_that_stops_at_its_pinch_ends_there() {
        let (tool, path) = plate();
        let env = Envelope::new(&tool, &path, [0., 1.], 12).unwrap();
        let mid: f64 = 0.5 * (std::f64::consts::FRAC_PI_2 - TURN);
        let own = env.edges.iter().position(|&e| {
            let EdgeCurve::Curve(c) = &tool.edge(e).curve else { return false };
            let q = c.point(mid);
            norm(sub(q, [R * mid.sin(), R * (1. - mid.cos()), 0.])) < 1e-9
        });
        let trace = [0.0055, 0.004, 0.0002].map(|turn: f64| {
            let s = R * turn.sin() / V;
            let p = [0., R * (1. - turn.cos()), Q * s * s];
            let sides = [s, -s].map(|s| witness(&env, &path, p, own.unwrap(), 0.5 + s));
            env.intersect(sides, p).unwrap().unwrap()
        });
        for last in [true, false] {
            let mut q = trace.to_vec();
            if !last {
                q.reverse();
            }
            let sign = dot(sub(q[2].point, q[0].point), q[1].tangent).signum();
            for s in &mut q {
                s.tangent = scale(s.tangent, sign);
            }
            let mut paths = vec![q];
            let far = EndUse { arc: 0, last: !last, side: 0 };
            let sectors = vec![end_seam(&paths, far).sides[0]];
            let start = Junction { point: trace[0].point, sectors, gap: 0. };
            let net = Network::assemble(&paths, vec![(start, vec![far])]).unwrap();
            let net = env.finish_pinches(&mut paths, net);
            assert_eq!(net.vertices.len(), 2);
            let end = if last { paths[0].last() } else { paths[0].first() };
            assert!(norm(end.unwrap().point) < 1e-9);
            assert_eq!(paths[0].len(), 3);
        }
    }
}
