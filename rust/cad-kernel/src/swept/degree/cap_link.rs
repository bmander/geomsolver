//! A receding triangular source patch between two exposed edge walls.
//! Each wall runs from a material rim to an independent intersection
//! with the cap across the base. See lean/CapLink.lean.
use super::*;
use Generator::Edge;

type Star = (Junction, Vec<EndUse>);

struct Link {
    stars: [Star; 4],
    added: [Vec<Seam>; 3],
    extensions: Vec<(EndUse, Vec<Seam>)>,
}

fn cap(g: Generator) -> Option<usize> {
    match g {
        End(i) | Start(i) => Some(i),
        _ => None,
    }
}

// Starting at a side's outer endpoint, follow the cap edges around
// that vertex to the cap across the triangle. The same walk at the
// tip connects the two incident faces. Reject ambiguous choices.
fn chain(
    paths: &[Vec<Seam>],
    free: &[EndUse],
    mut g: Generator,
    target: Generator,
    p: V,
    reach: f64,
) -> Option<Vec<EndUse>> {
    let mut uses = Vec::new();
    while g != target {
        let mut choices = free.iter().copied().filter(|&u| {
            let s = end_seam(paths, u);
            s.sides[0].generator == g
                && cap(s.sides[1].generator).is_some()
                && norm(sub(p, s.point)) < reach
                && !uses.iter().any(|v: &EndUse| v.arc == u.arc)
                && dot(sub(p, s.point), outward(s, u)) > 0.98 * norm(sub(p, s.point))
        });
        let u = choices.next()?;
        if choices.next().is_some() {
            return None;
        }
        g = end_seam(paths, u).sides[1].generator;
        uses.push(u);
    }
    Some(uses)
}

fn advance(old: f64, new: f64, cap: f64) -> bool {
    (new - old) * (new - cap) > 0. && (old - cap) * (new - cap) >= 0.
}

impl Envelope<'_> {
    // Parameterize the transverse intersections by chord sections.
    // Time can have zero derivative where the cap meets a tangent
    // neighbour. It must move strictly away from cap time inside.
    fn cap_spoke(&self, first: Seam, last: Seam, t: f64) -> Option<Vec<Seam>> {
        let chord = sub(last.point, first.point);
        let axis = normalised(chord)?;
        let mut arm = vec![first];
        let mut time = t;
        for i in 1..=16 {
            let f = i as f64 / 16.;
            let p = add(first.point, scale(chord, f));
            let mut h = first.sides;
            for (s, y) in h.iter_mut().zip(last.sides) {
                s.args = add(s.args, scale(sub(y.args, s.args), f));
                s.point = p;
            }
            let q = if i == 16 {
                last
            } else if first.kind == Boundary {
                self.untrimmed_boundary(h, p).ok()??
            } else {
                let n = normalised(cross(h[0].normal, h[1].normal))?;
                self.untrimmed_crossing(h, p, scale(axis, dot(n, axis).signum()))?
            };
            let [x, y] = q.sides;
            if !advance(time, x.args[2], t) || norm(sub(x.point, y.point)) > self.source_threshold()
            {
                return None;
            }
            time = x.args[2];
            if first.kind == Boundary {
                for hit in [x, y] {
                    let Edge(j) = hit.generator else { return None };
                    let m = self.pose(hit.args[2])?;
                    let [l, r] = self.edge_flow(
                        j,
                        hit.args[0],
                        Twist::body(m),
                        m.inverse().point(hit.point),
                    )?;
                    if !(l * r < 0.) {
                        return None;
                    }
                }
            } else {
                let Edge(j) = x.generator else { return None };
                let EdgeCurve::Curve(c) = &self.tool.edge(self.edges[j]).curve else {
                    return None;
                };
                let (r, du) = c.d1(x.args[0]);
                let m = self.pose(time)?;
                let speed = dot(m.velocity(r), y.normal);
                let along = dot(m.vector(du), y.normal);
                let step = x.args[0] - arm.last()?.sides[0].args[0];
                let total = last.sides[0].args[0] - first.sides[0].args[0];
                if !(speed * (t - time) > 0. && along * step > 0. && step * total > 0.) {
                    return None;
                }
            }
            arm.push(q);
        }
        ordered(&mut arm, 8. * self.source_threshold())?;
        Some(arm)
    }

    fn triangle_link(
        &self,
        paths: &[Vec<Seam>],
        free: &[EndUse],
        rims: [EndUse; 2],
        reach: f64,
    ) -> Option<Link> {
        let seam = |u| end_seam(paths, u);
        let [a, b] = rims.map(seam);
        let [Edge(i), Edge(j)] = [a, b].map(|s| s.sides[0].generator) else {
            return None;
        };
        let [l, r] = [i, j].map(|k| self.edges[k]);
        let [x, y] = [l, r].map(|id| self.tool.edge(id));
        let &v = x.v.iter().find(|v| y.v.contains(v))?;
        let [g, h] = [a, b].map(|s| s.sides[1].generator);
        let t = a.sides[1].args[2];
        let m = self.pose(t)?;
        let tip = m.point(self.tool.vertex(v).p);
        let [p, q] = [x, y].map(|e| m.point(self.tool.vertex(e.v[usize::from(e.v[0] == v)]).p));
        for (u, start, finish) in [(rims[0], tip, p), (rims[1], tip, q)] {
            for (z, target) in [(u, start), (u.opposite(), finish)] {
                let s = seam(z);
                let d = sub(target, s.point);
                if norm(d) > reach || dot(d, outward(s, z)) <= 0.98 * norm(d) {
                    return None;
                }
            }
        }
        let face = self.tool.edge_uses(l).iter().find_map(|c| {
            let k = c.face.index();
            (k != cap(g)? && k != cap(h)? && self.material_coedge(r, k).is_some()).then_some(k)
        })?;
        let [ring] = &self.tool.faces()[face].loops[..] else {
            return None;
        };
        if ring.len() != 3 {
            return None;
        }
        let id = ring.iter().find(|c| c.edge != l && c.edge != r)?.edge;
        let k = self
            .tool
            .edge_uses(id)
            .iter()
            .find(|c| c.face.index() != face)?
            .face
            .index();
        let z = if matches!(g, End(_)) {
            End(k)
        } else {
            Start(k)
        };
        let mut apex = chain(paths, free, g, h, tip, reach)?;
        if apex.is_empty() {
            return None;
        }
        apex.insert(0, rims[0]);
        apex.push(rims[1].other());
        let side = |u: EndUse, from, at| {
            let mut fan = chain(paths, free, from, z, at, reach)?;
            if fan.is_empty() {
                return None;
            }
            fan.insert(0, u.opposite());
            Some(fan)
        };
        let left = side(rims[0], g, p)?;
        let right = side(rims[1], h, q)?;
        let n = paths.len();
        let [spine, first, second] = [0, 1, 2].map(|d| EndUse::at(2 * (n + d), 0));
        let corner = |mut fan: Vec<EndUse>, extra: EndUse, kind, point| {
            let mut ss: Vec<_> = fan.iter().copied().map(seam).collect();
            ss.push(link(ss.last()?.sides[1], ss[0].sides[0], kind));
            let j = self.junction(&ss, reach)?;
            if norm(sub(j.point, point)) > self.source_threshold() {
                return None;
            }
            fan.push(extra);
            Some((j, fan))
        };
        let top = corner(apex, spine, Boundary, tip)?;
        let left = corner(left, first.other(), Crossing, p)?;
        let right = corner(right, second.other(), Crossing, q)?;
        // The last side of the tip fan runs from wall W to wall U.
        // Solve their common vertex orbit against the independent
        // cap C once. All three new curves use these very same lifts.
        let edge = |s: &Star| s.0.sectors[0];
        let end = |s: &Star| s.0.sectors.last().copied();
        let (u, w, c) = (edge(&top), end(&top)?, end(&left)?);
        let triple = self.junction(
            &[
                link(u, w, Boundary),
                link(w, c, Crossing),
                link(c, u, Crossing),
            ],
            reach,
        )?;
        let [d, e, f] = triple.sectors[..] else {
            return None;
        };
        let added = [
            self.cap_spoke(link(w, u, Boundary), link(e, d, Boundary), t)?,
            self.cap_spoke(link(edge(&left), c, Crossing), link(d, f, Crossing), t)?,
            self.cap_spoke(
                link(edge(&right), end(&right)?, Crossing),
                link(e, f, Crossing),
                t,
            )?,
        ];
        let mut extensions: Vec<(EndUse, Vec<Seam>)> = Vec::new();
        for (j, fan) in [&top, &left, &right] {
            for (k, &u) in fan[..fan.len() - 1].iter().enumerate() {
                let s = seam(u);
                if extensions.iter().any(|(v, _)| v.end() == u.end()) {
                    return None;
                }
                let mut arm = vec![s];
                for i in 1..=4 {
                    let p = add(s.point, scale(sub(j.point, s.point), i as f64 / 4.));
                    arm.push(if i == 4 {
                        Seam {
                            point: j.point,
                            sides: [j.sectors[k], j.sectors[k + 1]],
                            ..s
                        }
                    } else {
                        self.untrimmed_boundary(s.sides, p).ok()??
                    });
                }
                ordered(&mut arm, self.tol)?;
                arm.remove(0);
                extensions.push((u, arm));
            }
        }
        let center = (
            triple,
            vec![
                spine.opposite().other(),
                second.opposite(),
                first.opposite().other(),
            ],
        );
        Some(Link {
            stars: [top, left, right, center],
            added,
            extensions,
        })
    }

    pub(super) fn link_caps(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let mut free = vec![];
        let mut rims = vec![];
        for (i, ends) in net.ends.iter().enumerate() {
            for (j, v) in ends.iter().enumerate() {
                if v.is_some() {
                    continue;
                }
                for side in 0..2 {
                    let u = EndUse::at(2 * i + j, side);
                    let s = end_seam(paths, u);
                    if s.kind != Boundary || cap(s.sides[1].generator).is_none() {
                        continue;
                    }
                    free.push(u);
                    if matches!(s.sides[0].generator, Edge(_)) && ends == &[None, None] {
                        rims.push(u);
                    }
                }
            }
        }
        let mut count = vec![0; 2 * paths.len()];
        let mut links = vec![];
        for &a in &rims {
            for &b in &rims {
                let [x, y] = [a, b].map(|u| end_seam(paths, u).sides);
                if x[0].generator >= y[0].generator
                    || x[1].args[2] != y[1].args[2]
                    || norm(sub(x[0].point, y[0].point)) > 2. * reach
                {
                    continue;
                }
                if let Some(q) = self.triangle_link(paths, &free, [a, b], reach) {
                    for (u, _) in &q.extensions {
                        count[u.end()] += 1;
                    }
                    links.push(q);
                }
            }
        }
        for mut q in links {
            if q.extensions.iter().any(|(u, _)| count[u.end()] != 1) {
                continue;
            }
            let samples = q
                .added
                .iter()
                .flat_map(|p| &p[1..p.len() - 1])
                .chain(q.extensions.iter().flat_map(|(_, p)| &p[..p.len() - 1]))
                .copied()
                .collect::<Vec<_>>();
            if !crate::util::par::map_in_order(&samples, |&s| self.cap_exposed(s))
                .into_iter()
                .all(|b| b)
            {
                continue;
            }
            let mut vertices = net.vertices.clone();
            vertices.extend(q.stars);
            paths.extend(q.added);
            if let Ok(next) = Network::assemble(paths, vertices) {
                for (u, arm) in &mut q.extensions {
                    interior::extend_path(paths, *u, arm);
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
    use crate::build::{prism, Profile, ProfileEdge};

    #[test]
    fn translated_notch_has_the_same_cut_in_both_directions() {
        // Extrude the complement of a notch between y = -x and y = 0.
        // Move by (0,-s,-s), where s is distance in time from the cap.
        // The top lip (x,0,1) meets the stationary bank at s=x.
        let pts = [
            [-1., -2.],
            [1., -2.],
            [1., -1.],
            [0., 0.],
            [1., 0.],
            [1., 1.],
            [-1., 1.],
        ]
        .map(|[x, y]| [x, y, 0.]);
        let edges = (0..pts.len())
            .map(|i| ProfileEdge::Line {
                a: pts[i],
                b: pts[(i + 1) % pts.len()],
            })
            .collect();
        let tool = prism(
            &Profile {
                origin: [0.; 3],
                normal: [0., 0., 1.],
                loops: vec![edges],
                names: vec![],
            },
            0.,
            1.,
        )
        .unwrap();
        let id = tool
            .edges()
            .iter()
            .position(|e| {
                e.v.iter().all(|v| {
                    let [_, y, z] = tool.vertex(*v).point();
                    y == 0. && z == 1.
                })
            })
            .unwrap();
        let j = tool
            .faces()
            .iter()
            .position(|f| {
                let p = [0.5, -0.5, 0.5];
                norm(sub(f.surface.point(f.surface.inverse(p)), p)) < 1e-9
            })
            .unwrap();
        for reverse in [false, true] {
            let time = |s: f64| if reverse { s } else { 1. - s };
            let path = Trajectory::bezier_tumble(
                [0.; 3],
                [0., 1. / 3., 2. / 3., 1.].map(|t| [0., -time(t), -time(t)]),
                [0.; 3],
            )
            .unwrap();
            let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
            let station = |x: f64| {
                let r = [x, 0., 1.];
                let u = boundary::nearest(tool.edge(env.edges[id]), r).unwrap().0;
                let a = env
                    .rim_witness(id, u, time(x), env.pose(time(x)).unwrap(), r)
                    .unwrap();
                let [u, v] = tool.faces()[j].surface.inverse(a.point);
                let b = Hit {
                    generator: if reverse { Start(j) } else { End(j) },
                    normal: unit([1., 1., 0.]),
                    args: [u, v, time(0.)],
                    ..a
                };
                link(a, b, Crossing)
            };
            let arc = env.cap_spoke(station(0.), station(0.5), time(0.)).unwrap();
            for q in arc {
                let [x, y, z] = q.point;
                assert!(
                    (x + y).abs() + (x + z - 1.).abs() + (q.sides[0].args[2] - time(x)).abs()
                        < 1e-9
                );
            }
            assert!(env.cap_spoke(station(0.5), station(0.), time(0.)).is_none());
        }
    }
}
