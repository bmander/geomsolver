//! A crossing which passes a smooth split and then collapses on
//! the orbit of a vertex. See lean/OrbitBridge.md.
use super::*;
use Generator::Edge;
use SeamKind::{Boundary, Crossing};

#[derive(Clone, Copy)]
struct Rail {
    edge: usize,
    // Prefer the trim on the shared face at shallow incidence.
    face: Option<usize>,
}

struct Bridge {
    ends: [EndUse; 4],
    joints: [Junction; 2],
    arc: Vec<Seam>,
    // Number of stations to retract followed by the replacement.
    changes: Vec<(usize, Vec<Seam>)>,
}

fn crossing(a: Hit, b: Hit) -> Seam {
    Seam {
        kind: Crossing,
        sides: [a, b],
        point: a.point,
        tangent: cross(a.normal, b.normal),
    }
}

fn visit_order(q: Seam) -> f64 {
    q.sides[1].args[2] - q.sides[0].args[2]
}

impl Envelope<'_> {
    fn rail_point(&self, r: Rail, u: f64) -> Option<(V, V)> {
        let id = self.edges[r.edge];
        let e = self.tool.edge(id);
        if !(e.t[0]..=e.t[1]).contains(&u) {
            return None;
        }
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let (p, d) = c.d1(u);
        let Some(j) = r.face else { return Some((p, d)) };
        let pc = &self.material_coedge(id, j)?.pcurve;
        let surf = &self.tool.faces()[j].surface;
        let uv = pc.at(u, e, surf, self.tool.vertices());
        let [a, b] = pc.derivative(u, e, surf, self.tool.vertices());
        let (x, du, dv) = surf.d1(uv);
        let dx = add(scale(du, a), scale(dv, b));
        // This is an independent crossing. Never borrow the larger
        // source uncertainty allowance to reconcile the two walls.
        (norm(sub(x, p)) < crate::geom::tolerance(self.size) && dot(unit(dx), unit(d)) > 0.999999)
            .then_some((x, dx))
    }

    // Hold u fixed. The other three variables are the two motion
    // times and the second edge parameter. Subtracting the two
    // velocities exposes the vanishing column near equal time.
    pub(super) fn edge_section(&self, edges: [usize; 2], u: f64, seed: V) -> Option<Seam> {
        self.rail_crossing(edges.map(|edge| Rail { edge, face: None }), u, seed)
    }

    fn rail_crossing(&self, [l, r]: [Rail; 2], u: f64, [mut t, mut v, mut s]: V) -> Option<Seam> {
        let (p, du) = self.rail_point(l, u)?;
        let sign = (s - t).signum();
        for _ in 0..14 {
            if ![s, t]
                .iter()
                .all(|t| (self.span[0]..=self.span[1]).contains(t))
                || (s - t) * sign <= 1e-11 * (self.span[1] - self.span[0])
            {
                return None;
            }
            let (q, dv) = self.rail_point(r, v)?;
            let m = self.pose(t)?;
            let n = self.pose(s)?;
            let a = m.velocity(p);
            let b = n.vector(dv);
            let c = n.velocity(q);
            let normal = cross(b, c);
            let delta = sub(a, c);
            let det = dot(delta, normal);
            let gap = sub(m.point(p), n.point(q));
            if det.abs() <= 1e-7 * norm(delta) * norm(normal) {
                return None;
            }
            if norm(gap) < self.tol * 0.001 {
                let hit = |r: Rail, u, t, point, d: V| {
                    let m = self.pose(t)?;
                    let e = self.tool.edge(self.edges[r.edge]);
                    let mut h =
                        self.rim_witness(r.edge, u, t, m, e.point(u, self.tool.vertices()))?;
                    let axis = normalised(cross(m.vector(d), m.velocity(point)))?;
                    if dot(axis, h.normal).abs() < 0.999999 {
                        return None;
                    }
                    h.normal = scale(axis, dot(axis, h.normal).signum());
                    Some(h)
                };
                let x = hit(l, u, t, p, du)?;
                let y = hit(r, v, s, q, dv)?;
                if norm(sub(x.point, y.point)) > crate::geom::tolerance(self.size) {
                    return None;
                }
                let mut seam = crossing(x, y);
                seam.point = m.point(p);
                return Some(seam);
            }
            let dt = dot(gap, normal) / det;
            let rest = sub(gap, scale(delta, dt));
            t -= dt;
            v += dot(rest, cross(c, delta)) / det;
            s += dot(rest, cross(delta, b)) / det - dt;
        }
        None
    }

    fn orbit_joint(&self, [x, z, y]: [usize; 3], face: usize, seed: f64) -> Option<Junction> {
        let [a, b, c] = [x, z, y].map(|i| self.tool.edge(self.edges[i]));
        let id = *a.v.iter().find(|v| b.v.contains(v) && c.v.contains(v))?;
        let index = |e: &crate::topo::Edge| e.t[usize::from(e.v[0] != id)];
        let contact = |i, u| {
            self.coedge_contact(i, u, seed, face, None, None)
                .ok()
                .flatten()
        };
        let l = contact(x, index(a))?;
        let r = contact(y, index(c))?;
        let t = l.sides[0].args[2];
        let m = self.pose(t)?;
        let p = self.tool.vertex(id).p;
        let point = m.point(p);
        let tol = crate::geom::tolerance(self.size);
        if norm(sub(r.point, point)) > tol
            || (t - r.sides[0].args[2]).abs() * norm(m.velocity(p)) > tol
            || dot(l.sides[0].normal, r.sides[0].normal) < 0.999999
            || self.contact_theta(l.sides[1])? >= 0.
            || self.contact_theta(r.sides[1])? >= 0.
        {
            return None;
        }
        let mut last = r.sides[0];
        last.args[2] = t;
        last.point = m.point(c.point(index(c), self.tool.vertices()));
        let sectors = vec![
            l.sides[0],
            self.rim_witness(z, index(b), t, m, b.point(index(b), self.tool.vertices()))?,
            last,
        ];
        joint(point, sectors, tol)
    }

    // Reconcile the terminal portion of the incoming crossing with
    // the same representation of the second edge. Stop at the first
    // existing station agreeing in space to kernel tolerance.
    fn approach_split(
        &self,
        paths: &[Vec<Seam>],
        u: EndUse,
        rails: [Rail; 2],
        target: Seam,
        reach: f64,
    ) -> Option<(usize, Vec<Seam>)> {
        let path = &paths[u.arc];
        let mut part = vec![target];
        let mut prev = target;
        let sense = visit_order(target);
        for k in 0..path.len().min(32) {
            let mut old = path[if u.last { path.len() - 1 - k } else { k }];
            if u.side == 1 {
                old.sides.swap(0, 1);
            }
            let q = self.rail_crossing(rails, old.sides[0].args[0], params(old))?;
            let shift = norm(sub(old.point, q.point));
            if shift > reach || visit_order(q) * sense <= 0. {
                return None;
            }
            let anchor = shift < crate::geom::tolerance(self.size);
            let q = if anchor { old } else { q };
            let n = if k == 0 { 2 } else { 4 };
            for j in 1..n {
                let f = j as f64 / n as f64;
                let u = prev.sides[0].args[0] * (1. - f) + q.sides[0].args[0] * f;
                let seed = add(scale(params(prev), 1. - f), scale(params(q), f));
                let station = self.rail_crossing(rails, u, seed)?;
                if visit_order(station) * sense <= 0. {
                    return None;
                }
                part.push(station);
            }
            part.push(q);
            if anchor {
                part.reverse();
                direct(&mut part)?;
                if dot(part[0].tangent, old.tangent) * (if u.last { 1. } else { -1. }) < 0.98 {
                    return None;
                }
                part.remove(0);
                return Some((k, part));
            }
            prev = q;
        }
        None
    }

    fn orbit_bridge(&self, paths: &[Vec<Seam>], ends: [EndUse; 4], reach: f64) -> Option<Bridge> {
        let [a, b, c, d] = ends.map(|u| end_seam(paths, u));
        // X-Z-Y at the common vertex and X-W-Y at a split of X.
        let [Edge(x), Edge(z), Edge(w), Edge(y)] =
            [a.sides[0], b.sides[0], d.sides[0], d.sides[1]].map(|h| h.generator)
        else {
            return None;
        };
        let [ex, ey] = [x, y].map(|i| self.tool.edge(self.edges[i]));
        if ex.closed() || ey.closed() {
            return None;
        }
        let mut faces = self.tool.edge_uses(self.edges[x]).iter().filter_map(|co| {
            self.tool
                .edge_uses(self.edges[y])
                .iter()
                .any(|other| co.face == other.face)
                .then_some(co.face.index())
        });
        let face = faces.next()?;
        if faces.next().is_some() {
            return None;
        }
        let orbit = self.orbit_joint(
            [x, z, y],
            face,
            (a.sides[0].args[2] + b.sides[0].args[2]) * 0.5,
        )?;
        let end = crossing(orbit.sectors[0], orbit.sectors[2]);
        let u1 = end.sides[0].args[0];
        let u0 = ex.t[usize::from(u1 == ex.t[0])];
        let vertex = ex.v[usize::from(u1 == ex.t[0])];
        let ew = self.tool.edge(self.edges[w]);
        if !ew.v.contains(&vertex) || ew.closed() {
            return None;
        }
        let v = ew.t[usize::from(ew.v[0] != vertex)];
        let rails = [x, y].map(|edge| Rail {
            edge,
            face: Some(face),
        });
        let start = self.rail_crossing(rails, u0, params(d))?;
        let t = start.sides[0].args[2];
        let mid = self.rim_witness(w, v, t, self.pose(t)?, ew.point(v, self.tool.vertices()))?;
        if dot(mid.normal, start.sides[0].normal) < 0.999999 {
            return None;
        }
        let split = joint(
            start.point,
            vec![start.sides[0], mid, start.sides[1]],
            crate::geom::tolerance(self.size),
        )?;
        for (q, p) in [
            (a, orbit.point),
            (b, orbit.point),
            (c, split.point),
            (d, split.point),
        ] {
            if norm(sub(q.point, p)) > reach {
                return None;
            }
        }
        let dist = norm(sub(start.point, end.point));
        if dist > reach || dist < 16. * self.source_threshold() {
            return None;
        }
        if paths.iter().any(|path| {
            let q=path[0];
            q.kind==Crossing && matches!(q.sides.map(|h| h.generator),[Edge(l),Edge(r)] if (l==x && r==y)||(l==y && r==x))
        }) {return None;}
        let mut arc = vec![start];
        let delta = visit_order(start);
        for k in 1..32 {
            let f = k as f64 / 32.;
            let seed = add(scale(params(start), 1. - f), scale(params(end), f));
            let q = self.rail_crossing(rails, u0 + (u1 - u0) * f, seed)?;
            let [l, r] = q.sides;
            if visit_order(q) * delta <= 0.
                || visit_order(q).abs() >= visit_order(*arc.last()?).abs()
                || dot(l.normal, r.normal) < 0.999999
            {
                return None;
            }
            arc.push(q);
        }
        arc.push(end);
        direct(&mut arc)?;
        for pair in arc.windows(2) {
            let step = norm(sub(pair[1].point, pair[0].point));
            if !(0.25..4.).contains(&(32. * step / dist)) {
                return None;
            }
            let dy = pair[1].sides[1].args[0] - pair[0].sides[1].args[0];
            if dy * (end.sides[1].args[0] - start.sides[1].args[0]) <= 0. {
                return None;
            }
        }
        let mut changes = vec![];
        for (i, u) in ends[..3].iter().copied().enumerate() {
            let j = if i < 2 { &orbit } else { &split };
            let path = &paths[u.arc];
            let mut cut = 0;
            let tip = loop {
                let mut q = path[if u.last { path.len() - 1 - cut } else { cut }];
                if u.side == 1 {
                    q.sides.swap(0, 1);
                }
                let step = dot(q.tangent, sub(j.point, q.point)) * (if u.last { 1. } else { -1. });
                if step > 0. {
                    break q;
                }
                cut += 1;
                if cut >= path.len() - 1 || norm(sub(q.point, j.point)) > reach {
                    return None;
                }
            };
            let k = i % 2;
            let terminal = Seam {
                point: j.point,
                sides: [j.sectors[k], j.sectors[k + 1]],
                ..tip
            };
            changes.push((cut, self.wall_extension(tip, u, terminal, reach)?));
        }
        let terminal = crossing(mid, start.sides[1]);
        changes.push(self.approach_split(
            paths,
            ends[3],
            [
                Rail {
                    edge: w,
                    face: None,
                },
                rails[1],
            ],
            terminal,
            reach,
        )?);
        if dot(changes[3].1.last()?.tangent, arc[0].tangent) < 0.98 {
            return None;
        }
        let samples = arc[1..arc.len() - 1]
            .iter()
            .chain(changes.iter().flat_map(|(_, p)| &p[..p.len() - 1]))
            .copied()
            .collect::<Vec<_>>();
        let exposed = crate::util::par::map_in_order(&samples, |&q| {
            if q.kind == Boundary {
                return self.wall_exposed(q);
            }
            let Some(n) = normalised(add(q.sides[0].normal, q.sides[1].normal)) else {
                return false;
            };
            let h = 4. * self.source_threshold();
            // Near the orbit a fixed inward probe can pass through
            // the other wall of the thin wedge. Keep the full exterior
            // clearance and look for an interior point closer in.
            matches!(self.contains(add(q.point, scale(n, h))), Ok(false))
                && [h, h / 2., h / 4., h / 8.].into_iter().any(|r| {
                    r > crate::geom::tolerance(self.size)
                        && matches!(self.contains(sub(q.point, scale(n, r))), Ok(true))
                })
        });
        if !exposed.into_iter().all(|v| v) {
            return None;
        }
        Some(Bridge {
            ends,
            joints: [split, orbit],
            arc,
            changes,
        })
    }

    pub(super) fn orbit_bridges(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let mut by_edge = std::collections::BTreeMap::new();
        let mut cuts = vec![];
        for (i, ends) in net.ends.iter().enumerate() {
            for (k, v) in ends.iter().enumerate() {
                if v.is_some() {
                    continue;
                }
                for side in 0..2 {
                    let u = EndUse::at(2 * i + k, side);
                    let s = end_seam(paths, u);
                    let [Edge(l), Edge(r)] = s.sides.map(|h| h.generator) else {
                        continue;
                    };
                    if l == r {
                        continue;
                    }
                    if s.kind == Boundary {
                        by_edge.entry(l).or_insert_with(Vec::new).push((r, u));
                    }
                    if s.kind == Crossing {
                        cuts.push((l, r, u));
                    }
                }
            }
        }
        let mut proposals = vec![];
        let mut used = vec![0; paths.len()];
        for (w, y, d) in cuts {
            let near =
                |u| norm(sub(end_seam(paths, d).point, end_seam(paths, u).point)) < 2. * reach;
            for &(x, c) in by_edge.get(&w).into_iter().flatten() {
                if x == y || !near(c) {
                    continue;
                }
                for &(z, a) in by_edge.get(&x).into_iter().flatten() {
                    if z == w || z == y || !near(a) {
                        continue;
                    }
                    for &(other, b) in by_edge.get(&z).into_iter().flatten() {
                        if other != y || !near(b) {
                            continue;
                        }
                        if let Some(p) = self.orbit_bridge(paths, [a, b, c.other(), d], reach) {
                            for u in p.ends {
                                used[u.arc] += 1;
                            }
                            proposals.push(p);
                        }
                    }
                }
            }
        }
        for p in proposals {
            if p.ends.iter().any(|u| used[u.arc] != 1) {
                continue;
            }
            let [a, b, c, d] = p.ends;
            let [split, orbit] = p.joints;
            let e = 2 * paths.len();
            let mut vertices = net.vertices.clone();
            vertices.push((split, vec![c, d, EndUse::at(e, 1)]));
            vertices.push((orbit, vec![a, b, EndUse::at(e + 1, 1)]));
            paths.push(p.arc);
            if let Ok(next) = Network::assemble(paths, vertices) {
                for (u, (cut, mut part)) in p.ends.into_iter().zip(p.changes) {
                    let path = &mut paths[u.arc];
                    if u.last {
                        path.truncate(path.len() - cut);
                    } else {
                        path.drain(..cut);
                    }
                    interior::extend_path(paths, u, &mut part);
                }
                net = next;
            } else {
                paths.pop();
            }
        }
        net
    }
}

fn joint(point: V, sectors: Vec<Hit>, tol: f64) -> Option<Junction> {
    let gap = sectors
        .iter()
        .map(|h| norm(sub(point, h.point)))
        .fold(0., f64::max);
    (gap < tol).then_some(Junction {
        point,
        sectors,
        gap,
    })
}

fn params(s: Seam) -> V {
    [s.sides[0].args[2], s.sides[1].args[0], s.sides[1].args[2]]
}

fn direct(arc: &mut [Seam]) -> Option<()> {
    let mut before = None;
    for w in arc.windows(2) {
        let d = normalised(sub(w[1].point, w[0].point))?;
        if before.is_some_and(|v| dot(v, d) < 0.98) {
            return None;
        }
        before = Some(d);
        for (a, b) in w[0].sides.into_iter().zip(w[1].sides) {
            if dot(a.normal, b.normal) < 0.999 || dot(a.normal, d).abs() > 1e-3 {
                return None;
            }
        }
    }
    order::direct(arc)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn perpendicular_edges_return_at_complementary_times() {
        // At the origin of the top face, translate a box by
        // (t,-t,t²-t). The x and y wall visits solve
        // (u+t,-t,t²-t) = (s,v-s,s²-s).
        // Off the vertex orbit, s+t=1 and v=u=s-t.
        let tool = crate::build::block([0., 0., -1.], [1., 1., 0.]).unwrap();
        let [x, y, z] = [0, 1, 2].map(|axis| {
            tool.edges()
                .iter()
                .position(|e| {
                    e.v.iter().all(|v| {
                        tool.vertex(*v)
                            .point()
                            .iter()
                            .enumerate()
                            .all(|(i, &x)| i == axis || x == 0.)
                    })
                })
                .unwrap()
        });
        let face = tool
            .faces()
            .iter()
            .position(|f| {
                let p = [0.5, 0.5, 0.];
                norm(sub(f.surface.point(f.surface.inverse(p)), p)) < 1e-10
            })
            .unwrap();
        let rails = [x, y].map(|edge| Rail {
            edge,
            face: Some(face),
        });
        for reverse in [false, true] {
            let mut control = [
                [0.; 3],
                [1. / 3., -1. / 3., -1. / 3.],
                [2. / 3., -2. / 3., -1. / 3.],
                [1., -1., 0.],
            ];
            if reverse {
                control.reverse();
            }
            let path = Trajectory::bezier_tumble([0.; 3], control, [0.; 3]).unwrap();
            let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
            let joint = env.orbit_joint([x, z, y], face, 0.49).unwrap();
            assert!(norm(sub(joint.point, [0.5, -0.5, -0.25])) < 1e-10);
            for r in [0.25, 0.01, 0.0001] {
                let u = boundary::nearest(&tool.edges()[x], [r, 0., 0.]).unwrap().0;
                let v = boundary::nearest(&tool.edges()[y], [0., r * 0.99, 0.])
                    .unwrap()
                    .0;
                let dt = if reverse { -r } else { r };
                let q = env
                    .rail_crossing(rails, u, [0.5 - 0.45 * dt, v, 0.5 + 0.45 * dt])
                    .unwrap();
                assert!((visit_order(q) - dt).abs() < 1e-10);
                assert!((q.sides[0].args[2] - (1. - dt) / 2.).abs() < 1e-10);
                assert!(
                    norm(sub(
                        q.point,
                        [(1. + r) / 2., (r - 1.) / 2., (r * r - 1.) / 4.]
                    )) < 1e-10
                );
                assert!(env.rail_crossing(rails, u, [0.5, v, 0.5]).is_none());
                assert!(env
                    .rail_crossing(rails, u, [0.5 + dt, v, 0.5 - dt])
                    .is_none());
            }
        }
    }
}
