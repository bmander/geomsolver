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
                let g = end_seam(paths, fan[i - 1]).sides[1].generator;
                let mut choices =
                    (i..4)
                        .flat_map(|k| (0..2).map(move |s| (k, s)))
                        .filter(|&(k, s)| {
                            end_seam(paths, EndUse::at(group[k], s)).sides[0].generator == g
                        });
                let Some((k, s)) = choices.next() else {
                    unique = false;
                    break;
                };
                if choices.next().is_some() {
                    unique = false;
                    break;
                }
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
            if options.len() != 1 {
                continue;
            }
            let (path, joints, fan) = options.pop().unwrap();
            let arc = paths.len();
            paths.push(path);
            let mut vertices = net.vertices.clone();
            for (i, j) in joints.into_iter().enumerate() {
                vertices.push((
                    j,
                    vec![
                        fan[i * 2],
                        fan[i * 2 + 1],
                        EndUse {
                            arc,
                            last: i == 1,
                            side: i,
                        },
                    ],
                ));
            }
            if let Ok(next) = Network::assemble(paths, vertices) {
                net = next
            } else {
                paths.pop();
            }
        }
        Ok(self.bridge_creases(paths, net, reach))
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
                for (p, q) in t.sides.iter().zip(&j.sectors[i..]) {
                    if dot(p.normal, q.normal) < 0.8
                        || (p.args[2] - q.args[2]).abs() > 0.01 * (self.span[1] - self.span[0])
                    {
                        return None;
                    }
                }
            }
            Some(j)
        };
        let l = corner(a, b)?;
        let r = corner(c, d)?;
        let delta = sub(r.point, l.point);
        let length = norm(delta);
        if length > reach || length < 16. * self.source_threshold() {
            return None;
        }
        let axis = unit(delta);
        let left = [l.sectors[2], l.sectors[0]];
        let right = [r.sectors[0], r.sectors[2]];
        let mut sides = left;
        let mut path = Vec::new();
        for t in [0.25, 0.5, 0.75] {
            let p = add(l.point, scale(delta, t));
            let mut s = match kind {
                SeamKind::Boundary => self.boundary(sides, p),
                SeamKind::Crossing => self.intersect(sides, p),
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
                    point: l.point,
                    sides: left,
                    ..s
                })
            }
            sides = s.sides;
            path.push(s);
        }
        path.push(Seam {
            point: r.point,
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
        Some((path, [l, r]))
    }
}

impl Envelope<'_> {
    // Two contact boundaries can cross inside an edge chart. Their
    // restriction to the common coedge has just two unknowns (u,t).
    // Solve both contact equations, including the derivative of each
    // pcurve, instead of intersecting nearly coincident 3D curves.
    fn contact_crossing(&self, a: &[Seam], b: &[Seam]) -> Option<[(usize, Seam); 2]> {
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
                let mut q = [x[0] + s * dx[0], x[1] + s * dx[1]];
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
                            let e = self.tool.edge(self.edges[i]);
                            let EdgeCurve::Curve(c) = &e.curve else {
                                continue;
                            };
                            // For separate walks the relative direction
                            // is unknown. Adjacent half-arcs in an exposed
                            // sector have the same signed speed order.
                            let order = |h: Hit| {
                                let [u, _, t] = h.args;
                                let m = self.path.at(t).ok()?;
                                let [l, r] = self.edge_flow(i, u, Twist::body(m), c.d1(u).0)?;
                                Some(l - r)
                            };
                            let half = |u: EndUse, k: usize| {
                                order(clipped[u.arc][k + u.last as usize].sides[0])
                            };
                            let (Some(x), Some(y), Some(v), Some(z)) = (
                                half(a, cuts[0].0),
                                half(a.opposite(), cuts[0].0),
                                half(b, cuts[1].0),
                                half(b.opposite(), cuts[1].0),
                            ) else {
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
                let arc = clipped.len();
                let mut tail = clipped[u.arc].split_off(k + 1);
                clipped[u.arc].push(s);
                tail.insert(0, s);
                clipped.push(tail);
                if let Some(id) = net.ends[u.arc][1] {
                    for old in &mut net.vertices[id].1 {
                        if old.arc == u.arc && old.last {
                            old.arc = arc
                        }
                    }
                }
                let mut halves = [
                    EndUse {
                        arc: u.arc,
                        last: true,
                        side: 0,
                    },
                    EndUse {
                        arc,
                        last: false,
                        side: 0,
                    },
                ];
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
        *paths = clipped;
        Ok(net)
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
