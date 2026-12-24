//! Trim a moving rim against a returning wall and an adjacent face.
//! Resolve the competing visits on the original source. The graph is
//! proposed from incidences, never from point proximity alone.
use super::*;
use crate::swept::member::Depth;
use Generator::*;
use SeamKind::*;
fn link(a: Hit, b: Hit, kind: SeamKind) -> Seam {
    Seam {
        sides: [a, b],
        tangent: cross(a.normal, b.normal),
        kind,
        point: a.point,
    }
}
// Follow the alternating incidence chain. An edge/face intersection with
// both ends free identifies the returning pair. At one end the edge time
// reaches a cap. The other end meets the face's material coedge.
fn returning_chain(
    paths: &[Vec<Seam>],
    net: &Network,
    v: EndUse,
    reach: f64,
) -> Option<[EndUse; 6]> {
    let a = end_seam(paths, v);
    let [e, f] = a.sides;
    let [Edge(_), Face(j)] = [e.generator, f.generator] else {
        return None;
    };
    if a.kind != Crossing || net.ends[v.arc] != [None, None] {
        return None;
    }
    let w = v.opposite();
    let far = end_seam(paths, w);
    let unique = |kind: SeamKind, g: Generator, accept: &dyn Fn(Generator) -> bool| {
        let mut candidates = net.ends.iter().enumerate().filter_map(|(k, ends)| {
            let last = match ends {
                [None, Some(_)] => false,
                [Some(_), None] => true,
                _ => return None,
            };
            let s = end_seam(
                paths,
                EndUse {
                    arc: k,
                    last,
                    side: 0,
                },
            );
            if s.kind != kind || norm(sub(s.point, a.point)) > reach {
                return None;
            }
            let side = s.sides.iter().position(|h| h.generator == g)?;
            accept(s.sides[1 - side].generator).then_some(EndUse { arc: k, last, side })
        });
        let u = candidates.next()?;
        candidates.next().is_none().then_some(u)
    };
    let u = unique(
        Boundary,
        e.generator,
        &|g| matches!(g,End(k)|Start(k) if k==j),
    )?;
    let wall = end_seam(paths, u).sides[1];
    let time = wall.args[2];
    if (e.args[2] - time).abs() >= (far.sides[0].args[2] - time).abs()
        || (e.args[2] - time).abs() > 0.1 * (f.args[2] - time).abs()
    {
        return None;
    }
    let x = unique(Tangent, e.generator, &|g| g == f.generator)?;
    let z = unique(Crossing, wall.generator, &|g| matches!(g,Face(k) if k!=j))?.other();
    let other = end_seam(paths, z).sides[0].generator;
    let y = unique(Crossing, other, &|g| g == f.generator)?;
    Some([u, v, w, x, y, z])
}

impl Envelope<'_> {
    fn attach(&self, p: &mut Vec<Vec<Seam>>, net: &mut Network, tip: EndUse) -> Option<()> {
        let id = net.ends[tip.arc][1]?;
        let pin = net.vertices[id].0.sectors[0];
        let Edge(i) = pin.generator else { return None };
        let u = pin.args[0];
        let t = pin.args[2];
        let mut choices = p.iter().enumerate().filter_map(|(arc, curve)| {
            let [e, f] = curve[0].sides;
            if curve[0].kind != Tangent || e.generator != pin.generator {
                return None;
            }
            let Face(j) = f.generator else { return None };
            let k = curve.windows(2).position(|w| {
                let [a, b] = [w[0], w[1]].map(|s| s.sides[0].args);
                (a[0] - u) * (b[0] - u) < 0. && (a[2] - t) * (b[2] - t) < 0.
            })?;
            let mut at = self.coedge_contact(i, u, t, j, None, None).ok()??;
            if norm(sub(at.point, pin.point)) > self.source_threshold() {
                return None;
            }
            at.tangent = scale(at.tangent, dot(curve[k].tangent, at.tangent).signum());
            let early = p[tip.arc][0].sides[0].args[0];
            Some((
                arc,
                k,
                at,
                (curve[k].sides[0].args[0] - u) * (early - u) > 0.,
            ))
        });
        let (arc, k, at, same) = choices.next()?;
        if choices.next().is_some() {
            return None;
        }
        let mut halves = resolve::split_at(p, net, arc, k, at);
        if same {
            halves.reverse();
        }
        let [e, f] = at.sides;
        net.vertices[id] = (
            Junction {
                point: pin.point,
                gap: norm(sub(e.point, f.point)),
                sectors: vec![e, e, f],
            },
            vec![tip, halves[0], halves[1].other()],
        );
        Some(())
    }
    // The image can turn through a stationary chord as the inverse visits
    // coalesce. Use their signed time difference as the chart coordinate.
    fn edge_pair(&self, [mut a, mut b]: [Hit; 2], delta: f64) -> Option<Seam> {
        let Edge(i) = a.generator else { return None };
        let e = self.tool.edge(self.edges[i]);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let (mut u, mut v, mut t) = (a.args[0], b.args[0], b.args[2]);
        for _ in 0..20 {
            if ![t, t + delta]
                .into_iter()
                .all(|s| (self.span[0]..=self.span[1]).contains(&s))
                || ![u, v].into_iter().all(|s| (e.t[0]..=e.t[1]).contains(&s))
            {
                return None;
            }
            let m = self.path.at(t + delta).ok()?;
            let n = self.path.at(t).ok()?;
            let (x, xu) = c.d1(u);
            let (y, yv) = c.d1(v);
            let dx = m.vector(xu);
            let dy = n.vector(yv);
            let vx = m.vector(Twist::body(m).velocity(x));
            let vy = n.vector(Twist::body(n).velocity(y));
            let cols = [dx, scale(dy, -1.), sub(vx, vy)];
            let mut a3: [[f64; 3]; 3] = std::array::from_fn(|k| cols.map(|p| p[k]));
            let mut d = sub(m.point(x), n.point(y));
            let gap = norm(d);
            if !crate::util::linalg::lu_solve(3, a3.as_flattened_mut(), &mut d) {
                return None;
            }
            if gap < self.tol
                && d[0].abs() * norm(dx) + d[1].abs() * norm(dy) + d[2].abs() * norm(vx)
                    < self.source_threshold()
            {
                let oriented = |normal: V, h: Hit| -> Option<V> {
                    let q = normalised(normal)?;
                    Some(scale(q, dot(h.normal, q).signum()))
                };
                a.normal = oriented(cross(dx, vx), a)?;
                b.normal = oriented(cross(dy, vy), b)?;
                a.args = [u, 0., t + delta];
                b.args = [v, 0., t];
                a.point = m.point(x);
                b.point = n.point(y);
                return Some(link(a, b, Crossing));
            }
            u -= d[0];
            v -= d[1];
            t -= d[2];
        }
        None
    }
    fn walk(&self, from: [Hit; 2], to: [Hit; 2], kind: SeamKind, pinch: bool) -> Option<Vec<Seam>> {
        let mut out = vec![link(from[0], from[1], kind)];
        let d = sub(to[0].point, from[0].point);
        let axis = normalised(d)?;
        let n = 32;
        for h in 1..n {
            let q = h as f64 / n as f64;
            let seed = out.last()?.sides;
            if pinch {
                let delta = (from[0].args[2] - from[1].args[2]) * (1. - q);
                out.push(self.edge_pair(seed, delta)?);
                continue;
            }
            let pos = add(from[0].point, scale(d, q));
            let tune = |a: Hit, b: Hit| Hit {
                args: add(a.args, scale(sub(b.args, a.args), q)),
                ..a
            };
            let alternate = std::array::from_fn(|i| tune(from[i], to[i]));
            let solve = |s: [Hit; 2]| match kind {
                Boundary => self.untrimmed_boundary(s, pos).ok()?,
                Crossing => self
                    .contact_cut(link(s[0], s[1], Crossing), pos, axis)
                    .or_else(|| {
                        self.untrimmed_crossing(
                            s,
                            pos,
                            scale(axis, dot(axis, cross(s[0].normal, s[1].normal)).signum()),
                        )
                    }),
                Cap => self.cap_station(s[0], pos).ok()?,
                Tangent => {
                    let [Edge(i), Face(j)] = from.map(|a| a.generator) else {
                        return None;
                    };
                    self.coedge_contact(i, s[0].args[0], s[0].args[2], j, None, Some(pos))
                        .ok()?
                }
                _ => None,
            };
            let st = solve(seed).or_else(|| solve(alternate))?;
            out.push(st);
        }
        out.push(link(to[0], to[1], kind));
        // Reject a Newton jump to a remote branch. Only the ordinary
        // section chart is monotone along the chord. At a pinch the two
        // times, instead, must stay ordered right up to the last point.
        let time = self.span[1] - self.span[0];
        let separation = |s: Seam| s.sides[0].args[2] - s.sides[1].args[2];
        for pair in out.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            let step = sub(b.point, a.point);
            if norm(step) > norm(d) * 0.2
                || (!pinch && dot(step, d) <= 0.)
                || (pinch && separation(a) * separation(out[0]) <= 0.)
                || (0..2).any(|j| {
                    let (u, v) = (a.sides[j], b.sides[j]);
                    u.generator != v.generator || (u.args[2] - v.args[2]).abs() > time * 0.002
                })
            {
                return None;
            }
        }
        order::direct(&mut out)?;
        Some(out)
    }
    pub(super) fn clip_returns(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network) -> Network {
        let reach = self.size * 0.05;
        loop {
            let mut found = None;
            for (arc, ends) in net.ends.iter().enumerate() {
                if *ends != [None, None] || paths[arc][0].kind != Crossing {
                    continue;
                }
                for last in [false, true] {
                    let side = usize::from(!matches!(paths[arc][0].sides[0].generator, Edge(_)));
                    let Some(chain) =
                        returning_chain(paths, &net, EndUse { arc, last, side }, reach)
                    else {
                        continue;
                    };
                    let mut out = paths.clone();
                    let trial = Network::assemble(&out, net.vertices.clone())
                        .ok()
                        .and_then(|n| self.visible_return(&mut out, n, chain, reach));
                    if let Some(n) = trial {
                        found = Some((out, n));
                        break;
                    }
                }
                if found.is_some() {
                    break;
                }
            }
            let Some((out, n)) = found else {
                break;
            };
            *paths = out;
            net = n;
        }
        net
    }

    // A return across the cap has alternating contacts with the same
    // wall at distinct times. A-B-C-D-R follows the exposed crossings.
    // The stationary point M on the cap joins C and R to the tangent
    // from L. Each of L and K also emits a self-intersection of the rim,
    // ending on the adjacent face's tangent. Solve this incidence pattern
    // transactionally. Neither endpoint proximity nor closure alone
    // establishes which arcs belong to the union boundary.
    fn visible_return(
        &self,
        p: &mut Vec<Vec<Seam>>,
        mut net: Network,
        [u, v, w, x, y, base]: [EndUse; 6],
        reach: f64,
    ) -> Option<Network> {
        let [s, a0, l0, r0, g0, w0] = [u, v, w, x, y, base].map(|u| end_seam(p, u));
        // A face foot close to a coedge can be lost if its numerical
        // tolerance is as large as the penetration we are testing.
        let source = self.theta_source.get_or_init(|| {
            crate::query::Located::new(self.tool, self.source_threshold() * 0.001)
        });
        let hidden = |depth: &mut Depth, s: Seam| {
            let result = depth.cover(
                source,
                self.path,
                self.span,
                s.point,
                self.source_threshold(),
                s.sides[0].args[2],
            );
            result.ok().map(|q| q.is_some())
        };
        // A displaced bracket alone is not enough. Require actual interior
        // poses for the three discarded tails, and clearance at the cut.
        let mut probe = Depth::default();
        for h in [s, r0, g0] {
            if !hidden(&mut probe, h)? {
                return None;
            }
        }
        let corner = |[a, b, c]: [Hit; 3], [x, y, z]: [SeamKind; 3]| {
            self.junction(&[link(a, b, x), link(b, c, y), link(c, a, z)], reach)
        };
        let [e, f] = a0.sides;
        let Edge(i) = e.generator else {
            return None;
        };
        let Face(j) = f.generator else {
            return None;
        };
        let [edge, z] = self.untrimmed_boundary(s.sides, a0.point).ok()??.sides;
        let a = corner([e, f, z], [Crossing, Crossing, Boundary])?;
        let [g, wall] = w0.sides;
        let b = corner([g, wall, f], [Crossing; 3])?;
        let [late, early] = l0.sides;

        let on_edge = |h: Hit| -> Option<Hit> {
            let m = self.path.at(h.args[2]).ok()?;
            let (u, _) =
                boundary::nearest(self.tool.edge(self.edges[i]), m.inverse().point(h.point))?;
            Some(Hit {
                generator: Edge(i),
                args: [u, 0., h.args[2]],
                ..h
            })
        };
        let l = corner(
            [late, early, on_edge(early)?],
            [Crossing, Tangent, Crossing],
        )?;
        let left = self.pinch(link(l.sectors[0], l.sectors[2], Crossing), reach);
        let start = on_edge(f)?;
        let (point, root) = self.speed_zero(z, start, 0.01)?;
        let [em, zm] = self
            .untrimmed_boundary(
                [
                    Hit {
                        args: [root, 0., z.args[2]],
                        ..edge
                    },
                    z,
                ],
                point,
            )
            .ok()??
            .sides;
        let fm = Hit {
            generator: f.generator,
            ..zm
        };
        let mid = corner([em, zm, fm], [Boundary, Cap, Tangent])?;
        let other = g0.sides[0];
        let cap = |p: V| {
            let pose = self.path.at(z.args[2]).ok()?;
            let surf = &self.tool.faces()[j].surface;
            let (u, _) = boundary::nearest(self.tool.edge(self.edges[i]), pose.inverse().point(p))?;
            let [ee, zz] = self
                .untrimmed_boundary(
                    [
                        Hit {
                            args: [u, 0., z.args[2]],
                            ..edge
                        },
                        z,
                    ],
                    p,
                )
                .ok()??
                .sides;
            let uv = surf.inverse(pose.inverse().point(p));
            Some((
                ee,
                Hit {
                    args: [uv[0], uv[1], z.args[2]],
                    point: p,
                    ..zz
                },
            ))
        };

        let d = (0..p[y.arc].len()).find_map(|idx| {
            let track = &p[y.arc];
            let mut s = track[if y.last { track.len() - 1 - idx } else { idx }];
            if y.side != 0 {
                s.sides.swap(0, 1);
            }
            if norm(sub(s.point, g0.point)) > reach {
                return None;
            }
            let (_, zw) = cap(s.point)?;
            corner([s.sides[0], zw, s.sides[1]], [Crossing; 3])
        });
        let c = corner([other, zm, fm], [Crossing, Cap, Crossing]);
        let (ee, zz) = cap(r0.point)?;
        let r = corner([ee, zz, r0.sides[1]], [Boundary, Crossing, Crossing]);
        let k = corner(
            [ee, r0.sides[1], r0.sides[0]],
            [Crossing, Tangent, Crossing],
        )?;
        let right = self.pinch(link(k.sectors[0], k.sectors[2], Crossing), reach);
        let (c, d, r, left, right) = (c?, d?, r?, left?, right?);
        // Check the interior samples removed by Network::clipped too.
        for (end, cut) in [(u, &a), (x, &k), (y, &d)] {
            let arc = &p[end.arc];
            let sign = if end.last { 1. } else { -1. };
            for offset in 1..arc.len() - 1 {
                let q = arc[if end.last {
                    arc.len() - 1 - offset
                } else {
                    offset
                }];
                if sign * dot(sub(cut.point, q.point), q.tangent) > 0. {
                    break;
                }
                if !hidden(&mut probe, q)? {
                    return None;
                }
            }
        }
        let get = |v: &Junction, x: usize, y: usize| [v.sectors[x], v.sectors[y]];
        let work = [
            (get(&b, 1, 2), get(&a, 2, 1), Crossing, false),
            (get(&b, 2, 0), get(&c, 2, 0), Crossing, false),
            (get(&c, 0, 1), get(&d, 0, 1), Crossing, false),
            (get(&d, 1, 2), get(&r, 1, 2), Crossing, false),
            (get(&k, 0, 1), get(&r, 0, 2), Crossing, false),
            (get(&l, 2, 1), get(&mid, 0, 2), Tangent, false),
            (get(&c, 1, 2), get(&mid, 1, 2), Cap, false),
            (get(&mid, 0, 1), get(&r, 0, 1), Boundary, false),
            (get(&l, 2, 0), get(&left, 0, 0), Crossing, true),
            (get(&k, 2, 0), get(&right, 0, 0), Crossing, true),
        ];
        let old = p.len();
        for (a, b, kind, pinch) in work {
            p.push(self.walk(a, b, kind, pinch)?);
        }
        // Crossing and cap solves can use the underlying surfaces
        // beyond their trims. Excluding burial would also accept points
        // in free space, so require both actual material visits.
        let on_source = |station: &Seam| {
            station.sides.iter().all(|hit| {
                let [u, v, t] = hit.args;
                if !(self.span[0]..=self.span[1]).contains(&t) {
                    return false;
                }
                let Ok(pose) = self.path.pose(t) else {
                    return false;
                };
                let q = pose.inverse().point(station.point);
                let at = match hit.generator {
                    Face(j) | Start(j) | End(j) => {
                        if source.face_place(j, q) == crate::query::Place::Out {
                            return false;
                        }
                        self.tool.faces()[j].surface.point([u, v])
                    }
                    Edge(i) => {
                        let edge = self.tool.edge(self.edges[i]);
                        if !(edge.t[0]..=edge.t[1]).contains(&u) {
                            return false;
                        }
                        edge.point(u, self.tool.vertices())
                    }
                    _ => return false,
                };
                norm(sub(at, q)) <= self.source_threshold()
            })
        };
        if !p[old..].iter().flatten().all(on_source) {
            return None;
        }
        // Neighbouring samples share foot seeds. Each batch gets an
        // independent seed so thread scheduling cannot change the result.
        let batches: Vec<_> = p[old..].iter().flat_map(|arc| arc.chunks(8)).collect();
        let clear = crate::util::par::map_in_order(&batches, |batch| {
            let mut depth = Depth::default();
            batch.iter().all(|&s| hidden(&mut depth, s) == Some(false))
        });
        if !clear.into_iter().all(|ok| ok) {
            return None;
        }
        let [ab, bc, cd, dr, kr, lm, cm, mr, lp, kp] =
            [0, 1, 2, 3, 4, 5, 6, 7, 8, 9].map(|k| EndUse::at(2 * (old + k), 0));
        net.vertices.extend([
            (a, vec![v, ab.opposite().other(), u.other()]),
            (b, vec![base, ab, bc]),
            (c, vec![cd, cm, bc.opposite()]),
            (d, vec![cd.opposite(), dr, y.other()]),
            (r, vec![mr.opposite(), dr.opposite(), kr.opposite().other()]),
            (k, vec![kr, x.other(), kp]),
            (l, vec![w, lm.other(), lp]),
            (mid, vec![mr, cm.opposite(), lm.opposite().other()]),
            (left, vec![lp.opposite()]),
            (right, vec![kp.opposite()]),
        ]);
        let flip: Vec<_> = p
            .iter()
            .map(|arc| arc[0].kind == Tangent && arc[0].sides[1].generator == e.generator)
            .collect();
        for (arc, &swap) in p.iter_mut().zip(&flip) {
            if swap {
                for s in arc {
                    s.sides.swap(0, 1);
                }
            }
        }
        for (_, fan) in &mut net.vertices {
            for u in fan {
                if flip[u.arc] {
                    u.side = 1 - u.side;
                }
            }
        }
        let loose = |n: &Network| n.ends.iter().flatten().filter(|v| v.is_none()).count();
        let before = loose(&net);
        let mut n = Network::assemble(p, net.vertices).ok()?;
        for tip in [lp, kp] {
            self.attach(p, &mut n, tip.opposite())?;
            n = Network::assemble(p, n.vertices).ok()?;
        }
        n = self.split_contacts(p, n).ok()?;
        if loose(&n) + 6 != before {
            return None;
        }
        *p = n.clipped(p).ok()?;
        Some(n)
    }
}
