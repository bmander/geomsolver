//! Recover the contact intersection along a shallow concave crease.
//! Its two visits can differ in height by less than the line tolerance.
use super::*;
use Generator::{Edge, Face};

struct Corner {
    edge: usize,
    end: usize,
    uses: [EndUse; 3],
    outer: Junction,
    inner: Junction,
    short: Vec<Seam>,
}

fn crossing(a: Hit, b: Hit) -> Seam {
    Seam {
        point: a.point,
        kind: SeamKind::Crossing,
        sides: [a, b],
        tangent: [0.; 3],
    }
}

impl Envelope<'_> {
    // First-order inverse witnesses of a shallow concave crease.
    fn opposed_contacts(&self, edge: usize, u: f64, mut t: f64) -> Option<[Hit; 2]> {
        let id = self.edges[edge];
        let e = self.tool.edge(id);
        let sides = self.tool.edge_uses(id);
        let [l, r] = sides else { return None };
        let mut settling = solve::Settling::default();
        for _ in 0..10 {
            if !(self.span[0]..=self.span[1]).contains(&t) {
                return None;
            }
            let m = self.path.at(t).ok()?;
            let mut sum = 0.;
            let mut rate = 0.;
            let mut roots = Vec::with_capacity(2);
            for side in [l, r] {
                let j = side.face.index();
                let f = self.tool.face(side.face);
                let co = &f.loops[side.lp][side.at];
                let [x, y] = co.pcurve.at(u, e, &f.surface, self.tool.vertices());
                let (_, a, b, w, d) = self.contact(j, [x, y, t], m)?;
                let n = cross(a, b);
                let factor = (if f.reversed { -1. } else { 1. }) / norm(n);
                let alpha = dot(cross(w, b), n) / dot(n, n);
                let beta = dot(cross(a, w), n) / dot(n, n);
                let g = dot(n, w) * factor;
                let fold = (d[0] * alpha + d[1] * beta - d[2]) * factor;
                if !fold.is_finite() || fold <= 0. {
                    return None;
                }
                sum += g / fold.sqrt();
                rate += d[2] * factor / fold.sqrt();
                let s = g / fold;
                let args = [x - alpha * s, y - beta * s, t + s];
                if !(self.span[0]..=self.span[1]).contains(&(t + s)) {
                    return None;
                }
                let b = self.path.at(t + s).ok()?;
                let (point, a, c, _, _) = self.contact(j, args, b)?;
                let normal = scale(unit(cross(a, c)), factor.signum());

                roots.push((
                    Hit {
                        generator: Generator::Face(j),
                        args,
                        point: b.point(point),
                        normal: b.vector(normal),
                        distance: 0.,
                    },
                    g,
                ));
            }
            let goal = [1e-14, 1e-12].map(|k| k * (self.span[1] - self.span[0]));
            if settling.done((sum / rate).abs(), goal) {
                if roots[0].1 * roots[1].1 >= 0.
                    || dot(roots[0].0.normal, roots[1].0.normal) < 0.9999
                {
                    return None;
                }
                return Some([roots[0].0, roots[1].0]);
            }
            t -= sum / rate;
        }
        None
    }
    // X follows a source vertex between edges B and A. At the
    // outer joint A reaches contact. A short independent crossing
    // of face A and edge B leads to the contact of both faces.
    fn crease_corner(&self, paths: &[Vec<Seam>], uses: [EndUse; 3], reach: f64) -> Option<Corner> {
        let [x, y, z] = uses.map(|u| end_seam(paths, u));
        let [Edge(b), Edge(a)] = x.sides.map(|h| h.generator) else {
            return None;
        };
        let [Face(i), Face(j)] = [y, z].map(|s| s.sides[1].generator) else {
            return None;
        };
        if a == b || i == j || dot(y.sides[1].normal, z.sides[1].normal) < 0.9999 {
            return None;
        }
        let ea = self.tool.edge(self.edges[a]);
        let eb = self.tool.edge(self.edges[b]);
        let mut common = ea.v.iter().filter(|v| eb.v.contains(v));
        let v = *common.next()?;
        if common.next().is_some() {
            return None;
        }
        let mut shared = self.tool.faces()[i].loops.iter().flatten().filter_map(|c| {
            let e = self.tool.edge(c.edge);
            let end = e.v.iter().position(|&k| k == v)?;
            self.tool
                .edge_uses(c.edge)
                .iter()
                .any(|s| s.face.index() == j)
                .then_some((c.edge.index(), end))
        });
        let (edge, end) = shared.next()?;
        if shared.next().is_some() || edge == a || edge == b {
            return None;
        }
        let outer = self.junction(&[x, y, crossing(y.sides[1], x.sides[0])], reach)?;
        let h = outer.sectors[0];
        let crease = self.tool.edge(self.edges[edge]);
        let EdgeCurve::Curve(profile) = &crease.curve else {
            return None;
        };
        let EdgeCurve::Curve(c) = &eb.curve else {
            return None;
        };
        let (q, d) = c.d1(h.args[0]);
        let (_, w) = profile.d1(crease.t[end]);
        // At the endpoint the independent contact on face B must be
        // clipped back to edge B. In the tangent plane solve for the
        // first-order displacement along the crease that brings its
        // inverse witness onto the coedge. Reject the exterior root.
        let jets = |u| {
            let mut pair = self.opposed_contacts(edge, u, h.args[2])?;
            if pair[0].generator != Face(i) {
                pair.swap(0, 1)
            }
            Some(pair)
        };
        let inverse = |r: Hit| {
            Some(sub(
                self.path.at(r.args[2]).ok()?.inverse().point(r.point),
                q,
            ))
        };
        let delta = inverse(jets(crease.t[end])?[1])?;
        let across = sub(w, scale(d, dot(w, d) / dot(d, d)));
        let shift = -dot(delta, across) / dot(across, across);
        if !(crease.t[0]..=crease.t[1]).contains(&(crease.t[end] + shift)) {
            return None;
        }
        let inner = [1., 0.5, 0., 1.5].into_iter().find_map(|k| {
            let u = crease.t[end] + k * shift;
            if !(crease.t[0]..=crease.t[1]).contains(&u) {
                return None;
            }
            let [l, r] = jets(u)?;
            let v = h.args[0] + dot(inverse(r)?, d) / dot(d, d);
            if !(eb.t[0]..=eb.t[1]).contains(&v) {
                return None;
            }
            let seed = Hit {
                generator: Edge(b),
                args: [v, 0., r.args[2]],
                ..r
            };
            let join = Seam {
                kind: SeamKind::Tangent,
                ..crossing(seed, r)
            };
            self.junction(&[join, crossing(r, l), crossing(l, seed)], reach)
        })?;
        if norm(sub(z.point, inner.point)) > reach
            || (z.sides[0].args[2] - inner.sectors[0].args[2]).abs()
                > 0.01 * (self.span[1] - self.span[0])
            || dot(z.sides[0].normal, inner.sectors[0].normal) < 0.99
        {
            return None;
        }
        let length = norm(sub(inner.point, outer.point));
        if length < 16. * self.source_threshold() || length > reach {
            return None;
        }
        let mix = |x: V, y: V, t| add(x, scale(sub(y, x), t));
        let ends = |j: &Junction| crossing(j.sectors[2], j.sectors[0]);
        let mut short = vec![ends(&outer)];
        for t in [0.25, 0.5, 0.75] {
            let p = mix(outer.point, inner.point, t);
            let mut sides = ends(&outer).sides;
            for (h, g) in sides.iter_mut().zip(ends(&inner).sides) {
                h.args = mix(h.args, g.args, t);
                h.normal = normalised(mix(h.normal, g.normal, t))?;
                h.point = p;
            }
            short.push(self.intersect(sides, p).ok()??);
        }
        short.push(ends(&inner));
        align(&mut short)?;
        Some(Corner {
            edge,
            end,
            uses,
            outer,
            inner,
            short,
        })
    }

    fn crease_path(&self, a: &Corner, b: &Corner) -> Option<Vec<Seam>> {
        let e = self.tool.edge(self.edges[a.edge]);
        let tip = |c: &Corner| crossing(c.inner.sectors[1], c.inner.sectors[2]);
        let order = tip(a).sides.map(|h| h.generator);
        let mut path = vec![tip(a)];
        let t0 = a.outer.sectors[0].args[2];
        let dt = b.outer.sectors[0].args[2] - t0;
        let count = ((dt.abs() / (self.span[1] - self.span[0]) * 1024.).ceil() as usize).max(16);
        for i in 1..count {
            let s = i as f64 / count as f64;
            let u = e.t[a.end] + s * (e.t[b.end] - e.t[a.end]);
            let mut sides = self.opposed_contacts(a.edge, u, t0 + s * dt)?;
            if sides[0].generator != order[0] {
                sides.swap(0, 1)
            }
            let q = self.intersect(sides, sides[0].point).ok()??;
            if norm(sub(q.point, sides[0].point)) > crate::geom::tolerance(self.size) {
                return None;
            }
            path.push(self.visible_join(q).ok()??);
        }
        let mut last = tip(b);
        if last.sides[0].generator != order[0] {
            last.sides.swap(0, 1)
        }
        path.push(last);
        align(&mut path)?;
        Some(path)
    }

    // Each side has two free tangent trims and one vertex path.
    // Require a unique pairing along the same material edge, then
    // insert all three crossings and four junctions atomically.
    pub(super) fn bridge_creases(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let free = |i: usize| net.ends[i / 2][i % 2].is_none();
        let mut corners = Vec::new();
        for (i, near) in neighbours(paths, reach).into_iter().enumerate() {
            if !free(i) {
                continue;
            }
            let x = end_seam(paths, EndUse::at(i, 0));
            if x.kind != SeamKind::Boundary
                || !matches!(x.sides.map(|h| h.generator), [Edge(_), Edge(_)])
            {
                continue;
            }
            let tangent = |h: Hit| {
                let mut choices = near.iter().filter(|&&j| free(j)).filter_map(|&j| {
                    let u = EndUse::at(j, 0);
                    let s = end_seam(paths, u);
                    (s.kind == SeamKind::Tangent && s.sides[0].generator == h.generator)
                        .then_some(u)
                });
                let k = choices.next()?;
                choices.next().is_none().then_some(k)
            };
            let [Some(l), Some(r)] = x.sides.map(tangent) else {
                continue;
            };
            let mut options = [[EndUse::at(i, 0), r, l], [EndUse::at(i, 1), l, r]]
                .into_iter()
                .filter_map(|uses| self.crease_corner(paths, uses, reach));
            if let Some(c) = options.next() {
                if options.next().is_none() {
                    corners.push(c)
                }
            }
        }
        for (i, a) in corners.iter().enumerate() {
            let mut partners = corners
                .iter()
                .skip(i + 1)
                .filter(|b| b.edge == a.edge && a.end != b.end);
            let Some(b) = partners.next() else { continue };
            if a.uses
                .iter()
                .any(|u| b.uses.iter().any(|v| u.end() == v.end()))
                || corners.iter().filter(|c| c.edge == a.edge).count() != 2
                || [a, b]
                    .iter()
                    .any(|c| c.uses.iter().any(|&u| !net.is_open(u)))
            {
                continue;
            }
            let Some(path) = self.crease_path(a, b) else {
                continue;
            };
            let start = paths.len();
            let mut vertices = net.vertices.clone();
            for (k, c) in [a, b].into_iter().enumerate() {
                let [x, y, z] = c.uses;
                let short = 2 * (start + k);
                let side = usize::from(path[0].sides[0].generator != c.inner.sectors[1].generator);
                vertices.push((c.outer.clone(), vec![x, y, EndUse::at(short, 0)]));
                vertices.push((
                    c.inner.clone(),
                    vec![
                        z,
                        EndUse::at(2 * (start + 2) + k, side),
                        EndUse::at(short + 1, 0),
                    ],
                ));
                paths.push(c.short.clone());
            }
            paths.push(path);
            if let Ok(next) = Network::assemble(paths, vertices) {
                net = next
            } else {
                paths.truncate(start)
            }
        }
        net
    }
}

fn align(path: &mut [Seam]) -> Option<()> {
    let n = path.len();
    for i in 1..n - 1 {
        let s = &mut path[i];
        s.tangent = normalised(cross(s.sides[0].normal, s.sides[1].normal))?;
        let tangent = s.tangent;
        let chord = normalised(sub(path[i + 1].point, path[i - 1].point))?;
        path[i].tangent = scale(tangent, dot(chord, tangent).signum());
    }
    path[0].tangent = path[1].tangent;
    path[n - 1].tangent = path[n - 2].tangent;
    for p in path.windows(2) {
        let chord = normalised(sub(p[1].point, p[0].point))?;
        if p.iter().any(|s| dot(s.tangent, chord) < 0.95)
            || p[0]
                .sides
                .iter()
                .zip(p[1].sides)
                .any(|(h, g)| h.generator != g.generator || dot(h.normal, g.normal) < 0.99)
        {
            return None;
        }
    }
    Some(())
}

#[test]
fn two_sides_of_a_shallow_valley() {
    use crate::build;
    // Extrude y=m|x| as the top of a prism. Translate by
    // (s,-s²/2,s), s=t-1/2. At x=0 the two maxima are at
    // s=±m, on the two original planes with common height m²/2.
    for m in [2e-6, 2e-4, 2e-3] {
        let p = [
            [-1., -1., 0.],
            [1., -1., 0.],
            [1., m, 0.],
            [0.; 3],
            [-1., m, 0.],
        ];
        let profile = build::Profile {
            origin: p[0],
            normal: [0., 0., 1.],
            names: vec![],
            loops: vec![(0..5)
                .map(|i| build::ProfileEdge::Line {
                    a: p[i],
                    b: p[(i + 1) % 5],
                })
                .collect()],
        };
        let tool = build::prism(&profile, -1., 1.).unwrap();
        let controls = std::array::from_fn(|i| {
            let s = i as f64 / 3. - 0.5;
            [s, [-0.125, 1. / 24., 1. / 24., -0.125][i], s]
        });
        let path = Trajectory::bezier_tumble([0.; 3], controls, [0.; 3]).unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
        let (i, e) = tool
            .edges()
            .iter()
            .enumerate()
            .find(|(_, e)| {
                e.v.iter().all(|&v| {
                    let [x, y, _] = tool.vertex(v).point();
                    x == 0. && y == 0.
                })
            })
            .unwrap();
        let u = (e.t[0] + e.t[1]) * 0.5;
        let hits = env.opposed_contacts(i, u, 0.51).unwrap();
        assert!((hits[0].args[2] - hits[1].args[2]).abs() > m);
        let q = env.intersect(hits, hits[0].point).unwrap().unwrap();
        for h in q.sides {
            assert!(((h.args[2] - 0.5).abs() - m).abs() < 1e-12);
            assert!(
                norm(sub(h.point, [0., 0.5 * m * m, 0.])) < 1e-10,
                "{m} {:?}",
                h.point
            );
        }
    }
}
