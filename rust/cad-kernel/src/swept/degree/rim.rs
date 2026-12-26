//! A recessed cap can be bounded by complementary parts of one source
//! edge. Recover the independent return inside that rim. At the two
//! corners the return time equals the cap time, so a position solve
//! alone is singular. Its divided difference limits to normal speed.
use super::*;
use Generator::{Edge, End, Start};

impl Envelope<'_> {
    fn rim_seed(&self, boundary: &[Seam], cap: Generator, edge: Generator) -> Option<Seam> {
        let center = scale(add(boundary.first()?.point, boundary.last()?.point), 0.5);
        let radius = boundary
            .iter()
            .map(|s| norm(sub(s.point, center)))
            .fold(0., f64::max);
        // Short sections only discover a pair of witnesses. The actual
        // trim is solved on the two original sheets in both directions.
        for s in boundary.iter().step_by(boundary.len().div_ceil(64)) {
            let d = s.sides.iter().find(|h| h.generator == cap)?.normal;
            let mut last: Vec<Hit> = vec![];
            for k in 0..40 {
                let x = add(center, scale(sub(s.point, center), k as f64 / 40.));
                let Ok(hits) = self.section(x, d) else {
                    last.clear();
                    continue;
                };
                let hits = hits
                    .into_iter()
                    .filter(|h| {
                        h.distance.abs() < 2. * radius
                            && (h.generator == cap || h.generator == edge)
                    })
                    .collect::<Vec<_>>();
                for &h in &hits {
                    for &v in &last {
                        if h.generator == v.generator {
                            continue;
                        }
                        let sides = if h.generator == cap { [h, v] } else { [v, h] };
                        let mid = scale(add(h.point, v.point), 0.5);
                        if let Ok(Some(q)) = self.intersect(sides, mid) {
                            if norm(sub(q.point, mid)) < radius {
                                return Some(q);
                            }
                        }
                    }
                }
                last = hits;
            }
        }
        None
    }

    pub(super) fn speed_zero(&self, cap: Hit, h: Hit, window: f64) -> Option<(V, f64)> {
        let Edge(idx) = h.generator else { return None };
        let (Start(f) | End(f)) = cap.generator else {
            return None;
        };
        let e = self.tool.edge(self.edges[idx]);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let t = cap.args[2];
        let pose = self.path.at(t).ok()?;
        let surf = &self.tool.faces()[f].surface;
        let speed = |u| {
            let [a, b] = surf.inverse(c.point(u));
            let (_, du, dv, w, _) = self.contact(f, [a, b, t], pose)?;
            Some(dot(normalised(cross(du, dv))?, w))
        };
        let width = window * (e.t[1] - e.t[0]);
        let mut lo = (h.args[0] - width).max(e.t[0]);
        let mut hi = (h.args[0] + width).min(e.t[1]);
        let sign = speed(lo)?;
        if sign * speed(hi)? >= 0. {
            return None;
        }
        for _ in 0..54 {
            let mid = (lo + hi) * 0.5;
            if speed(mid)? * sign > 0. {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let point = pose.point(c.point(lo));
        Some((point, lo))
    }

    fn rim_corner(&self, s: Seam, border: Seam, other: Seam, reach: f64) -> Option<Junction> {
        let [cap, h] = s.sides;
        let (point, lo) = self.speed_zero(cap, h, 0.001)?;
        let t = cap.args[2];

        if norm(sub(point, s.point)) > reach * 0.01
            || lag(h.args[2], t).abs() > 1e-6 * (self.span[1] - self.span[0])
            || [border, other]
                .iter()
                .any(|q| norm(sub(q.point, point)) > reach)
        {
            return None;
        }
        let mut z = self.untrimmed_boundary(border.sides, point).ok()??;
        if z.sides[1].generator != cap.generator {
            z.sides.swap(0, 1);
        }
        let edge = Hit {
            args: [lo, 0., t],
            point,
            normal: z.sides[1].normal,
            ..h
        };
        let gap = z
            .sides
            .iter()
            .map(|r| norm(sub(r.point, point)))
            .fold(0., f64::max);
        if gap > self.source_threshold() || dot(h.normal, edge.normal) < 0.999 {
            return None;
        }
        Some(Junction {
            point,
            sectors: vec![z.sides[0], z.sides[1], edge],
            gap,
        })
    }

    pub(super) fn rim_path(&self, seed: Seam, reach: f64) -> Vec<Seam> {
        let mut path = vec![seed];
        for sign in [-1., 1.] {
            let mut s = seed;
            let mut ds = reach;
            for _ in 0..512 {
                if let Ok(Some(next)) = self.advance(s, ds * sign) {
                    path.push(next);
                    s = next;
                    ds = (ds * 1.5).min(8. * reach);
                } else if ds > reach * 1e-4 {
                    ds *= 0.5;
                } else {
                    break;
                }
            }
            if sign < 0. {
                path.reverse();
            }
        }
        path
    }

    pub(super) fn close_rims(&self, paths: &mut Vec<Vec<Seam>>, net: &mut Network, reach: f64) {
        let rims = (0..paths.len())
            .filter(|&i| net.ends[i] == [None, None] && paths[i][0].kind == SeamKind::Boundary)
            .collect::<Vec<_>>();
        for &i in &rims {
            if net.ends[i] != [None, None]
                || !paths[i][0]
                    .sides
                    .iter()
                    .all(|q| matches!(q.generator, End(_) | Start(_)))
            {
                continue;
            }
            let mut choices = Vec::new();
            for &k in &rims {
                if i == k || net.ends[k] != [None, None] {
                    continue;
                }
                for side in [0, 1] {
                    let u = EndUse::at(i * 2, side);
                    let [adj, cap] = end_seam(paths, u).sides.map(|h| h.generator);
                    for other in [0, 1] {
                        let v = EndUse::at(k * 2, other);
                        let [edge, b] = end_seam(paths, v).sides.map(|h| h.generator);
                        let Edge(e) = edge else { continue };
                        if adj!=b||![adj,cap].iter().all(|g|matches!(*g,Start(f)|End(f) if self.material_coedge(self.edges[e],f).is_some())){continue;}
                        let close = |a, b| {
                            norm(sub(end_seam(paths, a).point, end_seam(paths, b).point)) < reach
                        };
                        for v in [v, v.opposite()] {
                            if close(u, v) && close(u.opposite(), v.opposite()) {
                                choices.push((u, v, cap, edge));
                            }
                        }
                    }
                }
            }
            let &[(mut u, mut v, cap, edge)] = choices.as_slice() else {
                continue;
            };
            let Some(seed) = self.rim_seed(&paths[i], cap, edge) else {
                continue;
            };
            let path = self.rim_path(seed, reach);
            if path.len() < 3 {
                continue;
            }
            if norm(sub(path[0].point, end_seam(paths, u).point)) > reach {
                u = u.opposite();
                v = v.opposite();
            }
            let mut vertices = net.vertices.clone();
            for (l, s) in [path[0], *path.last().unwrap()].into_iter().enumerate() {
                let Some(j) = self.rim_corner(s, end_seam(paths, u), end_seam(paths, v), reach)
                else {
                    break;
                };
                vertices.push((
                    j,
                    vec![
                        u,
                        EndUse {
                            arc: paths.len(),
                            last: l == 1,
                            side: 0,
                        },
                        v,
                    ],
                ));
                u = u.opposite();
                v = v.opposite();
            }
            if vertices.len() != net.vertices.len() + 2 {
                continue;
            }
            paths.push(path);
            if let Ok(n) = Network::assemble(paths, vertices) {
                if n.clipped(paths).is_ok() {
                    *net = n;
                    continue;
                }
            }
            paths.pop();
        }
    }
}
