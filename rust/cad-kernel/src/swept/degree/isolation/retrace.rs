//! A nearly tangent face crossing may retrace an already sewn smooth
//! contact. Compare continuous lifts in one spatial graph chart. The
//! uncertainty is a geometric budget, never a welding distance.
//! See lean/ContactRetrace.lean.
use super::*;

#[derive(Clone, Copy)]
struct Graph {
    x: [f64; 2],
    // Hermite graph in powers of the normalized axial coordinate.
    c: [I3; 4],
}

impl Graph {
    fn new(a: Seam, b: Seam, k: usize) -> Option<Self> {
        let x = [a.point[k], b.point[k]];
        let width = Iv::point(x[1]) - Iv::point(x[0]);
        if !(width.lo() > 0. && a.tangent[k] * b.tangent[k] > 0.) {
            return None;
        }
        let slope = |s: Seam| scale3(c3(s.tangent), width / Iv::point(s.tangent[k]));
        let d = sub3(c3(b.point), c3(a.point));
        let l = slope(a);
        let r = slope(b);
        let c2 = sub3(sub3(scale3(d, Iv::point(3.)), scale3(l, Iv::point(2.))), r);
        let c3term = sub3(add3(l, r), scale3(d, Iv::point(2.)));
        Some(Self {
            x,
            c: [c3(a.point), l, c2, c3term],
        })
    }
    fn jet(&self, x: Iv) -> (I3, I3) {
        let [a, b, c, d] = self.c;
        let w = Iv::point(self.x[1]) - Iv::point(self.x[0]);
        let t = (x - Iv::point(self.x[0])) / w;
        let y = add3(a, scale3(add3(b, scale3(add3(c, scale3(d, t)), t)), t));
        let dy = add3(
            b,
            scale3(
                add3(scale3(c, Iv::point(2.)), scale3(d, Iv::point(3.) * t)),
                t,
            ),
        );
        (y, dy.map(|v| v / w))
    }
}

// An interval crossing a chart knot takes the hull of both derivatives.
fn reference(graph: &[Graph], x: Iv) -> Option<(I3, I3)> {
    let mut out: Option<(I3, I3)> = None;
    let hull = |a: I3, b: I3| std::array::from_fn(|i| a[i].hull(b[i]));
    let start = graph.partition_point(|g| g.x[1] < x.lo());
    for g in &graph[start..] {
        let [a, _] = g.x;
        if x.hi() < a {
            break;
        }
        let (y, d) = g.jet(x.meet(iv(g.x)));
        out = Some(match out {
            None => (y, d),
            Some((p, v)) => (hull(p, y), hull(v, d)),
        });
    }
    out
}

struct Lift<'a> {
    path: &'a dyn Path,
    source: Support<'a>,
    start: I3,
    step: I3,
}
enum Support<'a> {
    Sheet(&'a Surface),
    Rim(&'a Curve),
}
impl Lift<'_> {
    fn jet(&self, s: Iv) -> Option<(I3, I3)> {
        let [u, v, t] = add3(self.start, scale3(self.step, s));
        let [du, dv, dt] = self.step;
        let m = Pose::from(self.path.motion_jet(t.0?)?);
        let (p, dp) = match self.source {
            Support::Sheet(face) => {
                let patch = face.enclose([u.bounds()?, v.bounds()?]);
                if !patch.proved || !patch.bounded() {
                    return None;
                }
                (
                    patch.at,
                    add3(scale3(patch.d[0], du), scale3(patch.d[1], dv)),
                )
            }
            Support::Rim(edge) => {
                let patch = edge.enclose([u.bounds()?]);
                if !patch.proved || !patch.bounded() {
                    return None;
                }
                (patch.at, scale3(patch.d[0], du))
            }
        };
        Some((m.point(p), add3(matrix(m.r, dp), scale3(m.velocity(p), dt))))
    }
}

struct Tube<'a> {
    graph: &'a [Graph],
    axis: usize,
    x0: Iv,
    dx: Iv,
    limit: Iv,
}

impl Tube<'_> {
    // Compare with the same continuous, order-preserving axial map on
    // every subdivision. Bound the difference, not two independent boxes
    // of model-sized coordinates.
    fn covers(
        &self,
        jet: &impl Fn(Iv) -> Option<(I3, I3)>,
        [a, b]: Span,
        depth: u8,
        fuel: &mut usize,
    ) -> Option<()> {
        *fuel = fuel.checked_sub(1)?;
        let mid = 0.5 * (a + b);
        let s = Iv::new(a, b);
        let h = Iv::point(mid);
        let (p, _) = jet(h)?;
        let (_, v) = jet(s)?;
        let (q, _) = reference(self.graph, self.x0 + self.dx * h)?;
        let (_, d) = reference(self.graph, self.x0 + self.dx * s)?;
        let error = add3(sub3(p, q), scale3(sub3(v, scale3(d, self.dx)), s - h));
        let norm2 = error.into_iter().fold(Iv::point(0.), |r, x| r + x.square());
        if v[self.axis].lo() > 0. && norm2.hi() < self.limit.lo() {
            return Some(());
        }
        if depth == 0 {
            return None;
        }
        self.covers(jet, [a, mid], depth - 1, fuel)?;
        self.covers(jet, [mid, b], depth - 1, fuel)
    }
}

fn ascending(path: &[Seam], k: usize) -> Option<Vec<Seam>> {
    let mut p = path.to_vec();
    if p.first()?.point[k] > p.last()?.point[k] {
        p.reverse()
    }
    p.windows(2)
        .all(|w| w[0].point[k] < w[1].point[k])
        .then_some(p)
}

impl Envelope<'_> {
    // Solve each incident contact separately in the crossing's section.
    // The material parameters and visit times need not be identical.
    fn rim_lifts(&self, q: Seam, edge: usize, faces: [usize; 2]) -> Option<[Hit; 4]> {
        let [a, b] = q.sides;
        let t = 0.5 * (a.args[2] + b.args[2]);
        let e = self.tool.edge(self.edges[edge]);
        let (u, _) = boundary::nearest(e, self.pose(t)?.inverse().point(q.point))?;
        let tol = self.source_threshold();
        let mut lifts = [a, b, a, b];
        for (k, j) in faces.into_iter().enumerate() {
            let h = q.sides[k];
            let m = self.pose(h.args[2])?;
            let (_, dist) = boundary::nearest(e, m.inverse().point(q.point))?;
            let r = self
                .section_contact(edge, [u, t], j, None, Some(q.point), Some(q.tangent))
                .ok()??;
            if !(h.generator == Face(j)
                && dist <= tol
                && self.contact_theta(h)? > 0.
                && norm(sub(h.point, q.point)) <= tol
                && norm(sub(r.point, q.point)) <= tol
                && norm(sub(h.normal, r.sides[1].normal)) < 1e-5
                && dot(q.tangent, r.tangent).abs() > 0.99999
                && (h.args[2] - r.sides[0].args[2]).abs() < 1e-7 * (self.span[1] - self.span[0]))
            {
                return None;
            }
            lifts[k + 2] = r.sides[0];
        }
        Some(lifts)
    }

    pub(in crate::swept::degree) fn contact_retrace(
        &self,
        branch: &[Seam],
        owner: &[Seam],
    ) -> Option<()> {
        let Trajectory::General(path) = self.path else {
            return None;
        };
        let [Face(i), Face(j)] = branch.first()?.sides.map(|h| h.generator) else {
            return None;
        };
        if i == j || branch.len() < 2 || owner.len() < 2 {
            return None;
        }
        let mut shared = self
            .tool
            .faces()
            .get(i)?
            .loops
            .iter()
            .flatten()
            .filter(|co| {
                self.tool
                    .edge_uses(co.edge)
                    .iter()
                    .any(|u| u.face.index() == j)
            });
        let id = shared.next()?.edge;
        if shared.next().is_some() {
            return None;
        }
        let EdgeCurve::Curve(c) = &self.tool.edge(id).curve else {
            return None;
        };
        let chord = sub(branch.last()?.point, branch[0].point);
        let k = (0..3).max_by(|&a, &b| chord[a].abs().total_cmp(&chord[b].abs()))?;
        let tol = self.source_threshold();
        if chord[k].abs() <= tol {
            return None;
        }
        let x = ascending(branch, k)?;
        let y = ascending(owner, k)?;
        let lo = y.first()?.point[k];
        let hi = y.last()?.point[k];
        if x[0].point[k] < lo - tol || x.last()?.point[k] > hi + tol {
            return None;
        }
        let mut graph = Vec::new();
        let mut visits = Vec::new();
        for pair in y.windows(2) {
            if pair[1].point[k] < x[0].point[k] || pair[0].point[k] > x.last()?.point[k] {
                continue;
            }
            let mut bracket = [[0.; 2]; 2];
            for (end, q) in pair.iter().enumerate() {
                let [a, b] = q.sides;
                if q.kind != SeamKind::Smooth
                    || !([a.generator, b.generator] == [Face(i), Face(j)]
                        || [a.generator, b.generator] == [Face(j), Face(i)])
                    || a.args[2] != b.args[2]
                {
                    return None;
                }
                let p = self.pose(a.args[2])?.inverse().point(q.point);
                let (u, d) = boundary::nearest(self.tool.edge(id), p)?;
                bracket[end] = [u, a.args[2]];
                if !(d <= tol) {
                    return None;
                }
            }
            visits.push(bracket);
            graph.push(Graph::new(pair[0], pair[1], k)?);
        }
        let [[u0, t0], [u1, t1]] = *visits.first()?;
        let du = u1 - u0;
        let dt = t1 - t0;
        if !visits
            .iter()
            .all(|&[[a, b], [c, d]]| (c - a) * du > 0. && (d - b) * dt > 0.)
        {
            return None;
        }
        let mut fuel = 131072;
        let mut prior: Option<(Seam, [Hit; 4])> = None;
        for q in x {
            if q.kind != SeamKind::Crossing {
                return None;
            }
            let lift = self.rim_lifts(q, id.index(), [i, j])?;
            // Coincident world-space curves can belong to different visits.
            // Require the same time bracket and solve back from the
            // retained material chart independently of the new seed.
            let z = q.point[k].clamp(lo, hi);
            let n = graph.partition_point(|g| g.x[1] < z);
            let [[ua, ta], [ub, tb]] = *visits.get(n)?;
            let [l, r] = graph[n].x;
            let f = (z - l) / (r - l);
            let seed = [ua + f * (ub - ua), ta + f * (tb - ta)];
            let eps = 1e-7 * (self.span[1] - self.span[0]);
            for (h, face) in lift[2..].iter().zip([i, j]) {
                let back = self
                    .section_contact(id.index(), seed, face, None, Some(q.point), Some(q.tangent))
                    .ok()??;
                let t = h.args[2];
                if !(ta.min(tb) - eps <= t
                    && t <= ta.max(tb) + eps
                    && norm(sub(back.point, h.point)) <= tol
                    && (back.sides[0].args[2] - t).abs() <= eps
                    && norm(sub(c.point(back.sides[0].args[0]), c.point(h.args[0]))) <= tol)
                {
                    return None;
                }
            }
            if let Some((prev, old)) = prior {
                if !(0..4).all(|r| (lift[r].args[2] - old[r].args[2]) * dt > 0.)
                    || !(2..4).all(|r| (lift[r].args[0] - old[r].args[0]) * du > 0.)
                {
                    return None;
                }
                let g = Graph::new(prev, q, k)?;
                let [a, b] = g.x.map(|z| z.clamp(lo, hi));
                if a >= b {
                    return None;
                }
                let tube = Tube {
                    graph: &graph,
                    axis: k,
                    x0: Iv::point(a),
                    dx: Iv::point(b) - Iv::point(a),
                    limit: Iv::point(0.5 * tol).square(),
                };
                let start = Iv::point(g.x[0]);
                let step = Iv::point(g.x[1]) - start;
                tube.covers(
                    &|s| {
                        let (p, d) = g.jet(start + step * s);
                        Some((p, scale3(d, step)))
                    },
                    [0., 1.],
                    10,
                    &mut fuel,
                )?;
                for (l, r) in old.into_iter().zip(lift) {
                    let source = match r.generator {
                        Face(f) => Support::Sheet(&self.tool.faces()[f].surface),
                        Edge(_) => Support::Rim(c),
                        _ => return None,
                    };
                    let line = Lift {
                        path: path.as_ref(),
                        source,
                        start: c3(l.args),
                        step: sub3(c3(r.args), c3(l.args)),
                    };
                    tube.covers(&|s| line.jet(s), [0., 1.], 10, &mut fuel)?;
                }
            }
            prior = Some((q, lift));
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn straight(a: f64, b: f64) -> Graph {
        Graph {
            x: [a, b],
            c: [c3([a, 0., 0.]), c3([b - a, 0., 0.]), zero(), zero()],
        }
    }

    fn tube(graph: &[Graph]) -> Tube<'_> {
        Tube {
            graph,
            axis: 0,
            x0: Iv::point(0.),
            dx: Iv::point(1.),
            limit: Iv::point(0.125).square(),
        }
    }

    #[test]
    fn closed_cover_across_a_station_needs_every_child() {
        let parts = [straight(0., 0.375), straight(0.375, 1.)];
        let line = |s: Iv| Some(([s, Iv::point(0.01), Iv::point(0.)], c3([1., 0., 0.])));
        assert!(tube(&parts).covers(&line, [0., 1.], 10, &mut 100).is_some());
        assert!(tube(&parts).covers(&line, [0., 1.], 10, &mut 0).is_none());
        // Equal endpoints and midpoint still permit an interior excursion.
        let bowed = |s: Iv| {
            let y = Iv::point(4.) * s * (s - Iv::point(0.5)) * (s - Iv::point(1.));
            let dy = Iv::point(12.) * s * (s - Iv::point(1.)) + Iv::point(2.);
            Some(([s, y, Iv::point(0.)], [Iv::point(1.), dy, Iv::point(0.)]))
        };
        assert!(tube(&parts)
            .covers(&bowed, [0., 1.], 10, &mut 100)
            .is_none());
    }

    #[test]
    fn reversal_is_rejected_even_inside_tolerance() {
        let parts = [straight(0., 1.)];
        let mut t = tube(&parts);
        t.limit = Iv::point(100.);
        let back = |s: Iv| {
            Some((
                [Iv::point(1.) - s, Iv::point(0.), Iv::point(0.)],
                c3([-1., 0., 0.]),
            ))
        };
        assert!(t.covers(&back, [0., 1.], 6, &mut 100).is_none());
    }
}
