//! Continue from a single exposed end to the first event in a
//! monotone material chart. See OneSided.lean.
use super::*;
use crate::{enclose::Enclosed, geom::Curve, topo::EdgeId};
use Generator::{End, Face, Start};
use SeamKind::{Boundary, Cap, Crossing};

fn outgoing(s: Seam, u: EndUse) -> V {
    scale(s.tangent, if u.last { 1. } else { -1. })
}

// A global closest-point iteration can step across a knot onto a
// different parameterization. Isolate the section on each span and
// require a nonzero projected derivative throughout the bracket.
fn section(c: &Curve, range: [f64; 2], x: V, axis: V, tol: f64) -> Option<f64> {
    let mut cuts = c.breaks(range);
    cuts.insert(0, range[0]);
    cuts.push(range[1]);
    let mut found = None;
    let value = |t| dot(sub(c.point(t), x), axis);
    for w in cuts.windows(2) {
        let (mut a, mut b) = (w[0], w[1]);
        let (l, r) = (value(a), value(b));
        if l.min(r) > tol || l.max(r) < -tol {
            continue;
        }
        // Narrow the sign bracket before enclosing the derivative.
        // A broad enclosure can straddle zero at an adjacent knot.
        for _ in 0..10 {
            let t = (a + b) * 0.5;
            if (value(t) < 0.) == (r > l) {
                a = t
            } else {
                b = t
            }
        }
        let patch = c.enclose([[a, b]]);
        let [u, v, z] = patch.d[0];
        let slope = u.times(axis[0]) + v.times(axis[1]) + z.times(axis[2]);
        if !patch.proved || !(slope.lo() > 0. || slope.hi() < 0.) {
            continue;
        }
        for _ in 0..46 {
            let t = (a + b) * 0.5;
            if (value(t) < 0.) == (r > l) {
                a = t;
            } else {
                b = t;
            }
        }
        let t = (a + b) * 0.5;
        if norm(sub(c.point(t), x)) > tol {
            continue;
        }
        if found.is_some_and(|q: f64| (q - t).abs() > 1e-12 * (range[1] - range[0])) {
            return None;
        }
        found = Some(t);
    }
    found
}

impl Envelope<'_> {
    fn cap_edge(&self, s: Seam) -> Option<(EdgeId, f64)> {
        let [a, b] = s.sides;
        let (i, j) = match (a.generator, b.generator) {
            (Start(i), Start(j)) | (End(i), End(j)) => (i, j),
            _ => return None,
        };
        let m = self.path.at(a.args[2]).ok()?.inverse();
        let p = m.point(s.point);
        let axis = m.vector(s.tangent);
        let mut choices = self.tool.faces()[i]
            .loops
            .iter()
            .flatten()
            .filter_map(|co| {
                self.material_coedge(co.edge, j)?;
                let e = self.tool.edge(co.edge);
                let EdgeCurve::Curve(c) = &e.curve else {
                    return None;
                };
                Some((co.edge, section(c, e.t, p, axis, self.source_threshold())?))
            });
        let hit = choices.next()?;
        choices.next().is_none().then_some(hit)
    }

    fn cap_sample(&self, s: Seam, id: EdgeId, u: f64) -> Option<Seam> {
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let pose = self.path.at(s.sides[0].args[2]).ok()?;
        let (x, du) = c.d1(u);
        let point = pose.point(x);
        let mut sides = s.sides;
        for h in &mut sides {
            let (Start(i) | End(i)) = h.generator else {
                return None;
            };
            let f = &self.tool.faces()[i];
            let pc = &self.material_coedge(id, i)?.pcurve;
            let uv = pc.at(u, e, &f.surface, self.tool.vertices());
            h.args = [uv[0], uv[1], h.args[2]];
            h.point = pose.point(f.surface.point(uv));
            h.normal = scale(
                pose.vector(f.surface.normal(uv)?),
                if f.reversed { -1. } else { 1. },
            );
            h.distance = 0.;
            if norm(sub(h.point, point)) > self.source_threshold() {
                return None;
            }
        }
        if norm(sub(sides[0].point, sides[1].point)) > self.source_threshold() {
            return None;
        }
        Some(Seam {
            kind: Boundary,
            point,
            tangent: normalised(pose.vector(du))?,
            sides,
        })
    }

    // Only the initiating end supplies the axis, source edge and
    // direction. A sewn end or an interior station blocks a later hit.
    fn first_forward(&self, paths: &[Vec<Seam>], u: EndUse) -> Option<(EndUse, f64)> {
        let s = end_seam(paths, u);
        let axis = outgoing(s, u);
        let pair = s.sides.map(|h| h.generator);
        let tol = self.source_threshold();
        let mut stops = vec![];
        for (i, p) in paths.iter().enumerate() {
            if p[0].kind != s.kind {
                continue;
            }
            let sides = p[0].sides.map(|h| h.generator);
            let swap = usize::from(sides[0] != pair[0]);
            if sides[swap] != pair[0] || sides[1 - swap] != pair[1] {
                continue;
            }
            for (k, &q) in p.iter().enumerate() {
                if i == u.arc && k == usize::from(u.last) * (p.len() - 1) {
                    continue;
                }
                let d = sub(q.point, s.point);
                let x = dot(d, axis);
                if x <= 0. || x > self.size * 0.04 || dot(d, d) > x * x + (0.08 * x + tol).powi(2) {
                    continue;
                }
                stops.push((x, i, k, swap));
            }
        }
        stops.sort_by(|a, b| a.0.total_cmp(&b.0));
        let &(len, i, k, side) = stops.first()?;
        if len <= 64. * tol || i == u.arc || (k != 0 && k + 1 != paths[i].len()) {
            return None;
        }
        // Reject competing trace ends, including already attached ends.
        if stops
            .iter()
            .skip(1)
            .any(|&(x, j, _, _)| j != i && x <= len + 2. * tol)
        {
            return None;
        }
        let v = EndUse {
            arc: i,
            last: k != 0,
            side,
        };
        let b = end_seam(paths, v);
        if dot(outgoing(b, v), axis) > -0.98 {
            return None;
        }
        Some((v, len))
    }

    fn first_stop(&self, paths: &[Vec<Seam>], u: EndUse) -> Option<(EndUse, Vec<Seam>)> {
        let s = end_seam(paths, u);
        let axis = outgoing(s, u);
        if s.kind == SeamKind::Smooth {
            let (v, _) = self.first_forward(paths, u)?;
            if self.first_forward(paths, v)?.0 != u {
                return None;
            }
            return Some((v, self.near_smooth_arc(s, end_seam(paths, v))?));
        }
        let (id, start) = self.cap_edge(s)?;
        let (v, len) = self.first_forward(paths, u)?;
        let b = end_seam(paths, v);
        let (target, end) = self.cap_edge(b)?;
        if target != id {
            return None;
        }
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let pose = self.path.at(s.sides[0].args[2]).ok()?;
        let d = scale(pose.inverse().vector(axis), (end - start).signum());
        let patch = c.enclose([[start.min(end), start.max(end)]]);
        let [x, y, z] = patch.d[0];
        if !patch.proved || (x.times(d[0]) + y.times(d[1]) + z.times(d[2])).lo() <= 0. {
            return None;
        }
        let n = ((len / (self.size * 0.001)).ceil() as usize).max(8);
        let mut arc = vec![];
        let mut prev = 0.;
        for k in 1..n {
            let mut q = self.cap_sample(s, id, start + (end - start) * (k as f64 / n as f64))?;
            let t = dot(sub(q.point, s.point), axis);
            if !(t > prev && t < len)
                || t - prev > 2. * len / n as f64
                || dot(q.tangent, axis).abs() < 0.98
            {
                return None;
            }
            prev = t;
            q.tangent = scale(q.tangent, dot(q.tangent, axis).signum());
            arc.push(q);
        }
        if len - prev > 2. * len / n as f64 {
            return None;
        }
        Some((v, arc))
    }

    fn exposed_arm(&self, arc: &[Seam]) -> bool {
        let tol = self.source_threshold();
        let source = self
            .theta_source
            .get_or_init(|| crate::query::Located::new(self.tool, tol * 0.001));
        if arc.first().is_some_and(|s| s.kind == SeamKind::Smooth) {
            // Both incident sheets must keep their transverse order.
            let order = crate::util::par::map_in_order(arc, |&q| self.exposed_order(q));
            return order[0].is_some() && order.iter().all(|k| *k == order[0]);
        }
        crate::util::par::map_in_order(arc, |&q| {
            (if q.kind == Crossing {
                self.visible_crossing(q, q.tangent, None)
            } else {
                self.visible_join(q)
            })
            .ok()
            .flatten()
            .is_some()
                && matches!(
                    crate::swept::member::Depth::default().cover(
                        source,
                        self.path,
                        self.span,
                        q.point,
                        8. * tol,
                        q.sides[0].args[2]
                    ),
                    Ok(None)
                )
        })
        .into_iter()
        .all(|ok| ok)
    }

    // An encounter with a source seam can be solved before a second
    // trace has been found. The unknowns are the free coordinate of
    // the cut and time. The second row fixes time for a cap, or the
    // signed height over the independent sheet for a crossing.
    fn cut_root(&self, s: Seam, axis: usize, cut: f64, range: [f64; 2]) -> Option<Seam> {
        let [mut a, mut b] = s.sides;
        let Face(i) = a.generator else { return None };
        let j = 1 - axis;
        a.args[axis] = cut;
        for _ in 0..12 {
            let t = a.args[2];
            if !(range[0]..=range[1]).contains(&a.args[j])
                || !(self.span[0]..=self.span[1]).contains(&t)
            {
                return None;
            }
            let m = self.path.at(t).ok()?;
            let (p, du, dv, w, grad) = self.contact(i, a.args, m)?;
            let x = m.point(p);
            let n = cross(du, dv);
            let g = dot(n, w);
            a.point = x;
            a.normal = scale(
                m.vector(normalised(n)?),
                if self.tool.faces()[i].reversed {
                    -1.
                } else {
                    1.
                },
            );
            if dot(a.normal, s.sides[0].normal) < 0.98 {
                return None;
            }
            let (h, hu, ht) = if s.kind == Cap {
                let dt = t - b.args[2];
                b = Hit {
                    generator: b.generator,
                    ..a
                };
                (dt, 0., 1.)
            } else {
                b = self.solve(
                    &index::Seed::local(self, b.generator)?,
                    Line::new(x, b.normal)?,
                    b.args,
                )?;
                (
                    dot(sub(x, b.point), b.normal),
                    dot(m.vector([du, dv][j]), b.normal),
                    dot(m.vector(w), b.normal),
                )
            };
            let det = grad[j] * ht - grad[2] * hu;
            if det.abs() <= 1e-10 * (grad[j].abs() * ht.abs() + grad[2].abs() * hu.abs())
                || !det.is_finite()
            {
                return None;
            }
            // On short spline spans normal speed can jitter at roundoff.
            // Also accept a small angular residual when both parts of
            // the correction independently fit the spatial tolerance.
            let step_u = (g * ht - grad[2] * h) / det;
            let step_t = (grad[j] * h - g * hu) / det;
            let stationary = g.abs() <= 1e-10 * norm(n) * norm(w)
                && norm([du, dv][j]) * step_u.abs() + norm(w) * step_t.abs() <= self.tol;
            if (g.abs() <= self.tol * norm(n) || stationary)
                && h.abs() <= self.tol
                && norm(sub(x, b.point)) <= 8. * self.tol
            {
                if s.sides.iter().zip([a, b]).any(|(l, r)| {
                    dot(l.normal, r.normal) < 0.98
                        || (l.args[2] - r.args[2]).abs() > 0.001 * (self.span[1] - self.span[0])
                }) {
                    return None;
                }
                if s.kind == Crossing
                    && (a.args[2] - b.args[2]) * (s.sides[0].args[2] - s.sides[1].args[2]) <= 0.
                {
                    return None;
                }
                return Some(Seam {
                    point: x,
                    sides: [a, b],
                    ..s
                });
            }
            a.args[j] -= step_u;
            a.args[2] -= step_t;
        }
        None
    }

    // Require a topological cut (opposite uses of the same edge).
    // A coincident surface position alone does not establish identity.
    fn arrival(&self, s: Seam, dir: V, reach: f64) -> Option<(EdgeId, usize, Seam)> {
        use crate::topo::Pcurve;
        let [a, b] = s.sides;
        let Face(i) = a.generator else { return None };
        if s.kind == Cap && !matches!(b.generator,Start(k)|End(k) if k==i) {
            return None;
        }
        if s.kind == Crossing
            && (a.args[2] - b.args[2]).abs() < 1e-6 * (self.span[1] - self.span[0])
        {
            return None;
        }
        let f = &self.tool.faces()[i];
        let domain = &self.domains[i];
        let mut found = None;
        for c in f.loops.iter().flatten() {
            let Pcurve::Line { a: p, b: q } = c.pcurve else {
                continue;
            };
            for k in 0..2 {
                let j = 1 - k;
                let lo = domain.lo[k];
                let hi = domain.hi[k];
                if p[k] != q[k]
                    || (p[k] != lo && p[k] != hi)
                    || (a.args[k] - p[k]).abs() > 0.01 * (hi - lo)
                {
                    continue;
                }
                let opposite = if p[k] == lo { hi } else { lo };
                let paired = f.loops.iter().flatten().any(|other| {
                    let Pcurve::Line { a: x, b: y } = other.pcurve else {
                        return false;
                    };
                    other.edge == c.edge
                        && other.reversed != c.reversed
                        && x[k] == opposite
                        && y[k] == opposite
                        && x[j] == p[j]
                        && y[j] == q[j]
                });
                if !paired {
                    continue;
                }
                let Some(root) = self.cut_root(s, k, p[k], [p[j].min(q[j]), p[j].max(q[j])]) else {
                    continue;
                };
                let d = sub(root.point, s.point);
                if norm(d) > reach
                    || dot(d, dir) < 0.98 * norm(d)
                    || norm(d) < self.source_threshold()
                {
                    continue;
                }
                if found.is_some() {
                    return None;
                }
                found = Some((c.edge, k, root));
            }
        }
        found
    }

    fn through_cuts(&self, paths: &mut [Vec<Seam>], mut net: Network, reach: f64) -> Network {
        let mut stops = vec![];
        for k in 0..paths.len() * 2 {
            if net.ends[k / 2][k % 2].is_some() {
                continue;
            }
            for side in 0..2 {
                let u = EndUse::at(k, side);
                let s = end_seam(paths, u);
                if !matches!(s.kind, Cap | Crossing) {
                    continue;
                }
                if let Some((id, axis, root)) = self.arrival(s, outgoing(s, u), reach) {
                    stops.push((u, id, axis, root));
                }
            }
        }
        let tol = self.source_threshold();
        let matching = |i: usize| {
            let (u, id, k, a) = stops[i];
            let mut candidates = stops.iter().enumerate().filter(|(_, &(v, other, j, b))| {
                u.arc != v.arc
                    && id == other
                    && k == j
                    && a.kind == b.kind
                    && a.sides[0].args[k] != b.sides[0].args[k]
                    && norm(sub(a.point, b.point)) <= tol
                    && a.sides.iter().zip(b.sides).all(|(x, y)| {
                        x.generator == y.generator
                            && (x.args[2] - y.args[2]).abs() <= 1e-8 * (self.span[1] - self.span[0])
                            && norm(sub(x.normal, y.normal)) <= 1e-6
                            && norm(sub(x.point, y.point)) <= tol
                    })
            });
            let (j, _) = candidates.next()?;
            candidates.next().is_none().then_some(j)
        };
        for (i, &(u, _, _, a)) in stops.iter().enumerate() {
            let Some(j) = matching(i) else { continue };
            if j <= i || matching(j) != Some(i) {
                continue;
            }
            let (v, _, _, b) = stops[j];
            if [u, v].iter().any(|z| {
                net.ends[z.arc][z.last as usize].is_some()
                    || stops.iter().filter(|p| p.0.end() == z.end()).count() != 1
            }) {
                continue;
            }
            let mut arms = vec![];
            for (z, r) in [(u, a), (v, b)] {
                let s = end_seam(paths, z);
                let d = sub(r.point, s.point);
                let p = add(s.point, scale(d, 0.5));
                let station = if s.kind == Cap {
                    self.cap_station(s.sides[1], p).ok().flatten().map(|mut q| {
                        q.sides.swap(0, 1);
                        q
                    })
                } else {
                    let axis = scale(
                        unit(d),
                        dot(cross(s.sides[0].normal, s.sides[1].normal), d).signum(),
                    );
                    self.untrimmed_crossing(s.sides, p, axis)
                };
                let Some(mut q) = station else { break };
                if norm(sub(q.point, p)) > 0.03 * norm(d)
                    || dot(q.tangent, s.tangent).abs() < 0.98
                    || !self.exposed_arm(&[q])
                {
                    break;
                }
                q.tangent = scale(q.tangent, dot(q.tangent, s.tangent).signum());
                arms.push((z, vec![q, r]));
            }
            if arms.len() != 2 {
                continue;
            }
            let mut vertices = net.vertices.clone();
            let gap = a
                .sides
                .into_iter()
                .chain(b.sides)
                .map(|h| norm(sub(h.point, a.point)))
                .fold(0., f64::max);
            if gap > tol {
                continue;
            }
            vertices.push((
                Junction {
                    point: a.point,
                    sectors: a.sides.to_vec(),
                    gap,
                },
                vec![u, v.other()],
            ));
            if let Ok(next) = Network::assemble(paths, vertices) {
                for (z, mut part) in arms {
                    interior::extend_path(paths, z, &mut part)
                }
                net = next;
            }
        }
        net
    }
    pub(super) fn one_sided(
        &self,
        paths: &mut [Vec<Seam>],
        mut net: Network,
        reach: f64,
    ) -> Network {
        net = self.through_cuts(paths, net, reach);
        for i in 0..paths.len() * 2 {
            let u = EndUse::at(i, 0);
            if net.ends[u.arc][u.last as usize].is_some()
                || !matches!(end_seam(paths, u).kind, Boundary | SeamKind::Smooth)
            {
                continue;
            }
            let Some((v, arc)) = self.first_stop(paths, u) else {
                continue;
            };
            if net.ends[v.arc][v.last as usize].is_some() || !self.exposed_arm(&arc) {
                continue;
            }
            let n = arc.len() / 2;
            let mid = arc[n];
            let mut vertices = net.vertices.clone();
            vertices.push((
                Junction {
                    point: mid.point,
                    sectors: mid.sides.to_vec(),
                    gap: norm(sub(mid.sides[0].point, mid.sides[1].point)),
                },
                vec![u, v.other()],
            ));
            if let Ok(next) = Network::assemble(paths, vertices) {
                interior::extend_path(paths, u, &mut arc[..=n].to_vec());
                interior::extend_path(paths, v, &mut arc[n..].iter().rev().copied().collect());
                net = next;
            }
        }
        net
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn translation(direction: V) -> Trajectory {
        Trajectory::bezier_tumble(
            [0.; 3],
            std::array::from_fn(|i| scale(direction, i as f64 / 3.)),
            [0.; 3],
        )
        .unwrap()
    }

    #[test]
    fn first_exposed_interval_on_a_split_rim() {
        let tool = crate::build::block([-1.; 3], [1.; 3]).unwrap();
        let motion = translation([2., 2., 2.]);
        let env = Envelope::new(&tool, &motion, [0., 1.], 16).unwrap();
        let (i, e) = tool
            .edges()
            .iter()
            .enumerate()
            .find(|(_, e)| {
                e.v.iter().all(|&v| {
                    let [x, y, _] = tool.vertex(v).point();
                    x == -1. && y == -1.
                })
            })
            .unwrap();
        let id = env.edges[i];
        let uses = tool.edge_uses(id);
        let dummy = |k: usize| Hit {
            generator: Start(uses[k].face.index()),
            args: [0.; 3],
            point: [0.; 3],
            normal: [0.; 3],
            distance: 0.,
        };
        let seed = Seam {
            kind: Boundary,
            sides: [dummy(0), dummy(1)],
            tangent: [0.; 3],
            point: [0.; 3],
        };
        let sample = |f: f64| {
            env.cap_sample(seed, id, e.t[0] + f * (e.t[1] - e.t[0]))
                .unwrap()
        };
        let mut paths = vec![
            vec![sample(0.1), sample(0.4)],
            vec![sample(0.41), sample(0.42)],
            vec![sample(0.43), sample(0.8)],
        ];
        let u = EndUse::at(1, 0);
        let mut tied = paths.clone();
        tied.push(paths[1].clone());
        assert!(env.first_stop(&tied, u).is_none());
        let (v, arc) = env.first_stop(&paths, u).unwrap();
        assert_eq!(v.arc, 1);
        assert!(arc.iter().all(|s| s.point[0] == -1. && s.point[1] == -1.));
        let net = Network::assemble(&paths, vec![]).unwrap();
        let net = env.one_sided(&mut paths, net, 0.01);
        assert_eq!(net.vertices.len(), 2);
        assert!(net.ends[1].iter().all(Option::is_some));
        net.clipped(&paths).unwrap();
    }

    #[test]
    fn cap_arrival_needs_only_one_side() {
        let tool = crate::build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let f = &tool.faces()[0].surface;
        let (point, du, dv) = f.d1([0., 0.]);
        let motion = translation(add(du, dv));
        let env = Envelope::new(&tool, &motion, [0., 1.], 16).unwrap();
        let sample = |u: f64| {
            let v = -u.sin().atan();
            let x = f.point([u, v]);
            let cap = Hit {
                generator: Start(0),
                args: [u, v, 0.],
                point: x,
                normal: x,
                distance: 0.,
            };
            let mut s = env.cap_station(cap, x).unwrap().unwrap();
            s.sides.swap(0, 1);
            s.tangent = scale(s.tangent, dot(s.tangent, sub(point, x)).signum());
            s
        };
        let a = sample(0.001);
        let (_, _, root) = env.arrival(a, a.tangent, 0.01).unwrap();
        assert!(norm(sub(root.point, point)) < 1e-9);
        assert!(env.arrival(a, scale(a.tangent, -1.), 0.01).is_none());
        let mut paths = vec![vec![sample(0.01), a]];
        let net = Network::assemble(&paths, vec![]).unwrap();
        assert!(env.through_cuts(&mut paths, net, 0.01).vertices.is_empty());
        let high = std::f64::consts::TAU;
        paths.push(vec![sample(high - 0.01), sample(high - 0.001)]);
        let net = Network::assemble(&paths, vec![]).unwrap();
        let net = env.through_cuts(&mut paths, net, 0.01);
        assert_eq!(net.vertices.len(), 1);
        assert!(norm(sub(net.vertices[0].0.point, point)) < 1e-9);
    }

    #[test]
    fn section_stays_on_its_knot_span() {
        let spline = crate::nurbs::BSpline::new(
            2,
            vec![0., 0., 0., 1., 1., 2., 2., 2.],
            vec![
                [0., 0., 0.],
                [5., 0., 0.],
                [10., 0., 0.],
                [10.01, 0., 0.],
                [10.02, 0.02, 0.],
            ],
        )
        .unwrap();
        let c = Curve::BSpline(std::sync::Arc::new(spline));
        for t in [0.98, 1.02] {
            let p = c.point(t);
            for d in [1., -1.] {
                let u = section(&c, [0., 2.], p, [d, 0., 0.], 1e-9).unwrap();
                assert!((u - t).abs() < 1e-10);
            }
        }
        assert!(section(&c, [0., 1.], [9., 0., 0.], [0., 1., 0.], 1e-9).is_none());
    }

    #[test]
    fn independent_return_at_a_cut() {
        let ball = |p| crate::build::sphere(p, [0., 0., 1.], 1.).unwrap();
        let first = ball([0.; 3]);
        let (x, a, b) = first.faces()[0].surface.d1([0., 0.]);
        let dir = unit(add(a, b));
        let velocity = scale(dir, 8.);
        let centre = sub(x, scale(dir, 4.2));
        let tool = first.joined(&ball(centre));
        let motion = translation(velocity);
        let env = Envelope::new(&tool, &motion, [0., 1.], 16).unwrap();
        let target = add(x, scale(velocity, 0.6));
        let [u, v] = tool.faces()[1].surface.inverse(sub(target, velocity));
        let moving = Hit {
            generator: Face(0),
            args: [0.0001, -0.0001, 0.59999],
            point: target,
            normal: x,
            distance: 0.,
        };
        let cap = Hit {
            generator: End(1),
            args: [u, v, 1.],
            point: target,
            normal: dir,
            distance: 0.,
        };
        let s = Seam {
            kind: Crossing,
            sides: [moving, cap],
            point: target,
            tangent: unit(cross(x, dir)),
        };
        let root = env.cut_root(s, 0, 0., [-1., 1.]).unwrap();
        assert!(norm(sub(root.point, target)) < 1e-9);
        assert!((root.sides[0].args[2] - 0.6).abs() < 1e-10);
        assert_eq!(root.sides[1].args[2], 1.);
    }
}
