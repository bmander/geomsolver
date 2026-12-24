//! Continue a crossing through two uses of the same material edge
//! on a single face. The face need not advertise a period.
//! See lean/ChartSeam.lean.
use super::*;
use crate::topo::{Coedge, Pcurve};
use Generator::Face;
use SeamKind::Crossing;

// Straight isoparametric coedge. Its free coordinate need not be
// normalized, or increasing with the material edge parameter.
#[derive(Clone, Copy)]
struct Cut {
    fixed: usize,
    value: f64,
    span: [f64; 2],
}

fn cut(c: &Coedge) -> Option<Cut> {
    let Pcurve::Line { a, b } = c.pcurve else {
        return None;
    };
    let fixed = (0..2).find(|&k| a[k] == b[k] && a[1 - k] != b[1 - k])?;
    Some(Cut {
        fixed,
        value: a[fixed],
        span: [a[1 - fixed], b[1 - fixed]],
    })
}

fn correction([g, h]: [f64; 2], [gs, gt]: [f64; 2], [hs, ht]: [f64; 2]) -> Option<[f64; 2]> {
    let det = gs * ht - gt * hs;
    if !det.is_finite() || det.abs() <= 1e-8 * ((gs * ht).abs() + (gt * hs).abs()) {
        return None;
    }
    Some([(ht * g - gt * h) / det, (gs * h - hs * g) / det])
}

impl Envelope<'_> {
    // Continue in the coordinate transverse to the cut. The two unknowns
    // are the along-cut coordinate and time. Projecting onto the other
    // chart's current normal eliminates both of its tangent rates.
    fn chart_station(&self, seed: Seam, fixed: usize, value: f64) -> Option<Seam> {
        let [mut a, mut b] = seed.sides;
        let Face(i) = a.generator else { return None };
        let f = &self.tool.faces()[i];
        let k = 1 - fixed;
        a.args[fixed] = value;
        let tol = crate::geom::tolerance(self.size);
        for _ in 0..12 {
            let t = a.args[2];
            let d = &self.domains[i];
            if !(self.span[0] < t && t < self.span[1])
                || !(0..2).all(|j| (d.lo[j]..=d.hi[j]).contains(&a.args[j]))
            {
                return None;
            }
            let m = self.pose(t)?;
            let (p, x, y, w, grad) = self.contact(i, a.args, m)?;
            let n = cross(x, y);
            let pt = m.point(p);
            b = self.lift(b, pt, b.normal)?;
            let diff = sub(pt, b.point);
            let g = dot(n, w);
            let along = [x, y][k];
            let project = |z| dot(m.vector(z), b.normal);
            let [ds, dt] = correction(
                [g, dot(diff, b.normal)],
                [grad[k], grad[2]],
                [project(along), project(w)],
            )?;
            if norm(diff) < self.tol * 4.
                && g.abs() < tol * norm(n)
                && ds.abs() * norm(along) + dt.abs() * norm(w) < self.tol * 4.
            {
                a.normal = normalised(m.vector(if f.reversed { scale(n, -1.) } else { n }))?;
                a.point = pt;
                a.distance = 0.;
                let tangent = cross(a.normal, b.normal);
                if norm(tangent) < 1e-6
                    || (t - b.args[2]).abs() < 1e-10 * (self.span[1] - self.span[0])
                {
                    return None;
                }
                return Some(Seam {
                    kind: Crossing,
                    point: pt,
                    sides: [a, b],
                    tangent: normalised(tangent)?,
                });
            }
            a.args[k] -= ds;
            a.args[2] -= dt;
        }
        None
    }

    fn chart_arm(
        &self,
        tip: Seam,
        z: EndUse,
        c: &Coedge,
        cut: Cut,
        reach: f64,
    ) -> Option<(Vec<Seam>, f64)> {
        let Face(i) = tip.sides[0].generator else {
            return None;
        };
        let start = tip.sides[0].args[cut.fixed];
        let mut arm = vec![tip];
        let mut prev = tip;
        let out = scale(tip.tangent, if z.last { 1. } else { -1. });
        let visit = |s: Seam| s.sides[0].args[2] - s.sides[1].args[2];
        for j in 1..=8 {
            let value = cut.value + (start - cut.value) * ((8 - j) as f64 / 8.);
            let q = self.chart_station(prev, cut.fixed, value)?;
            let [u, v, _] = q.sides[0].args;
            let step = sub(q.point, prev.point);
            if j < 8 && !self.domains[i].contains(self.tool, i, [u, v])
                || dot(normalised(step)?, out) < 0.98
                || dot(q.tangent, out).abs() < 0.98
                || norm(sub(q.point, tip.point)) > reach
                || visit(q) * visit(tip) <= 0.
                || q.sides
                    .iter()
                    .zip(prev.sides)
                    .any(|(a, b)| dot(a.normal, b.normal) < 0.999)
                || !self.wall_exposed(q)
            {
                return None;
            }
            arm.push(q);
            prev = q;
        }
        let edge = self.tool.edge(c.edge);
        let [l, r] = cut.span;
        let w = (prev.sides[0].args[1 - cut.fixed] - l) / (r - l);
        if !(0. < w && w < 1.) {
            return None;
        }
        let s = edge.t[0] + w * (edge.t[1] - edge.t[0]);
        let m = self.pose(prev.sides[0].args[2])?;
        if norm(sub(
            prev.point,
            m.point(edge.point(s, self.tool.vertices())),
        )) > crate::geom::tolerance(self.size)
        {
            return None;
        }
        order::direct(&mut arm)?;
        arm.remove(0);
        Some((arm, s))
    }

    fn chart_pair(
        &self,
        tips: [Seam; 2],
        ends: [EndUse; 2],
        co: [&Coedge; 2],
        reach: f64,
    ) -> Option<(Junction, [Vec<Seam>; 2])> {
        let [l, r] = [cut(co[0])?, cut(co[1])?];
        let k = l.fixed;
        let a = tips[0].sides[0].args[k];
        let b = tips[1].sides[0].args[k];
        if k != r.fixed
            || (a - l.value) * (b - r.value) >= 0.
            || (a - l.value).abs() + (b - r.value).abs() >= (l.value - r.value).abs()
        {
            return None;
        }
        let (mut left, u) = self.chart_arm(tips[0], ends[0], co[0], l, reach)?;
        let (mut right, v) = self.chart_arm(tips[1], ends[1], co[1], r, reach)?;
        let x = left.last_mut()?;
        let y = right.last_mut()?;
        let point = scale(add(x.point, y.point), 0.5);
        let gap = x
            .sides
            .iter()
            .chain(&y.sides)
            .map(|h| norm(sub(h.point, point)))
            .fold(0., f64::max);
        let times = [x.sides[0].args[2], y.sides[0].args[2]];
        let tol = crate::geom::tolerance(self.size);
        if dot(x.tangent, y.tangent) > -0.999
            || gap > tol
            || x.sides.iter().zip(y.sides).any(|(a, b)| {
                norm(sub(a.normal, b.normal)) > 1e-6
                    || (a.args[2] - b.args[2]).abs() > 1e-10 * (self.span[1] - self.span[0])
            })
        {
            return None;
        }
        self.thin_box(co[0].edge, [u, v], times, point)?;
        if (times[0] - times[1]).abs() > 1e-8 * (times[1] - x.sides[1].args[2]).abs() {
            return None;
        }
        // The cutter uses a single lift. Only the source chart changes.
        y.sides[1] = x.sides[1];
        x.point = point;
        y.point = point;
        Some((
            Junction {
                point,
                gap,
                sectors: x.sides.to_vec(),
            },
            [left, right],
        ))
    }

    pub(super) fn chart_seams(
        &self,
        paths: &mut [Vec<Seam>],
        mut net: Network,
        reach: f64,
    ) -> Network {
        let mut free = vec![];
        for (i, ends) in net.ends.iter().enumerate() {
            if paths[i][0].kind != Crossing {
                continue;
            }
            for (k, v) in ends.iter().enumerate() {
                if v.is_none() {
                    for side in 0..2 {
                        let u = EndUse::at(2 * i + k, side);
                        if matches!(end_seam(paths, u).sides[0].generator, Face(_)) {
                            free.push(u);
                        }
                    }
                }
            }
        }
        let mut proposals = vec![];
        let mut counts = vec![0; 2 * paths.len()];
        for (idx, &a) in free.iter().enumerate() {
            let x = end_seam(paths, a);
            let Face(i) = x.sides[0].generator else {
                continue;
            };
            let edges = || self.tool.faces()[i].loops.iter().flatten();
            for &b in &free[idx + 1..] {
                let y = end_seam(paths, b);
                if a.end() == b.end()
                    || x.sides.map(|h| h.generator) != y.sides.map(|h| h.generator)
                    || norm(sub(x.point, y.point)) > 2. * reach
                {
                    continue;
                }
                for l in edges() {
                    for r in edges().filter(|r| l.edge == r.edge && l.reversed != r.reversed) {
                        if let Some(pair) = self.chart_pair([x, y], [a, b], [l, r], reach) {
                            counts[a.end()] += 1;
                            counts[b.end()] += 1;
                            proposals.push(([a, b], pair));
                        }
                    }
                }
            }
        }
        for ([a, b], (joint, arms)) in proposals {
            if counts[a.end()] != 1 || counts[b.end()] != 1 {
                continue;
            }
            let mut vertices = net.vertices.clone();
            vertices.push((joint, vec![a, b.other()]));
            if let Ok(next) = Network::assemble(paths, vertices) {
                for (z, mut arm) in [a, b].into_iter().zip(arms) {
                    interior::extend_path(paths, z, &mut arm);
                }
                net = next;
            }
        }
        net
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Frame;
    use std::f64::consts::TAU;

    #[test]
    fn rank_and_parameter_reversal() {
        assert_eq!(correction([2., 7.], [1., 0.], [2., 1.]), Some([2., 3.]));
        assert_eq!(correction([2., 7.], [-2., 0.], [-4., 1.]), Some([-1., 3.]));
        assert!(correction([1., 1.], [2., 1.], [4., 2.]).is_none());
        assert!(correction([1., 1.], [2., 1.], [4., 2. + 1e-12]).is_none());
    }

    // Translate two disjoint balls by 6t along X. The first sweeps
    // y²+z²=1. The second's end cap is centered at (-.8,.4,0).
    // They intersect at (0,1,0) on the first ball's parameter cut.
    #[test]
    fn cylinder_and_cap_retain_both_sphere_coordinates() {
        let first = Frame::new([-3., 0., 0.], [1., 0., 0.], [0., 1., 0.]);
        let tool = crate::build::ball(&first, 1.)
            .unwrap()
            .joined(&crate::build::sphere([-6.8, 0.4, 0.], [0., 0., 1.], 1.).unwrap());
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [2., 0., 0.], [4., 0., 0.], [6., 0., 0.]],
            [0.; 3],
        )
        .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
        let sample = |u: f64| {
            let (z, y) = u.sin_cos();
            let x = (1. - (y - 0.4).powi(2) - z * z).sqrt() - 0.8;
            let point = [x, y, z];
            let [r, s] = tool.faces()[1].surface.inverse(sub(point, [6., 0., 0.]));
            let sides = [
                Hit {
                    generator: Face(0),
                    args: [u, 0., (x + 3.) / 6.],
                    normal: [0., y, z],
                    point,
                    distance: 0.,
                },
                Hit {
                    generator: Generator::End(1),
                    args: [r, s, 1.],
                    normal: [x + 0.8, y - 0.4, z],
                    point,
                    distance: 0.,
                },
            ];
            Seam {
                kind: Crossing,
                point,
                sides,
                tangent: [0.; 3],
            }
        };
        let mut paths = [
            vec![sample(0.01), sample(0.002)],
            vec![sample(TAU - 0.01), sample(TAU - 0.002)],
        ];
        for p in &mut paths {
            order::direct(p).unwrap();
        }
        let net = Network::assemble(&paths, vec![]).unwrap();
        let n = env.chart_seams(&mut paths, net, 0.01);
        assert_eq!(n.vertices.len(), 1);
        assert!(norm(sub(n.vertices[0].0.point, [0., 1., 0.])) < 1e-9);
        let clipped = n.clipped(&paths).unwrap();
        for (p, u) in clipped.iter().zip([0., TAU]) {
            assert_eq!(p.last().unwrap().sides[0].args[0], u);
            assert!(p.iter().all(|s| (s.sides[0].args[0] - u).abs() < 0.02));
        }
    }
}
