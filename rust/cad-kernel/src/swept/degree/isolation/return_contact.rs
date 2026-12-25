//! Recover regular contacts adjacent to a spline crease. A single ulp
//! of the original parameter can change the normal speed by more than
//! the point solver's tolerance. Authenticate a box around the iterate
//! instead of loosening that tolerance.
use super::*;
use crate::nurbs::Net;

struct Return<'a> {
    net: &'a Net,
    axis: usize,
    path: &'a dyn Path,
    projection: Projection,
}

impl Return<'_> {
    fn evaluate(&self, x: Box3) -> Option<(I3, [I3; 3], I3)> {
        let [at, a, b, aa, ab, bb] = self.net.span_jet([x[0], x[1]], self.axis)?;
        let m = Pose::from(self.path.motion_jet(iv(x[2]).0?)?);
        let p = Source {
            at,
            d: [a, b],
            proved: true,
        };
        let [rx, ry] = self.projection.residual(m.point(at));
        let w = m.velocity(at);
        let f = dot3(matrix(m.r, cross3(a, b)), w);
        let g = m.contact_gradient(&p, [aa, ab, bb]);
        let (u, v) = (matrix(m.r, a), matrix(m.r, b));
        let j = [u, v, w].map(|q| self.projection.project(q));
        // ContactDegree.jump, before dividing by the source area.
        let normal = add3(
            add3(scale3(cross3(v, w), -g[0]), scale3(cross3(w, u), -g[1])),
            scale3(cross3(u, v), -g[2]),
        );
        Some(([rx, ry, f], [j.map(|r| r[0]), j.map(|r| r[1]), g], normal))
    }

    fn solve(&self, domain: Box3, mut x: V) -> Option<(V, V)> {
        let radius: V =
            domain.map(|[l, h]| ((h - l) * 1e-7).max(32. * f64::EPSILON * l.abs().max(h.abs())));
        for _ in 0..10 {
            if (0..3).any(|i| !(domain[i][0] < x[i] && x[i] < domain[i][1])) {
                return None;
            }
            let (f, j, _) = self.evaluate(x.map(|v| [v, v]))?;
            let mut step = f.map(Iv::mid);
            let mut a = j.map(|r| r.map(Iv::mid));
            if !crate::util::linalg::lu_solve(3, a.as_flattened_mut(), &mut step) {
                return None;
            }
            // Keep each proposal on this side of the crease. The
            // transverse variables must be damped by the same factor.
            let mut rate = 1_f64;
            for i in 0..3 {
                let [l, h] = domain[i];
                if x[i] - step[i] <= l {
                    rate = rate.min(0.5 * (x[i] - l) / step[i]);
                } else if x[i] - step[i] >= h {
                    rate = rate.min(0.5 * (x[i] - h) / step[i]);
                }
            }
            x = sub(x, scale(step, rate));
            if (0..3).all(|i| step[i].abs() < radius[i] * 0.1) {
                break;
            }
        }
        let bx: Box3 = std::array::from_fn(|i| [x[i] - radius[i], x[i] + radius[i]]);
        if (0..3).any(|i| !(domain[i][0] < bx[i][0] && bx[i][1] < domain[i][1])) {
            return None;
        }
        let (m, r) = isolate::about(&bx);
        let (f, _, _) = self.evaluate(m.map(|v| [v, v]))?;
        let (_, j, _) = self.evaluate(bx)?;
        let (_, k) = isolate::image(m, r, f, j).ok()?;
        if (0..3).any(|i| !(bx[i][0] < k[i].lo() && k[i].hi() < bx[i][1])) {
            return None;
        }
        let root = k.map(|i| [i.lo(), i.hi()]);
        // A singular source could also have zero normal speed. Require
        // a regular source on the contracted box before using the jump.
        let [_, a, b, ..] = self.net.span_jet([root[0], root[1]], self.axis)?;
        if cross3(a, b).into_iter().all(Iv::has_zero) {
            return None;
        }
        let (_, _, n) = self.evaluate(root)?;
        if dot3(n, self.projection.dir).has_zero() {
            return None;
        }
        Some((k.map(Iv::mid), normalised(n.map(Iv::mid))?))
    }
}

impl Envelope<'_> {
    pub(in super::super) fn recover_returns(&self, line: Line, dir: V, hits: &mut Vec<Hit>) {
        let Trajectory::General(path) = self.path else {
            return;
        };
        for id in 0..hits.len() {
            let hit = hits[id];
            let Knot(i, axis, bits) = hit.generator else {
                continue;
            };
            let Surface::BSpline(_, net) = &self.tool.faces()[i].surface else {
                continue;
            };
            let c = f64::from_bits(bits);
            let knots = if axis == 0 { &net.uknots } else { &net.vknots };
            let solver = Return {
                net,
                axis,
                path: path.as_ref(),
                projection: Projection {
                    origin: c3(line.origin),
                    dir: c3(dir),
                    k: (0..3)
                        .max_by(|&a, &b| dir[a].abs().total_cmp(&dir[b].abs()))
                        .unwrap(),
                },
            };
            let [u, v] = net.domain();
            for span in knots
                .windows(2)
                .filter(|w| w[0] < w[1] && (w[0] == c || w[1] == c))
            {
                if span[0] < [u, v][axis][0] || span[1] > [u, v][axis][1] {
                    continue;
                }
                let mut domain = [u, v, self.span];
                domain[axis] = [span[0], span[1]];
                let mut start = [hit.args[0], hit.args[0], hit.args[2]];
                // Start near the known crease contact, on the selected
                // smooth side, before the normal can turn a second time.
                start[axis] = c + ((span[0] - c) + (span[1] - c)) / 16.;
                let Some((args, normal)) = solver.solve(domain, start) else {
                    continue;
                };
                if !self.domains[i].contains(self.tool, i, [args[0], args[1]]) {
                    continue;
                }
                let Some(pose) = self.pose(args[2]) else {
                    continue;
                };
                let point = pose.point(net.d2(args[0], args[1])[0]);
                let d = sub(point, line.origin);
                if !(dot(d, line.x).abs() + dot(d, line.y).abs() < self.tol) {
                    continue;
                }
                let distance = dot(d, line.dir);
                self.push_event(
                    hits,
                    Hit {
                        generator: Face(i),
                        args,
                        point,
                        normal,
                        distance,
                    },
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sub_ulp_contact_after_crease() {
        // Along the narrow span x=h*s and z=h*(s²-2s/3). Translate
        // one unit in X. The return at s=1/3 cannot be represented
        // accurately enough in the original parameter to polish f.
        let h = 1e-6;
        let end = 0.5 + 2f64.powi(-28);
        let knots = vec![0., 0., 0., 0.5, 0.5, end, end, 1., 1., 1.];
        let y = vec![0., 0., 0., 1., 1., 1.];
        let profile = [
            (-1., -0.3),
            (-0.5, -0.1),
            (0., 0.),
            (h / 2., -h / 3.),
            (h, h / 3.),
            (0.5, 0.3),
            (1., 0.5),
        ];
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [1. / 3., 0., 0.], [2. / 3., 0., 0.], [1., 0., 0.]],
            [0.; 3],
        )
        .unwrap();
        for axis in 0..2 {
            let (u, v) = if axis == 0 {
                (knots.clone(), y.clone())
            } else {
                (y.clone(), knots.clone())
            };
            let mut poles = Vec::new();
            let mut weights = Vec::new();
            for i in 0..u.len() - 3 {
                let mut row = Vec::new();
                let mut w = Vec::new();
                for j in 0..v.len() - 3 {
                    let (s, t) = if axis == 0 { (i, j) } else { (j, i) };
                    let (x, z) = profile[s];
                    row.push([x, t as f64 / 2., z]);
                    w.push([1., 0.75, 1.][t]);
                }
                poles.push(row);
                weights.push(w);
            }
            let net = Net::of(2, 2, u, v, poles, Some(weights));
            // Close the source with the same four edges. Make the
            // lower surface monotone near the test line so it cannot
            // contribute a second missing return of opposite degree.
            let top = crate::build::sheet(net.clone()).unwrap();
            let mut back = net.clone();
            for i in 1..profile.len() - 1 {
                let (a, b) = if axis == 0 { (i, 1) } else { (1, i) };
                back.poles[a][b][2] = -1. + 0.2 * profile[i].0 - profile[i].1 / 0.75;
            }
            let mut bottom = top.faces()[0].clone();
            bottom.surface = Surface::BSpline(*bottom.surface.frame(), back.into());
            bottom.reversed = true;
            bottom.loops = bottom
                .loops
                .into_iter()
                .map(crate::topo::reverse_loop)
                .collect();
            let mut edit = top.edit();
            edit.face(bottom);
            let tool = edit.finish();
            let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
            let origin = [0.5, 0.5, 0.];
            let dir = [0., 0., 1.];
            let hits = env.events(origin, dir).unwrap();
            assert!(hits
                .iter()
                .any(|q| q.generator == Knot(0, axis, 0.5_f64.to_bits())));
            assert_eq!(
                hits.iter()
                    .filter(|q| q.generator == Face(0)
                        && (q.distance + h / 9.).abs() < 1e-12
                        && q.normal[2] < 0.)
                    .count(),
                1,
                "{hits:?}"
            );
            let Trajectory::General(m) = &path else {
                unreachable!()
            };
            let mut domain = [[0., 1.]; 3];
            domain[axis] = [0.5, end];
            let mut start = [0.5; 3];
            start[axis] = (0.5 + end) / 2.;
            for dz in [-1., 1.] {
                let mut solver = Return {
                    net: &net,
                    axis,
                    path: m.as_ref(),
                    projection: Projection {
                        origin: c3([0.5, 0.5, 0.]),
                        dir: c3([0., 0., dz]),
                        k: 2,
                    },
                };
                let (x, n) = solver.solve(domain, start).unwrap();
                assert!((x[2] - (0.5 - h / 3.)).abs() < 1e-12);
                assert!((net.d2(x[0], x[1])[0][2] + h / 9.).abs() < 1e-13);
                assert!(n[2] < -0.999999);
                // No contact inside the time domain for a line behind the start.
                solver.projection.origin = c3([-0.5, 0.5, 0.]);
                assert!(solver.solve(domain, start).is_none());
            }
        }
    }
}
