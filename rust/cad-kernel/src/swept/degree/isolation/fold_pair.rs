//! A fold on a swept edge can give zero, one tangent, or two
//! crossings with opposite weights. See FoldPair.lean. This test
//! supplies an excursion bound, never a pair of exposed faces.
use super::*;

impl Equations<'_, '_, '_> {
    // Return whether the first crossing enters material IF a regular
    // pair occurs. No other active preimage may be charged separately.
    pub(super) fn fold_pair(&self, others: &[Box3]) -> Option<bool> {
        let Edge(i) = self.cell.generator else {
            return None;
        };
        let env = self.index.env;
        if self.cell.on_sheet || env.twins[i].is_some() {
            return None;
        }
        let edge = env.tool.edge(env.edges[i]);
        let EdgeCurve::Curve(curve) = &edge.curve else {
            return None;
        };
        let [u, _, t] = self.cell.args;
        let w = u[1] - u[0];
        if w <= 0. || t[1] <= t[0] {
            return None;
        }
        // Try both transverse rows. The padding choices are proposals
        // only. Both endpoints must still clear the entire origin box.
        for padding in [0., 0.25, 0.75] {
            let mut args = self.cell.args;
            args[0] = [u[0] - w * padding, u[1] + w * padding];
            if args[0][0] <= edge.t[0]
                || args[0][1] >= edge.t[1]
                || !curve.breaks(args[0]).is_empty()
            {
                break;
            }
            for y in 0..2 {
                if let Some(first) = self.pair_on(i, args, y, others) {
                    return Some(first);
                }
            }
        }
        None
    }

    // Solve the transverse equation Y=0 uniquely for time across
    // the entire u interval. A strict scalar interval Newton image
    // brackets the zero for every u and every origin in this tile.
    fn time_graph(&self, mut args: Box3, y: usize) -> Option<Box3> {
        let [a, b] = self.index.env.span;
        for _ in 0..4 {
            let (_, rows) = self.read(args)?;
            let yt = rows[y][2];
            if yt.has_zero() {
                return None;
            }
            let [l, h] = args[2];
            let mid = iv(args[2]).mid();
            if !(l <= mid && mid <= h) {
                return None;
            }
            let at = [args[0], args[1], [mid; 2]];
            let (f, _) = self.read(at)?;
            let [lo, hi] = (Iv::point(mid) - f[y] / yt).bounds()?;
            if l < lo && hi < h {
                return Some(args);
            }
            let slack = 0.125 * (hi - lo).max(h - l);
            let next = [l.min(lo - slack).max(a), h.max(hi + slack).min(b)];
            if next == args[2] {
                break;
            }
            args[2] = next;
        }
        None
    }

    // Restrict time at either end of the graph, then prove the
    // residual and derivative signs on that whole end.
    fn end(&self, mut args: Box3, y: usize) -> Option<(bool, bool)> {
        for _ in 0..4 {
            let (_, rows) = self.read(args)?;
            let mid = iv(args[2]).mid();
            if !(args[2][0] <= mid && mid <= args[2][1]) {
                return None;
            }
            let (f, _) = self.read([args[0], args[1], [mid; 2]])?;
            let step = Iv::point(mid) - f[y] / rows[y][2];
            let [l, h] = args[2];
            args[2] = [l.max(step.lo()), h.min(step.hi())];
            if args[2][1] < args[2][0] {
                return None;
            }
        }
        let (f, j) = self.read(args)?;
        let (xrow, yrow) = (j[1 - y], j[y]);
        let slope = xrow[0] - xrow[2] * yrow[0] / yrow[2];
        Some((positive(f[1 - y])?, positive(slope)?))
    }

    fn pair_on(&self, i: usize, args: Box3, y: usize, others: &[Box3]) -> Option<bool> {
        let args = self.time_graph(args, y)?;
        // Padding can cross a search cut. Never count a separate
        // return, or one side of it, in this zero-sum pair.
        if others.iter().any(|b| {
            [0, 2]
                .into_iter()
                .all(|k| args[k][0] <= b[k][1] && b[k][0] <= args[k][1])
        }) {
            return None;
        }
        let x = 1 - y;
        let (_, j) = self.read(args)?;
        let s = -j[y][0] / j[y][2];
        let hs = self.projection_hessians(args)?;
        let along = |h: [I3; 3]| h[0][0] + (h[0][2] + h[2][0]) * s + h[2][2] * s.square();
        let convex = positive(along(hs[x]) - j[x][2] / j[y][2] * along(hs[y]))?;
        // Both ends outside, with derivative signs bracketing the
        // unique extremum. The level at the extremum may vary.
        for (side, u) in args[0].into_iter().enumerate() {
            let (above, rising) = self.end([[u; 2], args[1], args[2]], y)?;
            if above != convex || rising != (convex == (side == 1)) {
                return None;
            }
        }
        // Depth is a regular alternative chart coordinate, so the two
        // branches cannot exchange order except at the critical point.
        let dz = self.depth_gradient(args)?;
        let increasing = positive(dz[0] + dz[2] * s)?;
        let src = source(self.index.env, Edge(i), args)?;
        let m = Pose::from(self.index.path.motion_jet(iv(args[2]).0?)?);
        let forward = self
            .edge_sign(i, iv(args[0]), args[2], &m, m.velocity(src.at))
            .ok()??;
        // det(X,Y) = h' Y_t. Convert from the chosen row order to
        // (P_u cross P_t) dot dir, then use the ordinary edge rule.
        let first_rising = convex != increasing;
        let normal =
            first_rising ^ (y == 0) ^ (j[y][2].hi() < 0.) ^ (self.line.dir[self.line.k].hi() < 0.);
        Some(normal != forward)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;
    use std::f64::consts::FRAC_PI_2;

    #[test]
    fn translating_disc_and_bore_give_opposite_excursions() {
        check_rim(false);
        check_rim(true);
    }

    fn check_rim(bore: bool) {
        // At z=1.5 the lower rim crosses t=1/2. For the bore,
        // reverse the Y translation to keep the side and bottom
        // speeds opposite. The material now lies outside the pair.
        let disc = |r| build::disc([0.; 3], [0., 0., 1.], r);
        let mut profile = disc(1.);
        if bore {
            let mut outer = disc(3.);
            outer.loops.extend(profile.loops);
            profile = outer;
        }
        let dy = if bore { -0.5 } else { 0.5 };
        let peak = 1. + 1.5 * dy;
        let tool = build::prism(&profile, 0., 1.).unwrap();
        let path =
            Trajectory::bezier_tumble([0.; 3], [0., 1., 2., 3.].map(|v| [0., dy * v, v]), [0.; 3])
                .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 4).unwrap();
        // Keep t=1/2 inside a time bin for the independent point check.
        let index = env.section_index(11).unwrap();
        let i = env
            .edges
            .iter()
            .position(|&id| {
                let e = tool.edge(id);
                matches!(&e.curve,EdgeCurve::Curve(Curve::Circle(f,r)) if f.o[2]==0. && *r==1.)
                    && e.t[0] < FRAC_PI_2
                    && e.t[1] > FRAC_PI_2
            })
            .unwrap();
        let u = [FRAC_PI_2 - 0.16, FRAC_PI_2 + 0.16];
        let cell = SearchBox {
            generator: Edge(i),
            args: [u, [0.; 2], [0.49, 0.51]],
            on_sheet: false,
        };
        let poses = Default::default();
        for sense in [1., -2.] {
            let dir = [sense, 0., 0.];
            let lo = [0., peak - 0.001, 1.499];
            let hi = [0., peak + 0.001, 1.501];
            let line = Query::region(lo, hi, dir, &[]).unwrap().projection;
            let sys = Equations {
                index: &index,
                line: &line,
                cell,
                shared: true,
                poses: &poses,
            };
            assert_eq!(sys.fold_pair(&[]), Some(!bore));
            assert!(sys.fold_pair(&[cell.args]).is_none());
            assert_eq!(sys.fold_pair(&[[u, [0.; 2], [0.8, 0.9]]]), Some(!bore));
            // The actual roots inside the limb are regular and have
            // analytically known X coordinates. Outside there are none.
            for y in [peak - 0.001, peak + 0.001] {
                let report = index.isolate([0., y, 1.5], dir, 50000).unwrap();
                assert!(!report.unresolved.iter().any(|c| c.generator == Edge(i)));
                let mut pair: Vec<_> = report
                    .roots
                    .iter()
                    .filter_map(|r| r.hit)
                    .filter(|h| h.generator == Edge(i))
                    .collect();
                pair.sort_by(|a, b| a.distance.total_cmp(&b.distance));
                if y > peak {
                    assert!(pair.is_empty());
                    continue;
                }
                assert_eq!(pair.len(), 2);
                for (n, hit) in pair.iter().enumerate() {
                    assert_eq!(hit.normal[0] * sense < 0., (n == 0) != bore);
                    let dx = (1. - (y - 1.5 * dy).powi(2)).sqrt();
                    assert!((hit.point[0].abs() - dx).abs() < 1e-8);
                }
            }
            // An exposed fold cannot be dropped from exterior selection.
            let mut cover = index.isolate_adaptive(lo, hi, dir, 0, 50000).unwrap();
            cover.recover_support(10000);
            assert!(cover.bound_exterior_with_poses(lo, hi, 8).is_none());
            let cut = SearchBox {
                args: [[0., u[1]], cell.args[1], cell.args[2]],
                ..cell
            };
            assert!(Equations { cell: cut, ..sys }.fold_pair(&[]).is_none());
        }
    }
}
