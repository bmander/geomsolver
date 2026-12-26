//! Continue through an occluded interval of a smooth coedge.
//! The two ends need not meet each other. One chart can return
//! across the join and terminate in a double contact on each face.
use super::*;
use crate::util::linalg::lu_solve;
use Generator::*;
use SeamKind::*;

impl Envelope<'_> {
    // Five equations (equal position and zero speed on each face)
    // leave one parameter. The visit separation can turn around on
    // this arc, so cut with a plane perpendicular to the chord.
    pub(super) fn contact_cut(&self, s: Seam, p: V, axis: V) -> Option<Seam> {
        self.contact_station(s, p, axis, None)
    }

    // At a one-sided fold the world-space section loses rank. A
    // material time row can still cut the lifted intersection regularly.
    pub(super) fn contact_station(
        &self,
        mut s: Seam,
        p: V,
        axis: V,
        time: Option<(usize, f64)>,
    ) -> Option<Seam> {
        let [Face(i), Face(j)] = s.sides.map(|h| h.generator) else {
            return None;
        };
        let [mut a, mut b] = s.sides;
        for _ in 0..24 {
            if [a, b]
                .iter()
                .any(|h| !(self.span[0]..=self.span[1]).contains(&h.args[2]))
            {
                return None;
            }
            let m = self.path.at(a.args[2]).ok()?;
            let n = self.path.at(b.args[2]).ok()?;
            let (r, x, y, w, g) = self.contact(i, a.args, m)?;
            let (q, l, z, v, h) = self.contact(j, b.args, n)?;
            a.point = m.point(r);
            b.point = n.point(q);
            let t = sub(a.point, b.point);
            let (f, e) = (dot(w, cross(x, y)), dot(v, cross(l, z)));
            let speed = self.size / (self.span[1] - self.span[0]);
            let distance = match time {
                Some((i, t)) => speed * ([a, b][i].args[2] - t),
                None => dot(sub(a.point, p), axis),
            };
            let cols = [
                m.vector(x),
                m.vector(y),
                m.vector(w),
                scale(n.vector(l), -1.),
                scale(n.vector(z), -1.),
                scale(n.vector(v), -1.),
            ];
            let mut matrix: [[f64; 6]; 6] = std::array::from_fn(|r| {
                std::array::from_fn(|k| match r {
                    3 => {
                        if k < 3 {
                            g[k]
                        } else {
                            0.
                        }
                    }
                    4 => {
                        if k >= 3 {
                            h[k - 3]
                        } else {
                            0.
                        }
                    }
                    5 => {
                        if let Some((i, _)) = time {
                            if k == i * 3 + 2 {
                                speed
                            } else {
                                0.
                            }
                        } else if k < 3 {
                            dot(cols[k], axis)
                        } else {
                            0.
                        }
                    }
                    _ => cols[k][r],
                })
            });
            let mut d = [t[0], t[1], t[2], f, e, distance];
            if !lu_solve(6, matrix.as_flattened_mut(), &mut d) {
                return None;
            }
            // How far the step would move each point. Close to a pinch its
            // parameters slide along the sheet by rounding alone, and
            // undo each other: apart they never settle.
            let moved = |k: usize| {
                let along = [k, k + 1, k + 2].map(|k| scale(cols[k], d[k]));
                norm(add(add(along[0], along[1]), along[2]))
            };
            if norm(t) + distance.abs() < self.tol
                && f.abs() <= norm(cross(x, y)) * norm(w) * 1e-11
                && e.abs() <= norm(cross(l, z)) * norm(v) * 1e-11
                && moved(0) + moved(3) < crate::geom::tolerance(self.size)
            {
                if !self.domains[i].contains(self.tool, i, [a.args[0], a.args[1]])
                    || !self.domains[j].contains(self.tool, j, [b.args[0], b.args[1]])
                {
                    return None;
                }
                a.normal = scale(
                    normalised(m.vector(cross(x, y)))?,
                    if self.tool.faces()[i].reversed {
                        -1.
                    } else {
                        1.
                    },
                );
                b.normal = scale(
                    normalised(n.vector(cross(l, z)))?,
                    if self.tool.faces()[j].reversed {
                        -1.
                    } else {
                        1.
                    },
                );
                s.point = a.point;
                s.sides = [a, b];
                s.tangent = normalised(cross(a.normal, b.normal))?;
                return Some(s);
            }
            a.args = sub(a.args, [d[0], d[1], d[2]]);
            b.args = sub(b.args, [d[3], d[4], d[5]]);
        }
        None
    }
    pub(super) fn return_strip(
        &self,
        paths: &[Vec<Seam>],
        u: EndUse,
        v: EndUse,
    ) -> Option<(Vec<Vec<Seam>>, Vec<repair::Star>)> {
        let a = end_seam(paths, u);
        let b = end_seam(paths, v);
        let [Face(i), Face(j)] = a.sides.map(|h| h.generator) else {
            return None;
        };
        let delta = sub(b.point, a.point);
        let len = norm(delta);
        if len < self.size * 0.002
            || len > self.size * 0.1
            || dot(a.tangent, unit(delta)).abs() < 0.98
        {
            return None;
        }
        // Project the common seam station, not either chart's last
        // Newton iterate. A few ulps can move a starting value across
        // the knot that determines the one-sided contact derivative.
        let near = |h: Hit, point: V| {
            self.path
                .at(h.args[2])
                .ok()
                .map(|m| m.inverse().point(point))
        };
        let id = self.common_edge(i, j)?;
        let e = self.tool.edge(id);
        let (lo, _) = boundary::nearest(e, near(a.sides[0], a.point)?)?;
        let (hi, _) = boundary::nearest(e, near(b.sides[0], b.point)?)?;
        let station = |u: f64, t: f64| {
            self.coedge_contact(id.index(), u, t, i, Some(j), None)
                .ok()
                .flatten()
        };
        let q = station(hi, b.sides[0].args[2])?;
        let corner = self.junction(
            &[q, b, Seam::between(b.sides[1], q.sides[0], Crossing)],
            len * 0.1,
        )?;
        let tail = |x: Hit, y: Hit, point: V| -> Option<(Vec<Seam>, Junction)> {
            let Face(f) = x.generator else {
                return None;
            };
            let mut s = Seam::between(x, y, Crossing);
            s.point = point;
            s.tangent = normalised(s.tangent)?;
            let end = self.pinch(s, len * 0.1)?;
            Some((self.face_tail(f, s, &end, 2)?, end))
        };

        let (last, pinch) = tail(corner.sectors[2], corner.sectors[0], corner.point)?;

        let contact = |f: f64| {
            station(
                lo + (hi - lo) * f,
                a.sides[0].args[2] + (b.sides[0].args[2] - a.sides[0].args[2]) * f,
            )
        };
        // Allow the visible trace to have run past the first change.
        // Count both sign changes on the same one-sided fold. The second
        // is a search bracket, not necessarily the end of the crossing.
        let count = 48;
        let mut changes = vec![];
        let mut left = contact(-0.25)?;
        let fold = |s: Seam| self.fold_factor(j, s.sides[1].args).map(|r| r.0);
        let mut remote = None;
        for k in (1 - count / 4)..=count {
            let s = contact(k as f64 / count as f64)?;
            if fold(left)? * fold(s)? < 0. {
                changes.push((left, s));
            }
            if changes.len() == 1 && k > 0 {
                let [x, _] = s.sides;
                if let Ok(hits) = self.section(s.point, x.normal) {
                    for h in hits {
                        if h.generator == Face(j)
                            && h.distance > self.source_threshold()
                            && h.distance < len * 0.01
                        {
                            if let Some(z) = self.untrimmed_crossing(
                                [x, h],
                                s.point,
                                normalised(cross(x.normal, h.normal))?,
                            ) {
                                if norm(sub(z.point, s.point)) < len * 0.01 {
                                    remote = Some(z);
                                }
                            }
                        }
                    }
                }
            }
            left = s;
        }
        let &[(x, y), (_, r)] = changes.as_slice() else {
            return None;
        };
        let origin = self.junction(
            &[x, Seam::between(y.sides[1], y.sides[0], Crossing)],
            len * 0.1,
        )?;
        let z = remote?;

        // Require distinct visits and strict ordering of all three
        // events before tracing the intervening branches.
        let middle = self.junction(
            &[
                r,
                Seam::between(r.sides[1], z.sides[1], Crossing),
                Seam::between(z.sides[1], z.sides[0], Crossing),
            ],
            len,
        )?;

        if !(dot(sub(middle.point, origin.point), delta) > 0.
            && dot(sub(corner.point, middle.point), delta) > 0.)
        {
            return None;
        }
        let (loop_arc, tip) = tail(middle.sectors[1], middle.sectors[2], middle.point)?;
        let mut smooth = vec![];
        let (m, _) = boundary::nearest(e, near(middle.sectors[0], middle.sectors[0].point)?)?;
        let (n, _) = boundary::nearest(e, near(corner.sectors[0], corner.sectors[0].point)?)?;
        for k in 0..=32 {
            let f = k as f64 / 32.;
            let s = station(
                m + (n - m) * f,
                middle.sectors[0].args[2]
                    + (corner.sectors[0].args[2] - middle.sectors[0].args[2]) * f,
            )?;
            if k != 0
                && k != 32
                && ![1e-4, 1e-5, 1e-6, 1e-7]
                    .iter()
                    .any(|&w| self.visible_join_in(s, w).ok().flatten().is_some())
            {
                return None;
            }
            smooth.push(s);
        }
        let d = sub(origin.point, middle.point);
        let axis = normalised(d)?;
        let mut cr = vec![Seam::between(
            middle.sectors[2],
            middle.sectors[0],
            Crossing,
        )];
        for k in 1..32 {
            let p = add(middle.point, scale(d, k as f64 / 32.));
            let mut seed = *cr.last()?;
            if k > 1 {
                for (h, prev) in seed.sides.iter_mut().zip(cr[k - 2].sides) {
                    h.args = add(h.args, sub(h.args, prev.args));
                }
            }
            let Some(st) = self.contact_cut(seed, p, axis) else {
                return None;
            };
            if (st.sides[0].args[2] - st.sides[1].args[2])
                * (middle.sectors[2].args[2] - middle.sectors[0].args[2])
                <= 0.
                || dot(st.tangent, axis).abs() < 0.98
                || norm(sub(st.point, p)) > len * 0.02
                || ![1e-4, 1e-5, 1e-6, 1e-7, 1e-8]
                    .into_iter()
                    .any(|w| self.visible_join_in(st, w).ok().flatten().is_some())
            {
                return None;
            }
            cr.push(st);
        }
        cr.push(Seam::between(
            origin.sectors[1],
            origin.sectors[0],
            Crossing,
        ));
        order::direct(&mut cr)?;
        order::direct(&mut smooth)?;
        // The crossing runs back from the middle junction to the first
        // fold, while the smooth coedge continues to the far junction.
        let c = EndUse::at(2 * paths.len(), 0);
        let d = EndUse::at(c.end() + 2, 0);
        let f = EndUse::at(c.end() + 4, 0);
        let g = EndUse::at(c.end() + 6, 0);
        Some((
            vec![cr, smooth, loop_arc, last],
            vec![
                (origin, vec![u, c.opposite()]),
                (middle, vec![d, f, c]),
                (corner, vec![d.opposite(), v, g]),
                (tip, vec![f.opposite()]),
                (pinch, vec![g.opposite()]),
            ],
        ))
    }
}
