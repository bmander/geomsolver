//! Clip an overshooting smooth contact and a cap contact at distinct events.
//! The two crossings share one visit. See lean/CapFold.lean.
use super::*;
use crate::query::{Feature, Place};

/// Two ends brought to a corner on the cap, a third to where the last one
/// ends, and the two arcs between them.
pub(super) struct Join {
    pub(super) corner: Junction,
    pub(super) triple: Junction,
    pub(super) last: Junction,
    // Both leave the triple, first toward the corner, then toward the last.
    pub(super) cap: Vec<Seam>,
    pub(super) moving: Vec<Seam>,
    /// What brings the ends to their corners: the first, the second and, if
    /// it has to move at all, the fourth.
    pub(super) arms: Vec<Vec<Seam>>,
}

// Follow the existing trace inward only while it remains a single,
// consistently oriented branch. The clip must leave a station behind it.
fn behind(paths: &[Vec<Seam>], u: EndUse, reach: f64) -> impl Iterator<Item = Seam> + '_ {
    let path = &paths[u.arc];
    let tip = end_seam(paths, u);
    (1..path.len())
        .map(move |i| {
            let mut q = path[if u.last { path.len() - 1 - i } else { i }];
            if u.side == 1 {
                q.sides.swap(0, 1)
            }
            q
        })
        .scan(tip, move |prev, q| {
            let d = sub(prev.point, q.point);
            if norm(sub(tip.point, q.point)) > reach
                || dot(d, outward(q, u)) < 0.98 * norm(d)
                || dot(q.tangent, tip.tangent) < 0.98
            {
                return None;
            }
            *prev = q;
            Some(q)
        })
}

// Signed distance to the cap, measured toward it along the trajectory.
// The visit on B comes first, the one on A follows, and they coalesce
// only at the fold. Reversing the sweep reverses both signs.
fn visit_order(cap: f64, before: [f64; 2], next: [f64; 2]) -> bool {
    let [b, a] = before.map(|t| cap - t);
    let [x, y] = next.map(|t| cap - t);
    x.abs() > b.abs()
        && y.abs() > a.abs()
        && b * x > 0.
        && x * y > 0.
        && x.abs() > y.abs()
        && (x - y).abs() < (b - a).abs()
}

impl Envelope<'_> {
    /// Whether four such ends as `cap_fold` joins have no corner of four: the
    /// smooth contact turned back at its fold before cap time, and one side of
    /// it is inside the sweep there. This is so wherever the ends stopped.
    pub(super) fn sunk_at_cap(&self, ends: [Seam; 4], reach: f64) -> Option<bool> {
        let corner = self.junction(&ends, reach)?;
        let [_, _, j, i] = corner.sectors[..] else {
            return None;
        };
        Some(self.contact_theta(i)?.min(self.contact_theta(j)?) < 0.)
    }

    // A negative jet alone cannot authorize deletion on a trimmed patch.
    // Require an independent interior pose and a foot on the expected
    // face away from every source edge.
    fn covered_tip(&self, s: Seam, other: Hit) -> Option<()> {
        let Face(i) = other.generator else {
            return None;
        };
        let seed = index::Seed::local(self, other.generator)?;
        let q = self.solve(&seed, Line::new(s.point, s.sides[0].normal)?, other.args)?;
        let tol = crate::geom::tolerance(self.size);
        if q.distance <= tol
            || dot(q.normal, s.sides[0].normal) < 0.99
            || self.contact_theta(q)? <= 0.
            || lag(q.args[2], other.args[2]).abs() > 0.002 * (self.span[1] - self.span[0])
        {
            return None;
        }
        let eps = self.source_threshold();
        let source = self.located();
        let p = self.pose(q.args[2])?.inverse().point(s.point);
        let foot = source.nearest_feature(p, 2. * q.distance + eps)?;
        if !matches!(foot.feature,Feature::Face{face,..} if face==i)
            || foot.signed >= -tol
            || source.solid_place(p) != Place::In
        {
            return None;
        }
        for co in self.tool.faces()[i].loops.iter().flatten() {
            if boundary::nearest(self.tool.edge(co.edge), foot.at)?.1 <= 4. * eps {
                return None;
            }
        }
        Some(())
    }

    fn crossing_arm(&self, first: Seam, last: Seam, t: f64, cap: bool) -> Option<Vec<Seam>> {
        let delta = sub(last.point, first.point);
        let axis = normalised(delta)?;
        let mut arm = vec![first];
        for k in 1..32 {
            let f = k as f64 / 32.;
            let p = add(first.point, scale(delta, f));
            let mut seed = first;
            for (h, end) in seed.sides.iter_mut().zip(last.sides) {
                h.args = add(h.args, scale(sub(end.args, h.args), f));
            }
            let prev = arm.last()?.sides.map(|h| h.args[2]);
            let q = if cap {
                let q = self.cap_section(seed, p, axis)?;
                let [b, a] = q.sides;
                let m = self.pose(t)?;
                let speed = dot(m.velocity(m.inverse().point(a.point)), a.normal);
                let gap = lag(t, b.args[2]);
                if !(0.0..1.).contains(&(gap / (t - prev[0]))) || gap * speed <= 0. {
                    return None;
                }
                q
            } else {
                let q = self.contact_cut(seed, p, axis)?;
                if !visit_order(t, prev, q.sides.map(|h| h.args[2]))
                    || self.contact_theta(q.sides[0])? <= 0.
                    || self.contact_theta(q.sides[1])? <= 0.
                {
                    return None;
                }
                q
            };
            arm.push(q);
        }
        arm.push(last);
        ordered(&mut arm, 8. * self.source_threshold())?;
        Some(arm)
    }

    pub(super) fn cap_fold(
        &self,
        paths: &[Vec<Seam>],
        uses: [EndUse; 4],
        reach: f64,
    ) -> Option<Join> {
        let [a, b, c, d] = uses.map(|u| end_seam(paths, u));
        let radius = self.size * 0.005;
        if self.contact_theta(c.sides[0])? <= 0.
            || self.contact_theta(c.sides[1])? >= 0.
            || self.contact_theta(d.sides[0])? <= 0.
        {
            return None;
        }
        // A hypothetical four-way corner fixes the shared edge at
        // cap time. The moving A sector there is actually hidden.
        let mut corner = self.junction(&[a, b, c, d], radius)?;
        let [l, r, j, i] = corner.sectors[..] else {
            return None;
        };
        let t = l.args[2];
        if self.contact_theta(i)? >= 0.
            || self.contact_theta(j)? <= 0.
            || norm(sub(i.normal, j.normal)) > 1e-6
        {
            return None;
        }
        let edge = self.transition_edge(c)?.0;
        if self.transition_edge(Seam::between(j, i, Smooth))?.0 != edge {
            return None;
        }
        corner.sectors.pop();
        let mut extensions = [vec![a], vec![b]];
        for (k, last) in [Seam::between(l, r, Boundary), Seam::between(r, j, Cap)]
            .into_iter()
            .enumerate()
        {
            let arm = &mut extensions[k];
            let s = arm[0];
            let delta = sub(last.point, s.point);
            if norm(delta) > reach || dot(delta, outward(s, uses[k])) < 0.98 * norm(delta) {
                return None;
            }
            for n in 1..4 {
                let p = add(s.point, scale(delta, n as f64 / 4.));
                let mut q = if k == 0 {
                    self.untrimmed_boundary(s.sides, p).ok()??
                } else {
                    self.cap_station(s.sides[0], p).ok()??
                };
                if q.sides[0].generator != s.sides[0].generator {
                    q.sides.swap(0, 1)
                }
                arm.push(q);
            }
            arm.push(last);
            ordered(arm, self.source_threshold())?;
        }

        let mut earlier = None;
        for q in behind(paths, uses[2], radius) {
            if self.contact_theta(q.sides[0])? <= 0. || self.transition_edge(q)?.0 != edge {
                return None;
            }
            if self.contact_theta(q.sides[1])? > 0. {
                earlier = Some(q);
                break;
            }
        }
        let [u, v] = earlier?.sides;
        let fold = self.junction(&[c, Seam::between(v, u, Crossing)], radius)?;
        let [g, h] = fold.sectors[..] else {
            return None;
        };
        if self.contact_theta(h)?.abs() > self.contact_theta(v)? * 1e-5
            || self.contact_theta(g)? <= 0.
            || self.transition_edge(Seam::between(g, h, Smooth))?.0 != edge
            || dot(sub(g.point, u.point), outward(c, uses[2])) <= 0.
        {
            return None;
        }

        // A meets its own cap while B is still moving. Solve all three
        // visits together, independently of the fold on the cap.
        let [x, y] = d.sides;
        let z = c.sides[0];
        let triple = self.junction(
            &[
                d,
                Seam::between(y, z, Crossing),
                Seam::between(z, x, Crossing),
            ],
            radius,
        )?;
        let [m, n, o] = triple.sectors[..] else {
            return None;
        };
        let span = self.span[1] - self.span[0];
        let late = lag(t, o.args[2]);
        if self.contact_theta(m)? <= 0.
            || self.contact_theta(o)? <= 0.
            || !(1e-8 * span..0.002 * span).contains(&late.abs())
            || !(0.0..1.).contains(&(late / lag(t, g.args[2])))
            || lag(t, g.args[2]).abs() > 0.002 * span
        {
            return None;
        }
        let axis = normalised(sub(corner.point, fold.point))?;
        if dot(sub(triple.point, fold.point), axis) <= 0.
            || dot(sub(corner.point, triple.point), axis) <= 0.
            || !behind(paths, uses[3], radius)
                .any(|q| dot(sub(triple.point, q.point), outward(q, uses[3])) > 0.)
        {
            return None;
        }
        for (s, k, p, other) in [(c, 2, fold.point, m), (d, 3, triple.point, o)] {
            let delta = sub(s.point, p);
            if norm(delta) > radius || dot(delta, outward(s, uses[k])) < 0.98 * norm(delta) {
                return None;
            }
            self.covered_tip(s, other)?;
        }
        let cap = self.crossing_arm(
            Seam::between(o, n, Crossing),
            Seam::between(j, l, Crossing),
            t,
            true,
        )?;
        let moving = self.crossing_arm(
            Seam::between(o, m, Crossing),
            Seam::between(g, h, Crossing),
            t,
            false,
        )?;
        Some(Join {
            corner,
            triple,
            last: fold,
            cap,
            moving,
            arms: extensions.into(),
        })
    }
}

impl Join {
    pub(super) fn attach(
        self,
        env: &Envelope<'_>,
        paths: &mut Vec<Vec<Seam>>,
        net: &mut Network,
        [a, b, c, d]: [EndUse; 4],
    ) {
        let samples: Vec<_> = self
            .arms
            .iter()
            .flat_map(|arm| arm.iter().skip(1))
            .chain(&self.cap)
            .chain(&self.moving)
            .copied()
            .collect();
        if !crate::util::par::all_in_order(&samples, |&s| env.cap_exposed(s)) {
            return;
        }
        let old = paths.len();
        let cap = EndUse::at(2 * old, 0);
        let moving = EndUse::at(2 * old + 2, 0);
        let corners = [
            (self.corner, vec![a, b, cap.opposite()]),
            (self.triple, vec![d, cap.other(), moving]),
            (self.last, vec![c, moving.opposite().other()]),
        ];
        // split_contacts clips the overshoots at the solved visits.
        let tails = [a, b, d]
            .into_iter()
            .zip(self.arms.into_iter().map(from_tip));
        net.graft(paths, corners, [self.cap, self.moving], tails);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_visits_approach_a_fold_in_both_sweep_directions() {
        for sign in [-1., 1.] {
            let t = 3.;
            let pair = |b: f64, a: f64| [t - sign * b, t - sign * a];
            let at_cap = pair(0.2, 0.);
            let next = pair(0.3, 0.15);
            assert!(visit_order(t, at_cap, next));
            assert!(visit_order(t, next, pair(0.4, 0.35)));
            // Premature collapse, exchange, moving back toward the cap,
            // increasing separation, and jumping beyond the cap.
            for bad in [
                pair(0.4, 0.4),
                pair(0.4, 0.45),
                pair(0.29, 0.21),
                pair(0.55, 0.24),
                pair(-0.4, -0.35),
            ] {
                assert!(!visit_order(t, next, bad));
            }
        }
    }

    #[test]
    fn bracket_search_stops_at_a_reversal_or_the_search_radius() {
        let at = |x| {
            let a = Hit {
                generator: Face(0),
                args: [x, 0., 0.5],
                normal: [0., 1., 0.],
                point: [x, 0., 0.],
                distance: 0.,
            };
            Seam {
                point: a.point,
                tangent: [1., 0., 0.],
                sides: [
                    a,
                    Hit {
                        generator: Face(1),
                        ..a
                    },
                ],
                kind: Smooth,
            }
        };
        let paths = vec![vec![at(0.), at(1.), at(2.), at(1.), at(2.), at(3.)]];
        let u = EndUse::at(1, 1);
        let bracket = behind(&paths, u, 10.).collect::<Vec<_>>();
        assert_eq!(bracket.len(), 2);
        assert_eq!(bracket[0].sides[0].generator, Face(1));
        assert_eq!(behind(&paths, u, 1.5).count(), 1);
        assert_eq!(behind(&paths, u.opposite(), 10.).count(), 2);
    }
}
