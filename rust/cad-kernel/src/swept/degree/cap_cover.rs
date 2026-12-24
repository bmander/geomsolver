//! An isolated material rim may be locally outgoing but already inside
//! the sweep. Cover its continuous parameter interval with interior balls
//! of individual poses of the source solid. See lean/CapCover.lean.
use super::*;
use crate::{
    enclose::Enclosed,
    geom::{Curve, Surface},
    query::Located,
    swept::member::Depth,
    util::interval::Iv,
};
use Generator::{Edge, End, Start};

// A nearest-feature search can miss a closer foot. Independently exclude
// the entire padded ball from each supporting face over its trim domain.
// This even rejects untrimmed extensions entering the ball. Fail closed
// on a missed separation, an unsupported surface, or exhausted work.
fn outside_ball(
    surface: &Surface,
    uv: [[f64; 2]; 2],
    ball: [Iv; 3],
    left: u8,
    budget: &mut usize,
) -> bool {
    if *budget == 0 {
        return false;
    }
    *budget -= 1;
    let patch = surface.enclose(uv);
    if !patch.proved || !patch.bounded() {
        return false;
    }
    if patch
        .at
        .into_iter()
        .zip(ball)
        .any(|(x, y)| x.lo() > y.hi() || x.hi() < y.lo())
    {
        return true;
    }
    if left == 0 {
        return false;
    }
    let k = usize::from(left % 2);
    let [lo, hi] = uv[k];
    let mid = 0.5 * (lo + hi);
    if !(lo < mid && mid < hi) {
        return false;
    }
    let (mut a, mut b) = (uv, uv);
    a[k][1] = mid;
    b[k][0] = mid;
    outside_ball(surface, a, ball, left - 1, budget)
        && outside_ball(surface, b, ball, left - 1, budget)
}

impl Envelope<'_> {
    pub(super) fn covered_cap(&self, path: &[Seam]) -> bool {
        self.cap_interval(path)
            .is_some_and(|(curve, range, time, pad)| {
                let mut depth = Depth::default();
                self.cover_interval(curve, range, time, pad, &mut depth, 6)
            })
    }

    fn cap_interval(&self, path: &[Seam]) -> Option<(&Curve, [f64; 2], f64, f64)> {
        let first = path.first()?;
        if first.kind != SeamKind::Boundary || path.len() < 2 {
            return None;
        }
        let pair = first.sides.map(|s| s.generator);
        let (cap, wall) = match pair {
            [Edge(i), c] | [c, Edge(i)] => (c, Some(i)),
            [Start(i), Start(j)] | [End(i), End(j)] if i != j => (pair[0], None),
            _ => return None,
        };
        let (face, time) = match cap {
            Start(i) => (i, self.span[0]),
            End(i) => (i, self.span[1]),
            _ => return None,
        };
        let incident = |id, f| self.tool.edge_uses(id).iter().any(|u| u.face.index() == f);
        let id = if let Some(i) = wall {
            let id = *self.edges.get(i)?;
            incident(id, face).then_some(id)?
        } else {
            let (Start(j) | End(j)) = pair[1] else {
                return None;
            };
            let mut shared = self
                .tool
                .faces()
                .get(face)?
                .loops
                .iter()
                .flatten()
                .map(|co| co.edge)
                .filter(|&id| incident(id, j));
            let id = shared.next()?;
            if shared.next().is_some() {
                return None;
            }
            id
        };
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let m = self.pose(time)?;
        let pad = 8. * self.source_threshold().max(e.tol());
        let mut range = [e.t[1], e.t[0]];
        for s in path {
            if s.kind != SeamKind::Boundary
                || s.sides.map(|h| h.generator) != pair
                || !s
                    .sides
                    .iter()
                    .all(|h| h.args[2] == time && norm(sub(h.point, s.point)) <= pad)
            {
                return None;
            }
            let u = if wall.is_some() {
                s.sides
                    .iter()
                    .find(|h| matches!(h.generator, Edge(_)))?
                    .args[0]
            } else {
                boundary::nearest(e, m.inverse().point(s.point))?.0
            };
            if !(e.t[0]..=e.t[1]).contains(&u) || !(norm(sub(m.point(c.point(u)), s.point)) <= pad)
            {
                return None;
            }
            range = [range[0].min(u), range[1].max(u)];
        }
        // Cap-cap projection on a nonlinear edge need not be unique.
        // A periodic wall can also wrap through its parameter cut.
        if (wall.is_none() && !matches!(c, Curve::Line { .. })) || e.v[0] == e.v[1] {
            range = e.t;
        }
        (range[0] < range[1]).then_some((c, range, time, pad))
    }

    fn cover_interval(
        &self,
        c: &Curve,
        [a, b]: [f64; 2],
        time: f64,
        pad: f64,
        depth: &mut Depth,
        left: u8,
    ) -> bool {
        let mid = 0.5 * (a + b);
        let patch = c.enclose([[a, b]]);
        if !patch.proved || !patch.bounded() || !(a < mid && mid < b) {
            return false;
        }
        let center = c.point(mid);
        // L1 bounds Euclidean distance, unchanged by the rigid cap pose.
        let mut radius = Iv::point(pad);
        for (x, y) in patch.at.into_iter().zip(center) {
            radius = radius + Iv::point((x - Iv::point(y)).mag());
        }
        let Some(m) = self.pose(time) else {
            return false;
        };
        let source = self
            .theta_source
            .get_or_init(|| Located::new(self.tool, self.source_threshold() * 0.001));
        if !radius.hi().is_finite() {
            return false;
        }
        if let Ok(Some(w)) = depth.cover(
            source,
            self.path,
            self.span,
            m.point(center),
            radius.hi(),
            time,
        ) {
            if w.at != time && w.depth < -radius.hi() {
                let Some(pose) = self.pose(w.at) else {
                    return false;
                };
                let q = pose.inverse().point(m.point(center));
                let ball = q.map(|x| Iv::point(x) + Iv::new(-radius.hi(), radius.hi()));
                let mut budget = 32768;
                if self.tool.faces().iter().zip(&self.domains).all(|(f, d)| {
                    let uv = std::array::from_fn(|k| [d.lo[k], d.hi[k]]);
                    outside_ball(&f.surface, uv, ball, 48, &mut budget)
                }) {
                    return true;
                }
            }
        }
        left > 0
            && self.cover_interval(c, [a, mid], time, pad, depth, left - 1)
            && self.cover_interval(c, [mid, b], time, pad, depth, left - 1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn diagonal() -> Trajectory {
        Trajectory::bezier_tumble(
            [0.; 3],
            [0., 1. / 3., 2. / 3., 1.].map(|t| [0., t, t]),
            [0.; 3],
        )
        .unwrap()
    }

    #[test]
    fn surface_exclusion_rejects_tangency_and_unfinished_boxes() {
        let plane = Surface::Plane(crate::geom::Frame::WORLD);
        let uv = [[-1., 1.]; 2];
        let ball = |z| [Iv::new(-0.1, 0.1), Iv::new(-0.1, 0.1), Iv::new(z, 1.)];
        assert!(!outside_ball(&plane, uv, ball(-0.1), 8, &mut 256));
        assert!(!outside_ball(&plane, uv, ball(0.), 8, &mut 256));
        assert!(!outside_ball(&plane, uv, ball(0.1), 8, &mut 0));
        assert!(outside_ball(&plane, uv, ball(0.1), 8, &mut 1));
    }

    #[test]
    fn only_the_trailing_rim_is_hidden() {
        let tool = crate::build::block([0.; 3], [1.; 3]).unwrap();
        let motion = diagonal();
        let env = Envelope::new(&tool, &motion, [0., 1.], 8).unwrap();
        for y in [0., 1.] {
            let (i, &id) = env
                .edges
                .iter()
                .enumerate()
                .find(|&(_, &id)| {
                    tool.edge(id)
                        .v
                        .iter()
                        .all(|v| tool.vertices()[v.index()].p[1..] == [y, y])
                })
                .unwrap();
            let f = tool.edge_uses(id)[0].face.index();
            let rim = |t: f64| {
                [0.2, 0.8].map(|x| {
                    let point = [x, y + t, y + t];
                    let u = boundary::nearest(tool.edge(id), [x, y, y]).unwrap().0;
                    let h = Hit {
                        point,
                        normal: [0., 1., 0.],
                        distance: 0.,
                        generator: Edge(i),
                        args: [u, 0., t],
                    };
                    let cap = Hit {
                        generator: if t == 0. { Start(f) } else { End(f) },
                        ..h
                    };
                    env.untrimmed_boundary([h, cap], point).unwrap().unwrap()
                })
            };
            assert_eq!(env.covered_cap(&rim(0.)), y == 1.);
            assert_eq!(env.covered_cap(&rim(1.)), y == 0.);
            let mut wrong = rim(1. - y);
            wrong[1].sides[0].args[2] = 0.5;
            assert!(!env.covered_cap(&wrong));
        }
    }

    #[test]
    fn two_hidden_ends_do_not_cover_an_exposed_middle() {
        use crate::geom::Frame;
        use std::f64::consts::FRAC_PI_2;
        let tool = crate::build::block([0.; 3], [1.; 3]).unwrap();
        let motion = diagonal();
        let env = Envelope::new(&tool, &motion, [0., 1.], 8).unwrap();
        // Both ends of the semicircle are interior at t = 0.5.
        // The midpoint sticks out beyond x = 0 at every pose.
        let c = Curve::Circle(
            Frame {
                o: [0.25, 0., 0.],
                ..Frame::WORLD
            },
            0.3,
        );
        let a = FRAC_PI_2;
        let b = 3. * a;
        let covered = |range| env.cover_interval(&c, range, 1., 1e-6, &mut Depth::default(), 6);
        assert!(covered([a, a + 0.1]));
        assert!(covered([b - 0.1, b]));
        assert!(!covered([a, b]));
    }
}
