//! Find where a moving face crosses itself between two neighbouring
//! exposed visits. Along an exposed sheet θ stays positive, so a
//! contact with θ < 0 between them lies on a sheet turned back at two
//! folds, and the exposed ones cross over it. See lean/Pleat.lean.
use super::*;
use Generator::{Edge, Face};

const SAMPLES: usize = 8;

impl Envelope<'_> {
    /// Whether the contacts of one face turn back between two of its
    /// visits, or an edge leaves nothing between two of its own: there it
    /// goes behind one of its faces, whose contact it had left. The samples only witness a pleat. One narrower than their
    /// spacing in the chart is not seen.
    pub(super) fn turns_back(&self, a: Hit, b: Hit) -> bool {
        if b.generator != a.generator {
            return false;
        }
        let way = sub(b.args, a.args);
        let way = [way[0], way[1], lag(b.args[2], a.args[2])];
        if let Edge(i) = a.generator {
            let EdgeCurve::Curve(c) = &self.tool.edge(self.edges[i]).curve else { return false };
            return (1..SAMPLES).any(|k| {
                let f = k as f64 / SAMPLES as f64;
                let [u, _, t] = add(a.args, scale(way, f));
                self.pose(t).is_some_and(|m| self.rim_witness(i, u, t, m, c.d1(u).0).is_none())
            });
        }
        let Face(i) = a.generator else { return false };
        (1..SAMPLES).any(|k| {
            let f = k as f64 / SAMPLES as f64;
            let x = add(a.args, scale(way, f));
            self.nearest_contact(i, x)
                .and_then(|args| self.contact_theta(Hit { args, ..a }))
                .is_some_and(|t| t < 0.)
        })
    }

    /// The zero of the normal speed that a few least steps reach, each
    /// chart coordinate weighed by how far it moves the point.
    fn nearest_contact(&self, i: usize, mut x: V) -> Option<V> {
        for _ in 0..4 {
            let (_, u, v, w, d) = self.contact(i, x, self.pose(x[2])?)?;
            let weight = [u, v, w].map(|a| 1. / dot(a, a).max(f64::MIN_POSITIVE));
            let rate = d[0] * d[0] * weight[0] + d[1] * d[1] * weight[1] + d[2] * d[2] * weight[2];
            let step = dot(w, cross(u, v)) / rate;
            for k in 0..3 {
                x[k] -= step * d[k] * weight[k];
            }
            if !self.during(x[2]) {
                return None;
            }
            if step * step * rate < self.tol * self.tol {
                break;
            }
        }
        self.domains[i].contains(self.tool, i, [x[0], x[1]]).then_some(x)
    }

    /// Halve the step between two visits on either side of a pleat
    /// until it is within `reach`, by the exposed visit at its middle.
    pub(super) fn close_on_pleat(&self, mut a: Hit, mut b: Hit, reach: f64) -> Option<[Hit; 2]> {
        for _ in 0..24 {
            if !self.turns_back(a, b) {
                return None;
            }
            let width = norm(sub(b.point, a.point));
            if width <= reach {
                return Some([a, b]);
            }
            let d = normalised(add(a.normal, b.normal))?;
            let m = self
                .section(scale(add(a.point, b.point), 0.5), d)
                .ok()?
                .into_iter()
                .filter(|h| {
                    h.generator == a.generator && h.distance.abs() < width && dot(h.normal, d) > 0.
                })
                .min_by(|x, y| x.distance.abs().total_cmp(&y.distance.abs()))?;
            if self.turns_back(a, m) {
                b = m
            } else {
                a = m
            }
        }
        None
    }

    /// Whether a crossing's two visits are one: one place of the tool at one
    /// time. A face and its own edge are met so all along the edge, and do not
    /// cross there.
    pub(super) fn one_visit(&self, s: &Seam) -> bool {
        let [a, b] = s.sides;
        let body = |h: Hit| Some(self.pose(h.args[2])?.inverse().point(h.point));
        lag(a.args[2], b.args[2]).abs() < 1e-5
            && matches!((body(a), body(b)), (Some(p), Some(q)) if norm(sub(p, q)) < 1e-5 * self.size)
    }

    /// The same of two generators that share a trim, where they cross one
    /// another: about their trim the two visits come together in the tool as
    /// they do in space, about a crossing they stay apart in it.
    pub(super) fn close_on_crossing(&self, mut a: Hit, mut b: Hit, reach: f64) -> Option<[Hit; 2]> {
        let body = |h: Hit| Some(self.pose(h.args[2])?.inverse().point(h.point));
        for _ in 0..24 {
            let width = norm(sub(b.point, a.point));
            if width <= reach {
                return (norm(sub(body(a)?, body(b)?)) > 4. * reach).then_some([a, b]);
            }
            let d = normalised(add(a.normal, b.normal))?;
            let m = self
                .section(scale(add(a.point, b.point), 0.5), d)
                .ok()?
                .into_iter()
                .filter(|h| h.distance.abs() < width && dot(h.normal, d) > 0.)
                .min_by(|x, y| x.distance.abs().total_cmp(&y.distance.abs()))?;
            if m.generator == a.generator {
                a = m
            } else if m.generator == b.generator {
                b = m
            } else {
                return None;
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nurbs::Net;

    // The roof z = uv + u² - u⁴ slides along u. What it leaves is the
    // highest point over u at each v, near u = ±√½ with the sign of v.
    // The two meet on the crease v = 0, z = ¼, over the contact at u = 0.
    #[test]
    fn a_sliding_double_ridge_creases_where_its_heights_agree() {
        let rows = [(-1., 0.), (-0.5, 1.), (0., -4. / 3.), (0.5, 1.), (1., 0.)];
        let roof = Net::of(
            4,
            1,
            [[-1.; 5], [1.; 5]].concat(),
            vec![-1., -1., 1., 1.],
            rows.map(|(u, h)| [-1., 1.].map(|v| [u, v, u * v + h]).to_vec()).to_vec(),
            None,
        );
        let floor = |x: f64| vec![[x, -1., -3.], [x, 1., -3.]];
        let wall = |a, b| {
            let ends = vec![-1., -1., 1., 1.];
            Net::of(1, 1, ends.clone(), ends, vec![a, b], None)
        };
        let walls = [
            wall(roof.poles[4].clone(), floor(1.)),
            wall(floor(1.), floor(-1.)),
            wall(floor(-1.), roof.poles[0].clone()),
        ];
        let panels = std::iter::once(roof).chain(walls).collect();
        let tool = crate::build::lofted([0.; 3], [0., 1., 0.], [-1., 1.], vec![panels]).unwrap();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [0., 4. / 3., 8. / 3., 4.].map(|x| [x, 0., 0.]),
            [0.; 3],
        )
        .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
        let top = |y: f64| *env.section([2.1, y, 0.], [0., 0., 1.]).unwrap().last().unwrap();
        assert!(!env.turns_back(top(0.1), top(0.4)));
        for [y, z] in [[-0.3, 0.2], [0.1, -0.4]] {
            let (a, b) = (top(y), top(z));
            assert!(a.generator == b.generator && (a.args[0] - b.args[0]).abs() > 1.);
            let [a, b] = env.close_on_pleat(a, b, 1e-3).unwrap();
            assert!(norm(sub(a.point, b.point)) <= 1e-3 && a.point[1] * b.point[1] < 0.);
            let mid = scale(add(a.point, b.point), 0.5);
            let s = env.intersect([a, b], mid).unwrap().unwrap();
            assert!(s.point[1].abs() < 1e-9 && (s.point[2] - 0.25).abs() < 1e-9);
        }
    }
}
