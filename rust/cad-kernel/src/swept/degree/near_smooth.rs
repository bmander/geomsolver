//! Continuation along a common material edge with slightly different
//! incident jets. See NearSmooth.lean for the local error tests.
use super::*;
use crate::{enclose::Enclosed, topo::EdgeId, util::interval::Interval};
use Generator::Face;

fn projected(n: V, edge: V) -> Option<V> {
    normalised(sub(n, scale(edge, dot(n, edge))))
}

impl Envelope<'_> {
    fn regular_incident(&self, h: Hit) -> Option<()> {
        (self.contact_theta(h)? > 0.).then_some(())
    }

    // The two contacts are solved independently. Collapse only a
    // section whose entire intervening parameter box fits inside the
    // uncertainty ball. Keep the original visits, including time.
    fn thin_section(&self, id: EdgeId, pair: [Seam; 2], step: f64) -> Option<Seam> {
        let sides = pair.map(|s| s.sides[1]);
        let point = scale(add(sides[0].point, sides[1].point), 0.5);
        // A short physical strip is not an inherited pcurve error.
        // Its entire box must fit even with no exchange allowance.
        let tol = crate::geom::tolerance(self.size);
        let mean = normalised(add(sides[0].normal, sides[1].normal))?;
        let tilt = norm(sub(sides[0].normal, mean)).max(norm(sub(sides[1].normal, mean)));
        let gap = norm(sub(sides[0].point, sides[1].point));
        if gap > tol || tilt > 1e-6 || gap + step * tilt > tol {
            return None;
        }
        let [[u, _, t], [v, _, r]] = pair.map(|s| s.sides[0].args);
        self.thin_box(id, [u, v], [t, r], point)?;
        Some(Seam {
            kind: SeamKind::Smooth,
            point,
            tangent: pair[0].tangent,
            sides,
        })
    }

    // Enclose the full material edge × time rectangle about a common
    // spatial witness, including the motion between the two visits.
    pub(super) fn thin_box(
        &self,
        id: EdgeId,
        [u, v]: [f64; 2],
        [t, r]: [f64; 2],
        point: V,
    ) -> Option<()> {
        let tol = crate::geom::tolerance(self.size);
        let EdgeCurve::Curve(c) = &self.tool.edge(id).curve else {
            return None;
        };
        let patch = c.enclose([[u.min(v), u.max(v)]]);
        if !patch.proved || !patch.bounded() {
            return None;
        }
        let mid = (t + r) * 0.5;
        let inverse = self.pose(mid)?.inverse();
        let x = inverse.point(point);
        let d = std::array::from_fn(|k| {
            (patch.at[k].lo() - x[k])
                .abs()
                .max((patch.at[k].hi() - x[k]).abs())
        });
        let domain = Interval::new(t.min(r), t.max(r)).ok()?;
        let dt = (mid - t).abs().max((mid - r).abs());
        let radius = norm(d);
        let speed = self.path.inverse_point_speed_bound(point, domain).ok()?;
        if !radius.is_finite() || radius > tol {
            return None;
        }
        if radius + speed * dt > tol {
            // The motion-wide sum of speeds loses cancellation between
            // rotation and translation. Taylor-expand the inverse point
            // at the middle time, bounding its acceleration on the box.
            let acc = self
                .path
                .inverse_point_acceleration_bound(point, domain)
                .ok()?;
            let drift = dt * (norm(inverse.velocity(point)) + 0.5 * acc * dt);
            if !drift.is_finite() || radius + drift > tol {
                return None;
            }
        }
        Some(())
    }

    // The pcurve on one surface may be an inverse projection of the
    // source curve. Only remove its along-edge component when the
    // resulting tangent-plane error fits over the full material span.
    pub(super) fn edge_station(
        &self,
        id: EdgeId,
        base: Seam,
        other: usize,
        width: f64,
    ) -> Option<Seam> {
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let [edge, h] = base.sides;
        let [u, _, t] = edge.args;
        let m = self.pose(t)?;
        let (p, du) = c.d1(u);
        let tangent = normalised(m.vector(du))?;
        if dot(tangent, h.normal).abs() > 1e-8 {
            return None;
        }
        let f = &self.tool.faces()[other];
        let uv = self
            .material_coedge(id, other)?
            .pcurve
            .at(u, e, &f.surface, self.tool.vertices());
        let n = scale(
            m.vector(f.surface.normal(uv)?),
            if f.reversed { -1. } else { 1. },
        );
        let y = m.point(f.surface.point(uv));
        let error = norm(sub(y, edge.point))
            .max(norm(sub(h.point, edge.point)))
            .max(norm(sub(h.point, y)));
        let v = m.vector(Twist::body(m).velocity(p));
        let a = projected(h.normal, tangent)?;
        let b = projected(n, tangent)?;
        let tilt = norm(sub(n, b)).max(norm(sub(h.normal, a)));
        // Even if the swept edge is nearly stationary, limit the loss
        // of normal support at model scale (1 - cos angle = tilt²/2).
        if error + width * tilt + 0.5 * self.size * tilt * tilt > self.source_threshold()
            || norm(sub(a, b)) > 1e-6
            || dot(b, v).abs() > 1e-6 * norm(v)
        {
            return None;
        }
        let second = Hit {
            generator: Face(other),
            args: [uv[0], uv[1], t],
            point: y,
            normal: n,
            distance: 0.,
        };
        self.regular_incident(second)?;
        Some(Seam {
            kind: SeamKind::Smooth,
            sides: [h, second],
            ..base
        })
    }

    pub(super) fn near_smooth_arc(&self, a: Seam, b: Seam) -> Option<Vec<Seam>> {
        let [Face(i), Face(j)] = a.sides.map(|h| h.generator) else {
            return None;
        };
        if i == j
            || a.kind != SeamKind::Smooth
            || b.kind != a.kind
            || a.sides.map(|h| h.generator) != b.sides.map(|h| h.generator)
        {
            return None;
        }
        let tol = self.source_threshold();
        let local = |s: Seam| {
            self.pose(s.sides[0].args[2])
                .map(|m| m.inverse().point(s.point))
        };
        let (p, q) = (local(a)?, local(b)?);
        let mut edges = self.tool.faces()[i]
            .loops
            .iter()
            .flatten()
            .filter_map(|co| {
                let id = co.edge;
                if !self.tool.edge_uses(id).iter().any(|u| u.face.index() == j) {
                    return None;
                }
                let e = self.tool.edge(id);
                let (u, d) = boundary::nearest(e, p)?;
                let (v, r) = boundary::nearest(e, q)?;
                (d.max(r) <= tol).then_some((id, u, v))
            });
        let (id, u, v) = edges.next()?;
        if edges.next().is_some() {
            return None;
        }
        let EdgeCurve::Curve(c) = &self.tool.edge(id).curve else {
            return None;
        };
        let patch = c.enclose([[u.min(v), u.max(v)]]);
        if !patch.proved || !patch.bounded() {
            return None;
        }
        let width = norm(patch.at.map(|x| x.hi() - x.lo()));
        let delta = sub(b.point, a.point);
        let len = norm(delta);
        let axis = normalised(delta)?;
        let n = ((len / (self.size * 0.0005)).ceil() as usize).max(8);
        for h in a.sides.into_iter().chain(b.sides) {
            self.regular_incident(h)?;
        }
        let mut last = a;
        let mut params = [u; 2];
        let mut arc = vec![];
        for k in 1..n {
            let r = k as f64 / n as f64;
            let p = add(a.point, scale(delta, r));
            let t = a.sides[0].args[2] * (1. - r) + b.sides[0].args[2] * r;
            let solve = |face| {
                self.section_contact(
                    id.index(),
                    [u * (1. - r) + v * r, t],
                    face,
                    None,
                    Some(p),
                    Some(axis),
                )
                .ok()
                .flatten()
            };
            let (l, h) = (solve(i)?, solve(j)?);
            for (slot, s) in params.iter_mut().zip([l, h]) {
                self.regular_incident(s.sides[1])?;
                let [w, _, time] = s.sides[0].args;
                if (w - *slot) * (v - u) <= 0.
                    || !(u.min(v)..=u.max(v)).contains(&w)
                    || dot(s.tangent, axis).abs() < 0.98
                    || (time - t).abs() > 0.001 * (self.span[1] - self.span[0])
                    || norm(sub(s.point, p)) > 0.03 * len
                {
                    return None;
                }
                *slot = w;
            }
            let mut z = self
                .thin_section(id, [l, h], 2. * len / n as f64)
                .or_else(|| self.edge_station(id, l, j, width))
                .or_else(|| {
                    self.edge_station(id, h, i, width).map(|mut q| {
                        q.sides.swap(0, 1);
                        q
                    })
                })?;
            z.tangent = scale(z.tangent, dot(z.tangent, axis).signum());
            if norm(sub(z.point, last.point)) > 2. * len / n as f64
                || z.sides
                    .iter()
                    .zip(last.sides)
                    .any(|(s, t)| dot(s.normal, t.normal) < 0.98)
            {
                return None;
            }
            arc.push(z);
            last = z;
        }
        if norm(sub(last.point, b.point)) > 2. * len / n as f64
            || b.sides
                .iter()
                .zip(last.sides)
                .any(|(h, z)| dot(h.normal, z.normal) < 0.98)
        {
            return None;
        }
        Some(arc)
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::build::{prism, Profile, ProfileEdge};

    // The two planes meet on the Z axis. Under (k(t-t²),speed*t,0)
    // the positive-X side contacts at 1/2 and its neighbour at
    // 1/2 + bend*speed/(2k). Their separation is a real edge strip.
    pub(in super::super) fn wedge_motion(
        bend: f64,
        speed: f64,
        k: f64,
    ) -> (crate::Brep, Trajectory) {
        let points = [
            [-1., -1., 0.],
            [0., -1., 0.],
            [0., 0., 0.],
            [-bend, 1., 0.],
            [-1., 1., 0.],
        ];
        let edges = (0..points.len())
            .map(|i| ProfileEdge::Line {
                a: points[i],
                b: points[(i + 1) % points.len()],
            })
            .collect();
        let tool = prism(
            &Profile {
                origin: [0.; 3],
                normal: [0., 0., 1.],
                loops: vec![edges],
                names: vec![],
            },
            0.,
            1.,
        )
        .unwrap();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            std::array::from_fn(|i| {
                [
                    if i == 1 || i == 2 { k / 3. } else { 0. },
                    speed * i as f64 / 3.,
                    0.,
                ]
            }),
            [0.; 3],
        )
        .unwrap();
        (tool, path)
    }

    fn wedge(bend: f64, speed: f64, k: f64) -> Option<Vec<Seam>> {
        let (tool, path) = wedge_motion(bend, speed, k);
        let env = Envelope::new(&tool, &path, [0., 1.], 16)
            .unwrap()
            .with_source_uncertainty(5e-7)
            .unwrap();
        let (id, e) = tool
            .edges()
            .iter()
            .enumerate()
            .find(|(_, e)| {
                e.v.iter().all(|v| {
                    let [x, y, _] = tool.vertex(*v).point();
                    x == 0. && y == 0.
                })
            })
            .unwrap();
        let uses = tool.edge_uses(env.edges[id]);
        let station = |r: f64| {
            let u = e.t[0] + r * (e.t[1] - e.t[0]);
            let hit = |n: usize| {
                env.coedge_contact(id, u, 0.5, uses[n].face.index(), None, None)
                    .unwrap()
                    .unwrap()
            };
            let (l, r) = (hit(0), hit(1));
            Seam {
                kind: SeamKind::Smooth,
                point: scale(add(l.point, r.point), 0.5),
                sides: [l.sides[1], r.sides[1]],
                tangent: l.tangent,
            }
        };
        let (a, b) = (station(0.4), station(0.403));
        let arc = env.near_smooth_arc(a, b)?;
        let rev = env.near_smooth_arc(b, a).unwrap();
        for (x, y) in arc.iter().zip(rev.iter().rev()) {
            assert!(norm(sub(x.point, y.point)) < 1e-11);
            let [l, r] = x.sides;
            assert!(
                (lag(l.args[2], r.args[2]).abs() - (bend * speed / (2. * k)).abs()).abs() < 1e-12
            );
            assert!((l.point[2] - r.point[2]).abs() < 1e-11);
        }
        Some(arc)
    }

    #[test]
    fn exposure_is_independent_of_index_and_reverses_with_tangent() {
        let (tool, path) = wedge_motion(1.5e-6, 0.01, 1.);
        let s = wedge(1.5e-6, 0.01, 1.).unwrap()[3];
        let mut order = None;
        for n in [4, 16, 64] {
            let env = Envelope::new(&tool, &path, [0., 1.], n)
                .unwrap()
                .with_source_uncertainty(5e-7)
                .unwrap();
            let k = env.exposed_order(s).unwrap();
            assert_eq!(*order.get_or_insert(k), k);
            assert_eq!(
                env.exposed_order(Seam {
                    tangent: scale(s.tangent, -1.),
                    ..s
                }),
                Some(1 - k)
            );
            assert!(env
                .exposed_order(Seam {
                    sides: [s.sides[0]; 2],
                    ..s
                })
                .is_none());
        }
    }

    #[test]
    fn remote_pose_hides_both_regular_lifts() {
        let (tool, path) = wedge_motion(1.5e-6, 0.01, 1.);
        let s = wedge(1.5e-6, 0.01, 1.).unwrap()[3];
        // Disjoint from the wedge at every pose. At the start of the
        // motion the sphere covers the wedge's mid-time seam.
        let tool = tool.joined(&crate::build::sphere(s.point, [0., 0., 1.], 0.001).unwrap());
        let env = Envelope::new(&tool, &path, [0., 1.], 16)
            .unwrap()
            .with_source_uncertainty(5e-7)
            .unwrap();
        assert!(env.exposed_order(s).is_none());
    }

    #[test]
    fn retains_both_contacts_only_for_an_unresolvable_strip() {
        let arc = wedge(1.5e-6, 0.01, 1.).unwrap();
        assert!(arc.iter().all(|s| s.sides[0].args[2] != s.sides[1].args[2]));
        // Same angle, wider strip. It fits the exchange allowance,
        // but cannot be represented as a single kernel edge.
        assert!(wedge(1.5e-6, 0.5, 1.).is_none());
        assert!(wedge(1e-3, 0.01, 1.).is_none());
    }

    #[test]
    fn rapid_translation_at_a_turnaround() {
        // A large peak speed but a small inverse velocity inside
        // the contact bracket. The two roots are 7.5e-10 apart.
        let arc = wedge(1.5e-6, 1., 1000.).unwrap();
        for s in arc {
            assert!(norm(sub(s.sides[0].point, s.sides[1].point)) < 1e-9);
        }
    }

    #[test]
    fn rejects_a_returning_sheet() {
        assert!(wedge(1.5e-6, 0.01, -1.).is_none());
    }

    #[test]
    fn projection_removes_only_the_along_edge_component() {
        let edge = [1., 0., 0.];
        let n = unit([4e-6, 0., 1.]);
        let p = projected(n, edge).unwrap();
        assert!(norm(sub(p, [0., 0., 1.])) < 1e-14);
        let crease = projected(unit([4e-6, 1e-3, 1.]), edge).unwrap();
        assert!(norm(sub(p, crease)) > 9e-4);
        assert!(projected(edge, edge).is_none());
    }
}
