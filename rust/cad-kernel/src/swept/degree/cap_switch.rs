//! At a cap, an inherited coedge can switch from cap/cap to cap/edge.
//! The other two sectors then have the same tangent plane. Use the
//! restricted normal speed to leave that plane (CapSwitch.lean).
use super::*;
use Generator::{Edge, End, Face, Start};
use SeamKind::{Boundary, Crossing};

impl Envelope<'_> {
    pub(super) fn cap_switch(&self, fan: &[Seam], reach: f64) -> Option<Vec<Seam>> {
        let &[a, b] = fan else { return None };
        if a.kind != Boundary || b.kind != Boundary {
            return None;
        }
        let [h, middle] = a.sides;
        let z = b.sides[1];
        let (edge, cap) = if matches!(h.generator, Edge(_)) {
            (h, z)
        } else {
            (z, h)
        };
        let Edge(i) = edge.generator else { return None };
        let (j, k, sign) = match (cap.generator, middle.generator) {
            (Start(j), Start(k)) => (j, k, 1.),
            (End(j), End(k)) => (j, k, -1.),
            _ => return None,
        };
        let id = *self.edges.get(i)?;
        let co = self.material_coedge(id, j)?;
        self.material_coedge(id, k)?;
        // The two inherited sides force equal time on the third.
        // junction adds the missing contact equation in this case.
        let closing = Seam {
            kind: Crossing,
            point: scale(add(a.point, b.point), 0.5),
            sides: [z, h],
            tangent: [0.; 3],
        };
        let corner = self.junction(&[a, b, closing], reach)?;
        let (edge, cap) = if matches!(h.generator, Edge(_)) {
            (corner.sectors[0], corner.sectors[2])
        } else {
            (corner.sectors[2], corner.sectors[0])
        };
        let t = cap.args[2];
        let u = edge.args[0];
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(curve) = &e.curve else {
            return None;
        };
        let f = &self.tool.faces()[j];
        let [du, dv] = co.pcurve.derivative(u, e, &f.surface, self.tool.vertices());
        let pose = self.pose(t)?;
        let (_, a, b, w, g) = self.contact(j, cap.args, pose)?;
        let n = cross(a, b);
        let along = g[0] * du + g[1] * dv;
        if along == 0. || !along.is_finite() {
            return None;
        }
        let theta = theta::scaled_theta(a, b, n, w, g, 1.);
        let (_, q) = curve.d1(u);
        let mut found = Vec::new();
        // Time runs into the sweep on both caps. The three predictions
        // correspond to the wall contact, the cap and their return.
        for (kind, rate) in [
            (SeamKind::Tangent, -g[2] / along),
            (SeamKind::Cap, -(g[2] + theta) / along),
            (Crossing, -(g[2] + 0.5 * theta) / along),
        ] {
            let velocity = pose.vector(add(w, scale(q, rate)));
            let speed = norm(velocity);
            if !(speed > 0. && speed.is_finite()) {
                continue;
            }
            for fraction in [0.45, 0.08] {
                let dt = sign * fraction * reach / speed;
                if !(self.span[0]..=self.span[1]).contains(&(t + dt)) {
                    continue;
                }
                let point = add(corner.point, scale(velocity, dt));
                let result = match kind {
                    SeamKind::Cap => self.cap_contact(cap, point).ok().flatten(),
                    SeamKind::Tangent => self
                        .join(
                            edge,
                            Hit {
                                generator: Face(j),
                                ..cap
                            },
                            point,
                        )
                        .ok()
                        .flatten(),
                    Crossing => {
                        let mut h = edge;
                        h.args = [u + rate * dt, 0., t + dt];
                        let Some(line) = Line::new(point, cap.normal) else {
                            continue;
                        };
                        let lift = |v: Hit| {
                            self.solve(&index::Seed::local(self, v.generator)?, line, v.args)
                        };
                        let (Some(x), Some(y)) = (lift(h), lift(cap)) else {
                            continue;
                        };
                        self.intersect([x, y], point).ok().flatten()
                    }
                    _ => unreachable!(),
                };
                if let Some(s) = result {
                    if norm(sub(s.point, point)) < 0.5 * fraction * reach
                        && s.sides.iter().all(|h| dot(h.normal, cap.normal) > 0.8)
                    {
                        found.push(s);
                        break;
                    }
                }
            }
        }
        Some(found)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn diagonal_translation_seeds_both_caps_of_each_silhouette_edge() {
        let tool = crate::build::block([-1.; 3], [1.; 3]).unwrap();
        let path = Trajectory::bezier_tumble([0.; 3], [0., 1., 2., 3.].map(|t| [t, t, t]), [0.; 3])
            .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 32).unwrap();
        let starts = env.cap_seeds(&[]);
        // Six cube edges separate faces with opposite velocity signs.
        // The two caps retain opposite incident faces on each one.
        let mut rims = std::collections::BTreeMap::new();
        for s in &starts {
            if s.kind != Boundary {
                continue;
            }
            for [a, b] in [s.sides, [s.sides[1], s.sides[0]]] {
                if let Edge(i) = a.generator {
                    let pair = rims.entry(i).or_insert([None; 2]);
                    let (side, f) = match b.generator {
                        Start(f) => (0, f),
                        End(f) => (1, f),
                        _ => continue,
                    };
                    assert_eq!(a.args[2], side as f64);
                    assert!(pair[side].replace(f).is_none());
                }
            }
        }
        assert_eq!(rims.len(), 6);
        for [a, b] in rims.values() {
            assert_ne!(a.unwrap(), b.unwrap());
        }
        // Followed along the whole of their edges, two long, they start nothing.
        let along = |s: Seam| {
            [-2., 0., 2.].map(|x| Seam { point: add(s.point, scale(s.tangent, x)), ..s }).to_vec()
        };
        let known = starts.into_iter().map(along).collect::<Vec<_>>();
        assert!(env.cap_seeds(&known).is_empty());
    }

    // Rotate the bottom front edge about Z, translating in Z and
    // optionally X. In the Y=-1 wall the outward speed is -x+a*sin t.
    // At x=t=0, theta=-1-2a. For a=0 the returning intersection has
    // body x=-tan(t/2). For a=-2 the two contacts separate instead.
    #[test]
    fn wall_switch_distinguishes_return_from_contacts() {
        let tool = crate::build::block([-1.; 3], [1.; 3]).unwrap();
        let edge = tool
            .edges()
            .iter()
            .position(|e| {
                e.v.iter().all(|&v| {
                    let [_, y, z] = tool.vertex(v).point();
                    y == -1. && z == -1.
                })
            })
            .unwrap();
        let id = tool.edge_ids().nth(edge).unwrap();
        let face = |axis: usize| {
            tool.edge_uses(id)
                .iter()
                .map(|s| s.face.index())
                .find(|&i| tool.faces()[i].surface.frame().z[axis].abs() > 0.99)
                .unwrap()
        };
        let (wall, base) = (face(1), face(2));
        for a in [0., -2.] {
            let path = Trajectory::bezier_tumble(
                [0.; 3],
                std::array::from_fn(|i| {
                    let t = i as f64 / 3.;
                    [a * t, 0., t]
                }),
                [0., 0., 1.],
            )
            .unwrap();
            let env = Envelope::new(&tool, &path, [0., 1.], 32).unwrap();
            let cap = |i| Hit {
                generator: Start(i),
                args: [0.; 3],
                point: [0., -1., -1.],
                normal: [0., -1., 0.],
                distance: 0.,
            };
            let p = [0.0003, -1., -1.];
            let q = [-0.0003, -1., -1.];
            let u = boundary::nearest(tool.edge(id), q).unwrap().0;
            let h = env
                .rim_witness(edge, u, 0., path.at(0.).unwrap(), q)
                .unwrap();
            let cc = env
                .untrimmed_boundary([cap(wall), cap(base)], p)
                .unwrap()
                .unwrap();
            let ce = env.untrimmed_boundary([cap(base), h], q).unwrap().unwrap();
            let exits = env.cap_switch(&[cc, ce], 0.02).unwrap();
            if a == 0. {
                assert_eq!(exits.len(), 1, "{exits:?}");
                let s = exits[0];
                assert_eq!(s.kind, Crossing);
                let t = s.sides[0].args[2];
                assert!(t > 0. && (s.point[0] - (t / 2.).tan()).abs() < 1e-8);
            } else {
                assert_eq!(
                    exits.iter().map(|q| q.kind).collect::<Vec<_>>(),
                    vec![SeamKind::Tangent, SeamKind::Cap]
                );
            }
        }
    }
}
