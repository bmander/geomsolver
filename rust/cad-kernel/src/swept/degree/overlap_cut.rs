//! Two independent contact charts can overlap where the approximation
//! by a common material edge ends. See lean/OverlapCut.lean.
use super::*;

// Signed displacement along the common normal ray. Only use a
// transverse sign bracket with the same relative slope at both ends.
#[derive(Clone, Copy)]
struct Cut {
    seam: Seam,
    x: f64,
    height: f64,
    slope: f64,
}

fn bracket(samples: impl IntoIterator<Item = Cut>, noise: f64) -> Option<[Cut; 2]> {
    let mut last: Option<Cut> = None;
    let mut pair = None;
    for s in samples {
        if !s.height.is_finite() || !s.slope.is_finite() || !s.x.is_finite() {
            return None;
        }
        if s.height.abs() <= noise {
            continue;
        }
        if let Some(l) = last {
            if l.height * s.height < 0. {
                let delta = s.height - l.height;
                if pair.is_some() || s.x <= l.x || !(l.slope * delta > 0. && s.slope * delta > 0.) {
                    return None;
                }
                pair = Some([l, s]);
            }
        }
        last = Some(s);
    }
    pair
}

// The return to the fixed cap can bend sharply in a span of only
// a few tolerances. Verify section order and the sampled midpoint
// deviation instead of treating the whole return as a straight line.
fn cap_order(arm: &mut [Seam], tol: f64) -> Option<()> {
    let chord = sub(arm.last()?.point, arm[0].point);
    let step = scale(chord, 1. / (arm.len() - 1) as f64);
    let axis = normalised(step)?;
    for pair in arm.windows(2) {
        let d = sub(pair[1].point, pair[0].point);
        if (dot(d, axis) - norm(step)).abs() > 0.01 * tol
            || norm(d) > 2. * norm(step)
            || pair[0]
                .sides
                .iter()
                .zip(pair[1].sides)
                .any(|(a, b)| a.generator != b.generator || dot(a.normal, b.normal) < 0.999)
        {
            return None;
        }
    }
    for w in arm.windows(3) {
        let a = sub(w[1].point, w[0].point);
        let b = sub(w[2].point, w[1].point);
        if dot(a, b) <= 0. || norm(sub(a, b)) > 2. * tol {
            return None;
        }
    }
    order::direct(arm)
}

pub(super) struct Join {
    corner: Junction,
    triple: Junction,
    splice: Junction,
    cap: Vec<Seam>,
    moving: Vec<Seam>,
    arms: [Vec<Seam>; 3],
}

impl Envelope<'_> {
    fn overlap_lift(&self, h: Hit, line: Line) -> Option<Hit> {
        let mut q = self.solve(&index::Seed::local(self, h.generator)?, line, h.args)?;
        if self.contact_theta(q)? <= 0. || dot(q.normal, line.dir) < 0.999 {
            return None;
        }
        q.distance = 0.;
        Some(q)
    }

    // At a multiple knot an inverse pcurve can oscillate between
    // opposite one-sided derivatives. Start Newton inside the trim.
    // This offset is only an initial guess, never a moved source edge.
    fn interior_seed(&self, base: Hit, other: Hit, width: f64) -> Option<Hit> {
        let Generator::Edge(k) = base.generator else {
            return None;
        };
        let Face(i) = other.generator else {
            return None;
        };
        let id = self.edges[k];
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(curve) = &e.curve else {
            return None;
        };
        let [u, _, t] = base.args;
        let co = self.material_coedge(id, i)?;
        let f = &self.tool.faces()[i];
        let [a, b] = co.pcurve.at(u, e, &f.surface, self.tool.vertices());
        let (_, x, y) = f.surface.d1([a, b]);
        let n = cross(x, y);
        let inward = normalised(cross(curve.d1(u).1, n))?;
        let d = scale(
            inward,
            if co.reversed != f.reversed {
                width
            } else {
                -width
            },
        );
        let jac = dot(n, n);
        Some(Hit {
            args: [
                a + dot(cross(d, y), n) / jac,
                b + dot(cross(x, d), n) / jac,
                t,
            ],
            ..other
        })
    }

    fn overlap_station(&self, base: Seam, other: Hit, width: f64, axis: V) -> Option<Seam> {
        let [edge, h] = base.sides;
        let g = self.interior_seed(edge, other, width)?;
        let normal = h.normal;
        let dir = normalised(cross(normal, axis))?;
        let noise = 4. * f64::EPSILON * (self.size + norm(base.point));
        let samples = (-12..=12).filter_map(|i| {
            let x = width * i as f64 / 12.;
            let line = Line::new(add(base.point, scale(dir, x)), normal)?;
            let a = self.overlap_lift(h, line)?;
            let b = self.overlap_lift(g, line)?;
            let slope = |n| dot(dir, n) / dot(normal, n);
            Some(Cut {
                seam: link(a, b, Crossing),
                x,
                height: dot(sub(a.point, b.point), normal),
                slope: slope(b.normal) - slope(a.normal),
            })
        });
        let [l, r] = bracket(samples, noise)?;
        for seed in [l, r] {
            let Some(q) = self.contact_cut(seed.seam, base.point, axis) else {
                continue;
            };
            let offset = dot(sub(q.point, base.point), dir);
            let [a, b] = q.sides;
            if (l.x..=r.x).contains(&offset)
                && norm(sub(q.point, base.point)) < 2. * width
                && dot(q.tangent, axis).abs() > 0.98
                && self.contact_theta(a)? > 0.
                && self.contact_theta(b)? > 0.
            {
                return Some(q);
            }
        }
        None
    }

    fn overlap_triple(&self, origin: Hit, d: Seam, dir: V) -> Option<Junction> {
        let tol = crate::geom::tolerance(self.size);
        let noise = 4. * f64::EPSILON * (self.size + norm(origin.point));
        let samples = (-32..=32).filter_map(|i| {
            let p = add(origin.point, scale(dir, i as f64 * tol));
            let q = self.cap_station(d.sides[1], p).ok()??;
            let [a, b] = q.sides;
            let y = self.overlap_lift(origin, Line::new(q.point, a.normal)?)?;
            let x = dot(sub(q.point, origin.point), dir);
            let tangent = scale(q.tangent, dot(q.tangent, dir).signum());
            let slope = -dot(tangent, y.normal) / dot(a.normal, y.normal);
            Some(Cut {
                seam: link(b, y, Crossing),
                x,
                height: dot(sub(y.point, a.point), a.normal),
                slope,
            })
        });
        let [l, r] = bracket(samples, noise)?;
        for seed in [l, r] {
            let [x, y] = seed.seam.sides;
            let cap = Hit {
                generator: d.sides[1].generator,
                ..x
            };
            let Some(tri) = self.junction(
                &[
                    link(x, cap, Cap),
                    link(cap, y, Crossing),
                    link(y, x, Crossing),
                ],
                64. * tol,
            ) else {
                continue;
            };
            if (l.x..=r.x).contains(&dot(sub(tri.point, origin.point), dir)) && tri.gap < self.tol {
                return Some(tri);
            }
        }
        None
    }

    pub(super) fn cap_overlap(
        &self,
        paths: &[Vec<Seam>],
        uses: [EndUse; 4],
        reach: f64,
    ) -> Option<Join> {
        let [a, b, c, d] = uses.map(|u| end_seam(paths, u));
        let [j, i] = c.sides;
        let Face(k) = j.generator else { return None };
        let (id, u) = self.transition_edge(c)?;
        let span = self.span[1] - self.span[0];
        let t = a.sides[0].args[2];
        if (t - j.args[2]).abs() > 0.01 * span
            || self.contact_theta(i)? <= 0.
            || self.contact_theta(j)? <= 0.
            || dot(outward(c, uses[2]), normalised(sub(a.point, c.point))?) < 0.98
        {
            return None;
        }
        let corner = self.junction(&[a, b, link(b.sides[1], a.sides[0], Crossing)], reach)?;
        let [l, r, h] = corner.sectors[..] else {
            return None;
        };
        let m = self.pose(t)?;
        let (v, dist) = boundary::nearest(self.tool.edge(id), m.inverse().point(l.point))?;
        let tol = crate::geom::tolerance(self.size);
        if dist > self.source_threshold()
            || self.contact_theta(h)? <= 0.
            || (t - j.args[2]) * dot(l.normal, m.velocity(m.inverse().point(l.point))) <= 0.
        {
            return None;
        }
        let triple = self.overlap_triple(h, d, scale(outward(d, uses[3]), -1.))?;
        let [x, y, z] = triple.sectors[..] else {
            return None;
        };
        let width = norm(sub(corner.point, triple.point));
        if !(8. * tol..reach.min(64. * tol)).contains(&width)
            || self.contact_theta(x)? <= 0.
            || self.contact_theta(z)? <= 0.
            || (t - z.args[2]) * (t - j.args[2]) <= 0.
        {
            return None;
        }

        let mut arms = [vec![a], vec![b], vec![d]];
        for (arm, (last, idx)) in arms.iter_mut().zip([
            (link(l, r, Boundary), 0),
            (link(r, h, Cap), 1),
            (link(x, y, Cap), 3),
        ]) {
            let s = arm[0];
            let delta = sub(last.point, s.point);
            if norm(delta) > reach || dot(delta, outward(s, uses[idx])) < 0.98 * norm(delta) {
                return None;
            }
            for n in 1..4 {
                let p = add(s.point, scale(delta, n as f64 / 4.));
                let mut q = if idx == 0 {
                    self.untrimmed_boundary(s.sides, p).ok()??
                } else {
                    // On very short spans the final normal-speed residual can
                    // oscillate above the solver tolerance. Move the auxiliary
                    // section, keeping both end constraints and all tolerances.
                    let h = s.sides[usize::from(idx == 3)];
                    [0., 1., -1., 2., -2., 3., -3.]
                        .into_iter()
                        .find_map(|step| {
                            self.cap_station(h, add(p, scale(delta, step / 128.)))
                                .ok()
                                .flatten()
                        })?
                };
                if q.sides[0].generator != s.sides[0].generator {
                    q.sides.swap(0, 1)
                }
                arm.push(q)
            }
            arm.push(last);
            ordered(arm, tol)?;
        }

        let start = link(z, y, Crossing);
        let end = link(h, l, Crossing);
        let mut cap = vec![start];
        let delta = sub(l.point, y.point);
        for n in 1..4 {
            let f = n as f64 / 4.;
            let mut seed = start;
            for (s, e) in seed.sides.iter_mut().zip(end.sides) {
                s.args = add(s.args, scale(sub(e.args, s.args), f));
            }
            let q = self.cap_section(seed, add(y.point, scale(delta, f)), normalised(delta)?)?;
            let [moving, fixed] = q.sides;
            let gap = t - moving.args[2];
            if !(0.0..1.).contains(&(gap / (t - cap.last()?.sides[0].args[2])))
                || gap * dot(fixed.normal, m.velocity(m.inverse().point(fixed.point))) <= 0.
            {
                return None;
            }
            cap.push(q);
        }
        cap.push(end);
        cap_order(&mut cap, tol)?;

        let delta = sub(triple.point, c.point);
        let axis = normalised(delta)?;
        let mut moving = Vec::new();
        let mut prev = [0.; 2];
        for n in 0..64 {
            let f = n as f64 / 64.;
            let base = self
                .section_contact(
                    id.index(),
                    [u + (v - u) * f, j.args[2] + (t - j.args[2]) * f],
                    k,
                    None,
                    Some(add(c.point, scale(delta, f))),
                    Some(axis),
                )
                .ok()??;
            let q = self.overlap_station(base, i, width, axis)?;
            let times = q.sides.map(|h| h.args[2]);
            if (times[1] - times[0]) * (t - j.args[2]) <= 0.
                || (times[0] - base.sides[0].args[2]).abs() > 1e-5 * span
                || (n > 0 && (0..2).any(|idx| (times[idx] - prev[idx]) * (t - j.args[2]) <= 0.))
            {
                return None;
            }
            prev = times;
            moving.push(q);
        }
        let first = moving[0];
        // This is a chart switch, not a fold. Replace only the last
        // station with the two solved visits, and preserve path order.
        let old = &paths[uses[2].arc];
        let before = old[if uses[2].last { old.len() - 2 } else { 1 }];
        let shift = norm(sub(first.point, c.point));
        if norm(sub(z.point, x.point)) > self.tol
            || (t - j.args[2]) * (z.args[2] - prev[0]) <= 0.
            || (t - j.args[2]) * (x.args[2] - prev[1]) <= 0.
            || shift > 2. * width
            || shift > 0.01 * norm(sub(c.point, before.point))
        {
            return None;
        }
        let splice = Junction {
            point: first.point,
            sectors: first.sides.to_vec(),
            gap: norm(sub(first.point, first.sides[1].point)),
        };
        moving.push(link(z, x, Crossing));
        moving.reverse();
        ordered(&mut moving, tol)?;
        Some(Join {
            corner,
            triple,
            splice,
            cap,
            moving,
            arms,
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
        if !crate::util::par::map_in_order(&samples, |&s| env.cap_exposed(s))
            .into_iter()
            .all(|v| v)
        {
            return;
        }
        let old = paths.len();
        let cap = EndUse::at(2 * old, 0);
        let moving = EndUse::at(2 * old + 2, 0);
        let mut vertices = net.vertices.clone();
        vertices.push((self.corner, vec![a, b, cap.opposite()]));
        vertices.push((self.triple, vec![d, cap.other(), moving]));
        vertices.push((self.splice, vec![c, moving.opposite().other()]));
        paths.extend([self.cap, self.moving]);
        if let Ok(next) = Network::assemble(paths, vertices) {
            for (z, mut arm) in [a, b, d].into_iter().zip(self.arms) {
                arm.remove(0);
                interior::extend_path(paths, z, &mut arm);
            }
            *net = next;
        } else {
            paths.truncate(old)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(x: f64, height: f64, slope: f64) -> Cut {
        let a = Hit {
            generator: Face(0),
            point: [x, 0., height],
            args: [0., 0., 0.],
            normal: [0., 0., 1.],
            distance: 0.,
        };
        let b = Hit {
            generator: Face(1),
            point: [x, 0., 0.],
            ..a
        };
        Cut {
            seam: link(a, b, Crossing),
            x,
            height,
            slope,
        }
    }

    #[test]
    fn a_resolved_height_exchange_survives_roundoff_and_reversal() {
        for sign in [-1., 1.] {
            let pair = bracket(
                [-1., -0.01, 0., 0.01, 1.].map(|x| sample(x, sign * x, sign)),
                0.02,
            )
            .unwrap();
            assert_eq!(pair.map(|c| c.x), [-1., 1.]);
        }
    }

    #[test]
    fn reject_grazing_ambiguous_or_unresolved_cuts() {
        let down = sample(0., -1., 1.);
        let up = sample(1., 1., 1.);
        assert!(bracket([down, up], 1.).is_none());
        assert!(bracket([down, sample(1., 0., 0.), sample(2., -1., -1.)], 0.).is_none());
        assert!(bracket([down, sample(1., 1., -1.)], 0.).is_none());
        assert!(bracket([down, up, sample(2., -1., -1.)], 0.).is_none());
    }

    #[test]
    fn overlapping_planes_and_an_exposed_strip_have_different_topology() {
        use super::super::super::near_smooth::tests::wedge_motion;
        // Translation (t-t²,t,0) of x=0 for y≤0 and x=-bend*y for
        // y≥0. The contact times are 1/2 and (1+bend)/2. The two
        // untrimmed contacts cross at y=1/2+bend/4. Only a negative
        // bend puts that point inside both source patches.
        for bend in [-1e-4, 1e-4] {
            let (tool, path) = wedge_motion(bend, 1., 1.);
            let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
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
            let contact = |k: usize| {
                env.coedge_contact(
                    id,
                    0.5 * (e.t[0] + e.t[1]),
                    0.5,
                    uses[k].face.index(),
                    None,
                    None,
                )
                .unwrap()
                .unwrap()
            };
            for k in 0..2 {
                let q = env.overlap_station(
                    contact(k),
                    contact(1 - k).sides[1],
                    bend.abs() * 0.5,
                    [0., 0., 1.],
                );
                if bend > 0. {
                    assert!(q.is_none());
                    continue;
                }
                let q = q.unwrap();
                assert!(norm(sub(q.point, [0.25, 0.5 + bend / 4., 0.5])) < 1e-9);
                assert!(
                    ((q.sides[0].args[2] - q.sides[1].args[2]).abs() - bend.abs() * 0.5).abs()
                        < 1e-10
                );
            }
        }
    }

    #[test]
    fn a_short_turn_needs_ordered_sections_and_bounded_deviation() {
        let mut arm = [0., 0.3, 0.4, 0.3, 0.].map(|y| sample(0., y, 0.).seam);
        for (i, q) in arm.iter_mut().enumerate() {
            q.point[0] = i as f64
        }
        cap_order(&mut arm, 0.11).unwrap();
        assert!(cap_order(&mut arm, 0.09).is_none());
        arm.swap(1, 2);
        assert!(cap_order(&mut arm, 0.11).is_none());
    }
}
