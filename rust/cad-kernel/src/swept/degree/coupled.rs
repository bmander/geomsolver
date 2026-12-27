//! A third stationary visit can interrupt the crossing before it
//! reaches the smooth edge. Treat it as a separate sector even when
//! two of the visits have the same generator. See lean/CoupledFold.lean.
use super::*;
use Generator::Face;
use SeamKind::Crossing;

pub(super) fn pair(a: Hit, b: Hit) -> Option<Seam> {
    Some(Seam {
        point: a.point,
        sides: [a, b],
        kind: Crossing,
        tangent: normalised(cross(a.normal, b.normal))?,
    })
}

// Select the half of the pair intersection exterior to the third
// sheet. Require a resolved transverse derivative at all three cuts.
pub(super) fn exterior(s: Seam, third: Hit) -> Option<V> {
    let slope = dot(s.tangent, third.normal);
    (slope.abs() > 1e-6).then(|| scale(s.tangent, slope.signum()))
}

impl Envelope<'_> {
    // Isolate a negative-to-positive normal speed crossing of the
    // inverse trajectory. This is only a seed for simultaneous refinement.
    fn intervening_visit(&self, s: Seam) -> Option<Hit> {
        self.middle_visit(s, 0.001)
    }

    pub(super) fn middle_visit(&self, s: Seam, fraction: f64) -> Option<Hit> {
        let [h, k] = s.sides;
        let Face(i) = h.generator else { return None };
        let face = &self.tool.faces()[i];
        let eval = |t| {
            let m = self.pose(t)?;
            let q = m.inverse().point(s.point);
            let uv = solve::foot_beside(&face.surface, q, h.args);
            if !self.domains[i].contains(self.tool, i, uv) {
                return None;
            }
            let n = scale(
                face.surface.normal(uv)?,
                if face.reversed { -1. } else { 1. },
            );
            let p = face.surface.point(uv);
            let speed = dot(m.inverse().velocity(s.point), n);
            Some((
                speed,
                Hit {
                    args: [uv[0], uv[1], t],
                    point: m.point(p),
                    normal: m.vector(n),
                    distance: 0.,
                    ..h
                },
            ))
        };
        let lo = h.args[2].min(k.args[2]);
        let dt = lag(k.args[2], h.args[2]).abs();
        let span = self.span[1] - self.span[0];
        if !(1e-9 * span..=fraction * span).contains(&dt) {
            return None;
        }
        let mut prev = None;
        let mut seed = None;
        for j in 1..32 {
            let right = lo + dt * (j as f64 / 32.);
            let Some((v, _)) = eval(right) else {
                prev = None;
                continue;
            };
            if let Some(mut a) = prev.filter(|_| v >= 0.) {
                if seed.is_some() {
                    return None;
                }
                let mut b = right;
                for _ in 0..40 {
                    let t = (a + b) * 0.5;
                    if eval(t)?.0 < 0. {
                        a = t
                    } else {
                        b = t
                    }
                }
                let m = eval(b)?.1;
                if norm(sub(m.point, s.point)) > self.source_threshold()
                    || self.contact_theta(m)? <= 0.
                {
                    return None;
                }
                seed = Some(m);
            }
            prev = (v < 0.).then_some(right);
        }
        seed
    }
}

pub(super) struct Coupled {
    triple: Junction,
    smooth: Vec<Seam>,
    crossing: Vec<Seam>,
    returning: Vec<Seam>,
    pinch: Junction,
}

impl Envelope<'_> {
    /// Where the two visits of one face draw together on a knot. What has to be
    /// nought at the end of their crossing jumps over it there.
    pub(super) fn pinch_on_knot(&self, s: Seam, reach: f64) -> Option<Junction> {
        let Face(i) = s.sides[0].generator else { return None };
        let gap = lag(s.sides[0].args[2], s.sides[1].args[2]).abs();
        let itself = s.kind == Crossing && s.sides[1].generator == s.sides[0].generator;
        if !itself || gap > 0.01 * (self.span[1] - self.span[0]) {
            return None;
        }
        let end = self.solve_knot_pinch(i, s, reach, 2)?;
        self.outward_cubics(end.sectors[0], gap)?;
        Some(end)
    }

    // A C2 knot supplies continuous acceleration but two distinct
    // cubic jets. Check for outward growth of the fold on BOTH sides
    // along the inverse orbit, at two scales. A smooth inflection
    // passing straight through the knot would fail one test.
    pub(super) fn outward_cubics(&self, h: Hit, gap: f64) -> Option<()> {
        let Face(i) = h.generator else { return None };
        let f = &self.tool.faces()[i];
        let zero = self.contact_theta(h)?;
        for sign in [-1., 1.] {
            let sample = |step: f64| {
                let t = h.args[2] + sign * gap * step;
                let q = self.pose(t)?.inverse().point(h.point);
                let [u, v] = solve::foot_beside(&f.surface, q, h.args);
                let mut args = [u, v, t];
                self.unwrap_face(i, &mut args);
                if !self.domains[i].contains(self.tool, i, [args[0], args[1]]) {
                    return None;
                }
                self.contact_theta(Hit { args, ..h })
            };
            let a = sample(1. / 64.)? - zero;
            let b = sample(1. / 32.)? - zero;
            if !(a > 16. * zero.abs() && (1.5..2.5).contains(&(b / a))) {
                return None;
            }
        }
        Some(())
    }

    fn knot_return(&self, seed: Seam, dir: V, reach: f64) -> Option<(Vec<Seam>, Junction)> {
        let Face(i) = seed.sides[0].generator else {
            return None;
        };
        let gap = |s: Seam| lag(s.sides[0].args[2], s.sides[1].args[2]);
        let sign = dot(dir, seed.tangent).signum();
        let mut path = vec![seed];
        // Limit continuation work separately from the local search
        // radius. No proximity match is made along this branch.
        for _ in 0..64 {
            let q = *path.last()?;
            if let Some(end) = self.solve_knot_pinch(i, q, 3. * reach, 2) {
                let h = end.sectors[0];
                if dot(sub(end.point, q.point), dir) <= 0. {
                    return None;
                }
                self.outward_cubics(h, gap(q).abs())?;
                if let Some(tail) = self.face_tail(i, q, &end, 2) {
                    path.extend_from_slice(&tail[1..]);
                    order::direct(&mut path)?;
                    for w in path.windows(2) {
                        let [a, b] = [w[0], w[1]];
                        if !(0.0..1.).contains(&(gap(b) / gap(a)))
                            || dot(a.tangent, b.tangent) < 0.99
                            || dot(a.tangent, dir) < 0.95
                            || norm(sub(b.point, a.point)) > reach
                            || self.contact_theta(a.sides[0])? <= 0.
                            || self.contact_theta(a.sides[1])? <= 0.
                        {
                            return None;
                        }
                    }
                    return Some((path, end));
                }
            }
            let axis = scale(q.tangent, sign);
            let next = self.contact_cut(q, add(q.point, scale(axis, reach * 0.4)), axis)?;
            if dot(q.tangent, next.tangent) < 0.99
                || !(0.0..1.).contains(&(gap(next) / gap(q)))
                || gap(next) == 0.
            {
                return None;
            }
            path.push(next);
        }
        None
    }

    pub(super) fn coupled(&self, a: Seam, b: Seam, da: V, db: V, reach: f64) -> Option<Coupled> {
        let m = self.intervening_visit(b)?;
        let [x, y] = b.sides;
        let triple = self.junction(&[b, pair(y, m)?, pair(m, x)?], reach)?;
        let [p, q, r] = triple.sectors[..] else {
            return None;
        };
        let dt = lag(x.args[2], y.args[2]).abs();
        for (h, k) in [(x, p), (y, q), (m, r)] {
            if lag(h.args[2], k.args[2]).abs() > dt * 0.25
                || self.contact_theta(k)? <= 0.
                || dot(h.normal, k.normal) < 0.999
            {
                return None;
            }
        }
        let frac = lag(r.args[2], p.args[2]) / lag(q.args[2], p.args[2]);
        if !(0.01..0.99).contains(&frac) || dot(exterior(pair(p, q)?, r)?, db) > -0.99 {
            return None;
        }
        let link = pair(q, r)?;
        let ret = pair(r, p)?;
        let (id, u) = self.transition_edge(a)?;
        let mut smooth = self.fold_limit(id, u, a, da, reach, true)?;
        let mut fold = *smooth.last()?;
        fold.sides.swap(0, 1);
        if link.sides.iter().any(|h| {
            lag(fold.sides[0].args[2], h.args[2]).abs() > 0.001 * (self.span[1] - self.span[0])
        }) {
            return None;
        }
        let mut crossing = self.split_arm(id, link, fold)?;
        for (arm, heading) in [(&mut smooth, da), (&mut crossing, exterior(link, p)?)] {
            order::direct(arm)?;
            if dot(arm[0].tangent, heading) < 0.99
                || arm.windows(2).any(|w| {
                    dot(w[0].tangent, w[1].tangent) < 0.9
                        || norm(sub(w[1].point, arm[0].point)) > reach
                })
            {
                return None;
            }
        }
        let (returning, pinch) = self.knot_return(ret, exterior(ret, q)?, reach)?;
        let stations = smooth[1..]
            .iter()
            .chain(&crossing[1..crossing.len() - 1])
            .chain(&returning)
            .copied()
            .collect::<Vec<_>>();
        if !crate::util::par::all_in_order(&stations, |&s| self.transition_clear(s)) {
            return None;
        }
        Some(Coupled {
            triple,
            smooth,
            crossing,
            returning,
            pinch,
        })
    }
}

impl Coupled {
    pub(super) fn sew(
        self,
        paths: &mut Vec<Vec<Seam>>,
        net: &Network,
        u: EndUse,
        v: EndUse,
        reach: f64,
    ) -> Option<Network> {
        let Self {
            smooth,
            triple,
            crossing,
            returning,
            pinch,
        } = self;
        let fold = *smooth.last()?;
        // The seed can already be on the occluded half. Trim only a
        // short overshoot on the same branch, retaining an interior
        // sample on the exterior half and the entire opposite end.
        let mut base = paths[v.arc].clone();
        if !v.last {
            base.reverse()
        }
        let sign = if v.last { 1. } else { -1. };
        let tip = base.pop()?;
        let axis = scale(tip.tangent, sign);
        let delta = sub(triple.point, tip.point);
        if norm(delta) > reach || dot(delta, axis) > -0.99 * norm(delta) {
            return None;
        }
        loop {
            let s = *base.last()?;
            let d = sub(triple.point, s.point);
            if dot(s.tangent, tip.tangent) < 0.99 {
                return None;
            }
            if dot(d, axis) > 0.99 * norm(d) {
                break;
            }
            if norm(d) > reach {
                return None;
            }
            base.pop();
        }
        let mut sides = [triple.sectors[0], triple.sectors[1]];
        if v.side == 1 {
            sides.swap(0, 1)
        }
        base.push(Seam {
            point: triple.point,
            sides,
            ..tip
        });
        if !v.last {
            base.reverse()
        }
        let first = EndUse::at(paths.len() * 2, 0);
        let second = EndUse::at(paths.len() * 2 + 2, 0);
        let mut vertices = net.vertices.clone();
        vertices.push((triple, vec![v, first, second]));
        vertices.push((Junction::at(fold), vec![u, first.opposite()]));
        vertices.push((pinch, vec![second.opposite()]));
        paths.extend([crossing, returning]);
        let Ok(next) = Network::assemble(paths, vertices) else {
            paths.truncate(first.arc);
            return None;
        };
        paths[v.arc] = base;
        extend_path(paths, u, smooth[1..].to_vec());
        Some(next)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hit(normal: V, t: f64) -> Hit {
        Hit {
            normal,
            point: [0.; 3],
            distance: 0.,
            args: [0., 0., t],
            generator: Face(0),
        }
    }

    #[test]
    fn cyclic_order_and_reversal_select_the_same_exterior() {
        let [x, y, z] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(|n| hit(n, 0.5));
        for (a, b, c) in [(x, y, z), (y, z, x), (z, x, y)] {
            for (p, q) in [(a, b), (b, a)] {
                assert_eq!(exterior(pair(p, q).unwrap(), c), Some(c.normal));
                assert!(exterior(pair(p, q).unwrap(), a).is_none());
            }
        }
    }

    #[test]
    fn intervening_visit_requires_a_minimum_and_a_lift() {
        let tool = crate::build::block([-1.; 3], [1., 1., 0.]).unwrap();
        let i = tool
            .faces()
            .iter()
            .position(|f| {
                let uv = f.surface.inverse([0.; 3]);
                norm(f.surface.point(uv)) < 1e-10
            })
            .unwrap();
        let uv = tool.faces()[i].surface.inverse([0.; 3]);
        for sign in [-1., 1.] {
            // Vertical translation z = sign*(t-1/2)^2.
            let path = Trajectory::bezier_tumble(
                [0.; 3],
                [0.25, -1. / 12., -1. / 12., 0.25].map(|z| [0., 0., sign * z]),
                [0.; 3],
            )
            .unwrap();
            let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
            let a = Hit {
                generator: Face(i),
                args: [uv[0], uv[1], 0.4996],
                ..hit([0., 0., 1.], 0.)
            };
            let mut s = pair(a, hit([1., 0., 0.], 0.5004)).unwrap();
            let m = env.intervening_visit(s);
            if sign < 0. {
                assert!((m.unwrap().args[2] - 0.5).abs() < 1e-12);
                s.sides.swap(0, 1);
                s.sides[0].generator = Face(i);
                s.sides[0].args = [uv[0], uv[1], 0.5004];
                assert!(env.intervening_visit(s).is_some());
            } else {
                assert!(m.is_none())
            }
            s.point[2] = 0.01;
            assert!(env.intervening_visit(s).is_none());
        }
    }

    #[test]
    fn c2_fold_needs_two_outward_cubic_jets() {
        // z = uv - |u|^3 on a simple cubic knot. Along the inverse
        // orbit through the origin, the height is |s|^3 - k*s^3,
        // s=t-1/2. For k>1 the fold no longer bounds a minimum.
        let poles = [-1., -2. / 3., 0., 2. / 3., 1.]
            .into_iter()
            .enumerate()
            .map(|(i, u)| {
                [-1., 1.]
                    .map(|v| [u, v, u * v - if i == 0 || i == 4 { 1. } else { 0. }])
                    .to_vec()
            })
            .collect();
        let roof = crate::nurbs::Net::of(
            3,
            1,
            vec![-1., -1., -1., -1., 0., 1., 1., 1., 1.],
            vec![-1., -1., 1., 1.],
            poles,
            None,
        );
        // Close the graph with three ruled walls and two planar caps.
        let floor = |x| vec![[x, -1., -3.], [x, 1., -3.]];
        let wall = |a, b| {
            crate::nurbs::Net::of(
                1,
                1,
                vec![-1., -1., 1., 1.],
                vec![-1., -1., 1., 1.],
                vec![a, b],
                None,
            )
        };
        let walls = vec![
            wall(roof.poles[4].clone(), floor(1.)),
            wall(floor(1.), floor(-1.)),
            wall(floor(-1.), roof.poles[0].clone()),
        ];
        let panels = std::iter::once(roof).chain(walls).collect();
        let tool = crate::build::lofted([0.; 3], [0., 1., 0.], [-1., 1.], vec![panels]).unwrap();
        for k in [0.125, 2.] {
            let path = Trajectory::bezier_tumble(
                [0.; 3],
                [
                    [-0.5, 0., -k / 8.],
                    [-1. / 6., 0., k / 8.],
                    [1. / 6., 0., -k / 8.],
                    [0.5, 0., k / 8.],
                ],
                [0.; 3],
            )
            .unwrap();
            let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
            let h = hit([0., 0., 1.], 0.5);
            let mut s = Seam {
                point: h.point,
                tangent: [1., 0., 0.],
                kind: Crossing,
                sides: [-0.01, 0.01].map(|r| Hit {
                    args: [r, 0., 0.5 - r],
                    ..h
                }),
            };
            for _ in 0..2 {
                assert!(env.knot_pinch(0, s, 0.1).is_none());
                let end = env.solve_knot_pinch(0, s, 0.1, 2).unwrap();
                assert!(norm(end.point) < 1e-8);
                assert_eq!(env.outward_cubics(end.sectors[0], 0.02).is_some(), k < 1.);
                s.sides.swap(0, 1);
            }
        }
    }
}
