//! Continue a cap through an independent return across a concave
//! internal spline crease. The two cap contacts land at distinct
//! parameters on the knot. See lean/KnotCap.lean.
use super::*;
use crate::enclose::{add3, c3, cross3, dot3, I3};
use crate::nurbs::Net;
use crate::util::interval::Iv;
use Generator::{End, Face, Start};
use SeamKind::Cap;

pub(super) struct Cut<'a> {
    net: &'a Net,
    pub(super) axis: usize,
    pub(super) value: f64,
    spans: [usize; 2],
    free: [f64; 2],
}

impl<'a> Cut<'a> {
    // A single C0 break between two interior stations. No other
    // polynomial piece may intervene along either parameter.
    pub(super) fn between(net: &'a Net, a: V, b: V) -> Option<Self> {
        let mut found = None;
        for (axis, (knots, p)) in [(&net.uknots, net.du), (&net.vknots, net.dv)]
            .into_iter()
            .enumerate()
        {
            let l = a[axis].min(b[axis]);
            let h = a[axis].max(b[axis]);
            let start = knots.partition_point(|&k| k < l);
            let end = knots.partition_point(|&k| k <= h);
            if start == end {
                continue;
            }
            let value = knots[start];
            if found.is_some()
                || start == 0
                || end == knots.len()
                || end - start != p
                || knots[end - 1] != value
                || !(l < value && value < h)
            {
                return None;
            }
            let other = if axis == 0 { &net.vknots } else { &net.uknots };
            let slot = other.partition_point(|&z| z < a[1 - axis]);
            if slot == 0 || slot == other.len() {
                return None;
            }
            found = Some(Self {
                free: [other[slot - 1], other[slot]],
                net,
                axis,
                value,
                spans: [start - 1, end - 1],
            });
        }
        found
    }

    pub(super) fn jet(&self, side: usize, uv: Uv) -> Option<[V; 6]> {
        let s = uv[1 - self.axis];
        if !(self.free[0] < s && s < self.free[1]) {
            return None;
        }
        let jet = self
            .net
            .piece_jet(uv.map(|x| [x, x]), self.axis, Some(self.spans[side]))?;
        jet.iter()
            .flatten()
            .all(|x| x.bounds().is_some())
            .then(|| jet.map(|v| v.map(Iv::mid)))
    }

    // Bound d/ds ((Xu × Xv)·w) over the whole interval, including
    // the one-sided derivative at the knot. Both signs must agree.
    fn flow(&self, side: usize, s: [f64; 2], twist: Twist) -> Option<(Iv, Iv)> {
        let mut uv = [[self.value; 2]; 2];
        let k = 1 - self.axis;
        uv[k] = s;
        let jet = self.net.piece_jet(uv, self.axis, Some(self.spans[side]))?;
        let [p, x, y, ..] = jet;
        let n = cross3(x, y);
        let dn = add3(cross3(jet[3 + k], y), cross3(x, jet[4 + k]));
        let spin = |d: I3| cross3(c3(twist.omega), d);
        let w = add3(c3(twist.v0), spin(p));
        Some((dot3(n, w), dot3(dn, w) + dot3(n, spin(jet[1 + k]))))
    }

    fn ordered(&self, roots: [f64; 2], twist: Twist) -> Option<()> {
        let [l, h] = [roots[0].min(roots[1]), roots[0].max(roots[1])];
        let eps = (h - l) / 64.;
        let mut sign = None;
        for (side, s) in roots.into_iter().enumerate() {
            let slope = self.flow(side, [l - eps, h + eps], twist)?.1;
            if slope.has_zero() || sign.is_some_and(|p| p != (slope.lo() > 0.)) {
                return None;
            }
            sign = Some(slope.lo() > 0.);
            // Disjoint, sign-changing brackets authenticate the order.
            let before = self.flow(side, [s - eps; 2], twist)?.0;
            let after = self.flow(side, [s + eps; 2], twist)?.0;
            if (before * slope).hi() >= 0. || (after * slope).lo() <= 0. {
                return None;
            }
        }
        Some(())
    }
}

// On a reentrant crease the two transverse half-planes enter
// one another. A normal-cone wall there would be hidden. Resolve
// only the order for which inverse motion enters the non-cap side.
fn return_side(
    a: [V; 6],
    b: [V; 6],
    axis: usize,
    out: f64,
    twist: Twist,
    end: bool,
) -> Option<usize> {
    let n = |q: [V; 6]| normalised(scale(cross(q[1], q[2]), out));
    let [l, r] = [n(a)?, n(b)?];
    if dot(l, b[axis + 1]) <= 0. || dot(r, a[axis + 1]) >= 0. {
        return None;
    }
    let direction = scale(twist.velocity(a[0]), if end { 1. } else { -1. });
    let (x, y) = (dot(l, direction), dot(r, direction));
    (x * y < 0.).then_some(usize::from(y < 0.))
}

struct Bridge {
    arms: [Vec<Seam>; 2],
    rim: Vec<Seam>,
}

impl Envelope<'_> {
    // The free parameter is the scalar Newton unknown. Evaluate
    // the actual one-sided jet even at the common knot coordinate.
    fn knot_arm(
        &self,
        cut: &Cut,
        side: usize,
        tip: Seam,
        z: EndUse,
        target: f64,
        reach: f64,
    ) -> Option<Vec<Seam>> {
        let Face(i) = tip.sides[1].generator else {
            return None;
        };
        let m = self.pose(tip.sides[0].args[2])?;
        let mut args = tip.sides[0].args;
        let axis = cut.axis;
        let k = 1 - axis;
        let start = args[axis];
        let out = if self.tool.faces()[i].reversed {
            -1.
        } else {
            1.
        };
        let dir = outward(tip, z);
        let mut arm = vec![tip];
        let mut sign = None;
        for j in 1..=8 {
            args[axis] = target + (start - target) * ((8 - j) as f64 / 8.);
            let mut next = None;
            for _ in 0..12 {
                let uv = [args[0], args[1]];
                let (p, x, y, w, g) = self.contact_at(cut.jet(side, uv)?, args[2], m)?;
                let n = cross(x, y);
                let speed = dot(n, w);
                if g[k] == 0. || sign.is_some_and(|s| s != (g[k] > 0.)) {
                    return None;
                }
                sign = Some(g[k] > 0.);
                let delta = speed / g[k];
                let step = delta.abs() * norm([x, y][k]);
                if self.at_rest(speed, n, w, step) && step < self.tol {
                    let point = m.point(p);
                    let normal = scale(normalised(m.vector(n))?, out);
                    let tangent = normalised(m.vector(sub(scale(x, g[1]), scale(y, g[0]))))?;
                    // Keep the ordinary source evaluator on the selected
                    // side after clipping. The point itself uses the limit.
                    let mut local = args;
                    if j == 8 && side == 0 && target == cut.value {
                        local[axis] = cut.value.next_down();
                    }
                    let sides = tip.sides.map(|h| Hit {
                        args: local,
                        normal,
                        point,
                        distance: 0.,
                        ..h
                    });
                    let prev = arm.last()?;
                    if !self.domains[i].contains(self.tool, i, uv)
                        || theta::scaled_theta(x, y, n, w, g, out) <= 0.
                        || dot(dir, normalised(sub(point, prev.point))?) < 0.98
                        || dot(dir, tangent).abs() < 0.98
                        || norm(sub(point, tip.point)) > reach
                        || dot(prev.sides[0].normal, normal) < 0.999
                    {
                        return None;
                    }
                    next = Some(Seam {
                        kind: Cap,
                        sides,
                        point,
                        tangent,
                    });
                    break;
                }
                args[k] -= delta;
            }
            arm.push(next?);
        }
        order::direct(&mut arm)?;
        arm.remove(0);
        Some(arm)
    }

    fn knot_bridge(&self, paths: &[Vec<Seam>], ends: [EndUse; 2], reach: f64) -> Option<Bridge> {
        let tips = ends.map(|u| end_seam(paths, u));
        let [cap, Face(i)] = tips[0].sides.map(|h| h.generator) else {
            return None;
        };
        let Surface::BSpline(_, net) = &self.tool.faces()[i].surface else {
            return None;
        };
        let cut = Cut::between(net, tips[0].sides[0].args, tips[1].sides[0].args)?;
        let axis = cut.axis;
        let k = 1 - axis;
        let side = usize::from(tips[0].sides[0].args[axis] > cut.value);
        let arms = [
            self.knot_arm(&cut, side, tips[0], ends[0], cut.value, reach)?,
            self.knot_arm(&cut, 1 - side, tips[1], ends[1], cut.value, reach)?,
        ];
        let limits = [*arms[0].last()?, *arms[1].last()?];
        let [s0, s1] = limits.map(|q| q.sides[0].args[k]);
        let t = limits[0].sides[0].args[2];
        let m = self.pose(t)?;
        let twist = Twist::body(m);
        let chord = sub(limits[1].point, limits[0].point);
        let tol = crate::geom::tolerance(self.size);
        if norm(chord) < 4. * tol || norm(chord) > reach {
            return None;
        }
        cut.ordered(if side == 0 { [s0, s1] } else { [s1, s0] }, twist)?;
        let out = if self.tool.faces()[i].reversed {
            -1.
        } else {
            1.
        };
        // Identify the cap side by the *outward* speeds. The branch
        // on the opposite side reaches the knot. The cap side must be
        // cut back to its first meeting with the returning envelope.
        let mut uv = [cut.value; 2];
        uv[k] = 0.5 * (s0 + s1);
        let [a, b] = [cut.jet(0, uv)?, cut.jet(1, uv)?];
        let from = return_side(a, b, axis, out, twist, matches!(cap, End(_)))?;
        let start = from ^ side;
        let mut rim =
            self.cap_crossing(&cut, i, cap, limits[start].sides[0].args[k], from, reach)?;
        let mut arms = arms;
        let stop = *rim.last()?;
        let finish = 1 - start;
        let goal = stop.sides[0].args[axis];
        let initial = tips[finish].sides[0].args[axis];
        if !((goal - cut.value) * (initial - goal) > 0.) {
            return None;
        }
        let mut part = self.knot_arm(&cut, 1 - from, tips[finish], ends[finish], goal, reach)?;
        let last = part.last_mut()?;
        if norm(sub(last.point, stop.point)) > self.tol
            || dot(last.sides[0].normal, stop.sides[0].normal) < 1. - 1e-12
        {
            return None;
        }
        // At zero cap speed the cap is also the second contact.
        last.point = stop.point;
        last.sides = last.sides.map(|h| Hit {
            generator: h.generator,
            ..stop.sides[0]
        });
        arms[finish] = part;
        rim[0].point = limits[start].point;
        rim[0].sides[1] = limits[start].sides[1];
        if start == 1 {
            rim.reverse();
        }
        order::direct(&mut rim)?;
        if !arms
            .iter()
            .flatten()
            .chain(&rim)
            .all(|&q| self.wall_exposed(q))
        {
            return None;
        }
        Some(Bridge { arms, rim })
    }

    // Continue an independent visit against the cap. Three point
    // equations and contact on the moving span leave one dimension.
    // Section by the other span's normal speed, ending at zero.
    fn cap_crossing(
        &self,
        cut: &Cut,
        face: usize,
        cap: Generator,
        s: f64,
        from: usize,
        reach: f64,
    ) -> Option<Vec<Seam>> {
        let fixed = cut.axis;
        let other = 1 - fixed;
        let mut u = [cut.value; 2];
        u[other] = s;
        let mut r = u;
        let end = matches!(cap, End(_));
        let tc = self.span[usize::from(end)];
        let mut t = tc;
        let m = self.pose(tc)?;
        let out = if self.tool.faces()[face].reversed {
            -1.
        } else {
            1.
        };
        // The start lies on the knot at the pose of the cap, and the steps below
        // can leave neither. What is left is where it is along the knot.
        for _ in 0..4 {
            let (_, x, y, w, g) = self.contact_at(cut.jet(from, u)?, tc, m)?;
            let step = dot(cross(x, y), w) / g[other];
            if !(step.abs() < 1e-6 * (cut.free[1] - cut.free[0])) {
                break;
            }
            u[other] -= step;
        }
        r[other] = u[other];
        let (_, x, y, w, _) = self.contact_at(cut.jet(1 - from, r)?, tc, m)?;
        let g0 = dot(cross(x, y), w);
        let mut arc: Vec<Seam> = vec![];
        let mut last_gap = -1.;
        let mut orientation = None;
        // Smaller steps in speed near zero resolve the turn at
        // the second contact. Both ends are solved, not extrapolated.
        const N: usize = 24;
        for j in 0..=N {
            let target = g0 * ((N - j) as f64 / N as f64).powi(2);
            for _ in 0..20 {
                let mt = self.pose(t)?;
                let (a, x, y, w, g) = self.contact_at(cut.jet(from, u)?, t, mt)?;
                let (b, h, k, z, d) = self.contact_at(cut.jet(1 - from, r)?, tc, m)?;
                let f = dot(cross(x, y), w);
                let e = dot(cross(h, k), z) - target;
                let n = scale(unit(mt.vector(cross(x, y))), out);
                let nn = scale(unit(m.vector(cross(h, k))), out);
                // The normal separation can be far below roundoff at
                // world scale. Integrate the three short displacements
                // from the same knot point by Simpson quadrature.
                // Check the original positions independently below.
                let mut delta = [0.; 3];
                let mut base = r;
                base[fixed] = cut.value;
                for (q, wt) in [(0., 1. / 6.), (0.5, 4. / 6.), (1., 1. / 6.)] {
                    let eval = |side: usize, uv: Uv| -> Option<V> {
                        let diff = [uv[0] - base[0], uv[1] - base[1]];
                        let jet = cut.jet(side, [base[0] + q * diff[0], base[1] + q * diff[1]])?;
                        Some(add(scale(jet[1], diff[0]), scale(jet[2], diff[1])))
                    };
                    let v = self.pose(tc + q * (t - tc))?.velocity(a);
                    delta = add(
                        delta,
                        scale(
                            add(
                                m.vector(sub(eval(from, u)?, eval(1 - from, r)?)),
                                scale(v, t - tc),
                            ),
                            wt,
                        ),
                    );
                }
                let proj = dot(n, delta);
                let tangent = cross(n, nn);
                if norm(delta) < self.tol
                    && proj.abs() < 0.01 * self.tol * norm(tangent)
                    && f.abs() < self.tol * norm(cross(x, y))
                    && e.abs() < self.tol * norm(cross(h, k))
                {
                    let gap = (tc - t) * if end { 1. } else { -1. };
                    // KnotCap.returnSection projects onto the moving
                    // normal. This determinant fixes the branch order.
                    let rate = dot(
                        n,
                        normalised(m.vector(sub(scale(h, d[1]), scale(k, d[0]))))?,
                    );
                    if gap <= last_gap
                        || rate.abs() < 1e-10
                        || !rate.is_finite()
                        || orientation.is_some_and(|p| p != (rate > 0.))
                        || !self.domains[face].contains(self.tool, face, r)
                        || !self.domains[face].contains(self.tool, face, u)
                        || theta::scaled_theta(x, y, cross(x, y), w, g, out) <= 0.
                        || theta::scaled_theta(h, k, cross(h, k), z, d, out) <= 0.
                        || (j > 0 && (u[fixed] == cut.value || r[fixed] == cut.value))
                    {
                        return None;
                    }
                    last_gap = gap;
                    orientation = Some(rate > 0.);
                    let l = Hit {
                        generator: Face(face),
                        point: mt.point(a),
                        args: [u[0], u[1], t],
                        normal: n,
                        distance: 0.,
                    };
                    let rhs = Hit {
                        generator: cap,
                        point: m.point(b),
                        args: [r[0], r[1], tc],
                        normal: nn,
                        distance: 0.,
                    };
                    let q = Seam {
                        point: rhs.point,
                        sides: [rhs, l],
                        tangent: normalised(tangent)?,
                        kind: SeamKind::Crossing,
                    };
                    if norm(sub(l.point, rhs.point)) > self.tol {
                        return None;
                    }
                    if let Some(prev) = arc.last() {
                        let chord = normalised(sub(q.point, prev.point))?;
                        if dot(q.tangent, chord).abs() < 0.95
                            || dot(prev.tangent, chord).abs() < 0.95
                            || norm(sub(q.point, arc[0].point)) > reach
                        {
                            return None;
                        }
                    }
                    arc.push(q);
                    break;
                }
                let cols = [
                    mt.vector(x),
                    mt.vector(y),
                    mt.vector(w),
                    scale(m.vector(h), -1.),
                    scale(m.vector(k), -1.),
                ];
                let mut jac = [
                    cols.map(|c| c[0]),
                    cols.map(|c| c[1]),
                    cols.map(|c| c[2]),
                    [g[0], g[1], g[2], 0., 0.],
                    [0., 0., 0., d[0], d[1]],
                ];
                let mut rhs = [delta[0], delta[1], delta[2], f, e];
                if !crate::util::linalg::lu_solve(5, jac.as_flattened_mut(), &mut rhs) {
                    return None;
                }
                for i in 0..2 {
                    u[i] -= rhs[i];
                    r[i] -= rhs[3 + i];
                }
                if from == 0 {
                    u[fixed] = u[fixed].min(cut.value);
                    r[fixed] = r[fixed].max(cut.value);
                } else {
                    u[fixed] = u[fixed].max(cut.value);
                    r[fixed] = r[fixed].min(cut.value);
                }
                t = (t - rhs[2]).clamp(self.span[0], self.span[1]);
            }
            if arc.len() != j + 1 {
                return None;
            }
        }
        Some(arc)
    }
    pub(super) fn knot_caps(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let mut groups = std::collections::BTreeMap::new();
        for (arc, ends) in net.ends.iter().enumerate() {
            for (k, v) in ends.iter().enumerate() {
                if v.is_some() {
                    continue;
                }
                for side in 0..2 {
                    let z = EndUse::at(2 * arc + k, side);
                    let q = end_seam(paths, z);
                    if q.kind != Cap {
                        continue;
                    }
                    if let [cap @ (Start(i) | End(i)), Face(j)] = q.sides.map(|h| h.generator) {
                        let time = self.span[usize::from(matches!(cap, End(_)))];
                        if i == j && q.sides.iter().all(|h| h.args[2] == time) {
                            groups.entry(cap).or_insert_with(Vec::new).push(z);
                        }
                    }
                }
            }
        }
        // A face can have several disjoint returns. Require mutual
        // uniqueness in the full continuation neighborhood.
        let point = |u: EndUse| end_seam(paths, u).point;
        let mut pairs = vec![];
        for ends in groups.values() {
            let partner = |a: EndUse| {
                let mut others = ends
                    .iter()
                    .copied()
                    .filter(|&b| b != a && norm(sub(point(a), point(b))) <= 3. * reach);
                let b = others.next()?;
                others.next().is_none().then_some(b)
            };
            for &a in ends {
                if let Some(b) = partner(a) {
                    if a.end() < b.end() && partner(b) == Some(a) {
                        pairs.push([a, b]);
                    }
                }
            }
        }
        for [a, b] in pairs {
            let Some(Bridge { arms, rim }) = self.knot_bridge(paths, [a, b], reach) else {
                continue;
            };
            let mut corners = vec![];
            for (j, z) in [a, b].into_iter().enumerate() {
                let q = *arms[j].last().unwrap();
                let joint = Junction {
                    point: q.point,
                    gap: rim[j * (rim.len() - 1)]
                        .sides
                        .iter()
                        .map(|h| norm(sub(h.point, q.point)))
                        .fold(0., f64::max),
                    sectors: q.sides.to_vec(),
                };
                corners.push((joint, vec![z, EndUse::at(paths.len() * 2 + j, 1)]));
            }
            net.graft(paths, corners, [rim], [a, b].into_iter().zip(arms));
        }
        net
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    // S(u,v) = (u,v,b|u-1/2|-v²/2). For w=(-1,1,-1/2),
    // normal speed on the two sides is v-1/2 ∓ b.
    fn valley(b: f64) -> Net {
        let poles = [0., 0.5, 1.].map(|u: f64| {
            let z = b * (u - 0.5).abs();
            vec![[u, 0., z], [u, 0.5, z], [u, 1., z - 0.5]]
        });
        Net::of(
            1,
            2,
            vec![0., 0., 0.5, 1., 1.],
            vec![0., 0., 0., 1., 1., 1.],
            poles.to_vec(),
            None,
        )
    }

    #[test]
    fn one_sided_speed_and_order_at_exact_knot() {
        let net = valley(0.125);
        let twist = Twist {
            omega: [0.; 3],
            v0: [-1., 1., -0.5],
        };
        let cut = Cut::between(&net, [0.4, 0.6, 1.], [0.6, 0.4, 1.]).unwrap();
        let (l, r) = (
            cut.jet(0, [0.5, 0.5]).unwrap(),
            cut.jet(1, [0.5, 0.5]).unwrap(),
        );
        assert!(norm(sub(l[0], r[0])) < 1e-13);
        assert!((l[1][2] + 0.125).abs() < 1e-13 && (r[1][2] - 0.125).abs() < 1e-13);
        assert_eq!(return_side(l, r, 0, 1., twist, true), Some(0));
        assert_eq!(return_side(l, r, 0, 1., twist, false), Some(1));
        assert_eq!(return_side(l, r, 0, -1., twist, true), None);
        assert!(cut.ordered([0.625, 0.375], twist).is_some());
        assert!(cut.ordered([0.375, 0.625], twist).is_none());
        assert!(cut.ordered([0.5, 0.5], twist).is_none());
        assert!(cut.jet(1, [0.49, 0.5]).is_none());
        assert!(net.span_jet([[0.5; 2]; 2], 0).is_none());
    }

    #[test]
    fn transposed_net_uses_the_other_free_coordinate() {
        let n = valley(0.125);
        let poles = (0..3)
            .map(|i| n.poles.iter().map(|row| row[i]).collect())
            .collect();
        let net = Net::of(n.dv, n.du, n.vknots.clone(), n.uknots.clone(), poles, None);
        let t = Twist {
            omega: [0.; 3],
            v0: [-1., 1., -0.5],
        };
        let cut = Cut::between(&net, [0.4, 0.6, 1.], [0.6, 0.4, 1.]).unwrap();
        assert_eq!(cut.axis, 1);
        assert!(cut.ordered([0.625, 0.375], t).is_some());
        assert!(Cut::between(&net, [0.4, 0.6, 1.], [0.6, 0.7, 1.]).is_none());
    }

    // On the left half of this valley the moving contact has
    // v = 1/2+b. For elapsed time d, equality with the right cap
    // first forces v_cap = 1/2+b-d and u_left = u_cap-d.
    // Equating the two heights then gives 4b(u_cap-1/2) = d².
    // At zero cap speed d = 2b, strictly before the cap pose.
    #[test]
    fn parabolic_return_in_both_time_directions() {
        for b in [0.125, 0.001] {
            let net = valley(b);
            let top = crate::build::sheet(net.clone()).unwrap();
            let mut back = net.clone();
            back.poles[1][1][2] -= 1.;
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
            let cut = Cut::between(&net, [0.4, 0.6, 1.], [0.6, 0.4, 1.]).unwrap();
            for (cap, sign) in [(End(0), 1.), (Start(0), -1.)] {
                let velocity = scale([-1., 1., -0.5], sign);
                let path = Trajectory::bezier_tumble(
                    [0.; 3],
                    [0., 1. / 3., 2. / 3., 1.].map(|t| scale(velocity, t)),
                    [0.; 3],
                )
                .unwrap();
                let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
                let arc = env.cap_crossing(&cut, 0, cap, 0.5 + b, 0, 3. * b).unwrap();
                for q in &arc {
                    let [cap, face] = q.sides;
                    let d = sign * (cap.args[2] - face.args[2]);
                    assert!((cap.args[0] - 0.5 - d * d / (4. * b)).abs() < 1e-10);
                    assert!((cap.args[1] - 0.5 - b + d).abs() < 1e-10);
                    assert!((face.args[0] - cap.args[0] + d).abs() < 1e-10);
                    assert!(norm(sub(cap.point, face.point)) < 1e-10);
                }
                assert!((arc.last().unwrap().sides[0].args[0] - 0.5 - b).abs() < 1e-10);
            }
        }
    }
}
