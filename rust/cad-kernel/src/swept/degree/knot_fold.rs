//! At a repeated knot a one-sided contact invariant can change sign
//! without a zero. Locate the event on the clamped carrier and verify
//! the two limiting jets separately. See lean/KnotFold.lean.
use super::super::knot_cap::Cut;
use super::*;
use crate::{enclose::Enclosed, topo::Pcurve};

fn support_cost(gap: f64, width: f64, tilt: f64, size: f64) -> f64 {
    gap + width * tilt + 2. * size * tilt * tilt
}

fn bracket(mut near: f64, mut far: f64, offset: impl Fn(f64) -> f64) -> Option<f64> {
    let (l, r) = (offset(near), offset(far));
    let sign = l.signum();
    if !(l.is_finite() && r.is_finite() && sign * l > 0. && sign * r < 0.) {
        return None;
    }
    for _ in 0..64 {
        let mid = near + 0.5 * (far - near);
        if mid == near || mid == far {
            break;
        }
        let d = sign * offset(mid);
        if !d.is_finite() {
            return None;
        }
        if d > 0. {
            near = mid
        } else {
            far = mid
        }
    }
    // Do not use the evaluator's convention at equality. Keep the
    // last representable point on the incident polynomial piece.
    let mid = near + 0.5 * (far - near);
    (mid == near || mid == far).then_some(near)
}

impl Envelope<'_> {
    pub(super) fn knot_fold(&self, a: Seam, b: Seam, da: V, db: V) -> Option<Transition> {
        let [Face(i), Face(j)] = a.sides.map(|h| h.generator) else {
            return None;
        };
        let (id, start) = self.transition_edge(a)?;
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let (net, free, fixed) = self.carrier(id, j)?;
        let other = &self.tool.faces()[i];
        let Surface::BSpline(_, inv) = &other.surface else {
            return None;
        };
        let pc = &self.material_coedge(id, i)?.pcurve;
        if !matches!(pc, Pcurve::Inverse { .. }) {
            return None;
        }
        let uv = |u| pc.at(u, e, &other.surface, self.tool.vertices());
        let delta = sub(b.point, a.point);
        let len = norm(delta);
        let axis = normalised(delta)?;
        if !(dot(axis, da) > 0.98 && dot(axis, db) < -0.98 && len > 16. * self.source_threshold()) {
            return None;
        }
        let stop = b.sides[1].args[free];
        if !(e.t[0]..=e.t[1]).contains(&stop) {
            return None;
        }
        let at = |u| {
            let [x, y] = uv(u);
            [x, y, 0.]
        };
        let cut = Cut::between(inv, at(start), at(stop))?;
        let k = cut.axis;
        let offset = uv(start)[k] - cut.value;
        let side = usize::from(offset > 0.);
        let same = |x: f64| (x - cut.value) * offset > 0.;
        if !same(b.sides[0].args[k]) {
            return None;
        }
        let end = bracket(start, stop, |s| uv(s)[k] - cut.value)?;
        let mut knot = uv(end);
        knot[k] = cut.value;
        let initial = a.sides[1].args[2];
        if a.sides[0].args[2] != initial {
            return None;
        }
        let station = |u| {
            self.coedge_contact(id.index(), u, initial, j, None, None)
                .ok()
                .flatten()
        };
        let last = station(end)?;
        let time = last.sides[0].args[2];
        if b.sides
            .iter()
            .chain(&a.sides)
            .any(|h| (time - h.args[2]).abs() > 0.001 * (self.span[1] - self.span[0]))
        {
            return None;
        }
        let m = self.pose(time)?;
        let orient = if other.reversed { -1. } else { 1. };
        let mut signs = [0.; 2];
        for (slot, which) in [side, 1 - side].into_iter().enumerate() {
            let jet = cut.jet(which, knot)?;
            let (p, u, v, w, d) = self.contact_at(jet, time, m)?;
            let n = cross(u, v);
            if norm(sub(m.point(p), last.point)) > self.source_threshold() {
                return None;
            }
            signs[slot] = theta::scaled_theta(u, v, n, w, d, orient) / norm(n);
        }
        if !(signs.iter().all(|v| v.is_finite()) && signs[0] > 0. && signs[1] < 0.) {
            return None;
        }
        // Enclose the carrier's time graph and the signed advance
        // through all intervening polynomial spans.
        let range = [start.min(end), start.max(end)];
        let mut cuts = c.breaks(range);
        cuts.insert(0, range[0]);
        cuts.push(range[1]);
        let (times, dir) = if start < end {
            ([initial, time], axis)
        } else {
            ([time, initial], scale(axis, -1.))
        };
        let band = self.smooth_graph(net, free, fixed, &cuts, times, dir)?;
        let patch = c.enclose([range]);
        if !patch.proved || !patch.bounded() {
            return None;
        }
        let width = norm(patch.at.map(|x| x.hi() - x.lo()));
        if start > end {
            cuts.reverse()
        }
        let mut smooth = vec![a];
        for w in cuts.windows(2) {
            for l in 1..=8 {
                let u = if l == 8 {
                    w[1]
                } else {
                    w[0] + (w[1] - w[0]) * (l as f64 / 8.)
                };
                let base = station(u)?;
                let mut q = self.edge_station(id, base, i, width)?;
                q.sides.swap(0, 1);
                let prev = smooth.last()?;
                if !same(q.sides[0].args[k])
                    || !(band[0]..=band[1]).contains(&q.sides[1].args[2])
                    || !(self.contact_theta(q.sides[1])? > 0.
                        && dot(sub(q.point, prev.point), axis) > 0.
                        && (q.sides[1].args[2] - prev.sides[1].args[2])
                            * (time - a.sides[1].args[2])
                            > 0.)
                {
                    return None;
                }
                smooth.push(q);
            }
        }
        let event = *smooth.last()?;
        let defect = scale(
            m.inverse()
                .vector(sub(event.sides[0].normal, event.sides[1].normal)),
            orient,
        );
        let tangent = normalised(c.d1(end).1)?;
        if norm(sub(defect, scale(tangent, dot(tangent, defect)))) > 1e-6 {
            return None;
        }
        // The ordinary return solve fails when the inverse trim's
        // along-edge normal error dominates the shrinking time gap.
        // Taper just that measured discrepancy to zero, requiring
        // convergence on the original trimmed surfaces in either case.
        let gap = |q: Seam| q.sides[0].args[2] - q.sides[1].args[2];
        if gap(b).abs() <= 1e-10 * (self.span[1] - self.span[0]) {
            return None;
        }
        let along = if free == 0 {
            [1., 0., 0.]
        } else {
            [0., 1., 0.]
        };
        let trace = |factor: Option<f64>| -> Option<Vec<Seam>> {
            let mut out = vec![b];
            let mut converged = false;
            for f in (1..32)
                .rev()
                .map(|x| x as f64 / 32.)
                .chain((6..=24).map(|n| 0.5_f64.powi(n)))
            {
                let sides = std::array::from_fn(|r| Hit {
                    args: add(
                        scale(b.sides[r].args, f),
                        scale(event.sides[r].args, 1. - f),
                    ),
                    ..b.sides[r]
                });
                let correction = scale(defect, factor.map_or(0., |m| (1. - m * f).max(0.)));
                let q = self.split_with_defect(sides, along, None, correction)?;
                let d = norm(sub(q.point, event.point));
                let prev = *out.last()?;
                if !same(q.sides[0].args[k])
                    || !(dot(sub(prev.point, q.point), axis) > 0.
                        && dot(sub(q.point, event.point), axis) > 0.
                        && (gap(q) / gap(b) - f).abs() < 0.01 * f
                        && support_cost(
                            norm(sub(q.sides[0].point, q.sides[1].point)),
                            d,
                            norm(correction),
                            self.size,
                        ) <= crate::geom::tolerance(self.size))
                {
                    return None;
                }
                if d <= self.source_threshold() {
                    converged = true;
                    break;
                }
                if d > 4. * self.source_threshold() {
                    out.push(q)
                }
            }
            if !converged {
                return None;
            }
            out.push(Seam {
                kind: Crossing,
                ..event
            });
            Some(out)
        };
        // Prefer the native contact equation. Only if it fails, try
        // contracting the support of the correction toward the knot.
        let crossing = trace(None).or_else(|| {
            [1., 2., 4., 8., 16., 32.]
                .into_iter()
                .find_map(|m| trace(Some(m)))
        })?;
        self.check_transition(smooth, crossing, da, db, len)
    }

    pub(in crate::swept::degree::network) fn knot_folds(
        &self,
        paths: &mut [Vec<Seam>],
        mut net: Network,
    ) -> Network {
        let open: Vec<_> = net
            .ends
            .iter()
            .flatten()
            .enumerate()
            .filter_map(|(k, v)| v.is_none().then_some(EndUse::at(k, 0)))
            .collect();
        let out = |s: Seam, u: EndUse| scale(s.tangent, if u.last { 1. } else { -1. });
        for &u in &open {
            let a = end_seam(paths, u);
            if a.kind != Smooth || net.ends[u.arc][u.last as usize].is_some() {
                continue;
            }
            let mut candidates = open.iter().copied().filter(|&v| {
                let b = end_seam(paths, v);
                u.arc != v.arc
                    && b.kind == Crossing
                    && b.sides
                        .iter()
                        .all(|h| a.sides.iter().any(|r| r.generator == h.generator))
                    && b.sides[0].generator != b.sides[1].generator
                    && norm(sub(a.point, b.point)) < 0.04 * self.size
            });
            let Some(mut v) = candidates.next() else {
                continue;
            };
            if candidates.next().is_some() || net.ends[v.arc][v.last as usize].is_some() {
                continue;
            }
            if a.sides[0].generator != end_seam(paths, v).sides[0].generator {
                v = v.other()
            }
            let b = end_seam(paths, v);
            let d = norm(sub(a.point, b.point));
            if open.iter().any(|&w| {
                w.end() != u.end() && w.end() != v.end() && {
                    let p = end_seam(paths, w).point;
                    norm(sub(p, a.point)).min(norm(sub(p, b.point))) <= d
                }
            }) {
                continue;
            }
            let mut proposals =
                [(u, v), (u.other(), v.other())]
                    .into_iter()
                    .filter_map(|(u, v)| {
                        self.knot_fold(end_seam(paths, u), end_seam(paths, v), out(a, u), out(b, v))
                            .map(|q| (u, v, q))
                    });
            if let Some((u, v, q)) = proposals.next() {
                if proposals.next().is_none() {
                    net = q.attach(paths, net, u, v)
                }
            }
        }
        net
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_the_incident_polynomial_on_both_traversals() {
        let knot = 0.5_f64;
        for sign in [-1., 1.] {
            let offset = |x: f64| sign * (x - knot);
            assert_eq!(
                bracket(0., 1., offset),
                Some(f64::from_bits(knot.to_bits() - 1))
            );
            assert_eq!(
                bracket(1., 0., offset),
                Some(f64::from_bits(knot.to_bits() + 1))
            );
        }
    }

    #[test]
    fn ambiguous_or_undefined_cut_fails_closed() {
        assert!(bracket(0., 1., |x| x).is_none());
        assert!(bracket(0., 1., |x| x - 1.).is_none());
        assert!(bracket(0., 1., |x| x + 1.).is_none());
        assert!(bracket(0., 1., |x| if x == 0.5 { f64::NAN } else { x - 0.3 }).is_none());
        assert!(bracket(0., 1., |x| x - 1e-100).is_none());
    }

    #[test]
    fn positional_agreement_alone_is_insufficient() {
        let tol = crate::geom::tolerance(100.);
        assert!(support_cost(0., 0.001, 1e-5, 100.) < tol);
        assert!(support_cost(0., 0.01, 1e-5, 100.) > tol);
        assert!(support_cost(0., 0., 3e-5, 100.) > tol);
        assert!(support_cost(tol, 0., 1e-5, 100.) > tol);
    }
}
