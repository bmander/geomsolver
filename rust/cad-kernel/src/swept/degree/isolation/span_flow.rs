//! A UV hull from the inverse search may straddle a knot or
//! contain several disconnected footprints. Test the speed before
//! combining ranges. Every possible preimage must give the same
//! strict sign. See lean/SpanFlow.lean.
use super::*;
use crate::nurbs::Net;

// The ordinary evaluator starts in the right span. When the
// lower endpoint is an interior C0 knot this can omit a distinct
// left derivative, even for an otherwise decisive interval.
pub(super) fn needs_left(surface: &Surface, uv: [Span; 2]) -> bool {
    let Surface::BSpline(_, net) = surface else {
        return false;
    };
    lower_crease(net, uv)
}

fn lower_crease(net: &Net, uv: [Span; 2]) -> bool {
    let domain = net.domain();
    [(&net.uknots, net.du), (&net.vknots, net.dv)]
        .into_iter()
        .enumerate()
        .any(|(i, (knots, degree))| {
            let x = uv[i][0];
            if !(domain[i][0] < x && x < domain[i][1]) {
                return false;
            }
            let start = knots.partition_point(|&k| k < x);
            knots.partition_point(|&k| k <= x) - start >= degree
        })
}

pub(super) fn inverse_flow(
    env: &Envelope<'_>,
    side: &crate::Coedge,
    surface: &Surface,
    span: Span,
    uv: [Span; 2],
    pose: &Pose,
    velocity: I3,
) -> Option<bool> {
    let Surface::BSpline(_, net) = surface else {
        return None;
    };
    if !matches!(side.pcurve, Pcurve::Inverse { .. }) {
        return None;
    }
    let e = &env.tool[side.edge];
    let EdgeCurve::Curve(curve) = &e.curve else {
        return None;
    };
    let p = curve.enclose([span]);
    if !p.proved || !p.bounded() {
        return None;
    }
    let tol = env.source_threshold().max(e.tol());
    let target = p.at.map(|q| q + Iv::new(-tol, tol));
    certify(net, uv, target, pose.r, velocity, 256)
}

// Include both closed sides of a repeated knot, even if the
// footprint consists of the knot itself. A full-multiplicity
// discontinuity is excluded upstream by Sheet::build.
fn pieces(knots: &[f64], domain: Span, range: Span) -> Option<Vec<Span>> {
    if !(domain[0] <= range[0] && range[0] <= range[1] && range[1] <= domain[1]) {
        return None;
    }
    let from = knots.partition_point(|&x| x < range[0]).saturating_sub(1);
    let mut out = Vec::new();
    for w in knots[from..].windows(2) {
        if w[0] > range[1] {
            break;
        }
        if domain[0] <= w[0] && w[0] < w[1] && w[1] <= domain[1] {
            out.push([w[0], w[1]])
        }
    }
    Some(out)
}

fn certify(
    net: &Net,
    uv: [Span; 2],
    target: I3,
    rotation: [I3; 3],
    velocity: I3,
    mut budget: usize,
) -> Option<bool> {
    let [a, b] = net.domain();
    let us = pieces(&net.uknots, a, uv[0])?;
    let vs = pieces(&net.vknots, b, uv[1])?;
    if us.len().checked_mul(vs.len())? > budget {
        return None;
    }
    let mut sign = None;
    let mut pending = Vec::new();
    for u in us {
        for &v in &vs {
            let chart = [u, v];
            let cell = [0, 1].map(|i| [uv[i][0].max(chart[i][0]), uv[i][1].min(chart[i][1])]);
            pending.push(cell);
            while let Some(q) = pending.pop() {
                budget = budget.checked_sub(1)?;
                // At an interior upper knot require the left
                // polynomial explicitly, even for a point query.
                let upper = (q[0][1] == u[1] && u[1] < a[1]) || (q[1][1] == v[1] && v[1] < b[1]);
                let p = if upper {
                    net.contact_span(chart, q)?.0
                } else {
                    net.enclose(q)
                };
                if !p.proved {
                    return None;
                }
                if (0..3).any(|i| p.at[i].hi() < target[i].lo() || target[i].hi() < p.at[i].lo()) {
                    continue;
                }
                let normal = matrix(rotation, cross3(p.d[0], p.d[1]));
                if let Some(s) = positive(dot3(normal, velocity)) {
                    if sign.replace(s).is_some_and(|old| old != s) {
                        return None;
                    }
                    continue;
                }
                // Bisect along the larger spatial variation. The
                // choice affects cost only, both halves remain owed.
                let size = [0, 1].map(|i| {
                    (q[i][1] - q[i][0]) * p.d[i].map(Iv::mag).into_iter().fold(0., f64::max)
                });
                let mut split = false;
                let k = usize::from(size[0] < size[1]);
                for i in [k, 1 - k] {
                    let mid = iv(q[i]).mid();
                    if q[i][0] < mid && mid < q[i][1] {
                        let (mut l, mut r) = (q, q);
                        l[i][1] = mid;
                        r[i][0] = mid;
                        pending.extend([l, r]);
                        split = true;
                        break;
                    }
                }
                if !split {
                    return None;
                }
            }
        }
    }
    sign
}

// An affine pcurve has a known branch. Retain dependence on both
// the moving edge point and the local incident normal by restricting
// them together. No point on the (edge parameter,time) product may
// be omitted, even if the ray constraint would allow a smaller set.
pub(super) fn affine_flow(
    index: &SectionIndex,
    face: usize,
    c: &crate::Coedge,
    span: Span,
    time: Span,
) -> Option<bool> {
    if !matches!(c.pcurve, Pcurve::Line { .. }) {
        return None;
    }
    let edge = &index.env.tool[c.edge];
    let EdgeCurve::Curve(curve) = &edge.curve else {
        return None;
    };
    let surface = &index.env.tool.faces()[face].surface;
    let speed = |[u, t]: [Span; 2]| {
        let p = curve.enclose([u]);
        let uv = uv_range(index, face, c, u)?.map(|q| [q.lo(), q.hi()]);
        let s = surface.enclose(uv);
        if !(p.proved && s.proved) || needs_left(surface, uv) {
            return None;
        }
        let m = Pose::from(index.path.motion_jet(iv(t).0?)?);
        Some(dot3(matrix(m.r, cross3(s.d[0], s.d[1])), m.velocity(p.at)))
    };
    product_sign([span, time], speed, 256)
}

pub(super) fn product_sign(
    domain: [Span; 2],
    bound: impl Fn([Span; 2]) -> Option<Iv>,
    mut budget: usize,
) -> Option<bool> {
    let mut pending = vec![(domain, 0usize)];
    let mut result = None;
    while let Some((cell, k)) = pending.pop() {
        budget = budget.checked_sub(1)?;
        if let Some(s) = positive(bound(cell)?) {
            if result.replace(s).is_some_and(|old| old != s) {
                return None;
            }
            continue;
        }
        let i = [k, 1 - k].into_iter().find(|&i| {
            let mid = iv(cell[i]).mid();
            cell[i][0] < mid && mid < cell[i][1]
        })?;
        let mid = iv(cell[i]).mid();
        let (mut a, mut b) = (cell, cell);
        a[i][1] = mid;
        b[i][0] = mid;
        pending.extend([(a, 1 - i), (b, 1 - i)]);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    const ID: [V; 3] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];

    #[test]
    fn a_knot_keeps_both_incident_derivatives_without_mixing_them() {
        // Each side has y' - z' = 1. Combining the y' and z'
        // intervals first would give the spurious range [-7,9].
        let net = Net::of(
            1,
            1,
            vec![0., 0., 1., 1.],
            vec![0., 0., 0.5, 1., 1.],
            [0., 1.]
                .map(|x| vec![[x, 0., 0.], [x, 0.5, 0.], [x, 5., 4.]])
                .to_vec(),
            None,
        );
        assert!(lower_crease(&net, [[0., 1.], [0.5, 0.5]]));
        assert!(lower_crease(&net, [[0., 1.], [0.5, 0.51]]));
        assert!(!lower_crease(&net, [[0., 1.], [0.49, 0.5]]));
        assert!(!lower_crease(&net, [[0., 1.], [0., 1.]]));
        let p = c3([0.25, 0.5, 0.]);
        let vel = c3([0., 1., 1.]);
        let q = net.enclose([[0.2, 0.3], [0.49, 0.51]]);
        assert!(dot3(cross3(q.d[0], q.d[1]), vel).has_zero());
        for v in [[0.49, 0.51], [0.5, 0.5], [0.5, 0.51], [0.49, 0.5]] {
            let uv = [[0.2, 0.3], v];
            let sign = |d: I3, budget| certify(&net, uv, p, ID.map(c3), d, budget);
            assert_eq!(sign(vel, 2), Some(true));
            assert_eq!(sign(vel.map(|v| -v), 2), Some(false));
            assert_eq!(sign(c3([0., 2., 1.]), 256), None);
            assert_eq!(sign(vel, 1), None);
        }
        let uv = [[0., 1.]; 2];
        assert_eq!(
            certify(
                &net,
                uv,
                c3([0.25, 0.2, 0.]),
                ID.map(c3),
                c3([0., 2., 1.]),
                2
            ),
            Some(true)
        );
        assert_eq!(
            certify(&net, uv, c3([0.25, 8., 0.]), ID.map(c3), vel, 2),
            None
        );
    }

    #[test]
    fn an_opposite_fold_branch_or_a_zero_prevents_selection() {
        let net = Net::of(
            2,
            1,
            vec![0., 0., 0., 1., 1., 1.],
            vec![0., 0., 1., 1.],
            [1., -1., 1.]
                .map(|x| vec![[x, 0., 0.], [x, 1., 0.]])
                .to_vec(),
            None,
        );
        let sign = |u, x| {
            certify(
                &net,
                [u, [0., 1.]],
                c3([x, 0.4, 0.]),
                ID.map(c3),
                c3([0., 0., 1.]),
                256,
            )
        };
        assert_eq!(sign([0., 0.5], 0.25), Some(false));
        assert_eq!(sign([0.5, 1.], 0.25), Some(true));
        assert_eq!(sign([0., 1.], 0.25), None);
        assert_eq!(sign([0., 1.], 0.), None);
    }

    #[test]
    fn product_sign_needs_every_child_and_both_variables() {
        // A sum of nonnegative products bounded independently.
        // Its exact minimum is positive but the undivided interval
        // loses the common parameter in x and 1-x.
        let domain = [[0., 1.]; 2];
        let bound = |q: [Span; 2]| {
            let [x, t] = q.map(iv);
            let one = Iv::point(1.);
            Some((x + (one - x)) * (t + (one - t)))
        };
        assert_eq!(product_sign(domain, bound, 1), None);
        assert_eq!(product_sign(domain, bound, 10), Some(true));
        assert_eq!(
            product_sign(domain, |q| Some(iv(q[0]) - iv(q[1])), 256),
            None
        );
        assert_eq!(
            product_sign(domain, |q| if q[0][0] > 0. { None } else { bound(q) }, 256),
            None
        );
    }
}
