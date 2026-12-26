//! Follow a turning smooth contact in source coordinates. The
//! inverse coedge may have a noisy along-edge derivative. Require
//! an exact spline boundary on the other side as the carrier.
use super::*;
use crate::{
    enclose::Enclosed,
    geom::Curve,
    nurbs::{BSpline, Net},
    topo::{EdgeId, Pcurve},
};
use Generator::Face;

// A clamped outer row with the same parameter, knots and homogeneous
// coefficients as the edge, over the stretch the sheet has: one ended at
// its creases (`insets::end_at_creases`) is shorter than its edge's curve.
// No inference from samples or face names.
fn boundary_row(n: &Net, edge: &BSpline, k: usize, fixed: f64) -> Option<()> {
    let axes = [
        (n.du, &n.uknots, n.poles.len()),
        (n.dv, &n.vknots, n.poles[0].len()),
    ];
    let (p, knots, count) = axes[k];
    let (q, other, m) = axes[1 - k];
    let j = if other[..=q].iter().all(|&x| x == fixed) {
        0
    } else if other[m..].iter().all(|&x| x == fixed) {
        m - 1
    } else {
        return None;
    };
    if edge.periodic || edge.degree != p {
        return None;
    }
    let part;
    let edge = if edge.knots == *knots {
        edge
    } else {
        part = edge.segment([knots[p], knots[count]]);
        &part
    };
    if edge.knots != *knots || edge.poles.len() != count {
        return None;
    }
    for i in 0..count {
        let (u, v) = if k == 0 { (i, j) } else { (j, i) };
        if edge.poles[i] != n.poles[u][v]
            || edge.weights.as_ref().map_or(1., |w| w[i])
                != n.weights.as_ref().map_or(1., |w| w[u][v])
        {
            return None;
        }
    }
    Some(())
}

impl Envelope<'_> {
    pub(super) fn carrier(&self, id: EdgeId, i: usize) -> Option<(&Net, usize, f64)> {
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(Curve::BSpline(c)) = &e.curve else {
            return None;
        };
        let Surface::BSpline(_, net) = &self.tool.faces()[i].surface else {
            return None;
        };
        let Pcurve::Line { a, b } = self.material_coedge(id, i)?.pcurve else {
            return None;
        };
        let k = (0..2).find(|&k| [a[k], b[k]] == e.t && a[1 - k] == b[1 - k])?;
        boundary_row(net, c, k, a[1 - k])?;
        Some((net, k, a[1 - k]))
    }
    fn turning_arc(
        &self,
        paths: &[Vec<Seam>],
        ends: [EndUse; 2],
        id: EdgeId,
        [l, r]: [f64; 2],
    ) -> Option<Vec<Seam>> {
        let [a, b] = ends.map(|u| end_seam(paths, u));
        let [Face(i), Face(j)] = a.sides.map(|h| h.generator) else {
            return None;
        };
        let (n, k, fixed) = self.carrier(id, i)?;
        let EdgeCurve::Curve(c) = &self.tool.edge(id).curve else {
            return None;
        };
        let patch = c.enclose([[l, r]]);
        if !patch.proved || !patch.bounded() {
            return None;
        }
        let width = norm(patch.at.map(|x| x.hi() - x.lo()));
        let delta = sub(b.point, a.point);
        let axis = normalised(delta)?;
        let len = norm(delta);
        let times = [a, b].map(|s| s.sides[0].args[2]);
        let [ta, tb] = times;
        if !(l < r && (ta - tb).abs() < 0.001 * (self.span[1] - self.span[0])) {
            return None;
        }
        let mut cuts = c.breaks([l, r]);
        // The two first derivatives must agree at every join.
        let (p, knots) = if k == 0 {
            (n.du, &n.uknots)
        } else {
            (n.dv, &n.vknots)
        };
        if cuts.len() > 16
            || knots
                .windows(p)
                .any(|w| l <= w[0] && w[0] <= r && w[0] == w[p - 1])
        {
            return None;
        }
        cuts.insert(0, l);
        cuts.push(r);
        let [lo, hi] = self.smooth_graph(n, k, fixed, &cuts, times, axis)?;
        // A station already on this branch (even a sewn one) takes
        // precedence over a continuation to a more distant end.
        for (arc, path) in paths.iter().enumerate() {
            if path[0].kind != SeamKind::Smooth {
                continue;
            }
            let pair = path[0].sides.map(|h| h.generator);
            let side = usize::from(pair[0] != Face(i));
            if pair[side] != Face(i) || pair[1 - side] != Face(j) {
                continue;
            }
            for (m, q) in path.iter().enumerate() {
                if ends
                    .iter()
                    .any(|u| u.arc == arc && m == usize::from(u.last) * (path.len() - 1))
                {
                    continue;
                }
                let x = q.sides[side].args;
                if (l..=r).contains(&x[k])
                    && (lo..=hi).contains(&x[2])
                    && self.transition_edge(*q).is_some_and(|(e, _)| e == id)
                {
                    return None;
                }
            }
        }
        let station = |s: f64| {
            let seed = ta + (tb - ta) * ((s - l) / (r - l));
            let base = self
                .coedge_contact(id.index(), s, seed, i, None, None)
                .ok()??;
            let mut q = self.edge_station(id, base, j, width)?;
            if !(lo..=hi).contains(&q.sides[0].args[2]) || !(self.contact_theta(q.sides[0])? > 0.) {
                return None;
            }
            if dot(q.tangent, axis) < 0. {
                q.tangent = scale(q.tangent, -1.);
            }
            Some(q)
        };
        let mut arc = vec![station(l)?];
        for x in cuts.windows(2) {
            let steps = (((x[1] - x[0]) / (r - l) * 16.).ceil() as usize).max(2);
            for m in 1..=steps {
                let s = if m == steps {
                    x[1]
                } else {
                    x[0] + (x[1] - x[0]) * (m as f64 / steps as f64)
                };
                let q = station(s)?;
                let prev = arc.last()?;
                let d = sub(q.point, prev.point);
                if !(dot(d, axis) > 0.
                    && dot(d, q.tangent) > 0.
                    && dot(d, prev.tangent) > 0.
                    && lag(q.sides[0].args[2], prev.sides[0].args[2]) * (tb - ta) > 0.)
                {
                    return None;
                }
                arc.push(q);
            }
        }
        // Re-solve the loose tips on the carrier. The old inverse
        // fit may be displaced tangentially, but it must still
        // correspond to the same local arm and plane of support.
        for ((u, old), q) in ends
            .into_iter()
            .zip([a, b])
            .zip([arc.first()?, arc.last()?])
        {
            let p = &paths[u.arc];
            let prev = p[if u.last { p.len() - 2 } else { 1 }];
            let d = sub(q.point, old.point);
            let sign = if u.last { 1. } else { -1. };
            let tangent = if u == ends[0] {
                q.tangent
            } else {
                scale(q.tangent, -1.)
            };
            if norm(d) > 0.125 * len.min(norm(sub(old.point, prev.point)))
                || dot(d, q.sides[0].normal).abs() > self.source_threshold()
                || sign * dot(old.tangent, tangent) < 0.95
                || sign * dot(prev.tangent, tangent) <= 0.
                || dot(sub(q.point, prev.point), tangent) <= 0.
            {
                return None;
            }
        }
        Some(arc)
    }
    pub(super) fn smooth_spans(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let mut groups = std::collections::BTreeMap::new();
        for (arc, ends) in net.ends.iter().enumerate() {
            for (m, end) in ends.iter().enumerate() {
                if end.is_some() {
                    continue;
                }
                let u = EndUse::at(2 * arc + m, 0);
                let q = end_seam(paths, u);
                if q.kind != SeamKind::Smooth {
                    continue;
                }
                let [Face(i), Face(j)] = q.sides.map(|h| h.generator) else {
                    continue;
                };
                if i == j {
                    continue;
                }
                let Some((id, x)) = self.transition_edge(q) else {
                    continue;
                };
                let u = match (self.carrier(id, i), self.carrier(id, j)) {
                    (Some(_), None) => u,
                    (None, Some(_)) => u.other(),
                    _ => continue,
                };
                groups
                    .entry((id, i.min(j), i.max(j)))
                    .or_insert_with(Vec::new)
                    .push((x, u));
            }
        }
        // Distant visits to the same edge are independent. Require
        // mutual uniqueness locally, before any path is modified.
        let mut pairs = vec![];
        for ((id, _, _), ends) in groups {
            let partner = |u: EndUse| {
                let point = end_seam(paths, u).point;
                let mut near = ends.iter().copied().filter(|&(_, v)| {
                    u != v && norm(sub(point, end_seam(paths, v).point)) <= reach
                });
                let pair = near.next()?;
                near.next().is_none().then_some(pair)
            };
            for &(l, u) in &ends {
                let Some((r, v)) = partner(u) else { continue };
                if l < r && u.arc != v.arc && partner(v) == Some((l, u)) {
                    pairs.push((id, l, u, r, v));
                }
            }
        }
        for (id, l, u, r, v) in pairs {
            let Some(arc) = self.turning_arc(paths, [u, v], id, [l, r]) else {
                continue;
            };
            // Transverse probes can be wider on a strongly turning
            // arm. They still require exclusive lifts, strict interior
            // points and full-trajectory clearance at unchanged tolerance.
            let order = crate::util::par::map_in_order(&arc, |&q| {
                self.transverse_order(q, &[8., 16., 32., 64., 128., 256.])
            });
            if order[0].is_none() || order.iter().any(|x| *x != order[0]) {
                continue;
            }
            let n = arc.len() / 2;
            let mid = arc[n];
            if net.graft(paths, [(Junction::at(mid), vec![u, v.other()])], [], []) {
                for (end, part) in [
                    (u, arc[..=n].to_vec()),
                    (v, arc[n..].iter().rev().copied().collect()),
                ] {
                    let p = &mut paths[end.arc];
                    if end.last {
                        p.pop();
                    } else {
                        p.remove(0);
                    }
                    extend_path(paths, end, part);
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
    fn clamped_boundary_requires_the_actual_homogeneous_row() {
        let knots = vec![0., 0., 1., 1.];
        let row = |u| vec![[u, 0., 0.], [u, 1., 0.]];
        let net = Net::of(
            1,
            1,
            knots.clone(),
            knots.clone(),
            vec![row(0.), row(1.)],
            None,
        );
        let mut c = BSpline::of(1, knots, row(1.), None, false);
        assert!(boundary_row(&net, &c, 1, 1.).is_some());
        assert!(boundary_row(&net, &c, 1, 0.).is_none());
        assert!(boundary_row(&net, &c, 0, 1.).is_none());
        // of a longer curve, creased where the sheet ends
        let long = BSpline::of(
            1,
            vec![0., 0., 1., 2., 2.],
            vec![[1., 0., 0.], [1., 1., 0.], [3., 1., 0.]],
            None,
            false,
        );
        assert!(boundary_row(&net, &long, 1, 1.).is_some());
        assert!(boundary_row(&net, &long, 1, 0.).is_none());
        c.weights = Some(vec![1., 1. + 1e-10]);
        assert!(boundary_row(&net, &c, 1, 1.).is_none());
    }
}
