//! Switch a self-intersection to the neighbouring face, then
//! continue to a one-sided fold. See lean/EdgeReturn.lean.
use super::*;
use crate::topo::EdgeId;
use Generator::Face;
use SeamKind::{Crossing, Smooth};

struct Return {
    triple: Junction,
    near: Vec<Seam>,
    far: Vec<Seam>,
    incoming: Vec<Seam>,
    link: Vec<Seam>,
}

fn crossing(x: Hit, y: Hit) -> Option<Seam> {
    Some(Seam {
        kind: Crossing,
        point: x.point,
        sides: [x, y],
        tangent: normalised(cross(x.normal, y.normal))?,
    })
}

// D points back along the surviving smooth seam. Both intersections
// must cut it on the exterior side of R, with a margin for the actual
// change in normal across the material edge.
pub(super) fn switches([b, a, r]: [V; 3], d: V) -> bool {
    let axis = cross(a, d);
    let left = dot(cross(r, a), axis);
    let right = dot(cross(r, b), axis);
    let err = norm(sub(a, b));
    dot(r, d) > 0. && left + err < -1e-6 && right < -1e-6
}

fn direct(arm: &mut [Seam], heading: V, limit: f64) -> Option<()> {
    order::direct(arm)?;
    if dot(arm[0].tangent, heading) < 0.9 {
        return None;
    }
    for w in arm.windows(2) {
        if dot(w[0].tangent, w[1].tangent) <= 0.
            || norm(sub(w[1].point, arm[0].point)) > limit
            || w[0]
                .sides
                .into_iter()
                .zip(w[1].sides)
                .any(|(h, k)| dot(h.normal, k.normal) < 0.999 || h.generator != k.generator)
        {
            return None;
        }
    }
    Some(())
}

impl Envelope<'_> {
    // Walk from the far smooth end towards the triple in material
    // order, including source knots. The contact time is fixed on B,
    // the invariant is tested on A at that same time.
    fn return_fold(&self, id: EdgeId, b: Seam, start: f64, end: f64) -> Option<Vec<Seam>> {
        let [Face(i), Face(j)] = b.sides.map(|h| h.generator) else {
            return None;
        };
        let EdgeCurve::Curve(c) = &self.tool.edge(id).curve else {
            return None;
        };
        let mut cuts = c.breaks([start.min(end), start.max(end)]);
        if cuts.len() > 128 {
            return None;
        }
        if start > end {
            cuts.reverse()
        }
        cuts.insert(0, start);
        cuts.push(end);
        let at = |x, t| {
            let q = self
                .coedge_contact(id.index(), x, t, i, Some(j), None)
                .ok()??;
            let th = self.contact_theta(q.sides[1])?;
            (self.contact_theta(q.sides[0])? > 0.).then_some((q, th))
        };
        let mut arm = vec![b];
        let mut lo = start;
        let initial = self.contact_theta(b.sides[1])?;
        if initial <= 0. {
            return None;
        }
        for w in cuts.windows(2) {
            let n = (((w[1] - w[0]) / (end - start) * 64.).ceil() as usize).max(4);
            for m in 1..=n {
                let mut hi = if m == n {
                    w[1]
                } else {
                    w[0] + (w[1] - w[0]) * (m as f64 / n as f64)
                };
                let t = arm.last()?.sides[0].args[2];
                let (q, h) = at(hi, t)?;
                if h > 0. {
                    arm.push(q);
                    lo = hi;
                    continue;
                }
                // A jump is not a fold. Require the positive limit
                // to approach zero on the retained side.
                for _ in 0..48 {
                    let x = lo + (hi - lo) * 0.5;
                    if x == hi || x == lo {
                        break;
                    }
                    if at(x, t)?.1 > 0. {
                        lo = x
                    } else {
                        hi = x
                    }
                }
                let (q, h) = at(lo, t)?;
                if !(h > 0. && h <= initial * 1e-5) {
                    return None;
                }
                arm.push(q);
                return Some(arm);
            }
        }
        None
    }

    fn edge_return(&self, ends: [Seam; 3], dirs: [V; 3], reach: f64) -> Option<Return> {
        let [a, b, c] = ends;
        let [Face(i), Face(j)] = a.sides.map(|h| h.generator) else {
            return None;
        };
        let (id, u) = self.transition_edge(a)?;
        let (other, v) = self.transition_edge(b)?;
        if id != other {
            return None;
        }
        let [x, y] = c.sides;
        let dt = x.args[2] - y.args[2];
        if dt.abs() < 1e-10 * (self.span[1] - self.span[0]) {
            return None;
        }
        let triple = self.junction(&[a, c, crossing(y, a.sides[0])?], reach)?;
        let [reg, common, remote] = triple.sectors[..] else {
            return None;
        };
        if triple.gap > self.source_threshold()
            || reg.args[2] != common.args[2]
            || (x.args[2] - common.args[2]).abs() > 0.25 * dt.abs()
            || (y.args[2] - remote.args[2]).abs() > 0.25 * dt.abs()
            || norm(sub(triple.point, a.point)) > reach
            || norm(sub(triple.point, c.point)) > reach
        {
            return None;
        }
        for h in [x, y, reg, common, remote] {
            if self.contact_theta(h)? <= 0. {
                return None;
            }
        }
        let corner = Seam {
            kind: Smooth,
            point: triple.point,
            sides: [reg, common],
            tangent: a.tangent,
        };
        let (edge, s) = self.transition_edge(corner)?;
        if edge != id || !((s - u) / (v - u) > 0. && (s - u) / (v - u) < 1.) {
            return None;
        }

        // Use the same canonical carrier as junction() regardless
        // of face numbering or which way each path was traced.
        // A small shift tangential to the coedge is possible when
        // its two source derivatives agree only to exchange accuracy.
        let mut near = vec![];
        for m in 0..=16 {
            let param = u + (s - u) * (m as f64 / 16.);
            let mut q = self
                .coedge_contact(
                    id.index(),
                    param,
                    common.args[2],
                    i.min(j),
                    Some(i.max(j)),
                    None,
                )
                .ok()??;
            if j < i {
                q.sides.swap(0, 1);
            }
            for h in q.sides {
                if self.contact_theta(h)? <= 0. {
                    return None;
                }
            }
            near.push(q);
        }
        let shift = sub(near[0].point, a.point);
        if norm(shift) > 0.25 * norm(sub(a.point, triple.point))
            || dot(shift, a.sides[0].normal).abs() > self.source_threshold()
            || norm(sub(near.last()?.point, triple.point)) > self.source_threshold()
        {
            return None;
        }
        let mut incoming = vec![c];
        let delta = sub(triple.point, c.point);
        let axis = normalised(delta)?;
        for m in 1..8 {
            let q = self.contact_cut(
                *incoming.last()?,
                add(c.point, scale(delta, m as f64 / 8.)),
                axis,
            )?;
            if (q.sides[0].args[2] - q.sides[1].args[2]) * dt <= 0. {
                return None;
            }
            for h in q.sides {
                if self.contact_theta(h)? <= 0. {
                    return None;
                }
            }
            incoming.push(q);
        }
        incoming.push(Seam {
            point: triple.point,
            ..crossing(common, remote)?
        });
        let mut far = self.return_fold(id, b, v, s)?;
        let mut fold = *far.last()?;
        fold.sides.swap(0, 1);
        let mut link = vec![Seam {
            point: triple.point,
            ..crossing(remote, reg)?
        }];
        // Ordinary plane sections keep the intersection accurate
        // until the two times approach one another. Then the signed
        // time difference replaces the singular world-space section.
        let span = sub(fold.point, triple.point);
        let dir = normalised(span)?;
        // Reserve the final quarter for the gap chart. Require
        // progress in both charts, including the change of section.
        let gap = |s: Seam| s.sides[1].args[2] - s.sides[0].args[2];
        for m in 1..=24 {
            let p = add(triple.point, scale(span, m as f64 / 32.));
            let q = self.contact_cut(*link.last()?, p, dir)?;
            for h in q.sides {
                if self.contact_theta(h)? <= 0. {
                    return None;
                }
            }
            link.push(q);
        }
        link.extend(self.split_arm(id, *link.last()?, fold)?.into_iter().skip(1));
        for w in link.windows(2) {
            if !(dot(sub(w[1].point, w[0].point), dir) > 0.
                && (0.0..1.0).contains(&(gap(w[1]) / gap(w[0]))))
            {
                return None;
            }
        }
        let tangent = near.last()?.tangent;
        direct(&mut near, dirs[0], reach)?;
        let backward = scale(tangent, -dot(tangent, near.last()?.tangent).signum());
        direct(&mut far, dirs[1], self.size * 0.01)?;
        direct(&mut incoming, dirs[2], reach)?;
        direct(&mut link, dirs[2], self.size * 0.01)?;
        if !switches([reg.normal, common.normal, remote.normal], backward)
            || dot(link.last()?.tangent, far.last()?.tangent) > -0.9
        {
            return None;
        }
        let stations = near
            .iter()
            .chain(&incoming)
            .chain(&far)
            .chain(&link)
            .copied()
            .collect::<Vec<_>>();
        if !crate::util::par::map_in_order(&stations, |&q| self.transition_clear(q))
            .into_iter()
            .all(|ok| ok)
        {
            return None;
        }
        Some(Return {
            triple,
            near,
            far,
            incoming,
            link,
        })
    }
    pub(super) fn edge_returns(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let near = neighbours(paths, reach);
        let open = |k: usize| net.ends[k / 2][k % 2].is_none();
        let unique = |k: usize| {
            let mut ends = near[k].iter().copied().filter(|&i| open(i));
            let i = ends.next()?;
            ends.next().is_none().then_some(i)
        };
        let mut triples = vec![];
        for k in 0..near.len() {
            if !open(k) {
                continue;
            }
            let c = EndUse::at(k, 0);
            let z = end_seam(paths, c);
            let [Face(j), Face(h)] = z.sides.map(|h| h.generator) else {
                continue;
            };
            if z.kind != Crossing || j != h {
                continue;
            }
            let Some(m) = unique(k) else { continue };
            if unique(m) != Some(k) {
                continue;
            }
            let smooth = |l| {
                let u = EndUse::at(l, 0);
                let s = end_seam(paths, u);
                let [Face(x), Face(y)] = s.sides.map(|h| h.generator) else {
                    return None;
                };
                if s.kind != Smooth || x == y {
                    return None;
                }
                if y == j {
                    Some(u)
                } else if x == j {
                    Some(u.other())
                } else {
                    None
                }
            };
            let Some(a) = smooth(m) else { continue };
            let s = end_seam(paths, a);
            let mut far = (0..near.len())
                .filter(|&l| open(l) && l != m)
                .filter_map(smooth)
                .filter(|&b| {
                    let p = end_seam(paths, b);
                    p.sides[0].generator == s.sides[0].generator
                        && norm(sub(p.point, s.point)) <= 0.01 * self.size
                });
            let Some(b) = far.next() else { continue };
            if far.next().is_some() || b.arc == a.arc || near[b.end()].iter().any(|&l| open(l)) {
                continue;
            }
            let ta = s.sides[0].args[2];
            let [tx, ty] = z.sides.map(|h| (h.args[2] - ta).abs());
            let c = if tx < ty { c } else { c.other() };
            triples.push([a, b, c]);
        }
        for ends in triples {
            if ends
                .iter()
                .any(|u| net.ends[u.arc][u.last as usize].is_some())
            {
                continue;
            }
            let tips = ends.map(|u| end_seam(paths, u));
            let dirs =
                ends.map(|u| scale(end_seam(paths, u).tangent, if u.last { 1. } else { -1. }));
            let Some(Return {
                triple,
                mut near,
                mut far,
                mut incoming,
                link,
            }) = self.edge_return(tips, dirs, reach)
            else {
                continue;
            };
            let [a, b, c] = ends;
            let p = &paths[a.arc];
            let prev = p[if a.last { p.len() - 2 } else { 1 }];
            if norm(sub(near[0].point, tips[0].point)) > 0.25 * norm(sub(prev.point, tips[0].point))
                || dot(sub(near[0].point, prev.point), near[0].tangent) <= 0.
                || dot(prev.tangent, near[0].tangent) * if a.last { 1. } else { -1. } <= 0.
            {
                continue;
            }
            let fold = *link.last().unwrap();
            let new = EndUse::at(paths.len() * 2, 0);
            let mut vertices = net.vertices.clone();
            vertices.push((triple, vec![a, c, new]));
            vertices.push((
                Junction {
                    point: fold.point,
                    sectors: fold.sides.to_vec(),
                    gap: norm(sub(fold.sides[0].point, fold.sides[1].point)),
                },
                vec![new.opposite(), b],
            ));
            paths.push(link);
            let Ok(next) = Network::assemble(paths, vertices) else {
                paths.pop();
                continue;
            };
            if a.last {
                paths[a.arc].pop();
            } else {
                paths[a.arc].remove(0);
            }
            incoming.remove(0);
            far.remove(0);
            interior::extend_path(paths, a, &mut near);
            interior::extend_path(paths, b, &mut far);
            interior::extend_path(paths, c, &mut incoming);
            net = next;
        }
        net
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transverse_switch_requires_the_exterior_half() {
        let n = [0., 0., 1.];
        let d = [1., 0., 0.];
        let r = unit([0.001, 0., 1.]);
        let b = unit([1e-7, 0., 1.]);
        assert!(switches([b, n, r], d));
        assert!(switches([n, b, r], d));
        assert!(!switches([b, n, r], scale(d, -1.)));
        assert!(!switches([b, n, n], d));
    }

    #[test]
    fn incompatible_normals_can_reverse_the_continuation() {
        let n = [0., 0., 1.];
        let r = unit([0.0001, 0., 1.]);
        let b = unit([0.0002, 0., 1.]);
        assert!(!switches([b, n, r], [1., 0., 0.]));
    }
}
