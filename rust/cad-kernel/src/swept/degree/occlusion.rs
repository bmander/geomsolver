//! A transverse crossing can enter and leave another sheet between
//! consecutive continuation stations. Intersect the two pairs of
//! incident loose ends with the existing trim to localize the cuts.
use super::*;
use std::collections::BTreeMap;

struct Cut {
    tips: [EndUse; 2],
    joint: Junction,
    fraction: f64,
}

impl Envelope<'_> {
    pub(super) fn clip_occlusions(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        net: Network,
        reach: f64,
    ) -> Network {
        self.clip_intervals(paths, net, reach, false)
    }

    pub(super) fn clip_intervals(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
        narrow: bool,
    ) -> Network {
        let free = |i: usize| net.ends[i / 2][i % 2].is_none();
        let mut cuts = BTreeMap::<(usize, usize), Vec<Cut>>::new();
        for (i, candidates) in neighbours(paths, reach).iter().enumerate() {
            if !free(i) {
                continue;
            }
            for &j in candidates {
                if i / 2 == j / 2 || !free(j) {
                    continue;
                }
                for l in 0..2 {
                    let a = EndUse::at(i, l);
                    let x = end_seam(paths, a);
                    if x.kind != SeamKind::Crossing {
                        continue;
                    }
                    for r in 0..2 {
                        let b = EndUse::at(j, r);
                        let y = end_seam(paths, b);
                        if y.kind != SeamKind::Crossing
                            || x.sides[1].generator != y.sides[0].generator
                            || (x.sides[1].args[2] - y.sides[0].args[2]).abs()
                                > 0.01 * (self.span[1] - self.span[0])
                        {
                            continue;
                        }
                        let sides = [y.sides[1], x.sides[0]];
                        if sides[0].generator == sides[1].generator {
                            continue;
                        }
                        for (id, path) in paths.iter().enumerate() {
                            if id == a.arc
                                || id == b.arc
                                || !matches!(path[0].kind, SeamKind::Crossing | SeamKind::Boundary)
                                || path[0].sides.map(|h| h.generator) != sides.map(|h| h.generator)
                            {
                                continue;
                            }
                            if let Some((k, cut)) = self.cut_station([a, b], [x, y], path, reach) {
                                cuts.entry((id, k)).or_default().push(cut);
                            }
                        }
                    }
                }
            }
        }
        // Descending order keeps indices valid after splitting a path.
        for ((id, k), mut pair) in cuts.into_iter().rev() {
            if pair.len() != 2
                || pair
                    .iter()
                    .flat_map(|p| p.tips)
                    .any(|u| net.ends[u.arc][u.last as usize].is_some())
            {
                continue;
            }
            pair.sort_by(|a, b| a.fraction.total_cmp(&b.fraction));
            let left = pair.remove(0);
            let right = pair.remove(0);
            if left
                .tips
                .iter()
                .any(|u| right.tips.iter().any(|v| u.end() == v.end()))
            {
                continue;
            }
            let w = &paths[id][k..=k + 1];
            let gap = norm(sub(left.joint.point, right.joint.point));
            let probe = |cut: &Cut, j: usize| -> Option<Seam> {
                let p = cut.joint.point;
                let sides = [cut.joint.sectors[2], cut.joint.sectors[0]];
                let dir = normalised(add(sides[0].normal, sides[1].normal))?;
                let step = (reach * 0.3)
                    .min(gap * 0.2)
                    .min(norm(sub(w[j].point, p)) * 0.25);
                // Distinguish separation of two solved cuts from the
                // probe displacement inside their common bracket. Keep
                // the eight-uncertainty clearance test on every ray.
                let min_step = if narrow { 16. } else { 64. };
                if gap < 64. * self.source_threshold() || step < min_step * self.source_threshold()
                {
                    return None;
                }
                let delta = scale(
                    unit(sub(w[1].point, w[0].point)),
                    if j == 0 { -step } else { step },
                );
                let x = add(p, delta);
                let solve = |x| match w[0].kind {
                    SeamKind::Boundary => self.boundary(sides, x),
                    _ => self.intersect(sides, x),
                };
                let out = solve(x).ok()??;
                let y = sub(p, delta);
                if norm(sub(out.point, x)) > step * 0.1 || solve(y).ok()?.is_some() {
                    return None;
                }
                // A failed continuation is insufficient. The section
                // must independently show an interior point here.
                let hits = self.section(y, dir).ok()?;
                if hits
                    .iter()
                    .any(|h| h.distance.abs() < 8. * self.source_threshold())
                    || hits.partition_point(|h| h.distance < 0.) % 2 != 1
                {
                    return None;
                }
                Some(Seam {
                    point: p,
                    sides,
                    tangent: scale(out.tangent, dot(out.tangent, w[j].tangent).signum()),
                    ..out
                })
            };
            let (Some(l), Some(r)) = (probe(&left, 0), probe(&right, 1)) else {
                continue;
            };
            if self.hidden_interval(l, r).is_none() {
                continue;
            }
            let mut vertices = net.vertices.clone();
            let tail = paths.len();
            if let Some(v) = net.ends[id][1] {
                for u in &mut vertices[v].1 {
                    if u.arc == id && u.last {
                        u.arc = tail
                    }
                }
            }
            for (cut, u) in [
                (left, EndUse::at(id * 2 + 1, 0)),
                (right, EndUse::at(tail * 2, 0)),
            ] {
                vertices.push((cut.joint, vec![cut.tips[0], cut.tips[1], u]));
            }
            let mut rest = paths[id].split_off(k + 1);
            paths[id].push(l);
            rest.insert(0, r);
            paths.push(rest);
            if let Ok(next) = Network::assemble(paths, vertices) {
                net = next;
            } else {
                let rest = paths.pop().unwrap();
                paths[id].pop();
                paths[id].extend_from_slice(&rest[1..]);
            }
        }
        net
    }

    fn cut_station(
        &self,
        [a, b]: [EndUse; 2],
        [x, y]: [Seam; 2],
        path: &[Seam],
        reach: f64,
    ) -> Option<(usize, Cut)> {
        let sides = [y.sides[1], x.sides[0]];
        let z = Seam {
            kind: path[0].kind,
            point: scale(add(x.point, y.point), 0.5),
            sides,
            tangent: [0.; 3],
        };
        let joint = self.junction(&[x, y, z], reach)?;
        let valid = |u: EndUse, s: Seam| {
            let d = sub(joint.point, s.point);
            let sign = if u.last { 1. } else { -1. };
            norm(d) < self.source_threshold() || sign * dot(s.tangent, d) > 0.98 * norm(d)
        };
        if !valid(a, x) || !valid(b, y) {
            return None;
        }
        let mut brackets = path.windows(2).enumerate().filter_map(|(k, w)| {
            let v = sub(w[1].point, w[0].point);
            let d = sub(joint.point, w[0].point);
            let t = dot(d, v) / dot(v, v);
            if !(0. < t && t < 1.) || norm(sub(d, scale(v, t))) > reach {
                return None;
            }
            for (s, h) in [joint.sectors[2], joint.sectors[0]].iter().enumerate() {
                let interp = w[0].sides[s].args[2] * (1. - t) + w[1].sides[s].args[2] * t;
                if (h.args[2] - interp).abs() > 0.001 * (self.span[1] - self.span[0])
                    || w.iter().any(|p| dot(h.normal, p.sides[s].normal) < 0.95)
                {
                    return None;
                }
            }
            Some((k, t))
        });

        let (k, fraction) = brackets.next()?;
        brackets.next().is_none().then_some((
            k,
            Cut {
                tips: [a, b],
                joint,
                fraction,
            },
        ))
    }

    // Independently reconstruct the two witnesses at interior
    // stations, before applying the global section test.
    fn hidden_interval(&self, l: Seam, r: Seam) -> Option<()> {
        let v = sub(r.point, l.point);
        for i in 1..8 {
            let p = add(l.point, scale(v, i as f64 / 8.));
            let h = if i < 4 { l.sides } else { r.sides };
            let s = match l.kind {
                SeamKind::Boundary => self.untrimmed_boundary(h, p).ok()??,
                SeamKind::Crossing => {
                    self.untrimmed_crossing(h, p, normalised(cross(h[0].normal, h[1].normal))?)?
                }
                _ => return None,
            };
            let dir = normalised(add(s.sides[0].normal, s.sides[1].normal))?;
            if norm(sub(s.point, p)) > norm(v) * 0.05 {
                return None;
            }
            // Tilt away from the trim plane on both sides. A cut
            // through a symmetry axis can pass through the pole of
            // another chart and miss an entire occluder.
            for k in [-0.27, 0.27] {
                // Only retry unresolved sections. A successfully resolved
                // ray with exterior material vetoes the cut immediately.
                let hits = [1., 0.95, 1.05, 0.9, 1.1].into_iter().find_map(|scale_k| {
                    self.section(s.point, add(dir, scale(s.tangent, k * scale_k)))
                        .ok()
                })?;
                if hits
                    .iter()
                    .any(|h| h.distance.abs() < 8. * self.source_threshold())
                    || hits.partition_point(|h| h.distance < 0.) % 2 != 1
                {
                    return None;
                }
            }
        }
        Some(())
    }
}
