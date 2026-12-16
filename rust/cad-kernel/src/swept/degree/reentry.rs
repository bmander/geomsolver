//! At a cut on the coedge, a point of the moving edge can be
//! visited twice. The three generators are the face contact and
//! the two edge visits. Follow the double curve until its two
//! preimages coalesce on another incident face's contact.
use super::*;

impl Envelope<'_> {
    pub(super) fn edge_reentries(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let free = (0..paths.len() * 2)
            .map(|i| EndUse::at(i, 0))
            .filter(|u| net.ends[u.arc][u.last as usize].is_none())
            .collect::<Vec<_>>();
        for &tip in &free {
            let a = end_seam(paths, tip);
            if a.kind != SeamKind::Tangent || net.ends[tip.arc][tip.last as usize].is_some() {
                continue;
            }
            let mut candidates = free.iter().filter_map(|&u| {
                if net.ends[u.arc][u.last as usize].is_some() {
                    return None;
                }
                let x = end_seam(paths, u);
                if x.kind != SeamKind::Crossing || norm(sub(x.point, a.point)) > self.size * 0.03 {
                    return None;
                }
                let u = if x.sides[0].generator == a.sides[0].generator {
                    u
                } else {
                    u.other()
                };
                let x = end_seam(paths, u);
                if x.sides.map(|h| h.generator) != a.sides.map(|h| h.generator) {
                    return None;
                }
                let (joint, branch, end) = self.edge_return_arc(x, reach)?;
                let shift = sub(joint.point, x.point);
                let sign = if u.last { 1. } else { -1. };
                if norm(shift) > self.source_threshold()
                    && sign * dot(shift, x.tangent) < 0.98 * norm(shift)
                {
                    return None;
                }
                let b = Seam {
                    sides: [joint.sectors[2], joint.sectors[1]],
                    point: joint.point,
                    ..a
                };
                let (link, cut) = self.tangent_return(paths, tip, a, b)?;
                Some((u, joint, branch, end, link, cut))
            });
            let Some((u, joint, branch, end, link, cut)) = candidates.next() else {
                continue;
            };
            if candidates.next().is_some() {
                continue;
            }
            let mut vertices = net.vertices.clone();
            let id = paths.len();
            vertices.push((joint, vec![u, tip.other(), EndUse::at(2 * id, 0)]));
            vertices.push((end, vec![EndUse::at(2 * id + 1, 0)]));
            let mut trial = paths.clone();
            trial.push(branch);
            if tip.last {
                trial[tip.arc].extend(link)
            } else {
                trial[tip.arc].splice(0..0, link.into_iter().rev());
            }
            let Ok(next) = Network::assemble(&trial, vertices) else {
                continue;
            };
            let Ok(joined) = self.splice_returns(&mut trial, next) else {
                continue;
            };
            if joined.vertices.last().is_none_or(|(_, fan)| fan.len() != 3) {
                continue;
            }
            // The pinch split can change which piece of the opposite
            // trace contains the second rank loss. Require a bracket on
            // the actual new paths before handing off to split_contacts.
            if !trial.iter().any(|p| {
                p[0].kind == SeamKind::Tangent
                    && p[0].sides[0].generator == a.sides[0].generator
                    && self
                        .contact_crossing(&trial[tip.arc], p)
                        .is_some_and(|c| norm(sub(c[0].1.point, cut)) <= self.source_threshold())
            }) {
                continue;
            }
            *paths = trial;
            net = joined;
        }
        net
    }

    fn edge_return_arc(&self, x: Seam, reach: f64) -> Option<(Junction, Vec<Seam>, Junction)> {
        let [e, f] = x.sides;
        let Generator::Edge(i) = e.generator else {
            return None;
        };
        let t = f.args[2];
        let p = self.path.at(t).ok()?.inverse().point(f.point);
        let (u, d) = boundary::nearest(self.tool.edge(self.edges[i]), p)?;
        if d > reach {
            return None;
        }
        let h = Hit {
            generator: e.generator,
            args: [u, 0., t],
            ..f
        };
        let tangent = Seam {
            kind: SeamKind::Tangent,
            sides: [f, h],
            ..x
        };
        let returning = Seam { sides: [h, e], ..x };
        let joint = self.junction(&[x, tangent, returning], reach)?;
        let sides = [joint.sectors[2], joint.sectors[0]];
        let dir = normalised(cross(sides[0].normal, sides[1].normal))?;
        let start = Seam {
            point: joint.point,
            tangent: dir,
            sides,
            ..x
        };
        let span = self.span[1] - self.span[0];
        if (sides[0].args[2] - sides[1].args[2]).abs() < 1e-6 * span {
            return None;
        }
        let follow = |sign: f64| {
            let mut path = vec![start];
            let mut step = reach;
            let mut current = start;
            for _ in 0..256 {
                if let Ok(Some(next)) = self.advance(current, step * sign) {
                    if (next.sides[0].args[2] - next.sides[1].args[2])
                        * (sides[0].args[2] - sides[1].args[2])
                        <= 0.
                    {
                        return None;
                    }
                    path.push(next);
                    current = next;
                    step = (1.5 * step).min(4. * reach);
                } else if step > 0.001 * reach {
                    step *= 0.45
                } else {
                    break;
                }
            }
            if path.len() < 4 {
                return None;
            }
            let end = self.pinch(current, reach)?;
            let shift = sub(end.point, current.point);
            if sign * dot(shift, current.tangent) < 0.98 * norm(shift) {
                return None;
            }
            path.push(Seam {
                point: end.point,
                sides: [end.sectors[0]; 2],
                ..current
            });
            for s in &mut path {
                s.tangent = scale(s.tangent, sign)
            }
            Some((path, end))
        };
        let mut choices = [-1., 1.].into_iter().filter_map(follow);
        let (branch, end) = choices.next()?;
        choices.next().is_none().then_some((joint, branch, end))
    }

    fn tangent_return(
        &self,
        paths: &[Vec<Seam>],
        tip: EndUse,
        a: Seam,
        b: Seam,
    ) -> Option<(Vec<Seam>, V)> {
        let mut cuts = paths.iter().filter_map(|path| {
            if path[0].kind != SeamKind::Tangent
                || path[0].sides[0].generator != a.sides[0].generator
            {
                return None;
            }
            Some(self.contact_crossing(&[a, b], path)?[0].1)
        });
        let mid = cuts.next()?;
        if cuts.next().is_some() {
            return None;
        }

        let mut result = vec![];
        let sign = if tip.last { 1. } else { -1. };
        for (p, q) in [(a, mid), (mid, b)] {
            let d = sub(q.point, p.point);
            let dir = normalised(d)?;
            if dot(dir, a.tangent) * sign < 0.97 {
                return None;
            }
            let n = ((norm(d) / 0.08).ceil() as usize).clamp(4, 48);
            for k in 1..n {
                let loc = add(p.point, scale(d, k as f64 / n as f64));
                let mut s = [f64::INFINITY, self.tol * 500., self.tol * 50.]
                    .into_iter()
                    .find_map(|width| {
                        self.join_in(a.sides[0], a.sides[1], loc, width)
                            .ok()
                            .flatten()
                    })?;
                if norm(sub(loc, s.point)) > 0.03 * norm(d) || dot(dir, s.tangent).abs() < 0.98 {
                    return None;
                }
                s.tangent = scale(s.tangent, sign * dot(dir, s.tangent).signum());
                result.push(s);
            }
        }
        result.push(b);
        Some((result, mid.point))
    }
}
