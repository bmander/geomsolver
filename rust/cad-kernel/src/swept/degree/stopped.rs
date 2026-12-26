//! A smooth cut that stopped short of the corner it goes to.
//!
//! Beside a pinch two sheets of a face lie nearly on each other, and next to
//! the corner where one runs under the join of two faces the other is so
//! little below that a trace of the join stops, tenths of a millimetre off.
//! The two crossings that meet it there come to the corner nevertheless, and
//! say between them where it is: the one with the join's second face, the
//! other of the first face with itself.
use super::*;
use Generator::Face;
use SeamKind::{Crossing, Smooth};

/// How far a cut is carried, of the tool's size.
const FAR: f64 = 0.04;

struct Stopped {
    joint: Junction,
    cut: EndUse,
    rest: Vec<Seam>,
}

impl Envelope<'_> {
    pub(in crate::swept::degree) fn stopped_cuts(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network, reach: f64) -> Network {
        let open = net.open_ends();
        let kind = |u: &EndUse, kind: SeamKind| paths[u.arc][0].kind == kind;
        let crossings = open.iter().filter(|u| kind(u, Crossing)).flat_map(|&u| [u, u.other()]).collect::<Vec<_>>();
        let cuts = open.iter().filter(|u| kind(u, Smooth)).flat_map(|&u| [u, u.other()]).collect::<Vec<_>>();
        for &x in &crossings {
            for &y in &crossings {
                let free = |net: &Network, u: EndUse| net.is_open(u);
                if x.arc == y.arc || !free(&net, x) || !free(&net, y) {
                    continue;
                }
                let Some((joint, on)) = self.crossed_join(paths, [x, y], reach) else { continue };
                let mut found = cuts
                    .iter()
                    .filter(|&&u| free(&net, u))
                    .filter_map(|&u| self.carried_cut(paths, u, on).map(|rest| Stopped { joint: joint.clone(), cut: u, rest }))
                    .collect::<Vec<_>>();
                let (Some(at), true) = (found.pop(), found.is_empty()) else { continue };
                let old = paths[at.cut.arc].clone();
                network::extend_path(paths, at.cut, at.rest);
                let mut vertices = net.vertices.clone();
                vertices.push((at.joint, vec![at.cut, x, y]));
                match Network::assemble(paths, vertices) {
                    Ok(next) => net = next,
                    Err(_) => paths[at.cut.arc] = old,
                }
            }
        }
        net
    }

    /// The corner on a smooth join that a crossing of its second face with
    /// the first, and one of the first with itself, both end at, and the
    /// join's station there.
    fn crossed_join(&self, paths: &[Vec<Seam>], [x, y]: [EndUse; 2], reach: f64) -> Option<(Junction, Seam)> {
        let [x, y] = [x, y].map(|u| end_seam(paths, u));
        let ([Face(j), Face(i)], [Face(k), Face(l)]) = (x.sides.map(|h| h.generator), y.sides.map(|h| h.generator)) else {
            return None;
        };
        if i == j || k != i || l != i || norm(sub(x.point, y.point)) > reach {
            return None;
        }
        // The same two visits, the one on the join.
        let apart = 0.25 * lag(x.sides[0].args[2], x.sides[1].args[2]).abs();
        let same = |a: Hit, b: Hit| lag(a.args[2], b.args[2]).abs() < apart;
        if !same(x.sides[1], y.sides[0]) || !same(x.sides[0], y.sides[1]) {
            return None;
        }
        let on = Seam { kind: Smooth, sides: [y.sides[1], x.sides[0]], ..x };
        let joint = self.junction(&[on, x, y], reach)?;
        let sides = [joint.sectors[0], joint.sectors[1]];
        let on = Seam { sides, point: joint.point, ..on };
        Some((joint, on))
    }

    /// The stations of a cut from its end to `to`.
    fn carried_cut(&self, paths: &[Vec<Seam>], u: EndUse, to: Seam) -> Option<Vec<Seam>> {
        let from = end_seam(paths, u);
        let [Face(i), Face(j)] = from.sides.map(|h| h.generator) else { return None };
        let far = norm(sub(to.point, from.point));
        if from.sides.map(|h| h.generator) != to.sides.map(|h| h.generator) || far > FAR * self.size {
            return None;
        }
        let ((id, a), (other, b)) = (self.transition_edge(from)?, self.transition_edge(to)?);
        if id != other {
            return None;
        }
        let [s, t] = [from, to].map(|s| s.sides[0].args[2]);
        let n = ((far / (0.001 * self.size)).ceil() as usize).clamp(4, 64);
        let mut way = outward(from, u);
        let (mut last, mut rest) = (from, vec![]);
        for k in 1..n {
            let left = (n - k + 1) as f64;
            let through = add(last.point, scale(sub(to.point, last.point), 1. / left));
            let f = k as f64 / n as f64;
            let q = self.restrict_contact(id.index(), a + f * (b - a), self.held(s + f * lag(t, s)), i, Some(j), through).ok()??;
            let d = sub(q.point, last.point);
            // One stretch, going on as it does, with nothing over it.
            if dot(d, way) < 0.9 * norm(d) || norm(d) > 3. * far / n as f64 || !self.uppermost(&q) {
                return None;
            }
            way = normalised(d)?;
            last = Seam { kind: Smooth, tangent: way, ..q };
            rest.push(last);
        }
        let d = sub(to.point, last.point);
        (dot(d, way) > 0.9 * norm(d)).then_some(())?;
        // The way the path runs, and not the way it was carried.
        if !u.last {
            for q in &mut rest {
                q.tangent = scale(q.tangent, -1.);
            }
        }
        Some(rest)
    }
}
