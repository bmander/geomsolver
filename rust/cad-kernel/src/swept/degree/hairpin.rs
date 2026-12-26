//! A crossing that turns back on itself.
//!
//! Beside a pinch the sheet of an edge bends sharply, and its crossing with
//! another sheet can run out along the bend, turn within less than a micron
//! and come back beside where it was. A trace steps a micron at the least and
//! stops short of the turn, from either side. The way round is as smooth as
//! any other to a step that is small against it.
use super::gaps::loose_pairs;
use super::*;
use SeamKind::Crossing;

/// The most stations between two loose ends.
const MOST: usize = 400;
/// The first step and the longest one, of the tool's size.
const STEPS: [f64; 2] = [1e-5, 1e-2];

impl Envelope<'_> {
    /// Carry every loose crossing on to a loose end of the same two sheets.
    pub(super) fn hairpins(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network) -> Network {
        let pairs = loose_pairs(paths, &net);
        let crossings = |u: &EndUse| paths[u.arc][0].kind == Crossing;
        let pairs = pairs.into_values().map(|p| p.into_iter().filter(crossings).collect::<Vec<_>>());
        for tips in pairs.collect::<Vec<_>>() {
            for (k, &u) in tips.iter().enumerate() {
                let open = |v: &EndUse| v.end() != u.end() && net.is_open(*v);
                let others = tips[k + 1..].iter().copied().filter(open).collect::<Vec<_>>();
                if !net.is_open(u) || others.is_empty() {
                    continue;
                }
                let Some((way, mut v)) = self.round_to(paths, u, &others) else { continue };
                if end_seam(paths, v).sides[0].generator != end_seam(paths, u).sides[0].generator {
                    v = v.other();
                }
                net.join(paths, u, v, &way);
            }
        }
        net
    }

    /// The way on from the end `u` to the first of `others` it comes to, and
    /// which that is.
    fn round_to(&self, paths: &[Vec<Seam>], u: EndUse, others: &[EndUse]) -> Option<(Vec<Seam>, EndUse)> {
        let least = 64. * self.source_threshold();
        let [first, longest] = STEPS.map(|s| (s * self.size).max(least));
        let mut s = end_seam(paths, u);
        let dir = if u.last { 1. } else { -1. };
        let mut step = first;
        let mut way = vec![];
        let near = 1e-3 * (self.span[1] - self.span[0]);
        let same = |a: &Seam, b: &Seam| {
            let mut sides = a.sides.iter().zip(b.sides);
            sides.all(|(a, b)| a.generator == b.generator && lag(a.args[2], b.args[2]).abs() < near)
        };
        while way.len() < MOST {
            match self.advance(s, dir * step) {
                Ok(Some(q)) => {
                    for &v in others {
                        let mut to = end_seam(paths, v);
                        if to.sides[0].generator != q.sides[0].generator {
                            to = end_seam(paths, v.other());
                        }
                        let d = sub(q.point, s.point);
                        let f = dot(sub(to.point, s.point), d) / dot(d, d);
                        let off = norm(sub(to.point, add(s.point, scale(d, f))));
                        if (0. ..=1.).contains(&f) && off < 0.1 * step && same(&q, &to) {
                            return (!way.is_empty()).then_some((way, v));
                        }
                    }
                    way.push(q);
                    s = q;
                    step = (1.5 * step).min(longest);
                }
                _ if step > least => step *= 0.5,
                _ => return None,
            }
        }
        None
    }
}
