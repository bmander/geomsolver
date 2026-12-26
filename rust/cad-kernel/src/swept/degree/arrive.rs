//! Whether two trims run into a junction, asked beside the junction itself.
//!
//! Where a contact nearly turns back on itself its direction changes over a
//! length far below the step of a trace, and what the last stations say of
//! the direction is worth nothing. The trims are followed in by halves, each
//! station solved for, and compared where they arrive.
use super::*;
use network::end_seam;

/// How often what is left of the way is halved, and how often it has to be.
const HALVES: usize = 6;
const ENOUGH: usize = 3;

impl Envelope<'_> {
    /// The last station that could be solved for on the way from `s` to a
    /// junction at `point`, where its two sheets are at `to`.
    fn nearer(&self, mut s: Seam, to: [Hit; 2], point: V) -> Option<Seam> {
        let half = |a: f64, b: f64| 0.5 * (a + b);
        for k in 0..HALVES {
            let delta = sub(point, s.point);
            let mid = add(s.point, scale(delta, 0.5));
            let next = match s.sides.map(|h| h.generator) {
                [Generator::Edge(i), Generator::Face(j)] if s.kind == SeamKind::Tangent => {
                    let [u, _, t]: V = std::array::from_fn(|k| half(s.sides[0].args[k], to[0].args[k]));
                    let at = |through| self.restrict_or_time(i, [u, t], j, through);
                    at(None).or_else(|| at(Some(mid)))
                }
                [a, _] if s.kind == SeamKind::Cap => {
                    let cap = s.sides[usize::from(matches!(a, Generator::Face(_)))];
                    let found = self.cap_station(cap, mid).ok().flatten();
                    found.map(|q| if q.sides[0].generator == a { q } else { Seam { sides: [q.sides[1], q.sides[0]], ..q } })
                }
                _ if s.kind == SeamKind::Boundary => self.untrimmed_boundary(s.sides, mid).ok().flatten(),
                [a, b] if s.kind == SeamKind::Crossing && a != b => {
                    let axis = scale(s.tangent, dot(cross(s.sides[0].normal, s.sides[1].normal), s.tangent).signum());
                    self.untrimmed_crossing(s.sides, mid, axis)
                }
                _ => None,
            };
            let on = next.filter(|q| {
                norm(sub(q.point, mid)) <= 0.35 * norm(delta)
                    && (0..2).all(|k| {
                        let [a, b, c] = [s.sides[k], to[k], q.sides[k]].map(|h| h.args[2]);
                        q.sides[k].generator == s.sides[k].generator
                            && (c - half(a, b)).abs() <= 0.35 * (b - a).abs() + 1e-9 * (self.span[1] - self.span[0])
                    })
            });
            let Some(mut q) = on else {
                return (k >= ENOUGH).then_some(s);
            };
            // Its direction is the way it goes on.
            let on = dot(q.tangent, sub(point, q.point));
            q.tangent = scale(q.tangent, on.signum());
            s = q;
        }
        Some(s)
    }

    /// Whether the sheets of `s`, turned well away from those of a junction,
    /// come round to them on the way there.
    pub(super) fn settles(&self, s: Seam, to: [Hit; 2], point: V) -> bool {
        self.nearer(s, to, point)
            .is_some_and(|q| q.sides.iter().zip(to).all(|(a, b)| dot(a.normal, b.normal) >= 0.8))
    }

    fn restrict_or_time(&self, i: usize, [u, t]: [f64; 2], j: usize, through: Option<V>) -> Option<Seam> {
        self.coedge_contact(i, u, t, j, None, through).ok().flatten()
    }

    /// Whether the junction lies ahead of the end `u` of its trim.
    fn ahead(&self, paths: &[Vec<Seam>], u: EndUse, to: [Hit; 2], point: V) -> bool {
        let path = &paths[u.arc];
        let tip = end_seam(paths, u);
        let mut last = path[if u.last { path.len() - 2 } else { 1 }];
        if last.sides[0].generator != tip.sides[0].generator {
            last.sides.swap(0, 1);
        }
        let per = self.size / (self.span[1] - self.span[0]);
        match tip.kind {
            // A contact and a corner's path are regular in their own time and place.
            SeamKind::Tangent | SeamKind::Boundary => {
                let place = |h: Hit| [h.args[0], h.args[2] * per];
                let [a, b, c] = [last.sides[0], tip.sides[0], to[0]].map(place);
                (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1]) > 0.
            }
            _ => dot(sub(tip.point, last.point), sub(point, tip.point)) > 0.,
        }
    }

    /// Whether the ends `a` and `b` both run on into `joint`, a junction of
    /// the two, and meet there head on.
    pub(super) fn arrive(&self, paths: &[Vec<Seam>], [a, b]: [EndUse; 2], joint: &Junction) -> bool {
        let &[p, q] = joint.sectors.as_slice() else { return false };
        let ways = [(a, [p, q]), (b, [q, p])].map(|(u, to)| {
            if !self.ahead(paths, u, to, joint.point) {
                return None;
            }
            self.nearer(end_seam(paths, u), to, joint.point)
        });
        matches!(ways, [Some(x), Some(y)] if dot(x.tangent, y.tangent) < -0.98)
    }
}
