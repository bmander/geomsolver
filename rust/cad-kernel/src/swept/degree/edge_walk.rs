//! A crossing with the sheet of an edge that moves nearly along itself.
//!
//! Beside a pinch the sheet turns half round within a few microns, and a
//! section across the crossing says nothing further off than that. But the
//! edge itself goes through the other sheet at an angle all the while, so the
//! place on it where it does is a smooth function of the time.
use super::*;
use Generator::Edge;
use SeamKind::Crossing;

/// The least part of an edge's way that goes through the other sheet.
const THROUGH: f64 = 1e-3;
/// How little across itself an edge moves where its sheet turns too fast for
/// a section, of its speed.
const ALONG: f64 = 0.02;
/// The first time looked at off a corner and the last, of the motion's.
const TIMES: [f64; 2] = [1e-7, 2e-2];

impl Envelope<'_> {
    /// Where the edge `i` goes through a sheet at `t`, near `u` on the one and
    /// near `over` on the other.
    fn edge_through(&self, i: usize, mut u: f64, t: f64, mut over: Hit) -> Option<[Hit; 2]> {
        let e = self.tool.edge(self.edges[i]);
        let EdgeCurve::Curve(c) = &e.curve else { return None };
        let m = self.pose(t)?;
        for _ in 0..16 {
            u = solve::unwrap_edge(e, u);
            if !(e.t[0]..=e.t[1]).contains(&u) {
                return None;
            }
            let (p, d) = c.d1(u);
            let (x, d) = (m.point(p), m.vector(d));
            over = self.lift(over, x, over.normal)?;
            let off = sub(over.point, x);
            if norm(off) < self.tol {
                return Some([self.rim_witness(i, u, t, m, p)?, over]);
            }
            let through = dot(d, over.normal);
            if through.abs() < THROUGH * norm(d) {
                return None;
            }
            u += dot(off, over.normal) / through;
        }
        None
    }

    fn moves_along(&self, i: usize, u: f64, t: f64) -> bool {
        let EdgeCurve::Curve(c) = &self.tool.edge(self.edges[i]).curve else { return false };
        let Some(m) = self.pose(t) else { return false };
        let (p, d) = c.d1(u);
        let w = Twist::body(m).velocity(p);
        norm(cross(d, w)) < ALONG * norm(d) * norm(w)
    }

    fn edge_crossing(&self, k: usize, [own, over]: [Hit; 2]) -> Option<Seam> {
        let sides = if k == 0 { [own, over] } else { [over, own] };
        let tangent = normalised(cross(sides[0].normal, sides[1].normal))?;
        Some(Seam { kind: Crossing, sides, point: own.point, tangent })
    }

    /// The first station of a crossing off the corner `p`, less than `reach`
    /// from it, that nothing covers.
    pub(super) fn leave_by_edge(&self, sides: [Hit; 2], p: V, reach: f64) -> Option<Seam> {
        let span = self.span[1] - self.span[0];
        for (k, sign) in [(0, 1.), (0, -1.), (1, 1.), (1, -1.)] {
            let (own, mut over) = (sides[k], sides[1 - k]);
            let Edge(i) = own.generator else { continue };
            let [from, _, t] = own.args;
            if !self.moves_along(i, from, t) {
                continue;
            }
            let (mut u, mut h) = (from, TIMES[0] * span);
            while h < TIMES[1] * span {
                if let Some([a, b]) = self.edge_through(i, u, self.held(t + sign * h), over) {
                    let far = norm(sub(a.point, p));
                    if far > reach {
                        break;
                    }
                    let s = self.edge_crossing(k, [a, b])?;
                    if far > 0.02 * reach && matches!(self.visible_crossing(s, s.tangent, None), Ok(Some(_))) {
                        return Some(s);
                    }
                    (u, over) = (a.args[0], b);
                }
                h *= 1.5;
            }
        }
        None
    }

    /// The crossing from one corner to another by the time of its edge.
    pub(super) fn arc_by_edge(&self, left: [Hit; 2], right: [Hit; 2], reach: f64) -> Option<Vec<Seam>> {
        const DEPTH: usize = 9;
        let [start, end] = [left, right].map(|s| scale(add(s[0].point, s[1].point), 0.5));
        let length = norm(sub(end, start));
        if length > reach || length < self.shortest_arc() {
            return None;
        }
        let k = (0..2).find(|&k| matches!(left[k].generator, Edge(_)))?;
        let Edge(i) = left[k].generator else { return None };
        let between = |a: &Seam, b: &Seam| {
            let mid = |j: usize| scale(add(a.sides[j].args, b.sides[j].args), 0.5);
            let far = &b.sides[1 - k];
            let near = Hit { args: mid(1 - k), normal: normalised(add(a.sides[1 - k].normal, far.normal))?, ..a.sides[1 - k] };
            let [u, _, t] = mid(k);
            let s = self.edge_crossing(k, self.edge_through(i, u, t, near)?)?;
            self.clear_above(&s).then_some(s)
        };
        let straight = |a: &Seam, b: &Seam| a.sides.iter().zip(b.sides).all(|(a, b)| dot(a.normal, b.normal) > 0.99);
        let corner = |point, sides| Seam { kind: Crossing, point, sides, tangent: [0.; 3] };
        let mut path = vec![corner(start, left), corner(end, right)];
        for depth in 0..DEPTH {
            let mut next = vec![path[0]];
            for w in path.windows(2) {
                if depth < 2 || !straight(&w[0], &w[1]) {
                    next.push(between(&w[0], &w[1])?);
                }
                next.push(w[1]);
            }
            path = next;
            if depth > 0 && path.windows(2).all(|w| straight(&w[0], &w[1])) {
                order::direct(&mut path)?;
                return Some(path);
            }
        }
        None
    }
}
