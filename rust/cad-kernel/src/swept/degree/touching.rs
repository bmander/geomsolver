//! Where a sheet touches itself, and its crossing with itself has four arms.
//!
//! About a fixed point every point of the tool keeps its distance, and stays
//! on a sphere. Where an edge or a face comes nearest to the fixed point, or
//! farthest from it, its sheet is tangent to that sphere all along the way of
//! that point. Where the way crosses itself, two visits of one sheet touch.
//! Each is bent across its own way alone, so neither is over the other all
//! round: they cross along two curves through the point, the one of the same
//! points of the tool at two instants, the other of points as far to either
//! side. A trace along any one of the four arms stops at the point, for there
//! is no direction there that is the crossing's.
use super::*;

/// A point where two visits of a sheet touch and cross.
pub(in crate::swept::degree) struct Touching {
    /// The two visits there.
    sides: [Hit; 2],
    /// A station a little way out along each arm, in order round the normal,
    /// and which of the visits is the outer one from it to the next.
    arms: [(Seam, usize); 4],
    /// The normal there.
    normal: V,
}

/// How far out the stations are, of the tool's size.
const OUT: f64 = 2e-3;
/// And how much of that, where one of the visits goes over from an edge to a
/// face before, and the crossing to another pair of sheets.
const NEARER: [f64; 3] = [1., 1. / 4., 1. / 16.];

impl Touching {
    /// The way out along each arm.
    fn ways(&self) -> [V; 4] {
        let at = self.sides[0].point;
        self.arms.map(|(s, _)| normalised(sub(s.point, at)).unwrap_or(s.tangent))
    }
}

/// Which of the arms a way out is along, `within` that cosine of it. Two of
/// them can be close by one another.
fn along(ways: &[V; 4], way: V, within: f64) -> Option<usize> {
    let k = (0..4).max_by(|&i, &j| dot(ways[i], way).total_cmp(&dot(ways[j], way)))?;
    (dot(ways[k], way) > within).then_some(k)
}

impl Envelope<'_> {
    /// The touching point a crossing of a sheet with itself stops at within
    /// `reach`.
    pub(in crate::swept::degree) fn touching(&self, tip: &Seam, reach: f64) -> Option<Touching> {
        let [a, b] = tip.sides;
        let moves = matches!(a.generator, Generator::Edge(_) | Generator::Face(_));
        let apart = lag(a.args[2], b.args[2]).abs() / (self.span[1] - self.span[0]);
        if tip.kind != SeamKind::Crossing || a.generator != b.generator || !moves || apart < 1e-3 {
            return None;
        }
        // Their normals run together there.
        if dot(a.normal, b.normal) < 0.999 {
            return None;
        }
        let n = normalised(add(a.normal, b.normal))?;
        let (x, y) = across(n);
        // Both visits over a point of the plane through the tip, and how the
        // height of the one over the other grows.
        let read = |p: V| -> Option<([Hit; 2], [f64; 2])> {
            let [Some(a), Some(b)] = tip.sides.map(|h| self.lift(h, p, n)) else { return None };
            let rate = |h: Hit, e: V| -dot(h.normal, e) / dot(h.normal, n);
            Some(([a, b], [x, y].map(|e| rate(a, e) - rate(b, e))))
        };
        let step = 1e-4 * self.size;
        let mut at = tip.point;
        let mut found = None;
        for _ in 0..12 {
            let (sides, g) = read(at)?;
            // How that rate changes, across the point both ways.
            let along = |e: V| -> Option<[f64; 2]> {
                let [p, q] = [1., -1.].map(|s| read(add(at, scale(e, s * step))));
                let (p, q) = (p?.1, q?.1);
                Some([0, 1].map(|k| (p[k] - q[k]) / (2. * step)))
            };
            let ([xx, xy], [yx, yy]) = (along(x)?, along(y)?);
            let cross = 0.5 * (xy + yx);
            let det = xx * yy - cross * cross;
            let most = xx.abs().max(yy.abs()).max(cross.abs());
            // Over it on two sides and under it on the other two.
            if !(det < -1e-6 * most * most) {
                return None;
            }
            let move_ = [(-g[0] * yy + g[1] * cross) / det, (-g[1] * xx + g[0] * cross) / det];
            let far = move_[0].hypot(move_[1]);
            if far < 1e-7 * self.size {
                found = Some((sides, [xx, cross, yy]));
                break;
            }
            at = add(at, add(scale(x, move_[0]), scale(y, move_[1])));
            if norm(sub(at, tip.point)) > reach {
                return None;
            }
        }
        let (sides, [xx, xy, yy]) = found?;
        // They touch, and do not pass one over the other.
        if norm(sub(sides[0].point, sides[1].point)) > self.tol * 64. {
            return None;
        }
        // The four ways on which neither is over the other to second order:
        // from the middle of a quarter where the one is most over the other
        // they are as far to either side.
        let turn = 0.5 * (2. * xy).atan2(xx - yy);
        let mean = 0.5 * (xx + yy);
        let half = (0.25 * (xx - yy) * (xx - yy) + xy * xy).sqrt();
        let open = 0.5 * (-mean / half).acos();
        let ways = [
            turn - open,
            turn + open,
            turn + std::f64::consts::PI - open,
            turn + std::f64::consts::PI + open,
        ];
        let point = scale(add(sides[0].point, sides[1].point), 0.5);
        let arms = ways.iter().enumerate().map(|(k, w)| {
            let way = add(scale(x, w.cos()), scale(y, w.sin()));
            // About `turn` the height of the first over the second is most.
            let arm = NEARER.into_iter().find_map(|f| self.arm(sides, point, n, way, f))?;
            Some((arm, k % 2))
        });
        let arms = arms.collect::<Option<Vec<_>>>()?.try_into().ok()?;
        Some(Touching { sides: sides.map(|h| Hit { point, ..h }), arms, normal: n })
    }

    /// The station of an arm along `way` at `part` of `OUT`, its tangent
    /// outward.
    fn arm(&self, sides: [Hit; 2], point: V, n: V, way: V, part: f64) -> Option<Seam> {
        let p = add(point, scale(way, part * OUT * self.size));
        let [Some(a), Some(b)] = sides.map(|h| self.lift(h, p, n)) else { return None };
        let p = scale(add(a.point, b.point), 0.5);
        let axis = scale(way, dot(cross(a.normal, b.normal), way).signum());
        let s = self.untrimmed_crossing([a, b], p, axis)?;
        let ahead = dot(s.tangent, way);
        (ahead.abs() > 0.9).then_some(Seam { tangent: scale(s.tangent, ahead.signum()), ..s })
    }

    /// The arms of the touching points that traces stop at which none of the
    /// known stations is on, by a station of each that is seen and the sign
    /// that its own tangent has on the way out.
    pub(in crate::swept::degree) fn arms_beyond(
        &self,
        tips: &[Seam],
        known: &[Seam],
    ) -> Vec<(Seam, f64)> {
        let near = 10. * OUT * self.size;
        let mut out: Vec<(Seam, f64)> = vec![];
        for tip in tips {
            let Some(at) = self.touching(tip, near) else { continue };
            let point = at.sides[0].point;
            let ways = at.ways();
            for (k, way) in ways.into_iter().enumerate() {
                let on = |s: &Seam| {
                    let d = sub(s.point, point);
                    let far = norm(d);
                    let far_enough = far > 0.1 * OUT * self.size && far < near;
                    far_enough && along(&ways, scale(d, 1. / far), 0.95) == Some(k)
                };
                if known.iter().chain(out.iter().map(|o| &o.0)).any(on) {
                    continue;
                }
                let stations = NEARER.into_iter().filter_map(|f| self.arm(at.sides, point, at.normal, way, f));
                let seen = |s: Seam| self.intersect(s.sides, s.point).ok().flatten();
                if let Some(s) = stations.filter_map(seen).next() {
                    out.push((s, dot(s.tangent, way).signum()));
                }
            }
        }
        out
    }

    /// Join the four arms that end about each touching point at it.
    pub(in crate::swept::degree) fn close_touching(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        net: &mut Network,
        reach: f64,
    ) {
        for u in net.open_ends() {
            if !net.is_open(u) {
                continue;
            }
            let Some(at) = self.touching(&end_seam(paths, u), reach) else { continue };
            let point = at.sides[0].point;
            let open = net.open_uses();
            let span = self.span[1] - self.span[0];
            // The end on each arm, turned so that the visit before it round
            // the point is on its first side.
            let ways = at.ways();
            let fan = at.arms.iter().enumerate().map(|(k, (_, over))| {
                let sides = if *over == 0 { [at.sides[1], at.sides[0]] } else { at.sides };
                let on = |u: &EndUse| {
                    let s = end_seam(paths, *u);
                    let same = |(h, q): (&Hit, &Hit)| {
                        h.generator == q.generator && lag(h.args[2], q.args[2]).abs() < 0.02 * span
                    };
                    s.kind == SeamKind::Crossing
                        && norm(sub(s.point, point)) < reach
                        && s.sides.iter().zip(&sides).all(same)
                        && along(&ways, scale(outward(s, *u), -1.), 0.9) == Some(k)
                };
                let mut on = open.iter().copied().filter(on);
                // (a second copy of an arm leaves it unsure which it is)
                let far = |u: &EndUse| {
                    norm(sub(end_seam(paths, EndUse { last: !u.last, ..*u }).point, point))
                };
                let first = on.next()?;
                Some((on.fold(first, |a, b| if far(&b) > far(&a) { b } else { a }), sides))
            });
            let Some(fan) = fan.collect::<Option<Vec<_>>>() else { continue };
            let tails = fan.iter().map(|&(u, sides)| {
                let ends = if u.side == 0 { sides } else { [sides[1], sides[0]] };
                Some((
                    EndUse { side: 0, ..u },
                    self.run_to(paths, u, point, |s| {
                        [0, 1].map(|k| Hit { normal: s.sides[k].normal, ..ends[k] })
                    })?,
                ))
            });
            let Some(tails) = tails.collect::<Option<Vec<_>>>() else { continue };
            let sectors = fan.iter().map(|f| f.1[0]).collect();
            let corner =
                Junction { point, sectors, gap: norm(sub(at.sides[0].point, at.sides[1].point)) };
            net.graft(paths, [(corner, fan.iter().map(|f| f.0).collect())], [], tails);
        }
    }
}
