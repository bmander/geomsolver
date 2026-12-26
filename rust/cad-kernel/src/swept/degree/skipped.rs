//! An arc that steps over a corner of its own.
//!
//! Where a face's sheet crosses itself, the loop it makes is covered, and an
//! arc between that sheet and another goes round it: in along one visit and
//! out along the other, through one point twice. A loop smaller than a step
//! of the trace is stepped over. The arc then runs on from the one visit to
//! the other with nothing between them, and the sheet's crossing with itself
//! ends on the third sheet at a corner no other arc comes to.
use super::*;
use resolve::split_at;
use SeamKind::Crossing;

struct Skipped {
    /// The loose end, turned so that the arc comes in on its second visit.
    end: EndUse,
    arc: usize,
    /// The side of the arc the crossing's sheet is on.
    side: usize,
    /// The corner lies after this station.
    after: usize,
    joint: Junction,
}

impl Envelope<'_> {
    /// Part every arc that steps over a corner some loose crossing of a face
    /// with itself ends at.
    pub(in crate::swept::degree) fn skipped_corners(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network, reach: f64) -> Network {
        for u in net.open_ends() {
            let s = end_seam(paths, u);
            let [Generator::Face(i), Generator::Face(j)] = s.sides.map(|h| h.generator) else { continue };
            if s.kind != Crossing || i != j {
                continue;
            }
            let mut found = [u, u.other()].into_iter().flat_map(|u| self.steps_over(paths, u, reach)).collect::<Vec<_>>();
            let (Some(at), true) = (found.pop(), found.is_empty()) else { continue };
            let (old, before) = (paths[at.arc].clone(), net.clone());
            let [a, b, c] = at.joint.sectors[..] else { continue };
            // The corner as either half has it.
            let station = |visit: Hit, by: &Seam| {
                let mut sides = [visit, c];
                if at.side == 1 {
                    sides.swap(0, 1);
                }
                let along = normalised(cross(sides[0].normal, sides[1].normal)).unwrap_or(by.tangent);
                let tangent = if dot(along, by.tangent) < 0. { scale(along, -1.) } else { along };
                Seam { kind: Crossing, sides, point: at.joint.point, tangent }
            };
            let ends = [station(b, &old[at.after]), station(a, &old[at.after + 1])];
            let [first, second] = split_at(paths, &mut net, at.arc, at.after, ends[0]);
            paths[second.arc][0] = ends[1];
            let turned = |u: EndUse, side: usize| if side == 1 { u.other() } else { u };
            let fan = vec![at.end, turned(first, at.side), turned(second, 1 - at.side)];
            let mut vertices = net.vertices.clone();
            vertices.push((at.joint, fan));
            match Network::assemble(paths, vertices) {
                Ok(next) => net = next,
                Err(_) => {
                    paths.pop();
                    paths[at.arc] = old;
                    net = before;
                }
            }
        }
        net
    }

    /// The arcs that go over from the second visit of the loose end `u` to
    /// its first in one step beside it.
    fn steps_over(&self, paths: &[Vec<Seam>], u: EndUse, reach: f64) -> Vec<Skipped> {
        let s = end_seam(paths, u);
        let [a, b] = s.sides;
        let out = scale(s.tangent, if u.last { 1. } else { -1. });
        let nearer = |h: Hit, x: Hit, y: Hit| lag(h.args[2], x.args[2]).abs() < lag(h.args[2], y.args[2]).abs();
        let mut found = vec![];
        for (arc, path) in paths.iter().enumerate().filter(|p| p.0 != u.arc && p.1[0].kind == Crossing) {
            for side in 0..2 {
                if path[0].sides[side].generator != a.generator {
                    continue;
                }
                for (after, w) in path.windows(2).enumerate() {
                    let d = sub(w[1].point, w[0].point);
                    let f = (dot(sub(s.point, w[0].point), d) / dot(d, d)).clamp(0., 1.);
                    let off = norm(sub(s.point, add(w[0].point, scale(d, f))));
                    if off > (0.2 * norm(d)).max(reach) || !nearer(w[0].sides[side], b, a) || !nearer(w[1].sides[side], a, b) {
                        continue;
                    }
                    let (x, y) = (w[0].sides[1 - side], w[1].sides[1 - side]);
                    if x.generator != y.generator {
                        continue;
                    }
                    let mut args = [0, 1].map(|k| x.args[k] + f * (y.args[k] - x.args[k])).to_vec();
                    args.push(x.args[2] + f * lag(y.args[2], x.args[2]));
                    let c = Hit { args: [args[0], args[1], args[2]], ..x };
                    let fan = [s, Seam { sides: [b, c], ..s }, Seam { sides: [c, a], ..s }];
                    let Some(joint) = self.junction(&fan, 8. * reach) else { continue };
                    let [p, q, r] = joint.sectors[..] else { continue };
                    // The same visits, and still two.
                    let apart = 0.25 * lag(a.args[2], b.args[2]).abs();
                    if lag(p.args[2], a.args[2]).abs() > apart || lag(q.args[2], b.args[2]).abs() > apart {
                        continue;
                    }
                    // Of two sheets each arc leaves the corner outside the third.
                    let leaves = |d: V, h: Hit| dot(d, h.normal) > 1e-3 * norm(d);
                    if leaves(scale(out, -1.), r) && leaves(sub(w[0].point, joint.point), p) && leaves(sub(w[1].point, joint.point), q) {
                        found.push(Skipped { end: u, arc, side, after, joint });
                    }
                }
            }
        }
        found
    }
}
