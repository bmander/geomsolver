//! An arc that steps over a corner of its own.
//!
//! Where a face's sheet crosses itself, the loop it makes is covered, and an
//! arc between that sheet and another goes round it: in along one visit and
//! out along the other, through one point twice. A loop smaller than a step
//! of the trace is stepped over. The arc then runs on from the one visit to
//! the other with nothing between them, and the sheet's crossing with itself
//! ends on the third sheet at a corner no other arc comes to.
//!
//! The path of a vertex between the sheets of two of its edges steps over two
//! corners the same way. Where its velocity comes by a face's normal cone for
//! a moment, that face's contact goes over the vertex from one of the edges to
//! another and back again. The path is between two other edges there.
//!
//! So does the crossing of two sheets that a notch of a third stands through:
//! where a contact goes over from one edge of the notch to the other, the
//! sheets of both are cut there, and what the crossing has between is covered.
//! And so does the trim between two smooth parts of a face, where the notch is
//! cut in both.
use super::*;
use resolve::split_at;
use SeamKind::{Boundary, Crossing, Smooth, Tangent};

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

/// A corner on an arc that goes by it, short of that one arc about it.
struct Passed {
    fan: Vec<EndUse>,
    arc: usize,
    /// The corner lies after this station.
    after: usize,
    /// The arc there.
    seam: Seam,
    /// Which way along a trim leaves the corner outside the third sheet,
    /// or on the face where that is an edge the face's contact ends at.
    /// The path of a vertex has no such side.
    before: Option<bool>,
    joint: Junction,
}

impl Envelope<'_> {
    /// Part every path of a vertex, and every trim between two sheets, that goes
    /// by two corners, and leave out what it has between them.
    pub(in crate::swept::degree) fn skipped_turns(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network, reach: f64) -> Network {
        let mut arcs = std::collections::BTreeMap::<_, Vec<Passed>>::new();
        for p in self.loose_fans(paths, &net, reach, |fan| self.passes(paths, fan, reach)) {
            arcs.entry(p.arc).or_default().push(p);
        }
        let mut both = vec![];
        for (arc, mut on) in arcs {
            let along = |p: &Passed| {
                let [a, b] = [0, 1].map(|k| paths[arc][p.after + k]);
                match p.before {
                    None => lag(p.seam.sides[0].args[2], a.sides[0].args[2]).abs(),
                    Some(_) => dot(sub(p.seam.point, a.point), sub(b.point, a.point)),
                }
            };
            on.sort_by(|p, q| p.after.cmp(&q.after).then(along(p).total_cmp(&along(q))));
            let step = |p: &Passed| on.iter().filter(|q| q.after == p.after).count();
            let two = on.windows(2).enumerate().filter(|(_, w)| match [w[0].before, w[1].before] {
                [None, None] => w[0].after == w[1].after && step(&w[0]) == 2,
                ways => ways == [Some(true), Some(false)],
            });
            let two = two.map(|x| x.0).collect::<Vec<_>>();
            let mut on = on.into_iter().map(Some).collect::<Vec<_>>();
            // The last of an arc first: parting it moves what is after.
            for k in two.into_iter().rev() {
                both.extend(on[k].take().zip(on[k + 1].take()));
            }
        }
        for (p, q) in both {
            if p.fan.iter().any(|u| q.fan.iter().any(|v| u.end() == v.end())) {
                continue;
            }
            let (old, before) = (paths[p.arc].clone(), net.clone());
            let [first, second] = split_at(paths, &mut net, p.arc, p.after, p.seam);
            // (what is left of the stations between them goes too)
            paths[second.arc].splice(..=q.after - p.after, [q.seam]);
            let mut vertices = net.vertices.clone();
            for (x, end) in [(&p, first), (&q, second)] {
                let wanted = x.joint.sectors[0].generator;
                let end = if end_seam(paths, end).sides[1].generator == wanted { end } else { end.other() };
                vertices.push((x.joint.clone(), x.fan.iter().copied().chain([end]).collect()));
            }
            match Network::assemble(paths, vertices) {
                Ok(next) => net = next,
                Err(_) => {
                    paths.pop();
                    paths[p.arc] = old;
                    net = before;
                }
            }
        }
        net
    }

    /// The arcs of the pair that `fan` is short of one of, and that go by the
    /// corner in one step.
    fn passes(&self, paths: &[Vec<Seam>], fan: &[EndUse], reach: f64) -> Vec<Passed> {
        let seams = fan.iter().map(|&u| end_seam(paths, u)).collect::<Vec<_>>();
        let (a, b) = (seams[0], seams[seams.len() - 1]);
        let sides = [b.sides[1], a.sides[0]];
        let pair = sides.map(|h| h.generator);
        if pair[0] == pair[1] {
            return vec![];
        }
        let edges = matches!(pair, [Generator::Edge(_), Generator::Edge(_)]);
        let middle = scale(add(a.point, b.point), 0.5);
        let t = mean(sides[0].args[2], sides[1].args[2]);
        // The vertex is at the corner, and not another the two edges share.
        let there = |w: &[Seam]| {
            let own = self.pose(w[0].sides[0].args[2])?.inverse().point(w[0].point);
            Some(norm(sub(self.pose(t)?.point(own), a.point)) < reach)
        };
        let turns = |w: &[Seam]| {
            let [from, to] = [0, 1].map(|k| lag(t, w[k].sides[0].args[2]));
            from * to < 0. && there(w) == Some(true)
        };
        // A crossing goes by where the corner is over against the step, and
        // each of its sheets is at one visit there.
        let goes_by = |w: &[Seam], swap: bool| {
            let d = sub(w[1].point, w[0].point);
            let f = dot(sub(middle, w[0].point), d) / dot(d, d);
            let off = norm(sub(middle, add(w[0].point, scale(d, f))));
            let one = |k: usize| {
                let at = sides[if swap { 1 - k } else { k }].args[2];
                let [from, to] = [0, 1].map(|i| lag(at, w[i].sides[k].args[2]).abs());
                from.max(to) < 0.02 * (self.span[1] - self.span[0])
            };
            (0. ..1.).contains(&f) && off < (0.2 * norm(d)).max(reach) && one(0) && one(1)
        };
        let mut found = vec![];
        for kind in [Boundary, Crossing, Smooth] {
            if if kind == Boundary { !edges } else { fan.len() != 2 } {
                continue;
            }
            let mut joint = None;
            for (arc, p) in paths.iter().enumerate().filter(|(_, p)| p[0].kind == kind) {
                let own = p[0].sides.map(|h| h.generator);
                let swap = own == [pair[1], pair[0]];
                if own != pair && !swap {
                    continue;
                }
                for (after, w) in p.windows(2).enumerate() {
                    if !(if kind == Boundary { turns(w) } else { goes_by(w, swap) }) {
                        continue;
                    }
                    let joint = joint.get_or_insert_with(|| {
                        let own = Seam { kind, sides, point: middle, tangent: [0.; 3] };
                        let joint = self.junction(&[&seams[..], &[own]].concat(), reach)?;
                        let under = [a, b].iter().any(|s| self.leaps_under(s.point, &joint));
                        (!under).then_some(joint)
                    });
                    let Some(joint) = joint else { continue };
                    let met = [joint.sectors[fan.len()], joint.sectors[0]];
                    let sides = if swap { [met[1], met[0]] } else { met };
                    let mut seam = Seam { sides, point: joint.point, ..w[0] };
                    let mut before = None;
                    if kind != Boundary {
                        let third = joint.sectors[1].normal;
                        // The edge a contact ends at has the face's normal
                        // there. What is past it is off the face.
                        let ends = seams.iter().filter(|s| s.kind == Tangent).flat_map(|s| s.sides);
                        let own = ends.filter_map(|h| {
                            let side = sides.iter().find(|x| x.generator == h.generator)?;
                            let Generator::Face(i) = h.generator else { return None };
                            Some((i, *side))
                        });
                        let own = own.collect::<Vec<_>>();
                        let out = w.iter().map(|s| {
                            let d = sub(s.point, joint.point);
                            let Some(&(i, at)) = own.first() else {
                                return dot(d, third) > 1e-3 * norm(d);
                            };
                            let to = s.sides.iter().find(|h| h.generator == at.generator);
                            let f = (0.5 * reach / norm(d)).min(1.);
                            let round = self.tool.faces()[i].surface.periods();
                            let uv = [0, 1].map(|k| {
                                let x = to.map_or(0., |h| h.args[k] - at.args[k]);
                                at.args[k] + f * (x - round[k].map_or(0., |p| p * (x / p).round()))
                            });
                            self.domains[i].contains(self.tool, i, uv)
                        });
                        let out = out.collect::<Vec<_>>();
                        if out[0] == out[1] {
                            continue;
                        }
                        before = Some(out[0]);
                        let along = match kind {
                            Crossing => normalised(cross(sides[0].normal, sides[1].normal)),
                            _ => normalised(sub(w[1].point, w[0].point)),
                        };
                        let along = along.unwrap_or(w[0].tangent);
                        let back = dot(along, w[0].tangent) < 0.;
                        seam.tangent = if back { scale(along, -1.) } else { along };
                    }
                    found.push(Passed { fan: fan.to_vec(), arc, after, seam, before, joint: joint.clone() });
                }
            }
        }
        found
    }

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
