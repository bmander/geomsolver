//! Pair incident seam ends by source and time, then follow each
//! sector to the next coedge. A distance query supplies candidates
//! only. Each sewn corner needs a full-rank simultaneous solution.
use super::*;
use std::collections::VecDeque;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EndUse {
    pub arc: usize,
    pub last: bool,
    pub side: usize,
}
impl EndUse {
    fn end(self) -> usize {
        self.arc * 2 + self.last as usize
    }
    fn at(end: usize, side: usize) -> Self {
        Self {
            arc: end / 2,
            last: end % 2 == 1,
            side,
        }
    }
    fn opposite(self) -> Self {
        Self {
            last: !self.last,
            ..self
        }
    }
    fn other(self) -> Self {
        Self {
            side: 1 - self.side,
            ..self
        }
    }
}

/// Directed uses depart from their recorded end along the indicated
/// side of an arc. Each arc has exactly two uses in the network.
#[derive(Clone, Debug)]
pub struct Wire {
    pub generator: Generator,
    pub closed: bool,
    pub uses: Vec<EndUse>,
}

#[derive(Clone, Debug)]
pub struct Network {
    /// A junction and its incident arc ends in sector order.
    pub vertices: Vec<(Junction, Vec<EndUse>)>,
    /// Each seam's vertex at its first and last station, if resolved.
    pub ends: Vec<[Option<usize>; 2]>,
    pub wires: Vec<Wire>,
}

pub(in crate::swept::degree) fn end_seam(paths: &[Vec<Seam>], u: EndUse) -> Seam {
    let arc = &paths[u.arc];
    let mut s = arc[if u.last { arc.len() - 1 } else { 0 }];
    if u.side == 1 {
        s.sides.swap(0, 1)
    }
    s
}

/// The way out of an arc at one of its ends.
fn outward(s: Seam, u: EndUse) -> V {
    scale(s.tangent, if u.last { 1. } else { -1. })
}

/// Run a loose end of an arc on through `part`, which starts beside it.
fn extend_path(paths: &mut [Vec<Seam>], z: EndUse, mut part: Vec<Seam>) {
    if dot(end_seam(paths, z).tangent, part[0].tangent) < 0. {
        for q in &mut part {
            q.tangent = scale(q.tangent, -1.);
        }
    }
    if z.side == 1 {
        for q in &mut part {
            q.sides.swap(0, 1);
        }
    }
    if z.last {
        paths[z.arc].append(&mut part);
    } else {
        paths[z.arc].splice(0..0, part.into_iter().rev());
    }
}

/// Proximity is not transitive. Find candidate neighbours of each
/// individual station and never weld a chain by transitive closure.
fn neighbours(paths: &[Vec<Seam>], reach: f64) -> Vec<Vec<usize>> {
    let n = 2 * paths.len();
    let point = |id| end_seam(paths, EndUse::at(id, 0)).point;
    let mut by_x = (0..n).collect::<Vec<_>>();
    by_x.sort_by(|&a, &b| point(a)[0].total_cmp(&point(b)[0]));
    let mut near = vec![Vec::new(); n];
    for (i, &a) in by_x.iter().enumerate() {
        let p = point(a);
        for &b in &by_x[i + 1..] {
            let q = point(b);
            if q[0] - p[0] > reach {
                break;
            }
            if norm(sub(p, q)) <= reach {
                near[a].push(b);
                near[b].push(a);
            }
        }
    }
    for (a, near) in near.iter_mut().enumerate() {
        let far = |&b: &usize| norm(sub(point(a), point(b)));
        near.sort_by(|b, c| far(b).total_cmp(&far(c)).then(b.cmp(c)));
    }
    near
}

struct FanSearch<'a, 'b> {
    env: &'a Envelope<'b>,
    paths: &'a [Vec<Seam>],
    reach: f64,
    /// Whether two visits are told apart by `parted`, and not by their instants.
    slow: bool,
    budget: usize,
    found: Vec<(f64, Junction, Vec<EndUse>)>,
}

/// What a parameter solved for is known to, of its range.
const SOLVED: f64 = 1e-7;

/// The length of an arc below which it can be only what a start has left near
/// a corner, of the reach of the ends of arcs.
pub(super) const SCRAP: f64 = 0.02;

pub(super) fn length(path: &[Seam]) -> f64 {
    path.windows(2).map(|w| norm(sub(w[1].point, w[0].point))).sum()
}

/// Whether an arc comes back to where it began, and can have both its ends at
/// one corner. One shorter than the ends reach for corners has both near each
/// of the two corners it joins.
fn is_loop(path: &[Seam]) -> bool {
    norm(sub(path[path.len() - 1].point, path[0].point)) < 0.5 * length(path)
}

impl FanSearch<'_, '_> {
    fn apart(&self, a: &Hit, b: &Hit) -> f64 {
        let part = lag(a.args[2], b.args[2]).abs() / (self.env.span[1] - self.env.span[0]);
        if self.slow { part.min(self.env.parted(a, b)) } else { part }
    }

    /// The fans that begin with an end, the smaller ones first: among many
    /// ends the large ones are most of what there is to try.
    fn search(&mut self, end: EndUse, choices: &[usize]) {
        let mut next = VecDeque::from([vec![end]]);
        while let Some(fan) = next.pop_front() {
            if self.budget == 0 {
                return;
            }
            self.budget -= 1;
            self.close(&fan);
            next.extend(self.longer(&fan, choices));
        }
    }

    /// The corner of a fan, where it is one.
    fn close(&mut self, fan: &[EndUse]) {
        let last = end_seam(self.paths, *fan.last().unwrap()).sides[1];
        let first = end_seam(self.paths, fan[0]).sides[0];
        let contact_break = fan.len() == 2 && {
            let [a, b] = [fan[0], fan[1]].map(|u| end_seam(self.paths, u));
            a.kind == b.kind
                && matches!(a.kind, SeamKind::Cap | SeamKind::Tangent)
                && fan[0].arc != fan[1].arc
        };
        let bend = fan.len() == 2 && fan[0].arc != fan[1].arc && {
            let [a, b] = [fan[0], fan[1]].map(|u| end_seam(self.paths, u));
            Envelope::can_bend(&a, &b)
        };
        if (fan.len() >= 3 || contact_break || bend) && last.generator == first.generator {
            let seams = fan
                .iter()
                .map(|&u| end_seam(self.paths, u))
                .collect::<Vec<_>>();
            let joint = match bend {
                true => self.env.bend([&seams[0], &seams[1]], self.reach),
                false => self.env.junction(&seams, self.reach),
            };
            if let Some(j) = joint {
                if contact_break
                    && fan.iter().zip(&seams).any(|(u, s)| {
                        let delta = sub(j.point, s.point);
                        let sign = if u.last { 1. } else { -1. };
                        sign * dot(delta, s.tangent) < 0.98 * norm(delta)
                    })
                {
                    return;
                }
                let mut score: f64 = 0.;
                let u_last: Vec<bool> = fan.iter().map(|u| u.last).collect();
                // A corner of a kept surface is known, however its sheets turn.
                let kept = j.sectors.iter().any(|h| matches!(h.generator, Generator::Slid(_)))
                    || self.env.known.iter().any(|x| x.0 == j.point);
                for (i, s) in seams.iter().enumerate() {
                    let a = j.sectors[i];
                    let b = j.sectors[(i + 1) % seams.len()];
                    let d = norm(sub(j.point, s.point));
                    if !kept && self.env.on_shared_vertex([a, b]) && !self.env.leads(*s, u_last[i], [a, b], j.point) {
                        return;
                    }
                    // Avoid silently switching to a different visit
                    // of a returning branch on the same generator.
                    for (q, h) in s.sides.iter().zip([a, b]) {
                        let dt = self.apart(&h, q);
                        if dt > 0.01
                            || (dot(q.normal, h.normal) < 0.8
                                && !(kept && self.env.runs_along(*q))
                                && !self.env.approaches(*s, [a, b], j.point)
                                && !self.env.settles(*s, [a, b], j.point))
                        {
                            return;
                        }
                        score = score.max(d + dt * self.env.size);
                    }
                }
                self.found.push((score, j, fan.to_vec()));
            }
        }
    }

    /// A fan with one more of the ends near.
    fn longer(&self, fan: &[EndUse], choices: &[usize]) -> Vec<Vec<EndUse>> {
        let mut out = vec![];
        if fan.len() >= 8 {
            return out;
        }
        let last = end_seam(self.paths, fan[fan.len() - 1]).sides[1];
        for &e in choices {
            if e <= fan[0].end() || fan.iter().any(|u| u.end() == e) {
                continue;
            }
            if fan.iter().any(|u| u.arc == e / 2) && !is_loop(&self.paths[e / 2]) {
                continue;
            }
            for side in 0..2 {
                let u = EndUse::at(e, side);
                let other = end_seam(self.paths, u).sides[0];
                // The arc back to a corner has its other side on the left there.
                let back = fan.iter().any(|v| v.arc == e / 2 && v.side == side);
                if !back && last.generator == other.generator && self.apart(&last, &other) <= 0.02 {
                    out.push([fan, &[u]].concat());
                }
            }
        }
        out
    }
}

impl Envelope<'_> {
    /// Whether an edge all but goes the way it runs there. Where it does its
    /// sheet has any normal across that, and turns through all of them beside
    /// it. Asked only at a corner that is known.
    fn runs_along(&self, h: Hit) -> bool {
        let Generator::Edge(i) = h.generator else { return false };
        let EdgeCurve::Curve(c) = &self.tool.edge(self.edges[i]).curve else { return false };
        let Some(m) = self.pose(h.args[2]) else { return false };
        let (p, d) = c.d1(h.args[0]);
        let (d, v) = (m.vector(d), m.velocity(p));
        norm(cross(d, v)) < 0.05 * norm(d) * norm(v)
    }

    /// Whether a corner is away from where a trim stops, and under the tool
    /// there.
    pub(super) fn leaps_under(&self, end: V, corner: &Junction) -> bool {
        /// What a finished sheet is told to be covered from.
        const DEEP: f64 = 1e-3;
        norm(sub(end, corner.point)) > DEEP && self.held_under(corner.point, &corner.sectors, DEEP)
    }

    /// Whether two sheets are at one instant, to what it is solved for.
    pub(super) fn at_once(&self, [a, b]: [Hit; 2]) -> bool {
        lag(a.args[2], b.args[2]).abs() < SOLVED * (self.span[1] - self.span[0])
    }

    /// Whether two edges are at a vertex they share, at one instant. They meet
    /// all along the way of it, whether or not they cross anywhere near. Each
    /// curve holds the vertex only to the source's uncertainty.
    pub(super) fn on_shared_vertex(&self, [a, b]: [Hit; 2]) -> bool {
        let (Generator::Edge(i), Generator::Edge(j)) = (a.generator, b.generator) else { return false };
        let reach = self.source_threshold();
        let at = |h: &Hit, i: usize| {
            let e = self.tool.edge(self.edges[i]);
            [0, 1].map(|k| {
                let near = match &e.curve {
                    EdgeCurve::Curve(c) => norm(sub(c.point(h.args[0]), c.point(e.t[k]))) <= reach,
                    _ => false,
                };
                let on = near || (e.t[k] - h.args[0]).abs() < SOLVED * (e.t[1] - e.t[0]).abs();
                on.then_some(e.v[k])
            })
        };
        i != j
            && self.at_once([a, b])
            && at(&a, i).iter().flatten().any(|v| at(&b, j).contains(&Some(*v)))
    }

    /// Whether a crossing goes on from its end to a place, and is not only
    /// near it.
    fn leads(&self, s: Seam, last: bool, target: [Hit; 2], point: V) -> bool {
        let delta = sub(point, s.point);
        let ahead = dot(delta, s.tangent) * if last { 1. } else { -1. };
        s.kind != SeamKind::Crossing
            || norm(delta) < 1e-6
            || ahead.abs() > 0.98 * norm(delta)
            || self.approaches(s, target, point)
            || self.undivided(s, point)
    }

    /// Whether the two sheets of a crossing are one, as far as the source is
    /// known, from it to a place it goes by. Where they are tangent to one
    /// another their crossing has two branches through the place, and it is
    /// parted there into two that turn away from one another by any height e
    /// one sheet is off by, as far off as the root of e.
    fn undivided(&self, s: Seam, point: V) -> bool {
        const PARTS: usize = 8;
        let n = s.sides[0].normal;
        (1..PARTS).all(|k| {
            let x = add(s.point, scale(sub(point, s.point), k as f64 / PARTS as f64));
            let [a, b] = s.sides.map(|h| self.lift(h, x, n));
            matches!((a, b), (Some(a), Some(b)) if dot(sub(a.point, b.point), n).abs() <= self.source_threshold())
        })
    }

    // Near a rank loss an edge sheet can turn through a large
    // angle in a very short intersection arc. Check the branch
    // through intermediate exposed crossings in both charts before
    // accepting the normal change. Any failure leaves the end free.
    fn approaches(&self, s: Seam, target: [Hit; 2], point: V) -> bool {
        if s.kind != SeamKind::Crossing {
            return false;
        }
        self.retries
            .approach(s, target, point, || self.walk_approach(s, target, point))
    }
    fn walk_approach(&self, mut s: Seam, target: [Hit; 2], point: V) -> bool {
        let agrees = |a: [Hit; 2], b: [Hit; 2]| {
            a.iter().zip(b).all(|(q, h)| {
                dot(q.normal, h.normal) >= 0.8
                    && lag(q.args[2], h.args[2]).abs() <= 0.01 * (self.span[1] - self.span[0])
            })
        };
        // The sheet turns as the root of how far off the place is, so the
        // steps go on for as long as there is anything between the two.
        const NEAREST: f64 = 1e-12;
        while norm(sub(point, s.point)) > NEAREST * self.size {
            let delta = sub(point, s.point);
            let mid = add(s.point, scale(delta, 0.5));
            let Ok(Some(next)) = self.intersect(s.sides, mid) else {
                return false;
            };
            if norm(sub(next.point, mid)) > 0.2 * norm(delta) || !agrees(s.sides, next.sides) {
                return false;
            }
            if agrees(next.sides, target) {
                return true;
            }
            s = next;
        }
        false
    }

    /// Assemble analytic trim paths. Incomplete walks stay open and
    /// are never closed by a straight segment or a coordinate weld.
    pub fn sew(&self, paths: &[Vec<Seam>], reach: f64) -> Result<Network, KernelError> {
        self.sew_with_returns(paths, reach, reach)
    }

    /// What each of the ends `loose` can be sewn to, and how well. Each end
    /// searches by itself. Gathered in the order of the ends.
    fn regular_fans(
        &self,
        paths: &[Vec<Seam>],
        near: &[Vec<usize>],
        reach: f64,
        loose: impl Fn(usize) -> bool + Sync,
    ) -> Vec<(f64, Junction, Vec<EndUse>)> {
        let fans = crate::util::par::indices(near.len(), |i| {
            if !loose(i) {
                return vec![];
            }
            let end = EndUse::at(i, 0);
            let s = end_seam(paths, end);
            // What else ends near can be the arc's own beginning. Then the
            // pinch is what the arc runs on to, and not only near it.
            let on = |j: &Junction| {
                let delta = sub(j.point, s.point);
                let ahead = dot(delta, s.tangent) * if end.last { 1. } else { -1. };
                near[i].is_empty() || ahead > 0.9 * norm(delta)
            };
            let on_knot = || self.pinch_on_knot(s, reach).filter(|_| near[i].is_empty());
            let pinch = self.pinch(s, reach).or_else(on_knot).filter(on);
            let pinch = pinch.map(|j| (norm(sub(s.point, j.point)), j, vec![end]));
            if near[i].is_empty() {
                return pinch.into_iter().collect();
            }
            let mut search = FanSearch {
                env: self,
                paths,
                reach,
                slow: false,
                // Keep highly coincident or duplicate starts from causing
                // factorial work. An unproved corner simply stays open.
                budget: 256,
                found: pinch.into_iter().collect(),
            };
            search.search(end, &near[i]);
            search.found
        });
        fans.into_iter().flatten().collect()
    }

    /// The loose ends of a network sewn as `sew` does, and no other touched.
    pub(super) fn sew_loose(
        &self,
        paths: &[Vec<Seam>],
        net: Network,
        reach: f64,
    ) -> Result<Network, KernelError> {
        let loose = |i: usize| net.ends[i / 2][i % 2].is_none();
        let mut near = neighbours(paths, reach);
        for (i, v) in near.iter_mut().enumerate() {
            v.retain(|&j| loose(i) && loose(j));
        }
        let mut found = self.regular_fans(paths, &near, reach, loose);
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut ends = net.ends;
        let mut vertices = net.vertices;
        for (_, junction, fan) in found {
            if fan.iter().all(|u| ends[u.arc][u.last as usize].is_none()) {
                for a in &fan {
                    ends[a.arc][a.last as usize] = Some(vertices.len());
                }
                vertices.push((junction, fan));
            }
        }
        Network::assemble(paths, vertices)
    }

    /// Permit a separate search radius for the limiting event of a
    /// crossing and an incident tangent arc. The residual tolerance
    /// is independent of both search radii.
    pub fn sew_with_returns(
        &self,
        paths: &[Vec<Seam>],
        reach: f64,
        return_reach: f64,
    ) -> Result<Network, KernelError> {
        if !(reach > 0. && reach.is_finite() && return_reach > 0. && return_reach.is_finite())
            || paths.iter().any(|p| {
                p.len() < 2
                    || p.iter()
                        .any(|s| s.sides.map(|h| h.generator) != p[0].sides.map(|h| h.generator))
            })
        {
            return Err(KernelError::failed(
                "need regular, consistently labelled trim arcs and positive junction reach",
            ));
        }
        let mut found = Vec::new();
        // Cut a regular closed contact at a single material station.
        // Both uses return to that station in their own source domain.
        for (i, p) in paths.iter().enumerate() {
            let s = p[0];
            let kept = s.sides.iter().any(|h| matches!(h.generator, Generator::Slid(_)));
            if s.point == p.last().unwrap().point && (kept || self.circuit_end(p) == Some(p.len() - 1)) {
                let gap = norm(sub(s.sides[0].point, s.sides[1].point));
                let j = Junction {
                    point: s.point,
                    sectors: s.sides.to_vec(),
                    gap,
                };
                found.push((0., j, vec![EndUse::at(2 * i, 0), EndUse::at(2 * i + 1, 1)]));
            }
        }
        found.extend(self.regular_fans(paths, &neighbours(paths, reach), reach, |_| true));
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut vertices = Vec::new();
        let mut ends = vec![[None; 2]; paths.len()];
        for (_, junction, fan) in found {
            if fan.iter().any(|u| ends[u.arc][u.last as usize].is_some()) {
                continue;
            }
            for a in &fan {
                ends[a.arc][a.last as usize] = Some(vertices.len());
            }
            vertices.push((junction, fan));
        }
        // Near a fold the visibility test can stop well past the
        // singularity on one trace and just short on the other. Search
        // for a two-sector return only after regular corners. Require
        // opposite directions and the same two inverse visits.
        // Give local matches priority. A tangent can overshoot by
        // an extra step. In that case only cut back an existing arc,
        // never extend the crossing by more than the local radius.
        for cut_back in [false, true] {
            let radius = if cut_back {
                2. * return_reach
            } else {
                return_reach
            };
            for (i, candidates) in neighbours(paths, radius).iter().enumerate() {
                if ends[i / 2][i % 2].is_some() {
                    continue;
                }
                let a = EndUse::at(i, 0);
                let s = end_seam(paths, a);
                if s.kind != SeamKind::Crossing {
                    continue;
                }
                for &j in candidates {
                    if j / 2 == i / 2 || ends[j / 2][j % 2].is_some() {
                        continue;
                    }
                    let mut b = EndUse::at(j, 0);
                    let mut q = end_seam(paths, b);
                    if q.kind != SeamKind::Tangent
                        && !(q.kind == SeamKind::Cap
                            && matches!(s.sides.map(|h|h.generator),
                                [Generator::Face(i),Generator::Start(j) | Generator::End(j)]
                                | [Generator::Start(j) | Generator::End(j),Generator::Face(i)] if i==j))
                        && !(q.kind == SeamKind::Boundary
                            && matches!(s.sides.map(|h|h.generator),[Generator::Edge(i),Generator::Edge(j)] if i!=j))
                        && !(matches!(q.kind, SeamKind::Crossing | SeamKind::Smooth)
                            && matches!(s.sides.map(|h|h.generator),[Generator::Face(i),Generator::Face(j)] if i!=j))
                    {
                        continue;
                    }
                    if q.sides[0].generator == s.sides[0].generator {
                        b = b.other();
                        q = end_seam(paths, b);
                    }
                    let dir = if a.last == b.last { 1. } else { -1. };
                    let opposed = dir * dot(s.tangent, q.tangent) <= -0.98;
                    if cut_back && !opposed
                        || (0..2).any(|k| {
                            s.sides[k].generator != q.sides[1 - k].generator
                                || lag(s.sides[k].args[2], q.sides[1 - k].args[2]).abs()
                                    > (self.span[1] - self.span[0]) * 0.01
                        })
                    {
                        continue;
                    }
                    if cut_back
                        && (q.kind != SeamKind::Tangent
                            || norm(sub(s.point, q.point)) <= return_reach)
                    {
                        continue;
                    }
                    let Some(joint) = self.junction(&[s, q], radius) else {
                        continue;
                    };
                    if cut_back {
                        let sign = if b.last { 1. } else { -1. };
                        if norm(sub(joint.point, s.point)) > reach.min(return_reach)
                            || sign * dot(sub(joint.point, q.point), q.tangent) >= 0.
                        {
                            continue;
                        }
                    }
                    let continues = |u: EndUse, tip: Seam| {
                        let sign = if u.last { 1. } else { -1. };
                        let delta = sub(joint.point, tip.point);
                        let projection = sign * dot(delta, tip.tangent);
                        if projection.abs() < 0.98 * norm(delta) {
                            return false;
                        }
                        // For an overshoot the corrected point must lie
                        // ahead of a retained station. A curved trace can
                        // turn back on itself, so the far end projected on
                        // the terminal tangent need not be behind the cut.
                        projection >= 0.
                            || paths[u.arc].iter().any(|q| {
                                // Right next to the cut the trace may bend.
                                let near = norm(sub(q.point, tip.point)) < 4. * norm(delta);
                                dot(q.tangent, tip.tangent) > if near { 0.5 } else { 0.98 }
                                    && sign * dot(sub(joint.point, q.point), q.tangent) > 0.
                                    && sign * dot(sub(joint.point, q.point), tip.tangent) > 0.
                            })
                    };
                    let straight = opposed && continues(a, s) && continues(b, q);
                    if !straight && (cut_back || !self.arrive(paths, [a, b], &joint)) {
                        continue;
                    }
                    ends[i / 2][i % 2] = Some(vertices.len());
                    ends[j / 2][j % 2] = Some(vertices.len());
                    vertices.push((joint, vec![a, b]));
                    break;
                }
            }
        }
        Network::assemble(paths, vertices)
    }
}

impl Network {
    /// The corners with none of the arcs `known`, which are in order, at them.
    pub(super) fn corners_without(&self, known: &[usize]) -> Vec<(Junction, Vec<EndUse>)> {
        let goes = |u: &EndUse| known.binary_search(&u.arc).is_ok();
        self.vertices.iter().filter(|(_, fan)| !fan.iter().any(goes)).cloned().collect()
    }

    fn is_open(&self, u: EndUse) -> bool {
        self.ends[u.arc][u.last as usize].is_none()
    }

    /// The ends no corner holds, each once.
    pub(super) fn open_ends(&self) -> Vec<EndUse> {
        let ends = self.ends.iter().flatten().enumerate();
        ends.filter(|(_, v)| v.is_none())
            .map(|(k, _)| EndUse::at(k, 0))
            .collect()
    }

    /// The ends no corner holds, each from both of its sides.
    fn open_uses(&self) -> Vec<EndUse> {
        self.open_ends()
            .into_iter()
            .flat_map(|u| [u, u.other()])
            .collect()
    }

    /// Sew `corners` in along with new `arcs`, and run each end in `tails`
    /// on to its corner. All of it is done, or nothing where the corners do
    /// not fit the network. A corner counts the new arcs from `paths.len()`.
    fn graft(
        &mut self,
        paths: &mut Vec<Vec<Seam>>,
        corners: impl IntoIterator<Item = (Junction, Vec<EndUse>)>,
        arcs: impl IntoIterator<Item = Vec<Seam>>,
        tails: impl IntoIterator<Item = (EndUse, Vec<Seam>)>,
    ) -> bool {
        let old = paths.len();
        let mut vertices = self.vertices.clone();
        vertices.extend(corners);
        paths.extend(arcs);
        let Ok(next) = Network::assemble(paths, vertices) else {
            paths.truncate(old);
            return false;
        };
        for (u, part) in tails {
            extend_path(paths, u, part);
        }
        *self = next;
        true
    }

    /// Sew `corners` in along with new `arcs`, and end every sewn arc on its
    /// corners. All of it is done, or nothing where they do not fit.
    fn graft_clipped(
        &mut self,
        paths: &mut Vec<Vec<Seam>>,
        corners: impl IntoIterator<Item = (Junction, Vec<EndUse>)>,
        arcs: impl IntoIterator<Item = Vec<Seam>>,
    ) -> bool {
        let old = paths.len();
        let mut vertices = self.vertices.clone();
        vertices.extend(corners);
        paths.extend(arcs);
        let grafted =
            Network::assemble(paths, vertices).and_then(|next| Ok((next.clipped(paths)?, next)));
        let Ok((clipped, next)) = grafted else {
            paths.truncate(old);
            return false;
        };
        (*paths, *self) = (clipped, next);
        true
    }

    /// Join the ends `u` and `v` along `arc`, which runs from the one to the
    /// other, at its middle station.
    fn join(&mut self, paths: &mut Vec<Vec<Seam>>, u: EndUse, v: EndUse, arc: &[Seam]) -> bool {
        let n = arc.len() / 2;
        let corner = (Junction::at(arc[n]), vec![u, v.other()]);
        let back = arc[n..].iter().rev().copied().collect();
        self.graft(paths, [corner], [], [(u, arc[..=n].to_vec()), (v, back)])
    }

    /// Without the arcs `remove`, which are sorted and each named once. No
    /// corner may still hold one of them.
    pub(super) fn without(
        paths: &mut Vec<Vec<Seam>>,
        mut vertices: Vec<(Junction, Vec<EndUse>)>,
        remove: &[usize],
    ) -> Result<Self, KernelError> {
        // A corner goes with the last of the arcs about it.
        vertices.retain(|(_, fan)| fan.iter().any(|u| remove.binary_search(&u.arc).is_err()));
        for u in vertices.iter_mut().flat_map(|(_, fan)| fan) {
            u.arc -= remove.partition_point(|&i| i < u.arc);
        }
        for &i in remove.iter().rev() {
            paths.remove(i);
        }
        Network::assemble(paths, vertices)
    }

    fn assemble(
        paths: &[Vec<Seam>],
        mut vertices: Vec<(Junction, Vec<EndUse>)>,
    ) -> Result<Self, KernelError> {
        vertices.iter_mut().flat_map(|v| &mut v.0.sectors).for_each(on_turn);
        let mut next = vec![[None; 2]; paths.len() * 2];
        let mut ends = vec![[None; 2]; paths.len()];
        for (id, (_, fan)) in vertices.iter().enumerate() {
            for (i, &a) in fan.iter().enumerate() {
                let b = fan[(i + 1) % fan.len()];
                next[a.end()][1 - a.side] = Some(b);
                next[b.end()][b.side] = Some(a.other());
                ends[a.arc][a.last as usize] = Some(id);
            }
        }
        let mut wires = Vec::new();
        let mut visited = vec![[false; 2]; paths.len()];
        // First start from every loose end. The remaining components
        // have degree two, so the second pass finds precisely cycles.
        for open in [true, false] {
            for (e, links) in next.iter().enumerate() {
                for (side, link) in links.iter().enumerate() {
                    if open != link.is_none() || visited[e / 2][side] {
                        continue;
                    }
                    let start = EndUse::at(e, side);
                    let mut u = start;
                    let mut uses = Vec::new();
                    let closed = loop {
                        if visited[u.arc][u.side] {
                            if u != start {
                                return Err(KernelError::failed("inconsistent trim incidence"));
                            }
                            break true;
                        }
                        visited[u.arc][u.side] = true;
                        uses.push(u);
                        let Some(v) = next[u.opposite().end()][u.side] else {
                            break false;
                        };
                        u = v;
                    };
                    wires.push(Wire {
                        generator: end_seam(paths, start).sides[0].generator,
                        uses,
                        closed,
                    })
                }
            }
        }
        // An open wire is not known to go one way: its uses are what has been
        // traced of it, and more of it can come between them.
        match orient(&mut wires, paths.len()) {
            Err(why) if wires.iter().all(|w| w.closed) => return Err(why),
            _ => {}
        }
        Ok(Network {
            vertices,
            ends,
            wires,
        })
    }
}

impl Envelope<'_> {
    /// Find a departing, exposed branch at an otherwise unpaired
    /// corner with two or more incident arcs. A and B, B and C require C and
    /// A to complete the fan. Try both a shared-time constraint (when
    /// the source entities permit it) and an independent intersection.
    pub fn departures(&self, paths: &[Vec<Seam>], net: &Network, reach: f64) -> Vec<Seam> {
        if paths.len() != net.ends.len() || paths.iter().any(|p| p.len() < 2) {
            return Vec::new();
        }
        // Each starting end is independent. Gather in the original endpoint
        // order so that worker scheduling cannot reorder the candidates.
        self.loose_fans(paths, net, reach, |uses| {
            let mut fan = uses.iter().map(|&u| end_seam(paths, u)).collect::<Vec<_>>();
            let mut starts = self.cap_switch(&fan, reach).into_iter().flatten().collect::<Vec<_>>();
            starts.extend(self.complete_fan(&mut fan, reach));
            starts
        })
    }

    /// What `read` makes of each chain of loose ends about one corner, every
    /// two neighbours of it on one sheet at one visit. A chain is met once and
    /// not again the other way round.
    pub(super) fn loose_fans<T: Send>(
        &self,
        paths: &[Vec<Seam>],
        net: &Network,
        reach: f64,
        read: impl Fn(&[EndUse]) -> Vec<T> + Sync,
    ) -> Vec<T> {
        let loose = |i: usize| net.ends[i / 2][i % 2].is_none();
        let near = neighbours(paths, reach);
        crate::util::par::indices(near.len(), |i| {
            let mut found = Vec::new();
            if !loose(i) {
                return found;
            }
            let mut budget = 128;
            // (the short chains first, as `FanSearch` does)
            let mut next = VecDeque::from([0, 1].map(|side| vec![EndUse::at(i, side)]));
            while let Some(chain) = next.pop_front() {
                if budget == 0 {
                    break;
                }
                budget -= 1;
                let last = end_seam(paths, *chain.last().unwrap()).sides[1];
                for &j in &near[i] {
                    if !loose(j) || chain.iter().any(|u| u.arc == j / 2) {
                        continue;
                    }
                    for s in 0..2 {
                        let one = EndUse::at(j, s);
                        let h = end_seam(paths, one).sides[0];
                        if last.generator != h.generator
                            || lag(last.args[2], h.args[2]).abs()
                                > 0.02 * (self.span[1] - self.span[0])
                        {
                            continue;
                        }
                        let mut uses = chain.clone();
                        uses.push(one);
                        // Reverse traversal of the same chain gives the
                        // same corner. Its smallest end need not be a tip.
                        if j > i {
                            found.extend(read(&uses));
                        }
                        if uses.len() < 7 {
                            next.push_back(uses);
                        }
                    }
                }
            }
            found
        })
        .into_iter()
        .flatten()
        .collect()
    }
    // One missing arc can complete a corner of any valence. Use
    // all incident source constraints in the same joint solve.
    fn complete_fan(&self, fan: &mut Vec<Seam>, reach: f64) -> Option<Seam> {
        let a = fan[0];
        let b = *fan.last()?;
        let [l, h] = [b.sides[1], a.sides[0]];
        let shared = match (l.generator, h.generator) {
            (Generator::Face(i), Generator::Face(j)) if i != j => SeamKind::Smooth,
            (Generator::Edge(_), Generator::Face(_)) | (Generator::Face(_), Generator::Edge(_)) => {
                SeamKind::Tangent
            }
            (Generator::Face(_), _) | (_, Generator::Face(_)) => SeamKind::Cap,
            _ => SeamKind::Boundary,
        };
        // The missing arc can be shorter than the least step. That is asked
        // last: so near the corner more shows than there is.
        let ways = [reach, 0.1 * reach].map(|step| [shared, SeamKind::Crossing].map(|kind| (step, kind)));
        for (step, kind) in ways.concat() {
            if kind == SeamKind::Cap
                && !matches!((l.generator,h.generator),
                                (Generator::Start(i)|Generator::End(i),Generator::Face(j))|
                                (Generator::Face(i),Generator::Start(j)|Generator::End(j)) if i==j)
            {
                continue;
            }
            let c = Seam {
                point: scale(add(a.point, b.point), 0.5),
                tangent: [0.; 3],
                sides: [l, h],
                kind,
            };
            fan.push(c);
            let solved = self.junction(fan, reach);
            fan.pop();
            let Some(q) = solved else {
                continue;
            };
            let sides = [q.sectors[fan.len()], q.sectors[0]];
            if let Some(start) = self.depart(sides, q.point, kind, step) {
                return Some(start);
            }
        }
        None
    }
    fn depart(&self, sides: [Hit; 2], p: V, kind: SeamKind, reach: f64) -> Option<Seam> {
        self.retries.depart(sides, p, kind, reach, || {
            self.walk_departure(sides, p, kind, reach)
        })
    }
    /// The way the sheets of two edges cross from a corner where a face's
    /// contact goes over from the one to the other at their vertex. All three
    /// have one normal there. Both sheets fall away from the face's by the
    /// square of how far they are from their contacts `a` and `b`, so they
    /// meet along two lines through the corner, and one is the vertex's path
    /// `x a + y b`. The other is `x a - y b`.
    fn parting(&self, sides: [Hit; 2], p: V) -> Option<V> {
        let [Generator::Edge(i), Generator::Edge(j)] = sides.map(|h| h.generator) else {
            return None;
        };
        let [e, f] = [i, j].map(|k| self.tool.edge(self.edges[k]));
        let t = mean(sides[0].args[2], sides[1].args[2]);
        let apart = norm(cross(sides[0].normal, sides[1].normal));
        let shared = e.v.iter().any(|v| f.v.contains(v));
        if i == j || !shared || apart > 1e-5 || lag(sides[0].args[2], sides[1].args[2]).abs() > 1e-9 {
            return None;
        }
        let of = |k: usize| self.tool.edge_uses(self.edges[k]).iter().map(|u| u.face.index());
        let face = of(i).find(|g| of(j).any(|h| h == *g))?;
        let along = |h: &Hit, k: usize| {
            let q = self.coedge_contact(k, h.args[0], t, face, None, Some(p)).ok()??;
            Some(q.tangent)
        };
        let [a, b] = [along(&sides[0], i)?, along(&sides[1], j)?];
        let m = self.path.at(t).ok()?;
        let v = m.vector(Twist::body(m).velocity(m.inverse().point(p)));
        let n = cross(a, b);
        let det = dot(n, n);
        if det < 1e-12 {
            return None;
        }
        let [x, y] = [dot(cross(v, b), n) / det, dot(cross(a, v), n) / det];
        normalised(sub(scale(a, x), scale(b, y)))
    }

    /// The edge a cap has with the face of a sheet that leaves it at `p`.
    fn beside_edge(&self, sides: [Hit; 2], p: V) -> Option<(crate::topo::EdgeId, f64)> {
        let (cap, over) = match sides.map(|h| h.generator) {
            [Generator::Start(i) | Generator::End(i), Generator::Face(j)] if i != j => (0, j),
            [Generator::Face(j), Generator::Start(i) | Generator::End(i)] if i != j => (1, j),
            _ => return None,
        };
        let (Generator::Start(i) | Generator::End(i)) = sides[cap].generator else { return None };
        let q = self.pose(sides[cap].args[2])?.inverse().point(p);
        let both = self.tool.faces()[i].loops.iter().flatten();
        let mut both = both.filter(|c| self.tool.edge_uses(c.edge).iter().any(|u| u.face.index() == over));
        both.find_map(|c| {
            let e = self.tool.edge(c.edge);
            let EdgeCurve::Curve(curve) = &e.curve else { return None };
            let (u, _) = super::boundary::nearest(e, q)?;
            (norm(sub(curve.point(u), q)) < self.source_threshold()).then_some((c.edge, u))
        })
    }

    /// A place `far` along that edge from `p`, off it on the cap as far as the
    /// sheet stands over it there. The two cross so near the edge that a step
    /// along the way they leave in is off the cap where the edge turns from it.
    fn off_edge(&self, sides: [Hit; 2], p: V, (id, u): (crate::topo::EdgeId, f64), far: f64) -> Option<V> {
        let k = usize::from(!matches!(sides[0].generator, Generator::Face(_)));
        let (sheet, cap) = (sides[k], sides[1 - k]);
        let EdgeCurve::Curve(c) = &self.tool.edge(id).curve else { return None };
        let m = self.pose(cap.args[2])?;
        let (_, d) = c.d1(u);
        let way = if dot(m.vector(d), cross(sides[0].normal, sides[1].normal)) < 0. { -1. } else { 1. };
        let u = u + way * far / norm(d);
        let span = self.tool.edge(id).t;
        if !(span[0]..=span[1]).contains(&u) {
            return None;
        }
        let (q, d) = c.d1(u);
        let (q, d) = (m.point(q), m.vector(d));
        let over = self.lift(sheet, q, sheet.normal)?;
        let across = normalised(cross(cap.normal, d))?;
        let x = add(q, scale(across, dot(sub(over.point, q), over.normal) / dot(across, over.normal)));
        (norm(sub(x, p)) < 2. * far.abs()).then_some(x)
    }

    fn walk_departure(&self, [a, b]: [Hit; 2], p: V, kind: SeamKind, reach: f64) -> Option<Seam> {
        // The regular level set on (coedge parameter, time) has
        // tangent (g_t, -g_u). Project it into space once instead
        // of repeatedly projecting the coordinate axes onto it.
        let tangent = || {
            let (edge, face) = if matches!(a.generator, Generator::Edge(_)) {
                (a, b)
            } else {
                (b, a)
            };
            let (Generator::Edge(i), Generator::Face(j)) = (edge.generator, face.generator) else {
                return None;
            };
            let t = mean(edge.args[2], face.args[2]);
            let q = self
                .coedge_contact(i, edge.args[0], t, j, None, Some(p))
                .ok()??;
            (norm(sub(q.point, p)) < reach * 0.01).then_some(q.tangent)
        };
        let part = (kind == SeamKind::Crossing).then(|| self.parting([a, b], p)).flatten();
        let dirs = if let Some(way) = part {
            vec![way]
        } else if kind == SeamKind::Crossing {
            vec![normalised(cross(a.normal, b.normal))?]
        } else if let Some(dir) = (kind == SeamKind::Tangent).then(tangent).flatten() {
            vec![dir]
        } else {
            vec![[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
        };
        let in_range = |s: &Seam| {
            let dist = norm(sub(p, s.point));
            dist > reach * 0.01 && dist < reach
        };
        let shared = (kind == SeamKind::Crossing).then(|| self.beside_edge([a, b], p)).flatten();
        for dir in dirs {
            for k in [0.5, -0.5, 0.05, -0.05] {
                let off = shared.and_then(|e| self.off_edge([a, b], p, e, k * reach));
                let x = off.unwrap_or_else(|| add(p, scale(dir, k * reach)));
                let found = match kind {
                    SeamKind::Crossing if part.is_some() || off.is_some() => {
                        // At the corner the two have one normal, or planes
                        // that meet off the cap.
                        let [Some(a), Some(b)] = [a, b].map(|h| self.lift(h, x, h.normal)) else {
                            continue;
                        };
                        self.intersect([a, b], x)
                    }
                    SeamKind::Crossing => self.intersect([a, b], x),
                    SeamKind::Cap => self.cap_contact(
                        if matches!(a.generator, Generator::Face(_)) {
                            b
                        } else {
                            a
                        },
                        x,
                    ),
                    SeamKind::Boundary => {
                        // Visibility can only discard a boundary point. Test
                        // the departure annulus before the two section solves.
                        let Ok(Some(q)) = self.untrimmed_boundary([a, b], x) else {
                            continue;
                        };
                        if !in_range(&q) {
                            continue;
                        }
                        self.visible_join(q)
                    }
                    SeamKind::Smooth => self.smooth([a, b], x),
                    SeamKind::Tangent => {
                        if matches!(a.generator, Generator::Edge(_)) {
                            self.join(a, b, x)
                        } else {
                            self.join(b, a, x)
                        }
                    }
                };
                if let Ok(Some(q)) = found {
                    if in_range(&q) {
                        return Some(q);
                    }
                }
            }
        }
        if kind == SeamKind::Crossing { self.leave_by_edge([a, b], p, reach) } else { None }
    }
}

impl Envelope<'_> {
    // Recover the third sector where only one incoming seam was traced.
    // The third generator can be buried on this side of a vertex, so
    // use the *untrimmed* degree events to propose it. Require both a
    // joint solution and a visible continuation before accepting an arc.
    pub fn reveal(&self, s: Seam, reach: f64) -> Vec<Seam> {
        use Generator::*;
        use SeamKind::*;
        let [a, b] = s.sides;
        let shared = |a: Generator, b: Generator| match (a, b) {
            (Face(i), Face(j)) if i != j => Some(Smooth),
            (Edge(_), Face(_)) | (Face(_), Edge(_)) => Some(Tangent),
            (Face(i), Start(j) | End(j)) | (Start(i) | End(i), Face(j)) if i == j => Some(Cap),
            (Start(_), Start(_))
            | (End(_), End(_))
            | (Start(_) | End(_), Edge(_))
            | (Edge(_), Start(_) | End(_))
            | (Edge(_), Edge(_))
                if a != b =>
            {
                Some(Boundary)
            }
            _ => None,
        };
        let d = unit(add(a.normal, b.normal));
        let mut candidates = Vec::<Hit>::new();
        let same = |a: Hit, b: Hit| {
            a.generator == b.generator
                && lag(a.args[2], b.args[2]).abs() <= 0.00025 * (self.span[1] - self.span[0])
        };
        for (k, dir) in [d, a.normal, b.normal].into_iter().enumerate() {
            let side = cross(dir, s.tangent);
            for (u, v) in [(0., 0.), (0.45, 0.23), (-0.45, -0.23)] {
                if k != 0 && dot(d, dir) > 0.995 {
                    continue;
                }
                let p = add(
                    s.point,
                    scale(add(scale(s.tangent, u), scale(side, v)), reach),
                );
                if let Ok(Midpoints { hits, .. }) = self.midpoints(p, dir, None) {
                    for c in hits {
                        if norm(sub(c.point, s.point)) > reach * 2.
                            || same(c, a)
                            || same(c, b)
                            || candidates.iter().any(|&h| same(c, h))
                        {
                            continue;
                        }
                        candidates.push(c)
                    }
                }
            }
        }
        for side in [a, b] {
            self.incident(side, reach * 2., |h| {
                if !same(h, a) && !same(h, b) && !candidates.iter().any(|&v| same(h, v)) {
                    candidates.push(h)
                }
            });
        }
        let mut found = Vec::new();
        for c in candidates {
            let pair = |u: Hit, v: Hit| {
                [shared(u.generator, v.generator), Some(Crossing)]
                    .into_iter()
                    .flatten()
            };
            for l in pair(b, c) {
                for r in pair(c, a) {
                    if s.kind != Crossing
                        && (l == Crossing) != (r == Crossing)
                        && !matches!((l, r), (Crossing, Boundary) | (Boundary, Crossing))
                    {
                        continue;
                    }
                    let left = Seam {
                        kind: l,
                        point: c.point,
                        sides: [b, c],
                        tangent: s.tangent,
                    };
                    let right = Seam {
                        kind: r,
                        point: c.point,
                        sides: [c, a],
                        tangent: s.tangent,
                    };
                    let Some(q) = self.junction(&[s, left, right], reach * 2.) else {
                        continue;
                    };
                    if norm(sub(q.point, s.point)) > reach {
                        continue;
                    }
                    if [a, b, c].iter().zip(&q.sectors).any(|(u, v)| {
                        lag(u.args[2], v.args[2]).abs() > 0.01 * (self.span[1] - self.span[0])
                            || dot(u.normal, v.normal) < 0.5
                    }) {
                        continue;
                    }
                    // Three sheets may meet close by under a fourth, where
                    // none of them is left to go on along.
                    if self.leaps_under(s.point, &q) {
                        continue;
                    }
                    for (i, kind) in [(1, l), (2, r)] {
                        let sides = [q.sectors[i], q.sectors[(i + 1) % 3]];
                        if let Some(q) = self.depart(sides, q.point, kind, reach) {
                            found.push(q)
                        }
                    }
                }
            }
        }
        found
    }
}

// Each component admits two global choices. This fixes relative
// orientation only, leaving the outward choice to the face builder.
fn orient(wires: &mut [Wire], n: usize) -> Result<(), KernelError> {
    let mut owner = vec![[(0, false); 2]; n];
    for (i, w) in wires.iter().enumerate() {
        for u in &w.uses {
            owner[u.arc][u.side] = (i, u.last)
        }
    }
    let mut flip = vec![None; wires.len()];
    for start in 0..wires.len() {
        if flip[start].is_some() {
            continue;
        }
        flip[start] = Some(false);
        let mut stack = vec![start];
        while let Some(i) = stack.pop() {
            for u in &wires[i].uses {
                let (j, last) = owner[u.arc][1 - u.side];
                let reverse = flip[i].unwrap() ^ (u.last == last);
                match flip[j] {
                    Some(k) if k != reverse => {
                        return Err(KernelError::failed("non-orientable trim component"))
                    }
                    None => {
                        flip[j] = Some(reverse);
                        stack.push(j)
                    }
                    _ => {}
                }
            }
        }
    }
    for (w, k) in wires.iter_mut().zip(flip) {
        if k == Some(true) {
            w.uses.reverse();
            for u in &mut w.uses {
                u.last = !u.last;
            }
        }
    }
    Ok(())
}

impl Envelope<'_> {
    // A thin sector may never win at one of the probe positions.
    // Seed it directly from source incidence before trying remote
    // intersections. These witnesses are starts, not accepted contacts.
    fn incident(&self, h: Hit, r: f64, mut push: impl FnMut(Hit)) {
        use Generator::*;
        let t = h.args[2];
        let Ok(m) = self.path.at(t) else { return };
        let p = m.inverse().point(h.point);
        let w = Twist::body(m);
        let mut push = |h: Hit| {
            if !self.lies(h.generator) {
                push(h)
            }
        };
        let mut visit = |id: crate::topo::EdgeId, u: f64| {
            let e = self.tool.edge(id);
            let EdgeCurve::Curve(c) = &e.curve else {
                return;
            };
            let (q, v) = c.d1(u);
            if let Some(mut n) = normalised(cross(v, w.velocity(q))) {
                let flow = self.edge_flow(id.index(), u, w, q);
                if let Some([left, right]) = flow {
                    if left < right {
                        n = scale(n, -1.)
                    }
                }
                push(Hit {
                    generator: Edge(id.index()),
                    normal: m.vector(n),
                    args: [u, 0., t],
                    point: m.point(q),
                    distance: 0.,
                });
            }
            for side in self.tool.edge_uses(id) {
                let i = side.face.index();
                let f = self.tool.face(side.face);
                let uv =
                    f.loops[side.lp][side.at]
                        .pcurve
                        .at(u, e, &f.surface, self.tool.vertices());
                let Some(n) = f.surface.normal(uv) else {
                    continue;
                };
                let a = Hit {
                    generator: Face(i),
                    normal: m.vector(scale(n, if f.reversed { -1. } else { 1. })),
                    args: [uv[0], uv[1], t],
                    point: m.point(f.surface.point(uv)),
                    distance: 0.,
                };
                push(a);
                for (g, time) in [(Start(i), self.span[0]), (End(i), self.span[1])] {
                    if !self.turns() && (t - time).abs() < 0.001 * (self.span[1] - self.span[0]) {
                        push(Hit {
                            generator: g,
                            args: [uv[0], uv[1], time],
                            ..a
                        });
                    }
                }
            }
        };
        match h.generator {
            Edge(i) => {
                let Some(&id) = self.edges.get(i) else { return };
                visit(id, h.args[0]);
                for v in self.tool.edge(id).v {
                    if norm(sub(p, self.tool.vertex(v).p)) > r {
                        continue;
                    }
                    for &e in &self.edges {
                        let edge = self.tool.edge(e);
                        if let Some(k) = edge.v.iter().position(|&j| j == v) {
                            visit(e, edge.t[k])
                        }
                    }
                }
            }
            Start(i) | End(i) | Face(i) => {
                let Some(f) = self.tool.faces().get(i) else {
                    return;
                };
                for c in f.loops.iter().flatten() {
                    if let Some((u, d)) = boundary::nearest(self.tool.edge(c.edge), p) {
                        if d <= r {
                            visit(c.edge, u)
                        }
                    }
                }
            }
            _ => {}
        }
    }
}

impl Network {
    /// Replace both ends of each sewn arc by their common vertices,
    /// retaining the two independent inverse images. Terminal tangents
    /// are one-sided trace estimates, including at singular vertices.
    /// Open ends remain unchanged. Pass the same paths used for sewing.
    pub fn clipped(&self, paths: &[Vec<Seam>]) -> Result<Vec<Vec<Seam>>, KernelError> {
        let bad = || KernelError::failed("incompatible paths and trim network");
        if paths.len() != self.ends.len() || paths.iter().any(|p| p.len() < 2) {
            return Err(bad());
        }
        let mut out = paths.to_vec();
        for (id, (v, fan)) in self.vertices.iter().enumerate() {
            if fan.len() != v.sectors.len() {
                return Err(bad());
            }
            for (k, u) in fan.iter().enumerate() {
                let p = out.get_mut(u.arc).ok_or_else(bad)?;
                if self.ends[u.arc][u.last as usize] != Some(id) {
                    return Err(bad());
                }
                let mut sides = [v.sectors[k], v.sectors[(k + 1) % fan.len()]];
                if u.side == 1 {
                    sides.swap(0, 1)
                }
                if sides.map(|h| h.generator) != p[0].sides.map(|h| h.generator) {
                    return Err(bad());
                }
                // Trim a small overshoot, even when one continuation
                // step spanned several closely spaced source splits.
                if !u.last {
                    p.reverse()
                }
                let sign = if u.last { 1. } else { -1. };
                let tip = *p.last().unwrap();
                while p.len() > 2 {
                    let q = p[p.len() - 2];
                    if sign * dot(sub(v.point, q.point), q.tangent) > 0. {
                        break;
                    }
                    p.pop();
                }
                // A returning cap trim has a second contact at its
                // terminal vertex. Keep the solved crossing's own
                // visit, including its time and one-sided normal.
                if k == 1
                    && fan.len() == 2
                    && tip.kind == SeamKind::Crossing
                    && paths
                        .get(fan[0].arc)
                        .is_some_and(|a| a[0].kind == SeamKind::Cap)
                    && tip.point == v.point
                    && tip.sides[0].args[2] == sides[0].args[2]
                    && sides[1].args[2] == sides[0].args[2]
                    && tip
                        .sides
                        .iter()
                        .zip(sides)
                        .all(|(local, sector)| dot(local.normal, sector.normal) > 0.999999)
                    && matches!(sides[0].generator,Generator::Start(i)|Generator::End(i)
                        if sides[1].generator==Generator::Face(i))
                    && tip
                        .sides
                        .iter()
                        .all(|h| norm(sub(h.point, v.point)) <= v.gap)
                {
                    sides = tip.sides;
                }
                // At a chart cut both arms already share the vertex and
                // exactly the same cutter lift. Preserve the second arm's
                // local face coordinates instead of jumping to the first.
                if k == 1
                    && fan.len() == 2
                    && tip.kind == SeamKind::Crossing
                    && tip.point == v.point
                    && tip.sides[u.side].args == v.sectors[1].args
                    && tip.sides[u.side].point == v.sectors[1].point
                {
                    let local = tip.sides[1 - u.side];
                    if matches!(local.generator, Generator::Face(_))
                        && norm(sub(local.point, v.point)) <= v.gap
                        && dot(local.normal, v.sectors[0].normal) > 0.999999
                        && lag(local.args[2], v.sectors[0].args[2]).abs()
                            <= 1e-8 * lag(local.args[2], v.sectors[1].args[2]).abs()
                    {
                        sides[1 - u.side] = local;
                    }
                }
                // A seam between two faces has one instant. At a point held on
                // the tool at every instant each has its own, and the sheets
                // there go from the one to the next.
                if tip.kind == SeamKind::Smooth
                    && tip.point == v.point
                    && lag(sides[0].args[2], sides[1].args[2]).abs() > 1e-9
                {
                    sides = tip.sides;
                }
                // A contact at an end pose is there at the instant of that
                // pose, also at a point where the tool stands still and
                // that both end poses have for a corner.
                if tip.kind == SeamKind::Cap {
                    let k = usize::from(matches!(sides[0].generator, Generator::Face(_)));
                    if sides[0].args[..2] == sides[1].args[..2] {
                        sides[1 - k] = Hit { generator: sides[1 - k].generator, ..sides[k] };
                    }
                }
                *p.last_mut().unwrap() = Seam {
                    sides,
                    point: v.point,
                    ..tip
                };
                if !u.last {
                    p.reverse()
                }
            }
        }
        out.iter_mut().flatten().flat_map(|s| &mut s.sides).for_each(on_turn);
        Ok(out)
    }
}

impl Envelope<'_> {
    /// Splice edge/face contacts through the rank losses of their
    /// generating edge. For a full circuit the two inverse branches
    /// must cover complementary source intervals. For an open contact
    /// the two visits must locally bracket the same rank loss.
    pub fn split_circuits(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
    ) -> Result<Network, KernelError> {
        let clipped = net.clipped(paths)?;
        for (a, &ends) in net.ends.iter().enumerate() {
            let [Some(p), Some(q)] = ends else { continue };
            if p == q || net.vertices[p].1.len() != 1 || net.vertices[q].1.len() != 1 {
                continue;
            }
            let s = clipped[a][0];
            let Generator::Edge(i) = s.sides[0].generator else {
                continue;
            };
            if s.kind != SeamKind::Crossing || s.sides[1].generator != Generator::Edge(i) {
                continue;
            }
            let Some(&id) = self.edges.get(i) else {
                continue;
            };
            let e = self.tool.edge(id);
            if !e.closed() {
                continue;
            }
            let period = e.t[1] - e.t[0];
            let [Some(x), Some(y)] = [0, 1].map(|side| winding(&clipped[a], side, period)) else {
                continue;
            };
            if x * y >= 0. || ((x - y).abs() - 1.).abs() > 1e-9 {
                continue;
            }
            let mut candidates = net.ends.iter().enumerate().filter_map(|(b, &ends)| {
                let [Some(c), Some(d)] = ends else {
                    return None;
                };
                if c != d
                    || net.vertices[c].1.len() != 2
                    || clipped[b][0].sides[0].generator != Generator::Edge(i)
                    || clipped[b][0].kind != SeamKind::Tangent
                {
                    return None;
                }
                let w = winding(&clipped[b], 0, period)?;
                if (w.abs() - 1.).abs() > 1e-9 {
                    return None;
                }
                let l = self.cut_contact(&clipped[b], net.vertices[p].0.sectors[0], period)?;
                let r = self.cut_contact(&clipped[b], net.vertices[q].0.sectors[0], period)?;
                let left = between(&clipped[b], l, r, self.tol * 50.)?;
                let right = between(&clipped[b], r, l, self.tol * 50.)?;
                // k follows the left interval from p to q. The other
                // inverse visit traverses the right interval backwards.
                let k = usize::from(x * w < 0.);
                if (winding(&left, 0, period)? - [x, y][k]).abs() > 1e-9
                    || (winding(&right, 0, period)? + [y, x][k]).abs() > 1e-9
                {
                    return None;
                }
                Some((b, c, k, left, right))
            });
            let Some((b, c, k, left, right)) = candidates.next() else {
                continue;
            };
            if candidates.next().is_some() {
                continue;
            }
            // Which visit bounds a sheet together with the left half: an
            // exposed sector has opposite normal speeds on the edge's two
            // faces, and they change over at the rank loss. The windings
            // tell the halves apart, not which of them is exposed.
            let speeds = |path: &[Seam], side: usize| {
                let s = path.iter().find(|s| norm(sub(s.point, path[0].point)) > self.tol * 50.)?;
                self.exposed_sector(i, s.sides[side])
            };
            let k = match (speeds(&left, 0), speeds(&clipped[a], k)) {
                (Some(l), Some(x)) if l * x < 0. => 1 - k,
                _ => k,
            };
            // Two edge sectors coincide only at the rank loss. Keep
            // both, with the face between the two half-circuits.
            let new = paths.len();
            for (id, last, tip) in [(p, false, left[0]), (q, true, right[0])] {
                let (j, fan) = &mut net.vertices[id];
                j.sectors = vec![j.sectors[0], j.sectors[0], tip.sides[1]];
                j.gap = j.gap.max(norm(sub(j.point, tip.sides[1].point)));
                *fan = vec![
                    EndUse {
                        arc: a,
                        last,
                        side: k,
                    },
                    EndUse {
                        arc: new,
                        last: !last,
                        side: 0,
                    },
                    EndUse {
                        arc: b,
                        last,
                        side: 1,
                    },
                ];
            }
            net.vertices[c].1.clear();
            paths[b] = left;
            paths.push(right);
        }
        net.vertices.retain(|(_, fan)| !fan.is_empty());
        let net = Network::assemble(paths, net.vertices)?;
        self.splice_returns(paths, net)
    }

    // By how much the normal speed on the one face of edge `i` is the greater.
    fn exposed_sector(&self, i: usize, h: Hit) -> Option<f64> {
        let EdgeCurve::Curve(c) = &self.tool.edge(self.edges[i]).curve else {
            return None;
        };
        let [u, _, t] = h.args;
        let m = self.path.at(t).ok()?;
        let [a, b] = self.edge_flow(i, u, Twist::body(m), c.d1(u).0)?;
        Some(a - b)
    }

    // A regular contact arc may meet one or more pinches before
    // reaching its other endpoint. Split one at a time, carrying
    // the old far-end incidence over to the second child.
    fn splice_returns(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
    ) -> Result<Network, KernelError> {
        for id in 0..net.vertices.len() {
            let (j, fan) = &net.vertices[id];
            let [end] = fan.as_slice() else { continue };
            let (a, last) = (end.arc, end.last);
            let hit = j.sectors[0];
            let Generator::Edge(i) = hit.generator else {
                continue;
            };
            if paths[a][0].kind != SeamKind::Crossing {
                continue;
            }
            let Some(&edge) = self.edges.get(i) else {
                continue;
            };
            let e = self.tool.edge(edge);
            let period = (e.t[1] - e.t[0]) * if e.closed() { 1. } else { 4. };
            let Some(w) = net.wires.iter().find(|w| w.uses.iter().any(|u| u.arc == a)) else {
                continue;
            };
            let Some(depart) = w.uses.iter().find(|u| u.arc == a && u.last == last) else {
                continue;
            };
            let mut candidates = paths.iter().enumerate().filter_map(|(b, path)| {
                let [lo, hi] = net.ends[b];
                if path[0].kind != SeamKind::Tangent
                    || path[0].sides[0].generator != hit.generator
                    || (lo == hi && lo.is_some())
                {
                    return None;
                }
                let (k, tip) = self.cut_contact(&paths[b], hit, period)?;
                let mut l = paths[b][..=k].to_vec();
                let mut r = paths[b][k + 1..].to_vec();
                if norm(sub(l.last()?.point, j.point)) < self.tol * 50. {
                    l.pop();
                }
                if norm(sub(r.first()?.point, j.point)) < self.tol * 50. {
                    r.remove(0);
                }
                // Each exposed edge sector has opposite normal speeds
                // on its incident faces. Match the limiting signs across
                // the pinch. The sign of u-u0 alone can reverse along a
                // sector if the contact turns back in the source chart.
                let sector = |h: Hit| self.exposed_sector(i, h);
                let left = sector(l.last()?.sides[0])?;
                let right = sector(r.first()?.sides[0])?;
                let p = &paths[a];
                let mut stations = p.iter();
                let near = loop {
                    let s = if last {
                        stations.next_back()?
                    } else {
                        stations.next()?
                    };
                    if norm(sub(s.point, j.point)) > self.tol * 50. {
                        break s;
                    }
                };
                let branch = [sector(near.sides[0])?, sector(near.sides[1])?];
                if branch[0] * branch[1] >= 0. {
                    return None;
                }
                let continuation = w.uses.iter().find(|u| u.arc == b).map(|u| {
                    if u.last {
                        depart.side
                    } else {
                        1 - depart.side
                    }
                });
                let zero = 1e-10 * branch[0].abs().max(branch[1].abs());
                let side = if left.abs().max(right.abs()) <= zero {
                    // Both normals can have zero speed all along a
                    // tangent. In that case use the existing cyclic
                    // order, never the sign of roundoff.
                    continuation?
                } else {
                    let side = usize::from(branch[0] * right < 0.);
                    if continuation.is_some_and(|s| s != side)
                        || !(left * right < 0.
                            && branch[side] * right > 0.
                            && branch[1 - side] * left > 0.)
                    {
                        return None;
                    }
                    side
                };
                l.push(tip);
                r.insert(0, tip);
                Some((b, side, l, r, tip.sides[1]))
            });
            let Some((b, side, l, r, face)) = candidates.next() else {
                continue;
            };
            if candidates.next().is_some() {
                continue;
            }
            let new = paths.len();
            let mut vertices = net.vertices.clone();
            if let Some(v) = net.ends[b][1] {
                let Some(u) = vertices[v].1.iter_mut().find(|u| u.arc == b && u.last) else {
                    continue;
                };
                u.arc = new;
            }
            let (j, fan) = &mut vertices[id];
            j.sectors = vec![hit, hit, face];
            j.gap = j.gap.max(norm(sub(j.point, face.point)));
            *fan = vec![
                EndUse { arc: a, last, side },
                EndUse {
                    arc: b,
                    last: true,
                    side: 0,
                },
                EndUse {
                    arc: new,
                    last: false,
                    side: 1,
                },
            ];
            let old = std::mem::replace(&mut paths[b], l);
            paths.push(r);
            if let Ok(joined) = Network::assemble(paths, vertices) {
                net = joined;
            } else {
                paths[b] = old;
                paths.pop();
            }
        }
        Ok(net)
    }

    // The pinch velocity is parallel to the edge tangent. Consequently
    // g vanishes for every incident face (pinchContact in Lean).
    // Check that the time root of the tracked branch at this exact
    // source parameter really is the pinch, not some other visit.
    fn cut_contact(&self, path: &[Seam], hit: Hit, period: f64) -> Option<(usize, Seam)> {
        let Generator::Edge(i) = hit.generator else {
            return None;
        };
        let Generator::Face(j) = path[0].sides[1].generator else {
            return None;
        };
        let [u, _, t] = hit.args;
        let id = self.edges[i];
        let e = self.tool.edge(id);
        let side = self
            .tool
            .edge_uses(id)
            .iter()
            .find(|s| s.face.index() == j)?;
        let f = self.tool.face(side.face);
        let pc = &f.loops[side.lp][side.at].pcurve;
        let [a, b] = pc.at(u, e, &f.surface, self.tool.vertices());
        let [da, db] = pc.derivative(u, e, &f.surface, self.tool.vertices());
        let (k, mut guess) = closest_visit(path, u, t, period)?;
        for _ in 0..10 {
            if !self.during(guess) {
                return None;
            }
            let m = self.path.at(guess).ok()?;
            let (_, fu, fv, w, [_, _, gt]) = self.contact(j, [a, b, guess], m)?;
            let dt = dot(cross(fu, fv), w) / gt;
            guess -= dt;
            if dt.abs() < 1e-12 {
                break;
            }
        }
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        let motion = self.path.at(t).ok()?;
        let (source, fu, fv, w, _) = self.contact(j, [a, b, t], motion)?;
        let n = cross(fu, fv);
        let precise = crate::geom::tolerance(self.size) * 0.01;
        let span = self.span[1] - self.span[0];
        if !guess.is_finite() || (guess - t).abs() > 1e-5 * span {
            return None;
        }
        let (mut x, mut time) = (u, t);
        let (mut uv, mut d) = ([a, b], [da, db]);
        if (guess - t).abs() > 1e-9 * span
            || (guess - t).abs() * norm(w) > precise
            || dot(n, w).abs() > 1e-10 * norm(n) * norm(w)
        {
            // An inconsistent source pcurve can move the contact
            // time appreciably at fixed u. At a pinch, q' is
            // parallel to velocity. Follow the null direction of
            // the edge sweep, keeping the spatial point fixed to
            // first order, and solve for contact on the pcurve.
            let (q, qu) = c.d1(u);
            let dq = Twist::body(motion).velocity(q);
            let rate = -dot(qu, dq) / dot(qu, qu);
            if self.allowed(id) == 0.
                || norm(sub(source, q)) > self.threshold(id)
                || norm(add(dq, scale(qu, rate))) > 1e-9 * norm(dq)
            {
                return None;
            }
            for _ in 0..10 {
                let m = self.path.at(time).ok()?;
                let (_, fu, fv, w, [ga, gb, gt]) = self.contact(j, [uv[0], uv[1], time], m)?;
                let delta = dot(cross(fu, fv), w) / (gt + rate * (ga * d[0] + gb * d[1]));
                time -= delta;
                x = u + rate * (time - t);
                if !(e.t[0]..=e.t[1]).contains(&x)
                    || !self.during(time)
                    || (time - t).abs() > 1e-5 * span
                {
                    return None;
                }
                uv = pc.at(x, e, &f.surface, self.tool.vertices());
                d = pc.derivative(x, e, &f.surface, self.tool.vertices());
                if delta.abs() < 1e-13 {
                    break;
                }
            }
        }
        let m = self.path.at(time).ok()?;
        let [a, b] = uv;
        let [da, db] = d;
        let (p, fu, fv, w, [ga, gb, gt]) = self.contact(j, [a, b, time], m)?;
        let n = cross(fu, fv);
        let (q, qu) = c.d1(x);
        // Only the discrepancy already present on the source may
        // carry over to this inherited face/edge incidence.
        if dot(n, w).abs() > 1e-10 * norm(n) * norm(w)
            || norm(sub(m.point(p), hit.point)) > self.threshold(id)
            || (time != t
                && (norm(sub(m.point(q), hit.point)) > precise
                    || norm(sub(p, q)) > self.threshold(id)))
        {
            return None;
        }
        let normal = scale(unit(m.vector(n)), if f.reversed { -1. } else { 1. });
        let mut tangent = normalised(m.vector(sub(
            scale(qu, gt),
            scale(Twist::body(m).velocity(q), ga * da + gb * db),
        )))?;
        if dot(tangent, path[k].tangent) < 0. {
            tangent = scale(tangent, -1.)
        }
        let face = Hit {
            generator: Generator::Face(j),
            args: [a, b, time],
            normal,
            point: m.point(p),
            distance: 0.,
        };
        Some((
            k,
            Seam {
                kind: SeamKind::Tangent,
                sides: [hit, face],
                point: hit.point,
                tangent,
            },
        ))
    }
}

fn closest_visit(path: &[Seam], u: f64, t: f64, period: f64) -> Option<(usize, f64)> {
    // The edge parameter can turn back even on a regular contour.
    // Identify the visit in (u,t) before solving at fixed u.
    path.windows(2)
        .enumerate()
        .filter_map(|(k, pair)| {
            let start = pair[0].sides[0].args[0];
            let du = |v: f64| {
                let h = (v - start) / period;
                h - h.round()
            };
            let alpha = du(u) / du(pair[1].sides[0].args[0]);
            let [t0, t1] = [pair[0], pair[1]].map(|s| s.sides[0].args[2]);
            (0.0..=1.)
                .contains(&alpha)
                .then_some((k, t0 + alpha * (t1 - t0)))
        })
        .min_by(|a, b| (a.1 - t).abs().total_cmp(&(b.1 - t).abs()))
}

#[test]
fn contact_visits_on_a_returning_contour() {
    let samples = [(0.94, 0.), (0.06, 0.4), (0.94, 1.)].map(|(u, time)| {
        let side = Hit {
            generator: Generator::Edge(0),
            args: [u, 0., time],
            point: [0.; 3],
            normal: [0.; 3],
            distance: 0.,
        };
        Seam {
            kind: SeamKind::Tangent,
            point: side.point,
            tangent: [0.; 3],
            sides: [side; 2],
        }
    });
    for (index, t) in [(0, 0.2), (1, 0.7)] {
        let (k, estimate) = closest_visit(&samples, 0., t, 1.).unwrap();
        assert_eq!(k, index);
        assert!((estimate - t).abs() < 1e-12);
    }
    assert!(closest_visit(&samples, 0.5, 0., 1.).is_none());
}

fn winding(path: &[Seam], side: usize, period: f64) -> Option<f64> {
    let mut w = 0.;
    for p in path.windows(2) {
        let d = (p[1].sides[side].args[0] - p[0].sides[side].args[0]) / period;
        let h = d - d.round();
        if !h.is_finite() || h.abs() > 0.25 || w * h < 0. {
            return None;
        }
        w += h;
    }
    Some(w)
}

fn between(
    path: &[Seam],
    (i, a): (usize, Seam),
    (j, b): (usize, Seam),
    tol: f64,
) -> Option<Vec<Seam>> {
    if i == j {
        return None;
    }
    let mut out = vec![a];
    let n = path.len() - 1;
    for k in i + 1..=if j > i { j } else { j + n } {
        let s = path[k % n];
        if norm(sub(s.point, a.point)).min(norm(sub(s.point, b.point))) > tol {
            out.push(s)
        }
    }
    out.push(b);
    (out.len() >= 3).then_some(out)
}

#[path = "cut.rs"]
mod cut;
#[path = "cap_switch.rs"]
mod cap_switch;
#[path = "circle.rs"]
mod circle;
#[path = "continuation.rs"]
mod continuation;
#[path = "crease.rs"]
mod crease;
#[path = "occlusion.rs"]
mod occlusion;
#[path = "reentry.rs"]
mod reentry;
#[path = "resolve.rs"]
mod resolve;
#[path = "bend.rs"]
mod bend;
#[path = "skipped.rs"]
mod skipped;
#[path = "stopped.rs"]
mod stopped;

#[path = "plane_fold.rs"]
mod plane_fold;

#[path = "circles.rs"]
mod circles;
#[path = "closure.rs"]
mod closure;
#[path = "copies.rs"]
mod copies;
#[path = "cusp.rs"]
mod cusp;
#[path = "gaps.rs"]
mod gaps;
#[path = "interior.rs"]
mod interior;
#[path = "rim.rs"]
mod rim;
#[path = "union.rs"]
mod union;

#[path = "order.rs"]
mod order;

#[path = "repair.rs"]
mod repair;
#[path = "return_strip.rs"]
mod return_strip;

#[path = "pocket.rs"]
mod pocket;
#[path = "visibility.rs"]
mod visibility;

#[path = "dip.rs"]
mod dip;
#[path = "missing.rs"]
mod missing;

#[path = "one_sided.rs"]
mod one_sided;

#[path = "near_smooth.rs"]
mod near_smooth;
#[path = "smooth_span.rs"]
mod smooth_span;

#[path = "exposure.rs"]
mod exposure;

#[path = "edge_transition.rs"]
mod edge_transition;

#[path = "edge_return.rs"]
mod edge_return;

#[path = "multi_visit.rs"]
mod multi_visit;

#[path = "corner_fan.rs"]
mod corner_fan;

#[path = "corner_strip.rs"]
mod corner_strip;

#[path = "edge_walk.rs"]
mod edge_walk;

#[path = "hairpin.rs"]
mod hairpin;

#[path = "cap_chain.rs"]
mod cap_chain;

#[path = "wall_visit.rs"]
mod wall_visit;

#[path = "cap_cover.rs"]
mod cap_cover;

#[path = "coupled.rs"]
mod coupled;

#[path = "cap_return.rs"]
mod cap_return;

#[path = "wall_link.rs"]
mod wall_link;

#[path = "contact_span.rs"]
mod contact_span;
#[path = "orbit_bridge.rs"]
mod orbit_bridge;

#[path = "chart_seam.rs"]
mod chart_seam;

#[path = "knot_cap.rs"]
mod knot_cap;

#[path = "swallowtail.rs"]
mod swallowtail;

#[path = "overlap.rs"]
mod overlap;
#[path = "still.rs"]
mod still;
pub(in crate::swept::degree) use still::Still;
mod touching;
#[path = "turned.rs"]
mod turned;

#[path = "terminal.rs"]
mod terminal;
