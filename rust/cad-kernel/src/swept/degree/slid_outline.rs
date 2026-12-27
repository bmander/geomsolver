//! The outline of what the tool covers of a kept surface.
//!
//! It is a problem in two dimensions. A boundary of what a figure moving in a
//! surface covers is a contact of one of its edges, the path of one of its
//! corners, or an edge at the first or the last pose. All of these are traced
//! and parted where they cross, and a part is of the outline exactly where
//! the counts to its two sides say different things. On its other side is the
//! sheet of what stands on that edge or corner: a face's contacts, an edge's
//! path, or a cap.
use super::slid::*;
use super::*;
use std::collections::BTreeMap;

/// The outline of one kept surface: its trims, each a closed one or between
/// corners, and the two other sheets at every corner of two.
pub(super) struct Outline {
    pub paths: Vec<Vec<Seam>>,
    pub corners: Vec<[Hit; 2]>,
}

/// Where a point of a rim is at an instant.
#[derive(Clone, Copy, Debug)]
struct Stop {
    u: f64,
    t: f64,
    /// Its place in the surface, periods unwrapped along a track.
    p: P2,
    x: V,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum What {
    Contact,
    /// The path of one end of the rim.
    Corner(usize),
    /// The rim at the first or the last instant.
    Pose(usize),
}

struct Track {
    what: What,
    rim: usize,
    line: Vec<Stop>,
    /// Places to part it at, by station and fraction.
    cuts: Vec<(f64, Stop)>,
    closed: bool,
}

struct Plan<'e, 'a> {
    env: &'e Envelope<'a>,
    s: &'e Slid,
    tracks: Vec<Track>,
}

impl Envelope<'_> {
    /// The outline of every kept surface.
    pub(super) fn outline(&self, s: usize) -> Result<Outline, KernelError> {
        let mut last = "no outline";
        for fine in [1, 2, 4] {
            let mut plan = Plan { env: self, s: &self.slid[s], tracks: vec![] };
            plan.lay(fine);
            plan.cross();
            match plan.outline(s) {
                Ok(o) => return Ok(o),
                Err(why) => last = why,
            }
        }
        Err(
            KernelError::failed(
                format!("the outline of what slides in its own surface is not whole: {last}")
            )
        )
    }
}

impl Envelope<'_> {
    /// Starts for the trim that leaves a corner of an outline into the solid,
    /// where both of its sheets come to the surface along it. The corner is
    /// none itself: there the two are tangent. A little way in along each they
    /// are not, and those of one depth are beside one another.
    pub(super) fn within_corner(&self, [a, b]: [Hit; 2], slid: usize) -> Vec<[Hit; 2]> {
        if dot(a.normal, b.normal) < 1. - 1e-9 {
            return vec![];
        }
        let flat = &self.slid[slid].space;
        let depth = |h: &Hit| flat.height(h.point).abs();
        [1e-3, 4e-3, 1.6e-2].into_iter().flat_map(|part| {
            let step = part * self.size;
            let mut out = vec![];
            for x in self.inward(a, step) {
                for y in self.inward(b, step) {
                    if !(depth(&x) > 0. && depth(&y) > 0.) {
                        continue;
                    }
                    // Each is as deep as the square of the way to it.
                    let even = step * (depth(&x) / depth(&y)).sqrt();
                    let near = |h: &Hit| dot(sub(h.point, b.point), sub(y.point, b.point)) > 0.;
                    let y = self.inward(b, even).into_iter().find(near);
                    out.extend(y.map(|y| [x, y]));
                }
            }
            out
        }).collect()
    }

    /// The places of a sheet a step in from an edge or an end of its source
    /// that lies in a kept surface, at the same instant.
    fn inward(&self, h: Hit, step: f64) -> Vec<Hit> {
        let Some(m) = self.pose(h.args[2]) else { return vec![] };
        let to = |args: V, p: V, n: V| {
            let n = normalised(m.vector(n))?;
            let n = if dot(n, h.normal) < 0. { scale(n, -1.) } else { n };
            Some(Hit { args, point: m.point(p), normal: n, ..h })
        };
        match h.generator {
            Generator::Edge(i) => {
                let e = self.tool.edge(self.edges[i]);
                let EdgeCurve::Curve(c) = &e.curve else { return vec![] };
                let way = if h.args[0] - e.t[0] < e.t[1] - h.args[0] { 1. } else { -1. };
                let u = h.args[0] + way * step / norm(c.d1(h.args[0]).1);
                if u <= e.t[0] || u >= e.t[1] {
                    return vec![];
                }
                let (p, d) = c.d1(u);
                let v = Twist::body(m).velocity(p);
                to([u, 0., h.args[2]], p, cross(d, v)).into_iter().collect()
            }
            Generator::Face(i) | Generator::Start(i) | Generator::End(i) => {
                let f = &self.tool.faces()[i];
                let (p, a, b) = f.surface.d1([h.args[0], h.args[1]]);
                let ways = [a, b].map(unit).into_iter().flat_map(|w| [w, scale(w, -1.)]);
                ways.filter_map(|w| {
                    let mut uv = f.surface.inverse(add(p, scale(w, step)));
                    for (k, p) in f.surface.periods().into_iter().enumerate() {
                        if let Some(p) = p {
                            uv[k] -= p * ((uv[k] - h.args[k]) / p).round();
                        }
                    }
                    if !self.domains[i].contains(self.tool, i, uv) {
                        return None;
                    }
                    to([uv[0], uv[1], h.args[2]], f.surface.point(uv), f.surface.normal(uv)?)
                }).collect()
            }
            _ => vec![],
        }
    }
}

impl Plan<'_, '_> {
    fn stop(&self, r: usize, u: f64, t: f64) -> Option<Stop> {
        let m = self.env.pose(t)?;
        let x = m.point(self.s.rims[r].d1(&self.s.body, u).0);
        Some(Stop { u, t, p: self.s.space.at(x), x })
    }
    /// How a rim runs there and how it goes, in the surface, and its speed
    /// across itself.
    fn jet(&self, r: usize, u: f64, t: f64) -> Option<(P2, P2, f64)> {
        let m = self.env.pose(t)?;
        let (c, d) = {
            let j = self.s.rims[r].d1(&self.s.body, u);
            (j.0, j.1)
        };
        let x = m.point(c);
        let (run, go) =
            (self.s.space.vector(x, m.vector(d)), self.s.space.vector(x, m.velocity(c)));
        Some((run, go, left(run, go) / run[0].hypot(run[1])))
    }

    /// Where the path of a corner is parted: an edge there has its sheet on the
    /// one side of the path before, and on the other after.
    fn turns(&self, t: &Track, end: usize) -> Vec<(f64, Stop)> {
        let v = self.s.rims[t.rim].v[end];
        self.s.turnings.iter().filter(|x| x.0 == v).filter_map(|&(_, x)| {
            let j = t.line.windows(2).position(|w| x >= w[0].t && x <= w[1].t)?;
            let (a, b) = (t.line[j], t.line[j + 1]);
            Some((j as f64 + (x - a.t) / (b.t - a.t), self.stop(t.rim, a.u, x)?))
        }).collect()
    }

    fn lay(&mut self, fine: usize) {
        let [a, b] = self.env.span;
        let n = 384 * fine;
        let turns = self.env.turns();
        let mut corners: Vec<usize> = vec![];
        let mut tracks = vec![];
        for (r, rim) in self.s.rims.iter().enumerate() {
            let k = if rim.straight() { 8 } else { 64 * fine };
            // A motion that goes round has no first pose and no last one.
            for end in 0..if turns { 0 } else { 2 } {
                let line = (0..=k).filter_map(
                    |i| self.stop(
                        r,
                        rim.t[0] + (rim.t[1] - rim.t[0]) * i as f64 / k as f64,
                        self.env.span[end],
                    )
                );
                tracks.push(
                    Track {
                        what: What::Pose(end),
                        rim: r,
                        line: line.collect(),
                        cuts: vec![],
                        closed: rim.round(),
                    }
                );
            }
            if rim.round() {
                continue;
            }
            for end in 0..2 {
                if corners.contains(&rim.v[end]) {
                    continue;
                }
                corners.push(rim.v[end]);
                // One that goes round begins off the instant of the cut.
                let at = |i: usize| if turns { (i + n / 3) % n } else { i };
                let line = (0..=n).filter_map(
                    |i| self.stop(r, rim.t[end], a + (b - a) * at(i) as f64 / n as f64)
                );
                let mut track = Track {
                    what: What::Corner(end),
                    rim: r,
                    line: line.collect(),
                    cuts: vec![],
                    closed: turns,
                };
                track.cuts = self.turns(&track, end);
                tracks.push(track);
            }
        }
        for r in 0..self.s.rims.len() {
            let k = if self.s.rims[r].straight() { 8 } else { 48 * fine };
            for (line, closed) in self.contacts(r, k, n) {
                tracks.push(Track { what: What::Contact, rim: r, line, cuts: vec![], closed });
            }
        }
        // One turn after another, along each.
        for track in &mut tracks {
            for i in 1..track.line.len() {
                let q = track.line[i - 1].p;
                let d = self.s.space.short(sub2(track.line[i].p, q));
                track.line[i].p = [q[0] + d[0], q[1] + d[1]];
            }
        }
        tracks.retain(|t| t.line.len() > 1);
        self.tracks = tracks;
        self.ends();
    }

    /// The contacts of a rim: where its speed across itself is nought, over
    /// its parameter and the time.
    fn contacts(&self, r: usize, nu: usize, nt: usize) -> Vec<(Vec<Stop>, bool)> {
        let rim = &self.s.rims[r];
        let [a, b] = self.env.span;
        let us: Vec<f64> = (0..=nu)
            .map(
                |i| if i == nu { rim.t[1] } else {
                    rim.t[0] + (rim.t[1] - rim.t[0]) * i as f64 / nu as f64
                }
            )
            .collect();
        let ts: Vec<f64> = (0..=nt)
            .map(|j| if j == nt { b } else { a + (b - a) * j as f64 / nt as f64 })
            .collect();
        let speed = |u: f64, t: f64| self.jet(r, u, t).map_or(f64::NAN, |j| j.2);
        let rows = crate::util::par::indices(
            nt + 1,
            |j| us.iter().map(|&u| self.jet(r, u, ts[j])).collect::<Option<Vec<_>>>(),
        );
        let Some(rows) = rows.into_iter().collect::<Option<Vec<_>>>() else { return vec![] };
        let all = || rows.iter().flatten();
        let most = all().map(|j| j.1[0].hypot(j.1[1])).fold(0., f64::max);
        // One that runs along itself all the while bounds nothing.
        if all().all(|j| j.2.abs() <= 1e-9 * most) {
            return vec![];
        }
        // The last instant of a motion that goes round is the first.
        let turns = self.env.turns();
        let row = |j: usize| if j == nt && turns { 0 } else { j };
        let g = |i: usize, j: usize| rows[row(j)][if i == nu && rim.round() { 0 } else { i }].2;
        let up = |i: usize, j: usize| g(i, j) >= 0.;
        let root = |mut lo: (f64, f64), mut hi: (f64, f64), f: &dyn Fn(f64) -> f64| {
            let from = lo.1 >= 0.;
            for k in 0..80 {
                let x = if k % 3 == 2 { 0.5 * (lo.0 + hi.0) } else {
                    lo.0 + (hi.0 - lo.0) * lo.1 / (lo.1 - hi.1)
                };
                let y = f(x);
                if y == 0. || (hi.0 - lo.0).abs() < 1e-15 * (b - a).max(hi.0.abs()) {
                    return x;
                }
                if (y >= 0.) == from { lo = (x, y) } else { hi = (x, y) }
            }
            if lo.1.abs() < hi.1.abs() { lo.0 } else { hi.0 }
        };
        // Lines of the grid by a corner and whether they run in time. A rim
        // that goes round has its first and its last line in one.
        let name = |i: usize, j: usize, time: bool| (
            if i == nu && time && rim.round() { 0 } else { i },
            if time { j } else { row(j) },
            time,
        );
        let mut links: BTreeMap<(usize, usize, bool), Vec<(usize, usize, bool)>> = BTreeMap::new();
        for j in 0..nt {
            for i in 0..nu {
                let s = [up(i, j), up(i + 1, j), up(i + 1, j + 1), up(i, j + 1)];
                let sides = [
                    name(i, j, false),
                    name(i + 1, j, true),
                    name(i, j + 1, false),
                    name(i, j, true),
                ];
                let cut: Vec<usize> = (0..4).filter(|&k| s[k] != s[(k + 1) % 4]).collect();
                let pairs = match cut.len() {
                    0 => vec![],
                    2 => vec![[cut[0], cut[1]]],
                    _ => {
                        let mid = speed(0.5 * (us[i] + us[i + 1]), 0.5 * (ts[j] + ts[j + 1])) >= 0.;
                        if mid == s[0] { vec![[0, 1], [2, 3]] } else { vec![[3, 0], [1, 2]] }
                    }
                };
                for [x, y] in pairs {
                    links.entry(sides[x]).or_default().push(sides[y]);
                    links.entry(sides[y]).or_default().push(sides[x]);
                }
            }
        }
        let place = |&(i, j, time): &(usize, usize, bool)| {
            let (u, t) = if time {
                (us[i], root((ts[j], g(i, j)), (ts[j + 1], g(i, j + 1)), &|t| speed(us[i], t)))
            } else {
                (root((us[i], g(i, j)), (us[i + 1], g(i + 1, j)), &|u| speed(u, ts[j])), ts[j])
            };
            self.stop(r, u, t)
        };
        let mut done = std::collections::BTreeSet::new();
        let mut out = vec![];
        for whole in [false, true] {
            for (&start, to) in &links {
                if done.contains(&start) || (!whole && to.len() != 1) {
                    continue;
                }
                let mut chain = vec![start];
                done.insert(start);
                let mut at = start;
                while let Some(&next) = links[&at].iter().find(|n| !done.contains(n)) {
                    done.insert(next);
                    chain.push(next);
                    at = next;
                }
                if whole {
                    // Begun off the instant of the cut.
                    if let Some(k) = chain.iter().position(|c| c.2 || c.1 != 0) {
                        chain.rotate_left(k);
                    }
                    chain.push(chain[0]);
                }
                let line: Vec<Stop> = chain.iter().filter_map(place).collect();
                out.push((line, whole));
            }
        }
        out
    }

    /// Part the paths of the corners and the rims at the poses where a
    /// contact ends on them.
    fn ends(&mut self) {
        let mut cuts = vec![];
        for c in self.tracks.iter().filter(|c| c.what == What::Contact && !c.closed) {
            let rim = &self.s.rims[c.rim];
            for z in [c.line[0], c.line[c.line.len() - 1]] {
                let end = (0..2).find(|&e| z.u == rim.t[e] && !rim.round());
                let pose = (0..2).find(|&e| z.t == self.env.span[e]);
                for (k, t) in self.tracks.iter().enumerate() {
                    let on = match t.what {
                        What::Corner(e) => end.is_some_and(|z| rim.v[z] == self.s.rims[t.rim].v[e]),
                        What::Pose(e) => t.rim == c.rim && pose == Some(e),
                        What::Contact => false,
                    };
                    if !on {
                        continue;
                    }
                    let time = matches!(t.what, What::Corner(_));
                    let ahead = |a: &Stop, b: &Stop| if time { lag(a.t, b.t) } else { a.u - b.u };
                    let i = t.line.windows(2)
                        .position(|w| ahead(&z, &w[0]) >= 0. && ahead(&w[1], &z) >= 0.);
                    if let Some(i) = i {
                        let f = ahead(&z, &t.line[i]) / ahead(&t.line[i + 1], &t.line[i]);
                        let u = if time { t.line[i].u } else { z.u };
                        cuts.push((k, i as f64 + f, Stop { u, ..z }));
                    }
                }
            }
        }
        for (k, x, z) in cuts {
            self.tracks[k].cuts.push((x, z));
        }
    }

    /// Find where any two of the tracks cross, and one with itself.
    fn cross(&mut self) {
        const RUN: usize = 12;
        let boxed = |line: &[Stop]| {
            let mut b = [[f64::MAX; 2], [f64::MIN; 2]];
            for s in line {
                for k in 0..2 {
                    b[0][k] = b[0][k].min(s.p[k]);
                    b[1][k] = b[1][k].max(s.p[k]);
                }
            }
            b
        };
        let mut runs = vec![];
        for (k, t) in self.tracks.iter().enumerate() {
            for i in (0..t.line.len() - 1).step_by(RUN) {
                let j = (i + RUN).min(t.line.len() - 1);
                runs.push((k, i, j, boxed(&t.line[i..=j])));
            }
        }
        // How many turns on the second may lie over the first.
        let turns = |a: &[P2; 2], b: &[P2; 2]| -> Vec<f64> {
            if a[0][1] > b[1][1] || b[0][1] > a[1][1] {
                return vec![];
            }
            match self.s.space.round {
                None => if a[0][0] <= b[1][0] && b[0][0] <= a[1][0] { vec![0.] } else { vec![] },
                Some(l) => {
                    let (lo, hi) = (
                        ((a[0][0] - b[1][0]) / l).ceil() as i64,
                        ((a[1][0] - b[0][0]) / l).floor() as i64,
                    );
                    (lo..=hi).map(|k| k as f64 * l).collect()
                }
            }
        };
        let found = crate::util::par::indices(runs.len(), |x| {
            let mut out = vec![];
            let (ka, a0, a1, ref ba) = runs[x];
            for &(kb, b0, b1, ref bb) in &runs[x..] {
                for shift in turns(ba, bb) {
                    let (la, lb) = (&self.tracks[ka].line, &self.tracks[kb].line);
                    for i in a0..a1 {
                        for j in b0..b1 {
                            if ka == kb && shift == 0. && j <= i + 1 {
                                continue;
                            }
                            let move_ = |p: P2| [p[0] + shift, p[1]];
                            let (p, r) = (la[i].p, sub2(la[i + 1].p, la[i].p));
                            let (q, s) = (move_(lb[j].p), sub2(lb[j + 1].p, lb[j].p));
                            let det = left(r, s);
                            if det == 0. {
                                continue;
                            }
                            let w = sub2(q, p);
                            let (f, g) = (left(w, s) / det, left(w, r) / det);
                            // A hair over the ends, for a crossing at a station.
                            let on = |x: f64| (-1e-6..=1. + 1e-6).contains(&x);
                            if on(f) && on(g) {
                                if let Some([za, zb]) = self.meet([(ka, i, f), (kb, j, g)], shift) {
                                    out.push(
                                        [
                                            (ka, i as f64 + f.clamp(0., 1.), za),
                                            (kb, j as f64 + g.clamp(0., 1.), zb),
                                        ]
                                    );
                                }
                            }
                        }
                    }
                }
            }
            out
        });
        let close = 1e-7 * self.env.size;
        for [a, b] in found.into_iter().flatten() {
            // Where a corner is known already on both, this is that.
            let known = |(k, _, z): &(usize, f64, Stop)| {
                let t = &self.tracks[*k];
                let ends =
                    if t.closed { vec![] } else { vec![t.line[0], t.line[t.line.len() - 1]] };
                t.cuts.iter()
                    .map(|c| c.1)
                    .chain(ends)
                    .any(|q| norm(sub(q.x, z.x)) < close && lag(q.t, z.t).abs() < 1e-5)
            };
            if known(&a) && known(&b) {
                continue;
            }
            for (k, x, z) in [a, b] {
                self.tracks[k].cuts.push((x, z));
            }
        }
    }

    /// Solve a crossing from two stations near it.
    fn meet(&self, near: [(usize, usize, f64); 2], shift: f64) -> Option<[Stop; 2]> {
        let [a, b] = self.env.span;
        let mut x = [0.; 4];
        let mut reach = 0f64;
        for (k, &(t, i, f)) in near.iter().enumerate() {
            let l = &self.tracks[t].line;
            let (p, q) = (l[i], l[i + 1]);
            let mut du = q.u - p.u;
            let rim = &self.s.rims[self.tracks[t].rim];
            if rim.round() {
                let w = rim.t[1] - rim.t[0];
                du -= w * (du / w).round();
            }
            x[2 * k] = p.u + f * du;
            x[2 * k + 1] = p.t + f * lag(q.t, p.t);
            reach = reach.max(norm(sub(q.x, p.x)));
        }
        let from = self.stop(self.tracks[near[0].0].rim, x[0], x[1])?.x;
        // The place of each, and how far it is off its track.
        let read = |x: [f64; 4]| -> Option<([P2; 2], P2)> {
            let mut p = [[0.; 2]; 2];
            let mut off = [0.; 2];
            for k in 0..2 {
                let t = &self.tracks[near[k].0];
                let (u, w) = (x[2 * k], x[2 * k + 1]);
                p[k] = self.stop(t.rim, u, w)?.p;
                off[k] = match t.what {
                    What::Contact => self.jet(t.rim, u, w)?.2,
                    What::Corner(_) => u - t.line[0].u,
                    What::Pose(e) => w - self.env.span[e],
                };
            }
            Some((p, off))
        };
        let rows = |x: [f64; 4]| -> Option<[f64; 4]> {
            let (p, off) = read(x)?;
            let d = self.s.space.short(sub2(p[0], [p[1][0] + shift, p[1][1]]));
            Some([d[0], d[1], off[0], off[1]])
        };
        let width = [0, 1].map(|k| {
            let r = &self.s.rims[self.tracks[near[k].0].rim];
            r.t[1] - r.t[0]
        });
        let turns = self.env.turns();
        let mut settled = false;
        for _ in 0..25 {
            let f = rows(x)?;
            let mut m = [[0.; 5]; 4];
            for c in 0..4 {
                let mut h = if c % 2 == 0 { 1e-7 * width[c / 2] } else { 1e-7 * (b - a) };
                if c % 2 == 1 && !turns && x[c] + h > b {
                    h = -h;
                }
                let mut y = x;
                y[c] += h;
                let g = rows(y)?;
                for r in 0..4 {
                    m[r][c] = (g[r] - f[r]) / h;
                }
            }
            for r in 0..4 {
                m[r][4] = f[r];
            }
            let d = eliminate(m)?;
            for c in 0..4 {
                x[c] -= d[c];
                if c % 2 == 1 && !turns {
                    x[c] = x[c].clamp(a, b);
                }
            }
            if (0..4).all(|c| d[c].abs() < 1e-12 * if c % 2 == 0 { width[c / 2] } else { b - a }) {
                settled = true;
                break;
            }
        }
        let f = rows(x)?;
        if !settled && f[0].hypot(f[1]) > 1e-10 * self.env.size {
            return None;
        }
        let mut out = vec![];
        for k in 0..2 {
            let t = &self.tracks[near[k].0];
            let rim = &self.s.rims[t.rim];
            let mut u = x[2 * k];
            if !rim.round() {
                if u < rim.t[0] - 1e-9 * width[k] || u > rim.t[1] + 1e-9 * width[k] {
                    return None;
                }
                u = u.clamp(rim.t[0], rim.t[1]);
            }
            let mut w = x[2 * k + 1];
            if turns {
                w -= (w - a).floor();
            }
            let z = self.stop(t.rim, u, w)?;
            if norm(sub(z.x, from)) > 4. * reach {
                return None;
            }
            out.push(z);
        }
        // One place on one track is no crossing.
        if near[0].0 == near[1].0 && lag(out[0].t, out[1].t).abs() < 1e-7
            && (out[0].u - out[1].u).abs() < 1e-7 * width[0] {
            return None;
        }
        Some([out[0], out[1]])
    }

    /// A place of a track between two others.
    fn amid(&self, t: &Track, a: Stop, b: Stop) -> Option<Stop> {
        let rim = &self.s.rims[t.rim];
        let mut du = b.u - a.u;
        if rim.round() {
            let w = rim.t[1] - rim.t[0];
            du -= w * (du / w).round();
        }
        let (mut u, mut w) = (a.u + 0.5 * du, mean(a.t, b.t));
        if t.what == What::Contact {
            // Across the chord, each parameter by its own width.
            let size = [rim.t[1] - rim.t[0], self.env.span[1] - self.env.span[0]];
            for _ in 0..20 {
                let g = self.jet(t.rim, u, w)?.2;
                let h = 1e-7;
                let gu = (self.jet(t.rim, u + h * size[0], w)?.2 - g) / h;
                let gt = (self.jet(t.rim, u, w + h * size[1])?.2 - g) / h;
                let k = g / (gu * gu + gt * gt);
                if !k.is_finite() {
                    return None;
                }
                u -= k * gu * size[0];
                w -= k * gt * size[1];
                if (k * gu).abs().max((k * gt).abs()) < 1e-14 {
                    break;
                }
            }
        }
        self.stop(t.rim, u, w)
    }
}

fn eliminate(mut m: [[f64; 5]; 4]) -> Option<[f64; 4]> {
    for c in 0..4 {
        let p = (c..4).max_by(|&i, &j| m[i][c].abs().total_cmp(&m[j][c].abs()))?;
        if !(m[p][c].abs() > 1e-14) {
            return None;
        }
        m.swap(c, p);
        for r in c + 1..4 {
            let k = m[r][c] / m[c][c];
            for j in c..5 {
                m[r][j] -= k * m[c][j];
            }
        }
    }
    let mut x = [0.; 4];
    for r in (0..4).rev() {
        x[r] = (m[r][4] - (r + 1..4).map(|k| m[r][k] * x[k]).sum::<f64>()) / m[r][r];
    }
    Some(x)
}

/// What a part of a track bounds: which way the solid's boundary in the surface
/// faces beside it, and whether that lies to the left of the rim.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Bounds {
    up: i32,
    left: bool,
    /// The half of the surface whose cover ends there, and whether it is
    /// covered to the left.
    half: usize,
    covered: bool,
}

impl Plan<'_, '_> {
    fn part(&self, t: &Track) -> Vec<Vec<Stop>> {
        let mut cuts = t.cuts.clone();
        // Where a contact turns back on itself.
        if t.what == What::Contact {
            let ahead = |i: usize| {
                let (a, b) = (t.line[i], t.line[i + 1]);
                let run = self.jet(t.rim, a.u, a.t).map_or([0.; 2], |j| j.0);
                dot2(run, sub2(b.p, a.p)) > 0.
            };
            for i in 1..t.line.len() - 1 {
                if ahead(i - 1) != ahead(i) {
                    cuts.push((i as f64, t.line[i]));
                }
            }
        }
        cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
        let still = 1e-9 * self.env.size;
        cuts.dedup_by(|a, b| {
            let near = norm(sub(a.1.x, b.1.x)) < still && lag(a.1.t, b.1.t).abs() < 1e-9;
            near && (a.0 - b.0).abs() < 1.
        });
        let last = t.line.len() - 1;
        let mut marks = vec![];
        if t.closed && !cuts.is_empty() {
            let (x, z) = cuts[0];
            marks.extend(cuts);
            marks.push((x + last as f64, z));
        } else {
            marks.push((0., t.line[0]));
            marks.extend(
                cuts.into_iter().filter(
                    |c| norm(sub(c.1.x, t.line[0].x)) > still
                        && norm(sub(c.1.x, t.line[last].x)) > still
                        || t.closed
                )
            );
            marks.push((last as f64, t.line[last]));
        }
        let mut out = vec![];
        for w in marks.windows(2) {
            let mut part = vec![w[0].1];
            for i in w[0].0.floor() as usize + 1..=w[1].0.ceil() as usize {
                if i as f64 >= w[1].0 {
                    break;
                }
                let z = t.line[if t.closed { i % last } else { i }];
                let long = norm(sub(w[0].1.x, w[1].1.x)).max(1e-3 * self.env.size);
                // What goes round is divided at the first instant, where it
                // has a station.
                let far = [w[0].1, w[1].1].map(|q| norm(sub(q.x, z.x)) / long);
                let least = if self.env.turns() && z.t == self.env.span[0] { 1e-6 } else { 1e-3 };
                if far.iter().all(|x| *x > least) {
                    part.push(z);
                }
            }
            part.push(w[1].1);
            if part.len() == 2 {
                if norm(sub(part[0].x, part[1].x)) < still {
                    continue;
                }
                match self.amid(t, part[0], part[1]) {
                    Some(z) => part.insert(1, z),
                    None => continue,
                }
            }
            out.push(part);
        }
        out
    }

    /// The way a track runs at a place, and the left of it.
    fn run(&self, t: &Track, z: Stop) -> Option<P2> {
        let (run, go, _) = self.jet(t.rim, z.u, z.t)?;
        let d = if matches!(t.what, What::Corner(_)) { go } else { run };
        let l = d[0].hypot(d[1]);
        (l > 0.).then(|| [d[0] / l, d[1] / l])
    }

    fn sides(&self, t: &Track, z: Stop, off: f64) -> Result<Option<Bounds>, &'static str> {
        let Some(d) = self.run(t, z) else { return Err("a place it stands still at") };
        let p = self.s.space.at(z.x);
        let [l, r] = [off, -off].map(
            |k| self.s.count(self.env.path, self.s.space.point([p[0] - k * d[1], p[1] + k * d[0]]))
        );
        let (a, b) = (l.faces(), r.faces());
        if a == b {
            return Ok(None);
        }
        if a != 0 && b != 0 {
            return Err("two of its sides meet along a line");
        }
        let left = a != 0;
        let (up, out) = (a + b, if left { r } else { l });
        let own = if up > 0 { UNDER } else { OVER };
        let half = if out.ever[own] { 1 - own } else { own };
        Ok(Some(Bounds { up, left, half, covered: (half == own) == left }))
    }

    /// The face that touches the surface at a corner `v` and goes on from it the
    /// way the cover ends, between its two edges there, and the corner on it.
    /// Its contact comes to the corner at every instant, and those edges have
    /// no sheet beside it.
    fn rounded(&self, t: &Track, b: Bounds, z: Stop, v: usize, out: f64) -> Option<(usize, Uv)> {
        let env = self.env;
        let m = env.pose(z.t)?;
        let run = self.run(t, z)?;
        let away = [-out * run[1], out * run[0]];
        let up = self.s.space.normal(z.x);
        let tool = &self.s.tool;
        tool.faces().iter().enumerate().find_map(|(k, f)| {
            let own = self.s.face_of[k];
            for l in &f.loops {
                for (i, c) in l.iter().enumerate() {
                    let e = tool.edge(c.edge);
                    let end = usize::from(!c.reversed);
                    if e.v[end].index() != v {
                        continue;
                    }
                    let next = &l[(i + 1) % l.len()];
                    let g = tool.edge(next.edge);
                    // Both leave it along the surface and bend to the same side.
                    let leaves = |e: &crate::topo::Edge, k: usize| {
                        let EdgeCurve::Curve(c) = &e.curve else { return None };
                        let (_, d, bend) = c.d2(e.t[k]);
                        let d = m.vector(scale(d, if k == 0 { 1. } else { -1. }));
                        let rise = dot(m.vector(bend), up);
                        let along = dot(d, up).abs() < 1e-9 * norm(d);
                        let bent = rise.abs() > 1e-9 * dot(d, d) / env.size;
                        let to = bent && (rise > 0.) == (b.half == OVER);
                        (along && to).then(|| self.s.space.vector(z.x, d))
                    };
                    let first = leaves(e, end)?;
                    let second = leaves(g, usize::from(next.reversed))?;
                    let turn = left(first, second);
                    let within = left(first, away) * turn > 0. && left(away, second) * turn > 0.;
                    let mut uv = c.pcurve.at(e.t[end], e, &f.surface, tool.vertices());
                    let n = f.surface.normal(uv)?;
                    if !within || dot(m.vector(n), up).abs() < 1. - 1e-12 {
                        return None;
                    }
                    let whole = &env.domains[own];
                    for (k, p) in f.surface.periods().into_iter().enumerate() {
                        if let Some(p) = p {
                            let home = 0.5 * (whole.lo[k] + whole.hi[k]);
                            uv[k] -= p * ((uv[k] - home) / p).round();
                        }
                    }
                    return Some((own, uv));
                }
            }
            None
        })
    }

    /// The edge a ridge ends at, and where on it: one that runs in the
    /// surface there.
    fn under(&self, rim: &Rim, end: usize) -> Option<(usize, f64)> {
        let foot = rim.feet[end].map(|q| (q.edge, q.at)).into_iter();
        let tool = self.env.tool;
        let ends = tool.edges().iter().enumerate().flat_map(|(i, e)| {
            (0..2).filter(|&k| e.v[k].index() == rim.v[end]).map(move |k| (i, e.t[k]))
        });
        foot.chain(ends).find(|&(i, u)| {
            let EdgeCurve::Curve(c) = &tool.edges()[i].curve else { return false };
            let (p, d) = c.d1(u);
            rim.edge != Some(i) && dot(unit(d), self.s.body.normal(p)).abs() < 1e-6
        })
    }

    /// The sheet across a part, and its witness at each of its places.
    fn across(&self, t: &Track, b: Bounds, part: &[Stop]) -> Result<Vec<Hit>, &'static str> {
        let env = self.env;
        let rim = &self.s.rims[t.rim];
        // The cover ends to this side of the track.
        let out = if b.covered { -1. } else { 1. };
        if let What::Corner(end) = t.what {
            let v = rim.v[end];
            if let (Some(half), Some((i, u))) = (rim.ridge, self.under(rim, end)) {
                // The sheet of the edge that ends the ridge touches the
                // surface along the path of that end.
                return part.iter().map(|&z| {
                    let m = env.pose(z.t).ok_or("no pose")?;
                    let up = self.s.space.normal(z.x);
                    Ok(Hit {
                        generator: Generator::Edge(i),
                        args: [u, 0., z.t],
                        normal: if half == UNDER { up } else { scale(up, -1.) },
                        point: m.point(self.s.rims[t.rim].d1(&self.s.body, rim.t[end]).0),
                        distance: 0.,
                    })
                }).collect();
            }
            if let Some((i, uv)) = self.rounded(t, b, part[part.len() / 2], v, out) {
                let f = &env.tool.faces()[i];
                let n = f.surface.normal(uv).ok_or("a face without a normal at its corner")?;
                let n = scale(n, if f.reversed { -1. } else { 1. });
                return part.iter().map(|&z| {
                    let m = env.pose(z.t).ok_or("no pose")?;
                    Ok(Hit {
                        generator: Generator::Face(i),
                        args: [uv[0], uv[1], z.t],
                        normal: m.vector(n),
                        point: m.point(f.surface.point(uv)),
                        distance: 0.,
                    })
                }).collect();
            }
            let choose = |z: Stop| -> Option<(usize, f64)> {
                let m = env.pose(z.t)?;
                let run = self.run(t, z)?;
                let up = self.s.space.normal(z.x);
                let mut best: Option<(f64, usize, f64)> = None;
                let known = self.s.tool.vertices().len();
                for (i, e) in self.s.tool.edges().iter().enumerate() {
                    let EdgeCurve::Curve(c) = &e.curve else { continue };
                    if self.s.rims.iter().any(|r| r.edge == Some(i)) {
                        continue;
                    }
                    let Some(of) = self.s.edge_of[i] else { continue };
                    // Both ways along one that goes through there.
                    let ends = (0..2).filter(|&k| e.v[k].index() == v)
                        .map(|k| (e.t[k], if k == 0 { 1. } else { -1. }));
                    let through = rim.feet[end].filter(|q| q.edge == i && q.id == v && v >= known)
                        .into_iter()
                        .flat_map(|q| [(q.at, 1.), (q.at, -1.)]);
                    for (u, way) in ends.chain(through) {
                        let (_, d, bend) = c.d2(u);
                        let d = m.vector(scale(d, way));
                        let mut rise = dot(d, up);
                        // One that leaves along the surface bends away.
                        if rise.abs() < 1e-9 * norm(d) {
                            rise = 1e-9 * norm(d) * dot(m.vector(bend), up).signum();
                        }
                        if (rise > 0.) != (b.half == OVER) || rise == 0. {
                            continue;
                        }
                        let lean = out * left(run, self.s.space.vector(z.x, d)) / rise.abs();
                        if best.is_none_or(|b| lean > b.0) {
                            best = Some((lean, of, u));
                        }
                    }
                }
                best.map(|b| (b.1, b.2))
            };
            let (i, u) = choose(part[part.len() / 2]).ok_or("a corner nothing stands on")?;
            return part.iter().map(|&z| {
                let m = env.pose(z.t).ok_or("no pose")?;
                let EdgeCurve::Curve(c) =
                    &env.tool.edges()[i].curve else { return Err("an edge without a curve") };
                let (p, d) = c.d1(u);
                let n = normalised(cross(m.vector(d), m.velocity(p))).ok_or("a corner at rest")?;
                let run = self.run(t, z).ok_or("a corner at rest")?;
                let aside = left(run, self.s.space.vector(z.x, n));
                // Where the sheet comes in along the surface it faces as that.
                let up = b.up as f64 * dot(n, self.s.space.normal(z.x));
                let against = if aside.abs() > 1e-6 { out * aside < 0. } else { up < 0. };
                let n = if against { scale(n, -1.) } else { n };
                Ok(
                    Hit {
                        generator: Generator::Edge(i),
                        args: [u, 0., z.t],
                        normal: n,
                        point: m.point(p),
                        distance: 0.,
                    }
                )
            }).collect();
        }
        let wall = rim.walls.iter().filter(|w| w.side == b.half);
        let wall = wall.max_by(
            |a, b| (out * a.lean).total_cmp(&(out * b.lean))
        ).ok_or("an edge nothing stands on")?;
        let tool = &self.s.tool;
        let f = &tool.faces()[wall.face];
        let face = self.s.face_of[wall.face];
        let edge = rim.edge.map(|i| {
            let id = crate::topo::EdgeId::new(i);
            let side = &tool.edge_uses(id)[wall.of];
            (tool.edge(id), &f.loops[side.lp][side.at].pcurve)
        });
        let near = |uv: &mut Uv, q: Uv| {
            for (k, p) in f.surface.periods().into_iter().enumerate() {
                if let Some(p) = p {
                    uv[k] -= p * ((uv[k] - q[k]) / p).round();
                }
            }
        };
        let place = |z: &Stop| {
            let u = if rim.round() {
                rim.t[0] + (z.u - rim.t[0]).rem_euclid(rim.t[1] - rim.t[0])
            } else { z.u };
            let mut uv = match edge {
                Some((e, c)) => c.at(u, e, &f.surface, tool.vertices()),
                None => f.surface.inverse(rim.d1(&self.s.body, u).0),
            };
            // What is no edge is read off the surface, a turn away from the
            // face it may be, and a part of a face may be charted round from
            // the whole of it.
            if edge.is_none() || tool.faces().len() != env.tool.faces().len() {
                let d = &env.domains[face];
                near(&mut uv, [0, 1].map(|k| 0.5 * (d.lo[k] + d.hi[k])));
            }
            uv
        };
        let mid = part.len() / 2;
        let mut places: Vec<Uv> = part.iter().map(place).collect();
        for k in (0..mid).rev() {
            let q = places[k + 1];
            near(&mut places[k], q);
        }
        for k in mid + 1..places.len() {
            let q = places[k - 1];
            near(&mut places[k], q);
        }
        part.iter().zip(places).map(|(z, uv)| {
            let m = env.pose(z.t).ok_or("no pose")?;
            let n = f.surface.normal(uv).ok_or("a face without a normal at its edge")?;
            let generator = match t.what {
                What::Pose(0) => Generator::Start(face),
                What::Pose(_) => Generator::End(face),
                _ => Generator::Face(face),
            };
            Ok(Hit {
                generator,
                args: [uv[0], uv[1], z.t],
                normal: m.vector(scale(n, if f.reversed { -1. } else { 1. })),
                point: m.point(f.surface.point(uv)),
                distance: 0.,
            })
        }).collect()
    }

    fn outline(&self, own: usize) -> Result<Outline, &'static str> {
        let size = self.env.size;
        let work: Vec<(usize, Vec<Stop>)> = self
            .tracks
            .iter()
            .enumerate()
            .flat_map(|(k, t)| self.part(t).into_iter().map(move |p| (k, p)))
            .collect();
        let read = crate::util::par::indices(work.len(), |i| {
            let (k, part) = &work[i];
            let t = &self.tracks[*k];
            let long: f64 = part.windows(2).map(|w| norm(sub(w[1].x, w[0].x))).sum();
            if long < 1e-7 * size {
                return Ok(None);
            }
            let off = (1e-6 * size).min(1e-3 * long);
            let n = part.len();
            let b = self.sides(t, part[n / 2], off)?;
            if n > 8 {
                for z in [part[n / 4], part[3 * n / 4]] {
                    if self.sides(t, z, off)? != b {
                        return Err("a part of it is crossed where no crossing was found");
                    }
                }
            }
            let Some(b) = b else { return Ok(None) };
            let across = self.across(t, b, part)?;
            let mut seams = vec![];
            for (j, (z, other)) in part.iter().zip(across).enumerate() {
                let d = self.run(t, *z).ok_or("a place it stands still at")?;
                // Along the stations.
                let chord = sub(part[(j + 1).min(n - 1)].x, part[j.saturating_sub(1)].x);
                let m = self.s.space.point([z.p[0], z.p[1]]);
                let e = 1e-6 * size;
                let far = self.s.space.point([z.p[0] + e * d[0], z.p[1] + e * d[1]]);
                let mut tangent = unit(sub(far, m));
                if dot(tangent, chord) < 0. {
                    tangent = scale(tangent, -1.);
                }
                let [u, v] = self.s.space.uv(z.p);
                let flat = Hit {
                    generator: Generator::Slid(own),
                    args: [u, v, 0.],
                    normal: scale(self.s.space.normal(z.x), f64::from(b.up)),
                    point: z.x,
                    distance: 0.,
                };
                seams.push(
                    Seam { kind: SeamKind::Boundary, sides: [other, flat], point: z.x, tangent }
                );
            }
            Ok(Some(seams))
        });
        let mut paths: Vec<Vec<Seam>> = read.into_iter().collect::<Result<Vec<_>, _>>()?.into_iter()
            .flatten()
            .collect();
        let near = 1e-8 * size;
        // Join two that run on into each other, on the same sheets.
        let place = |paths: &[Vec<Seam>], e: usize| if e % 2 == 0 { paths[e / 2][0] } else {
            paths[e / 2][paths[e / 2].len() - 1]
        };
        let about = |paths: &[Vec<Seam>], p: V| (0..2 * paths.len())
            .filter(|&e| norm(sub(place(paths, e).point, p)) < near)
            .collect::<Vec<_>>();
        'join: loop {
            for i in 0..2 * paths.len() {
                let z = place(&paths, i);
                let ends = about(&paths, z.point);
                let &[a, b] = &ends[..] else { continue };
                if a / 2 == b / 2 {
                    continue;
                }
                let (y, z) = (place(&paths, a).sides[0], place(&paths, b).sides[0]);
                if y.generator != z.generator || lag(y.args[2], z.args[2]).abs() > 1e-7
                    || dot(y.normal, z.normal) < 0.999 {
                    continue;
                }
                let mut second = paths.remove(b / 2);
                let mut first = std::mem::take(&mut paths[a / 2]);
                let back = |p: &mut Vec<Seam>| {
                    p.reverse();
                    p.iter_mut().for_each(|s| s.tangent = scale(s.tangent, -1.));
                };
                if a % 2 == 0 {
                    back(&mut first);
                }
                if b % 2 == 1 {
                    back(&mut second);
                }
                first.extend(second.into_iter().skip(1));
                paths[a / 2] = first;
                continue 'join;
            }
            break;
        }
        let mut corners = vec![];
        for i in 0..2 * paths.len() {
            let z = place(&paths, i);
            let ends = about(&paths, z.point);
            if ends.len() % 2 == 1 {
                return Err("an end of it is loose");
            }
            if ends[0] == i && ends.len() == 2 && ends[0] / 2 != ends[1] / 2 {
                corners.push([ends[0], ends[1]].map(|e| place(&paths, e).sides[0]));
            }
        }
        // A closed one ends where it begins, on both of its sheets.
        for p in &mut paths {
            let n = p.len() - 1;
            if norm(sub(p[0].point, p[n].point)) < near {
                let (first, last) = (p[0], p[n]);
                p[n].point = first.point;
                let turned = p[n].sides[0].generator == first.sides[0].generator
                    && dot(first.tangent, last.tangent) < 0.99;
                if turned {
                    return Err("a closed part of it has a corner");
                }
            }
        }
        Ok(Outline { paths, corners })
    }
}
