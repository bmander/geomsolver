//! The sheets of a closed motion, cut at one instant.
//!
//! What bounds a sheet on a circle of times may go round it, and no chart in
//! [0, 1] holds that. So every sheet is parted along the contacts of the
//! instant the turn begins at. A trim whose visit passes that instant is
//! divided there, and the contacts join the places where it was: along an
//! edge between them two and two, and over a face from each along the
//! contact's curve to the next. Contacts that no trim meets are closed loops.
//!
//! A trim that goes round has no end, so nothing is open where it was not
//! found. But the contact it bounds then goes out of sight at the cut with no
//! pass there, and that is a place beside it to look for it from.
//!
//! A contact also ends where it comes to a point that the motion leaves still
//! (`still.rs`). The sheet has the tip of a cone there, and nothing trims it:
//! the end of the sheet and its beginning are joined at that point.
use super::*;
use Generator::{Edge, Face, Slid, Start};
use SeamKind::{Boundary, Crossing, Smooth, Tangent};
use super::tracing::Missed;
use std::collections::BTreeMap;

/// Where a side of a trim passes the instant of the cut.
#[derive(Clone, Copy, Debug)]
struct Pass {
    hit: Hit,
    /// The outward normal of the sheet that trims this one, at a crossing.
    /// Its sheet is seen on the side that points to.
    trims: Option<V>,
}

/// A trim divided: the part before, the part after, and the pass of each of
/// its sides, with the time its sheet has at the end of the part before.
struct Division {
    parts: [usize; 2],
    pass: [Option<(usize, usize)>; 2],
}

fn failed(what: impl std::fmt::Display) -> KernelError {
    KernelError::failed(format!("the cut of a closed motion {what}"))
}

/// Why there is no cut: places beside trims that were not found, if those are
/// known, and what to say if they are not found again.
pub(in crate::swept::degree) struct Lost {
    pub missed: Vec<Missed>,
    pub why: KernelError,
}
impl From<KernelError> for Lost {
    fn from(why: KernelError) -> Self {
        Self { missed: vec![], why }
    }
}

/// What a walk along a contact came to.
enum End {
    Pass(usize),
    Start,
    /// The contact goes no further on its face.
    Stuck,
}

/// A seam's station with its times unrolled along the trace.
type Station = (Seam, [f64; 2]);

/// Where a contact at the cut ends.
#[derive(Clone, Copy, Debug)]
enum Tip {
    Pass(usize),
    /// At a point that stands still.
    Still,
}

/// A contact at the cut, and what is at its ends unless it closes on itself.
type Stretch = (Vec<Seam>, Option<[Tip; 2]>);

/// A station of the cut, where the end of a sheet meets its beginning.
fn both_ends(h: Hit, tangent: V) -> Seam {
    let sides = [0., 1.].map(|t| Hit { args: [h.args[0], h.args[1], t], ..h });
    Seam { kind: Smooth, sides, point: h.point, tangent }
}

impl Envelope<'_> {
    /// The seam through the section at `p`, begun from a station of it.
    fn along_seam(&self, from: &Seam, p: V, across: Option<V>) -> Option<Seam> {
        let gens = from.sides.map(|h| h.generator);
        let t = from.sides[0].args[2];
        let edge_u = |i: usize, u: f64| solve::unwrap_edge(self.tool.edge(self.edges[i]), u);
        let mut s = match (from.kind, gens) {
            (Crossing, _) => {
                let [a, b] = from.sides.map(|h| h.normal);
                let way = normalised(cross(a, b))?;
                let axis = across.filter(|d| dot(*d, way).abs() > 0.5);
                let axis = axis.map_or(way, |d| scale(d, dot(d, way).signum()));
                self.untrimmed_crossing(from.sides, p, axis)?
            }
            (Tangent, [Edge(i), Face(j)]) => {
                let u = edge_u(i, from.sides[0].args[0]);
                self.section_contact(i, [u, t], j, None, Some(p), across).ok()??
            }
            (Tangent, [Face(j), Edge(i)]) => {
                let u = edge_u(i, from.sides[1].args[0]);
                let mut s = self.section_contact(i, [u, t], j, None, Some(p), across).ok()??;
                s.sides.swap(0, 1);
                s
            }
            (Smooth, [Face(j), Face(k)]) => {
                let near = self.path.at(t).ok()?.inverse().point(p);
                let common = self.edges.iter().enumerate().filter(|(_, &e)| {
                    let has = |f: usize| self.tool.edge_uses(e).iter().any(|u| u.face.index() == f);
                    has(j) && has(k)
                });
                common
                    .filter_map(|(i, &e)| {
                        let (u, _) = boundary::nearest(self.tool.edge(e), near)?;
                        self.section_contact(i, [u, t], j, Some(k), Some(p), across).ok()?
                    })
                    .min_by(|a, b| norm(sub(a.point, p)).total_cmp(&norm(sub(b.point, p))))?
            }
            (Boundary, _) => self.boundary_across(from.sides, p, across).ok()??,
            _ => return None,
        };
        if dot(s.tangent, from.tangent) < 0. {
            s.tangent = scale(s.tangent, -1.);
        }
        s.kind = from.kind;
        (s.sides.map(|h| h.generator) == gens).then_some(s)
    }

    /// Where the time of one side is `at`, between two stations.
    fn passing(&self, a: &Station, b: &Station, side: usize, at: f64) -> Option<Station> {
        let [mut lo, mut hi] = [0., 1.];
        let [mut f, mut g] = [a.1[side] - at, b.1[side] - at];
        let mut best: Option<(f64, Station)> = None;
        let mut near = if f.abs() < g.abs() { *a } else { *b };
        // Every place of the step is read in the one plane across it. In the
        // plane across the last station found, what is read at a place depends
        // on the way to it, and a bracket can close where there is nothing.
        let across = normalised(sub(b.0.point, a.0.point));
        for _ in 0..80 {
            let w = if f == g { 0.5 * (lo + hi) } else { (lo * g - hi * f) / (g - f) };
            let w = if w > lo && w < hi { w } else { 0.5 * (lo + hi) };
            let p = add(scale(a.0.point, 1. - w), scale(b.0.point, w));
            let s = [&near.0, &a.0, &b.0].into_iter().find_map(|s| self.along_seam(s, p, across))?;
            let (now, then) = (s.sides.map(|h| h.args[2]), near.0.sides.map(|h| h.args[2]));
            let times = [0, 1].map(|k| near.1[k] + lag(now[k], then[k]));
            near = (s, times);
            let r = times[side] - at;
            if best.as_ref().is_none_or(|q| r.abs() < q.0) {
                best = Some((r.abs(), near));
            }
            if r.abs() < 1e-14 || hi - lo < 1e-15 {
                break;
            }
            if (r < 0.) == (f < 0.) {
                (lo, f) = (w, r);
                g *= 0.5;
            } else {
                (hi, g) = (w, r);
                f *= 0.5;
            }
        }
        // Halving a value for speed leaves its sign, and so the bracket.
        best.filter(|q| q.0 < 1e-9).map(|q| q.1)
    }

    /// The outermost sheet at `p` along `normal` is `g`'s.
    fn shows(&self, g: Generator, p: V, normal: V) -> Result<bool, KernelError> {
        let here = |h: &Hit| h.generator == g && h.distance.abs() < self.tol * 1e4;
        Ok(self.section(p, normal)?.iter().any(|h| here(h) && dot(h.normal, normal) > 0.))
    }

    /// A station of an edge at the instant of the cut.
    fn edge_at_cut(&self, i: usize, u: f64, side: V) -> Option<Seam> {
        let e = self.tool.edge(self.edges[i]);
        let EdgeCurve::Curve(c) = &e.curve else { return None };
        let m = self.path.at(self.span[0]).ok()?;
        let (q, du) = c.d1(solve::unwrap_edge(e, u));
        let tangent = normalised(m.vector(du))?;
        let n = normalised(cross(tangent, m.vector(Twist::body(m).velocity(q))))?;
        let normal = if dot(n, side) < 0. { scale(n, -1.) } else { n };
        let point = m.point(q);
        let h = Hit { generator: Edge(i), args: [u, 0., 0.], normal, point, distance: 0. };
        Some(both_ends(h, tangent))
    }

    /// An edge at the cut from `a` to `b`, which may be past its own start.
    fn edge_cut(&self, i: usize, [a, b]: [f64; 2], normal: V) -> Option<Vec<Seam>> {
        const STEPS: usize = 32;
        let mut side = normal;
        (0..=STEPS)
            .map(|k| {
                let s = self.edge_at_cut(i, a + (b - a) * k as f64 / STEPS as f64, side)?;
                side = s.sides[0].normal;
                Some(s)
            })
            .collect()
    }

    /// A station of a face's contact at the cut, in the section at `p`.
    fn face_at_cut(&self, j: usize, args: V, p: V, way: V) -> Option<Seam> {
        // From the place in the face that is under `p`, for at the start of a
        // line there may be more than one way to go.
        let m = self.path.at(self.span[0]).ok()?;
        let (x, a, b) = self.tool.faces()[j].surface.d1([args[0], args[1]]);
        let off = m.inverse().vector(sub(p, m.point(x)));
        let [aa, ab, bb, x, y] = [dot(a, a), dot(a, b), dot(b, b), dot(off, a), dot(off, b)];
        let det = aa * bb - ab * ab;
        let args = if det > 0. {
            [args[0] + (x * bb - y * ab) / det, args[1] + (y * aa - x * ab) / det, args[2]]
        } else {
            args
        };
        let cap = Hit { generator: Start(j), args, normal: way, point: p, distance: 0. };
        let mut s = self.cap_station(cap, p).ok()??;
        if dot(s.tangent, way) < 0. {
            s.tangent = scale(s.tangent, -1.);
        }
        Some(both_ends(s.sides[1], s.tangent))
    }

    /// The way a face's contact leaves a ridge at the cut. The ridge is a
    /// contact too, so what is read has no slope where they cross, and the
    /// two run where it does not bend either.
    fn off_ridge(&self, j: usize, uv: [f64; 2], m: Motion, ridge: V) -> Option<V> {
        let read = |uv: [f64; 2]| self.contact(j, [uv[0], uv[1], self.span[0]], m);
        let (_, fu, fv, ..) = read(uv)?;
        let near = [fu, fv].map(|f| 1e-5 * self.size / norm(f));
        let bend = |k: usize| {
            let (mut a, mut b) = (uv, uv);
            a[k] -= near[k];
            b[k] += near[k];
            let (a, b) = (read(a)?.4, read(b)?.4);
            Some([0, 1].map(|i| (b[i] - a[i]) / (2. * near[k])))
        };
        let [[uu, x], [y, vv]] = [bend(0)?, bend(1)?];
        let uv = 0.5 * (x + y);
        // Both roots without the difference of two near equals.
        let root = (uv * uv - uu * vv).max(0.).sqrt();
        let q = -(uv + if uv < 0. { -root } else { root });
        let ways = [[q, uu], [vv, q]].map(|[x, y]| normalised(m.vector(add(scale(fu, x), scale(fv, y)))));
        let off = |w: &V| norm(cross(*w, m.vector(ridge)));
        ways.into_iter().flatten().max_by(|a, b| off(a).total_cmp(&off(b)))
    }

    /// Along the contact of face `j` from `s` until a pass, whose number is
    /// given, or round to where it began.
    fn walk_cut(&self, j: usize, s: Seam, passes: &[(usize, V)]) -> (Vec<Seam>, End) {
        let (most, least) = (self.size / 100., self.size * 1e-7);
        let mut h = self.size / 2000.;
        let mut out = vec![s];
        for _ in 0..20000 {
            let s = out[out.len() - 1];
            // How far ahead a place is, where it is straight ahead.
            let ahead = |p: V| {
                let d = sub(p, s.point);
                let x = dot(d, s.tangent);
                let off = norm(sub(d, scale(s.tangent, x)));
                (x > 0. && x <= 1.5 * h && off < 2. * h).then_some((x, off <= 0.1 * x))
            };
            let next = passes
                .iter()
                .filter_map(|&(k, p)| ahead(p).map(|(x, on)| (x, on, k)))
                .min_by(|a, b| a.0.total_cmp(&b.0));
            if let Some((x, on, k)) = next {
                if on {
                    return (out, End::Pass(k));
                }
                h = 0.5 * x;
            } else if out.len() > 3 {
                if let Some((x, on)) = ahead(out[0].point) {
                    if on && dot(s.tangent, out[0].tangent) > 0.9 {
                        out.push(out[0]);
                        return (out, End::Start);
                    }
                    h = 0.5 * x;
                }
            }
            let args = s.sides[0].args;
            let q = self.face_at_cut(j, args, add(s.point, scale(s.tangent, h)), s.tangent);
            let q = q.filter(|q| {
                let way = sub(q.point, s.point);
                let n = norm(way);
                n > 0.5 * h
                    && n < 1.5 * h
                    && dot(way, s.tangent) > 0.995 * n
                    && dot(q.tangent, s.tangent) > 0.98
                    && dot(q.sides[0].normal, s.sides[0].normal) > 0.95
            });
            match q {
                Some(q) => {
                    out.push(q);
                    h = (1.5 * h).min(most);
                }
                None => h *= 0.4,
            }
            if h < least {
                break;
            }
        }
        (out, End::Stuck)
    }

    /// Beside where a line of the cut that is seen where it starts goes out
    /// of sight, or where it stops.
    fn out_of_sight(&self, line: &[Seam], stops: bool) -> Option<Missed> {
        let seen = |s: &Seam| self.shows(s.sides[0].generator, s.point, s.sides[0].normal).is_ok_and(|x| x);
        // The first stations are beside the pass it starts at.
        let first = line.iter().skip(1).position(seen)? + 1;
        if first > 8 {
            return None;
        }
        let at = |k: usize| line[k].point;
        let normal = |k: usize| line[k].sides[0].normal;
        if let Some(k) = (first + 1..line.len()).find(|&k| !seen(&line[k])) {
            return Some(Missed { under: at(k), clear: vec![[at(k), at(k - 1)]], normal: normal(k) });
        }
        let last = line[line.len() - 1];
        let beyond = add(last.point, scale(last.tangent, self.size * 1e-3));
        stops.then(|| Missed { under: beyond, clear: vec![[beyond, last.point]], normal: last.sides[0].normal })
    }

    /// The places of an edge at the cut where it goes out of sight and no
    /// trim passes.
    fn edge_out_of_sight(&self, i: usize, passes: &[(usize, Pass)]) -> Vec<Missed> {
        const PARTS: usize = 64;
        let e = self.tool.edge(self.edges[i]);
        let [a, b] = e.t;
        let mut out = vec![];
        for side in [1., -1.] {
            let mut line: Vec<(f64, Seam)> = vec![];
            for k in 0..=PARTS {
                let u = a + (b - a) * (k as f64).clamp(1e-3, PARTS as f64 - 1e-3) / PARTS as f64;
                let toward = line.last().map_or([0.; 3], |s| s.1.sides[0].normal);
                let Some(mut s) = self.edge_at_cut(i, u, toward) else { return out };
                if k == 0 {
                    s.sides.iter_mut().for_each(|h| h.normal = scale(h.normal, side));
                }
                line.push((u, s));
            }
            let seen: Vec<bool> =
                line.iter().map(|(_, s)| self.shows(Edge(i), s.point, s.sides[0].normal).is_ok_and(|x| x)).collect();
            for k in 1..line.len() {
                let [x, y] = [line[k - 1].0, line[k].0];
                let passed = passes.iter().any(|p| {
                    let u = solve::unwrap_edge(e, p.1.hit.args[0]);
                    let room = 0.1 * (y - x);
                    x - room <= u && u <= y + room
                });
                if seen[k - 1] == seen[k] || passed {
                    continue;
                }
                let (under, clear) = if seen[k] { (k - 1, k) } else { (k, k - 1) };
                let at = |k: usize| line[k].1.point;
                let normal = line[clear].1.sides[0].normal;
                out.push(Missed { under: at(under), clear: vec![[at(under), at(clear)]], normal });
            }
            // An open edge has another sheet beside its end.
            for (k, way, end) in [(0, -1., a), (PARTS, 1., b)] {
                let near = 0.1 * (b - a) / PARTS as f64;
                let ends = |p: &(usize, Pass)| (p.1.hit.args[0] - end).abs() < near;
                if e.closed() || !seen[k] || passes.iter().any(ends) {
                    continue;
                }
                let s = &line[k].1;
                let under = add(s.point, scale(s.tangent, way * self.size * 1e-3));
                let clear = vec![[under, s.point]];
                out.push(Missed { under, clear, normal: s.sides[0].normal });
            }
        }
        out
    }

    /// The stretches of an edge that are seen at the cut.
    fn edge_cuts(&self, i: usize, passes: &[(usize, Pass)]) -> Result<Vec<Stretch>, Lost> {
        let e = self.tool.edge(self.edges[i]);
        let [a, b] = e.t;
        let EdgeCurve::Curve(_) = &e.curve else { return Ok(vec![]) };
        let lost = || failed(format!("leaves edge {i} without a side"));
        if passes.is_empty() {
            if !e.closed() {
                // Nor does an edge that is seen all along say so.
                let missed = self.edge_out_of_sight(i, passes);
                if missed.is_empty() {
                    return Ok(vec![]);
                }
                let why = failed(format!("meets no trim of edge {i}, which is seen"));
                return Err(Lost { missed, why });
            }
            // An edge has two sides, and one shows if any does.
            let from = a + 0.381 * (b - a);
            let Some(s) = self.edge_at_cut(i, from, [0.; 3]) else { return Ok(vec![]) };
            for n in [s.sides[0].normal, scale(s.sides[0].normal, -1.)] {
                if self.shows(Edge(i), s.point, n)? {
                    let line = self.edge_cut(i, [from, from + b - a], n).ok_or_else(lost)?;
                    return Ok(vec![(line, None)]);
                }
            }
            return Ok(vec![]);
        }
        let mut order: Vec<(f64, usize, Pass)> =
            passes.iter().map(|&(k, p)| (solve::unwrap_edge(e, p.hit.args[0]), k, p)).collect();
        order.sort_by(|x, y| x.0.total_cmp(&y.0));
        let n = order.len();
        if n % 2 != 0 {
            let why = failed(format!("meets edge {i} at {n} places"));
            return Err(Lost { missed: self.edge_out_of_sight(i, passes), why });
        }
        let end = |k: usize| if k < n { order[k].0 } else { order[k - n].0 + (b - a) };
        let mut from = 0;
        if e.closed() {
            let known = order.iter().enumerate().find_map(|(k, (u, _, p))| {
                let ahead = dot(self.edge_at_cut(i, *u, p.hit.normal)?.tangent, p.trims?) > 0.;
                Some((k + usize::from(!ahead)) % 2)
            });
            from = match known {
                Some(k) => k,
                None => {
                    // The side is carried there from the pass. Along half of a
                    // flat edge the normal turns half round, and at the middle
                    // it is square to what it was.
                    let line = self.edge_cut(i, [end(0), end(1)], order[0].2.hit.normal).ok_or_else(lost)?;
                    let s = line[line.len() / 2];
                    usize::from(!self.shows(Edge(i), s.point, s.sides[0].normal)?)
                }
            };
        }
        (from..from + n)
            .step_by(2)
            .map(|k| {
                let normal = order[k % n].2.hit.normal;
                let line = self.edge_cut(i, [end(k), end(k + 1)], normal).ok_or_else(lost)?;
                let ends = [k, k + 1].map(|k| Tip::Pass(order[k % n].1));
                Ok::<_, Lost>((line, Some(ends)))
            })
            .collect()
    }

    /// The stretches of a face's contact that are seen at the cut.
    fn face_cuts(&self, j: usize, passes: &[(usize, Pass)]) -> Result<Vec<Stretch>, Lost> {
        let mut out: Vec<Stretch> = vec![];
        // The points that stand still and are seen come after the passes.
        let mut still: Vec<Still> = vec![];
        for s in self.still().iter().filter(|s| s.face == j) {
            if self.tip_shows(s)? {
                still.push(*s);
            }
        }
        let place = |k: usize| match passes.get(k) {
            Some(p) => p.1.hit.point,
            None => still[k - passes.len()].point,
        };
        let mut used = vec![false; passes.len() + still.len()];
        for at in 0..passes.len() {
            if used[at] {
                continue;
            }
            let (id, pass) = passes[at];
            let others: Vec<(usize, V)> =
                (0..used.len()).filter(|&k| k != at && !used[k]).map(|k| (k, place(k))).collect();
            let from = pass.hit.point;
            let lost = || failed(format!("cannot follow the contact of face {j} from {from:?}"));
            // The contact at the pass itself, whose ends a face can hide.
            let m = self.path.at(self.span[0])?;
            let [u, v, _] = pass.hit.args;
            let there = self.contact(j, [u, v, self.span[0]], m);
            let (_, fu, fv, _, [gu, gv, _]) = there.ok_or_else(lost)?;
            let along = match self.ridge(j, self.tool.faces()[j].surface.point([u, v])) {
                Some(ridge) => self.off_ridge(j, [u, v], m, ridge),
                None => normalised(m.vector(sub(scale(fu, gv), scale(fv, gu)))),
            };
            let along = along.ok_or_else(lost)?;
            let ways = [along, scale(along, -1.)];
            let ways: Vec<V> = match pass.trims {
                Some(n) => ways.into_iter().filter(|w| dot(*w, n) > 0.).collect(),
                None => ways.to_vec(),
            };
            let mut found = None;
            let mut missed = vec![];
            for way in ways {
                let (mut line, end) = self.walk_cut(j, both_ends(pass.hit, way), &others);
                let End::Pass(k) = end else {
                    missed.push((line, matches!(end, End::Stuck)));
                    continue;
                };
                let last = line[line.len() - 1];
                line.push(match passes.get(k) {
                    Some(p) => both_ends(p.1.hit, last.tangent),
                    None => self.end_still(&still[k - passes.len()], last.sides[0], last.tangent),
                });
                if pass.trims.is_none() && passes.get(k).is_none_or(|p| p.1.trims.is_none()) {
                    let s = if line.len() > 2 {
                        line[line.len() / 2]
                    } else {
                        let mid = scale(add(line[0].point, line[1].point), 0.5);
                        self.face_at_cut(j, line[0].sides[0].args, mid, way).ok_or_else(lost)?
                    };
                    if !self.shows(Face(j), s.point, s.sides[0].normal)? {
                        missed.push((line, false));
                        continue;
                    }
                }
                found = Some((k, line));
                break;
            }
            let (k, line) = found.ok_or_else(|| Lost {
                missed: missed.iter().filter_map(|(l, stops)| self.out_of_sight(l, *stops)).collect(),
                why: lost(),
            })?;
            (used[at], used[k]) = (true, true);
            let end = passes.get(k).map_or(Tip::Still, |p| Tip::Pass(p.0));
            out.push((line, Some([Tip::Pass(id), end])));
        }
        // From one such point to another there is no trim to start from.
        for at in passes.len()..used.len() {
            if used[at] {
                continue;
            }
            let tip = still[at - passes.len()];
            let lost = || {
                let at = tip.point;
                failed(format!("cannot follow the contact of face {j} from where it stands still, {at:?}"))
            };
            let others: Vec<(usize, V)> = (passes.len()..used.len())
                .filter(|&k| k != at && !used[k])
                .map(|k| (k, place(k)))
                .collect();
            let from = self.from_still(&tip).ok_or_else(lost)?;
            let (mut line, end) = self.walk_cut(j, from, &others);
            let End::Pass(k) = end else {
                let missed = self.out_of_sight(&line, matches!(end, End::Stuck));
                let missed = missed.into_iter().collect();
                return Err(Lost { missed, why: lost() });
            };
            let last = line[line.len() - 1];
            line.push(self.end_still(&still[k - passes.len()], last.sides[0], last.tangent));
            (used[at], used[k]) = (true, true);
            out.push((line, Some([Tip::Still, Tip::Still])));
        }
        self.face_loops(j, passes, &mut out)?;
        Ok(out)
    }

    /// The contact at the cut at a point that stands still, on the way out of
    /// it along the nappe that bounds the sweep.
    fn from_still(&self, at: &Still) -> Option<Seam> {
        let [u, v] = at.uv;
        let m = self.path.at(self.span[0]).ok()?;
        let (_, fu, fv, _, [gu, gv, _]) = self.contact(at.face, [u, v, self.span[0]], m)?;
        let way = normalised(m.vector(sub(scale(fu, gv), scale(fv, gu))))?;
        let way = scale(way, dot(way, at.out).signum());
        let n = normalised(m.vector(cross(fu, fv)))?;
        let normal = scale(n, if self.tool.faces()[at.face].reversed { -1. } else { 1. });
        let generator = Face(at.face);
        let hit = Hit { generator, args: [u, v, 0.], normal, point: at.point, distance: 0. };
        Some(self.end_still(at, hit, way))
    }

    /// The sheet at such a point is seen, just beside it.
    fn tip_shows(&self, at: &Still) -> Result<bool, KernelError> {
        // One that is held has no pose of the tool about it to be hidden in,
        // or it would not have been found.
        if self.axis().is_none() {
            return Ok(true);
        }
        let Some(s) = self.from_still(at) else { return Ok(false) };
        let p = add(s.point, scale(s.tangent, self.size / 2000.));
        let Some(s) = self.face_at_cut(at.face, s.sides[0].args, p, s.tangent) else {
            return Ok(false);
        };
        self.shows(Face(at.face), s.point, s.sides[0].normal)
    }

    fn end_still(&self, at: &Still, near: Hit, tangent: V) -> Seam {
        both_ends(Hit { args: [at.uv[0], at.uv[1], 0.], point: at.point, ..near }, tangent)
    }

    /// Contacts of a face at the cut that close without meeting a trim.
    fn face_loops(
        &self,
        j: usize,
        passes: &[(usize, Pass)],
        out: &mut Vec<Stretch>,
    ) -> Result<(), KernelError> {
        const CELLS: usize = 40;
        let t = self.span[0];
        let m = self.path.at(t)?;
        let dom = &self.domains[j];
        let at = |a: usize, b: usize| {
            let f = |k: usize, i: usize| (dom.hi[k] - dom.lo[k]) * (i as f64 + 0.5) / CELLS as f64;
            [dom.lo[0] + f(0, a), dom.lo[1] + f(1, b)]
        };
        let value = |a: usize, b: usize| {
            let [u, v] = at(a, b);
            let (_, fu, fv, w, _) = self.contact(j, [u, v, t], m)?;
            Some(dot(cross(fu, fv), w))
        };
        let values: Vec<Option<f64>> =
            (0..CELLS * CELLS).map(|k| value(k / CELLS, k % CELLS)).collect();
        let still = self.still().iter().filter(|s| s.face == j).map(|s| s.point);
        let marks: Vec<(usize, V)> =
            passes.iter().map(|p| p.1.hit.point).chain(still).enumerate().collect();
        let points = |line: &[Seam]| line.iter().map(|s| s.point).collect::<Vec<V>>();
        let mut seen: Vec<Vec<V>> = out.iter().map(|l| points(&l.0)).collect();
        for k in 0..CELLS * CELLS {
            let (a, b) = (k / CELLS, k % CELLS);
            for (c, d) in [(a + 1, b), (a, b + 1)] {
                if c == CELLS || d == CELLS {
                    continue;
                }
                let (Some(x), Some(y)) = (values[k], values[c * CELLS + d]) else { continue };
                if (x > 0.) == (y > 0.) {
                    continue;
                }
                let w = x / (x - y);
                let [p, q] = [at(a, b), at(c, d)];
                let uv = [p[0] + w * (q[0] - p[0]), p[1] + w * (q[1] - p[1])];
                let Some((point, ..)) = self.contact(j, [uv[0], uv[1], t], m) else { continue };
                let start = self.face_at_cut(j, [uv[0], uv[1], t], m.point(point), [0.; 3]);
                let Some(s) = start else { continue };
                let on = |l: &Vec<V>| {
                    l.windows(2).any(|e| {
                        let d = sub(e[1], e[0]);
                        let f = (dot(sub(s.point, e[0]), d) / dot(d, d)).clamp(0., 1.);
                        let off = norm(sub(s.point, add(e[0], scale(d, f))));
                        off < 0.05 * norm(d) + self.size * 1e-6
                    })
                };
                if seen.iter().any(on) {
                    continue;
                }
                let (line, end) = self.walk_cut(j, s, &marks);
                if matches!(end, End::Stuck) {
                    continue;
                }
                seen.push(points(&line));
                if matches!(end, End::Start) && self.shows(Face(j), s.point, s.sides[0].normal)? {
                    out.push((line, None));
                }
            }
        }
        Ok(())
    }

    /// Part every sheet at the instant the turn begins, and state the times
    /// of each part in [0, 1].
    pub(in crate::swept::degree) fn cut(
        &self,
        (paths, net): (Vec<Vec<Seam>>, Network),
    ) -> Result<(Vec<Vec<Seam>>, Network), Lost> {
        let mut passes: BTreeMap<Generator, Vec<(usize, Pass)>> = BTreeMap::new();
        let mut parts: Vec<Vec<Seam>> = vec![vec![]; paths.len()];
        let mut last: Vec<usize> = (0..paths.len()).collect();
        let mut divisions: Vec<Division> = vec![];
        let mut count = 0;
        for (i, path) in paths.iter().enumerate() {
            let mut line: Vec<Station> = vec![];
            // The stations where a side passes the cut, and which do.
            let mut at: Vec<(usize, [bool; 2])> = vec![];
            for s in path {
                let own = s.sides.map(|h| h.args[2]);
                let times = match line.last() {
                    Some((q, x)) => [0, 1].map(|k| x[k] + lag(own[k], q.sides[k].args[2])),
                    None => own,
                };
                let mut here: Station = (*s, times);
                // The outline of a kept surface has a station there. That
                // surface is one sheet at all times.
                if let Some(k) = (0..2).find(|&k| matches!(s.sides[1 - k].generator, Slid(_))) {
                    let near = times[k].round();
                    let there = (times[k] - near).abs() < 1e-9;
                    if there {
                        here.1[k] = near;
                    }
                    let passes = |q: &Station| (q.1[k] < near) != (times[k] < near) && q.1[k] != near;
                    if there && !line.is_empty() && line.len() + 1 < path.len() {
                        at.push((line.len(), [k == 0, k == 1]));
                    } else if !there && line.last().is_some_and(passes) {
                        return Err(failed("leaves out a station of an outline").into());
                    }
                    line.push(here);
                    continue;
                }
                if let Some(&before) = line.last() {
                    let mut found: Vec<(f64, Station, [bool; 2])> = vec![];
                    let way = sub(s.point, before.0.point);
                    for k in 0..2 {
                        let [x, y] = [before.1[k], times[k]];
                        let c = x.max(y).floor();
                        if c <= x.min(y) {
                            continue;
                        }
                        let both = s.kind != Crossing;
                        if both && k == 1 && !found.is_empty() {
                            continue;
                        }
                        let mut z = self.passing(&before, &here, k, c).ok_or_else(|| {
                            let of = s.sides.map(|h| h.generator);
                            failed(format!("cannot part a {:?} of {of:?} at {:?}", s.kind, s.point))
                        })?;
                        z.1[k] = c;
                        if both {
                            z.1[1 - k] = z.1[1 - k].round();
                        }
                        let along = dot(sub(z.0.point, before.0.point), way);
                        found.push((along, z, [both || k == 0, both || k == 1]));
                    }
                    found.sort_by(|a, b| a.0.total_cmp(&b.0));
                    for (_, z, sides) in found {
                        at.push((line.len(), sides));
                        line.push(z);
                    }
                }
                line.push(here);
            }
            // Times of a part are of one turn on each side.
            let mut starts = vec![0];
            starts.extend(at.iter().map(|a| a.0));
            let mut ids = vec![];
            for (n, &a) in starts.iter().enumerate() {
                let b = starts.get(n + 1).copied().unwrap_or(line.len() - 1);
                let mut piece: Vec<Seam> = line[a..=b].iter().map(|s| s.0).collect();
                for k in 0..2 {
                    let times = || line[a..=b].iter().map(|s| s.1[k]);
                    let ends = [times().fold(f64::MAX, f64::min), times().fold(f64::MIN, f64::max)];
                    let turn = (0.5 * (ends[0] + ends[1])).floor();
                    for (s, t) in piece.iter_mut().zip(times()) {
                        s.sides[k].args[2] = t - turn;
                    }
                }
                if piece.iter().flat_map(|s| s.sides).any(|h| !(0. ..=1.).contains(&h.args[2])) {
                    return Err(failed("leaves a trim on two turns").into());
                }
                let id = if n == 0 { i } else { parts.len() };
                if n == 0 {
                    parts[i] = piece;
                } else {
                    parts.push(piece);
                }
                ids.push(id);
            }
            last[i] = ids[ids.len() - 1];
            for (n, (k, sides)) in at.into_iter().enumerate() {
                let z = line[k].0;
                let pass = [0, 1].map(|s| {
                    sides[s].then(|| {
                        let trims = (z.kind == Crossing).then_some(z.sides[1 - s].normal);
                        let mut hit = z.sides[s];
                        hit.point = z.point;
                        passes.entry(hit.generator).or_default().push((count, Pass { hit, trims }));
                        let end = parts[ids[n]][parts[ids[n]].len() - 1].sides[s].args[2];
                        count += 1;
                        (count - 1, usize::from(end == 1.))
                    })
                });
                divisions.push(Division { parts: [ids[n], ids[n + 1]], pass });
            }
        }
        let none = vec![];
        let of = |g: Generator| passes.get(&g).unwrap_or(&none);
        let edges = crate::util::par::indices(self.edges.len(), |i| self.edge_cuts(i, of(Edge(i))));
        let n = self.tool.faces().len();
        let faces = crate::util::par::indices(n, |j| self.face_cuts(j, of(Face(j))));
        // All that is missing at the cut is looked for at once.
        let (mut found, mut lost) = (vec![], None::<Lost>);
        for part in edges.into_iter().chain(faces) {
            match (part, &mut lost) {
                (Ok(part), _) => found.extend(part),
                (Err(more), Some(lost)) => lost.missed.extend(more.missed),
                (Err(first), none) => *none = Some(first),
            }
        }
        if let Some(lost) = lost {
            return Err(lost);
        }
        let mut vertices = net.vertices;
        for (v, fan) in &mut vertices {
            v.sectors.iter_mut().for_each(|h| h.args[2] -= h.args[2].floor());
            fan.iter_mut().filter(|u| u.last).for_each(|u| u.arc = last[u.arc]);
        }
        let mut tips: Vec<Option<EndUse>> = vec![None; count];
        for (line, ends) in found {
            let arc = parts.len();
            match ends {
                Some(ends) => {
                    for (end, tip) in ends.into_iter().enumerate() {
                        let k = if end == 0 { 0 } else { line.len() - 1 };
                        let Tip::Pass(pass) = tip else {
                            // Between two seams that end there, the one after
                            // the instant and the one before it.
                            let z = line[k];
                            let about = |(v, fan): &(Junction, Vec<EndUse>)| {
                                if fan.len() < 2 || norm(sub(v.point, z.point)) > self.source_threshold() {
                                    return None;
                                }
                                (0..fan.len()).find(|&i| {
                                    let before = end_seam(&parts, fan[(i + fan.len() - 1) % fan.len()]);
                                    let after = end_seam(&parts, fan[i]);
                                    after.kind == Smooth
                                        && after.sides[0].generator == z.sides[0].generator
                                        && after.sides[0].args[2] < before.sides[1].args[2]
                                })
                            };
                            let here = vertices.iter().enumerate().find_map(|(n, v)| Some((n, about(v)?)));
                            if let Some((n, i)) = here {
                                let (v, fan) = &mut vertices[n];
                                v.sectors.insert(i, z.sides[1]);
                                fan.insert(i, EndUse::at(2 * arc + end, 1));
                                continue;
                            }
                            let sectors = vec![line[k].sides[0]];
                            let corner = Junction { point: line[k].point, sectors, gap: 0. };
                            vertices.push((corner, vec![EndUse::at(2 * arc + end, 0)]));
                            continue;
                        };
                        if tips[pass].replace(EndUse::at(2 * arc + end, 0)).is_some() {
                            return Err(failed("meets a trim twice in one place").into());
                        }
                    }
                }
                None => {
                    let ends = vec![EndUse::at(2 * arc, 0), EndUse::at(2 * arc + 1, 1)];
                    vertices.push((Junction::at(line[0]), ends));
                }
            }
            parts.push(line);
        }
        for d in &divisions {
            let tip = |(pass, side): (usize, usize)| {
                let u = tips[pass].ok_or_else(|| failed("leaves a trim it passes unmet"))?;
                Ok::<_, KernelError>(EndUse { side, ..u })
            };
            let [p, q] = [2 * d.parts[0] + 1, 2 * d.parts[1]];
            let fan = match d.pass {
                [Some(g), None] => vec![EndUse::at(p, 1), tip(g)?, EndUse::at(q, 0)],
                [None, Some(g)] => vec![EndUse::at(p, 0), tip(g)?, EndUse::at(q, 1)],
                [Some(g), Some(h)] => {
                    vec![EndUse::at(p, 1), tip(g)?, EndUse::at(q, 0), tip((h.0, 1 - h.1))?]
                }
                [None, None] => continue,
            };
            let point = parts[d.parts[1]][0].point;
            // Every arc that ends here ends in the same point.
            for u in &fan {
                let line = &mut parts[u.arc];
                let k = if u.last { line.len() - 1 } else { 0 };
                line[k].point = point;
            }
            let sectors: Vec<Hit> = fan.iter().map(|&u| end_seam(&parts, u).sides[0]).collect();
            let gap = sectors.iter().fold(0f64, |m, h| m.max(norm(sub(h.point, point))));
            vertices.push((Junction { point, sectors, gap }, fan));
        }
        let net = Network::assemble(&parts, vertices)?;
        if net.wires.iter().any(|w| !w.closed) {
            return Err(failed("leaves a wire open").into());
        }
        Ok((parts, net))
    }
}
