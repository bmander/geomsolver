//! A contact that goes under its own face and comes out again.
//!
//! At a contact of an edge with a face θ is the rate at which the face, held
//! to the point, draws off it on both sides of the instant. Where θ goes
//! through nought along the contact the face covers it from the one side, a
//! moment before or after, and the contact is not on the boundary until θ
//! comes back. Between the two folds the edge's sheet meets the face's in a
//! crossing of two instants that start as one, part, and close again. It is
//! as shallow as the cube of the time between them, so no line finds it.
//!
//! With the edge's point held to the face at `h` after its own instant, the
//! height is h (a + b h / 2 + c h² / 6 + ...): the point is on its own face
//! at h = 0 whatever its instant. The crossing is the double root with that
//! one divided out.
//!
//! A contact that comes out and is not seen to go under ends the same way. The
//! crossing over the part that is under begins at the fold, and where it was
//! traced from its other end it stops short of that.
//!
//! The rim of an end pose is such a contact too, held to one instant, with
//! the other all on one side of it. What moves there is a point of the face
//! and not of an edge.
use super::*;
use Generator::{Edge, End, Face, Start};

macro_rules! say {
    ($($x:tt)*) => { if crate::timing() { eprintln!($($x)*) } };
}

/// How far apart the stations of a crossing between two folds are, in
/// millimetres, and the least it has.
const PITCH: f64 = 0.05;
const LEAST: usize = 12;

/// How many stations of a crossing beside a fold are taken back at the most.
const BACK: usize = 6;

/// How far apart the two instants of a crossing are at the least for it to be
/// solved by them, of the motion. The height between its sheets, divided by
/// the square of that, is lost in rounding below it.
const FINE: f64 = 2e-5;

/// Where the contact that ends at `end` goes under its face.
struct Fold<'a, 'b> {
    end: EndUse,
    /// The stations the end has past the last that is clear, and those from
    /// there to the fold.
    drop: usize,
    line: Vec<Seam>,
    at: [f64; 2],
    over: Over<'a, 'b>,
}

impl Fold<'_, '_> {
    fn seam(&self) -> Seam {
        self.line[self.line.len() - 1]
    }
}

impl<'b> Envelope<'b> {
    pub(super) fn dips(&self, paths: &mut Vec<Vec<Seam>>, net: Network) -> Network {
        let mut net = self.sew_folds(paths, net);
        // A contact can step over the whole of what is under. It is parted
        // at the fold that the crossing over that comes to.
        for u in net.open_ends().into_iter().flat_map(|u| [u, u.other()]) {
            if !net.is_open(u) {
                continue;
            }
            // Next to the fold its two instants are too near one another to
            // tell the way there from, and a few stations are taken back.
            let room = paths[u.arc].len().saturating_sub(2).min(BACK);
            let Some((back, (arc, k, s, tail))) = (0..=room).find_map(|n| Some((n, self.stepped_over(paths, u, n)?))) else {
                continue;
            };
            // The crossing goes over the half that is under.
            let ahead = dot(sub(end_seam(paths, u).point, s.point), s.tangent) > 0.;
            let (mut trial, mut parted) = (paths.clone(), net.clone());
            let line = &mut trial[u.arc];
            if u.last {
                line.truncate(line.len() - back);
            } else {
                line.drain(..back);
            }
            // The half that is under is kept only where it leads to a corner
            // or comes out again.
            let rest = if ahead { &paths[arc][k + 1..] } else { &paths[arc][..=k] };
            let ends = net.ends[arc][usize::from(ahead)].is_none() && rest.iter().all(|s| self.fold_rate(s).is_some_and(|r| r < 0.));
            let half = if ends {
                let line = &mut trial[arc];
                if ahead {
                    line.truncate(k + 1);
                    line.push(s);
                } else {
                    line.splice(..=k, [s]);
                }
                EndUse::at(2 * arc + usize::from(ahead), 0)
            } else {
                resolve::split_at(&mut trial, &mut parted, arc, k, s)[usize::from(!ahead)]
            };
            let Ok(mut parted) = Network::assemble(&trial, parted.vertices) else { continue };
            let end = contact_first(&trial, half);
            let mut at = s;
            at.sides = end_seam(&trial, end).sides;
            if parted.graft(&mut trial, [(Junction::at(at), vec![end, u.other()])], [], [(u, tail)]) {
                say!("dip: a contact parted at the fold at {:?}", s.point);
                (*paths, net) = (trial, parted);
            }
        }
        net
    }

    /// The contact with a fold that the crossing comes to from its station
    /// `back` from the end `u`, the station of the contact it is after, the
    /// contact there and the way of the crossing to it.
    fn stepped_over(&self, paths: &[Vec<Seam>], u: EndUse, back: usize) -> Option<(usize, usize, Seam, Vec<Seam>)> {
        let mut from = station(paths, u, back);
        if u.side == 1 {
            from.sides.swap(0, 1);
        }
        if from.kind != SeamKind::Crossing || matches!(from.sides[0].generator, Face(_)) {
            return None;
        }
        let (mut tail, at, over) = self.towards_fold(from)?;
        let p = over.at(at)?;
        if norm(sub(p, from.point)) > 4. * PITCH {
            return None;
        }
        let pair = from.sides.map(|h| h.generator);
        let (arc, k, s) = paths.iter().enumerate().find_map(|(arc, path)| {
            let first = path[0];
            if !matches!(first.kind, SeamKind::Tangent | SeamKind::Cap) || !pair.iter().all(|g| first.sides.iter().any(|h| h.generator == *g)) {
                return None;
            }
            let time = over.args(at)[2];
            let k = path.windows(2).position(|w| {
                let d = sub(w[1].point, w[0].point);
                let f = dot(sub(p, w[0].point), d) / dot(d, d);
                let [a, b] = [w[0], w[1]].map(|s| lag(s.sides[0].args[2], time));
                let off = norm(sub(p, add(w[0].point, scale(d, f))));
                0. < f && f < 1. && off < 0.25 * norm(d) && a * b <= 0. && a.abs().max(b.abs()) < 0.05 * (self.span[1] - self.span[0])
            })?;
            let sides = [Hit { args: over.args(at), ..over.held }, over.face];
            let mut s = self.contact_near(&Seam { sides, point: p, ..first }, p)?;
            if s.sides[0].generator != first.sides[0].generator {
                s.sides.swap(0, 1);
            }
            let way = sub(path[k + 1].point, path[k].point);
            s.tangent = scale(s.tangent, if dot(s.tangent, way) < 0. { -1. } else { 1. });
            Some((arc, k, s))
        })?;
        let sides = if s.sides[0].generator == from.sides[0].generator { s.sides } else { [s.sides[1], s.sides[0]] };
        tail.push(Seam { kind: SeamKind::Crossing, sides, ..s });
        Some((arc, k, s, self.apart(tail)?))
    }

    fn sew_folds(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network) -> Network {
        let contact = |u: &EndUse| matches!(paths[u.arc][0].kind, SeamKind::Tangent | SeamKind::Cap);
        let free = net.open_ends().into_iter().filter(contact).collect::<Vec<_>>();
        let folds = crate::util::par::indices(free.len(), |i| self.fold_at(paths, free[i]));
        let folds = folds.into_iter().flatten().collect::<Vec<_>>();
        let pair = |paths: &[Vec<Seam>], u: EndUse| end_seam(paths, u).sides.map(|h| h.generator);
        for (n, a) in folds.iter().enumerate() {
            // About a corner the contact runs from the edge or the end pose to
            // the face, and the crossing back.
            let corner = |f: &Fold, u: EndUse| (Junction::at(f.seam()), vec![f.end, u]);
            let ends = net.open_ends().into_iter().flat_map(|u| [u, u.other()]);
            let traced = ends.filter(|u| {
                u.arc != a.end.arc
                    && paths[u.arc][0].kind == SeamKind::Crossing
                    && pair(paths, u.other()) == pair(paths, a.end)
            });
            for u in traced.collect::<Vec<_>>() {
                if !net.is_open(a.end) || !net.is_open(u) {
                    continue;
                }
                let Some(tail) = self.to_fold(a, end_seam(paths, u.other())) else { continue };
                let mut trial = paths.clone();
                finish(&mut trial, a);
                if net.graft(&mut trial, [corner(a, u)], [], [(u.other(), tail)]) {
                    say!("dip: a crossing on to the fold at {:?}", a.seam().point);
                    *paths = trial;
                }
            }
            let others = folds[n + 1..].iter().filter(|b| pair(paths, b.end) == pair(paths, a.end));
            let others = others.collect::<Vec<_>>();
            for sign in [1., -1.] {
                if others.is_empty() || !net.is_open(a.end) {
                    break;
                }
                let Some((arc, to)) = self.from_fold(a, sign) else { continue };
                let span = self.span[1] - self.span[0];
                let there = |b: &&&Fold| {
                    let [s, t] = [b.seam(), to].map(|s| s.sides[0].args[2]);
                    norm(sub(b.seam().point, to.point)) < 64. * self.source_threshold() && lag(s, t).abs() < 1e-6 * span
                };
                let Some(b) = others.iter().find(there) else { continue };
                if !net.is_open(b.end) {
                    continue;
                }
                let mut trial = paths.clone();
                finish(&mut trial, a);
                finish(&mut trial, b);
                let id = trial.len();
                let corners = [corner(a, EndUse::at(2 * id, 1)), corner(b, EndUse::at(2 * id + 1, 1))];
                if net.graft(&mut trial, corners, [arc], []) {
                    say!("dip: a crossing from {:?} to {:?}", a.seam().point, b.seam().point);
                    *paths = trial;
                }
            }
        }
        net
    }

    /// Where to follow the crossings from that start at the folds contacts end
    /// at. One that comes out again is closed from fold to fold, but another
    /// sheet can be over it before, and it goes no further than to the corner
    /// with that.
    pub(in crate::swept::degree) fn fold_starts(&self, paths: &[Vec<Seam>], net: &Network) -> Vec<Seam> {
        /// How far apart its two instants are taken, of the motion's.
        const APART: [f64; 8] = [2e-2, 1e-2, 5e-3, 2e-3, 1e-3, 5e-4, 2e-4, 1e-4];
        let open = net.open_ends();
        let contact = |u: &EndUse| matches!(paths[u.arc][0].kind, SeamKind::Tangent | SeamKind::Cap);
        let free = open.iter().copied().filter(contact).collect::<Vec<_>>();
        let starts = crate::util::par::indices(free.len(), |i| {
            let Some(fold) = self.fold_at(paths, free[i]) else { return vec![] };
            let at = fold.seam();
            // One that is there has only to be joined.
            let mut pair = at.sides.map(|h| h.generator);
            pair.sort();
            let there = open.iter().map(|&u| end_seam(paths, u)).any(|s| {
                let mut own = s.sides.map(|h| h.generator);
                own.sort();
                s.kind == SeamKind::Crossing && own == pair && norm(sub(s.point, at.point)) < 4. * PITCH
            });
            if there {
                return vec![];
            }
            let sides = match fold.over.held.generator {
                Start(_) => &[1.][..],
                End(_) => &[-1.][..],
                _ => &[1., -1.][..],
            };
            let start = |sign: f64| {
                APART.iter().find_map(|h| {
                    let h = sign * h * (self.span[1] - self.span[0]);
                    let [a, b] = fold.over.at_lag(fold.at, h)?;
                    let s = fold.over.station([a, b, h], at.tangent)?;
                    self.uppermost(&s).then(|| self.intersect(s.sides, s.point).ok()?)?
                })
            };
            sides.iter().filter_map(|&sign| start(sign)).collect()
        });
        starts.into_iter().flatten().collect()
    }

    /// Where to follow the contacts from that come out at a fold a crossing
    /// comes to. Between two such folds one can be a fraction of a millimetre
    /// long, and no line came to it.
    pub(in crate::swept::degree) fn risen_contacts(
        &self,
        paths: &[Vec<Seam>],
        net: &Network,
    ) -> Vec<Seam> {
        /// How far beyond the fold it is looked for, in millimetres.
        const BEYOND: [f64; 5] = [0.2, 0.1, 0.05, 0.02, 0.01];
        let open = net.open_ends();
        let starts = crate::util::par::indices(open.len(), |i| {
            let mut from = end_seam(paths, open[i]);
            if from.kind != SeamKind::Crossing {
                return None;
            }
            if matches!(from.sides[0].generator, Face(_)) {
                from.sides.swap(0, 1);
            }
            let kind = match from.sides.map(|h| h.generator) {
                [Start(i) | End(i), Face(j)] if i == j => SeamKind::Cap,
                [Edge(i), Face(j)]
                    if self.tool.edge_uses(self.edges[i]).iter().any(|e| e.face.index() == j) =>
                {
                    SeamKind::Tangent
                }
                _ => return None,
            };
            let (_, at, over) = self.towards_fold(from)?;
            let p = over.at(at)?;
            if norm(sub(p, from.point)) > 4. * PITCH {
                return None;
            }
            // One that is there has only to be joined, or parted.
            let mut pair = from.sides.map(|h| h.generator);
            pair.sort();
            let there = |q: &Vec<Seam>| {
                q[0].kind == kind && tracing::key(&q[0]) == pair && q.windows(2).any(|w| {
                    let d = sub(w[1].point, w[0].point);
                    let f = (dot(sub(p, w[0].point), d) / dot(d, d)).clamp(0., 1.);
                    norm(sub(p, add(w[0].point, scale(d, f)))) < 4. * PITCH
                })
            };
            if paths.iter().any(there) {
                return None;
            }
            let sides = [Hit { args: over.args(at), ..over.held }, over.face];
            let fold = self.contact_near(&Seam { kind, sides, point: p, tangent: from.tangent }, p)?;
            BEYOND.iter().flat_map(|d| [*d, -d]).find_map(|d| {
                let to = add(p, scale(fold.tangent, d));
                let q = self.contact_near(&fold, to)?;
                let on = norm(sub(q.point, to)) < 0.5 * d.abs();
                (on && self.fold_rate(&q)? > 0. && self.uppermost(&q)).then_some(q)
            })
        });
        starts.into_iter().flatten().collect()
    }

    fn fold_at(&self, paths: &[Vec<Seam>], u: EndUse) -> Option<Fold<'_, 'b>> {
        let end = contact_first(paths, u);
        let drop = self.shown(paths, end)?;
        let s = station(paths, end, drop);
        let over = self.over(&s)?;
        // An end pose has the motion on one side of it only.
        let e = 1e-3 * (self.span[1] - self.span[0]) * if matches!(over.held.generator, End(_)) { -1. } else { 1. };
        let at = over.fold(over.start, e)?;
        // An end is next to its fold.
        let far = norm(sub(over.at(at)?, s.point));
        let past = drop.checked_sub(1).map_or(0., |k| 1.5 * norm(sub(station(paths, end, k).point, s.point)));
        if far > past.max(4. * PITCH) {
            return None;
        }
        let line = self.contact_to(&over, s, at, e)?;
        Some(Fold { end, drop, line, at, over })
    }

    /// The contact on from `s`, clear of its face until the fold.
    fn contact_to(&self, over: &Over, s: Seam, end: [f64; 2], e: f64) -> Option<Vec<Seam>> {
        const STEPS: usize = 8;
        let start = over.start;
        let mut line = vec![s];
        for k in 1..=STEPS {
            let f = k as f64 / STEPS as f64;
            let mut y = [0, 1].map(|i| start[i] + f * (end[i] - start[i]));
            for _ in 0..if k < STEPS { 6 } else { 0 } {
                let e = 1e-2 * e;
                let rate = |y: [f64; 2]| Some(over.read([y[0], y[1], 0.])?.1);
                let at = rate(y)?;
                let by = [
                    (rate([y[0] + e * over.pace[0], y[1]])? - at) / e,
                    (rate([y[0], y[1] + e * over.pace[1]])? - at) / e,
                ];
                let all = by[0] * by[0] + by[1] * by[1];
                y = [0, 1].map(|i| y[i] - at * by[i] / all * over.pace[i]);
            }
            let p = over.at(y)?;
            let args = over.args(y);
            let mut q = self.contact_near(&Seam { sides: [Hit { args, ..over.held }, over.face], point: p, ..s }, p)?;
            if k < STEPS && self.fold_rate(&q)? <= 0. || norm(sub(q.point, p)) > 8. * self.source_threshold() {
                return None;
            }
            if matches!(q.sides[0].generator, Face(_)) {
                q.sides.swap(0, 1);
            }
            line.push(q);
        }
        self.apart(line)
    }

    /// Stations after the first, each told from the one before. Of those that
    /// are one but for rounding the last is kept.
    fn apart(&self, mut part: Vec<Seam>) -> Option<Vec<Seam>> {
        let least = 16. * self.source_threshold();
        let last = part.pop()?;
        part.dedup_by(|b, a| norm(sub(b.point, a.point)) < least);
        while part.len() > 1 && norm(sub(part[part.len() - 1].point, last.point)) < least {
            part.pop();
        }
        part.push(last);
        order::direct(&mut part)?;
        part.remove(0);
        Some(part)
    }

    /// The stations from the end `from` of a crossing to a fold, if it comes
    /// there. Its two instants draw together towards the fold, and how far
    /// they are apart tells where on it a station is: beside an instant when
    /// the edge moves along itself the contact all but stops, and its length
    /// does not.
    fn to_fold(&self, fold: &Fold, from: Seam) -> Option<Vec<Seam>> {
        if norm(sub(from.point, fold.seam().point)) > 4. * PITCH {
            return None;
        }
        let (mut tail, at, over) = self.towards_fold(from)?;
        if norm(sub(over.at(at)?, fold.seam().point)) > 64. * self.source_threshold() {
            return None;
        }
        tail.push(Seam { kind: SeamKind::Crossing, ..fold.seam() });
        self.apart(tail)
    }

    /// Those stations but for the fold, and where it is.
    fn towards_fold(&self, from: Seam) -> Option<(Vec<Seam>, [f64; 2], Over<'_, 'b>)> {
        const STEPS: usize = 8;
        let over = self.over(&from)?;
        let whole = lag(from.sides[1].args[2], from.sides[0].args[2]);
        let span = self.span[1] - self.span[0];
        if whole.abs() > 0.05 * span || whole.abs() < 1e-7 * span {
            return None;
        }
        // Next to the fold a station is told from where it is, and how far its
        // instants are apart only as well as the sheets cross.
        let placed = |h: f64| {
            let [a, b] = over.at_lag(over.start, h)?;
            Some(dot(sub(from.point, over.station([a, b, h], from.tangent)?.point), from.tangent))
        };
        let near = 1e2 * self.source_threshold();
        let least = FINE * span;
        let whole = match (whole.abs() > least).then(|| placed(whole)).flatten() {
            Some(off) if off.abs() > near => {
                let (mut last, mut h) = ((whole, off), 1.05 * whole);
                (0..8).find_map(|_| {
                    let off = placed(h)?;
                    let next = h - off * (h - last.0) / (off - last.1);
                    last = (h, off);
                    h = next.clamp(whole.abs() * -2., whole.abs() * 2.);
                    (off.abs() <= 0.1 * near).then_some(last.0)
                })?
            }
            _ => whole,
        };
        // The crossing, each time a step nearer to the fold.
        let (mut x, mut before) = (over.start, over.start);
        let mut tail = vec![from];
        let mut slid = 0.;
        for k in 0..STEPS {
            let h = whole * (1. - k as f64 / STEPS as f64);
            if h.abs() < least {
                break;
            }
            let next = [0, 1].map(|i| 2. * x[i] - before[i]);
            let found = over.at_lag(next, h)?;
            let q = over.station([found[0], found[1], h], from.tangent)?;
            if k == 0 {
                // The end itself, which the reading has to agree with. The two
                // sheets all but touch here, and a crossing of them is known
                // along them only as well as their heights over the angle
                // between them: what agrees is the heights.
                let d = sub(q.point, from.point);
                if norm(d) > 1e2 * self.source_threshold()
                    && !q.sides.iter().all(|h| dot(d, h.normal).abs() <= 1e2 * self.tol)
                {
                    return None;
                }
                slid = norm(d);
                (x, before) = (found, found);
                continue;
            }
            if !self.uppermost(&q) {
                return None;
            }
            (before, x) = (x, found);
            tail.push(q);
        }
        let at = over.fold([0, 1].map(|i| 2. * x[i] - before[i]), whole.signum() * (whole.abs() / STEPS as f64).max(1e-4 * span))?;
        // By no more than leaves it the end it is.
        if slid > (1e2 * self.source_threshold()).max(0.25 * norm(sub(over.at(at)?, from.point))) {
            return None;
        }
        Some((tail, at, over))
    }

    /// The crossing from a fold to the next, its visits on the one side or
    /// the other of the contact's own instant, and the contact there.
    fn from_fold(&self, fold: &Fold, sign: f64) -> Option<(Vec<Seam>, Seam)> {
        let near = matches!(fold.over.held.generator, Start(_)) && sign < 0.
            || matches!(fold.over.held.generator, End(_)) && sign > 0.;
        if near {
            return None;
        }
        [2e-4, 1e-5].into_iter().find_map(|first| {
            let (arc, end) = self.over_folds(fold, sign * first, PITCH)?;
            if arc.len() > LEAST {
                return Some((arc, end));
            }
            let whole = lengths(&arc).last().copied()?;
            self.over_folds(fold, sign * first, whole / LEAST as f64)
        })
    }

    fn over_folds(&self, fold: &Fold, first: f64, pitch: f64) -> Option<(Vec<Seam>, Seam)> {
        const MOST: usize = 2000;
        let span = self.span[1] - self.span[0];
        let (over, first) = (&fold.over, first * span);
        // How far two places on it are apart, by the time the motion takes.
        let pace = [over.pace[0], over.pace[1], 1.];
        let between = |a: V, b: V| -> V { std::array::from_fn(|k| (b[k] - a[k]) / pace[k]) };
        let mut before = [fold.at[0], fold.at[1], 0.];
        let [a, b] = over.at_lag(fold.at, first)?;
        let mut x = [a, b, first];
        let mut arc = vec![Seam { kind: SeamKind::Crossing, ..fold.seam() }];
        let q = over.station(x, arc[0].tangent)?;
        if !self.uppermost(&q) {
            return None;
        }
        arc.push(q);
        let mut step = norm(between(before, x));
        while arc.len() < MOST {
            let way = normalised(between(before, x))?;
            // Never as far as to where the two instants are one.
            if way[2] * x[2] < 0. {
                step = step.min(0.5 * (x[2] / way[2]).abs());
            }
            let next: V = std::array::from_fn(|k| x[k] + step * way[k] * pace[k]);
            let last = arc[arc.len() - 1];
            let found = over.root(next, 0.5 * step, |y, _| dot(way, between(next, y)));
            let found = found.and_then(|y| Some((y, over.station(y, last.tangent)?))).filter(|(y, q)| {
                let on = between(x, *y);
                dot(on, way) > 0.95 * norm(on) && norm(sub(q.point, last.point)) < 1.5 * pitch
            });
            let Some((y, q)) = found else {
                step *= 0.4;
                if step < 1e-9 * span {
                    return None;
                }
                continue;
            };
            if !self.uppermost(&q) {
                return None;
            }
            let moved = norm(sub(q.point, last.point));
            step *= (pitch / moved.max(1e-3 * pitch)).min(1.5);
            (before, x) = (x, y);
            arc.push(q);
            if x[2].abs() < first.abs() {
                let f = x[2] / (before[2] - x[2]);
                let at = over.fold([0, 1].map(|k| x[k] + f * (x[k] - before[k])), x[2])?;
                let p = over.at(at)?;
                let sides = [Hit { args: over.args(at), ..over.held }, over.face];
                let mut end = self.contact_near(&Seam { sides, point: p, ..fold.seam() }, p)?;
                if matches!(end.sides[0].generator, Face(_)) {
                    end.sides.swap(0, 1);
                }
                arc.push(Seam { kind: SeamKind::Crossing, ..end });
                order::direct(&mut arc)?;
                return Some((arc, end));
            }
        }
        None
    }

    /// How many stations from an open end the contact is clear of its face.
    fn shown(&self, paths: &[Vec<Seam>], u: EndUse) -> Option<usize> {
        let n = paths[u.arc].len();
        (0..n.min(24)).find(|&k| self.fold_rate(&station(paths, u, k)).is_some_and(|q| q > 0.))
    }

    pub(in crate::swept::degree) fn fold_rate(&self, s: &Seam) -> Option<f64> {
        self.contact_theta(*s.sides.iter().find(|h| matches!(h.generator, Face(_)))?)
    }

    pub(in crate::swept::degree) fn contact_near(&self, s: &Seam, through: V) -> Option<Seam> {
        if s.kind == SeamKind::Cap {
            let q = self.cap_station(*s.sides.iter().find(|h| !matches!(h.generator, Face(_)))?, through).ok()??;
            let turned = q.sides[0].generator != s.sides[0].generator;
            return Some(if turned { Seam { sides: [q.sides[1], q.sides[0]], ..q } } else { q });
        }
        let edge = s.sides.iter().find(|h| matches!(h.generator, Edge(_)))?;
        let face = s.sides.iter().find(|h| matches!(h.generator, Face(_)))?;
        let (Edge(i), Face(j)) = (edge.generator, face.generator) else { return None };
        self.restrict_contact(i, edge.args[0], edge.args[2], j, None, through).ok()?
    }

    /// Whether nothing of the motion stands over a point, to 10 nm. The
    /// tool lingers at a dip, so that what proves it has to have room.
    pub(in crate::swept::degree) fn uppermost(&self, s: &Seam) -> bool {
        let Some(d) = normalised(add(s.sides[0].normal, s.sides[1].normal)) else {
            return false;
        };
        // A bound on the motion's rates is as good as the stretch is short.
        const STRETCHES: usize = 64;
        let [a, b] = self.span;
        let at = |k: usize| a + (b - a) * k as f64 / STRETCHES as f64;
        [256., 1024.].into_iter().any(|k| {
            let off = k * self.source_threshold();
            let over = add(s.point, scale(d, off));
            (0..STRETCHES).all(|k| {
                let visit = s.sides[0].args[2].clamp(at(k), at(k + 1));
                crate::swept::member::Depth::default().clears(
                    self.located(),
                    self.path,
                    [at(k), at(k + 1)],
                    over,
                    0.5 * off,
                    visit,
                )
            })
        })
    }

    /// A contact's point held to its face at other instants.
    fn over(&self, s: &Seam) -> Option<Over<'_, 'b>> {
        let held = *s.sides.iter().find(|h| !matches!(h.generator, Face(_)))?;
        let face = *s.sides.iter().find(|h| matches!(h.generator, Face(_)))?;
        let Face(j) = face.generator else { return None };
        let source = &self.tool.faces()[j];
        let velocity = |p: V, t: f64| Some(norm(Twist::body(self.pose(t)?).velocity(p)));
        let (point, start, pace): (Point, [f64; 2], [f64; 2]) = match held.generator {
            Edge(i) => {
                let edge = self.tool.edge(self.edges[i]);
                let EdgeCurve::Curve(curve) = &edge.curve else { return None };
                let [u, _, t] = held.args;
                let (body, along) = curve.d1(u);
                (Box::new(move |u, t| Some((curve.d1(solve::unwrap_edge(edge, u)).0, t))), [u, t], [velocity(body, t)? / norm(along), 1.])
            }
            Start(_) | End(_) => {
                let [u, v, t] = held.args;
                let (body, a, b) = source.surface.d1([u, v]);
                let speed = velocity(body, t)?;
                (Box::new(move |u, v| Some((source.surface.point([u, v]), t))), [u, v], [speed / norm(a), speed / norm(b)])
            }
            _ => return None,
        };
        Some(Over { env: self, held, face, j, point, start, pace })
    }

}

/// A point of an edge or of an end pose, held to the face it touches at `h`
/// after its own instant.
struct Over<'a, 'b> {
    env: &'a Envelope<'b>,
    held: Hit,
    face: Hit,
    j: usize,
    point: Point<'a>,
    /// The two numbers of the contact it is read from, and steps in each that
    /// go as far as the motion does in one.
    start: [f64; 2],
    pace: [f64; 2],
}

/// The point of the tool two numbers name, and the instant it is at.
type Point<'a> = Box<dyn Fn(f64, f64) -> Option<(V, f64)> + Send + Sync + 'a>;

impl Over<'_, '_> {
    /// The height over the face `h` after the point's instant, how fast it
    /// changes, and the foot.
    fn read(&self, [a, b, h]: V) -> Option<(f64, f64, [f64; 2], V, Motion, V)> {
        let (body, t) = (self.point)(a, b)?;
        if !self.env.during(t + h) {
            return None;
        }
        let source = &self.env.tool.faces()[self.j];
        let out = if source.reversed { -1. } else { 1. };
        let p = self.env.pose(t)?.point(body);
        let m = self.env.pose(t + h)?;
        let q = m.inverse().point(p);
        let foot = solve::foot_beside(&source.surface, q, self.face.args);
        let n = scale(normalised(source.surface.normal(foot)?)?, out);
        let height = dot(n, sub(q, source.surface.point(foot)));
        Some((height, -dot(n, Twist::body(m).velocity(q)), foot, p, m, n))
    }

    fn at(&self, [a, b]: [f64; 2]) -> Option<V> {
        let (body, t) = (self.point)(a, b)?;
        Some(self.env.pose(t)?.point(body))
    }

    /// The parameters of the contact's own side at two numbers.
    fn args(&self, [a, b]: [f64; 2]) -> V {
        match self.held.generator {
            Edge(i) => [solve::unwrap_edge(self.env.tool.edge(self.env.edges[i]), a), 0., b],
            _ => [a, b, self.held.args[2]],
        }
    }

    /// The double root without the root at nought, and the point.
    fn reduced(&self, x: V) -> Option<([f64; 2], V)> {
        let (z, d, _, p, ..) = self.read(x)?;
        let h = x[2];
        Some(([z / h, (d - z / h) / h], p))
    }

    /// The crossing at a root.
    fn station(&self, x: V, tangent: V) -> Option<Seam> {
        let (env, j, held) = (self.env, self.j, self.held);
        let (z, _, [a, b], p, m, n) = self.read(x)?;
        let mut foot = [a, b, 0.];
        env.unwrap_face(j, &mut foot);
        let ([a, b, _], h) = (foot, x[2]);
        let ([u, _, _], v) = (self.args([x[0], x[1]]), x[1]);
        let within = |uv: [f64; 2]| env.domains[j].contains(env.tool, j, uv) || !env.domains[j].beyond(env.tool, j, uv);
        if z.abs() > env.tol || !within([a, b]) {
            return None;
        }
        let (body, t) = (self.point)(u, v)?;
        let witness = match held.generator {
            Edge(i) => {
                let t = env.tool.edge(env.edges[i]).t;
                if !(t[0]..=t[1]).contains(&u) {
                    return None;
                }
                env.rim_witness(i, u, v, env.pose(v)?, body)?
            }
            _ => {
                let source = &env.tool.faces()[j];
                let out = if source.reversed { -1. } else { 1. };
                let n = scale(normalised(source.surface.normal([u, v])?)?, out);
                if !within([u, v]) {
                    return None;
                }
                Hit { args: [u, v, t], point: p, normal: env.pose(t)?.vector(n), ..held }
            }
        };
        let over = Hit { args: [a, b, t + h], point: p, normal: m.vector(n), ..self.face };
        Some(Seam { kind: SeamKind::Crossing, sides: [witness, over], point: p, tangent })
    }

    /// The crossing whose instants are `h` apart.
    fn at_lag(&self, near: [f64; 2], h: f64) -> Option<[f64; 2]> {
        // The rates are taken over more than rounding hides.
        let e = h.signum() * (1e-2 * h.abs()).max(1e-5 * (self.env.span[1] - self.env.span[0]));
        self.solve(near, e, 0.5 * h.abs(), |[a, b]| Some(self.reduced([a, b, h])?.0))
    }

    /// The crossing where `third` is nought too.
    fn root(&self, mut x: V, most: f64, third: impl Fn(V, V) -> f64) -> Option<V> {
        let pace = [self.pace[0], self.pace[1], 1.];
        let all = |x: V| self.reduced(x).map(|([a, b], p)| [a, b, third(x, p)]);
        for _ in 0..16 {
            let h = x[2];
            let e = 1e-2 * h;
            let at = all(x)?;
            // Columns of the rates by each unknown, each in the motion's time.
            let mut rates = [[0.; 3]; 3];
            for k in 0..3 {
                let mut y = x;
                y[k] += e * pace[k];
                rates[k] = scale(sub(all(y)?, at), 1. / e);
            }
            let [a, b, c] = rates;
            let det = dot(a, cross(b, c));
            let step = [dot(at, cross(b, c)) / det, dot(a, cross(at, c)) / det, dot(a, cross(b, at)) / det];
            let far = step.iter().fold(0f64, |m, d| m.max(d.abs()));
            if !far.is_finite() {
                return None;
            }
            // No step goes over the root that was divided out.
            let k = (most.min(0.5 * h.abs()) / far).min(1.);
            for i in 0..3 {
                x[i] -= k * step[i] * pace[i];
            }
            // Next to a fold there is less to be had than this, for rounding.
            if far < 1e-8 * h.abs() {
                break;
            }
        }
        Some(x)
    }

    /// The two numbers near `x` where `both` are nought, whose rates are taken
    /// over the time `e`.
    fn solve(&self, mut x: [f64; 2], e: f64, most: f64, both: impl Fn([f64; 2]) -> Option<[f64; 2]>) -> Option<[f64; 2]> {
        // A line can run on many times as far as its two instants part.
        let mut before = f64::INFINITY;
        for _ in 0..64 {
            let at = both(x)?;
            let mut rates = [[0.; 2]; 2];
            for k in 0..2 {
                let mut y = x;
                y[k] += e * self.pace[k];
                let to = both(y)?;
                rates[k] = [(to[0] - at[0]) / e, (to[1] - at[1]) / e];
            }
            let [a, b] = rates;
            let det = a[0] * b[1] - a[1] * b[0];
            let step = [(at[0] * b[1] - at[1] * b[0]) / det, (a[0] * at[1] - a[1] * at[0]) / det];
            let far = step[0].abs().max(step[1].abs());
            if !far.is_finite() {
                return None;
            }
            let k = (most / far).min(1.);
            for i in 0..2 {
                x[i] -= k * step[i] * self.pace[i];
            }
            // Near enough, or as near as rounding lets it.
            if far < 1e-8 * most || far < 1e-2 * most && far >= 0.5 * before {
                return Some(x);
            }
            before = far;
        }
        None
    }

    /// The contact where θ is nought, a crossing of whose visits, `h` apart
    /// the one way, comes to it.
    fn fold(&self, near: [f64; 2], h: f64) -> Option<[f64; 2]> {
        let e = 1e-4 * h.signum() * (self.env.span[1] - self.env.span[0]);
        self.solve(near, 1e-2 * h, 0.5 * h.abs(), |[a, b]| {
            let rate = |h: f64| Some(self.read([a, b, h])?.1);
            let at = rate(0.)?;
            Some([at, (4. * rate(e)? - rate(2. * e)? - 3. * at) / (2. * e)])
        })
    }
}

/// The end with the side first that the face is held to.
fn contact_first(paths: &[Vec<Seam>], u: EndUse) -> EndUse {
    if matches!(end_seam(paths, u).sides[0].generator, Face(_)) { u.other() } else { u }
}

/// The station `k` from an end.
fn station(paths: &[Vec<Seam>], u: EndUse, k: usize) -> Seam {
    let p = &paths[u.arc];
    p[if u.last { p.len() - 1 - k } else { k }]
}

/// End a contact on its fold.
fn finish(paths: &mut [Vec<Seam>], fold: &Fold) {
    let p = &mut paths[fold.end.arc];
    let last = fold.end.last;
    let k = if last { p.len() - 1 - fold.drop } else { fold.drop };
    let old = p[k];
    let sign = if last { 1. } else { -1. };
    let rest = fold.line.iter().map(|&s| {
        let turned = s.sides[0].generator != old.sides[0].generator;
        let sides = if turned { [s.sides[1], s.sides[0]] } else { s.sides };
        Seam { tangent: scale(s.tangent, sign), sides, ..s }
    });
    if last {
        p.truncate(k + 1);
        p.extend(rest);
    } else {
        p.splice(..k, rest.rev());
    }
}

fn lengths(line: &[Seam]) -> Vec<f64> {
    let mut along = vec![0.; line.len()];
    for k in 1..line.len() {
        along[k] = along[k - 1] + norm(sub(line[k].point, line[k - 1].point));
    }
    along
}
