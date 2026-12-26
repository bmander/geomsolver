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

/// The stations a crossing between two folds is given for each millimetre of
/// a contact, and the least it has.
const PITCH: f64 = 0.05;
const LEAST: usize = 12;

struct Dip {
    /// The contact at the fold it goes under at, and at the one it leaves at.
    folds: [Seam; 2],
    /// The crossing from the first to the second.
    arc: Vec<Seam>,
}

impl<'b> Envelope<'b> {
    pub(super) fn dips(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network) -> Network {
        let contact = |u: &EndUse| matches!(paths[u.arc][0].kind, SeamKind::Tangent | SeamKind::Cap);
        let free = net.open_ends().into_iter().filter(contact).collect::<Vec<_>>();
        for (n, &a) in free.iter().enumerate() {
            for &b in &free[n + 1..] {
                if !net.is_open(a) || !net.is_open(b) || a.arc == b.arc {
                    continue;
                }
                let ends = [a, b].map(|u| contact_first(paths, u));
                let [x, y] = ends.map(|u| end_seam(paths, u));
                if x.sides.map(|h| h.generator) != y.sides.map(|h| h.generator) {
                    continue;
                }
                let shown = ends.map(|u| self.shown(paths, u));
                let [Some(p), Some(q)] = shown else { continue };
                let Some(dip) = self.dip(station(paths, a, p), station(paths, b, q)) else { continue };
                let mut trial = paths.clone();
                for ((u, keep), fold) in ends.into_iter().zip([p, q]).zip(dip.folds) {
                    finish(&mut trial, u, keep, &[fold]);
                }
                let id = trial.len();
                let [first, last] = [0, 1].map(|e| {
                    // The edge or the end pose, then the face, about the corner: the contact
                    // runs from the one to the other and the crossing back.
                    let joint = Junction::at(dip.folds[e]);
                    (joint, vec![ends[e], EndUse::at(2 * id + e, 1)])
                });
                let grafted = net.graft(&mut trial, [first, last], [dip.arc], []);
                say!("dip: grafted {grafted}");
                if grafted {
                    *paths = trial;
                }
            }
        }
        for &a in &free {
            let from = contact_first(paths, a);
            if !net.is_open(a) {
                continue;
            }
            let Some(keep) = self.shown(paths, a) else { continue };
            let s = station(paths, from, keep);
            let pair = end_seam(paths, from).sides.map(|h| h.generator);
            for u in net.open_ends() {
                // The face first, as the crossing runs back from the contact.
                let back = |u: &EndUse| end_seam(paths, u.other()).sides.map(|h| h.generator) == pair;
                let Some(u) = [u, u.other()].into_iter().find(back) else { continue };
                if u.arc == a.arc || paths[u.arc][0].kind != SeamKind::Crossing {
                    continue;
                }
                let Some([line, tail]) = self.fold_ahead(s, end_seam(paths, u.other())) else { continue };
                let fold = line[line.len() - 1];
                say!("dip: one fold of {pair:?} at {:?}", fold.point);
                let mut trial = paths.clone();
                finish(&mut trial, from, keep, &line);
                if net.graft(&mut trial, [(Junction::at(fold), vec![from, u])], [], [(u.other(), tail)]) {
                    *paths = trial;
                    break;
                }
            }
        }
        net
    }

    /// The stations from a contact clear at `s` to the fold it goes under at,
    /// and from the end `from` of a crossing to there. The two instants of
    /// the crossing draw together towards the fold, and how far they are
    /// apart tells where on it a station is: beside an instant when the edge
    /// moves along itself the contact all but stops, and its length does not.
    fn fold_ahead(&self, s: Seam, from: Seam) -> Option<[Vec<Seam>; 2]> {
        const STEPS: usize = 8;
        let over = self.over(&from)?;
        let whole = lag(from.sides[1].args[2], from.sides[0].args[2]);
        let span = self.span[1] - self.span[0];
        if norm(sub(from.point, s.point)) > 4. * PITCH || whole.abs() > 0.05 * span || whole.abs() < 1e-7 * span {
            return None;
        }
        // The crossing, each time a step nearer to the fold.
        let (mut x, mut before) = (over.start, over.start);
        let mut tail = vec![];
        for k in 0..STEPS {
            let h = whole * (1. - k as f64 / STEPS as f64);
            let next = [0, 1].map(|i| 2. * x[i] - before[i]);
            let found = over.solve(next, 1e-2 * h, 0.5 * h.abs(), |[a, b]| Some(over.reduced([a, b, h])?.0))?;
            let q = over.station([found[0], found[1], h], from.tangent)?;
            if k == 0 {
                // The end itself, which the reading has to agree with.
                if norm(sub(q.point, from.point)) > 1e2 * self.source_threshold() {
                    return None;
                }
                (x, before) = (found, found);
                continue;
            }
            if !self.uppermost(&q) {
                return None;
            }
            (before, x) = (x, found);
            tail.push(q);
        }
        let end = over.fold([0, 1].map(|i| 2. * x[i] - before[i]), whole / STEPS as f64)?;
        // The contact on from `s`, clear of its face until the fold.
        let held = |s: &Seam| s.sides.iter().find(|h| !matches!(h.generator, Face(_))).copied();
        let start = held(&s)?.args;
        let start = if matches!(over.held.generator, Edge(_)) { [start[0], start[2]] } else { [start[0], start[1]] };
        let mut line = vec![s];
        for k in 1..=STEPS {
            let f = k as f64 / STEPS as f64;
            let mut y = [0, 1].map(|i| start[i] + f * (end[i] - start[i]));
            if k < STEPS {
                for _ in 0..6 {
                    let e = 1e-2 * whole;
                    let rate = |y: [f64; 2]| Some(over.read([y[0], y[1], 0.])?.1);
                    let at = rate(y)?;
                    let by = [
                        (rate([y[0] + e * over.pace[0], y[1]])? - at) / e,
                        (rate([y[0], y[1] + e * over.pace[1]])? - at) / e,
                    ];
                    let all = by[0] * by[0] + by[1] * by[1];
                    y = [0, 1].map(|i| y[i] - at * by[i] / all * over.pace[i]);
                }
            }
            let (body, t) = (over.point)(y[0], y[1])?;
            let p = self.pose(t)?.point(body);
            let args = if matches!(over.held.generator, Edge(_)) { [y[0], 0., y[1]] } else { [y[0], y[1], t] };
            let mut q = self.contact_near(&Seam { sides: [Hit { args, ..over.held }, over.face], point: p, ..s }, p)?;
            if k < STEPS && self.fold_rate(&q)? <= 0. || norm(sub(q.point, p)) > 8. * self.source_threshold() {
                return None;
            }
            if matches!(q.sides[0].generator, Face(_)) {
                q.sides.swap(0, 1);
            }
            line.push(q);
        }
        tail.push(Seam { kind: SeamKind::Crossing, ..line[STEPS] });
        for (first, part) in [(s, &mut line), (from, &mut tail)] {
            if part[0].point != first.point {
                part.insert(0, first);
            }
            // Of stations that are one but for rounding the last is kept.
            let least = 16. * self.source_threshold();
            let last = part.pop()?;
            part.dedup_by(|b, a| norm(sub(b.point, a.point)) < least);
            while part.len() > 1 && norm(sub(part[part.len() - 1].point, last.point)) < least {
                part.pop();
            }
            part.push(last);
            order::direct(part)?;
            part.remove(0);
        }
        Some([line, tail])
    }

    /// How many stations from an open end the contact is clear of its face.
    fn shown(&self, paths: &[Vec<Seam>], u: EndUse) -> Option<usize> {
        let n = paths[u.arc].len();
        (0..n.min(24)).find(|&k| self.fold_rate(&station(paths, u, k)).is_some_and(|q| q > 0.))
    }

    fn fold_rate(&self, s: &Seam) -> Option<f64> {
        self.contact_theta(*s.sides.iter().find(|h| matches!(h.generator, Face(_)))?)
    }

    fn contact_near(&self, s: &Seam, through: V) -> Option<Seam> {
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

    /// The contact from `a` to `b`, neither of which is under its face, where
    /// all it does between them is go under and come out.
    fn dip(&self, a: Seam, b: Seam) -> Option<Dip> {
        let (line, turns) = self.contact_between(a, b)?;
        say!("dip {:?} {} stations, turns {turns:?}", line[0].sides.map(|h| h.generator), line.len());
        let &[l, r] = turns.as_slice() else { return None };
        let folds = [self.fold_between(line[l - 1], line[l])?, self.fold_between(line[r - 1], line[r])?];
        let mut under = vec![folds[0]];
        under.extend_from_slice(&line[l..r]);
        under.push(folds[1]);
        let arc = self.under(&under)?;
        Some(Dip { folds, arc })
    }

    /// The stations of a contact from `a` to `b`, seen or not, and those of
    /// them that are the first under the face or out from under it.
    fn contact_between(&self, a: Seam, b: Seam) -> Option<(Vec<Seam>, Vec<usize>)> {
        let mut line = vec![a];
        let mut turns = vec![];
        let mut shown = true;
        let mut way = normalised(sub(b.point, a.point))?;
        let mut step = 0.2 * PITCH;
        while line.len() < 2000 {
            let at = line[line.len() - 1];
            let ahead = scale(at.tangent, dot(at.tangent, way).signum());
            let there = norm(sub(b.point, at.point)) < 1.5 * step;
            let next = if there { Some(b) } else { self.contact_near(&at, add(at.point, scale(ahead, step))) };
            let good = next.filter(|s| {
                let d = sub(s.point, at.point);
                there || (0.5 * step..1.5 * step).contains(&norm(d)) && dot(d, ahead) > 0.95 * norm(d)
            });
            let Some(s) = good else {
                if step < 1e-4 {
                    return None;
                }
                step *= 0.4;
                continue;
            };
            if (self.fold_rate(&s)? > 0.) != shown {
                shown = !shown;
                turns.push(line.len());
            }
            line.push(s);
            if there {
                return Some((line, turns));
            }
            // An end is next to its fold.
            if turns.len() > 2 || shown && line.len() - turns.last().unwrap_or(&0) > 60 {
                return None;
            }
            way = ahead;
            step = (1.5 * step).min(PITCH);
        }
        None
    }

    /// Where θ is nought between two stations of a contact.
    fn fold_between(&self, a: Seam, b: Seam) -> Option<Seam> {
        let sign = self.fold_rate(&a)? > 0.;
        let (mut l, mut r) = (a, b);
        for _ in 0..60 {
            let mid = scale(add(l.point, r.point), 0.5);
            if mid == l.point || mid == r.point {
                break;
            }
            let m = self.contact_near(&l, mid)?;
            if norm(sub(m.point, l.point)).max(norm(sub(m.point, r.point))) >= norm(sub(r.point, l.point)) {
                break;
            }
            if (self.fold_rate(&m)? > 0.) == sign {
                l = m
            } else {
                r = m
            }
        }
        Some(if sign { l } else { r })
    }

    /// The crossing over a contact that is under its face, between its folds.
    fn under(&self, line: &[Seam]) -> Option<Vec<Seam>> {
        let along = lengths(line);
        let whole = *along.last()?;
        let n = ((whole / PITCH).ceil() as usize).clamp(LEAST, 400);
        let fold = |s: &Seam| Seam { kind: SeamKind::Crossing, ..*s };
        let mut arc = vec![fold(&line[0])];
        let mut last = None;
        for k in 1..n {
            // Closer to the folds, where the crossing leaves the contact.
            let at = 0.5 * whole * (1. - (std::f64::consts::PI * k as f64 / n as f64).cos());
            let i = along.partition_point(|&x| x <= at).clamp(1, line.len() - 1);
            let f = (at - along[i - 1]) / (along[i] - along[i - 1]);
            let near = line[if f < 0.5 { i - 1 } else { i }];
            let through = add(line[i - 1].point, scale(sub(line[i].point, line[i - 1].point), f));
            let s = self.contact_near(&near, through)?;
            let Some((q, h)) = self.parted(&s, last) else {
                say!("dip: no crossing at {k} of {n}, after {last:?}");
                return None;
            };
            if last.is_some_and(|l: f64| l * h <= 0.) || !self.uppermost(&q) {
                say!("dip: not clear at {k} of {n}, {h:.3e} apart");
                return None;
            }
            last = Some(h);
            arc.push(q);
        }
        arc.push(fold(&line[line.len() - 1]));
        order::direct(&mut arc)?;
        Some(arc)
    }

    /// Whether nothing of the motion stands over a point, to 10 nm. The
    /// tool lingers at a dip, so that what proves it has to have room.
    pub(super) fn uppermost(&self, s: &Seam) -> bool {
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
                let EdgeCurve::Curve(curve) = &self.tool.edge(self.edges[i]).curve else { return None };
                let [u, _, t] = held.args;
                let (body, along) = curve.d1(u);
                (Box::new(move |u, t| Some((curve.d1(u).0, t))), [u, t], [velocity(body, t)? / norm(along), 1.])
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

    /// Where the sheet the contact is on meets the face's at two instants, in
    /// the plane square to the contact at `s`, and how far apart they are.
    fn parted(&self, s: &Seam, near: Option<f64>) -> Option<(Seam, f64)> {
        let over = self.over(s)?;
        let span = self.span[1] - self.span[0];
        let (held, start, pace) = (over.held, over.start, over.pace);
        // Without the root at nought, and then without the double one: both
        // are nearly straight, whatever `h` starts from.
        let reduced = |x: V| {
            let ([a, b], p) = over.reduced(x)?;
            Some([a, b, dot(sub(p, s.point), s.tangent)])
        };
        let h = match near {
            Some(h) => h,
            None => {
                let e = 1e-3 * span;
                // An end pose has the motion on one side of it only.
                let [x, y] = match held.generator {
                    Start(_) => [e, 2. * e],
                    End(_) => [-e, -2. * e],
                    _ => [-e, e],
                };
                let [l, r] = [reduced([start[0], start[1], x])?[1], reduced([start[0], start[1], y])?[1]];
                x - l * (y - x) / (r - l)
            }
        };
        // Steps in each that go as far as the motion does in one.
        let pace = [pace[0], pace[1], 1.];
        let mut x = [start[0], start[1], h];
        for _ in 0..16 {
            let h = x[2];
            if !h.is_finite() || h.abs() > 0.05 * span || h.abs() < 1e-9 * span {
                return None;
            }
            let e = 1e-2 * h;
            let at = reduced(x)?;
            // Columns of the rates by each unknown, each in the motion's time.
            let mut rates = [[0.; 3]; 3];
            for k in 0..3 {
                let mut y = x;
                y[k] += e * pace[k];
                rates[k] = scale(sub(reduced(y)?, at), 1. / e);
            }
            let [a, b, c] = rates;
            let det = dot(a, cross(b, c));
            let step = [dot(at, cross(b, c)) / det, dot(a, cross(at, c)) / det, dot(a, cross(b, at)) / det];
            let most = step.iter().fold(0f64, |m, d| m.max(d.abs()));
            if !most.is_finite() {
                return None;
            }
            // No step goes over the root that was divided out.
            let k = (0.5 * h.abs() / most).min(1.);
            for i in 0..3 {
                x[i] -= k * step[i] * pace[i];
            }
            // Next to a fold there is less to be had than this, for rounding.
            if most < 1e-8 * h.abs() {
                break;
            }
        }
        Some((over.station(x, s.tangent)?, x[2]))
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
type Point<'a> = Box<dyn Fn(f64, f64) -> Option<(V, f64)> + 'a>;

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

    /// The double root without the root at nought, and the point.
    fn reduced(&self, x: V) -> Option<([f64; 2], V)> {
        let (z, d, _, p, ..) = self.read(x)?;
        let h = x[2];
        Some(([z / h, (d - z / h) / h], p))
    }

    /// The crossing at a root.
    fn station(&self, x: V, tangent: V) -> Option<Seam> {
        let [u, v, h] = x;
        let (env, j, held) = (self.env, self.j, self.held);
        let (z, _, [a, b], p, m, n) = self.read(x)?;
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

    /// The two numbers near `x` where `both` are nought, whose rates are taken
    /// over the time `e`.
    fn solve(&self, mut x: [f64; 2], e: f64, most: f64, both: impl Fn([f64; 2]) -> Option<[f64; 2]>) -> Option<[f64; 2]> {
        for _ in 0..16 {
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
            if far < 1e-8 * most {
                return Some(x);
            }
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

/// Run an arc on through `rest`, without the last `drop` stations it had.
fn finish(paths: &mut [Vec<Seam>], u: EndUse, drop: usize, rest: &[Seam]) {
    let p = &mut paths[u.arc];
    let k = if u.last { p.len() - 1 - drop } else { drop };
    let old = p[k];
    let sign = dot(rest[0].tangent, old.tangent).signum();
    let rest = rest.iter().map(|&s| {
        let turned = s.sides[0].generator != old.sides[0].generator;
        let sides = if turned { [s.sides[1], s.sides[0]] } else { s.sides };
        Seam { tangent: scale(s.tangent, sign), sides, ..s }
    });
    if u.last {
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
