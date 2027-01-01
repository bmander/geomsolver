//! **A bound at every point of a curve, or at some** (§9.6, #74): `every q in path: q
//! distance(<= 2mm) l`.  The bound measures a point `q` that is no unknown of the drawing: it is
//! read where it comes nearest to breaking along the curve (`every`), or nearest to holding
//! (`some`), so the statement is one reading and one verdict, as any other bound's is.  It states
//! no row and takes no freedom.
//!
//! Where the solution breaks one, the drawing is moved along the freedom its rows leave it to the
//! nearest pose where it holds (`System::banded`): the bound is held at each place it comes
//! nearest to breaking (the exchange of Remez), the least step that meets them all taken, the
//! rows solved again, and the places found again.  **Between the places found it is read by
//! sampling**, `SAMPLES` of them, as a claim over a running number is.
//!
//! **A limit along a parameter is met by the same exchange** (#74, `limits`): `over t { … }`, its
//! places the instants it has least room at.  One list of places (`Touch`), a bound's own, a
//! curve's and an instant's alike, so none is met by breaking another.

pub mod proved;

use crate::constraints::{Constraint, Ranged};
use crate::linalg::{self, dot, norm, Mat};
use crate::model::{EntKind, EntRef, Sketch};
use crate::path::Path;
use crate::system::System;

use super::bounds::{bound_tol, bounds_hold, own_coords, reads_angle, stand};
use super::{orientations_hold, radius_negative, SolveOpts, SolveResult};

/// How many places along its curve a bound is read at, before each of the nearest to breaking is
/// closed on (`Along::near`).
pub const SAMPLES: usize = 240;

/// How many steps `System::banded` takes.
const STEPS: usize = 40;

/// How far the drawing may move in its first step, over its extent.
const REACH: f64 = 0.25;

/// Steps that together take less than this part off what the bounds are broken by have found no way
/// to meet them.
const SLOW: usize = 4;
const LITTLE: f64 = 0.05;

/// A step this small over the drawing's extent moves nothing: the drawing has settled.
const SETTLED: f64 = 1e-9;

/// How far past its edge, over the drawing's extent, a bound is moved on from: well within the
/// tolerance it is judged by.
const MET: f64 = 1e-9;

/// How many times a step is halved before it is given up.
const HALVINGS: usize = 12;

/// Where along its curve a bound comes nearest to breaking, or to holding.
#[derive(Clone, Copy, Debug)]
pub struct Place {
    /// the curve's parameter there: a line's, an arc's and a circle's a fraction of it
    pub at: f64,
    /// the point of the curve there
    pub point: [f64; 3],
    /// what the bound measures there
    pub reading: f64,
    /// how far past its edge that is: positive where it is broken
    pub over: f64,
}

/// The interval the parameter of curve `on` runs over; `None` for what is no curve.
fn domain(sk: &Sketch, on: EntRef) -> Option<(f64, f64)> {
    match on.kind {
        EntKind::Curve => {
            let (a, b) = sk.curve_domain(on.i());
            Some((a.min(b), a.max(b)))
        }
        _ => Path::read(sk, on).ok().map(|p| p.domain()),
    }
}

/// The curve as it stands, read at a place.
enum Read {
    Path(Path),
    /// one drawn in a plane, by the sketch's own reader: a trace's march, a formula's tapes
    Curve(usize, crate::plane::Basis, Box<crate::locus::Scratch>),
}

impl Read {
    fn of(sk: &Sketch, on: EntRef) -> Option<Read> {
        Some(match on.kind {
            EntKind::Curve => Read::Curve(on.i(), sk.curve_view(on.i())
                .map_or_else(crate::plane::Basis::page, |v| sk.basis(v)),
                Box::new(crate::locus::Scratch::new())),
            _ => Read::Path(Path::read(sk, on).ok()?),
        })
    }

    /// The curve's point at `u`, where it has one.
    fn point(&mut self, sk: &Sketch, u: f64) -> Option<[f64; 3]> {
        match self {
            Read::Path(p) => Some(p.point(u)).filter(|x| x.iter().all(|x| x.is_finite())),
            Read::Curve(i, b, s) => sk.curve_reaches(*i, u, s)
                .map(|(x, y)| std::array::from_fn(|k| b.o[k] + x * b.u[k] + y * b.v[k])),
        }
    }
}

/// Why nothing is read along `on`, or `None` where a bound may be.
pub fn unread(sk: &Sketch, on: EntRef) -> Option<String> {
    match on.kind {
        EntKind::Curve => sk.curve_ungenerated(on.i())
            .then(|| "the profile it is generated as is refused".into()),
        _ => Path::read(sk, on).err(),
    }
}

/// A bound read along its curve on a copy of the drawing, its point put where it is asked.
struct Along {
    sk: Sketch,
    /// the bound as one of its point alone
    c: Constraint,
    r: Ranged,
    curve: Read,
    group: Vec<(usize, Option<usize>)>,
}

impl Along {
    fn new(sk: &Sketch, c: &Constraint) -> Option<Along> {
        let r = c.ranged?;
        let curve = Read::of(sk, r.on)?;
        let group = sk.twin_group(r.point.i()).into_iter().map(|t| (t, sk.lift_of(t))).collect();
        let c = Constraint { ranged: None, ..c.clone() };
        Some(Along { sk: sk.clone(), c, r, curve, group })
    }

    /// The bound at `u`; one read nowhere there — a trace that does not reach it — is broken.
    fn at(&mut self, u: f64) -> Place {
        let lost = Place { at: u, point: [f64::NAN; 3], reading: f64::NAN, over: f64::INFINITY };
        let Some(point) = self.curve.point(&self.sk, u) else { return lost };
        put(&mut self.sk, self.r.point.i(), point, &self.group);
        let Some(reading) = self.c.reading(&self.sk).filter(|m| m.is_finite()) else { return lost };
        Place { at: u, point, reading, over: over(&self.c, reading) }
    }

    /// Each place the bound comes nearest to breaking, the curve's ends among them; for `some`,
    /// the one place it comes nearest to holding.
    fn near(&mut self) -> Vec<Place> {
        let Some((a, b)) = domain(&self.sk, self.r.on) else { return Vec::new() };
        // what is looked for is a least: the farthest past its edge, or the least so
        let sign = if self.r.every { -1.0 } else { 1.0 };
        let us: Vec<f64> =
            (0..=SAMPLES).map(|k| a + (b - a) * k as f64 / SAMPLES as f64).collect();
        let read: Vec<Place> = us.iter().map(|&u| self.at(u)).collect();
        let v = |p: &Place| sign * p.over;
        let mut out: Vec<Place> = Vec::new();
        for k in 0..read.len() {
            let below = |j: Option<&Place>, strict: bool| j.is_none_or(|p| {
                if strict { v(&read[k]) < v(p) } else { v(&read[k]) <= v(p) }
            });
            if !below(k.checked_sub(1).map(|j| &read[j]), true) || !below(read.get(k + 1), false) {
                continue;
            }
            let mut best = read[k];
            if best.over.is_finite() && k > 0 && k + 1 < read.len() {
                best = self.closed_on([us[k - 1], us[k + 1]], best, sign);
            }
            out.push(best);
        }
        if !self.r.every {
            out.sort_by(|p, q| p.over.total_cmp(&q.over));
            out.truncate(1);
        }
        out
    }

    /// The least of `sign · over` between two samples either side of `best`, by golden section.
    fn closed_on(&mut self, [mut a, mut b]: [f64; 2], mut best: Place, sign: f64) -> Place {
        const G: f64 = 0.618_033_988_749_894_9;
        let mut p = self.at(b - G * (b - a));
        let mut q = self.at(a + G * (b - a));
        for _ in 0..40 {
            for x in [&p, &q] {
                if sign * x.over < sign * best.over {
                    best = *x;
                }
            }
            if sign * p.over <= sign * q.over {
                b = q.at;
                q = p;
                p = self.at(b - G * (b - a));
            } else {
                a = p.at;
                p = q;
                q = self.at(a + G * (b - a));
            }
        }
        best
    }
}

/// How far the reading `m` is past the edge of bound `c`: positive where it is broken.
pub(crate) fn over(c: &Constraint, m: f64) -> f64 {
    let (Some(b), Some(at)) = (c.bound, c.kind.dimension_slot()) else { return f64::NAN };
    b.over(c.args[at].num(), m)
}

/// Point `q` put at `x` in space, in the coordinates it has, its twins and their lifts with it.
fn put(sk: &mut Sketch, q: usize, x: [f64; 3], group: &[(usize, Option<usize>)]) {
    let own = sk.own_params(EntRef::point(q));
    for (i, v) in own.into_iter().zip(own_coords(sk, q, x)) {
        sk.params[i as usize].value = v;
    }
    stand(sk, q, group);
}

/// Where along its curve bound `c` comes nearest to breaking (`every`) or to holding (`some`);
/// `None` for one that is read at its own point alone, or along what is no curve.
pub fn nearest(sk: &Sketch, c: &Constraint) -> Option<Place> {
    let near = Along::new(sk, c)?.near();
    near.into_iter().max_by(|p, q| p.over.total_cmp(&q.over))
}

/// The point of every bound read along a curve put where it is nearest to breaking, so a reader
/// of the drawing sees what the verdict was read at.
pub(super) fn put_all(sk: &mut Sketch) {
    for i in 0..sk.constraints.len() {
        let Some(r) = sk.constraints[i].ranged else { continue };
        if let Some(p) = nearest(sk, &sk.constraints[i]).filter(|p| p.over.is_finite()) {
            let group: Vec<_> =
                sk.twin_group(r.point.i()).into_iter().map(|t| (t, sk.lift_of(t))).collect();
            put(sk, r.point.i(), p.point, &group);
        }
    }
}

/// Where a bound is held while a step is found.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum At {
    /// at the points it names, where the drawing stands
    Own,
    /// along its curve, at the curve's parameter
    Along(f64),
    /// at an instant of the parameter it is a limit over
    When(f64),
}

/// A place a bound is held at while a step is found: the bound's constraint, where, and how far past
/// its edge it is there — an angle's as the length it is over the drawing.
#[derive(Clone, Copy, Debug)]
pub struct Touch {
    pub c: usize,
    pub at: At,
    pub over: f64,
}

impl Touch {
    /// The same bound at another place of its curve, or another instant.
    fn moved(self, u: f64) -> Touch {
        let at = match self.at {
            At::Own => At::Own,
            At::Along(_) => At::Along(u),
            At::When(_) => At::When(u),
        };
        Touch { at, over: 0.0, ..self }
    }
}

/// A bound's over as a length: an angle's is a turn.
fn scale(c: &Constraint, size: f64) -> f64 {
    if reads_angle(c) { size } else { 1.0 }
}

/// **Every place the drawing's bounds are held at**, those it breaks and those with room: a bound at
/// its own point, one along a curve where it comes nearest to breaking, a limit at each instant it
/// has least room.  `None` where one cannot be read.
pub fn touches(sk: &Sketch) -> Option<Vec<Touch>> {
    let size = sk.extent().max(f64::MIN_POSITIVE);
    let mut out = Vec::new();
    for (i, c) in sk.constraints.iter().enumerate().filter(|(_, c)| c.bound.is_some() && !c.claim) {
        let scale = scale(c, size);
        if c.over.is_some() {
            continue;
        } else if c.ranged.is_some() {
            for p in Along::new(sk, c)?.near() {
                out.push(Touch { c: i, at: At::Along(p.at), over: scale * p.over });
            }
        } else if let Some(m) = c.reading(sk) {
            out.push(Touch { c: i, at: At::Own, over: scale * over(c, m) });
        }
    }
    // a station of a march holds what limits move, and reads none
    let limits = if crate::follow::limited() { crate::limits::read(sk) } else { Vec::new() };
    for l in limits {
        let i = sk.constraints.iter().position(|c| c.id == l.id)?;
        let scale = scale(&sk.constraints[i], size);
        out.extend(l.places.ok()?.iter()
            .map(|p| Touch { c: i, at: At::When(p.at), over: -scale * p.room }));
    }
    out.iter().all(|t| t.over.is_finite()).then_some(out)
}

/// How far the drawing's bounds are broken, each at its worst place: together, and the most.
fn broken(sk: &Sketch, touches: &[Touch]) -> (f64, f64) {
    let mut worst = vec![0.0f64; sk.constraints.len()];
    for t in touches {
        worst[t.c] = worst[t.c].max(t.over);
    }
    worst.iter().fold((0.0, 0.0), |(sum, most), &w| (sum + w, f64::max(most, w)))
}

/// How far each of `touches` is past its edge on `sk`, read where it was found: an instant's with the
/// drawing stood there.
pub(crate) fn overs(sk: &Sketch, touches: &[Touch]) -> Option<Vec<f64>> {
    let size = sk.extent().max(f64::MIN_POSITIVE);
    let mut along: Option<(usize, Along)> = None;
    let mut stood: Option<Sketch> = None;
    touches.iter().map(|t| {
        let c = &sk.constraints[t.c];
        let v = match t.at {
            At::When(u) => {
                let at = stood.get_or_insert_with(|| sk.clone());
                crate::limits::past(at, t.c, u)?
            }
            At::Own => over(c, c.reading(sk)?),
            At::Along(u) => {
                if along.as_ref().is_none_or(|(i, _)| *i != t.c) {
                    along = Some((t.c, Along::new(sk, c)?));
                }
                along.as_mut()?.1.at(u).over
            }
        };
        v.is_finite().then_some(scale(c, size) * v)
    }).collect()
}

/// The same with each place let move along its curve, or its interval, to where the bound is now
/// nearest to breaking: what a second difference of such a bound is of.
pub(crate) fn peaks(sk: &Sketch, touches: &[Touch]) -> Option<Vec<f64>> {
    let mut out = overs(sk, touches)?;
    for (k, t) in touches.iter().enumerate() {
        let Some((u, (a, b))) = run(sk, t) else { continue };
        let by = 1e-3 * (b - a);
        if u - by <= a || u + by >= b {
            continue;
        }
        let beside = |u: f64| overs(sk, &[t.moved(u)]).map(|v| v[0]);
        let (l, h) = (beside(u - by)?, beside(u + by)?);
        let (slope, bend) = (0.5 * (h - l), l - 2.0 * out[k] + h);
        // the turn of the parabola through the three
        if bend != 0.0 && slope.abs() < bend.abs() {
            out[k] -= 0.5 * slope * slope / bend;
        }
    }
    Some(out)
}

/// Where along a curve or a parameter a touch is, and the interval that runs over.
fn run(sk: &Sketch, t: &Touch) -> Option<(f64, (f64, f64))> {
    let c = &sk.constraints[t.c];
    match t.at {
        At::Own => None,
        At::Along(u) => Some((u, domain(sk, c.ranged?.on)?)),
        At::When(u) => c.over.as_ref().map(|s| (u, (s.from, s.to))),
    }
}

/// How many places evenly along a curve a step holds a bound at (`places`), and how many instants of
/// a limit, each a drawing solved.
const PLACES: usize = 60;
const INSTANTS: usize = 24;

/// The drawing's touches, and each bound of every point of a curve, and limit along a parameter, at
/// places evenly along it too: a path that lies nearly level is nearest to breaking its bound at
/// places that run far along it as it moves, and a step that held it at those alone would find it
/// broken between them.  The touches come first, and how many they are.
pub(crate) fn places(sk: &Sketch) -> Option<(Vec<Touch>, usize)> {
    let mut at = touches(sk)?;
    let near = at.len();
    for (i, c) in sk.constraints.iter().enumerate() {
        if c.ranged.is_some_and(|r| !r.every) {
            continue;
        }
        let about: Vec<(Touch, f64, (f64, f64))> = at[..near].iter().filter(|t| t.c == i)
            .filter_map(|t| run(sk, t).map(|(u, ab)| (*t, u, ab))).collect();
        let Some(&(first, _, (a, b))) = about.first() else { continue };
        let n = if c.ranged.is_some() { PLACES } else { INSTANTS };
        let each = (b - a) / n as f64;
        // and closer to one another about where it is nearest to breaking now
        let close = about.iter().flat_map(|x| {
            (1..=4).flat_map(move |k| [-1.0, 1.0].map(|s| x.1 + s * each / f64::from(1 << k)))
        }).filter(|u| (a..=b).contains(u));
        let more: Vec<Touch> =
            (0..=n).map(|k| a + each * k as f64).chain(close).map(|u| first.moved(u)).collect();
        at.extend(more);
    }
    let over = overs(sk, &at[near..])?;
    at[near..].iter_mut().zip(over).for_each(|(t, o)| t.over = o);
    Some((at, near))
}

/// **The freedoms a bound met by moving the drawing may take** (`band_steps`, `least::band`), a
/// column each: of a drawing that states limits, those that move its free numbers.
pub(crate) fn freedoms(sk: &Sketch, sys: &mut System, z: &[f64]) -> Mat {
    let free = crate::limits::ways(sys, z);
    Measure::of(sk).ways(sys, z, free).0
}

/// **How far each of `touches` is past its edge as the drawing moves along each of `ways`**, a row
/// a touch: the columns of `ways` directions of `sys`'s unknowns at `z`, where the drawing stands.
/// By central differences of the reading there; an instant's by its slope in the numbers there
/// (`limits::slope`), which the ways move at the rates they do.
pub fn gradients(sk: &Sketch, sys: &System, z: &[f64], touches: &[Touch], ways: &Mat)
    -> Option<Mat> {
    let size = sk.extent().max(f64::MIN_POSITIVE);
    let h = 1e-6 * size;
    let mut g = Mat::zeros(touches.len(), ways.cols);
    let free = crate::limits::measured_by(sk);
    let mut rates = Mat::zeros(free.len(), ways.cols);
    let mut moved = sk.clone();
    let (here, still): (Vec<usize>, Vec<Touch>) = touches.iter().copied().enumerate()
        .filter(|(_, t)| !matches!(t.at, At::When(_))).unzip();
    for j in 0..ways.cols {
        let mut put = |s: f64| {
            let to: Vec<f64> = z.iter().enumerate().map(|(i, x)| x + s * ways.at(i, j)).collect();
            let x = sys.full_x(&to);
            moved.set_x(&x);
            let _ = crate::expr::evaluate(&mut moved);
            Some((overs(&moved, &still)?, x))
        };
        let ((ahead, xa), (back, xb)) = (put(h)?, put(-h)?);
        for (&i, (a, b)) in here.iter().zip(ahead.iter().zip(&back)) {
            g.set(i, j, (a - b) / (2.0 * h));
        }
        for (k, &(p, scale)) in free.iter().enumerate() {
            rates.set(k, j, scale * (xa[p] - xb[p]) / (2.0 * h));
        }
    }
    for (i, t) in touches.iter().enumerate() {
        let At::When(at) = t.at else { continue };
        let slope = crate::limits::slope(sk, t.c, at, &free)?;
        let scale = scale(&sk.constraints[t.c], size);
        for j in 0..ways.cols {
            // `slope` is by a number over its scale, and `rates` of it times that
            g.set(i, j, scale * (0..free.len()).map(|k| slope[k] * rates.at(k, j)).sum::<f64>());
        }
    }
    Some(g)
}

/// **Those of the drawing's free `numbers` that a bound met by moving them stands against**: one read
/// along a curve, a limit along a parameter or a bound on a size, at its edge at some place, where
/// the number moves its reading.
pub(crate) fn at_edges(sk: &Sketch, numbers: Vec<usize>) -> Vec<usize> {
    if numbers.is_empty() || !stated(sk) {
        return Vec::new();
    }
    let tol = bound_tol(sk);
    let edge: Vec<Touch> = touches(sk).unwrap_or_default().into_iter()
        .filter(|t| sk.constraints[t.c].moves() && t.over.abs() <= tol).collect();
    if edge.is_empty() {
        return Vec::new();
    }
    let mut sys = System::new(sk);
    let z = sys.z0(sk);
    let ways = crate::limits::ways(&mut sys, &z);
    let Some(g) = gradients(sk, &sys, &z, &edge, &ways) else { return Vec::new() };
    let x = sys.full_x(&z);
    let h = 1e-6 * z.iter().fold(1.0, |m: f64, v| m.max(v.abs()));
    let rates: Vec<Vec<f64>> = (0..ways.cols).map(|k| {
        let to: Vec<f64> = z.iter().enumerate().map(|(i, v)| v + h * ways.at(i, k)).collect();
        let to = sys.full_x(&to);
        numbers.iter().map(|&p| (to[p] - x[p]) / h).collect()
    }).collect();
    numbers.iter().enumerate().filter(|&(n, _)| {
        let rate: Vec<f64> = rates.iter().map(|r| r[n]).collect();
        (0..g.rows).any(|i| dot(g.row(i), &rate).abs() > 1e-6 * norm(g.row(i)) * norm(&rate))
    }).map(|(_, &p)| p).collect()
}

/// The least `δ` with `g·δ <= -over` at every touch, or as near to that as there is one: `g`'s rows
/// the touches' gradients.  By its dual — `δ = -gᵀλ`, `λ >= 0` — an active set at a time (Lawson and
/// Hanson); a touch that would hold the step back is let go, its `λ` nothing.  Both are given.
pub fn least_step(g: &Mat, over: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let k = over.len();
    let gram = |i: usize, j: usize| dot(g.row(i), g.row(j));
    // touches that cannot all be met share what is left: a slack, small beside the gradients
    let most = (0..k).map(|i| gram(i, i)).fold(0.0, f64::max);
    let slack: Vec<f64> = (0..k).map(|i| 1e-12 * gram(i, i)).collect();
    let mut on: Vec<usize> = Vec::new();
    let mut lambda = vec![0.0; k];
    // each touch enters once for each that leaves: a bound no drawing comes near
    for _ in 0..8 * k + 8 {
        let short = |i: usize, l: &[f64]| {
            over[i] - (0..k).map(|j| gram(i, j) * l[j]).sum::<f64>() - slack[i] * l[i]
        };
        let next = (0..k).filter(|i| !on.contains(i))
            .map(|i| (i, short(i, &lambda)))
            .filter(|&(i, s)| s > 1e-13 * (1.0 + over[i].abs()) && gram(i, i) > 1e-10 * most)
            .max_by(|a, b| a.1.total_cmp(&b.1));
        let Some((i, _)) = next else { break };
        on.push(i);
        loop {
            let n = on.len();
            let mut a: Vec<f64> = (0..n * n).map(|x| {
                let (r, c) = (x / n, x % n);
                gram(on[r], on[c]) + if r == c { slack[on[r]] } else { 0.0 }
            }).collect();
            let mut s: Vec<f64> = on.iter().map(|&i| over[i]).collect();
            if !crate::linalg::lu_solve(n, &mut a, &mut s) {
                on.pop();
                break;
            }
            if s.iter().all(|&x| x > 0.0) {
                for (&i, &x) in on.iter().zip(&s) {
                    lambda[i] = x;
                }
                break;
            }
            // as far toward it as every touch still pushes
            let t = on.iter().zip(&s).filter(|(_, &x)| x <= 0.0)
                .map(|(&i, &x)| lambda[i] / (lambda[i] - x)).fold(1.0, f64::min);
            for (&i, &x) in on.iter().zip(&s) {
                lambda[i] += t * (x - lambda[i]);
            }
            on.retain(|&i| {
                let stays = lambda[i] > 1e-300;
                if !stays {
                    lambda[i] = 0.0;
                }
                stays
            });
            if on.is_empty() {
                break;
            }
        }
    }
    (g.mul_t_vec(&lambda).into_iter().map(|x| -x).collect(), lambda)
}

/// **What the drawing is moved least by.**  One that states limits, its free numbers, each times its
/// scale: where its points stand is one instant's, and no matter.  Any other, all it solves for.
struct Measure {
    numbers: Vec<(usize, f64)>,
}

impl Measure {
    fn of(sk: &Sketch) -> Measure {
        Measure { numbers: crate::limits::measured_by(sk) }
    }

    /// Where the drawing stands in it.
    fn read(&self, sk: &Sketch, z: &[f64]) -> Vec<f64> {
        if self.numbers.is_empty() { return z.to_vec() }
        self.numbers.iter().map(|&(p, scale)| sk.params[p].value * scale).collect()
    }

    /// The free directions `free` of `sys` at `z` as ones orthonormal in it, and the rates of it
    /// along each: what is free and moves none of it is left out.
    fn ways(&self, sys: &System, z: &[f64], free: Mat) -> (Mat, Mat) {
        if self.numbers.is_empty() { return (free.clone(), free) }
        let h = 1e-6 * z.iter().fold(1.0, |m: f64, v| m.max(v.abs()));
        let x = sys.full_x(z);
        let mut rates = Mat::zeros(self.numbers.len(), free.cols);
        for k in 0..free.cols {
            let to: Vec<f64> = z.iter().enumerate().map(|(i, v)| v + h * free.at(i, k)).collect();
            let to = sys.full_x(&to);
            for (r, &(p, scale)) in self.numbers.iter().enumerate() {
                rates.set(r, k, scale * (to[p] - x[p]) / h);
            }
        }
        let cols: Vec<Vec<f64>> = (0..free.cols).map(|k| rates.col(k)).collect();
        let span = linalg::orthonormalize(&cols, 1e-9);
        let (mut ways, mut read) = (Mat::zeros(z.len(), span.len()),
                                    Mat::zeros(rates.rows, span.len()));
        for (k, q) in span.iter().enumerate() {
            let (a, _) = linalg::min_norm_solve(&rates, q, 1e-10);
            for (i, v) in free.mul_vec(&a).into_iter().enumerate() {
                ways.set(i, k, v);
            }
            q.iter().enumerate().for_each(|(i, v)| read.set(i, k, *v));
        }
        (ways, read)
    }

    /// As many of the numbers as say where the drawing is along its ways, which `read` gives the
    /// rates of: held while the rest is solved after a step, which would share its rounding with
    /// them.
    fn held(&self, read: &Mat) -> Vec<usize> {
        if self.numbers.is_empty() { return Vec::new() }
        let (rank, order) = linalg::rrqr(&read.transpose(), 1e-9);
        order[..rank].iter().map(|&c| self.numbers[c as usize].0).collect()
    }
}

/// Whether the drawing states a bound met by moving it (`Constraint::moves`).
pub(crate) fn stated(sk: &Sketch) -> bool {
    sk.constraints.iter().any(|c| c.moves())
}

/// Whether every bound of the drawing holds, its limits along a parameter too.
pub fn all_hold(sk: &Sketch) -> bool {
    bounds_hold(sk) && crate::limits::hold(sk)
}

impl System {
    /// **The drawing moved to where every bound along a curve, every limit along a parameter and
    /// every bound on a size holds** (#74), from the solution it stands at, along the freedom its
    /// rows leave: each bound — one read at its own point too, so none is broken for another — held
    /// at the places it comes nearest to breaking, and the drawing taken to the nearest to where it
    /// stood that meets them
    /// all to first order; the rows solved again from there, a step halved until it comes to less by
    /// an exact penalty, and the places found again.  Where it finds none that meets them the
    /// drawing is left where it breaks them least.  `None`, the drawing as it stood, where nothing
    /// moved it.
    pub(super) fn banded(&mut self, sk: &mut Sketch, opts: SolveOpts) -> Option<SolveResult> {
        if !stated(sk) || !crate::follow::limited() {
            return None;
        }
        let stood = sk.standing.is_some();
        crate::follow::home(sk);
        if all_hold(sk) || !band_steps(sk, opts) {
            if stood {
                *self = System::new(sk);
                self.resync(sk); // back in step with the start it was stood at
            }
            return None;
        }
        *self = System::new(sk);
        let found = self.solve_unsteered(sk, opts);
        Some(found)
    }
}

/// The steps of `System::banded`: whether any was taken.
fn band_steps(sk: &mut Sketch, opts: SolveOpts) -> bool {
    let Some(mut at) = touches(sk) else { return false };
    let extent = sk.extent().max(f64::MIN_POSITIVE);
    let met = MET * extent;
    let measure = Measure::of(sk);
    let stands = |sk: &Sketch| {
        let z = System::new(sk).z0(sk);
        measure.read(sk, &z)
    };
    let (mut from, mut dear, mut reach) = (stands(sk), 0.0f64, REACH * extent);
    let (mut moved, mut settling) = (false, false);
    let mut were: Vec<f64> = Vec::new();
    for _ in 0..STEPS {
        let (sum, most) = broken(sk, &at);
        were.push(sum);
        let before = were.len().checked_sub(SLOW + 1).map(|k| were[k]);
        if most > met && before.is_some_and(|b| sum > (1.0 - LITTLE) * b) {
            break;
        }
        let mut sys = System::new(sk);
        let z = sys.z0(sk);
        let free = crate::limits::ways(&mut sys, &z);
        let (ways, read) = measure.ways(&sys, &z, free);
        if ways.cols == 0 {
            break;
        }
        let Some(g) = gradients(sk, &sys, &z, &at, &ways) else { break };
        // back to where it stood, but for what the bounds ask
        let now = measure.read(sk, &z);
        let off: Vec<f64> = now.iter().zip(&from).map(|(a, b)| a - b).collect();
        let back = read.mul_t_vec(&off);
        let asked: Vec<f64> = at.iter().zip(g.mul_vec(&back)).map(|(t, b)| t.over - b).collect();
        let (to, worth) = least_step(&g, &asked);
        let mut step: Vec<f64> = to.iter().zip(&back).map(|(t, b)| t - b).collect();
        let far = norm(&step);
        if far <= SETTLED * extent {
            if most <= met || settling { break }
            // settled short of an edge by the curve of it: on from here to the edge
            (settling, from) = (true, now);
            continue;
        }
        if far > reach {
            step.iter_mut().for_each(|s| *s *= reach / far);
        }
        dear = dear.max(2.0 * worth.iter().fold(0.0, |m: f64, w| m.max(*w))).min(1e8);
        let cost = |off: &[f64], sum: f64| 0.5 * dot(off, off) + dear * sum;
        let was = cost(&off, sum);
        let held = measure.held(&read);
        let way = ways.mul_vec(&step);
        let (mut part, mut kept) = (1.0, false);
        for _ in 0..HALVINGS {
            let to: Vec<f64> = z.iter().zip(&way).map(|(x, d)| x + part * d).collect();
            let mut next = sk.clone();
            next.set_x(&sys.full_x(&to));
            if let Some(found) = settled(&mut next, &held, opts) {
                let off: Vec<f64> = stands(&next).iter().zip(&from).map(|(a, b)| a - b).collect();
                if cost(&off, broken(&next, &found).0) < was - 1e-14 * was.abs() {
                    (*sk, at, kept, moved) = (next, found, true, true);
                    break;
                }
            }
            part *= 0.5;
        }
        reach = if part == 1.0 { 2.0 * reach } else { reach.min(far) * part };
        if !kept {
            if broken(sk, &at).1 <= met || settling { break }
            // nothing nearer to where it stood: from here on, only nearer to holding
            (settling, from) = (true, now);
        }
    }
    moved
}

/// `sk`, moved, solved with the numbers `held` where they were put, and the places its bounds are
/// held at: `None` where it does not solve, or turns against what it states.
fn settled(sk: &mut Sketch, held: &[usize], opts: SolveOpts) -> Option<Vec<Touch>> {
    // what the statements work out from the numbers, before any is held
    let _ = crate::expr::evaluate(sk);
    held.iter().for_each(|&p| sk.params[p].fixed = true);
    let ok = System::new(sk).solve_unsteered(sk, opts).success;
    held.iter().for_each(|&p| sk.params[p].fixed = false);
    (ok && orientations_hold(sk) && !radius_negative(sk)).then(|| touches(sk))?
}
