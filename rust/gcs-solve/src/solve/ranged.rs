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

use crate::constraints::{Constraint, Ranged};
use crate::linalg::{dot, norm, Mat};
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
fn over(c: &Constraint, m: f64) -> f64 {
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

/// A place a bound is held at while a step is found: the bound's constraint, where along its curve
/// (`None`, at its own point), and how far past its edge it is there.
struct Touch {
    c: usize,
    at: Option<f64>,
    over: f64,
}

/// Every place the drawing's bounds are held at, and how far they are broken in all — each at its
/// worst place, squared, so the sum does not leap where a place appears; `None` where one cannot be
/// read.
fn touches(sk: &Sketch) -> Option<(Vec<Touch>, f64)> {
    let size = sk.extent().max(f64::MIN_POSITIVE);
    let mut out = Vec::new();
    for (i, c) in sk.constraints.iter().enumerate().filter(|(_, c)| c.bound.is_some()) {
        // an angle's over is a turn: as the length it is over the drawing
        let scale = if reads_angle(c) { size } else { 1.0 };
        if c.ranged.is_some() {
            for p in Along::new(sk, c)?.near() {
                out.push(Touch { c: i, at: Some(p.at), over: scale * p.over });
            }
        } else if let Some(m) = c.reading(sk) {
            out.push(Touch { c: i, at: None, over: scale * over(c, m) });
        }
    }
    if !out.iter().all(|t| t.over.is_finite()) {
        return None;
    }
    let mut worst = vec![0.0f64; sk.constraints.len()];
    for t in &out {
        worst[t.c] = worst[t.c].max(t.over);
    }
    let broken = worst.iter().map(|w| w * w).sum();
    Some((out, broken))
}

/// How far each of `touches` is past its edge on `sk`, read where it was found.
fn overs(sk: &Sketch, touches: &[Touch]) -> Option<Vec<f64>> {
    let size = sk.extent().max(f64::MIN_POSITIVE);
    let mut along: Option<(usize, Along)> = None;
    touches.iter().map(|t| {
        let c = &sk.constraints[t.c];
        let scale = if reads_angle(c) { size } else { 1.0 };
        let v = match t.at {
            None => over(c, c.reading(sk)?),
            Some(u) => {
                if along.as_ref().is_none_or(|(i, _)| *i != t.c) {
                    along = Some((t.c, Along::new(sk, c)?));
                }
                along.as_mut()?.1.at(u).over
            }
        };
        v.is_finite().then_some(scale * v)
    }).collect()
}

/// The least `δ` with `g·δ <= -over` at every touch, or as near to that as there is one: `g`'s rows
/// the touches' gradients.  By its dual — `δ = -gᵀλ`, `λ >= 0` — an active set at a time (Lawson and
/// Hanson); a touch that would hold the step back is let go, its `λ` nothing.
fn least_step(g: &Mat, over: &[f64]) -> Vec<f64> {
    let k = over.len();
    let gram = |i: usize, j: usize| dot(g.row(i), g.row(j));
    // touches that cannot all be met share what is left: a slack, small beside the gradients
    let slack = 1e-10 * (0..k).map(|i| gram(i, i)).fold(0.0, f64::max);
    let mut on: Vec<usize> = Vec::new();
    let mut lambda = vec![0.0; k];
    // each touch enters once for each that leaves: a bound no drawing comes near
    for _ in 0..8 * k + 8 {
        let short = |i: usize, l: &[f64]| {
            over[i] - (0..k).map(|j| gram(i, j) * l[j]).sum::<f64>() - slack * l[i]
        };
        let next = (0..k).filter(|i| !on.contains(i))
            .map(|i| (i, short(i, &lambda)))
            .filter(|&(i, s)| s > 1e-13 * (1.0 + over[i].abs()) && gram(i, i) > slack)
            .max_by(|a, b| a.1.total_cmp(&b.1));
        let Some((i, _)) = next else { break };
        on.push(i);
        loop {
            let n = on.len();
            let mut a: Vec<f64> = (0..n * n).map(|x| {
                let (r, c) = (x / n, x % n);
                gram(on[r], on[c]) + if r == c { slack } else { 0.0 }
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
    g.mul_t_vec(&lambda).into_iter().map(|x| -x).collect()
}

impl System {
    /// **The drawing moved to where every bound along a curve holds** (#74), from the solution it
    /// stands at, along the freedom its rows leave: each bound — one read at its own point too, so
    /// none is broken for another — held at the places it comes nearest to breaking, the least step
    /// that meets them all, and the rows solved again from there; halved until it breaks them less.
    /// Kept only where the drawing solves and every bound and stated orientation holds; `None`, the
    /// drawing as it stood, where it comes to none.
    pub(super) fn banded(&mut self, sk: &mut Sketch, opts: SolveOpts) -> Option<SolveResult> {
        let along = |c: &Constraint| c.bound.is_some() && c.ranged.is_some();
        if !sk.constraints.iter().any(along) || bounds_hold(sk) {
            return None;
        }
        let kept = sk.get_x();
        let found = self.band_steps(sk, opts);
        if found.is_none() {
            sk.set_x(&kept);
            self.resync(sk); // back in step with the pose kept
        }
        found
    }

    fn band_steps(&mut self, sk: &mut Sketch, opts: SolveOpts) -> Option<SolveResult> {
        let (mut at, mut broken) = touches(sk)?;
        let mut last = None;
        for _ in 0..STEPS {
            // well inside the tolerance a bound is judged at
            if at.iter().all(|t| t.over <= 0.1 * bound_tol(sk)) {
                break;
            }
            let z = self.z0(sk);
            let free = self.conditioned(&z).rank_and_nullspace(crate::system::RANK_TOL);
            let n = free.null();
            if n.cols == 0 {
                return None;
            }
            let from = sk.get_x();
            let over: Vec<f64> = at.iter().map(|t| t.over).collect();
            // each touch's gradient along each freedom, by differences
            let h = 1e-6 * sk.extent().max(f64::MIN_POSITIVE);
            let mut g = Mat::zeros(at.len(), n.cols);
            let mut moved = sk.clone();
            for j in 0..n.cols {
                let step = |s: f64| -> Vec<f64> {
                    z.iter().enumerate().map(|(i, x)| x + s * n.at(i, j)).collect()
                };
                moved.set_x(&self.full_x(&step(h)));
                let ahead = overs(&moved, &at)?;
                moved.set_x(&self.full_x(&step(-h)));
                let back = overs(&moved, &at)?;
                for (i, (a, b)) in ahead.iter().zip(&back).enumerate() {
                    g.set(i, j, (a - b) / (2.0 * h));
                }
            }
            let delta = n.mul_vec(&least_step(&g, &over));
            if !(norm(&delta) > 0.0) {
                return None;
            }
            let mut stepped = false;
            let mut part = 1.0;
            for _ in 0..HALVINGS {
                let to: Vec<f64> = z.iter().zip(&delta).map(|(x, d)| x + part * d).collect();
                sk.set_x(&self.full_x(&to));
                let res = self.solve_unsteered(sk, opts);
                if res.success {
                    if let Some((next, left)) = touches(sk).filter(|t| t.1 < 0.999 * broken) {
                        (at, broken, last) = (next, left, Some(res));
                        stepped = true;
                        break;
                    }
                }
                sk.set_x(&from);
                self.resync(sk);
                part *= 0.5;
            }
            if !stepped {
                break;
            }
        }
        last.filter(|_| bounds_hold(sk) && orientations_hold(sk) && !radius_negative(sk))
    }
}
