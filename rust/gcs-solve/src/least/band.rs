//! **The least of a number where a bound holds all along a curve** (`every q in path: q
//! distance(<= eps) l`, `least eps`; §9.13, #74): the band as narrow as it goes.
//!
//! Such a bound is reached at several places of its curve at once, and which they are changes as the
//! drawing moves (the exchange of Remez).  So a step is taken over all of them: the freedoms' step
//! that lowers `L` farthest with every place the bounds come nearest to breaking at kept inside
//! (`solve::ranged::least_step`, one active set for bounds of every kind), the rows solved again,
//! the places found again and met, and the step kept only where `L` is lower and nothing is broken.
//!
//! **At the least each place that holds `L` up pushes with a multiplier**, and what they leave free
//! is judged by the second order of `L` and those places together: differences of the drawing solved
//! again, each place followed along its curve (`curvature`).  The rows it comes to are the places'
//! gradients and the freedoms that curve up, so there are as many as the freedoms it takes.

use super::*;
use crate::linalg::{orthonormalize, rank_and_nullspace};
use crate::solve::ranged::{freedoms, gradients, least_step, overs, peaks, places, touches, Touch};

/// A curvature this small, times the drawing's extent, is none, by the differences taken here.
const LEVEL: f64 = 1e-4;
/// How far a second difference is taken, of the extent.
const REACH: f64 = 1e-3;
/// How many steps `L` may take to fall by what a bound is held to before it is left (`Slow`).
const CREEPS: usize = 10;
/// How far past its edge a bound is let be where a step ends, of the extent.
const EDGE: f64 = 1e-10;

/// The drawing where it stands: its freedoms, `L` and the bounds along them.
struct Pose {
    sys: System,
    /// a basis of the freedoms, over the free columns
    n: Mat,
    /// `L`'s rate along each
    g: Vec<f64>,
    at: Vec<Touch>,
    /// each touch's rate along each
    slopes: Mat,
    /// how far `L` may fall, where it is a magnitude's: to nothing
    floor: Option<f64>,
}

impl Pose {
    /// `None` where a bound cannot be read.
    fn read(on: &Sketch, p: u32, at: Vec<Touch>) -> Option<Pose> {
        let mut sys = System::new(on);
        let z = sys.z0(on);
        let n = freedoms(on, &mut sys, &z);
        let slopes = gradients(on, &sys, &z, &at, &n)?;
        let g = usize::try_from(sys.col_of[p as usize]).map_or(vec![0.0; n.cols], |c| {
            n.row(c).iter().map(|x| x / sys.col_scale[c]).collect()
        });
        let floor = ends_at_nothing(on, p).then(|| on.params[p as usize].value.max(0.0));
        Some(Pose { sys, n, g, at, slopes, floor })
    }

    /// Moved `y` along its freedoms, the rows solved again.
    fn moved(&self, on: &Sketch, y: &[f64]) -> Option<Sketch> {
        let cols: Vec<usize> = (0..self.n.rows).collect();
        moved(on, &cols, &self.n.mul_vec(y))
    }

    fn over(&self) -> Vec<f64> {
        self.at.iter().map(|t| t.over).collect()
    }

    /// The step of `step`, `L` lowered to nothing at the most where it `ends` there.
    fn floored(&self, metric: &Mat, l: Option<f64>) -> (Vec<f64>, Vec<f64>) {
        let (mut y, push) = self.step(metric);
        let falls = -dot(&self.g, &y);
        if let Some(l) = l.filter(|l| falls > *l) {
            y.iter_mut().for_each(|y| *y *= (l / falls).max(0.0));
        }
        (y, push)
    }

    /// The step that lowers `L` farthest with every touch kept inside, one of length `|y|²` along
    /// `metric`'s columns costing half of itself; and each touch's multiplier.
    fn step(&self, metric: &Mat) -> (Vec<f64>, Vec<f64>) {
        let (k, n) = (self.at.len(), metric.cols);
        let mut along = Mat::zeros(k, n);
        for i in 0..k {
            for (j, x) in metric.mul_t_vec(self.slopes.row(i)).into_iter().enumerate() {
                along.set(i, j, x);
            }
        }
        let down: Vec<f64> = metric.mul_t_vec(&self.g).into_iter().map(|x| -x).collect();
        let over: Vec<f64> =
            self.over().iter().zip(along.mul_vec(&down)).map(|(o, d)| o + d).collect();
        let (back, push) = least_step(&along, &over);
        let y: Vec<f64> = down.iter().zip(&back).map(|(a, b)| a + b).collect();
        (metric.mul_vec(&y), push)
    }

    /// The step that lowers `L` farthest within `trust`, its cost the second order `bends` says and
    /// as much on top of it, in every direction, as keeps it so near; each touch's multiplier; and
    /// whether `trust` cut it short.
    fn within(&self, trust: f64, bends: &Bends) -> (Vec<f64>, Vec<f64>, bool) {
        let n = self.n.cols;
        let across = norm(&self.g) / trust;
        let first = 1e-6 * across;
        // what is on top, between what is too little and what is enough
        let (mut on_top, mut little) = (first, 0.0f64);
        loop {
            let plain = 1.0 / (across + on_top).sqrt();
            let mut metric = Mat::zeros(n, n);
            (0..n).for_each(|i| metric.set(i, i, plain));
            for (d, v) in bends.d.iter().zip(&bends.along) {
                let to = 1.0 / (d.abs() + on_top).sqrt() - plain;
                for i in 0..n {
                    for j in 0..n {
                        metric.set(i, j, metric.at(i, j) + to * v[i] * v[j]);
                    }
                }
            }
            let (y, push) = self.floored(&metric, self.floor);
            let len = norm(&y);
            if len > trust && on_top < 1e9 * across {
                little = on_top;
                on_top *= 4.0;
            } else if on_top > first && len < 0.8 * trust && on_top > 1.01 * little {
                on_top = (on_top * little).sqrt();
            } else {
                let part = (trust / len).min(1.0);
                return (y.iter().map(|y| part * y).collect(), push, on_top > first);
            }
        }
    }

    fn bends(&self, on: &Sketch, p: u32, held: Vec<usize>, push: &[f64], follow: bool)
        -> Option<Bends> {
        // closer in where the drawing is not had so far to one side: a linkage about to lock
        let (z, h) = [1.0, 0.1, 0.01].into_iter()
            .find_map(|part| self.curvature(on, p, &held, push, follow, part * REACH))?;
        let (d, v) = sym_eigen(&h);
        Some(Bends { held, d, along: (0..z.cols).map(|k| z.mul_vec(&v.col(k))).collect() })
    }

    /// The rates `taken` of the freedoms as rows over the free columns; and whether they and the
    /// touches `held` read `L` and one another alone (`Settled::closed`).  **A bound along a trace
    /// reads the numbers the trace is made of and not where the drawing stands on it**, so its row
    /// is over those where they say it, and no other statement's freedoms are drawn in.
    fn rows(&self, on: &Sketch, p: u32, held: &[usize], push: &[f64], taken: &[Vec<f64>])
        -> (Vec<Vec<f64>>, bool) {
        let every = self.n.transpose();
        let whole = || (taken.iter().map(|v| min_norm_solve(&every, v, RANK_TOL).0).collect(), false);
        let at: Vec<Touch> = held.iter().map(|&i| self.at[i]).collect();
        let z: Vec<f64> = self.sys.free.iter().zip(&self.sys.col_scale)
            .map(|(&i, s)| on.params[i as usize].value * s).collect();
        let Some(each) = gradients(on, &self.sys, &z, &at, &Mat::identity(self.n.rows)) else {
            return whole();
        };
        let Ok(l) = usize::try_from(self.sys.col_of[p as usize]) else { return whole() };
        let most = each.data.iter().fold(0.0f64, |m, x| m.max(x.abs()));
        let read: Vec<usize> = (0..self.n.rows)
            .filter(|&c| c == l || (0..at.len()).any(|i| each.at(i, c).abs() > 1e-7 * most))
            .collect();
        let over = self.n.select_rows(&read).transpose();
        let mut rows = Vec::new();
        for v in taken {
            let (r, _) = min_norm_solve(&over, v, RANK_TOL);
            let off: Vec<f64> = over.mul_vec(&r).iter().zip(v).map(|(a, b)| a - b).collect();
            if norm(&off) > 1e-7 {
                return whole();
            }
            let mut row = vec![0.0; self.n.rows];
            read.iter().zip(&r).for_each(|(&c, x)| row[c] = *x);
            rows.push(row);
        }
        // nothing but the touches holds `L` up
        let rate = 1.0 / self.sys.col_scale[l];
        let closed = (0..self.n.rows).all(|c| {
            let pushed: f64 = held.iter().enumerate().map(|(k, &i)| push[i] * each.at(k, c)).sum();
            (pushed + if c == l { rate } else { 0.0 }).abs() <= 1e-6 * rate
        });
        (rows, closed)
    }

    /// The touches that hold `L` up, by their multipliers.
    fn holding(&self, push: &[f64]) -> Vec<usize> {
        let most = push.iter().copied().fold(0.0, f64::max);
        (0..push.len()).filter(|&i| push[i] > 1e-7 * most).collect()
    }

    /// What is free with the touches `held` kept: a basis over the freedoms, and the second order
    /// of `L` and those touches along it, each let `follow` its curve or read where it is, by
    /// differences `reach` of the extent either way.  `None` where the drawing is not solved there.
    fn curvature(&self, on: &Sketch, p: u32, held: &[usize], push: &[f64], follow: bool,
                 reach: f64) -> Option<(Mat, Mat)> {
        let z = if held.is_empty() {
            Mat::identity(self.n.cols)
        } else {
            rank_and_nullspace(&self.slopes.select_rows(held), RANK_TOL).null()
        };
        let on_at: Vec<Touch> = held.iter().map(|&i| self.at[i]).collect();
        let read = |sk: &Sketch| -> Option<f64> {
            let over = if follow { peaks(sk, &on_at)? } else { overs(sk, &on_at)? };
            Some(sk.params[p as usize].value
                + held.iter().zip(&over).map(|(&i, o)| push[i] * o).sum::<f64>())
        };
        let by = reach * on.extent().max(1.0);
        let here = read(on)?;
        // the second difference along `v`
        let along = |v: &[f64]| -> Option<f64> {
            let y = z.mul_vec(v);
            let side = |s: f64| {
                read(&self.moved(on, &y.iter().map(|y| s * y).collect::<Vec<_>>())?)
            };
            Some((side(by)? + side(-by)? - 2.0 * here) / (by * by))
        };
        let k = z.cols;
        let mut h = Mat::zeros(k, k);
        let unit = |i: usize| (0..k).map(|j| f64::from(u8::from(i == j))).collect::<Vec<f64>>();
        for i in 0..k {
            h.set(i, i, along(&unit(i))?);
        }
        for i in 0..k {
            for j in 0..i {
                let v: Vec<f64> = unit(i).iter().zip(unit(j)).map(|(a, b)| a + b).collect();
                let x = 0.5 * (along(&v)? - h.at(i, i) - h.at(j, j));
                h.set(i, j, x);
                h.set(j, i, x);
            }
        }
        Some((z, h))
    }
}

/// `on` with every bound met to `EDGE`, by the least move of its freedoms.
fn onto(mut on: Sketch, p: u32) -> Option<Sketch> {
    let size = on.extent().max(1.0);
    for _ in 0..12 {
        let at = touches(&on)?;
        if at.iter().all(|t| t.over <= EDGE * size) {
            return Some(on);
        }
        let pose = Pose::read(&on, p, at)?;
        let (y, _) = least_step(&pose.slopes, &pose.over());
        if !(norm(&y) > 0.0) {
            return None;
        }
        on = pose.moved(&on, &y)?;
    }
    None
}

/// `L` lowered to its least from where `sk` stands, every bound met there.
pub(super) fn lower(sk: &mut Sketch, cid: u32, p: u32, dim: Dim) -> Settled {
    let first = sk.get_x();
    let size = sk.extent().max(1.0);
    let turned = orientations_hold(sk);
    let value = |sk: &Sketch| sk.params[p as usize].value;
    let began = value(sk);
    let mut on = pressed(sk, &[], None);
    match onto(on.clone(), p) {
        Some(met) => on = met,
        None => return Settled::none(cid, Verdict::Lost, sk),
    }
    let mut trust = 0.05 * size;
    // the second order is read once the first alone no longer says how far to go
    let mut near = false;
    // whether the second order lets each place follow its curve, where the ones held are the
    // nearest to breaking alone; not, after a step that fell short of it
    let mut follow = true;
    // what `L` was where each step began
    let mut came: Vec<f64> = Vec::new();
    for _ in 0..STEPS {
        put(sk, &on);
        if dim == Dim::LENGTH && value(sk).abs() <= 1e-6 * size && ends_at_nothing(sk, p) {
            return Settled::none(cid, nothing(sk, p), sk);
        }
        let grown = sk.extent() > AWAY * size;
        if grown || (dim == Dim::ANGLE && value(sk) < began - 720.0) {
            let who = grown.then(|| farthest(sk, &first)).flatten();
            return Settled::none(cid, Verdict::Falls(who), sk);
        }
        let read = places(&on)
            .and_then(|(at, worst)| Some((Pose::read(&on, p, at)?, worst)));
        let Some((pose, worst)) = read else {
            return Settled::none(cid, Verdict::Lost, sk);
        };
        came.push(value(sk));
        let slow = near && came.len() > CREEPS
            && came[came.len() - 1 - CREEPS] - value(sk) < bound_tol(sk);
        let steep = norm(&pose.g);
        if steep <= 1e-12 {
            return Settled::none(cid, Verdict::Unmoved, sk);
        }
        let mut bends = Bends::NONE;
        let (mut went, mut turns) = (None, false);
        for _ in 0..if slow { 0 } else { HALVINGS } {
            let (mut y, mut push, mut cut) = pose.within(trust, &bends);
            if near || norm(&y) <= 1e-8 * size {
                // the second order is of the touches that push: found again where others do
                for _ in 0..3 {
                    let held = pose.holding(&push);
                    if held == bends.held && !(bends.d.is_empty() && bends.held.is_empty()) {
                        break;
                    }
                    let own = follow && held.iter().all(|&i| i < worst);
                    let Some(b) = pose.bends(&on, p, held, &push, own) else {
                        return Settled::none(cid, Verdict::Lost, sk);
                    };
                    bends = b;
                    (y, push, cut) = pose.within(trust, &bends);
                }
            }
            let falls = -dot(&pose.g, &y) - 0.5 * bends.cost(&y);
            if falls <= 1e-11 * size && !bends.held.is_empty() {
                break; // still
            }
            let next = pose.moved(&on, &y).and_then(|t| onto(t, p))
                .filter(|t| spent(t, true).is_none())
                .filter(|t| pose.floor.is_none() || value(t) >= -1e-7 * size)
                .filter(|t| {
                    let ok = !turned || orientations_hold(t);
                    turns |= !ok;
                    ok
                });
            let fell = next.as_ref().map_or(f64::NEG_INFINITY, |t| value(sk) - value(t));
            let len = norm(&y);
            if near && fell < 0.5 * falls {
                follow = !follow;
            }
            if fell >= 0.75 * falls && cut {
                trust *= 2.0;
            } else if !(fell >= 0.25 * falls) {
                trust = 0.25 * len.min(trust);
            }
            if fell >= 0.1 * falls && fell > 0.0 {
                near |= !cut;
                went = next;
                break;
            }
            near = true;
            if trust <= 1e-9 * size {
                break;
            }
        }
        if let Some(next) = went {
            on = next;
            continue;
        }
        // where the bounds are nearest to breaking alone: what the statement comes to
        let Some(pose) = touches(&on).and_then(|t| Pose::read(&on, p, t)) else {
            return Settled::none(cid, Verdict::Lost, sk);
        };
        let push = pose.within(0.05 * size, &Bends::NONE).1;
        let still = slow || !bends.held.is_empty() && trust > 1e-9 * size;
        let Some(bends) = pose.bends(&on, p, pose.holding(&push), &push, true) else {
            return Settled::none(cid, Verdict::Lost, sk);
        };
        // still: one freedom that curves the other way, or a level one along which `L` falls
        // farther off, goes on down
        let (mut lower, mut rises) = (None, false);
        let level = LEVEL / size;
        let ways = bends.d.iter().zip(&bends.along);
        'tried: for (d, v) in ways.filter(|(d, _)| !slow && **d <= level) {
            let far = if *d < -level { 1e-2 } else { PROBE } * size;
            for s in [far, -far] {
                let to: Vec<f64> = v.iter().map(|x| s * x).collect();
                let there = pose.moved(&on, &to).and_then(|t| onto(t, p));
                let Some(there) = there else { continue };
                let fell = value(&there) - value(sk);
                if fell < -1e-8 * size && (pose.floor.is_none() || value(&there) >= 0.0)
                    && (!turned || orientations_hold(&there)) {
                    lower = Some(there);
                    break 'tried;
                }
                rises |= fell > 1e-8 * size;
            }
        }
        if let Some(there) = lower {
            (on, trust) = (there, 0.05 * size);
            continue;
        }
        if let Some(c) = spent(sk, false) {
            return Settled::none(cid, Verdict::Spent(c), sk);
        }
        // stopped short of a least, by the first order there
        if bends.held.is_empty() || !still {
            return Settled::none(cid, stopped(sk, turns), sk);
        }
        let across: Vec<Vec<f64>> =
            bends.held.iter().map(|&i| pose.slopes.row(i).to_vec()).collect();
        // one that still falls takes no freedom but what the bounds hold
        let up = bends.d.iter().zip(&bends.along).filter(|(d, _)| !slow && **d > level).map(|x| x.1);
        let taken: Vec<Vec<f64>> =
            orthonormalize(&across, 1e-7).into_iter().chain(up.cloned()).collect();
        let (rows, closed) = pose.rows(&on, p, &bends.held, &push, &taken);
        let mut held_by: Vec<u32> =
            bends.held.iter().map(|&i| on.constraints[pose.at[i].c].id).collect();
        held_by.sort_unstable();
        held_by.dedup();
        let cols: Vec<usize> = (0..pose.n.rows).collect();
        let met = stood(sk, cid, &pose.sys, &cols, rows, held_by, rises);
        let verdict = if slow { Verdict::Slow } else { met.verdict.clone() };
        return Settled { closed, verdict, ..met };
    }
    Settled::none(cid, Verdict::Lost, sk)
}

/// How `L` curves along the freedoms the touches `held` leave: the rate `d` along each of `along`.
struct Bends {
    held: Vec<usize>,
    d: Vec<f64>,
    along: Vec<Vec<f64>>,
}

impl Bends {
    const NONE: Bends = Bends { held: Vec::new(), d: Vec::new(), along: Vec::new() };

    /// `y`'s share of the second order, each way counted as if it curved up.
    fn cost(&self, y: &[f64]) -> f64 {
        self.d.iter().zip(&self.along).map(|(d, v)| d.abs() * dot(v, y).powi(2)).sum()
    }
}

/// Whether a magnitude is what `p` is a length of, or a bound on one: it ends at nothing.
fn ends_at_nothing(sk: &Sketch, p: u32) -> bool {
    sk.constraints.iter().filter(|c| !c.claim && c.free.is_some_and(|f| f.param == p))
        .any(|c| c.reading_range().0 == 0.0 && c.kind.dimension_kind() == SpecKind::Length)
}
