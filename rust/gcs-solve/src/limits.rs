//! **Limits that hold all along a parameter** (#74, §9.6 [0.369]): `over t { m distance(>= 3mm,
//! along: std.z) guard }`.
//!
//! A bound chooses a root and moves nothing (`solve::bounds`); a limit in an `over` block is a
//! requirement of the drawing at every instant of a declared parameter, and **the drawing's free
//! numbers move to meet it**.  A number declared and not given (`param h: Length`) is one number
//! whatever the parameter comes to, as it is to a followed trace (#398 A); everything else follows
//! the parameter, and the drawing is followed with the free numbers held (`follow::follow`).
//!
//! It is a semi-infinite program, and is solved by **exchange**: the drawing is followed, and every
//! place a limit has least room at along the parameter found (`read`); at each, by the envelope
//! theorem, the least room changes with the numbers as the room there does with the instant held
//! (`slopes`); the step is the least the numbers can move for every limit to hold at every one of
//! those places to first order (`nearest`); and the drawing is followed again, the places looked
//! for afresh, so a low place that rises above another as the numbers move is exchanged for it.
//! What it comes to is the numbers nearest where the solve without limits put them, so a drawing
//! whose limits hold already is not moved.  No row is stated: the freedoms the limits leave are
//! the drawing's still, and which of its answers this is rests on its hints.
//!
//! It is a reading at the march's stations and between them, as a swept claim's is, and no proof.

use crate::constraints::{Constraint, Stretch};
use crate::follow;
use crate::linalg::{self, Mat, Tol};
use crate::model::Sketch;
use crate::solve::{bound_tol, SolveOpts};
use crate::system::{System, RANK_TOL};

/// The most times the drawing is followed again with its numbers moved, and how many times a step
/// that comes to nothing better is halved.
const ROUNDS: usize = 40;
const HALVINGS: usize = 12;

/// How far the numbers may move in one step, over the drawing's extent.
const REACH: f64 = 0.25;

/// Rounds that together take less than this part off what the limits are short by have found no
/// way to meet them.
const SLOW: usize = 4;
const LITTLE: f64 = 0.05;

/// A step this small over the drawing's extent moves nothing: the numbers have settled.
const SETTLED: f64 = 1e-9;

/// How far short, over the drawing's extent, the numbers are moved on to meet a limit: well within
/// the tolerance it is judged by.
const MET: f64 = 1e-9;

/// How far a number is moved, over its size, to read how a limit changes with it.
const NUDGE: f64 = 1e-6;

/// A place along the parameter where a limit has least room.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Place {
    pub at: f64,
    /// What the limit reads there, in the drawing's own numbers (a length, or an angle in radians).
    pub reading: f64,
    /// How far it is within its limit there: below zero, how far short.
    pub room: f64,
    /// Which end of an interval it is nearest, `in: (lo, hi)`: whether the high one.
    pub high: bool,
}

/// A limit as the solved drawing reads it.
#[derive(Clone, Debug)]
pub struct Limited {
    /// The constraint's id.
    pub id: u32,
    pub over: Stretch,
    /// The places it has least room at, in order along the parameter, or why it has no answer.
    pub places: Result<Vec<Place>, String>,
    /// Within this much of its limit it touches it, and past it by no more it holds.
    pub tol: f64,
}

impl Limited {
    /// Where it has the least room of all.
    pub fn worst(&self) -> Option<Place> {
        self.places.as_ref().ok()?.iter().copied().min_by(|a, b| a.room.total_cmp(&b.room))
    }

    /// Whether it holds at every place it was read at.
    pub fn holds(&self) -> bool {
        self.worst().is_some_and(|p| p.room >= -self.tol)
    }

    /// The places it only just holds at.
    pub fn touched(&self) -> Vec<Place> {
        self.places.iter().flatten().copied().filter(|p| p.room.abs() <= self.tol).collect()
    }
}

/// The limits the drawing states, by index into its constraints.
fn stated(sk: &Sketch) -> impl Iterator<Item = (usize, &Constraint, &Stretch)> {
    sk.constraints.iter().enumerate().filter_map(|(i, c)| Some((i, c, c.over.as_ref()?)))
}

/// Whether the drawing states any.
pub fn any(sk: &Sketch) -> bool {
    stated(sk).next().is_some()
}

/// **The numbers a drawing's limits over the parameter `name` may move**, by name (`free_numbers`):
/// which the drawing is followed with held, each being one number however the parameter runs.  None
/// where no limit runs over it.
pub(crate) fn numbers_held(sk: &Sketch, name: &str) -> Vec<String> {
    if !stated(sk).any(|(_, _, s)| s.name == name) {
        return Vec::new();
    }
    free_numbers(sk).into_iter().map(|(n, _)| n).collect()
}

/// Every declared unknown with a freedom left where the drawing stands, by name, with the parameter
/// it is.  One the drawing works out (`a distance(h) b` between two points otherwise placed) is a
/// measurement, and follows the parameter with the rest.
fn free_numbers(sk: &Sketch) -> Vec<(String, usize)> {
    let unknown: Vec<(String, usize)> = sk.free_vars.iter()
        .filter(|(_, &p)| !sk.params[p as usize].fixed)
        .map(|(n, &p)| (n.clone(), p as usize)).collect();
    if unknown.is_empty() {
        return unknown;
    }
    let ways = freedoms(sk);
    let most = ways.iter().flatten().fold(0.0, |m: f64, v| m.max(v.abs()));
    unknown.into_iter().filter(|&(_, p)| ways.iter().any(|w| w[p].abs() > 1e-9 * most)).collect()
}

/// How many of the drawing's numbers its limits may move.
pub fn movable(sk: &Sketch) -> usize {
    free_numbers(sk).len()
}

/// Limit `c`'s reading of the drawing as it stands, and the room it has: the end of an interval
/// with the less.
fn room(sk: &Sketch, c: &Constraint) -> Option<(f64, f64, bool)> {
    let m = c.reading(sk)?;
    let (lo_room, hi_room) = rooms(c, m)?;
    let high = hi_room < lo_room;
    Some((m, if high { hi_room } else { lo_room }, high))
}

/// The room `c` has at each of its ends where it reads `m`: infinite at one it has not.
fn rooms(c: &Constraint, m: f64) -> Option<(f64, f64)> {
    use crate::vocab::Cmp;
    let b = c.bound?;
    let n = c.args[c.kind.dimension_slot()?].num();
    Some(match b.cmp {
        Cmp::Ge => (m - n, f64::INFINITY),
        Cmp::Le => (f64::INFINITY, n - m),
        Cmp::In => (m - n, b.hi.unwrap_or(n) - m),
    })
}

/// Stand `sk` at `t` of the parameter `s` runs over.
fn stand(sk: &mut Sketch, s: &Stretch, t: f64) -> Result<(), String> {
    follow::turned(sk, &s.name, t)
        .and_then(|t| follow::stand(sk, &s.name, t))
        .map_err(|e| format!("not followed to {}: {e}", crate::vocab::num(t)))
}

/// **Each limit of the drawing, read along its parameter**: at the stretch's ends and every station
/// of the march between, and then closed in on about each one with less room than those beside it.
pub fn read(sk: &Sketch) -> Vec<Limited> {
    let mut at = sk.clone();
    follow::home(&mut at);
    let tol = bound_tol(sk);
    stated(sk).map(|(i, c, over)| {
        let angle = c.kind.dimension_kind() == crate::constraints::SpecKind::Angle;
        Limited {
            id: c.id,
            over: over.clone(),
            places: places(&mut at, i, over),
            tol: if angle { tol / sk.extent() } else { tol },
        }
    }).collect()
}

/// The places limit `i` of `sk` has least room at over `s`, in order.
fn places(sk: &mut Sketch, i: usize, s: &Stretch) -> Result<Vec<Place>, String> {
    // a drawing the march stops in has numbers, held, that will not stand still as it runs
    if let Ok(f) = follow::followed(sk, &s.name).as_ref() {
        if let Some(stop) = f.singular.as_ref().filter(|_| s.to > f.reached()) {
            let held: Vec<String> = f.outer().iter().map(|n| format!("`{n}`")).collect();
            let with = if held.is_empty() { String::new() }
                       else { format!(", {} held as it runs", held.join(", ")) };
            return Err(format!("{}{with}", stop.text(&f.over, sk.units)));
        }
    }
    let mut ts = vec![s.from, s.to];
    ts.extend(follow::stations_in(sk, &s.name, [s.from, s.to]));
    ts.sort_by(f64::total_cmp);
    let near = 1e-9 * (s.to - s.from).abs();
    ts.dedup_by(|b, a| *b - *a <= near);
    let mut read = |t: f64| -> Result<Place, String> {
        stand(sk, s, t)?;
        let (reading, room, high) = room(sk, &sk.constraints[i])
            .filter(|(m, r, _)| m.is_finite() && r.is_finite())
            .ok_or_else(|| format!("nothing to measure at {}", crate::vocab::num(t)))?;
        Ok(Place { at: t, reading, room, high })
    };
    let read_at = ts.into_iter().map(&mut read).collect::<Result<Vec<Place>, String>>()?;
    let read = std::cell::RefCell::new(read);
    // no less than the solve's own rounding: a limit read alike all along has one place
    let least = read_at.iter().map(|p| p.room.abs()).fold(0.0, f64::max) * 1e-9;
    let mut out: Vec<Place> = Vec::new();
    for (k, here) in read_at.iter().enumerate() {
        let before = k.checked_sub(1).map(|k| read_at[k]);
        let after = read_at.get(k + 1).copied();
        if before.is_some_and(|p| p.room <= here.room)
            || after.is_some_and(|p| p.room < here.room)
        {
            continue;
        }
        let mut place = *here;
        if before.into_iter().chain(after).any(|p| p.room - here.room > least) {
            let (lo, hi) = (before.map_or(here.at, |p| p.at), after.map_or(here.at, |p| p.at));
            let f = |t: f64| (read.borrow_mut())(t).map_or(f64::INFINITY, |p| p.room);
            let found = crate::roots::brent(&f, lo, hi, 1e-9 * (hi - lo), 60, |_, s| s <= least);
            if found.value < here.room {
                place = (read.borrow_mut())(found.at)?;
            }
        }
        out.push(place);
    }
    // one low place seen from either side of a station is one
    out.dedup_by(|b, a| b.at - a.at <= near);
    Ok(out)
}

/// The free directions of the drawing where it stands, each a full vector of its parameters' rates:
/// what its rows leave, its free numbers among them.  Read off the part of its order that has
/// more unknowns than rows, which holds every freedom it has.
fn freedoms(sk: &Sketch) -> Vec<Vec<f64>> {
    let mut sys = System::new(sk);
    let order = sys.block_order();
    if order.under_cols.is_empty() {
        return Vec::new();
    }
    let z = sys.z0(sk);
    let j = sys.conditioned_sparse(&z);
    let m: Mat = j.dense(&order.under_rows, &order.under_cols);
    let null = linalg::rank_and_nullspace_with(&m, Tol::Abs(RANK_TOL)).null();
    let x = sys.full_x(&z);
    let size = z.iter().fold(1.0, |m: f64, v| m.max(v.abs()));
    let h = NUDGE * size;
    (0..null.cols).map(|k| {
        let mut to = z.clone();
        for (r, &col) in order.under_cols.iter().enumerate() {
            to[col] += h * null.at(r, k);
        }
        sys.full_x(&to).iter().zip(&x).map(|(a, b)| (a - b) / h).collect()
    }).collect()
}

/// How limit `i`'s reading and its two ends' rooms change along each of `along`, by central
/// differences where the drawing stands.
fn rates(sk: &Sketch, i: usize, along: &[Vec<f64>], high: bool) -> Option<Vec<f64>> {
    let x = sk.get_x();
    let mut at = sk.clone();
    let mut read = |d: &[f64], h: f64| -> Option<f64> {
        let to: Vec<f64> = x.iter().zip(d).map(|(x, d)| x + h * d).collect();
        at.set_x(&to);
        let _ = crate::expr::evaluate(&mut at);
        let c = &at.constraints[i];
        let (lo, hi) = rooms(c, c.reading(&at)?)?;
        Some(if high { hi } else { lo })
    };
    let size = NUDGE * sk.extent();
    along.iter().map(|d| {
        let most = d.iter().fold(0.0, |m: f64, v| m.max(v.abs()));
        if most == 0.0 { return Some(0.0) }
        let h = size / most;
        Some((read(d, h)? - read(d, -h)?) / (2.0 * h))
    }).collect()
}

/// One limit at one place, to first order in the numbers: `slope · s + room >= 0`.
struct Row {
    slope: Vec<f64>,
    room: f64,
}

/// **The slope of each limit's room at each of its least places** in the numbers `free` (each over
/// its scale), of those moves the drawing's own rows let them make (`span`, orthonormal).  By the
/// envelope theorem it is the slope with the instant held, the instant's own shift counting for
/// nothing at a least place, and none at an end of the stretch.
fn slopes(sk: &Sketch, free: &[(usize, f64)], read: &[Limited], span: &[Vec<f64>]) -> Vec<Row> {
    let mut at = sk.clone();
    let mut rows = Vec::new();
    for ((i, _, over), l) in stated(sk).zip(read) {
        for p in l.places.iter().flatten() {
            if stand(&mut at, over, p.at).is_err() {
                continue;
            }
            let ways = freedoms(&at);
            let Some(g) = rates(&at, i, &ways, p.high) else { continue };
            // the numbers' own rates along each way: `Dᵀ a = g`, the least such `a`
            let mut d = Mat::zeros(ways.len(), free.len());
            for (r, w) in ways.iter().enumerate() {
                for (c, &(p, scale)) in free.iter().enumerate() {
                    d.set(r, c, w[p] * scale);
                }
            }
            let (a, _) = linalg::min_norm_solve(&d, &g, 1e-10);
            let mut slope = vec![0.0; free.len()];
            for q in span {
                let along = linalg::dot(q, &a);
                slope.iter_mut().zip(q).for_each(|(s, q)| *s += along * q);
            }
            rows.push(Row { slope, room: p.room });
        }
    }
    rows
}

/// **The least move `s` with `slope · s >= least` for every row**, and what each row is worth: the
/// dual, a nonnegative least squares over the rows (Lawson and Hanson), its matrix made definite
/// by a hair, so rows no move meets come to the move that falls least short of them.
fn nearest(rows: &[(&[f64], f64)]) -> (Vec<f64>, Vec<f64>) {
    let (n, m) = (rows.first().map_or(0, |r| r.0.len()), rows.len());
    let mut k = Mat::zeros(m, m);
    for i in 0..m {
        for j in 0..m {
            k.set(i, j, linalg::dot(rows[i].0, rows[j].0));
        }
    }
    let most = (0..m).map(|i| k.at(i, i)).fold(0.0, f64::max);
    let mut worth = vec![0.0; m];
    if most > 0.0 {
        for i in 0..m {
            k.set(i, i, k.at(i, i) + 1e-10 * most);
        }
        let mut on: Vec<usize> = Vec::new();
        let lack = |worth: &[f64], i: usize| rows[i].1 - linalg::dot(k.row(i), worth);
        let small = 1e-12 * rows.iter().map(|r| r.1.abs()).fold(0.0, f64::max);
        for _ in 0..8 * m {
            let next = (0..m).filter(|i| !on.contains(i)).map(|i| (i, lack(&worth, i)))
                .filter(|(_, w)| *w > small).max_by(|a, b| a.1.total_cmp(&b.1));
            let Some((i, _)) = next else { break };
            on.push(i);
            while !on.is_empty() {
                let q = on.len();
                let mut a: Vec<f64> = on.iter().flat_map(|&i| on.iter().map(move |&j| (i, j)))
                    .map(|(i, j)| k.at(i, j)).collect();
                let mut z: Vec<f64> = on.iter().map(|&i| rows[i].1).collect();
                if !linalg::lu_solve(q, &mut a, &mut z) { break }
                if z.iter().all(|v| *v > 0.0) {
                    worth.iter_mut().for_each(|w| *w = 0.0);
                    on.iter().zip(&z).for_each(|(&i, v)| worth[i] = *v);
                    break;
                }
                // as far toward it as every worth stays above nothing
                let part = on.iter().zip(&z).filter(|(_, v)| **v <= 0.0)
                    .map(|(&i, v)| worth[i] / (worth[i] - v)).fold(1.0, f64::min);
                on.iter().zip(&z).for_each(|(&i, v)| worth[i] += part * (v - worth[i]));
                on.retain(|&i| if worth[i] > 1e-300 { true } else { worth[i] = 0.0; false });
            }
        }
    }
    let mut s = vec![0.0; n];
    for (w, r) in worth.iter().zip(rows) {
        s.iter_mut().zip(r.0).for_each(|(s, a)| *s += w * a);
    }
    (s, worth)
}

/// How far short the drawing's limits are, each at its worst place, together and the most of them;
/// infinite where one has no answer.
fn short(read: &[Limited]) -> (f64, f64) {
    read.iter().map(|l| l.worst().map_or(f64::INFINITY, |p| (-p.room).max(0.0)))
        .fold((0.0, 0.0), |(sum, most), v| (sum + v, f64::max(most, v)))
}

/// **The drawing `sk`, solved, moved so that its limits hold** all along their parameters: the
/// numbers nearest where they stand that meet them, or where no such numbers are found, the ones
/// that fall least short.  Whether anything moved, and whether every limit holds.
pub(crate) fn drive(sk: &mut Sketch) -> (bool, bool) {
    follow::home(sk);
    let mut here = read(sk);
    let extent = sk.extent();
    let met = MET * extent;
    let holds = |read: &[Limited]| read.iter().all(Limited::holds);
    let free: Vec<(usize, f64)> = free_numbers(sk).into_iter()
        .map(|(_, p)| (p, 1.0 / sk.params[p].scale)).collect();
    // no answer where the drawing stands is no place to start from; one that holds is left alone
    if holds(&here) || free.is_empty() || short(&here).0.is_infinite() {
        return (false, holds(&here));
    }
    let numbers = |sk: &Sketch| -> Vec<f64> {
        free.iter().map(|&(p, scale)| sk.params[p].value / scale).collect()
    };
    let (mut from, mut dear, mut reach) = (numbers(sk), 0.0f64, REACH * extent);
    let (mut moved, mut settling) = (false, false);
    let mut shorts: Vec<f64> = Vec::new();
    for _ in 0..ROUNDS {
        let now = numbers(sk);
        let off: Vec<f64> = now.iter().zip(&from).map(|(a, b)| a - b).collect();
        // the moves the drawing's own rows let the numbers make
        let whole = freedoms(sk);
        let ways: Vec<Vec<f64>> = whole.iter()
            .map(|w| free.iter().map(|&(p, scale)| w[p] / scale).collect()).collect();
        let span = linalg::orthonormalize(&ways, 1e-9);
        let scaled: Vec<(usize, f64)> = free.iter().map(|&(p, s)| (p, 1.0 / s)).collect();
        let rows = slopes(sk, &scaled, &here, &span);
        let asked: Vec<(&[f64], f64)> = rows.iter().filter(|r| linalg::norm(&r.slope) > 1e-12)
            .map(|r| (&r.slope[..], linalg::dot(&r.slope, &off) - r.room)).collect();
        if asked.is_empty() {
            break;
        }
        let (to, worth) = nearest(&asked);
        // where the numbers go from here: back to where they were but for what the limits ask
        let mut step: Vec<f64> = to.iter().zip(&off).map(|(t, o)| t - o).collect();
        let far = linalg::norm(&step);
        let (sum, most) = short(&here);
        shorts.push(sum);
        let before = shorts.len().checked_sub(SLOW + 1).map(|k| shorts[k]);
        if most > met && before.is_some_and(|b| sum > (1.0 - LITTLE) * b) {
            break;
        }
        if far <= SETTLED * extent {
            if most <= met || settling { break }
            // settled short of a limit's edge by the curve of it: on from here to the edge
            (settling, from) = (true, now);
            continue;
        }
        if far > reach {
            step.iter_mut().for_each(|s| *s *= reach / far);
        }
        dear = dear.max(2.0 * worth.iter().fold(0.0, |m: f64, w| m.max(*w))).min(1e8);
        let cost = |off: &[f64], sum: f64| 0.5 * linalg::dot(off, off) + dear * sum;
        let was = cost(&off, sum);
        // the drawing's way along the step, and as many of its numbers as say where along it: held
        // while the rest is solved after them
        let of = Mat::from_vec(ways.len(), free.len(), ways.concat());
        let (along, _) = linalg::min_norm_solve(&of.transpose(), &step, 1e-10);
        let mut way = vec![0.0; sk.params.len()];
        for (a, w) in along.iter().zip(&whole) {
            way.iter_mut().zip(w).for_each(|(to, w)| *to += a * w);
        }
        let (rank, order) = linalg::rrqr(&of, 1e-9);
        let held: Vec<usize> = order[..rank].iter().map(|&c| free[c as usize].0).collect();
        let x = sk.get_x();
        let mut part = 1.0;
        let mut kept = false;
        for _ in 0..HALVINGS {
            let mut next = sk.clone();
            next.set_x(&x.iter().zip(&way).map(|(x, w)| x + part * w).collect::<Vec<_>>());
            if let Some(read) = solved(&mut next, &held) {
                let off: Vec<f64> = numbers(&next).iter().zip(&from).map(|(a, b)| a - b).collect();
                if cost(&off, short(&read).0) < was - 1e-14 * was.abs() {
                    (*sk, here, kept, moved) = (next, read, true, true);
                    break;
                }
            }
            part *= 0.5;
        }
        reach = if part == 1.0 { 2.0 * reach } else { reach.min(far) * part };
        if !kept {
            if short(&here).1 <= met || settling { break }
            // nothing nearer to where they were: from here on, only nearer to holding
            (settling, from) = (true, now);
        }
    }
    (moved, holds(&here))
}

/// `sk`, its numbers moved, solved with those of `held` where they were put and its limits left
/// out, and its limits read: `None` where it does not solve.
fn solved(sk: &mut Sketch, held: &[usize]) -> Option<Vec<Limited>> {
    // the numbers the statements work out from them, before any is held
    let _ = crate::expr::evaluate(sk);
    held.iter().for_each(|&p| sk.params[p].fixed = true);
    let ok = follow::unlimited(|| System::new(sk).solve(sk, SolveOpts::default()).success);
    held.iter().for_each(|&p| sk.params[p].fixed = false);
    ok.then(|| read(sk))
}
