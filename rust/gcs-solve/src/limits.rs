//! **Limits that hold all along a parameter** (#74, §9.6 [0.369]): `over t { m distance(>= 3mm,
//! along: std.z) guard }`.
//!
//! A bound chooses a root and moves nothing (`solve::bounds`); a limit in an `over` block is a
//! requirement of the drawing at every instant of a declared parameter, and **the drawing's free
//! numbers move to meet it**.  A number declared and not given (`param h: Length`) is one number
//! whatever the parameter comes to, as it is to a followed trace (#398 A), and so is a place nothing
//! ties to what the parameter moves (`constants`); everything else follows the parameter, and the
//! drawing is followed with those held (`follow::follow`).
//!
//! Here a limit is **read**: the drawing followed, and every place it has least room at along the
//! parameter found (`read`); and at each its slope in the numbers (`slope`), by the envelope
//! theorem the slope of the room there with the instant held.  **Meeting it is `solve::ranged`'s**,
//! with the bounds read along a curve, by one exchange: an instant is a place a bound is held at,
//! as a point of a curve is.  No row is stated: the freedoms the limits leave are the drawing's
//! still, and which of its answers this is rests on its hints.
//!
//! It is a reading at the march's stations and between them, as a swept claim's is, and no proof.

use crate::constraints::{Constraint, Stretch};
use crate::follow;
use crate::linalg::{self, Mat, Tol};
use crate::model::Sketch;
use crate::solve::bound_tol;
use crate::solve::ranged::over;
use crate::system::{System, RANK_TOL};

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

/// The limits the drawing states, by index into its constraints; not those it claims, which move
/// nothing (`claimed`).
fn stated(sk: &Sketch) -> impl Iterator<Item = (usize, &Constraint, &Stretch)> {
    along(sk, false)
}

/// The limits stated, or those claimed.
fn along(sk: &Sketch, claimed: bool) -> impl Iterator<Item = (usize, &Constraint, &Stretch)> {
    sk.constraints.iter().enumerate().filter(move |(_, c)| c.claim == claimed)
        .filter_map(|(i, c)| Some((i, c, c.over.as_ref()?)))
}

/// Whether the drawing states any.
pub fn any(sk: &Sketch) -> bool {
    stated(sk).next().is_some()
}

/// **What the drawing is followed over the parameter `name` with held**, each one number however the
/// parameter runs: where a limit runs over it, everything a limit may move (`constants`); and where
/// none does, what a bound along a curve, or a limit over another parameter, has brought to its edge
/// (`ranged::at_edges`), which stays where the solve put it.  One no bound stands against is a free
/// function of the parameter still.
pub(crate) fn numbers_held(sk: &Sketch, name: &str) -> Vec<u32> {
    let limited = stated(sk).any(|(_, _, s)| s.name == name);
    if !limited && !crate::solve::ranged::stated(sk) {
        return Vec::new();
    }
    let free = constants(sk, &[name]);
    let held = if limited { free } else { crate::solve::ranged::at_edges(sk, free) };
    held.into_iter().map(|p| p as u32).collect()
}

/// **What is one number however the parameters `names` run**, though nothing states it: every
/// declared unknown with a freedom left where the drawing stands, and with those held, the
/// coordinates left free of whatever no row ties to a reader of the parameters — the height of the
/// ground a leg is judged against.  A declared unknown the drawing works out (`a distance(h) b`
/// between two points otherwise placed) is a measurement, and follows the parameters with the rest;
/// so does a coordinate tied to what they move, which nothing says stands still.
fn constants(sk: &Sketch, names: &[&str]) -> Vec<usize> {
    let unknown: Vec<usize> = sk.free_vars.values().map(|&p| p as usize)
        .filter(|&p| !sk.params[p].fixed).collect();
    let whole = freedoms(sk);
    let most = whole.iter().flatten().fold(0.0, |m: f64, v| m.max(v.abs()));
    let mut out: Vec<usize> = unknown.into_iter()
        .filter(|&p| whole.iter().any(|w| w[p].abs() > 1e-9 * most)).collect();
    let mut left = sk.clone();
    out.iter().for_each(|&p| left.params[p].fixed = true);
    let mut sys = System::new(&left);
    let z = sys.z0(&left);
    let ways = ways(&mut sys, &z);
    if ways.cols > 0 {
        let still = unreached(&left, &sys, names);
        let cols: Vec<usize> = (0..sys.n_free).filter(|&c| still[c]).collect();
        let mut m = Mat::zeros(ways.cols, cols.len());
        for (k, &c) in cols.iter().enumerate() {
            (0..ways.cols).for_each(|w| m.set(w, k, ways.at(c, w)));
        }
        let (rank, order) = linalg::rrqr_with(&m, Tol::Abs(1e-9));
        let mut places: Vec<usize> =
            order[..rank].iter().map(|&k| sys.free[cols[k as usize]] as usize).collect();
        places.sort_unstable();
        out.extend(places);
    }
    out
}

/// Which unknowns of `sys`, compiled from `sk`, no chain of rows ties to a statement reading one of
/// the parameters `names`.
fn unreached(sk: &Sketch, sys: &System, names: &[&str]) -> Vec<bool> {
    let readers: Vec<u32> = names.iter().flat_map(|n| follow::readers(sk, n)).collect();
    let (adj, of) = sys.structure();
    let mut reached = vec![false; sys.n_free];
    let mut on: Vec<bool> = of.iter().map(|id| readers.contains(id)).collect();
    // every row reading an unknown reached, until there is none
    let mut more = true;
    while more {
        more = false;
        for (r, cols) in adj.iter().enumerate() {
            on[r] = on[r] || cols.iter().any(|&c| reached[c]);
            if on[r] {
                for &c in cols {
                    more |= !std::mem::replace(&mut reached[c], true);
                }
            }
        }
    }
    reached.into_iter().map(|r| !r).collect()
}

/// How many of the drawing's numbers its limits may move.
pub fn movable(sk: &Sketch) -> usize {
    measured_by(sk).len()
}

/// Stand `sk` at `t` of the parameter `s` runs over.
fn stand(sk: &mut Sketch, s: &Stretch, t: f64) -> Result<(), String> {
    follow::turned(sk, &s.name, t)
        .and_then(|t| follow::stand(sk, &s.name, t))
        .map_err(|e| format!("not followed to {}: {e}", crate::vocab::num(t)))
}

/// Whether every limit of the drawing holds.
pub fn hold(sk: &Sketch) -> bool {
    read(sk).iter().all(Limited::holds)
}

/// **Each limit of the drawing, read along its parameter**: at the stretch's ends and every station
/// of the march between, and then closed in on about each one with less room than those beside it.
pub fn read(sk: &Sketch) -> Vec<Limited> {
    read_along(sk, false)
}

/// **Each limit the drawing claims** (`claim over t { … }`), read as `read` reads a stated one, of
/// the drawing as it solved without it.
pub fn claimed(sk: &Sketch) -> Vec<Limited> {
    read_along(sk, true)
}

fn read_along(sk: &Sketch, claimed: bool) -> Vec<Limited> {
    if along(sk, claimed).next().is_none() {
        return Vec::new();
    }
    // followed on the drawing itself, where the march is kept for whoever reads it next: one made
    // on the copy goes with it
    for (_, _, over) in along(sk, claimed) {
        let _ = follow::followed(sk, &over.name);
    }
    let mut at = sk.clone();
    follow::home(&mut at);
    let tol = bound_tol(sk);
    along(sk, claimed).map(|(i, c, over)| {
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
            let held: Vec<String> = f.outer(sk).iter().map(|n| format!("`{n}`")).collect();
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
        let c = &sk.constraints[i];
        let reading = c.reading(sk).filter(|m| m.is_finite() && over(c, *m).is_finite())
            .ok_or_else(|| format!("nothing to measure at {}", crate::vocab::num(t)))?;
        Ok(Place { at: t, reading, room: -over(c, reading) })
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
/// what its rows leave, its free numbers among them.
fn freedoms(sk: &Sketch) -> Vec<Vec<f64>> {
    let mut sys = System::new(sk);
    let z = sys.z0(sk);
    let ways = ways(&mut sys, &z);
    let x = sys.full_x(&z);
    let h = NUDGE * z.iter().fold(1.0, |m: f64, v| m.max(v.abs()));
    (0..ways.cols).map(|k| {
        let to: Vec<f64> = z.iter().enumerate().map(|(r, v)| v + h * ways.at(r, k)).collect();
        sys.full_x(&to).iter().zip(&x).map(|(a, b)| (a - b) / h).collect()
    }).collect()
}

/// The free directions of `sys` at `z`, orthonormal, a column each.  Read off the part of its order
/// that has more unknowns than rows, which holds every freedom it has.
pub(crate) fn ways(sys: &mut System, z: &[f64]) -> Mat {
    let order = sys.block_order();
    if order.under_cols.is_empty() {
        return Mat::zeros(z.len(), 0);
    }
    let j = sys.conditioned_sparse(z);
    let m: Mat = j.dense(&order.under_rows, &order.under_cols);
    let null = linalg::rank_and_nullspace_with(&m, Tol::Abs(RANK_TOL)).null();
    let mut out = Mat::zeros(z.len(), null.cols);
    for (r, &col) in order.under_cols.iter().enumerate() {
        (0..null.cols).for_each(|k| out.set(col, k, null.at(r, k)));
    }
    out
}

/// **The numbers a drawing that states limits is moved by**, each the parameter it is and its scale:
/// what is moved least is they, and not where the drawing happens to stand at one instant.  None of
/// a drawing that states none.
pub(crate) fn measured_by(sk: &Sketch) -> Vec<(usize, f64)> {
    if !any(sk) {
        return Vec::new();
    }
    let mut names: Vec<&str> = stated(sk).map(|(_, _, s)| s.name.as_str()).collect();
    names.dedup();
    constants(sk, &names).into_iter().map(|p| (p, sk.params[p].scale)).collect()
}

/// How far limit `i` of the drawing is past its edge at the instant `t`, `sk` stood there; `None`
/// where it is not had there.
pub(crate) fn past(sk: &mut Sketch, i: usize, t: f64) -> Option<f64> {
    let s = sk.constraints[i].over.clone()?;
    stand(sk, &s, t).ok()?;
    let c = &sk.constraints[i];
    Some(over(c, c.reading(sk)?))
}

/// **How far limit `i` of the drawing is past its edge at the instant `t`, as a slope in the numbers
/// `free`**, each times its scale: with the instant held, whose own shift counts for nothing at a
/// least place (the envelope theorem), and which is none at an end of the stretch.  `None` where the
/// drawing is not had there.
pub(crate) fn slope(sk: &Sketch, i: usize, t: f64, free: &[(usize, f64)]) -> Option<Vec<f64>> {
    let mut at = sk.clone();
    let s = at.constraints[i].over.clone()?;
    stand(&mut at, &s, t).ok()?;
    let ways = freedoms(&at);
    // how it changes along each way, by central differences where the drawing stands
    let x = at.get_x();
    let mut moved = at.clone();
    let mut read = |d: &[f64], h: f64| -> Option<f64> {
        moved.set_x(&x.iter().zip(d).map(|(x, d)| x + h * d).collect::<Vec<_>>());
        let _ = crate::expr::evaluate(&mut moved);
        let c = &moved.constraints[i];
        Some(over(c, c.reading(&moved)?))
    };
    let size = NUDGE * at.extent();
    let rates: Vec<f64> = ways.iter().map(|d| {
        let most = d.iter().fold(0.0, |m: f64, v| m.max(v.abs()));
        if most == 0.0 { return Some(0.0) }
        let h = size / most;
        Some((read(d, h)? - read(d, -h)?) / (2.0 * h))
    }).collect::<Option<_>>()?;
    // the numbers' own rates along each way: `D a = rates`, the least such `a`
    let mut d = Mat::zeros(ways.len(), free.len());
    for (r, w) in ways.iter().enumerate() {
        for (c, &(p, scale)) in free.iter().enumerate() {
            d.set(r, c, w[p] * scale);
        }
    }
    Some(linalg::min_norm_solve(&d, &rates, 1e-10).0)
}
