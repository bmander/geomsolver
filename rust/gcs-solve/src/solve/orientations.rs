//! **A stated orientation chooses the root** (§9.6, #157): `ccw(a, b, c)` / `cw(a, b, c)` as the
//! document states it (`Sketch::orientations`, apart from the plan's recorded choices in
//! `Sketch::branches`), read on the drawing as a bound is — the triangle's signed height — and,
//! where it does not hold, a point of the triangle carried across the line through the other two:
//! on the seeds (`cross_bounds`) and on the solution (`System::steer`).

#[allow(unused_imports)]
use crate::fmath::Det;
use crate::model::{orientation_xy, EntRef, Sketch};

use super::bounds::{bound_tol, carry};

/// The three points a stated orientation names, ascending as the record keys them; `None` for a
/// key no triple of the sketch's points spells (a document's raw `branch` key, or one naming a
/// point the sketch does not have).
pub fn triangle(sk: &Sketch, key: &str) -> Option<[usize; 3]> {
    let p = crate::decompose::branch_key_points(key)?;
    p.iter().all(|&i| i < sk.points.len()).then_some(p)
}

/// **The plane triangle `t` is read in** (#109): the one its points are drawn in — each there, or
/// by a twin of its own (§6.7) — `Some(None)` the page.  A point standing in space (a contact on
/// a set) has no plane to say, and is read at its foot on that one.  `None` where no point of it
/// is drawn, or two are in planes apart: nothing says which way is round.
pub fn plane(sk: &Sketch, t: [usize; 3]) -> Option<Option<usize>> {
    let drawn: Vec<usize> = t.into_iter().filter(|&p| sk.points[p].z.is_none()).collect();
    let there = |p: usize, pl: Option<usize>| {
        sk.plane_of(p) == pl || pl.is_some_and(|pl| sk.twin_in(p, pl).is_some())
    };
    drawn.iter().map(|&p| sk.plane_of(p)).find(|&pl| drawn.iter().all(|&q| there(q, pl)))
}

/// Triangle `t`'s points in the plane it is read in (`plane`), each where it stands there.
fn placed(sk: &Sketch, t: [usize; 3]) -> Option<[(f64, f64); 3]> {
    let pl = plane(sk, t)?;
    Some(t.map(|p| {
        if sk.points[p].z.is_none() && sk.plane_of(p) == pl {
            sk.point_xy(p)
        } else {
            sk.on_view_sheet(sk.world_point(p), pl)
        }
    }))
}

/// Twice triangle `t`'s signed area in the plane it is read in, positive counter-clockwise;
/// `None` where it is read in none.
pub fn turn(sk: &Sketch, t: [usize; 3]) -> Option<f64> {
    let [a, b, c] = placed(sk, t)?;
    Some(orientation_xy(a.0, a.1, b.0, b.1, c.0, c.1))
}

/// Every parameter `turn` reads: the points' coordinates, and where one stands out of the plane
/// the triangle is read in, what places that plane and its own frame.
pub(super) fn params(sk: &Sketch, t: [usize; 3]) -> Vec<u32> {
    let mut read: Vec<u32> = t.into_iter().flat_map(|p| sk.point_all_params(p)).collect();
    let pl = plane(sk, t).flatten();
    if t.into_iter().any(|p| sk.points[p].z.is_some() || sk.plane_of(p) != pl) {
        let own = t.into_iter().filter_map(|p| {
            sk.points[p].chart.map(|f| f as usize).or_else(|| sk.plane_of(p))
        });
        let frames: std::collections::BTreeSet<usize> = own.chain(pl).collect();
        read.extend(frames.into_iter().flat_map(|f| sk.frame_params(f)));
    }
    read
}

/// How far apart `a` and `b` stand.
fn apart(a: (f64, f64), b: (f64, f64)) -> f64 {
    (b.0 - a.0).dhypot(b.1 - a.1)
}

/// **Whether the stated orientation `key` holds** on the drawing (§9.6): what the steering, the
/// elaborator and the diagnosis all ask.  It holds where the triangle turns the stated way (the
/// record's sign, +1 counter-clockwise in the key's order, −1 clockwise), its least height more
/// than `tol`, the solve's own (`bound_tol`): a triangle flat within it turns neither way, so a
/// stated orientation of three points the drawing puts on one line does not hold.  `None` for a
/// key the record does not state, or one naming no triangle of the sketch.
pub fn holds(sk: &Sketch, key: &str, tol: f64) -> Option<bool> {
    let sign = *sk.orientations.get(key)?;
    let t = triangle(sk, key)?;
    let Some([a, b, c]) = placed(sk, t) else { return Some(false) };
    let longest = apart(a, b).max(apart(b, c)).max(apart(c, a));
    // twice the area over the longest side: the least of the triangle's three heights
    let height = if longest > 0.0 { turn(sk, t)? / longest } else { 0.0 };
    Some(sign.signum() as f64 * height > tol)
}

/// Whether every stated orientation holds on the drawing as it stands (§9.6).
pub fn orientations_hold(sk: &Sketch) -> bool {
    broken(sk).is_empty()
}

/// Every stated orientation the drawing breaks, by key, in the record's order.
pub fn broken(sk: &Sketch) -> Vec<String> {
    let tol = bound_tol(sk);
    sk.orientations.iter()
        .filter(|(k, _)| holds(sk, k, tol) == Some(false))
        .map(|(k, _)| k.clone())
        .collect()
}

/// How long the side of triangle `t` through the two points other than `q` is; `None` where they
/// stand on one another and draw no line.
fn base_of(sk: &Sketch, t: [usize; 3], q: usize) -> Option<f64> {
    let at = placed(sk, t)?;
    let mut others = (0..3).filter(|&k| t[k] != q).map(|k| at[k]);
    let base = apart(others.next()?, others.next()?);
    (base > 0.0).then_some(base)
}

/// The height of point `q` of triangle `t` over the line through the other two, signed by the
/// way the triangle turns in the key's order: what carrying `q` across that line reverses.
/// `None` where the other two stand on one another and draw no line.
fn height_of(sk: &Sketch, t: [usize; 3], q: usize) -> Option<f64> {
    let base = base_of(sk, t, q)?;
    Some(turn(sk, t)? / base)
}

/// The point of triangle `t` a solve carries: the last of the three in the key's order with a
/// coordinate it moves (`free`).
fn carried(sk: &Sketch, t: [usize; 3], free: &std::collections::BTreeSet<u32>) -> Option<usize> {
    let own = |p: usize| sk.own_params(EntRef::point(p)).iter().any(|i| free.contains(i));
    t.iter().rev().copied().find(|&p| own(p))
}

/// The two points of the stated orientation `key` its carried point (`carried`) is carried across
/// the line through; `None` where no point of it moves.
pub(super) fn line_of(
    sk: &Sketch,
    key: &str,
    free: &std::collections::BTreeSet<u32>,
) -> Option<[usize; 2]> {
    let t = triangle(sk, key)?;
    let q = carried(sk, t, free)?;
    let mut others = t.into_iter().filter(|&p| p != q);
    Some([others.next()?, others.next()?])
}

/// The height of the point of the stated orientation `key` a solve carries (`carried`) over the
/// line through the other two, as `across` reads it.
pub(super) fn reading(sk: &Sketch, key: &str, free: &std::collections::BTreeSet<u32>)
    -> Option<f64> {
    let t = triangle(sk, key)?;
    height_of(sk, t, carried(sk, t, free)?)
}

/// Where the point of the stated orientation `key` a solve carries is carried to (`across`),
/// nearest first, as the drawing stands: its mirror in the line through the other two, where that
/// is on the stated side by more than the solve's tolerance, then half that line's length onto
/// the stated side, or its height there where that is farther — a point standing on the line, or
/// one of a sliver whose least height is another's, has no mirror that holds.  Empty where no
/// point of it moves, or the other two stand on one another and draw no line.  `tol` is the
/// solve's own, `bound_tol(sk)`.
pub(super) fn aims(sk: &Sketch, key: &str, tol: f64, free: &std::collections::BTreeSet<u32>) -> Vec<f64> {
    let (Some(t), Some(&sign)) = (triangle(sk, key), sk.orientations.get(key)) else {
        return Vec::new();
    };
    let Some(q) = carried(sk, t, free) else { return Vec::new() };
    let (Some(h), Some(base)) = (height_of(sk, t, q), base_of(sk, t, q)) else {
        return Vec::new();
    };
    let s = sign.signum() as f64;
    let far = s * (0.5 * base).max(h.abs());
    let mut out = Vec::new();
    if -s * h > tol {
        out.push(-h);
    }
    if out.iter().all(|&a| (a - far).abs() > tol) {
        out.push(far);
    }
    out
}

/// Where the point of the stated orientation `key` a solve carries aims first (`aims`), where the
/// drawing breaks it: what the block pass's root search reads (`blocks::Search`).  `tol` is the
/// solve's own, `bound_tol(sk)`.
pub(super) fn aim(
    sk: &Sketch,
    key: &str,
    tol: f64,
    free: &std::collections::BTreeSet<u32>,
) -> Option<f64> {
    if holds(sk, key, tol)? {
        return None;
    }
    aims(sk, key, tol, free).first().copied()
}

/// Every stated orientation the drawing breaks, by key, with where the point a solve carries
/// aims (`aims`), nearest first: what `System::steer` and `cross_bounds` read.
pub(super) fn broken_aims(
    sk: &Sketch,
    free: &std::collections::BTreeSet<u32>,
) -> Vec<(String, Vec<f64>)> {
    let tol = bound_tol(sk);
    broken(sk).into_iter().map(|k| {
        let a = aims(sk, &k, tol, free);
        (k, a)
    }).collect()
}

/// **A stated orientation chooses the side** (§9.6, #157): carry the point of the triangle `key`
/// names that a solve moves (`carried`) across the line through the other two, to where its
/// height over that line reads `aim`, its twins and lifts with it (`bounds::carry`).  The point
/// moved, or `None` where none can be.
pub(super) fn across(
    sk: &mut Sketch,
    key: &str,
    aim: f64,
    free: &std::collections::BTreeSet<u32>,
) -> Option<usize> {
    let t = triangle(sk, key)?;
    let q = carried(sk, t, free)?;
    carry(sk, &[EntRef::point(q)], &|sk: &Sketch, q| height_of(sk, t, q), false, aim, free)
}
