//! Whether a cubic Bézier piece is within a tolerance of its chord, decided exactly, by a bound on
//! its sag that holds at every point of the piece and not at a few.
//!
//! Generated from `experiments/rattle-kernel/sag/src/lib.rt` by `extract.py`, which
//! drops the contracts and leaves the code as it is.  Do not edit: change the source, prove
//! it, and extract again.
#![allow(dead_code, clippy::all)]

use super::{exact, signs};

/// Pushes onto `out` the product of `x` with each of `ys`, as the rounded product and its error:
/// `false`, with `out` part done, unless each product is exact.
fn scale_by(out: &mut Vec<f64>, ys: &[f64], x: f64) -> bool
{
    for &y in ys {
        let Some((p, e)) = exact::two_product_checked(x, y) else {
            return false;
        };
        out.push(p);
        out.push(e);
    }
    true
}

/// Pushes onto `out` the product of each of `xs` with each of `ys`, two doubles a product: their
/// sum is the sum of `xs` times the sum of `ys`.
fn product_onto(out: &mut Vec<f64>, xs: &[f64], ys: &[f64]) -> bool
{
    for &x in xs {
        if !scale_by(out, ys, x) {
            return false;
        }
    }
    true
}

/// Pushes onto `out` the 72 doubles of −(3b − 2a − c)²: `b + b + b − a − a − c` times its negation,
/// multiplied out, so that nothing is scaled or added in doubles.
fn less_square(out: &mut Vec<f64>, a: f64, b: f64, c: f64) -> bool
{
    let f = [b, b, b, -a, -a, -c];
    let g = [-b, -b, -b, a, a, c];
    product_onto(out, &f, &g)
}

/// 248 doubles whose exact sum is 16 tol² − |3b − 2a − c|²: `tol` four times, squared, and each
/// coordinate's `less_square`.  `None` unless every product is exact.
fn slack(a: [f64; 3], b: [f64; 3], c: [f64; 3], tol: f64) -> Option<Vec<f64>>
{
    let t = [tol, tol, tol, tol];
    let mut out = Vec::new();
    if !product_onto(&mut out, &t, &t) {
        return None;
    }
    if !less_square(&mut out, a[0], b[0], c[0]) {
        return None;
    }
    if !less_square(&mut out, a[1], b[1], c[1]) {
        return None;
    }
    if !less_square(&mut out, a[2], b[2], c[2]) {
        return None;
    }
    Some(out)
}

/// Whether |3b − 2a − c|² ≤ 16 tol², exactly.
fn within(a: [f64; 3], b: [f64; 3], c: [f64; 3], tol: f64) -> Option<bool>
{
    let terms = slack(a, b, c, tol)?;
    let s = signs::sign_of_sum(&terms)?;
    Some(s >= 0)
}

/// Whether a cubic Bézier piece is nowhere further than `tol` from its chord.
///
/// With `F1 = 3P1 − 2P0 − P3` and `F2 = 3P2 − P0 − 2P3`, the piece less its chord at `u` is
/// `u(1 − u)((1 − u)F1 + uF2)`, so it is within `tol` everywhere when `|F1|` and `|F2|` are at most
/// `4 tol`; that is what is decided, exactly.  `None` when `tol` is negative, and when a product
/// would not be exact (a NaN, an infinity, a number out of range); never when every coordinate and
/// `tol` are finite, zero or between `2^-484` and `2^498` in size, and `tol` is not negative.
pub fn flat(p0: [f64; 3], p1: [f64; 3], p2: [f64; 3], p3: [f64; 3], tol: f64) -> Option<bool>
{
    if !(tol >= 0.0) {
        return None;
    }
    // F1, then F2
    let near = within(p0, p1, p3, tol)?;
    if !near {
        return Some(false);
    }
    within(p3, p2, p0, tol)
}
