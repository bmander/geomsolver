//! Error-free transformations, after `cad-kernel`'s `util::expansion` (Shewchuk's expansions).
//!
//! Generated from `experiments/rattle-kernel/exact/src/lib.rt` by `extract.py`, which
//! drops the contracts and leaves the code as it is.  Do not edit: change the source, prove
//! it, and extract again.
#![allow(dead_code, clippy::all)]

/// The rounded sum `x` of `a` and `b`, and its error `e`: `x + e` is `a + b` exactly.
pub fn two_sum(a: f64, b: f64) -> (f64, f64)
{
    let x = a + b;
    let bv = x - a;
    let av = x - bv;
    (x, (a - av) + (b - bv))
}

/// The rounded difference `x` of `a` and `b`, and its error `e`: `x + e` is `a - b` exactly.
pub fn two_diff(a: f64, b: f64) -> (f64, f64)
{
    let x = a - b;
    let bv = a - x;
    let av = x + bv;
    (x, (a - av) + (bv - b))
}

/// `two_sum` in three operations, when `a` is at least as large as `b`.
pub fn fast_two_sum(a: f64, b: f64) -> (f64, f64)
{
    let x = a + b;
    (x, b - (x - a))
}

/// Shewchuk's GROW-EXPANSION for a two-component expansion `(e0, e1)` and a double `b`:
/// `h0 + h1 + h2` is `e0 + e1 + b` exactly.
pub fn grow(e0: f64, e1: f64, b: f64) -> (f64, f64, f64)
{
    let (q, h0) = two_sum(b, e0);
    let (q, h1) = two_sum(q, e1);
    (h0, h1, q)
}

/// `two_sum` for any two doubles: `None` unless both are finite and at most `2^1000` in size.
/// What a caller with no proof (the Rust dialect) can call.
pub fn two_sum_checked(a: f64, b: f64) -> Option<(f64, f64)>
{
    if a.abs() <= 1.0715086071862673e301 && b.abs() <= 1.0715086071862673e301 {
        Some(two_sum(a, b))
    } else {
        None
    }
}

/// `two_diff` for any two doubles: `None` unless both are finite and at most `2^1000` in size.
pub fn two_diff_checked(a: f64, b: f64) -> Option<(f64, f64)>
{
    if a.abs() <= 1.0715086071862673e301 && b.abs() <= 1.0715086071862673e301 {
        Some(two_diff(a, b))
    } else {
        None
    }
}

/// The rounded product `x` of `a` and `b`, and its error `e` by one fused step: `x + e` is
/// `a * b` exactly.
pub fn two_product(a: f64, b: f64) -> (f64, f64)
{
    let x = a * b;
    (x, a.mul_add(b, -x))
}

/// `two_product` for any two doubles: `None` unless the product is exact, that is unless both
/// are finite and at most `2^498` in size, and each is zero or at least `2^-484` in size.
pub fn two_product_checked(a: f64, b: f64) -> Option<(f64, f64)>
{
    let (sa, sb) = (a.abs(), b.abs());
    if !(sa <= 8.183476519740355e149 && sb <= 8.183476519740355e149) {
        None
    } else if sa == 0.0 || sb == 0.0 {
        Some((a * b, 0.0))
    } else if sa >= 2.002083095183101e-146 && sb >= 2.002083095183101e-146 {
        Some(two_product(a, b))
    } else {
        None
    }
}
