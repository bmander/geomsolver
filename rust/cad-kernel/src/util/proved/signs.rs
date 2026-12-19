//! The exact sign of a sum of doubles: the last resort of a geometric predicate.
//!
//! Generated from `experiments/rattle-kernel/signs/src/lib.rt` by `extract.py`, which
//! drops the contracts and leaves the code as it is.  Do not edit: change the source, prove
//! it, and extract again.
#![allow(dead_code, clippy::all)]

/// The sign of the exact (real) sum of the terms: -1, 0 or 1.  `None` if a term is not finite.
///
/// Every finite double is a whole number `m` of units `2^k / 2^1074`, with `m < 2^53` and
/// `k < 2046`.  The terms' `m` are added in two rows of buckets, one for the positive terms and
/// one for the negative, by `k`; then one pass from the lowest bucket up carries their difference
/// in base 2, and the sign is the last carry's, or whether any digit on the way was 1.
pub fn sign_of_sum(terms: &[f64]) -> Option<i8>
{
    // up[k] and down[k]: the sums of the positive and of the negative terms' m at 2^k
    let mut up = [0u128; 2046];
    let mut down = [0u128; 2046];
    for &x in terms {
        let bits = x.to_bits();
        let field = bits % 0x8000_0000_0000_0000 / 0x10_0000_0000_0000;
        if field == 2047 {
            return None;
        }
        let fraction = bits % 0x10_0000_0000_0000;
        let mut m = fraction;
        let mut k = 0;
        if field != 0 {
            m = fraction + 0x10_0000_0000_0000;
            k = field - 1;
        }
        if bits >= 0x8000_0000_0000_0000 {
            down[k as usize] += m as u128;
        } else {
            up[k as usize] += m as u128;
        }
    }
    // the carry into bucket j, as `high - low` with one of them 0, and whether a digit was 1
    let mut high: u128 = 0;
    let mut low: u128 = 0;
    let mut odd = false;
    for j in 0..2046 {
        let a = high + up[j];
        let b = low + down[j];
        if a >= b {
            let t = a - b;
            if t % 2 == 1 {
                odd = true;
            }
            high = t / 2;
            low = 0;
        } else {
            let t = b - a;
            if t % 2 == 1 {
                odd = true;
            }
            high = 0;
            low = (t + 1) / 2;
        }
    }
    if high > low {
        Some(1)
    } else if low > high {
        Some(-1)
    } else if odd {
        Some(1)
    } else {
        Some(0)
    }
}
