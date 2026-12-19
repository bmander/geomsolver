//! Calls `exact` from the Rust dialect.

/// Through the checked wrapper, which has no `requires`.
pub fn sum_with_error(a: f64, b: f64) -> (f64, f64) {
    match exact::two_sum_checked(a, b) {
        Some(pair) => pair,
        None => panic!("out of range"),
    }
}
