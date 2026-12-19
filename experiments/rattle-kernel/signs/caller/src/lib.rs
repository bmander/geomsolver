//! Calls `signs` from the Rust dialect.

/// Through the function's no-`requires` contract: the sign of the exact sum of finite terms.
pub fn sign_of(terms: &[f64]) -> i8 {
    match signs::sign_of_sum(terms) {
        Some(sign) => sign,
        None => panic!("a term is not finite"),
    }
}
