//! What the solver's suite reads of **the cell complex** (#735 A1, `brep::complex`): its cells'
//! volumes, for the closed class's tests. The complex's own tests are the kernel's
//! (`cad-kernel/tests/complex.rs`, #1077).
use gcs_core::brep::complex::Complex;

/// The bounded cells' volumes, smallest first.
pub(crate) fn volumes(c: &Complex) -> Vec<f64> {
    let mut v: Vec<f64> = c.cells().unwrap()[1..].iter().map(|k| k.volume).collect();
    v.sort_by(f64::total_cmp);
    v
}
