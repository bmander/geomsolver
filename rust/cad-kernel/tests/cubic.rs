//! The cubic fits a sampled curve is written by (`cubic`).

/// **A fit held** (`cubic::fit_held`): a smooth stretch is doubled until it stands
/// within `held`; one whose fit stops closing in — here a curve with a corner in its curvature
/// every unit, which a cubic follows no faster for more poles than its corners allow — keeps the
/// nearest fit met within `tol` and is doubled no further for it; and held to `tol` itself it is
/// `fit_sampled`'s, the first fit within it.
#[test]
fn a_fit_is_held_where_it_closes_in_and_stands_within_its_tolerance_where_it_does_not() {
    use cad_kernel::cubic::{fit_held, fit_sampled};
    let sampled = |f: fn(f64) -> (f64, f64)| move |lo: f64, hi: f64, n: usize| -> Vec<(f64, f64)> {
        (0..=n).map(|k| f(lo + (hi - lo) * k as f64 / n as f64)).collect()
    };
    let smooth = sampled(|u| (4.0 * (1.0 + (u / 6.0) * (u / 6.0)).sqrt(), u));
    let (loose, _, e0) = fit_sampled(&smooth, (-6.0, 6.0), None, 1e-4).unwrap();
    let (held, _, e1) = fit_held(&smooth, (-6.0, 6.0), None, 1e-6, 1e-4).unwrap();
    assert!(e0 <= 1e-4 && e0 > 1e-6, "{e0}");
    assert!(e1 <= 1e-6, "{e1}");
    assert!(held.len() > loose.len(), "{} against {}", held.len(), loose.len());
    // held to its tolerance alone it is the fit it always was
    let (same, _, e2) = fit_held(&smooth, (-6.0, 6.0), None, 1e-4, 1e-4).unwrap();
    assert!(same.len() == loose.len() && e2 == e0);
    // off the grid of every doubling, so no fit puts a knot on a corner
    let rough = sampled(|u| {
        let w = (u * 0.7310585786300049).fract() - 0.5;
        (u, 0.02 * w * w * w.abs())
    });
    let (nearest, _, e3) = fit_held(&rough, (0.0, 8.0), None, 1e-9, 1e-3).unwrap();
    assert!(e3 <= 1e-3 && e3 > 1e-9, "{e3}");
    assert!(nearest.len() <= cad_kernel::cubic::HELD_SPANS + 3, "{}", nearest.len());
    assert!(fit_held(&rough, (0.0, 8.0), None, 1e-12, 1e-9).is_none());
}
