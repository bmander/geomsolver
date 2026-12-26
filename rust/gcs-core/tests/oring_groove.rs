//! **`hardware.Groove`**: an O-ring's groove cut in a body it is handed, its size the ring's.  The
//! piston of `rust/examples/oring_piston.sv` against its closed form, and the claim that the groove
//! has a floor and two walls, off either end of the body and too near one.

use crate::common::{built, text::solved};
use gcs_core::brep::props;
use gcs_core::program::Elaborated;
use std::f64::consts::PI;

const PISTON: &str = include_str!("../../examples/oring_piston.sv");

/// Each volume claimed, as the report says it, the groove's lining apart from the piston's.
fn said(e: &Elaborated) -> (Vec<String>, Vec<String>) {
    gcs_core::report::measure_answers(&e.sketch, &e.measures).into_iter().map(|a| a.text)
        .filter(|l| l.contains("claimed")).partition(|l| l.contains("lining"))
}

/// The piston holds what turning the groove leaves of it, and says so of itself.
#[test]
fn a_piston_grooved_for_its_ring_holds_its_closed_form() {
    let e = solved(PISTON);
    let (r, rb, w) = (7.7_f64, 8.0 - 0.88 * 1.78, 1.35 * 1.78);
    let want = PI * (r * r * 30.0 - (r * r - rb * rb) * w);
    let v = props::volume(&built(&e, "piston").0.solid);
    assert!((v - want).abs() < 1e-8 * want, "{v} against {want}");
    let (lining, piston) = said(&e);
    assert_eq!((lining.len(), piston.len()), (1, 2), "{lining:?} {piston:?}");
    assert!(lining.iter().chain(&piston).all(|l| l.ends_with("kept")), "{lining:?} {piston:?}");
}

/// A groove past either end of the piston, across an end, or with less than its wall left beside
/// one, is refuted; one with its wall whole is not.
#[test]
fn a_groove_off_the_body_is_refuted() {
    for (z, kept) in [(35.0, false), (30.5, false), (30.0, false), (29.9, false), (29.7, true), (2.7, true),
                      (2.45, false), (2.0, false), (-5.0, false)] {
        let src = PISTON.replace("z: 8mm", &format!("z: {z}mm"));
        assert_ne!(src, PISTON);
        let (lining, _) = said(&solved(&src));
        assert_eq!(lining.len(), 1, "{z}: {lining:?}");
        assert!(lining[0].ends_with(if kept { "kept" } else { "refuted" }), "{z}: {lining:?}");
    }
}
