//! **3DBenchy written in Solvent** (`rust/examples/benchy/benchy.sv`), built exactly stage by stage
//! and held to brep-bench's reference (`integration/benchy`): the boat's volume there is
//! 15550.999869574227 to 2e-5, and each stage's is what the reference's own construction makes of
//! it, read off the kernel at that stage.  A stage is a solid of the document, so a wrong one is
//! found where it is wrong and not in the boat's total.

use crate::common::{read_solved, solid_named};

/// The part of the volume a stage may stand off the reference's: brep-bench's for the whole boat.
const AGREES: f64 = 2e-5;

/// The solid `name` of the document, built exactly: its volume in mm³.
fn stage(name: &str) -> f64 {
    let doc = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../examples/benchy/benchy.sv")).unwrap();
    let (e, sk) = read_solved(&doc);
    // under `SOLVENT_SWEEP_DUMP=<dir>`, each Boolean refused on the way written there, to be made
    // again alone (`cad-kernel`'s example `boolean_replay`)
    let context = gcs_core::brep::Context::from_vars(|k| std::env::var_os(k));
    let s = gcs_core::brep::swept::dump::refusals(context).run(|| sk.exact_solid(solid_named(&e, name)))
        .unwrap_or_else(|e| panic!("`{name}` is refused: {e}"));
    s.brep.check(1e-6).unwrap_or_else(|e| panic!("`{name}` does not hold: {e}"));
    gcs_core::brep::props::volume(&s.brep) / s.mm.powi(3)
}

fn held(name: &str, want: f64) {
    let got = stage(name);
    assert!(((got - want) / want).abs() <= AGREES, "`{name}` is {got}, the reference's {want}");
}

/// **The outer wall's band, its rims rounded**: the side view's section within the plan's outline,
/// the bow's support and each side's carrier, its top and bottom rims rounded to 0.2 where each of
/// those four walls meets the section — four statements, thirty-five regions, their canals crossing
/// at the corners where the plan, a carrier and the bow's wall follow one another round the hull.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about three minutes: the band's rims, a region at a time")]
fn the_bands_rounded_rims_are_the_references() {
    held("band", 2726.185810693);
}
