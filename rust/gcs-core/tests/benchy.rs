//! **3DBenchy written in Solvent** (`rust/examples/benchy/benchy.sv`), built exactly stage by stage
//! and held to brep-bench's reference (`integration/benchy`): the boat's volume there is
//! 15550.999869574227 to 2e-5, and each stage's is what the reference's own construction makes of
//! it, read off the kernel at that stage.  A stage is a solid of the document, so a wrong one is
//! found where it is wrong and not in the boat's total.

use crate::common::solid_named;

/// The part of the volume a stage may stand off the reference's: brep-bench's for the whole boat.
const AGREES: f64 = 2e-5;

/// The document solved, its lettering read from the module beside it.
fn lettered(doc: &str) -> (gcs_core::program::Elaborated, gcs_core::model::Sketch) {
    let (mut p, errors) = gcs_core::syntax::parse(doc);
    assert!(errors.is_empty(), "{errors:?}");
    let linked = gcs_core::modules::link(&mut p, &mut |name: &str| match name {
        "letters" => Some(include_str!("../../examples/benchy/letters.sv").to_string()),
        _ => gcs_core::library::resolve(name),
    });
    assert!(linked.is_empty(), "{linked:?}");
    let e = gcs_core::program::elaborate(&p);
    assert!(e.ok(), "{:?}", e.diags);
    let sk = crate::common::solved(&e);
    (e, sk)
}

/// The solid `name` of the document, built exactly: its volume in mm³.
fn stage(name: &str) -> f64 {
    let doc = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../examples/benchy/benchy.sv")).unwrap();
    let (e, sk) = lettered(&doc);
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

/// **The well's rounds**: the foot of its walls, of the transom's inside and of the ramp, the rims
/// along the ramp, the ridge and the foredeck, rounded to 1 with the hawse pipes' bores open in the
/// well; then the transom's sides to 0.6, down onto the floor's rounds — and the well so rounded cut
/// from the hull and the band.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about four minutes: the well's rounds and the band's")]
fn the_wells_rounds_are_built() {
    held("decked", 11188.607482815);
}

/// **The whole boat**, every part of it on and every opening and letter cut: the reference's volume,
/// its gunwale's rims, the well's bow and the rod holder's foot, 0.3 mm³ together, not rounded yet.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about six minutes: every round and the whole boat")]
fn the_whole_boat_is_built() {
    let got = stage("boat");
    assert!((got / 15550.999869574227 - 1.).abs() < 3e-5, "the boat is {got}");
}
