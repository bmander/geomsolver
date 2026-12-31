//! The car's rear differential (`differential/`): a hypoid final drive, straight bevel spiders and
//! side gears, tapered roller bearings, and the castings, shafts, seals and fasteners about them,
//! 81 bodies in one document.  What is held here is that every turned, cast and bolted part is
//! built exactly with its edges broken and filleted, and, in the slow tier, that the housing is,
//! that the whole solves to DOF 0, that every clearance it claims holds and that the differential's
//! gears roll through a pitch without closing their backlash.
use gcs_core::diagnose::{diagnose, judge_solids, DiagnoseOptions};
use gcs_core::program::Elaborated;
use std::path::PathBuf;

fn dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../examples/differential")
}

/// `text` elaborated with its modules read as solventc reads them from the document's directory,
/// and solved.
fn read(text: &str) -> Elaborated {
    fixtures::elaborate(text, &mut |m| fixtures::module_beside(&dir(), "differential/read.sv", m))
}

fn document(name: &str) -> String { std::fs::read_to_string(dir().join(name)).unwrap() }

/// Every solid claim `text` makes, `n` of them, holds.
fn every_claim_holds(text: &str, n: usize) {
    let e = read(text);
    assert!(e.diags.is_empty(), "{:#?}", e.diags);
    let verdicts = judge_solids(&e.sketch);
    assert_eq!(verdicts.len(), n, "the document's claims");
    for v in &verdicts {
        assert_eq!(v.holds(), Some(true), "{}", gcs_core::report::solid_claim_text(v));
    }
}

/// Each of `names` in `text` is a solid built exactly.
fn every_one_is_exact(text: &str, names: &[&str]) {
    let e = read(text);
    assert!(e.diags.is_empty(), "{:#?}", e.diags);
    for name in names {
        let i = fixtures::solid(&e, name);
        assert!(e.sketch.exact_solid(i).is_ok(), "{name}: {:?}", e.sketch.exact_solid(i).err());
    }
}

/// **The pinion's shaft and its nut are built exactly**, splined and threaded, each edge broken and
/// each shoulder filleted.
#[test]
fn the_pinions_shaft_and_nut_are_exact() {
    every_one_is_exact("unit mm\nuse std\nuse parts\nshank := parts.PinionShaft()\n\
        nut := parts.PinionNut()\n", &["shank.body", "nut.body"]);
}

/// **Both flanges are built exactly**: the companion and a stub shaft's, splined and drilled.
#[test]
fn the_flanges_are_exact() {
    every_one_is_exact("unit mm\nuse std\nuse parts\nyoke := parts.Companion()\n\
        stub := parts.StubShaft()\n", &["yoke.body", "stub.body"]);
}

/// **A bearing and the plain hardware are built exactly**, their edges broken.
#[test]
fn a_bearing_and_the_hardware_are_exact() {
    every_one_is_exact("unit mm\nuse std\nuse parts\nuse tapered\n\
        spacer := parts.Spacer()\ndish := parts.DishWasher()\npin := parts.CrossPin()\n\
        web := parts.RingWeb()\ntaps := parts.RingTaps()\n\
        bolt := parts.Bolt(d: 10mm, af: 15mm, head: 6mm, L: 20mm)\n\
        head := tapered.Tapered(tapered.m802048)\n",
        &["spacer.body", "dish.body", "pin.body", "web.body", "taps.body", "bolt.body",
          "head.cup", "head.cone", "head.cage", "head.rollers"]);
}

/// **The differential's case is built exactly**, its windows' edges and its holes' mouths broken.
#[test]
fn the_case_is_exact() {
    every_one_is_exact("unit mm\nuse std\nuse case\ncarrier := case.Case()\n", &["carrier.body"]);
}

/// **A side bearing's cap and the cover are built exactly**, the cover's joint and its filler's
/// boss blended into its drum.
#[test]
fn the_cap_and_the_cover_are_exact() {
    every_one_is_exact("unit mm\nuse std\nuse housing\ncap := housing.Cap(s: 1)\n\
        plate := housing.Cover()\n", &["cap.body", "plate.body"]);
}

/// **The housing is built exactly**: its hubs, nose, ribs, bosses, mounts and joint blended into the
/// drum, the saddles into its inside, and every bore cut through the blends.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 12 s: blends over blends, every foot filleted")]
fn the_housing_is_exact() {
    every_one_is_exact("unit mm\nuse std\nuse housing\nhoused := housing.Housing()\n",
        &["housed.body"]);
}

/// **The whole stands where its numbers put it**: every part placed, nothing left free.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, half a minute: 328 instances placed")]
fn the_assembly_solves_with_nothing_left_free() {
    let e = read(&document("differential.sv"));
    assert!(e.diags.is_empty(), "{:#?}", e.diags);
    let mut sk = e.sketch.clone();
    let d = diagnose(&mut sk, DiagnoseOptions { solid_claims: false, ..Default::default() });
    assert_eq!(d.dof, 0);
}

/// **What turns clears what stands still**, by the document's own claims.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: 19 clearances of whole castings")]
fn every_clearance_the_assembly_claims_holds() {
    every_claim_holds(&document("differential.sv"), 19);
}

/// **A spider and a side gear roll through a pitch at their ratio, never closing their backlash.**
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: two generated gears at 37 poses")]
fn the_differential_gears_roll_clear() {
    every_claim_holds(&document("mesh.sv"), 1);
}
