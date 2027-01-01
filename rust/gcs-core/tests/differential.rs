//! The car's rear differential (`differential/`): a hypoid final drive, straight bevel spiders and
//! side gears, tapered roller bearings, and the castings, shafts, seals and fasteners about them,
//! 82 bodies in one document.  What is held here is that every turned, cast and bolted part is
//! built exactly with its edges broken and filleted, and, in the slow tier, that the housing is,
//! that the whole solves to DOF 0, that every clearance it claims holds, that what is drawn up bears
//! on what it is drawn up to, and that the differential's gears roll through a pitch without closing
//! their backlash.
use gcs_core::diagnose::{diagnose, judge_solids, DiagnoseOptions};
use gcs_core::program::Elaborated;
use gcs_core::solid::touching::{self, Touch};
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

/// Every two faces `text` claims to touch, `n` pairs of them, bear on each other over `least` mm² or
/// more.
fn every_seat_bears(text: &str, n: usize, least: f64) {
    let e = read(text);
    assert!(e.diags.is_empty(), "{:#?}", e.diags);
    let verdicts = touching::judge(&e.sketch);
    assert_eq!(verdicts.len(), n, "the document's claims");
    for v in &verdicts {
        let said = gcs_core::report::touch_text(e.sketch.units, v);
        let Ok(Touch::Over { area, .. }) = v.read else { panic!("{said}") };
        assert!(area >= least, "{said}");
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

/// **Every fit, shim and washer is right at every size its parts may be made to** (#1898): nine fits,
/// two washers' play, and two packs of shims, one claimed from below and above apart.  And the limits
/// are what holds them: with a tail bearing's seat ground to its drawn size, its cone slips.
#[test]
fn every_fit_holds_over_its_limits() {
    let held = |text: &str| -> Vec<bool> {
        let e = read(text);
        assert!(e.diags.is_empty(), "{:#?}", e.diags);
        e.value_claims.iter().map(|c| c.holds).collect()
    };
    let text = document("fits.sv");
    assert_eq!(held(&text), [true; 14]);
    let seat = "shaft: {lo: 0.018mm, hi: 0.03mm}";
    assert!(text.contains(seat));
    let slack = held(&text.replace(seat, "shaft: {lo: 0mm, hi: 0.03mm}"));
    assert_eq!(slack.iter().filter(|h| !**h).count(), 1, "{slack:?}");
}

/// **The pinion's shaft and its nut are built exactly**, splined and threaded, each edge broken and
/// each shoulder filleted.
#[test]
fn the_pinions_shaft_and_nut_are_exact() {
    every_one_is_exact("unit mm\nuse std\nuse differential.parts\n\
        shank := differential.parts.PinionShaft()\n\
        nut := differential.parts.PinionNut()\n", &["shank.body", "nut.body"]);
}

/// **Both flanges are built exactly**: the companion and a stub shaft's, splined and drilled.
#[test]
fn the_flanges_are_exact() {
    every_one_is_exact("unit mm\nuse std\nuse differential.parts\n\
        yoke := differential.parts.Companion()\n\
        stub := differential.parts.StubShaft()\n", &["yoke.body", "stub.body"]);
}

/// **A bearing and the plain hardware are built exactly**, their edges broken.
#[test]
fn a_bearing_and_the_hardware_are_exact() {
    every_one_is_exact("unit mm\nuse std\nuse differential.parts\nuse differential.tapered\n\
        spacer := differential.parts.Spacer()\ndish := differential.parts.DishWasher()\n\
        pin := differential.parts.CrossPin()\n\
        web := differential.parts.RingWeb()\ntaps := differential.parts.RingTaps()\n\
        bolt := differential.parts.Bolt({d: 10mm, af: 15mm, head: 6mm}, L: 20mm)\n\
        drain := differential.parts.DrainPlug(L: 11mm)\n\
        head := differential.tapered.Tapered(differential.tapered.m802048)\n",
        &["spacer.body", "dish.body", "pin.body", "web.body", "taps.body", "bolt.body",
          "drain.body", "drain.magnet",
          "head.cup", "head.cone", "head.cage", "head.rollers"]);
}

/// **The differential's case is built exactly**, its windows' edges and its holes' mouths broken.
#[test]
fn the_case_is_exact() {
    every_one_is_exact("unit mm\nuse std\nuse differential.case\n\
        carrier := differential.case.Case()\n", &["carrier.body"]);
}

/// **A side bearing's cap and the cover are built exactly**, the cover's joint and its filler's
/// boss blended into its drum.
#[test]
fn the_cap_and_the_cover_are_exact() {
    every_one_is_exact("unit mm\nuse std\nuse differential.housing\n\
        cap := differential.housing.Cap(s: 1)\n\
        plate := differential.housing.Cover()\n", &["cap.body", "plate.body"]);
}

/// **The housing is built exactly**: its hubs, nose, ribs, bosses, mounts and joint blended into the
/// drum, the saddles into its inside, its oil passages cored, and every bore cut through the
/// blends.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, half a minute: blends over blends")]
fn the_housing_is_exact() {
    every_one_is_exact("unit mm\nuse std\nuse differential.housing\n\
        housed := differential.housing.Housing()\n", &["housed.body"]);
}

/// **The housing's casting and its loose cores are built exactly**: what the foundry is given,
/// drafted, its machined faces left proud.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 20 s: the housing's blends and its core")]
fn the_casting_is_exact() {
    every_one_is_exact(&document("casting.sv"), &["rough", "gallery_core", "sump_core"]);
}

/// **The whole stands where its numbers put it**: every part placed, nothing left free.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, half a minute: 244 instances placed")]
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

/// **What is drawn up bears on what it is drawn up to**: the pinion's nut, both its bearings, the
/// case's, the ring gear, the shims, the caps and the bolts' heads.  No clearance says this.  The nut
/// was drawn 3 mm off the flange it clamps, in the flange's recess, and each side bearing bore on a
/// shoulder of 50 to 100 mm², and every clearance held.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: 24 seats of whole castings")]
fn what_is_drawn_up_bears_on_its_seat() {
    every_seat_bears(&document("differential.sv"), 24, 75.0);
}

/// **A spider and a side gear roll through a pitch at their ratio, never closing their backlash.**
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: two generated gears at 37 poses")]
fn the_differential_gears_roll_clear() {
    every_claim_holds(&document("mesh.sv"), 1);
}

/// The assembly's final drive with its members' addenda `pinion` and `ring` (normal modules), its
/// pinion cut exactly: one lump, its volume (mm³).
fn pinion_cut(pinion: f64, ring: f64) -> f64 {
    let e = read(&format!("unit mm\nuse std\nuse differential.final_drive (FinalDrive)\n\
        set := {{pinion_teeth: 11, ring_teeth: 41, module: 4.72mm, offset: 38mm, spiral: 32deg,\n  \
        pressure: 20deg, pressure_shift: 5deg, cutter_radius: 95.25mm, face: 30mm, backlash: 0.15mm,\n  \
        pinion_addendum: {pinion:?}, ring_addendum: {ring:?}, clearance: 0.25, edge: 0.6mm}}\n\
        pair := FinalDrive(set)\n"));
    assert!(e.diags.is_empty(), "{:#?}", e.diags);
    let body = fixtures::solid(&e, "pair.pinion_cut.body");
    let (exact, said) = crate::common::saying(|say| gcs_core::brep::export::exact(&e.sketch, body, None, None, say));
    let exact = exact.unwrap_or_else(|r| panic!("{pinion}/{ring}: {r}\n{said}"));
    exact.solid.check(1e-6).unwrap();
    gcs_core::brep::props::volume(&exact.solid)
}

/// **The pinion is cut exactly whatever share of the depth each member has** (#1864).  A car's pinion
/// has the longer addendum, and at a 30 mm face and 38 mm of offset every ring gear shorter than
/// 0.95 of a module was refused: the cut's sheet all but folds beside the flank's root, and a dozen
/// contacts there were given their feet on the wrong side of the fold and called a second patch.
/// A longer addendum on the ring gear's part is a deeper cut and less of the pinion left.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: a generated pinion cut four times")]
fn the_pinion_is_cut_exactly_at_unequal_addenda() {
    let shorter = [pinion_cut(1.0, 0.8), pinion_cut(1.0, 0.9)];
    let sharing = [pinion_cut(1.2, 0.8), pinion_cut(1.1, 0.9)];
    for v in [shorter, sharing] { assert!(v[0] > v[1], "{v:?}"); }
}

/// **And where its teeth are cut to a point** (#1864): at 1.3 modules the tooth spaces either side of
/// a tooth cross above its toe, and what both remove is a cell of its own.  Over a ring gear of a
/// whole module, the deeper cut, each space's sheet folds more nearly still, and the eleven of them
/// were measured unlike.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: a generated pinion cut twice, whole")]
fn the_pinion_is_cut_exactly_where_its_tooth_spaces_cross() {
    let [shorter, whole] = [pinion_cut(1.3, 0.7), pinion_cut(1.3, 1.0)];
    assert!(shorter > whole, "{shorter} {whole}");
}
