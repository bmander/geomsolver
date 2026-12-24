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
    let s = built(name);
    gcs_core::brep::props::volume(&s.brep) / s.mm.powi(3)
}

/// The solid `name` of the document, built exactly and checked.
fn built(name: &str) -> std::rc::Rc<gcs_core::solid::Exact> {
    let doc = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../examples/benchy/benchy.sv")).unwrap();
    let (e, sk) = lettered(&doc);
    // under `SOLVENT_SWEEP_DUMP=<dir>`, each Boolean refused on the way written there, to be made
    // again alone (`cad-kernel`'s example `boolean_replay`)
    let context = gcs_core::brep::Context::from_vars(|k| std::env::var_os(k));
    let s = gcs_core::brep::swept::dump::refusals(context).run(|| sk.exact_solid(solid_named(&e, name)))
        .unwrap_or_else(|e| panic!("`{name}` is refused: {e}"));
    s.brep.check(1e-6).unwrap_or_else(|e| panic!("`{name}` does not hold: {e}"));
    s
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

/// **The band with two of its four rims rounded is exported** (#948): the plan's and the bow's, the
/// carriers' left sharp.  Where the two rounds meet on the band's side they are tangent to each other,
/// so their crossing's end stands 1e-5 off the vertex there, as its edge's tolerance says; moved to
/// where it is written, the solid holds that gap still, and was refused for reading it 9e-16 more.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about 40 s: two of the band's rims")]
fn the_band_with_two_of_its_rims_rounded_is_exported() {
    let doc = include_str!("../../examples/benchy/benchy.sv");
    let last = "band.support.bow_support round(r: 0.2mm) band.side_prism\n";
    let (band, _) = doc.split_once(last).expect("the band's last rim");
    let two: String = band.split_inclusive('\n').filter(|l| !l.starts_with("band.carrier_")).chain([last]).collect();
    assert_eq!(two.matches("round(r: 0.2mm) band.side_prism").count(), 2);
    let (mut e, sk) = lettered(&two);
    e.sketch = sk;
    let volume = gcs_core::brep::props::volume(&crate::common::rounds::exported(&e, "band"));
    // (the carriers' rims, 0.012 mm³ more taken, are the reference's 2726.185810693)
    assert!((volume - 2726.19799).abs() <= 1e-4, "{volume}");
}

/// **The well's rounds and the gunwale's rims**: the well's rims and its transom's foot rounded to 1
/// with the hawse pipes' bores open in it, then its bow and its transom's sides to 0.6, on down
/// between those rounds to a point on the floor, and the well so rounded cut from the hull and the
/// band; then the outer rim where the hull comes up under the band, one crease round the boat, and
/// the inner rim, one crease round the well over its walls and the transom.  (The reference rounds
/// its well's bow after the well is cut, so no stage before this one is the reference's.)
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about four minutes: every rim of the gunwale")]
fn the_gunwales_rims_are_the_references() {
    held("gunwaled", 11188.737527589);
}

/// **The rod holder's foot**: once the house and the fittings stand on the deck, the crease round it.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about five minutes: every round but the cuts")]
fn the_rod_holders_foot_is_the_references() {
    held("footed", 22148.675824672);
}

/// **The whole boat is brep-bench's** (`integration/benchy`), every part of it on, every opening and
/// letter cut and every edge rounded: its volume, its area, its centroid (against the radius of
/// gyration) and its inertia about it (against the largest term), each within the case's 2e-5.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about six minutes: every round and the whole boat")]
fn the_whole_boat_is_the_references() {
    use gcs_core::brep::props::{area, moments};
    const VOLUME: f64 = 15550.999869574227;
    const AREA: f64 = 9432.403647291821;
    const CENTROID: [f64; 3] = [1.3799708802954305, -0.0005574275340702653, 13.523699983833676];
    const INERTIA: [[f64; 3]; 3] = [[2584031.6565697175, 74.95663379742419, -620367.5396081291],
        [74.95663379742419, 4730170.961831303, -122.42253597895335],
        [-620367.5396081291, -122.42253597895335, 3412891.862734881]];
    let s = built("boat");
    let (b, mm) = (&s.brep, s.mm);
    let a = b.faces().iter().map(|f| area(b, f)).sum::<f64>() / mm.powi(2);
    // the moments about the reference's centroid, moved to the boat's own
    let c = std::array::from_fn(|k| (CENTROID[k] - s.origin[k]) * mm);
    let m = moments(b, c, mm, [true; 10]);
    let off: [f64; 3] = std::array::from_fn(|k| m[k + 1] / m[0]);
    let second = |i: usize, j: usize| m[[[4, 7, 8], [7, 5, 9], [8, 9, 6]][i][j]] - m[0] * off[i] * off[j];
    let volume = m[0] / mm.powi(3);
    let inertia = |i: usize, j: usize| {
        let trace = if i == j { (0..3).map(|k| second(k, k)).sum() } else { 0.0 };
        (trace - second(i, j)) / mm.powi(3)
    };
    let gyration = ((0..3).map(|k| INERTIA[k][k]).sum::<f64>() / 2.0 / VOLUME).sqrt();
    let stray = off.iter().map(|x| x * x).sum::<f64>().sqrt() / gyration;
    let turned = (0..9).map(|n| (inertia(n / 3, n % 3) - INERTIA[n / 3][n % 3]).abs())
        .fold(0.0, f64::max) / INERTIA[1][1];
    let short = [("volume", (volume / VOLUME - 1.0).abs()), ("area", (a / AREA - 1.0).abs()),
                 ("centroid", stray), ("inertia", turned)];
    assert!(short.iter().all(|(_, off)| *off <= AGREES), "off the reference: {short:?}");
}
