//! **3DBenchy written in Solvent** (`rust/examples/benchy`: its hull, its cabin and its fittings, and
//! `benchy.sv`, which puts them together), built exactly stage by stage and held to brep-bench's
//! reference (`integration/benchy`): the boat's volume there is 15550.999869574227 to 2e-5, and each
//! stage's is what the reference's own construction makes of it, read off the kernel at that stage.
//! A stage is a solid of the document, so a wrong one is found where it is wrong and not in the
//! boat's total.  And **its numbers are its own**: each written otherwise, alone, the boat is drawn
//! and built again, what it is a number of changed and what it is not left as it was.

use crate::common::solid_named;

/// The part of the volume a stage may stand off the reference's: brep-bench's for the whole boat.
const AGREES: f64 = 2e-5;

/// A module of the example, as it is written.
fn module(name: &str) -> Option<String> {
    let at = format!("{}/../examples/benchy/{name}.sv", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(at).ok()
}

/// A document of the boat's modules solved, each `(module, name, value)` of `edits` a number of that
/// module's written otherwise: the one line `name := …`, and no other.
fn drawn(doc: &str, edits: &[(&str, &str, &str)]) -> (gcs_core::program::Elaborated, gcs_core::model::Sketch) {
    let read = |name: &str| module(name).map(|mut text| {
        for (_, number, value) in edits.iter().filter(|(of, ..)| *of == name) {
            let head = format!("\n{number} := ");
            let at = text.find(&head).unwrap_or_else(|| panic!("`{name}` states no `{number}`")) + head.len();
            assert!(!text[at..].contains(&head), "`{name}` states `{number}` twice");
            let end = at + text[at..].find([' ', '\n']).unwrap();
            text.replace_range(at..end, value);
        }
        text
    });
    let doc = if doc == "benchy" { read(doc).unwrap() } else { doc.to_string() };
    let (p, linked) = crate::common::linked::linked_with(&doc, &read);
    assert!(linked.is_empty(), "{linked:?}");
    let e = gcs_core::program::elaborate(&p);
    assert!(e.ok(), "{edits:?}: {:?}", e.diags);
    let sk = crate::common::solved(&e);
    (e, sk)
}

/// The solid `name` of a document solved, built exactly and checked.
fn solid(e: &gcs_core::program::Elaborated, sk: &gcs_core::model::Sketch, name: &str,
         said: &dyn std::fmt::Debug) -> std::rc::Rc<gcs_core::solid::Exact> {
    // under `SOLVENT_SWEEP_DUMP=<dir>`, each Boolean refused on the way written there, to be made
    // again alone (`cad-kernel`'s example `boolean_replay`)
    let context = gcs_core::brep::Context::from_vars(|k| std::env::var_os(k));
    let s = gcs_core::brep::swept::dump::refusals(context).run(|| sk.exact_solid(solid_named(e, name)))
        .unwrap_or_else(|x| panic!("{said:?}: `{name}` is refused: {x}"));
    s.brep.check(1e-6).unwrap_or_else(|x| panic!("{said:?}: `{name}` does not hold: {x}"));
    s
}

/// The volume of a built solid in mm³, and where its middle is.
fn measured(s: &gcs_core::solid::Exact) -> (f64, [f64; 3]) {
    let m = gcs_core::brep::props::moments(&s.brep, [0.0; 3], 1.0, [true; 10]);
    (m[0] / s.mm.powi(3), std::array::from_fn(|k| m[k + 1] / m[0] / s.mm + s.origin[k]))
}

/// **The outer wall's band, its rims rounded**: the side view's section within the plan's outline,
/// the bow's support and each side's carrier, its top and bottom rims rounded to 0.2 where each of
/// those four walls meets the section — four statements, thirty-five regions, their canals crossing
/// at the corners where the plan, a carrier and the bow's wall follow one another round the hull.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about three minutes: the band's rims, a region at a time")]
fn the_bands_rounded_rims_are_the_references() {
    let (e, sk) = drawn(HULL, &[]);
    let got = measured(&solid(&e, &sk, "vessel.gunwale", &"as written")).0;
    let want = 2726.185810693;
    assert!((got / want - 1.0).abs() <= AGREES, "the gunwale is {got}, the reference's {want}");
}

/// **The gunwale's rim is rounded as the field reads it, all the way aft** (#1907): its long side
/// bounds every face of the plan's outline, and past the rim at the quarter a point is read by the
/// outline's face beside it. It was read by one 24 mm past its rim, at the bow, which held it outside:
/// the field had nothing of the round there, 7 of 800 probes, and the gunwale was refused, its other
/// rounds left out of the boat or not by where the probes fell, so by the order of its statements.
#[test]
fn the_gunwales_rim_is_read_by_the_outline_beside_it() {
    let hull = module("hull").unwrap();
    // the hull up to its gunwale, the plan's rim alone rounded
    let end = hull.find("\n  // the well: ").expect("the well comes after the gunwale");
    let given = "(form: group, body: solid, port_hawse: group, starboard_hawse: group, open: solid)";
    assert!(hull.contains(given), "what the whole hull gives");
    let hull = hull[..end].replace(given, "(form: group)").replace("  gunwale.prow round(r: rail_round) gunwale.side\n", "") + "\n}\n";
    let read = |name: &str| if name == "hull" { Some(hull.clone()) } else { module(name) };
    let (p, linked) = crate::common::linked::linked_with(HULL, &read);
    assert!(linked.is_empty(), "{linked:?}");
    let mut e = gcs_core::program::elaborate(&p);
    assert!(e.ok(), "{:?}", e.diags);
    let sk = crate::common::solved(&e);
    solid(&e, &sk, "vessel.gunwale", &"the plan's rim");
    e.sketch = sk;
    let read = crate::common::rounds::field_is_the_kernels(&e, "vessel.gunwale", [-29.0, -11.6, 10.3],
                                                           [-24.0, -9.5, 11.1], 0.04, 1500);
    assert!(read > 500, "{read} points read");
}

/// **A band with two of its four rims rounded is exported** (#948): the boat's as it was drawn in one
/// piece (`fixtures/benchy_band.sv`), the plan's rim and the bow's rounded, the carriers' left sharp.
/// Where the two rounds meet on the band's side they are tangent to each other, so their crossing's
/// end stands 1e-5 off the vertex there, as its edge's tolerance says; moved to where it is written,
/// the solid holds that gap still, and was refused for reading it 9e-16 more.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about 40 s: two of the band's rims")]
fn the_band_with_two_of_its_rims_rounded_is_exported() {
    let (mut e, sk) = drawn(include_str!("fixtures/benchy_band.sv"), &[]);
    e.sketch = sk;
    let volume = gcs_core::brep::props::volume(&crate::common::rounds::exported(&e, "band"));
    // (the carriers' rims, 0.012 mm³ more taken, are the reference's 2726.185810693)
    assert!((volume - 2726.19799).abs() <= 1e-4, "{volume}");
}

/// **The well's rounds and the gunwale's rims**: the well's floor rounded to 1 against its walls, its
/// transom and its ramp, then its stem and the corners of its transom to 0.6, on down between those
/// rounds to a point on the floor, and the well so rounded cut from the hull and the gunwale; then
/// the outer rim where the hull comes up under the gunwale, one crease round the boat, and the inner
/// rim, one crease round the well over its walls and the transom.  The reference's is the hull with
/// its hawse pipes bored.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about a minute: every rim of the gunwale")]
fn the_gunwales_rims_are_the_references() {
    let bored = format!("{HULL}use std.solids (cut)\nbored := solid(vessel.body)\n\
        repeat s in [vessel.port_hawse.pipe.mouth, vessel.starboard_hawse.pipe.mouth] {{ s cut bored }}\n");
    let (e, sk) = drawn(&bored, &[]);
    let got = measured(&solid(&e, &sk, "bored", &"as written")).0;
    let want = 11188.737527589;
    assert!((got / want - 1.0).abs() <= AGREES, "the hull is {got}, the reference's {want}");
}

/// **The rod holder's foot**: once the house and the fittings stand on the deck, the crease round it
/// filled by a round of 0.2, round the holder over the deck and up the transom's round it leans
/// into: as much as the boat drawn in one piece filled there.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about two minutes: every round but the cuts")]
fn the_rod_holders_foot_is_filled() {
    let (e, sk) = drawn("benchy", &[]);
    let [before, after] = ["fitted", "footed"].map(|n| measured(&solid(&e, &sk, n, &"as written")).0);
    assert!((after - before - 0.1701).abs() < 1e-3, "the foot is {}", after - before);
}

/// **The chimney alone is built out of the whole boat's drawing** (#63), as `--solid
/// house.chimney.body --step` asks for it: its cap's lower rim is an arc the solve of the boat leaves
/// 6.8e-9 mm off its radius, more than the kernel closes a corner of so small a part to.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, a few minutes: the whole boat drawn and solved")]
fn the_chimney_is_built_alone_out_of_the_boat() {
    let (e, sk) = drawn("benchy", &[]);
    let s = solid(&e, &sk, "house.chimney.body", &"as written");
    assert_eq!(s.brep.faces().len(), 7);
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
    let (e, sk) = drawn("benchy", &[]);
    let s = solid(&e, &sk, "boat", &"as written");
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

/// One number of a part written otherwise: the module it is in, its name, its new value, the solids
/// it is a number of, and those it is none of.
type Edit<'a> = (&'a str, &'a str, &'a str, &'a [&'a str], &'a [&'a str]);

/// **Each edit alone is drawn and built**: every solid it is a number of becomes another, and every
/// one it is not stands where it stood, as large as it was.
fn each_alone(doc: &str, edits: &[Edit]) {
    let mut names: Vec<&str> = edits.iter().flat_map(|e| e.3.iter().chain(e.4)).copied().collect();
    names.sort_unstable();
    names.dedup();
    let (e, sk) = drawn(doc, &[]);
    let was: std::collections::BTreeMap<&str, (f64, [f64; 3])> =
        names.iter().map(|&n| (n, measured(&solid(&e, &sk, n, &"as written")))).collect();
    for &(of, number, value, changed, still) in edits {
        let said = (of, number, value);
        let (e, sk) = drawn(doc, &[said]);
        let apart = |name: &str| {
            let ((v, c), (w, d)) = (measured(&solid(&e, &sk, name, &said)), was[name]);
            ((v - w) / w).abs().max((0..3).map(|k| (c[k] - d[k]).abs()).fold(0.0, f64::max))
        };
        for name in changed {
            assert!(apart(name) > 1e-6, "{said:?} left `{name}` as it was");
        }
        for name in still {
            assert!(apart(name) < 1e-9, "{said:?} moved `{name}` by {}", apart(name));
        }
    }
}

/// **A fitting is its own numbers'**: the box longer, its corners rounder or its knuckle higher, the
/// rod's holder wider, each a line of `fittings.sv` and nothing of the other's.
#[test]
fn a_fittings_numbers_are_its_own() {
    let doc = "unit mm\nuse std\nuse fittings\nbox := fittings.CargoBox()\nrod := fittings.RodHolder()\n";
    each_alone(doc, &[
        ("fittings", "box_length", "14mm", &["box.body", "box.open"], &["rod.body", "rod.open"]),
        ("fittings", "box_corner", "2mm", &["box.body"], &["box.open", "rod.body"]),
        ("fittings", "knuckle", "4mm", &["box.body"], &["box.open", "rod.body"]),
        ("fittings", "box_wall", "1.2mm", &["box.open"], &["box.body", "rod.body"]),
        ("fittings", "rod_r", "2.5mm", &["rod.body"], &["rod.open", "box.body"]),
    ]);
}

const CABIN: &str = "unit mm\nuse std\nuse cabin\nhouse := cabin.Cabin()\n";

/// **The roof's lower rim, beside the round under its eaves**: the underside runs 0.25 in from the
/// edge to that round, and the ball of 0.4 touches the round past it, the walls under it leaning. One
/// roll of the ball round the whole roof is refused by the arrangement there, and each side and
/// corner rolled along itself is the rim: refused with the first alone tried, so the cabin was not
/// built. Its volume the reference's stage, and one face a run of the rim besides what it rounds.
#[test]
fn the_cabins_roof_is_rounded_beside_its_eaves() {
    let (e, sk) = drawn(CABIN, &[]);
    let roof = solid(&e, &sk, "house.roofed", &"as written");
    let (got, want) = (measured(&roof).0, 9930.091806);
    assert!((got - want).abs() <= 1e-5, "the roofed walls are {got}, not {want}");
    assert_eq!(roof.brep.faces().len(), 35);
}

/// **The cabin's shell**: its plot longer, its walls thicker or higher, its roof steeper, thicker
/// or further out.  The roof goes on standing on the walls, the doors and windows in them, the
/// chimney on the roof and the wheel on the console, and what a number is not of is not touched:
/// thicker walls are thicker inwards, and a longer cabin's chimney stays where it was.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about two minutes: the cabin drawn and built seven times")]
fn a_wall_of_the_cabin_is_moved_by_one_number() {
    each_alone(CABIN, &[
        ("cabin", "wall", "2.6mm", &["house.open"], &["house.body", "house.inside"]),
        ("cabin", "length", "20mm", &["house.body", "house.open", "house.inside"], &["house.chimney.body"]),
        ("cabin", "height", "30mm", &["house.body", "house.open", "house.chimney.body"], &["house.inside"]),
        ("cabin", "pitch", "3deg", &["house.body", "house.open"], &["house.inside"]),
        ("cabin", "roof", "4mm", &["house.body", "house.chimney.body"], &["house.inside"]),
        ("cabin", "overhang", "1.6mm", &["house.body"], &["house.open", "house.chimney.body", "house.inside"]),
    ]);
}

/// **What stands on the cabin's walls and its roof, and its rounds**: each of its own numbers.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about two minutes: the cabin drawn and built eight times")]
fn a_fitting_of_the_cabin_is_moved_by_one_number() {
    each_alone(CABIN, &[
        ("cabin", "corner", "1mm", &["house.body"], &["house.open", "house.inside"]),
        ("cabin", "under_eaves", "0.5mm", &["house.body"], &["house.open", "house.inside"]),
        ("cabin", "chimney_height", "14mm", &["house.body", "house.open"], &["house.roofed", "house.inside"]),
        ("cabin", "chimney_at", "5mm", &["house.body", "house.open"], &["house.roofed", "house.inside"]),
        ("cabin", "door_r", "4mm", &["house.body", "house.open"], &["house.roofed", "house.inside"]),
        ("cabin", "wheel_r", "4mm", &["house.inside"], &["house.body", "house.open"]),
        ("cabin", "console", "6mm", &["house.open", "house.inside"], &["house.body"]),
    ]);
}

const HULL: &str = "unit mm\nuse std\nuse hull\nvessel := hull.Hull()\n";

/// **The hull widened and its shell thickened**: the well, the gunwale and the hawse pipes go with
/// the flanks they are measured from; a thicker shell is thicker inwards.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about four minutes: the hull drawn and built three times")]
fn the_hull_is_widened_by_one_number() {
    each_alone(HULL, &[
        ("hull", "beam", "1.04", &["vessel.body", "vessel.basin", "vessel.gunwale", "vessel.open"], &[]),
        ("hull", "shell", "2.4mm", &["vessel.body", "vessel.basin"], &["vessel.gunwale", "vessel.open"]),
    ]);
}

/// **The deck raised**, and the sheer with it, over the same keel.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about four minutes: the hull drawn and built three times")]
fn the_deck_is_raised_by_one_number() {
    each_alone(HULL, &[
        ("hull", "deck", "9mm", &["vessel.body", "vessel.basin", "vessel.gunwale"], &["vessel.form.body", "vessel.open"]),
        ("hull", "rail", "2mm", &["vessel.body", "vessel.gunwale"], &["vessel.basin", "vessel.open"]),
    ]);
}

/// **The gunwale raised over the floor at its lowest, and over the foredeck.**
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about five minutes: the hull drawn and built three times")]
fn the_sheer_is_raised_by_one_number() {
    each_alone(HULL, &[
        ("hull", "waist_rail", "2.5mm", &["vessel.body", "vessel.gunwale"], &["vessel.basin"]),
        ("hull", "bow_rail", "7mm", &["vessel.body", "vessel.gunwale"], &["vessel.basin"]),
    ]);
}

/// **The hull's rounds made larger or smaller, and its hawse pipes bored wider.**  The rims' two
/// rounds fill the ledge under the gunwale, so theirs is made smaller.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about five minutes: the hull drawn and built four times")]
fn a_round_of_the_hull_is_changed_by_one_number() {
    each_alone(HULL, &[
        ("hull", "well_foot", "1.3mm", &["vessel.body", "vessel.basin"], &["vessel.gunwale", "vessel.open"]),
        ("hull", "rail_round", "0.17mm", &["vessel.body", "vessel.gunwale"], &["vessel.basin", "vessel.open"]),
        ("hull", "hawse_r", "1.6mm", &["vessel.open"], &["vessel.body"]),
    ]);
}

/// **What stands on the deck goes with it**: the cabin's place along it moved two forward and the
/// deck raised half a millimetre, each one line, and the whole boat built.  The cabin and the
/// cargo box against its back wall are the ones they were, stood there; the rod's holder leans with
/// the transom where it stands, so a deck raised turns it, and is built with the boat.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about ten minutes: the whole boat three times")]
fn what_stands_on_the_deck_goes_with_it() {
    let parts = ["house.body", "house.inside", "box.body"];
    let read = |edit: &[(&str, &str, &str)]| {
        let (e, sk) = drawn("benchy", edit);
        let of = parts.map(|n| measured(&solid(&e, &sk, n, &edit)));
        if !edit.is_empty() {
            solid(&e, &sk, "boat", &edit);
        }
        of
    };
    let was = read(&[]);
    for (edit, by) in [(("benchy", "cabin_at", "-5mm"), [2.0, 0.0, 0.0]),
                       (("hull", "deck", "9mm"), [0.0, 0.0, 0.5])] {
        let now = read(&[edit]);
        for (k, name) in parts.iter().enumerate() {
            assert!((now[k].0 / was[k].0 - 1.0).abs() < 1e-9, "{edit:?}: `{name}` is {:?}", now[k]);
            for (a, (now, was)) in now[k].1.iter().zip(was[k].1).enumerate() {
                assert!((now - was - by[a]).abs() < 1e-8, "{edit:?}: `{name}` moved {}", now - was);
            }
        }
    }
}

/// How far a solid's volume (of itself) and its middle move, its document's free numbers each
/// changed by `by` of itself at most and the solid built afresh each time.
fn shaken(doc: &str, name: &str, by: f64, times: u32) -> f64 {
    let (e, sk) = drawn(doc, &[]);
    let built = |seed: u32| {
        let mut sk = sk.clone();
        let mut rng = gcs_core::rng::Rng::new(seed);
        for p in sk.params.iter_mut().filter(|p| !p.fixed && seed > 0) {
            p.value *= 1.0 + by * (rng.uniform(-1.0, 1.0));
        }
        // (the memo calls numbers this near the same, and would hand back the first body)
        sk.caches = Default::default();
        measured(&solid(&e, &sk, name, &seed))
    };
    let (v, c) = built(0);
    (1..=times).map(built).map(|(w, d)| {
        ((v - w) / w).abs().max((0..3).map(|k| (c[k] - d[k]).abs()).fold(0.0, f64::max))
    }).fold(0.0, f64::max)
}

/// **A solid moves no further than what it is drawn from**: the boat's form, and the form drawn in
/// by its shell, each free number of the document changed by two parts in 10¹⁵.  (An edge two
/// offset sheets meet in was fitted through points taken from wherever its march began, so it was
/// another curve within the tolerance each time, and the body 5.6e-9 another.)
#[test]
fn a_solid_moves_no_further_than_its_numbers() {
    let doc = "unit mm\nuse std\nuse std.rounds\nuse hull\nform := hull.Form()\n\
        inner := std.rounds.Grown(form.body, d: -2mm)\n";
    for name in ["form.body", "inner.body"] {
        let moved = shaken(doc, name, 2e-15, 3);
        assert!(moved < 1e-9, "`{name}` moved by {moved:.1e}");
    }
}
