//! **`std.sheet`'s beads and gussets** (#1581): ribs pressed into sheet, which keeps its thickness.
//! `rust/examples/sheet/bead.sv` and `gusset.sv` and their variants held to closed forms worked
//! here, and what each refuses to pass, said in its own numbers: a rib with no flat, one that runs
//! off the sheet, one the bend's round is deeper than, a crest its rounds cannot reach.

use crate::common::{built, read, text::solved};
use gcs_core::brep::props;
use gcs_core::program::Elaborated;
use std::f64::consts::PI;

const BEAD: &str = include_str!("../../examples/sheet/bead.sv");
const GUSSET: &str = include_str!("../../examples/sheet/gusset.sv");
const T: f64 = 2.0;
/// The plate both are cut from, 60 by 40.
const PLATE: f64 = 60.0 * 40.0 * T;

/// `src` with each `was` in it made `now`.
#[track_caller]
fn with(src: &str, changes: &[(&str, &str)]) -> String {
    changes.iter().fold(src.to_string(), |s, (was, now)| {
        assert!(s.contains(was), "{was}");
        s.replace(was, now)
    })
}

/// Everything `e` claims that does not hold, as the report says it.
fn refuted(e: &Elaborated) -> Vec<String> {
    let numbers = e.value_claims.iter().filter(|c| !c.holds)
        .map(|c| gcs_core::report::value_claim_text(e.sketch.units, c));
    let volumes = gcs_core::report::measure_answers(&e.sketch, &e.measures).into_iter()
        .map(|a| a.text).filter(|l| !l.ends_with("kept"));
    let apart = gcs_core::diagnose::judge_solids(&e.sketch).into_iter()
        .filter(|v| v.holds() != Some(true)).map(|v| v.text().to_string());
    numbers.chain(volumes).chain(apart).collect()
}

/// The volume of `name`, built by the export, in a drawing whose every claim holds.
#[track_caller]
fn volume(src: &str, name: &str) -> f64 {
    let e = solved(src);
    let bad = refuted(&e);
    assert!(bad.is_empty(), "{bad:?}");
    props::volume(&built(&e, name).0.solid)
}

/// What a bead adds to its sheet: `long` between its ends' centres, its section two arcs tangent.
fn bead(long: f64, depth: f64, punch: f64, die: f64) -> f64 {
    let c = punch + die + T;
    let a = (1.0 - depth / c).acos();
    let w = c * a.sin();
    let cubes = (punch + T).powi(3) - punch.powi(3) - (die + T).powi(3) + die.powi(3);
    2.0 * T * long * c * (a - a.sin()) - PI * w * w * T
        + 2.0 * PI * ((1.0 - a.cos()) * cubes / 3.0
                      + w * a * ((die + T).powi(2) - die * die) / 2.0)
}

/// A bead holds its closed form, pressed either way, shallow and to the most its rounds allow, and
/// with `bent: 0` the plate is as it was.
#[test]
fn a_bead_holds_its_closed_form() {
    for (depth, punch, die) in [(2.0, 2.0, 2.0), (1.0, 3.0, 0.5), (6.0, 2.0, 2.0)] {
        let src = with(BEAD, &[("depth: 2mm", &format!("depth: {depth}mm")),
                               ("punch: 2mm", &format!("punch: {punch}mm")),
                               ("die: 2mm", &format!("die: {die}mm"))]);
        let want = PLATE + bead(34.0, depth, punch, die);
        for name in ["up.body", "under.body"] {
            let got = volume(&src, name);
            assert!((got - want).abs() <= 1e-7 * want, "{depth} {punch} {die} {name}: {got} {want}");
        }
    }
    let flat = volume(&with(BEAD, &[("of: steel)", "of: steel, bent: 0)")]), "up.body");
    assert!((flat - PLATE).abs() <= 1e-9 * PLATE, "{flat}");
}

/// A bead whose foot runs off the plate, one across a hole, one higher than its rounds can stand
/// and one with no round at its foot are each refuted, naming what is wrong.
#[test]
fn a_bead_that_cannot_be_pressed_is_refuted() {
    let off = solved(&with(BEAD, &[("(15mm, 8mm)", "(26mm, 8mm)")]));
    assert!(refuted(&off).iter().any(|l| l.contains("missing_too: 2.54")), "{:?}", refuted(&off));
    let holed = solved(&with(BEAD, &[
        ("  rib := line(a, b)\n", "  rib := line(a, b)\n  m := point hint((0, 0))\n  \
                                   m midpoint rib\n  hole := circle(center: m)\n  radius(1mm) hole\n"),
        ("face(outline)", "face(outline, holes: hole)")]));
    let gone = refuted(&holed);
    assert!(gone.iter().filter(|l| l.contains("missing")).count() == 4, "{gone:?}");
    for (was, now, said) in [("depth: 2mm", "depth: 6.5mm", "up.depth = 6.5 mm"),
                             ("depth: 2mm", "depth: 0mm", "up.depth = 0 mm"),
                             ("die: 2mm", "die: 0mm", "up.die = 0 mm")] {
        let bad = refuted(&read(&with(BEAD, &[(was, now)])));
        assert!(bad.iter().any(|l| l.contains(said)), "{now}: {bad:?}");
    }
}

/// The metal between a bend's flanges and a face square to its bisector, `deep` from the corner they
/// meet in, short of the bend's own round `r`: cut across at each distance `u` from the corner, as
/// long there as the flanges are apart, or as the round is past them, and as broad as a section
/// `wide` at the face, its sides leaning out by `lean`, their edges there rounded by `edge`.
fn between(deep: f64, wide: f64, edge: f64, lean: f64, half: f64, r: f64) -> f64 {
    let middle = r / half.sin(); // the round's own, from the corner
    let clear = middle - r * half.sin(); // where it leaves the flanges
    let turn = deep - edge; // the edges' rounds, about here
    let steps = 200_000;
    let du = deep / steps as f64;
    (0..steps).map(|i| {
        let u = (i as f64 + 0.5) * du;
        let long = if u >= clear {
            2.0 * u * half.tan()
        } else {
            2.0 * (r * r - (u - middle).powi(2)).max(0.0).sqrt()
        };
        let side = |u: f64| wide / 2.0 + (deep - u) * lean.tan();
        let broad = if u <= turn + edge * lean.sin() {
            side(u)
        } else {
            side(turn) - edge / lean.cos() + (edge * edge - (u - turn).powi(2)).sqrt()
        };
        2.0 * broad * long * du
    }).sum()
}

/// What a gusset with a sharp foot adds to the bend it is pressed across, through `angle` (degrees)
/// to the inside radius `r`: its rib, less what its hole takes, the punch's faces `T` behind it.
fn gusset(deep: f64, wide: f64, punch: f64, lean: f64, angle: f64, r: f64) -> f64 {
    let (half, lean) = ((180.0 - angle).to_radians() / 2.0, lean.to_radians());
    let rib = between(deep, wide, punch + T, lean, half, r);
    // the same rounds' centres, so the same flat, and `T` in square to each side
    let inner = wide + 2.0 * T * lean.tan() - 2.0 * T / lean.cos();
    rib - between(deep - T + T / half.sin(), inner, punch, lean, half, r + T)
}

/// A gusset holds what is worked here as its foot's radius goes to nothing, whichever way and however
/// far its bend turns and whether or not its sides lean, and the foot's own metal goes as its radius
/// squared; with `bent: 0` it adds nothing.
#[test]
fn a_gusset_holds_the_metal_between_its_faces() {
    for (angle, down, r, deep, wide, punch, lean) in [
        (90.0f64, 0, 3.0, 8.0, 8.0, 1.0, 0.0), (90.0, 1, 3.0, 8.0, 8.0, 1.0, 0.0),
        (90.0, 0, 3.0, 8.0, 8.0, 1.0, 15.0), (60.0, 0, 2.0, 6.0, 10.0, 2.0, 0.0),
        (120.0, 1, 2.0, 9.0, 7.0, 1.0, 10.0),
    ] {
        let at = |die: f64| volume(&with(GUSSET, &[
            ("angle: 90deg, r: 3mm, of: steel", &format!("angle: {angle}deg, r: {r}mm, of: steel, down: {down}")),
            ("depth: 8mm, width: 8mm, punch: 1mm, die: 1mm",
             &format!("depth: {deep}mm, width: {wide}mm, punch: {punch}mm, die: {die}mm, side: {lean}deg"))]),
            "rib.body");
        let bend = angle.to_radians() * T * T * 40.0 * (0.5 - 0.44);
        let sharp = PLATE + bend + gusset(deep, wide, punch, lean, angle, r);
        let (least, half, whole) = (at(0.01) - sharp, at(0.5) - sharp, at(1.0) - sharp);
        assert!((0.0..3e-3).contains(&least), "{angle} {down} {lean}: {least}");
        assert!((3.4..4.8).contains(&(whole / half)), "{angle} {down} {lean}: {half} {whole}");
    }
    let bent = volume(&with(GUSSET, &[("                        of: steel)", "of: steel, bent: 0)")]), "rib.body");
    assert!((bent - PLATE - PI / 2.0 * T * T * 40.0 * 0.06).abs() <= 1e-8 * PLATE, "{bent}");
}

/// The roundest foot a gusset claims it can have is built, at any size and turn of its bend.
#[test]
fn a_gusset_as_round_at_its_foot_as_it_claims_is_built() {
    for r in [1.0, 3.0, 5.0] {
        for angle in [60, 90, 120] {
            volume(&with(GUSSET, &[
                ("angle: 90deg, r: 3mm", &format!("angle: {angle}deg, r: {r}mm")),
                ("depth: 8mm, width: 8mm, punch: 1mm, die: 1mm",
                 &format!("depth: 10mm, width: 10mm, punch: 1mm, die: {}mm", 0.8 * r))]), "rib.body");
        }
    }
}

/// What a gusset cannot be is refuted in its own numbers: too narrow to keep a flat between its
/// rounds, too shallow to clear the bend's, with no round at its foot or one the bend is tighter
/// than; and one that runs past the end of a flange, off the side of the sheet by its foot alone, or
/// that is nowhere on the bend.  One too shallow is not pressed at all.
#[test]
fn a_gusset_that_cannot_be_pressed_is_refuted() {
    for (was, now, said) in [("width: 8mm", "width: 6mm", "rib.width = 6 mm"),
                             ("width: 8mm", "width: 5mm", "rib.width = 5 mm"),
                             ("depth: 8mm", "depth: 2mm", "rib.depth = 2 mm"),
                             ("die: 1mm", "die: 0mm", "rib.die = 0 mm"),
                             ("die: 1mm", "die: 3mm", "rib.die = 3 mm"),
                             ("die: 1mm,", "die: 1mm, side: -5deg,", "rib.side = -5 deg")] {
        let e = read(&with(GUSSET, &[(was, now)]));
        let bad: Vec<String> = e.value_claims.iter().filter(|c| !c.holds)
            .map(|c| gcs_core::report::value_claim_text(e.sketch.units, c)).collect();
        assert!(bad.len() == 1 && bad[0].contains(said), "{now}: {bad:?}");
    }
    let shallow = solved(&with(GUSSET, &[("depth: 8mm", "depth: 2mm")]));
    let (as_is, bend) = (built(&shallow, "rib.body").0.solid, built(&shallow, "one.body").0.solid);
    assert!((props::volume(&as_is) - props::volume(&bend)).abs() < 1e-9);

    let along = |y: &str| [("  mid midpoint fold\n", format!("  fix((0mm, {y}mm)) mid\n"))];
    for (y, on) in [("14.9", true), ("15.5", false), ("40", false)] {
        let [(was, now)] = along(y);
        let e = solved(&with(GUSSET, &[(was, &now)]));
        let bad = refuted(&e);
        assert_eq!(bad.is_empty(), on, "{y}: {bad:?}");
        assert!(bad.iter().all(|l| l.contains("off_sheet")), "{y}: {bad:?}");
    }
    let past = refuted(&solved(&with(GUSSET, &[("depth: 8mm", "depth: 40mm")])));
    assert!(past.len() == 1 && past[0].contains("off_sheet"), "{past:?}");
}
