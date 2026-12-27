//! **`std.sheet`** (#1552): a part cut flat from sheet and bent.  The documents of
//! `rust/examples/sheet/` each held to the closed forms their comments give, bent and flat; the
//! outside corner the finished sizes are given from, at bends to 90° and past it; and what a bend
//! refuses to pass — a hole across it, sheet that would be torn, an outer bend made first, a line left
//! where its sheet was, a flange through the part.

use crate::common::{at, built, solid_named, text::solved};
use gcs_core::brep::props;
use gcs_core::program::Elaborated;
use std::f64::consts::PI;

const BRACKET: &str = include_str!("../../examples/sheet/bracket.sv");
const CHASSIS: &str = include_str!("../../examples/sheet/chassis.sv");
const HOOK: &str = include_str!("../../examples/sheet/hook.sv");
const STEP: &str = include_str!("../../examples/sheet/step_and_hem.sv");
const TONGUE: &str = include_str!("../../examples/sheet/tongue.sv");
const WALL_PLATE: &str = include_str!("../../examples/sheet/wall_plate.sv");

/// The K-factor and thickness every document here has.
const K: f64 = 0.44;
const T: f64 = 2.0;

/// What a bend `w` wide through `deg` holds more than the sheet it is bent from.
fn gained(deg: f64, w: f64) -> f64 { deg.to_radians() * T * T * w * (0.5 - K) }

/// The solid `name` holds `want`, built by the export and valid.
#[track_caller]
fn holds(e: &Elaborated, name: &str, want: f64) {
    let v = props::volume(&built(e, name).0.solid);
    assert!((v - want).abs() <= 1e-8 * want, "{name}: {v} against {want}");
}

/// Each clearance the document claims, and whether it holds.
fn judged(e: &Elaborated) -> Vec<(String, Option<bool>)> {
    gcs_core::diagnose::judge_solids(&e.sketch).into_iter().map(|v| (v.text().to_string(), v.holds())).collect()
}

/// What each volume claimed of a bend comes to, as the report says it: what its strip lacks of whole
/// sheet, and what its flange shares with the rest.
fn volumes(e: &Elaborated) -> Vec<String> {
    gcs_core::report::measure_answers(&e.sketch, &e.measures).into_iter().map(|a| a.text)
        .filter(|l| l.contains(" gone") || l.contains(" clash")).collect()
}

/// The claims of `what` (`gone`, `clash`) that are refuted.
fn refuted(e: &Elaborated, what: &str) -> usize {
    volumes(e).iter().filter(|l| l.contains(what) && l.ends_with("refuted")).count()
}

/// The clearances that do not hold.
fn torn(e: &Elaborated) -> usize { judged(e).iter().filter(|v| v.1 == Some(false)).count() }

/// Every claim of `e` holds.
#[track_caller]
fn sound(e: &Elaborated) {
    let (j, s) = (judged(e), volumes(e));
    assert!(!j.is_empty() && j.iter().all(|v| v.1 == Some(true)), "{j:?}");
    assert!(!s.is_empty() && s.iter().all(|l| l.ends_with("kept")), "{s:?}");
}

/// The bracket is sized by its finished 60 and 25 and cut to the length they come to, holds what
/// bending gives, and its flat part has the bends' lines on the layer of what is marked.
#[test]
fn a_bracket_given_by_its_finished_sizes_is_cut_to_length() {
    let e = solved(BRACKET);
    sound(&e);
    let length = 60.0 + 2.0 * 25.0 - 2.0 * (10.0 - PI / 2.0 * (3.0 + K * T));
    for i in ["part", "flat"] {
        let (a, b) = (at(&e, &format!("{i}.p1")), at(&e, &format!("{i}.p2")));
        assert!((b[0] - a[0] - length).abs() < 1e-8, "{i}: {a:?} {b:?}");
    }
    let flat = (length * 40.0 - PI * 16.0) * T;
    holds(&e, "flat.two.body", flat);
    holds(&e, "part.two.body", flat + 2.0 * gained(90.0, 40.0));
    let (lo, hi) = built(&e, "part.two.body").0.solid.bounds();
    for (k, want) in [(0, [-30.0, 30.0]), (1, [-20.0, 20.0]), (2, [-2.0, 23.0])] {
        assert!((lo[k] - want[0]).abs() < 1e-6 && (hi[k] - want[1]).abs() < 1e-6, "{k}: {lo:?} {hi:?}");
    }
    let cut = gcs_core::flat::read(&e.sketch, &[solid_named(&e, "flat.two.body")]).unwrap();
    assert!(cut.refused.is_empty() && cut.unwritten.is_empty(), "{cut:?}");
    let o = &cut.parts[0].outline;
    assert_eq!((o.near.len(), o.far.len(), o.inner.len()), (2, 0, 1));
    // each `25 − 5 + ½·½π 3.88` in from its end
    let mut x: Vec<f64> = o.near.iter().map(|p| p.segs[0].a[0]).collect();
    x.sort_by(f64::total_cmp);
    let inset = 20.0 + PI / 4.0 * (3.0 + K * T);
    assert!((x[0] - inset).abs() < 1e-6 && (x[1] - (length - inset)).abs() < 1e-6, "{x:?}");
}

/// A side flange, an ear and a tab in a window, and their mirror image, are what one half holds
/// twice, from one outline.
#[test]
fn a_half_plate_bent_three_ways_and_its_image_are_the_whole() {
    let e = solved(CHASSIS);
    sound(&e);
    let long = PI / 2.0 * (3.0 + K * T);
    // how far past its outside corner each bend lets the blank run: its two setbacks less its length
    let less = 10.0 - long;
    let (rim, ear, tab) = (50.0 + 20.0 - less, 100.0 + 25.0 - less, 32.0 + 25.0 - less);
    let (side_at, ear_at, tab_at) = (45.0 + long / 2.0, 95.0 + long / 2.0, 27.0 + long / 2.0);
    let (flank, top, slit) = (side_at - 2.0, ear_at - 2.0, tab_at - 2.0);
    let area = rim * 70.0 + flank * (top - 70.0) + 20.0 * (ear - top)
        - (12.0 * 37.0 - 8.0 * (tab - slit));
    holds(&e, "flat.tab.body", area * T);
    let half = area * T + gained(90.0, 70.0 + 20.0 + 8.0);
    holds(&e, "part.tab.body", half);
    holds(&e, "part.body", 2.0 * half);
    let (lo, hi) = built(&e, "part.body").0.solid.bounds();
    assert!((hi[0] - 50.0).abs() < 1e-6 && (lo[0] + 50.0).abs() < 1e-6, "100 across: {lo:?} {hi:?}");
    assert!((hi[1] - 100.0).abs() < 1e-6 && (hi[2] - 23.0).abs() < 1e-6, "{lo:?} {hi:?}");
}

/// A bend on what another bends, up and then down, and a hem folded back on itself.
#[test]
fn a_step_and_a_hem_hold_their_closed_forms() {
    let e = solved(STEP);
    sound(&e);
    let flat = 80.0 * 20.0 * T;
    holds(&e, "stepped.far.body", flat + 2.0 * gained(90.0, 20.0));
    holds(&e, "hemmed.far.body", flat + gained(90.0, 20.0) + gained(180.0, 20.0));
}

/// A tongue between two reliefs, and a tapered one whose bend's ends slant.
#[test]
fn a_tongue_and_a_tapered_one_hold_their_closed_forms() {
    let e = solved(TONGUE);
    sound(&e);
    holds(&e, "tongue.bend.body", (40.0 * 60.0 + 50.0 * 30.0 - 2.0 * 6.0) * T + gained(90.0, 30.0));
    holds(&e, "tapered.bend.body", 60.0 * 34.0 * T + gained(40.0, 34.0));
}

/// **A bend about its own inner edge**, `r: 0mm`: a sharp corner, and at half a turn a hem closed
/// flat on the sheet it is folded from; across the strip square, and aslant.
#[test]
fn a_bend_of_no_radius_is_made() {
    for (deg, down) in [(90.0, 0), (90.0, 1), (180.0, 0), (180.0, 1)] {
        let e = strip(deg, 0.0, down);
        sound(&e);
        holds(&e, "bend.body", 80.0 * 20.0 * T + gained(deg, 20.0));
    }
    let src = TONGUE.replace("angle: 40deg, r: 3mm", "angle: 40deg, r: 0mm");
    assert_ne!(src, TONGUE);
    let e = solved(&src);
    sound(&e);
    holds(&e, "tapered.bend.body", 60.0 * 34.0 * T + gained(40.0, 34.0));
}

/// A strip 20 wide and 80 long from the origin, its one bend's line 40 along.
fn strip(angle: f64, r: f64, down: i32) -> Elaborated {
    solved(&format!("unit mm\nuse std\nuse std.solids\nuse std.place (vertical)\nuse std.shapes\nuse std.sheet\n\
        steel := {{t: 2mm, k: 0.44}}\nin std.top {{\n  m := point\n  fix((40, 10)) m\n  \
        plan := std.shapes.CenteredRectangle(m, w: 80mm, h: 20mm)\n  a := point hint((40, 0))\n  \
        b := point hint((40, 20))\n  a coincident plan.ab\n  b coincident plan.cd\n  \
        m distance(0mm, along: u) a\n  fold := vertical line(a, b)\n}}\n\
        blank := solid(std.solids.Prism(face(plan.loop), from: -2mm, to: 0mm))\n\
        bend := std.sheet.Bend(blank, fold, plan.ab, plan.cd, angle: {angle}deg, r: {r}mm, of: steel, down: {down})\n"))
}

/// **The outside corner is where the finished part has it**: to 90° the outside faces of the web and
/// the flange, run on, meet `near_corner` along from the web's root and `far_corner` back from the
/// flange's end; past it the part's farthest reach is, along the web and back along the flange.
#[test]
fn the_outside_corner_is_the_finished_parts() {
    for (deg, r, down) in [(30.0, 3.0, 0), (60.0, 3.0, 0), (60.0, 3.0, 1), (90.0, 1.0, 0), (120.0, 3.0, 0),
                           (120.0, 3.0, 1), (180.0, 0.5, 0)] {
        let e = strip(deg, r, down);
        let (near, far) = (at(&e, "bend.near_corner")[0], 80.0 - at(&e, "bend.far_corner")[0]);
        let b = built(&e, "bend.body").0.solid;
        let (sin, cos) = f64::to_radians(deg).sin_cos();
        // the web's outside face, and which way the flange runs and its outside faces, `z` as bent up
        let (outside, up) = if down == 1 { (0.0, -1.0) } else { (-T, 1.0) };
        let points: Vec<[f64; 2]> = b.vertices().iter().map(|v| [v.p[0], up * (v.p[2] - outside)]).collect();
        let along = |p: &[f64; 2]| p[0] * cos + p[1] * sin;
        let out = |p: &[f64; 2]| p[0] * sin - p[1] * cos;
        let end = points.iter().map(along).fold(f64::MIN, f64::max);
        if deg <= 90.0 {
            // the flange's outer end corner, back along the flange by `far`, is the corner
            let tip = points.iter().filter(|p| (along(p) - end).abs() < 1e-7).copied()
                .max_by(|p, q| out(p).total_cmp(&out(q))).unwrap();
            let corner = [tip[0] - far * cos, tip[1] - far * sin];
            assert!((corner[0] - near).abs() < 1e-7 && corner[1].abs() < 1e-7, "{deg}: {corner:?} {near}");
        } else {
            let (_, hi) = b.bounds();
            assert!((hi[0] - near).abs() < 1e-6, "{deg}: {} {near}", hi[0]);
            // the bend's arc about its axle, `r + t` back from it along the flange
            let long = deg.to_radians() * (r + K * T);
            let axle = [40.0 - long / 2.0, r + T];
            assert!((end - along(&axle) + r + T - far).abs() < 1e-7, "{deg}: {end} {far}");
        }
    }
}

/// A hole across a bend's line is refuted: the strip is whole sheet, and would have filled it.
#[test]
fn a_hole_through_a_bend_is_refuted() {
    let src = BRACKET.replace("circle(center: std.top.origin)", "circle(center: a_)")
        .replace("    a coincident front\n", "    a_ := point hint((28, 0))\n    a_ coincident right_fold\n    \
                  std.top.origin distance(0mm, along: v) a_\n    a coincident front\n");
    assert_ne!(src, BRACKET);
    assert_eq!(refuted(&solved(&src), " gone"), 2, "one in each instance");
}

/// **A bend's own numbers are claimed of it, in its words**: turned back, past half a turn, about a
/// radius less than nothing, `down` twice, or of a sheet whose layer that keeps its length is outside
/// it.  Each is refuted once, naming the number, bent and flat, whatever becomes of the solid; and a
/// right bend's all hold.
#[test]
fn a_bend_that_is_none_is_refuted_in_its_own_words() {
    let strip = |angle: &str, r: &str, k: &str, down: i32, bent: i32| format!("unit mm\nuse std\n\
        use std.solids\nuse std.place (horizontal, vertical)\nuse std.sheet\n\
        steel := {{t: 2mm, k: {k}}}\nin std.top {{\n  p1 := point hint((0, 0))\n  p2 := point hint((60, 0))\n  \
        p3 := point hint((60, 20))\n  p4 := point hint((0, 20))\n  p1 coincident std.top.origin\n  \
        outline := horizontal (front := line(p1, p2)) -> vertical (tip := line(p2, p3)) -> \
        horizontal (back := line(p3, p4)) -> vertical (root := line(p4, p1)) -> close\n  \
        length(60mm) front\n  length(20mm) root\n  a := point hint((30, 0))\n  b := point hint((30, 20))\n  \
        a coincident front\n  b coincident back\n  p1 distance(30mm, along: u) a\n  fold := vertical line(a, b)\n}}\n\
        blank := solid(std.solids.Prism(face(outline), from: -steel.t, to: 0mm))\n\
        one := std.sheet.Bend(blank, fold, front, back, angle: {angle}, r: {r}, of: steel, down: {down}, bent: {bent})\n");
    for bent in [0, 1] {
        for (angle, r, k, down, said) in [
            ("90deg", "3mm", "0.44", 0, None),
            ("0deg", "3mm", "0.44", 0, Some("one.angle = 0 deg")),
            ("-90deg", "3mm", "0.44", 0, Some("one.angle = -90 deg")),
            ("370deg", "3mm", "0.44", 0, Some("one.angle = 370 deg")),
            ("90deg", "-1mm", "0.44", 0, Some("one.r = -1 mm")),
            ("90deg", "3mm", "2", 0, Some("one.of.k = 2")),
            ("90deg", "3mm", "-1", 0, Some("one.of.k = -1")),
            ("90deg", "3mm", "0.44", 2, Some("one.down = 2")),
        ] {
            let e = crate::common::read(&strip(angle, r, k, down, bent));
            assert_eq!(e.value_claims.len(), 2);
            let bad: Vec<String> = e.value_claims.iter().filter(|c| !c.holds)
                .map(|c| gcs_core::report::value_claim_text(e.sketch.units, c)).collect();
            match said {
                None => assert!(bad.is_empty(), "{bad:?}"),
                Some(s) => assert!(bad.len() == 1 && bad[0].contains(s), "{s}: {bad:?}"),
            }
        }
    }
}

/// Sheet that runs on beside a bend is refuted, whatever else is bent: a tongue with no relief.
#[test]
fn a_missing_relief_is_refuted() {
    // the bend's line 2 past the slots' ends, where it was 2 short of them
    let src = TONGUE.replace("p3 distance(2mm, along: u) a", "p3 distance(-2mm, along: u) a");
    assert_ne!(src, TONGUE);
    assert_eq!(torn(&solved(&src)), 1, "the tongue's alone");
}

/// The blank's own bends, one after another on a strip `long` from the origin: each its line's place
/// along it, its angle and whether it goes down, the nearest what stays (`x = 0`) first.
fn curl(long: f64, bends: &[(f64, f64, i32)]) -> Elaborated {
    let (mut lines, mut made) = (String::new(), String::new());
    for (i, (x, deg, down)) in bends.iter().enumerate() {
        lines += &format!("  a{i} := point hint(({x}, 0))\n  b{i} := point hint(({x}, 20))\n  a{i} coincident front\n  \
            b{i} coincident back\n  p1 distance({x}mm, along: u) a{i}\n  fold{i} := vertical line(a{i}, b{i})\n");
        let mut fold = format!("fold{i}");
        for k in 0..i {
            made += &format!("on{i}_{k} := std.sheet.Carried({fold}, n{k})\n");
            fold = format!("on{i}_{k}.it");
        }
        let (blank, left, right) = match i {
            0 => ("blank".to_string(), "front".to_string(), "back".to_string()),
            _ => (format!("n{}.body", i - 1), format!("n{}.carried_left", i - 1), format!("n{}.carried_right", i - 1)),
        };
        made += &format!("n{i} := std.sheet.Bend({blank}, {fold}, {left}, {right}, angle: {deg}deg, r: 3mm, of: steel, down: {down})\n");
    }
    solved(&format!("unit mm\nuse std\nuse std.solids\nuse std.place (horizontal, vertical)\nuse std.sheet\n\
        steel := {{t: 2mm, k: 0.44}}\nin std.top {{\n  p1 := point hint((0, 0))\n  p2 := point hint(({long}, 0))\n  \
        p3 := point hint(({long}, 20))\n  p4 := point hint((0, 20))\n  p1 coincident std.top.origin\n  \
        outline := horizontal (front := line(p1, p2)) -> vertical (tip := line(p2, p3)) -> \
        horizontal (back := line(p3, p4)) -> vertical (root := line(p4, p1)) -> close\n  \
        length({long}mm) front\n  length(20mm) root\n{lines}}}\n\
        blank := solid(std.solids.Prism(face(outline), from: -steel.t, to: 0mm))\n{made}"))
}

/// Three bends, the last curled back under the first, lose nothing, and the flat pattern is the sheet.
#[test]
fn a_hook_that_curls_back_under_itself_holds_its_closed_form() {
    let e = solved(HOOK);
    sound(&e);
    let flat = 80.0 * 20.0 * T;
    holds(&e, "flat.under.body", flat);
    holds(&e, "hook.under.body", flat + gained(90.0 + 135.0 + 100.0, 20.0));
}

/// **No warning is said of a bend's own planes**, bent or flat, one on another: the author could not
/// act on it.
#[test]
fn a_bend_on_a_bend_warns_of_nothing() {
    for src in [HOOK, BRACKET, STEP] {
        let e = solved(src);
        let said = gcs_core::program::solid_diagnostics(&e.sketch, &e.map, &e.program);
        assert!(said.is_empty(), "{said:?}");
    }
}

/// A flange that passes through the web it is bent from is refuted.
#[test]
fn a_flange_through_the_part_is_refuted() {
    let e = curl(110.0, &[(50.0, 90.0, 0), (65.0, 90.0, 0), (80.0, 90.0, 0)]);
    assert_eq!((refuted(&e, " clash"), refuted(&e, " gone")), (1, 0), "{:?}", volumes(&e));
}

/// An outer bend made before the inner one, by its place in the pattern, is refuted.
#[test]
fn bends_in_the_wrong_order_are_refuted() {
    let src = STEP.replace("std.sheet.Bend(near.body, second_up.it, near.carried_left, near.carried_right",
                           "std.sheet.Bend(blank, second, front, back")
        .replace("std.sheet.Bend(blank, first, front, back", "std.sheet.Bend(far.body, first, front, back");
    assert_ne!(src, STEP);
    assert_eq!(torn(&solved(&src)), 2, "each strip's inner bend");
}

/// An outer bend whose line is left in the pattern, where its sheet no longer is, is refuted.
#[test]
fn a_line_left_in_the_pattern_is_refuted() {
    let src = STEP.replace("std.sheet.Bend(near.body, second_up.it, near.carried_left, near.carried_right",
                           "std.sheet.Bend(near.body, second, front, back");
    assert_ne!(src, STEP);
    assert_eq!(refuted(&solved(&src), " gone"), 2, "each strip's outer bend");
}

/// A tab in a window whose bend is not told how far to take tears the plate past the window with it.
#[test]
fn a_tab_with_no_reach_is_refuted() {
    let src = CHASSIS.replace(", reach: 30mm", "");
    assert_ne!(src, CHASSIS);
    assert_eq!(torn(&solved(&src)), 2, "the tab's, bent and flat");
}

/// A flange that widens past its bend goes whole, with no number said of it: an edge that leans out
/// past the line beyond the relief, 20 wide at the bend and 30 at its end.
#[test]
fn a_flange_wider_than_its_bend_goes_whole() {
    let e = solved("unit mm\nuse std\nuse std.solids\nuse std.place (horizontal, vertical)\nuse std.sheet\n\
        steel := {t: 2mm, k: 0.44}\nin std.top {\n  p1 := point\n  p2 := point\n  p3 := point\n  p4 := point\n  \
        p5 := point\n  p6 := point\n  fix((0, 0)) p1\n  fix((30, 0)) p2\n  fix((60, -10)) p3\n  fix((60, 20)) p4\n  \
        fix((0, 20)) p5\n  fix((26, 0)) p6\n  root := line(p5, p1)\n  front := line(p1, p2)\n  lean := line(p2, p3)\n  \
        tip := line(p3, p4)\n  back := line(p4, p5)\n  a := point hint((26, 0))\n  b := point hint((26, 20))\n  \
        a coincident p6\n  b coincident back\n  fold := vertical line(a, b)\n}\n\
        blank := solid(std.solids.Prism(face(front, lean, tip, back, root), from: -2mm, to: 0mm))\n\
        bend := std.sheet.Bend(blank, fold, front, back, angle: 90deg, r: 3mm, of: steel)\n");
    sound(&e);
    holds(&e, "bend.body", (60.0 * 20.0 + 30.0 * 10.0 / 2.0) * T + gained(90.0, 20.0));
}

/// A part given flat, with seven bends, five up and two down: its pattern is the area its sizes
/// come to, nothing is torn or cut into, each bend gives what its closed form says, and the sides,
/// the feet and the tab end where their flat lengths come to.
#[test]
fn a_wall_plate_given_flat_is_bent_seven_times() {
    let e = solved(WALL_PLATE);
    sound(&e);
    let (t, k) = (2.0, 0.4);
    // what a round of `r` takes off a square corner
    let off = |r: f64| (1.0 - PI / 4.0) * r * r;
    let plate = 80.0 * 90.0 + 60.0 * 10.0 - 2.0 * off(3.0);
    let foot = 30.0 * 30.0 - 2.0 * off(5.0) - PI * 3.5 * 3.5;
    let ear = 30.0 * 30.0 - 2.0 * off(6.0) - PI * 4.0 * 4.0;
    let slit = 3.0 * 8.5 + PI * 1.5 * 1.5 / 2.0;
    let window = 18.0 * 50.0 - off(2.0) + PI * 2.0 * 2.0 / 2.0;
    // half the keyhole: a quarter of its slot's end, its half of the round, and between them
    let key = PI * 9.0 / 4.0 + PI * 18.0 + 3.0 * 11.0 - (1.5 * 27f64.sqrt() + 18.0 * 0.5f64.asin());
    let tab = 14.0 * 44.0 - off(4.0) - key;
    let flat = 2.0 * t * (plate + foot + ear - 2.0 * slit - window + tab);
    holds(&e, "flat.body", flat);
    holds(&e, "part.body", flat + PI * t * t * (0.5 - k) * (90.0 + 30.0 + 30.0 + 14.0));
    // from a bend's line to the outside of a flange that starts there, and to the end of one `flat`
    // past it: half the bend's length less, and the inside radius more
    let half = PI / 4.0 * (2.0 + k * t);
    let (lo, hi) = built(&e, "part.body").0.solid.bounds();
    let (side, front) = (66.0 - half + 2.0 + t, -5.0 + half - 2.0 - t);
    // the plate's own edge lies past the backs of the ears
    let back = 100.0;
    assert!(back > 97.0 - half + 2.0 + t);
    let (tab_top, foot_end) = (74.0 - 36.0 - half + 2.0, -t - (25.0 - half + 2.0));
    for (i, want) in [(0, [-side, side]), (1, [front, back]), (2, [foot_end, tab_top])] {
        let off = (lo[i] - want[0]).abs().max((hi[i] - want[1]).abs());
        assert!(off < 1e-6, "{i}: {lo:?} {hi:?}, not {want:?}");
    }
}
