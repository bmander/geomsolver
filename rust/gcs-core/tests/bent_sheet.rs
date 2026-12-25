//! **`std.sheet`** (#1552): a part cut flat from sheet and bent.  The documents of
//! `rust/examples/sheet/` each held to the closed forms their comments give, bent and flat; the
//! outside corner the finished sizes are given from, at bends to 90° and past it; and what a bend
//! refuses to pass — a hole across it, sheet that runs on beside it, an inner bend made first.

use crate::common::{at, built, solid_named, text::solved};
use gcs_core::brep::props;
use gcs_core::program::Elaborated;
use std::f64::consts::PI;

const BRACKET: &str = include_str!("../../examples/sheet/bracket.sv");
const CHASSIS: &str = include_str!("../../examples/sheet/chassis.sv");
const STEP: &str = include_str!("../../examples/sheet/step_and_hem.sv");
const TONGUE: &str = include_str!("../../examples/sheet/tongue.sv");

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

/// What each volume claimed of a bend's strip comes to, as the report says it.
fn strips(e: &Elaborated) -> Vec<String> {
    gcs_core::report::measure_answers(&e.sketch, &e.measures).into_iter().map(|a| a.text)
        .filter(|l| l.contains(" gone")).collect()
}

/// Every claim of `e` holds.
#[track_caller]
fn sound(e: &Elaborated) {
    let (j, s) = (judged(e), strips(e));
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
    holds(&e, "stepped.near.body", flat + 2.0 * gained(90.0, 20.0));
    holds(&e, "hemmed.near.body", flat + gained(90.0, 20.0) + gained(180.0, 20.0));
}

/// A tongue between two reliefs, and a tapered one whose bend's ends slant.
#[test]
fn a_tongue_and_a_tapered_one_hold_their_closed_forms() {
    let e = solved(TONGUE);
    sound(&e);
    holds(&e, "tongue.bend.body", (40.0 * 60.0 + 50.0 * 30.0 - 2.0 * 6.0) * T + gained(90.0, 30.0));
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
    let s = strips(&solved(&src));
    assert_eq!(s.iter().filter(|l| l.ends_with("refuted")).count(), 2, "one in each instance: {s:?}");
}

/// Sheet that runs on beside a bend is refuted, whatever else is bent: a tongue with no relief.
#[test]
fn a_missing_relief_is_refuted() {
    // the bend's line 2 past the slots' ends, where it was 2 short of them
    let src = TONGUE.replace("p3 distance(2mm, along: u) a", "p3 distance(-2mm, along: u) a");
    assert_ne!(src, TONGUE);
    let j = judged(&solved(&src));
    assert_eq!(j.iter().filter(|v| v.1 == Some(false)).count(), 1, "the tongue's alone: {j:?}");
}

/// An inner bend made before the one on what it bends is refuted.
#[test]
fn bends_in_the_wrong_order_are_refuted() {
    let src = STEP.replace("Bend(blank, second", "Bend(near.body, second").replace("Bend(far.body, first", "Bend(blank, first");
    assert_ne!(src, STEP);
    let s = strips(&solved(&src));
    assert_eq!(s.iter().filter(|l| l.ends_with("refuted")).count(), 2, "each strip's outer bend: {s:?}");
}

/// A hook whose outer bends curl it back over its inner bend's line is refuted, as each bend is made:
/// the sheet the body is short of its closed form by is what `back` and `clash` say it is.
/// (Its edges are named `left` and `right`, which the words of the library's own text do not read.)
#[test]
fn a_hook_that_curls_back_over_its_own_bend_is_refuted() {
    let bends = [(20.0, 100.0, 1), (35.0, 135.0, 1), (52.0, 90.0, 0)];
    let (mut lines, mut made) = (String::new(), String::new());
    let mut blank = "blank".to_string();
    for (i, (y, deg, down)) in bends.iter().enumerate() {
        lines += &format!("
  a{i} := point hint((0, {y}))
  b{i} := point hint((20, {y}))
  a{i} coincident left
  b{i} coincident right
  p0 distance({y}mm, along: v) a{i}
  fold{i} := horizontal line(a{i}, b{i})");
        made += &format!("
n{i} := std.sheet.Bend({blank}, fold{i}, left, right, angle: {deg}deg, r: 3mm, of: steel, down: {down})");
        blank = format!("n{i}.body");
    }
    let e = solved(&format!("unit mm
use std
use std.solids
use std.sheet
use std.place (horizontal, vertical)
steel := {{t: 2mm, k: 0.44}}
in std.top {{
  p0 := point hint((0, 0))
  p1 := point hint((20, 0))
  p2 := point hint((20, 80))
  p3 := point hint((0, 80))
  p0 coincident std.top.origin
  horizontal (tip := line(p0, p1)) -> vertical (right := line(p1, p2)) ->
    horizontal (root := line(p2, p3)) -> vertical (left := line(p3, p0)) -> close
  length(20mm) tip
  length(80mm) right{lines}
}}
blank := solid(std.solids.Prism(face(tip, right, root, left), from: -steel.t, to: 0mm)){made}
"));
    let want = 20.0 * 80.0 * T + bends.iter().map(|b| gained(b.1, 20.0)).sum::<f64>();
    let short = want - props::volume(&built(&e, "n2.body").0.solid);
    let said = |what: &str| gcs_core::report::measure_answers(&e.sketch, &e.measures).into_iter()
        .map(|a| a.text).filter(|l| l.contains(what) && l.ends_with("refuted")).collect::<Vec<_>>();
    let lost: f64 = [" back: ", " clash: "].iter().map(|w| {
        let l = said(w);
        assert_eq!(l.len(), 1, "{w}: {l:?}");
        l[0].split_once(w).unwrap().1.split(' ').next().unwrap().parse::<f64>().unwrap()
    }).sum();
    assert!((short - lost).abs() < 1e-2 && lost > 400.0, "short {short}, said {lost}");
}
