//! **A curve on a bounded face of a solid** (#1394, §6.9 [0.272]): `score in plate.body.far` lays
//! it in the face's plane and marks the part with it, `claim every q in score: q in F` checks it
//! and does nothing more, and both are judged on the exact face, its edges and its holes counted.

use crate::common::{read, read_solved as solved, refused, solid_named};
use gcs_core::diagnose::{self, DiagnoseOptions, FaceVerdict};
use gcs_core::model::Sketch;
use gcs_core::program::Elaborated;

/// A plate 60 × 40 and 3 mm thick, its near face in the world's top plane, with a line drawn on
/// that plane from (10, 10) to (50, 30).
const PLATE: &str = "
unit mm
use std
use std.solids
use std.solids (cut, union)
in std.top {
  a := point
  b := point hint((60, 0))
  c := point hint((60, 40))
  d := point hint((0, 40))
  horizontal (ab := line(a, b)) ->
  vertical   (bc := line(b, c)) ->
  horizontal (cd := line(c, d)) ->
  vertical   (da := line(d, a)) -> close
  a distance(60) b
  b distance(40) c
  fix((0, 0)) a
  body := solid(std.solids.Prism(face(ab, bc, cd, da), from: -3mm, to: 0mm))
  s1 := point
  s2 := point
  fix((10, 10)) s1
  fix((50, 30)) s2
  score := line(s1, s2)
}
";

/// The plate with a hole of radius 5 through its middle, which the line crosses.
const BORED: &str = "
in std.top {
  o := point
  fix((30, 20)) o
  rim := circle(o)
  radius(5mm) rim
  drill := solid(std.solids.Through(face(rim)))
  drill cut body
}
";

fn plate(more: &str) -> String { format!("{PLATE}{more}") }

/// The verdicts on the curves said to lie on faces, of the drawing solved.
fn judged(src: &str) -> (Elaborated, Sketch, Vec<FaceVerdict>) {
    let (e, mut sk) = solved(src);
    let d = diagnose::diagnose(&mut sk, DiagnoseOptions { solid_claims: true, ..Default::default() });
    // nothing is said twice
    assert!(d.over.is_empty() && d.implied.is_empty(), "{:?} {:?}", d.over, d.implied);
    assert_eq!((d.geometric_dependency, d.structural_rank), (0, d.n_equations));
    (e, sk, d.on_faces)
}

/// The one verdict of `src`.
fn verdict(src: &str) -> FaceVerdict {
    let (.., mut v) = judged(src);
    assert_eq!(v.len(), 1, "{:?}", v.iter().map(|v| &v.text).collect::<Vec<_>>());
    v.remove(0)
}

fn line(v: &FaceVerdict) -> String {
    gcs_core::report::on_face_text(Sketch::default().units, v)
}

#[test]
fn a_line_on_the_face_it_is_drawn_on_holds_and_adds_nothing() {
    let bare = solved(PLATE).1;
    for claim in ["score in body.near", "claim score in body.near",
                  "claim every q in score: q in body.near"] {
        let (_, sk, v) = judged(&plate(claim));
        assert_eq!(v.len(), 1, "{claim}");
        assert_eq!(v[0].holds(), Some(true), "{claim}: {}", line(&v[0]));
        // the plane it is drawn in holds it already: no row is added, stated or claimed
        assert_eq!(sk.constraints.len(), bare.constraints.len(), "{claim}");
    }
}

#[test]
fn a_curve_drawn_off_the_face_is_laid_in_its_plane() {
    // a view free to stand anywhere, and a line in it: three planes' worth of freedom, two of
    // which the line's ends take up
    let view = "
v := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0))) hint(origin: (10, 20, -9))
in v {
  p := point hint((3, 3))
  q := point hint((9, 5))
  mark := line(p, q)
  rim := circle(p) hint(r: 2)
}
";
    for (stated, rows) in [("mark in body.far", 2), ("rim in body.far", 3)] {
        let (e, sk, v) = judged(&plate(&format!("{view}{stated}")));
        assert_eq!(v[0].holds(), Some(true), "{stated}: {}", line(&v[0]));
        let p = crate::common::ent(&e, "p");
        assert!((sk.world_point(p.i())[2] + 3.0).abs() < 1e-9, "{stated}");
        // and takes no more of the view's freedom than that
        let (mut held, mut bare) = (sk, solved(&plate(view)).1);
        assert_eq!(crate::common::dof(&mut bare) - crate::common::dof(&mut held), rows, "{stated}");
    }
}

#[test]
fn a_curve_run_off_the_edge_is_refuted_where_it_leaves() {
    let long = "
in std.top {
  t1 := point
  t2 := point
  fix((10, 10)) t1
  fix((80, 10)) t2
  long := line(t1, t2)
}
";
    let v = verdict(&plate(&format!("{long}claim every q in long: q in body.near")));
    assert_eq!(v.holds(), Some(false));
    assert!(!v.broken(), "a claim refuted is a finding, not a drawing broken");
    let off = v.off.as_ref().unwrap().as_ref().unwrap();
    assert!((off.at[0] - 60.0).abs() < 1e-6 && (off.at[1] - 10.0).abs() < 1e-6, "{:?}", off.at);
    assert_eq!(off.over.as_deref(), Some("body.bc"));
    assert_eq!(line(&v), "claim long in body.near — refuted: it leaves the face at (60, 10, 0), \
                          over its edge with body.bc, and comes 20 mm off it");
    // stated, it is a drawing that is not what it says
    let v = verdict(&plate(&format!("{long}long in body.near")));
    assert!(v.broken(), "{}", line(&v));
    assert!(line(&v).starts_with("long in body.near — broken: "), "{}", line(&v));
}

#[test]
fn a_curve_across_a_hole_is_refuted_though_both_its_ends_are_on() {
    let v = verdict(&plate(&format!("{BORED}claim score in body.near")));
    let off = v.off.as_ref().unwrap().as_ref().unwrap();
    // it enters the hole 5 mm short of its centre, along (2, 1)
    let k = 5.0 / 5f64.sqrt();
    assert!((off.at[0] - (30.0 - 2.0 * k)).abs() < 1e-6, "{:?}", off.at);
    assert!((off.at[1] - (20.0 - k)).abs() < 1e-6, "{:?}", off.at);
    assert!(off.over.as_deref().is_some_and(|f| f.starts_with("body.drill")), "{:?}", off.over);
}

#[test]
fn a_curve_along_the_edge_is_on_the_face() {
    // the face is closed: its boundary is its own, whichever of the two faces there is asked
    for said in ["claim ab in body.near", "claim ab in body.ab", "ab in body.near"] {
        assert_eq!(verdict(&plate(said)).holds(), Some(true), "{said}");
    }
    let bored = plate(&format!("{BORED}claim rim in body.near"));
    assert_eq!(verdict(&bored).holds(), Some(true));
}

#[test]
fn a_round_and_a_spline_are_read_as_a_line_is() {
    let drawn = |x: f64| format!("
in std.top {{
  m := point
  fix(({x}, 10)) m
  dot := circle(m)
  radius(4mm) dot
  p0 := point
  p1 := point
  p2 := point
  p3 := point
  fix((5, 5)) p0
  fix((15, 25)) p1
  fix((30, 5)) p2
  fix(({x}, 30)) p3
  bend := spline(p0, p1, p2, p3)
}}
");
    for curve in ["dot", "bend"] {
        for said in ["claim ", ""] {
            let on = verdict(&plate(&format!("{}{said}{curve} in body.near", drawn(50.0))));
            assert_eq!(on.holds(), Some(true), "{}", line(&on));
        }
        let off = verdict(&plate(&format!("{}claim {curve} in body.near", drawn(62.0))));
        assert_eq!(off.holds(), Some(false), "{}", line(&off));
    }
}

#[test]
fn a_curve_on_a_round_side_is_claimed_and_not_stated() {
    let rod = "
unit mm
use std
use std.solids
in std.top {
  o := point
  fix((0, 0)) o
  rim := circle(o)
  radius(5mm) rim
  rod := solid(std.solids.Prism(face(rim), from: 0mm, to: 20mm))
}
in std.front {
  p := point
  q := point
  r := point
  fix((5, 2)) p
  fix((5, 18)) q
  fix((0, 18)) r
  ruling := line(p, q)
  across := line(p, r)
}
";
    let v = |said: &str| verdict(&format!("{rod}{said}"));
    assert_eq!(v("claim every q in ruling: q in rod.rim").holds(), Some(true));
    let v = v("claim every q in across: q in rod.rim");
    assert_eq!(v.holds(), Some(false));
    assert!(line(&v).contains("off the face's surface"), "{}", line(&v));
    refused(&format!("{rod}ruling in rod.rim"), "E040",
            "checked by `claim every q in ruling: q in rod.rim`", "rod.rim");
}

#[test]
fn what_is_no_curve_on_a_face_is_refused_by_name() {
    refused(&plate("score in body.far"), "E040", "`body.far` lies 3 mm off it", "in");
    // a bare point is still told of the side it means
    refused(&plate("s1 in body.near"), "E040", "`boundary(body.near.side)`", "body.near");
}

#[test]
fn a_mark_follows_the_part_through_a_cut_and_a_union() {
    let boss = "
in std.top {
  n := point
  fix((50, 10)) n
  foot := circle(n)
  radius(3mm) foot
  boss := solid(std.solids.Prism(face(foot), from: -1mm, to: 6mm))
  boss union body
}
";
    // the line passes between the hole's far side and the boss, on what the two leave of the face
    let short = "
in std.top {
  t1 := point
  t2 := point
  fix((10, 35)) t1
  fix((50, 35)) t2
  clear := line(t1, t2)
  t3 := point
  fix((50, 5)) t3
  under := line(t2, t3)
}
";
    let all = format!("{BORED}{boss}{short}");
    let (_, sk, v) = judged(&plate(&format!("{all}clear in body.near\nclaim under in body.near")));
    assert_eq!(v.iter().map(|v| v.holds()).collect::<Vec<_>>(), [Some(true), Some(false)],
               "{:?}", v.iter().map(line).collect::<Vec<_>>());
    // the mark is the finished body's
    let body = gcs_core::overview::objects(&sk);
    assert_eq!(body.len(), 1);
    assert_eq!(sk.marks_on(body[0]).map(|m| m.name.as_str()).collect::<Vec<_>>(), ["clear"]);
}

#[test]
fn a_claim_along_an_unknown_judges_no_curve_on_a_face() {
    for (said, at) in [("every q in score: q in disc.far", "score: q in disc.far"),
                       ("score in disc.far", "score in disc.far")] {
        let doc = format!("unit mm
use std
use std.solids
in std.top {{
  o := point
  fix((0, 0)) o
  rim := circle(o)
  radius(20mm) rim
  disc := solid(std.solids.Prism(face(rim), from: 0mm, to: 3mm))
  p := point
  q := point
  fix((-5, 0)) p
  o distance(w) q
  horizontal (score := line(p, q))
}}
param w: Length
claim over w in (1mm, 5mm) {{ {said} }}
");
        refused(&doc, "E040", "a curve on a face is neither", at);
    }
}

#[test]
fn a_mark_survives_the_object_file() {
    let (_, sk) = solved(&plate("score in body.near"));
    assert_eq!(sk.clone().on_faces.len(), 1);
    // one read of an unbuildable claim is not a crash: elaborated and not solved
    assert_eq!(read(&plate("claim score in body.near")).sketch.on_faces.len(), 1);
}
