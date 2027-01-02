//! **A curve on a bounded face of a solid** (#1394, §6.9 [0.303]): `score in plate.body.far` lays
//! it in the face's plane and marks the part with it, `claim score in F` checks it
//! and does nothing more, and both are judged on the exact face, its edges and its holes counted.
//! The marks go where their solid goes: into its STEP file, its part of an assembly's, and its
//! node of a glTF scene; a layout line that lies in a face, or is only claimed to, goes nowhere.

use crate::common::{ent, read, read_solved as solved, refused, solid_named};
use gcs_core::brep::geom::Curve;
use gcs_core::brep::{export, step, step_read, sweep::Say};
use gcs_core::diagnose::{self, DiagnoseOptions, FaceVerdict};
use gcs_core::json::Json;
use gcs_core::model::Sketch;
use gcs_core::program::Elaborated;

/// A plate 60 × 40 and 3 mm thick, its near face in the world's top plane, with a line drawn on
/// that plane from (10, 10) to (50, 30).
const PLATE: &str = "
unit mm
use std
use std.place (horizontal, vertical)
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

fn quiet() -> Say<'static> {
    fn nothing(_: &str) {}
    fn unmarked(_: gcs_core::solid::export::Stage) {}
    Say { stage: &nothing, mark: &unmarked }
}

#[test]
fn a_line_on_the_face_it_is_drawn_on_holds_and_adds_nothing() {
    let bare = solved(PLATE).1;
    for claim in ["score in body.near", "claim score in body.near"] {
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
    let v = verdict(&plate(&format!("{long}claim long in body.near")));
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
    assert_eq!(v("claim ruling in rod.rim").holds(), Some(true));
    let v = v("claim across in rod.rim");
    assert_eq!(v.holds(), Some(false));
    assert!(line(&v).contains("off the face's surface"), "{}", line(&v));
    refused(&format!("{rod}ruling in rod.rim"), "E040",
            "checked by `claim ruling in rod.rim`", "rod.rim");
}

/// How far off is the farthest it comes, and not the farthest of the places it was looked at.
#[test]
fn how_far_off_a_curve_comes_is_the_most_it_does() {
    // through a hole of radius 3 whose middle, at x = 20, is at no even step of the line
    let v = verdict(&plate("in std.top {
      o := point
      fix((20, 15)) o
      rim := circle(o)
      radius(3mm) rim
      drill := solid(std.solids.Through(face(rim)))
      drill cut body
    }
    claim score in body.near"));
    let off = v.off.clone().unwrap().expect("off the face");
    assert!((off.by - 3.0).abs() < 1e-6, "{off:?}");
}

/// What a chamfer takes of the face is no longer the face's.
#[test]
fn a_curve_in_what_a_chamfer_took_is_refuted() {
    let near = |more: &str| {
        let src = plate(&format!("{more}claim low in part.body.near\n"))
            .replace("use std.solids (cut, union)\n",
                     "use std.solids (cut, union)\nuse std.rounds (chamfer)\n")
            .replace("  score := line(s1, s2)\n", "  score := line(s1, s2)\n  l1 := point\n  \
                      l2 := point\n  fix((10, 0.5)) l1\n  fix((50, 0.5)) l2\n  \
                      low := line(l1, l2)\n");
        verdict(&src)
    };
    assert_eq!(near("part := solid(body)\n").holds(), Some(true));
    let off = near("part := solid(body)\nchamfer(d: 1mm) part\n").off.unwrap().expect("off");
    assert!((off.by - 0.5).abs() < 1e-6 && off.in_surface && !off.partly, "{off:?}");
}

/// **A set of faces** (§6.21, #993) is read as the one face is, its faces together: a curve is
/// claimed on them, and stated on one alone.
#[test]
fn a_curve_is_claimed_on_a_set_of_faces() {
    let flats = "flats := { a | a in body.faces; a perpendicular std.z }\n";
    let v = verdict(&plate(&format!("{flats}claim score in flats\n")));
    assert_eq!((v.holds(), v.text.as_str()), (Some(true), "claim score in flats"));
    // run off the near face, 7 past its edge, the far one 3 below no nearer
    let long = plate(&format!("{flats}claim score in flats\n"))
        .replace("fix((50, 30)) s2", "fix((67, 10)) s2");
    let v = verdict(&long);
    let off = v.off.clone().unwrap().expect("off the faces");
    assert!((off.by - 7.0).abs() < 1e-6 && off.partly, "{off:?}");
    assert!((off.at[0] - 60.0).abs() < 1e-6, "{off:?}");
    refused(&plate(&format!("{flats}score in flats\n")), "E040", "the faces of `flats` lie on more than one surface", "flats");
}

/// A line two faces' planes share, half on the top of one box and half on the front of the other:
/// on neither alone and never off them both, so it is not refuted, and not said to hold.
#[test]
fn a_curve_passing_between_two_faces_along_their_line_is_undecided() {
    let doc = |end: &str| format!("unit mm
use std
use std.solids
use std.solids (cut, union)
in std.top {{
  a := point
  b := point
  c := point
  d := point
  fix((0, -20)) a
  fix((30, -20)) b
  fix((30, 20)) c
  fix((0, 20)) d
  low := solid(std.solids.Prism(face(a, b, c, d, -> close), from: 0mm, to: 3mm))
  m := point
  n := point
  k := point
  l := point
  fix((30, 0)) m
  fix((60, 0)) n
  fix((60, 20)) k
  fix((30, 20)) l
  high := solid(std.solids.Prism(face(m, n, k, l, -> close), from: 0mm, to: 10mm))
}}
high union low
in std.front {{
  p := point
  q := point
  h := point
  fix((0, 3)) p
  fix({end}) q
  fix((30, 3)) h
  score := line(p, q)
}}
both := {{ a | a in low.faces; h in a }}
claim score in both
");
    let v = verdict(&doc("(60, 3)"));
    assert_eq!(v.holds(), None, "{}", line(&v));
    assert!(v.off.clone().unwrap_err().contains("along a line their surfaces share"), "{:?}", v.off);
    // held where it keeps to one of them, and refuted once it runs off both
    assert_eq!(verdict(&doc("(25, 3)")).holds(), Some(true));
    let off = verdict(&doc("(67, 3)")).off.unwrap().expect("off the faces");
    assert!((off.by - 7.0).abs() < 1e-6, "{off:?}");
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
fn only_what_is_stated_is_a_mark() {
    // a line lying in the face, one claimed on it, and one stated
    let more = "
in std.top {
  t1 := point
  t2 := point
  fix((10, 35)) t1
  fix((50, 35)) t2
  layout := line(t1, t2)
}
claim layout in body.near
score in body.near
";
    let (e, sk) = solved(&plate(more));
    let body = solid_named(&e, "body");
    assert_eq!(sk.marks_on(body).map(|m| m.name.as_str()).collect::<Vec<_>>(), ["score"]);
    let marks = export::marks(&sk, body).unwrap();
    let [m] = &marks[..] else { panic!("{marks:?}") };
    assert_eq!(m.name, "score");
    assert!(matches!(m.curve, Curve::Line { .. }));
    let ends = m.span.map(|t| m.curve.point(t));
    assert!((ends[0][0] - 10.0).abs() < 1e-9 && (ends[1][0] - 50.0).abs() < 1e-9, "{ends:?}");
}

#[test]
fn a_solids_step_file_carries_its_marks_and_reads_back() {
    let more = "
in std.top {
  m := point
  fix((50, 10)) m
  dot := circle(m)
  radius(4mm) dot
}
score in body.near
dot in body.near
";
    let (e, sk) = solved(&plate(more));
    let body = solid_named(&e, "body");
    let exact = export::exact(&sk, body, None, None, &quiet()).unwrap();
    let marks = export::marks(&sk, body).unwrap();
    let text = export::step_marked(&exact, &marks, "body", None, None, &quiet()).unwrap();
    assert!(text.contains("TRIMMED_CURVE('score'"), "{text}");
    assert!(text.contains("CIRCLE('dot'"));
    assert_eq!(text.matches("GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION(").count(), 1);
    assert!(step_read::read(&text).is_ok());
    // with none, the file is as it was
    let bare = export::step(&exact, "body", None, &quiet()).unwrap();
    assert!(!bare.contains("WIREFRAME") && !bare.contains("TRIMMED_CURVE"));
}

#[test]
fn a_mark_off_its_face_stops_the_file() {
    let more = format!("{BORED}score in body.near");
    let (e, sk) = solved(&plate(&more));
    let why = export::marks(&sk, solid_named(&e, "body")).unwrap_err().to_string();
    assert!(why.contains("`score` is stated to lie on `body.near`, and does not"), "{why}");
}

/// A panel with a line scored on its far face, drawn in the panel's own frame.
const PANELS: &str = "
unit mm
use std
use std.place (horizontal, vertical)
use std.solids
component Panel(w: Length, x: Length) gives (body: solid, on: group) {
  in std.top {
    a := point
    b := point hint((w, 0))
    c := point hint((w, 40))
    d := point hint((0, 40))
    fix((0, 0)) a
    horizontal (ab := line(a, b)) ->
    vertical   (bc := line(b, c)) ->
    horizontal (cd := line(c, d)) ->
    vertical   (da := line(d, a)) -> close
    a distance(w) b
    b distance(40) c
    body := solid(std.solids.Prism(face(ab, bc, cd, da), from: -3mm, to: 0mm))
    p := point hint((x, 5))
    q := point hint((x, 35))
    fix((x, 5)) p
    fix((x, 35)) q
    score := line(p, q)
  }
  score in body.near
  on := {near: body.near}
}
in (f := frame) { one := Panel(w: 60mm, x: 10mm) }
fix(dir == (1, 0, 0)) f.u
fix(dir == (0, 1, 0)) f.v
fix(origin == (0, 0, 0)) f
in (g := frame) { two := Panel(w: 60mm, x: 10mm) }
fix(dir == (0, 1, 0)) g.u
fix(dir == (0, 0, 1)) g.v
fix(origin == (100, 0, 0)) g
in (h := frame) { left := Panel(w: 60mm, x: 10mm) mirrored(side) }
fix(dir == (1, 0, 0)) h.u
fix(dir == (0, 1, 0)) h.v
fix(origin == (0, 100, 0)) h
";

fn assembly(sk: &Sketch) -> step::Assembly {
    let objects = gcs_core::overview::objects(sk);
    export::assembly(sk, &objects, "kit", None, &|_| None, &quiet(), &mut |_, _| {})
        .unwrap_or_else(|(_, e)| panic!("{e}"))
}

/// The marks of the part a use of `name` places, by their ends in the part's own coordinates.
fn ends(a: &step::Assembly, name: &str) -> (usize, Vec<[[f64; 3]; 2]>) {
    let u = a.uses.iter().find(|u| u.name == name).unwrap();
    let marks = &a.products[u.child].marks;
    (u.child, marks.iter().map(|m| m.span.map(|t| m.curve.point(t))).collect())
}

#[test]
fn an_assemblys_parts_carry_their_marks_and_a_mirrored_one_its_own() {
    let (_, sk) = solved(PANELS);
    let a = assembly(&sk);
    let close = |p: [f64; 3], q: [f64; 3]| (0..3).all(|k| (p[k] - q[k]).abs() < 1e-9);
    // two instances are one part, marked once, in the part's frame
    let ((one, at), (two, _), (left, image)) =
        (ends(&a, "one.body"), ends(&a, "two.body"), ends(&a, "left.body"));
    assert_eq!(one, two);
    assert_eq!(at.len(), 1);
    assert!(close(at[0][0], [10., 5., 0.]) && close(at[0][1], [10., 35., 0.]), "{at:?}");
    // the mirrored one is its own part, its line reflected with it
    assert_ne!(one, left);
    assert!(close(image[0][0], [-10., 5., 0.]) && close(image[0][1], [-10., 35., 0.]), "{image:?}");
    let text = export::assembly_step(&a, "kit", None, &quiet()).unwrap();
    assert_eq!(text.matches("TRIMMED_CURVE(").count(), 2);
}

/// **Every point of a line is asked of a piece of it** (#1922): `std.sets.Segment(a, b)`, in place
/// or named, is read along as the line drawn is, and called what the source calls it; the line
/// itself, which runs on past the face, is refused naming it.
#[test]
fn every_point_of_a_segment_is_claimed_on_a_face() {
    let sets = |claim: &str|
        plate(&format!("{claim}\n")).replacen("use std\n", "use std\nuse std.sets\n", 1);
    for (claim, said) in [
        ("claim every q in std.sets.Segment(s1, s2): q in body.near", "std.sets.Segment(s1, s2)"),
        ("claim every q in std.sets.Segment(s1, s2): { q in body.near }", "std.sets.Segment(s1, s2)"),
        ("s := std.sets.Segment(s1, s2)\nclaim every q in s: q in body.near", "s"),
    ] {
        let (_, sk, v) = judged(&sets(claim));
        assert_eq!((v.len(), v[0].holds()), (1, Some(true)), "{claim}: {}", line(&v[0]));
        assert!(line(&v[0]).contains(&format!("{said} in body.near")), "{}", line(&v[0]));
        // it moves nothing: the line it is read along is between points the drawing has
        assert_eq!(sk.points.len(), solved(PLATE).1.points.len(), "{claim}");
    }
    refused(&sets("claim every q in score: q in body.near"), "E040",
            "`claim every q in std.sets.Segment(score.p1, score.p2): q in body.near`", "body.near");
}

#[test]
fn a_claim_along_an_unknown_judges_no_curve_on_a_face() {
    for (said, at) in [("every q in rim: q in disc.far", "rim: q in disc.far"),
                       ("score in disc.far", "score in disc.far")] {
        let doc = format!("unit mm
use std
use std.place (horizontal)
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
claim every w in (1mm, 5mm): {{ {said} }}
");
        refused(&doc, "E040", "a curve on a face is neither", at);
    }
}

#[test]
fn a_curve_drawn_outside_a_mirrored_part_is_read_against_its_image() {
    // the mirrored panel stands over x from -60 to 0, and y from 100 to 140
    let drawn = |x: f64| format!("{PANELS}
in std.top {{
  t1 := point
  t2 := point
  fix(({x}, 105)) t1
  fix(({x}, 135)) t2
  extra := line(t1, t2)
}}
claim extra in left.on.near
");
    let v = |x: f64| judged(&drawn(x)).2.into_iter().find(|v| v.on.claim).unwrap();
    assert_eq!(v(-30.0).holds(), Some(true), "{}", line(&v(-30.0)));
    let off = v(30.0);
    assert_eq!(off.holds(), Some(false), "{}", line(&off));
    // where, as the world has it
    let at = off.off.unwrap().unwrap().at;
    assert!((at[0] - 30.0).abs() < 1e-9, "{at:?}");
}

#[test]
fn instances_marked_apart_are_parts_apart() {
    // a line stated on one instance alone, from outside it
    let more = "
in std.top {
  t1 := point
  t2 := point
  fix((30, 5)) t1
  fix((30, 35)) t2
  extra := line(t1, t2)
}
extra in one.on.near
";
    let (_, sk) = solved(&format!("{PANELS}{more}"));
    let a = assembly(&sk);
    let ((one, at), (two, other)) = (ends(&a, "one.body"), ends(&a, "two.body"));
    assert_ne!(one, two);
    assert_eq!((at.len(), other.len()), (2, 1));
    export::assembly_step(&a, "kit", None, &quiet()).unwrap();
}

#[test]
fn a_glb_draws_a_mark_as_a_strip_under_its_solid() {
    let (e, sk) = solved(&plate("score in body.near"));
    let policy = gcs_core::solid::ApproximationPolicy::from_unit(1.0);
    let glb = |sk: &Sketch, e: &Elaborated| {
        let bytes = gcs_core::gltf::checked_glb(sk, &[solid_named(e, "body")], policy).unwrap();
        let n = u32::from_le_bytes(bytes[12..16].try_into().unwrap()) as usize;
        let doc = gcs_core::json::parse(std::str::from_utf8(&bytes[20..20 + n]).unwrap()).unwrap();
        (doc, bytes[20 + n + 8..].to_vec())
    };
    let (doc, bin) = glb(&sk, &e);
    let list = |j: &Json, k: &str| j.get(k).unwrap().arr().to_vec();
    let int = |j: &Json, k: &str| j.get(k).unwrap().as_i64() as usize;
    let nodes = list(&doc, "nodes");
    let at = nodes.iter().position(|n| {
        n.get("extras").and_then(|x| x.get("mark")).is_some_and(|m| m.as_str() == "score")
    }).expect("a node of the mark");
    // under its solid's node, so it moves with it
    assert!(list(&nodes[0], "children").iter().any(|c| c.as_i64() == at as i64));
    let prim = list(&list(&doc, "meshes")[int(&nodes[at], "mesh")], "primitives").remove(0);
    assert_eq!(int(&prim, "mode"), 3);
    let acc = &list(&doc, "accessors")[int(prim.get("attributes").unwrap(), "POSITION")];
    let view = &list(&doc, "bufferViews")[int(acc, "bufferView")];
    assert_eq!(int(acc, "count"), 2);
    let from = int(view, "byteOffset") + int(acc, "byteOffset");
    let read = |k: usize| f32::from_le_bytes(bin[from + 4 * k..from + 4 * k + 4].try_into().unwrap());
    let origin: Vec<f64> =
        list(&nodes[0], "translation").iter().map(|x| x.as_f64()).collect();
    // metres, about the node's own origin
    for (k, want) in [10.0, 10.0, 0.0, 50.0, 30.0, 0.0].into_iter().enumerate() {
        assert!((read(k) as f64 + origin[k % 3] - want / 1000.0).abs() < 1e-7, "{k}: {}", read(k));
    }
    // and a drawing with no mark has none of it
    let (e, sk) = solved(PLATE);
    let (doc, _) = glb(&sk, &e);
    assert_eq!(list(&doc, "bufferViews").len(), 2);
    assert_eq!(list(&doc, "materials").len(), 1);
}

#[test]
fn a_mark_survives_the_object_file() {
    let (_, sk) = solved(&plate("score in body.near"));
    assert_eq!(sk.clone().on_faces.len(), 1);
    // one read of an unbuildable claim is not a crash: elaborated and not solved
    assert_eq!(read(&plate("claim score in body.near")).sketch.on_faces.len(), 1);
}

/// A board as one is drawn (#1394): its outline in a component of its own, scores a component
/// repeats and the board repeats in turn, and a line on the side its first edge sweeps.
const BOARD: &str = "
unit mm
use std
use std.place (horizontal, vertical)
use std.solids
component Etch(y: Length) gives (score: line) {
  in std.top {
    repeat 2 as j {
      g := point
      k := point
      fix((5mm + j * 30mm, y)) g
      fix((25mm + j * 30mm, y)) k
      score := line(g, k)
    }
  }
}
component Outline() gives (ab: line, f: face) {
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
    f := face(ab, bc, cd, da)
  }
}
component Board() gives (body: solid, m: group, edge: line, on: group) {
  sq := Outline()
  body := solid(std.solids.Prism(sq.f, from: -30mm, to: 0mm))
  on := {near: body.near, far: body.far, ab: body.ab, cd: body.cd}
  repeat 2 as i { m := Etch(y: 5mm + i * 10mm) }
  in std.front {
    e1 := point
    e2 := point
    fix((5, -5)) e1
    fix((55, -5)) e2
    edge := line(e1, e2)
  }
}
";

/// The board standing in two frames, `left` as it is and `right`, 100 along, `mirrored`.
fn boards(inside: &str, mirrored: &str, more: &str) -> String {
    let body = BOARD.trim_end().strip_suffix('}').unwrap();
    format!("{body}{inside}}}
in (g := frame) {{ left := Board() }}
fix(dir == (1, 0, 0)) g.u
fix(dir == (0, 1, 0)) g.v
fix(origin == (0, 0, 0)) g
in (h := frame) {{ right := Board() mirrored({mirrored}) }}
fix(dir == (1, 0, 0)) h.u
fix(dir == (0, 1, 0)) h.v
fix(origin == (0, 100, 0)) h
{more}
")
}

/// Where point `n` stands once the drawing is solved.
fn stands(sk: &Sketch, e: &Elaborated, n: &str) -> [f64; 3] {
    sk.world_point(ent(e, n).i())
}

#[test]
fn a_copy_of_a_copy_is_a_curve_like_another() {
    for said in [
        "m[0].score[1] in body.near",
        "repeat 2 as i { m[i].score[0] in body.near }",
        "repeat 2 as i { repeat 2 as j { m[i].score[j] in body.near } }",
        "claim m[0].score[1] in body.near",
        "claim m[1].score[1] in body.near",
    ] {
        let board = BOARD.trim_end().strip_suffix('}').unwrap();
        let (e, sk, v) = judged(&format!("{board}  {said}\n}}\none := Board()\n"));
        assert!(!v.is_empty() && v.iter().all(|v| v.holds() == Some(true)), "{said}");
        let claimed = said.starts_with("claim");
        assert_eq!(v.iter().all(|v| v.on.claim), claimed);
        // by the name the source reaches it by
        let named = |v: &FaceVerdict| !v.text.contains('#') && v.text.contains("one.m");
        assert!(v.iter().all(named), "{}", v[0].text);
        let marks = sk.marks_on(solid_named(&e, "one.body")).count();
        assert_eq!(marks, if claimed { 0 } else { v.len() }, "{said}");
    }
    // from outside, through a third index, and an index there is no copy of
    let twice = format!("{BOARD}repeat 2 as n {{ b := Board() }}\n");
    let v = verdict(&format!("{twice}claim b[1].m[0].score[1] in b[1].on.near\n"));
    assert_eq!(line(&v), "claim b[1].m[0].score[1] in b[1].body.near \u{2014} holds");
    refused(&format!("{twice}claim b[1].m[2].score[1] in b[1].on.near"), "E101",
            "no such entity: `b[1].m[2].score[1]`", "b[1].m[2].score[1]");
}

#[test]
fn a_side_whose_edge_a_component_inside_drew_is_a_face_like_another() {
    for (said, holds) in [("edge in body.ab", true), ("claim edge in body.ab", true),
                          ("claim edge in body.cd", false)] {
        let board = BOARD.trim_end().strip_suffix('}').unwrap();
        let v = verdict(&format!("{board}  {said}\n}}\none := Board()\n"));
        assert_eq!(v.holds(), Some(holds), "{}", line(&v));
    }
    // from outside the board, and the surface it lies on, which a point is held to
    let one = format!("{BOARD}one := Board()\n");
    assert_eq!(verdict(&format!("{one}one.edge in one.on.ab\n")).holds(), Some(true));
    let (e, sk) = solved(&format!("{one}q := point hint((5, 5, -5))\n\
                                   q in boundary(one.on.ab.side)\n"));
    assert!(stands(&sk, &e, "q")[1].abs() < 1e-9);
    // and what a revolution's edge sweeps, its axis in there too
    let turned = one.replace("Prism(sq.f, from: -30mm, to: 0mm)", "Revolution(sq.f, about: sq.ab)")
        .replace("{near: body.near, far: body.far, ab: body.ab, cd: body.cd}", "{cd: body.cd}");
    assert_ne!(turned, one);
    let (e, sk) = solved(&format!("{turned}q := point hint((5, 20, 20))\n\
                                   q in boundary(one.on.cd.side)\n"));
    let q = stands(&sk, &e, "q");
    assert!((q[1].hypot(q[2]) - 40.0).abs() < 1e-9, "{q:?}");
}

#[test]
fn a_board_marked_inside_carries_its_marks_as_it_is_and_mirrored() {
    let inside = "  repeat 2 as i { repeat 2 as j { m[i].score[j] in body.near } }
  edge in body.ab
";
    for mirrored in ["side", "front", "top"] {
        let (_, sk, v) = judged(&boards(inside, mirrored, ""));
        assert_eq!(v.len(), 10, "{mirrored}");
        for v in &v {
            assert_eq!(v.holds(), Some(true), "{mirrored}: {}", line(v));
        }
        let a = assembly(&sk);
        for part in ["left", "right"] {
            let (_, marks) = ends(&a, &format!("{part}.body"));
            assert_eq!(marks.len(), 5, "{mirrored}: {part}");
        }
        assert!(a.products.iter().flat_map(|p| &p.marks).all(|m| !m.name.contains('#')));
        let text = export::assembly_step(&a, "kit", None, &quiet()).unwrap();
        assert_eq!(text.matches("TRIMMED_CURVE(").count(), 10, "{mirrored}");
    }
}

/// A face of a mirrored instance read from outside it is the image's: the plane a point is held
/// to there is where the part is drawn, and not where its body was solved.
#[test]
fn a_mirrored_parts_faces_are_its_images_from_outside() {
    // the board is 60 by 40 and 30 deep below z = 0, and `h` stands at y = 100
    for (mirrored, far, cd) in
        [("side", -30.0, 140.0), ("top", 30.0, 140.0), ("front", -30.0, 60.0)]
    {
        let more = "q := point hint((10, 110, 3))\nq in boundary(right.on.far.side)\n\
                    r := point hint((10, 110, 3))\nr in boundary(right.on.cd.side)\n\
                    s := point hint((10, 110, 3))\ns in boundary(right.on.near.side)";
        let (e, sk) = solved(&boards("", mirrored, more));
        let [q, r, s] = ["q", "r", "s"].map(|n| stands(&sk, &e, n));
        assert!((q[2] - far).abs() < 1e-9, "{mirrored}: {q:?}");
        assert!((r[1] - cd).abs() < 1e-9, "{mirrored}: {r:?}");
        assert!(s[2].abs() < 1e-9, "{mirrored}: {s:?}");
    }
    // and a line stated from outside to lie on it is laid there
    let more = "v := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0))) \
hint(origin: (0, 110, 4))
in v {
  m1 := point hint((10, 3))
  m2 := point hint((30, 5))
  out := line(m1, m2)
}
out in right.on.far";
    let (_, _, v) = judged(&boards("", "top", more));
    assert_eq!(v[0].holds(), Some(true), "{}", line(&v[0]));
}

/// So with a face that leans, a drafted side and the end of a partial turn: a point on the image's,
/// reflected back, is on the face as it was solved.
#[test]
fn a_mirrored_parts_leaning_faces_are_its_images_from_outside() {
    let drafted = "Drafted(sq.f, from: -30mm, to: 0mm, draft: 5deg)";
    let turned = "Revolution(sq.f, about: sq.ab, from: 0deg, to: 50deg)";
    for (mirrored, axis) in [("side", 0), ("front", 1), ("top", 2)] {
        for (made, face) in [(drafted, "cd"), (turned, "end"), (turned, "start"), (turned, "cd")] {
            let more = format!("l := point hint((20, 25, -12))\n\
                l in boundary(left.on.it.side)\n\
                q := point hint((20, 125, 9))\nq in boundary(right.on.it.side)\n\
                r := point hint((30, 135, -7))\nr in boundary(right.on.it.side)\n");
            let doc = boards("", mirrored, &more)
                .replace("Prism(sq.f, from: -30mm, to: 0mm)", made);
            assert!(doc.contains(made));
            let doc = doc.replace("{near: body.near, far: body.far, ab: body.ab, cd: body.cd}",
                                  &format!("{{it: body.{face}}}"));
            let (e, sk) = solved(&doc);
            // how far a point of the board's own space is off the face
            let off = |p: [f64; 3]| match face {
                "cd" if made == drafted => p[1] - 40.0 - p[2] * 5f64.to_radians().tan(),
                "cd" => p[1].hypot(p[2]) - 40.0,
                "end" => p[2] - p[1] * 50f64.to_radians().tan(),
                _ => p[2],
            };
            assert!(off(stands(&sk, &e, "l")).abs() < 1e-7, "{made} {face}: {:?}",
                    stands(&sk, &e, "l"));
            for n in ["q", "r"] {
                let mut p = stands(&sk, &e, n);
                p[1] -= 100.0;
                p[axis] = -p[axis];
                assert!(off(p).abs() < 1e-7, "{mirrored}: {made} {face} {n}: {p:?}");
            }
        }
    }
}

/// What a curve sweeps inside a component is drawn on there, mirrored or not; from outside a
/// mirrored one it is refused, and never read where the part is not.
#[test]
fn a_curved_side_is_drawn_on_inside_its_component() {
    let doc = |more: &str| format!("unit mm
use std
use std.solids
component Disc() gives (f: face) {{
  in std.top {{
    o := point
    fix((5, 6)) o
    rim := circle(o)
    radius(20mm) rim
    f := face(rim)
  }}
}}
component Boss() gives (body: solid, z: point, on: group) {{
  d := Disc()
  body := solid(std.solids.Prism(d.f, from: 0mm, to: 3mm))
  in std.front {{ z := point hint((26, 2)) }}
  z in boundary(body.rim.side)
  z distance(2mm, along: v) std.front.origin
  on := {{rim: body.rim}}
}}
left := Boss()
right := Boss() mirrored(side)
{more}
");
    // (a part's point as the document reads it, the image's where it is mirrored)
    let (e, sk) = solved(&doc("q := point hint((26, 7, 2))\nq in boundary(left.on.rim.side)\n\
        l := point hint((26, 0, 2))\nl coincident left.z\n\
        r := point hint((-26, 0, 2))\nr coincident right.z"));
    let x = 5.0 + 364f64.sqrt();
    for (n, x) in [("l", x), ("r", -x)] {
        assert!((stands(&sk, &e, n)[0] - x).abs() < 1e-7, "{n}: {:?}", stands(&sk, &e, n));
    }
    let q = stands(&sk, &e, "q");
    assert!(((q[0] - 5.0).hypot(q[1] - 6.0) - 20.0).abs() < 1e-7, "{q:?}");
    refused(&doc("q := point hint((-26, 7, 2))\nq in boundary(right.on.rim.side)"), "E040",
            "draw on it inside the component", "boundary(right.on.rim.side)");
}

/// The ends of a partial turn are flat faces, and a curve is marked on one as on any.
#[test]
fn a_curve_is_marked_on_the_start_of_a_turn() {
    let inside = "  repeat 2 as i { repeat 2 as j { m[i].score[j] in body.start } }\n";
    let doc = boards(inside, "side", "").replace("Prism(sq.f, from: -30mm, to: 0mm)",
        "Revolution(sq.f, about: sq.ab, from: 0deg, to: 50deg)")
        .replace("{near: body.near, far: body.far, ab: body.ab, cd: body.cd}", "{it: body.start}");
    let (_, _, v) = judged(&doc);
    assert_eq!(v.len(), 8);
    for v in &v {
        assert_eq!(v.holds(), Some(true), "{}", line(v));
    }
}

/// A face given by its corners has a side for each straight run between them, `close0` on, which a
/// curve is stated to lie on as it is claimed to; and one there is none of is refused by both.
#[test]
fn a_face_of_corners_sides_are_read_by_their_names() {
    let doc = |said: &str| format!("unit mm
use std
use std.solids
in std.top {{
  a := point
  b := point
  c := point
  d := point
  fix((0, 0)) a
  fix((60, 0)) b
  fix((60, 40)) c
  fix((0, 40)) d
  f := face(a, b, c, d, -> close)
  body := solid(std.solids.Prism(f, from: 0mm, to: 30mm))
}}
in std.front {{
  s1 := point
  s2 := point
  fix((5, 5)) s1
  fix((55, 5)) s2
  score := line(s1, s2)
}}
{said}
");
    for said in ["score in body.close0", "claim score in body.close0"] {
        assert_eq!(verdict(&doc(said)).holds(), Some(true), "{said}");
    }
    let (e, sk) = solved(&doc("q := point hint((50, 5, 5))\nq in boundary(body.close1.side)"));
    assert!((stands(&sk, &e, "q")[0] - 60.0).abs() < 1e-9);
    assert_eq!(verdict(&doc("claim score in body.close2")).holds(), Some(false));
    for said in ["score in body.ab", "claim score in body.ab"] {
        refused(&doc(said), "E040", "`body.ab` names no face", "body.ab");
        refused(&doc(said), "E040", "`close0`, `close1`, `close2`, `close3`", "body.ab");
    }
    refused(&plate("claim score in body.abc"), "E040", "`ab`, `bc`, `cd`, `da`", "body.abc");
}

/// A mark is of the solid it is stated of: a copy a motion carries (#1056) is the same solid with
/// none, so a part of its own; and what lays the curve there is no set the drawing draws.
#[test]
fn a_carried_copy_of_a_marked_part_is_not_marked() {
    let doc = |said: &str| format!("unit mm
use std
use std.solids
use std.motion (slides)
in std.top {{
  a := point
  b := point
  c := point
  d := point
  fix((0, 0)) a
  fix((60, 0)) b
  fix((60, 40)) c
  fix((0, 40)) d
  body := solid(std.solids.Prism(face(a, b, c, d, -> close), from: 0mm, to: 3mm))
}}
lift := frame
lift slides(360mm) std.z
up := body at(under: lift) 7deg
v := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0))) hint(origin: (0, 0, 9))
in v {{
  p := point
  q := point
  fix((5, 5)) p
  fix((55, 5)) q
  score := line(p, q)
}}
{said}
");
    let (_, sk, v) = judged(&doc("score in body.near"));
    assert_eq!(v[0].holds(), Some(true), "{}", line(&v[0]));
    assert!(sk.set_uses.is_empty());
    let a = assembly(&sk);
    let ((one, marks), (two, none)) = (ends(&a, "body"), ends(&a, "up"));
    assert!(one != two && marks.len() == 1 && none.is_empty());
    assert_eq!(a.uses.iter().find(|u| u.name == "up").unwrap().placement.o, [0.0, 0.0, 7.0]);
    refused(&doc("score in up.near"), "E040", "what a motion sweeps is not", "up.near");
}

/// Two components, each a box with a line in a plane its own statements place on the box's first
/// side, `A` stating it on `a` and `B` on `b`; `A` stands twice, once mirrored.
fn two_boxes(a: &str, b: &str, more: &str) -> String {
    let boxed = |name: &str, face: &str, given: &str| format!("component {name}() gives (score: line{given}) {{
  sq := Outline()
  body := solid(std.solids.Prism(sq.f, from: 0mm, to: 30mm))
  h := point
  h distance(0mm, along: std.x) std.origin
  h distance(0mm, along: std.y) std.origin
  h distance(0mm, along: std.z) std.origin
  pl := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 0, 1)))
  pl.origin coincident h
  pl.u parallel(sense: same) std.x
  pl.v parallel(sense: same) std.z
  in pl {{
    g := point
    k := point
    fix((5, 5)) g
    fix((55, 5)) k
    score := line(g, k)
  }}
  score in body.{face}
}}
");
    let given = if more.contains(".wall") { ", wall: face" } else { "" };
    format!("{BOARD}{}{}x := A()\ny := A() mirrored(side)\nz := B()\n{more}\n", boxed("A", a, given),
            boxed("B", b, ""))
}

/// A curve stated on a face the drawing holds it off is the one statement said to be wrong, and how
/// far off it is: not what places its plane, nor a curve on its own face in another component.
#[test]
fn one_curve_held_off_its_face_is_the_only_statement_refused() {
    let said = |src: &str| -> Vec<(String, String)> {
        let (prog, errs, _) = gcs_core::library::parse_linked(src);
        assert!(errs.is_empty(), "{errs:?}");
        let e = gcs_core::program::elaborate(&prog);
        e.errors().map(|d| (d.span.slice(prog.text()).to_string(),
                            format!("{} {}", d.code.as_str(), d.message))).collect()
    };
    assert!(said(&two_boxes("ab", "ab", "")).is_empty());
    let wrong = said(&two_boxes("cd", "ab", ""));
    assert_eq!(wrong.len(), 1, "{wrong:?}");
    let (at, why) = &wrong[0];
    assert_eq!(at, "score in body.cd");
    assert!(why.starts_with("E040 `x.score` is held 40 mm off `x.body.cd` by the rest of the \
                             drawing (and 1 more"), "{why}");
    assert_eq!(said(&two_boxes("cd", "cd", "")).len(), 2);
    // and where it is something else that does not hold, that is all there is to say
    let broken = "p := point\nfix((0, 0, 0)) p\nq := point hint((3, 0, 0))\nfix((3, 0, 0)) q\n\
                  r := point hint((1, 1, 0))\nr distance(1) p\nr distance(1) q";
    assert!(said(&two_boxes("ab", "ab", broken)).is_empty());
    let one = said(&two_boxes("ab", "cd", broken));
    assert!(one.iter().all(|(at, _)| !at.contains("body.ab")), "{one:?}");
}

/// A curve in a set of faces is in the face it holds: stated and claimed, in a mirrored instance
/// and from outside one, and refused where the set holds no one surface.
#[test]
fn a_set_of_faces_is_the_face_it_holds() {
    let wall = "a in body.faces; a perpendicular std.y";
    let one = |more: &str, inside: &str| two_boxes("ab", "ab", more)
        .replacen("  score in body.ab\n", inside, 1);
    let own = |set: &str, said: &str| one("", &format!("  wall := {{ a | {set} }}\n  {said}\n"));
    let near = format!("{wall}; h in a");
    for (src, claim) in [
        (own(&near, "score in wall"), false),
        (own(&near, "claim score in wall"), true),
        (one("x.score in x.wall\ny.score in y.wall", &format!("  wall := {{ a | {near} }}\n")), false),
    ] {
        let (_, sk, v) = judged(&src);
        let on: Vec<_> = v.iter().filter(|v| !v.on.name.starts_with('z')).collect();
        assert_eq!(on.len(), 2, "{src}");
        assert!(on.iter().all(|v| v.holds() == Some(true) && v.on.claim == claim), "{src}");
        let marks: usize = (0..sk.solids.len()).map(|i| sk.marks_on(i).count()).sum();
        assert_eq!(marks, if claim { 1 } else { 3 });
    }
    let refused = |src: &str| -> Vec<String> {
        let (prog, errs, _) = gcs_core::library::parse_linked(src);
        assert!(errs.is_empty(), "{errs:?}");
        let e = gcs_core::program::elaborate(&prog);
        e.errors().map(|d| format!("{} {}", d.code.as_str(), d.message)).collect()
    };
    let far = refused(&own(&format!("{wall}; a not in body.ab"), "score in wall"));
    assert!(far.len() == 1 && far[0].contains("held 40 mm off `x.body.cd`"), "{far:?}");
    let several = refused(&own(wall, "score in wall"));
    assert!(several.len() == 1 && several[0].starts_with("E040 the faces of `x.wall` lie on more \
            than one surface"), "{several:?}");
}

/// A body a file gives has faces a curve is claimed on, by a set of them; none is laid on one, and
/// no name nobody can write is said.
#[test]
fn a_curve_is_claimed_on_a_face_of_a_given_body() {
    use crate::faces_queried::{read, GIVEN};
    let drawn = |said: &str| read(GIVEN, &format!(
"wall := {{ a | a in part.faces; a perpendicular std.y; std.origin in a }}
in std.front {{
  g := point\n  k := point\n  fix((5, 3)) g\n  fix((35, 3)) k\n  score := line(g, k)
  l := point\n  fix((45, 3)) l\n  long := line(g, l)
}}
{said}
"));
    let (_, e, diags) = drawn("claim score in wall\nclaim long in wall");
    assert!(diags.is_empty(), "{diags:?}");
    let e = crate::common::linked::solving(e);
    let v = gcs_core::solid::on_face::judge(&e.sketch);
    assert_eq!(v.iter().map(FaceVerdict::holds).collect::<Vec<_>>(), [Some(true), Some(false)]);
    assert!(v.iter().all(|v| !line(v).contains('#')), "{:?}", v.iter().map(line).collect::<Vec<_>>());
    let (_, _, diags) = drawn("score in wall");
    assert!(diags.len() == 1 && diags[0].message.contains("a body a file gives"), "{diags:?}");
}
