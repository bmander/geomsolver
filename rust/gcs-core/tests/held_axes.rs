//! An axis or a plane held by numbers in a definition's body is held in the frame the body stands
//! in (#1900), as a point drawn there and as the body's own `std` are: `fix(dir == …, origin == …)`
//! says in a seated instance what it says at the root, moved with the part.
use gcs_core::brep::props;
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::program::Elaborated;
use crate::common::linked::{build, solved};
use crate::common::{at, at_path, built, dir, ent, near, off_line, unit};

/// Where axis `n` stands and the way it runs.
fn axis(e: &Elaborated, n: &str) -> ([f64; 3], [f64; 3]) {
    let i = at_path(e, n).i();
    (e.sketch.axes[i].a.map(|p| e.sketch.params[p as usize].value), dir(&e.sketch, i))
}

/// A frame's pose, turned off every axis and moved.
const U: [f64; 3] = [0.6, 0.8, 0.0];
const V: [f64; 3] = [-0.48, 0.36, 0.8];
const N: [f64; 3] = [0.64, -0.48, 0.6];
const O: [f64; 3] = [10.0, -20.0, 5.0];

fn turned(p: [f64; 3]) -> [f64; 3] {
    [0, 1, 2].map(|k| p[0] * U[k] + p[1] * V[k] + p[2] * N[k])
}

fn image(p: [f64; 3]) -> [f64; 3] {
    let t = turned(p);
    [0, 1, 2].map(|k| O[k] + t[k])
}

/// The definition `Part` of `body`, once at the root as `a` and once in a frame at the pose, as
/// `b`: nothing free, no row to spare.
fn placed(body: &str) -> Elaborated {
    let mut e = solved(&format!("\
unit mm
use std
component Part() {{
{body}
}}
a := Part()
in (f := frame) {{
  b := Part()
}}
fix(dir == ({}, {}, {})) f.u
fix(dir == ({}, {}, {})) f.v
fix(origin == ({}, {}, {})) f
", U[0], U[1], U[2], V[0], V[1], V[2], O[0], O[1], O[2]));
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert_eq!((d.dof, d.over.len(), d.geometric_dependency), (0, 0, 0), "{body}");
    e
}

/// `b`'s axis `n` is the line `a`'s is, moved with the frame, and runs the way it does.
fn moves(e: &Elaborated, n: &str) {
    let ((pa, da), (pb, db)) = (axis(e, &format!("a.{n}")), axis(e, &format!("b.{n}")));
    let want = turned(unit(da));
    assert!((0..3).all(|k| near(db[k], want[k])), "{n} runs {db:?}, not {want:?}");
    let off = off_line(image(pa), pb, db);
    assert!(off < 1e-7, "{n} stands {off} off");
}

/// The issue's pin: a cross hole held in the body, once drawn in place and once seated.
fn pin(hole: &str) -> Elaborated {
    solved(&format!("\
unit mm
use std
use std.sets
use std.solids
use std.place (seats)
component Pin() gives (p: point) {{
  in std.top {{ k := radius(4mm) circle(center: std.top.origin) }}
  p := fix((0mm, 0mm, 5mm)) point
  {hole}
  construction rod := solid(std.solids.Prism(face(k), from: 0mm, to: 20mm))
  body := solid({{ q | q in rod; q not in std.sets.Cylinder(hole, r: 1mm) }})
}}
a := Pin()
b := Pin()
b seats(turn: 0deg, up: std.x, east: std.z) std.origin
"))
}

#[test]
fn a_seated_pin_keeps_its_cross_hole() {
    for hole in ["hole := fix(dir == (0, 1, 0), origin == (0mm, 0mm, 5mm)) axis",
                 "hole := fix(dir == (0, 1, 0)) axis\n  p in hole"] {
        let e = pin(hole);
        let volume = |n: &str| props::volume(&built(&e, n).0.solid);
        let (a, b) = (volume("a.body"), volume("b.body"));
        assert!((a - 980.375).abs() < 1e-3, "{a}");
        assert!((a - b).abs() < 1e-6 * a, "{hole}: {b} against {a}");
        let (at_hole, runs) = axis(&e, "b.hole");
        // as `hole parallel(sense: same) std.y` runs there, through the point beside it
        assert!((0..3).all(|k| near(runs[k], [0.0, -1.0, 0.0][k])), "{runs:?}");
        assert!(off_line(at(&e, "b.p"), at_hole, runs) < 1e-9);
    }
}

#[test]
fn an_axis_held_whole_moves_with_its_part() {
    let e = placed("  t := fix(dir == (2, 1, -2), origin == (3mm, 4mm, 5mm)) axis
  s := fix(dir == (0, 0, 1), origin == (0, 0, 0)) axis");
    moves(&e, "t");
    moves(&e, "s");
    let (p, d) = axis(&e, "b.t");
    assert!(off_line(image([3.0, 4.0, 5.0]), p, d) < 1e-7);
}

#[test]
fn a_direction_held_alone_is_the_frames() {
    let e = placed("  p := fix((3mm, 4mm, 5mm)) point
  t := fix(dir == (0, -3, 4)) axis
  p in t");
    moves(&e, "t");
}

#[test]
fn a_place_held_alone_is_the_frames_and_nearest_its_origin() {
    // the place is the point nearest the origin, so the axis runs square to it: one turn is left,
    // and the line through a second point takes it
    let e = placed("  t := fix(origin == (0mm, 0mm, 5mm)) axis hint(dir: (1, 0, 0))
  t perpendicular std.y");
    // which of its two ways it runs nothing says
    let (p, d) = axis(&e, "b.t");
    assert!(off_line(image([0.0, 0.0, 5.0]), p, d) < 1e-7);
    assert!((0..3).all(|k| near(d[k].abs(), U[k].abs())), "{d:?}");
    // at the origin a place says nothing of the way it runs
    let mut e = solved("\
unit mm
use std
component Part() {
  t := fix(origin == (0mm, 0mm, 0mm)) axis
  t parallel(sense: same) std.y
}
in (f := frame) { b := Part() }
fix(dir == (0, 0, 1)) f.u
fix(dir == (1, 0, 0)) f.v
fix(origin == (7, 8, 9)) f
");
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
    let (p, d) = axis(&e, "b.t");
    assert!((0..3).all(|k| near(d[k], [1.0, 0.0, 0.0][k])), "{d:?}");
    assert!(off_line([7.0, 8.0, 9.0], p, d) < 1e-7);
}

#[test]
fn numbers_held_one_at_a_time_are_the_frames() {
    let e = placed("  t := axis hint(dir: (0, 1, 0))
  fix(dir.x == 0, dir.z == 0) t
  fix(origin.x == 2mm) t
  fix(origin.z == 5mm) t");
    moves(&e, "t");
    let (p, d) = axis(&e, "b.t");
    assert!(off_line(image([2.0, 0.0, 5.0]), p, d) < 1e-7);
    // two ways are left it to run, and its hint, the frame's as they are, says which
    for way in ["0, 1, 0", "0, -1, 0", "0.1, -2, 0"] {
        moves(&placed(&format!("  t := axis hint(dir: ({way}))
  fix(dir.x == 0, dir.z == 0, origin.x == 2mm, origin.z == 5mm) t")), "t");
    }
}

#[test]
fn a_mirrored_part_in_a_frame_is_refused_its_axis_alone() {
    let e = build("\
unit mm
use std
component Part() {
  t := fix(dir == (0, 1, 0), origin == (0mm, 0mm, 5mm)) axis
}
in (f := frame) { b := Part() mirrored(front) }
fix(dir == (0, 1, 0)) f.u
fix(dir == (0, 0, 1)) f.v
fix(origin == (7, 8, 9)) f
");
    let said: Vec<&str> = e.diags.iter().map(|d| d.code.as_str()).collect();
    assert_eq!(said, ["E112"], "{:?}", e.diags);
}

#[test]
fn a_plane_held_in_a_body_stands_in_its_frame() {
    let e = placed("  q := plane
  fix(origin == (1mm, 2mm, 3mm)) q
  fix(dir == (0, 1, 0)) q.u
  fix(dir == (0, 0, 1)) q.v
  c := fix((4mm, 6mm)) point in q");
    let (a, b) = (at(&e, "a.c"), at(&e, "b.c"));
    assert!((0..3).all(|k| near(a[k], [1.0, 6.0, 9.0][k])), "{a:?}");
    assert!((0..3).all(|k| near(b[k], image(a)[k])), "{b:?}");
}

#[test]
fn an_axis_of_a_part_within_a_part_moves_with_both() {
    let src = |outer: &str| format!("\
unit mm
use std
use std.place (seats)
component Inner() gives (t: axis) {{
  t := fix(dir == (0, 1, 0), origin == (0mm, 0mm, 5mm)) axis
  o := point
  o coincident std.origin
}}
component Outer() gives (i: group) {{
  i := Inner()
  j := Inner()
  j seats(turn: 90deg, up: std.x, east: std.z) std.origin
  q := fix((1mm, 2mm, 3mm)) point
}}
a := Outer()
{outer}");
    let e = solved(&src("in (f := frame) { b := Outer() }
fix(dir == (0.6, 0.8, 0)) f.u
fix(dir == (-0.48, 0.36, 0.8)) f.v
fix(origin == (10, -20, 5)) f
"));
    moves(&e, "i.t");
    moves(&e, "j.t");
}

#[test]
fn a_blocks_axes_move_with_their_part() {
    let e = placed("  repeat 3 as k {
    t := fix(dir == (0, 1, 0), origin == (5mm * k, 0mm, 5mm)) axis
  }");
    for k in 0..3 {
        moves(&e, &format!("t[{k}]"));
    }
}

#[test]
fn an_axis_outside_a_body_is_held_in_the_world() {
    // at the root, and in an instance that stands in no frame, the numbers held are the axis's own
    // and it is no unknown; and a frame nothing places or reads is the world, freeing nothing
    let mut e = solved("\
unit mm
use std
component Part() {
  t := fix(dir == (0, 1, 0), origin == (0mm, 0mm, 5mm)) axis
}
a := Part()
in (f := frame) { c := Part() }
t := fix(dir == (0, 1, 0), origin == (0mm, 0mm, 5mm)) axis
");
    let (at, dir) = axis(&e, "c.t");
    let off = [at[0], at[1], at[2] - 5.0, dir[0], dir[1] - 1.0, dir[2]];
    assert!(off.iter().all(|v| v.abs() < 1e-9), "{at:?} {dir:?}");
    for n in ["t", "a.t"] {
        assert_eq!(axis(&e, n), ([0.0, 0.0, 5.0], [0.0, 1.0, 0.0]), "{n}");
        let r = &e.sketch.axes[ent(&e, n).i()];
        assert!(r.d.iter().chain(&r.a).all(|&p| e.sketch.params[p as usize].fixed), "{n}");
    }
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
}

#[test]
fn an_axis_handed_to_a_part_keeps_the_frame_it_was_declared_in() {
    // as a point's numbers are where the point is drawn, whoever holds them
    let e = solved("\
unit mm
use std
component Holds(t: axis) {
  fix(dir == (0, 1, 0), origin == (0mm, 0mm, 5mm)) t
  o := point
  o coincident std.origin
}
w := axis
in (f := frame) { b := Holds(w) }
fix(dir == (0, 0, 1)) f.u
fix(dir == (1, 0, 0)) f.v
fix(origin == (7, 8, 9)) f
");
    assert_eq!(axis(&e, "w"), ([0.0, 0.0, 5.0], [0.0, 1.0, 0.0]));
}

#[test]
fn an_axis_held_two_ways_in_a_seated_body_is_said_by_its_own_name() {
    let e = build("\
unit mm
use std
component Part() {
  t := axis
  fix(dir == (0, 1, 0)) t
  fix(dir == (0, 0, 1)) t
}
in (f := frame) { b := Part() }
");
    let said: Vec<&str> = e.diags.iter().filter(|d| d.code.as_str() == "E031")
        .map(|d| d.message.as_str()).collect();
    assert_eq!(said.len(), 2, "{:?}", e.diags);
    let held = "`dir.y` and `dir.z` of `b.t` are held";
    assert!(said.iter().all(|m| m.starts_with(held)), "{said:?}");
}

#[test]
fn a_part_turned_half_round_keeps_the_way_its_axis_runs() {
    // where the frame turns the axis against the way it starts, the numbers still say its sense
    for u in ["(-1, 0, 0)", "(1, 0, 0)"] {
        for v in ["(0, -1, 0)", "(0, 0, -1)", "(0, 1, 0)"] {
            for d in ["(0, 1, 0)", "(0, 0, 1)", "(1, 0, 0)", "(-1, 0, 0)"] {
                let e = solved(&format!("\
unit mm
use std
component Part() gives (w: point) {{
  t := fix(dir == {d}, origin == (1mm, 2mm, 3mm)) axis
  w := fix((1mm, 2mm, 3mm)) point
  o := fix((0, 0, 0)) point
  e := fix({d}) point
}}
in (f := frame) {{ b := Part() }}
fix(dir == {u}) f.u
fix(dir == {v}) f.v
fix(origin == (7, 8, 9)) f
"));
                let (p, runs) = axis(&e, "b.t");
                let (o, end) = (at(&e, "b.o"), at(&e, "b.e"));
                assert!((0..3).all(|k| near(runs[k], end[k] - o[k])), "{u} {v} {d}: {runs:?}");
                assert!(off_line(at(&e, "b.w"), p, runs) < 1e-7, "{u} {v} {d}");
            }
        }
    }
}
