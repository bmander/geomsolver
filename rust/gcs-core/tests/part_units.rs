//! **A part's file keeps its own unit** (#61, [0.383]): a number with no unit on it is one of the
//! unit of the file it is written in, whatever the drawing using the file is in; and one of a file
//! in another unit is refused where a length is wanted, naming where it is said.

use gcs_core::model::EntKind;
use gcs_core::program::{elaborate, Elaborated};
use gcs_core::{library, modules, solve, syntax};

type Files<'a> = &'a [(&'a str, &'a str)];

fn made(text: &str, files: Files) -> Elaborated {
    let (mut p, errs) = syntax::parse(text);
    assert!(errs.is_empty(), "{errs:?}");
    let linked = modules::link(&mut p, &mut |name| {
        files.iter().find(|(n, _)| *n == name).map(|(_, t)| t.to_string())
            .or_else(|| library::resolve(name))
    });
    assert!(linked.is_empty(), "{linked:?}");
    elaborate(&p)
}

fn solved(text: &str, files: Files) -> Elaborated {
    let mut e = made(text, files);
    let codes: Vec<_> = e.diags.iter().map(|d| (d.code.as_str(), &d.message)).collect();
    assert!(e.ok(), "{codes:?}");
    let r = solve::solve(&mut e.sketch, Default::default());
    assert!(r.success, "{}", r.message);
    e
}

/// The one refusal, whole.
fn refused(text: &str, files: Files) -> String {
    let e = made(text, files);
    let said: Vec<_> = e.diags.iter()
        .map(|d| format!("{} {}", d.code.as_str(), d.message)).collect();
    assert_eq!(said.len(), 1, "{said:?}");
    said[0].clone()
}

fn near(got: f64, want: f64) {
    assert!((got - want).abs() <= 1e-9 * want.abs().max(1.0), "{got} and not {want}");
}

/// The volume of the solid `name`, in the drawing's unit cubed.
fn volume(e: &Elaborated, name: &str) -> f64 {
    let s = e.map.ent_named(name).expect("the solid");
    assert_eq!(s.kind, EntKind::Solid);
    e.sketch.evaluated_solid(s.i(), gcs_core::solid::ApproximationPolicy::Report).unwrap().volume()
}

/// How far `b` is from `a`, in the drawing's unit.
fn apart(e: &Elaborated, a: &str, b: &str) -> f64 {
    let at = |n: &str| e.sketch.world_point(e.map.ent_named(n).expect(n).i());
    gcs_core::space::norm(gcs_core::space::sub(at(a), at(b)))
}

/// A bar `w` by `t` and `long`, 10 by 4 and 100 of the file's unit where the call leaves them out.
const BAR: &str = "\
use std
use std.place (horizontal, vertical)
use std.solids
component Bar(w: Length = 10, t: Length = 4, long: Length = 100) {
  in std.front {
    a := point hint((0, 0))
    b := point hint((8, 0))
    c := point hint((8, 3))
    d := point hint((0, 3))
    ab := line(a, b); bc := line(b, c); cd := line(c, d); da := line(d, a)
    a coincident std.front.origin
    horizontal ab; vertical bc; horizontal cd; vertical da
    a distance(w) b
    b distance(t) c
  }
  bar := solid(std.solids.Prism(face(ab, bc, cd, da), from: 0, to: long))
}
";

const INCH: f64 = 25.4;

#[test]
fn a_ten_millimetre_bar_in_a_drawing_in_inches() {
    let bar = format!("unit mm\n{BAR}");
    for file in [bar.as_str(), BAR] {
        let e = solved("unit in\nuse bars (Bar)\nb := Bar()\n", &[("bars", file)]);
        near(volume(&e, "b.bar"), 10.0 * 4.0 * 100.0 / INCH.powi(3));
    }
}

#[test]
fn an_inch_part_in_a_drawing_in_millimetres() {
    let e = solved("unit mm\nuse bars (Bar)\nb := Bar()\n",
                   &[("bars", &format!("unit in\n{BAR}"))]);
    near(volume(&e, "b.bar"), 10.0 * 4.0 * 100.0 * INCH.powi(3));
}

#[test]
fn a_number_handed_across_the_call_is_the_callers() {
    let bar = [("bars", BAR)];
    let e = solved("unit in\nuse bars (Bar)\nb := Bar(w: 2, long: 3)\n", &bar);
    near(volume(&e, "b.bar"), 2.0 * (4.0 / INCH) * 3.0);
    let e = solved("unit in\nuse bars (Bar)\nw := 2\nb := Bar(w: w, long: w + 1)\n", &bar);
    near(volume(&e, "b.bar"), 2.0 * (4.0 / INCH) * 3.0);
}

/// The plane a step is measured in is a name and no number of the file's: a millimetre part whose
/// outline steps along a turned plane is itself in a drawing in inches.
#[test]
fn a_step_in_a_plane_of_its_own_is_its_files() {
    let part = "unit mm\nuse std\ncomponent Notch() {\n  in std.front {\n    \
        o := fix((0, 0)) point\n    t := fix((3, 4)) point\n    axes := std.Turned(o, t)\n    \
        way := line(o, t) -> step(dv: 5, from: axes.axes) (up := line) ->\n      \
        (back := line) -> close\n  }\n}\n";
    for unit in ["mm", "in"] {
        let e = solved(&format!("unit {unit}\nuse notches (Notch)\nn := Notch()\n"),
                       &[("notches", part)]);
        let up = &e.sketch.lines[e.map.ent_named("n.up").expect("the step").i()];
        let at = |p: u32| e.sketch.world_point(p as usize);
        let long = gcs_core::space::norm(gcs_core::space::sub(at(up.p1), at(up.p2)));
        near(long, 5.0 / if unit == "in" { INCH } else { 1.0 });
    }
}

const DIMS: &str = "unit mm\nbore := 10\nwall := 2\nteeth := 12\nlength := 30mm\n";

/// A segment in an inch drawing `d` long.
fn across(d: &str) -> String {
    format!("unit in\nuse std\nuse std.place (horizontal)\nuse dims\nin std.front {{\n  a := point hint((0, 0))\n  \
             b := point hint((1, 0))\n  a coincident std.front.origin\n  horizontal line(a, b)\n  \
             a distance({d}) b\n}}\n")
}

#[test]
fn a_plain_number_of_a_file_in_another_unit_is_no_length() {
    let dims = [("dims", DIMS)];
    let bore = "`bore := 10`, line 2 of `dims`,";
    for d in ["dims.bore", "2 * dims.bore", "dims.bore + 1", "dims.bore / dims.wall"] {
        let said = refused(&across(d), &dims);
        assert!(said.starts_with("E103") && said.contains(bore), "{d}: {said}");
        assert!(!said.contains('#'), "{said}");
    }
    // by a name of the drawing's, and as an argument
    let named = across("w").replace("in std.front {", "w := dims.bore\nin std.front {");
    assert!(refused(&named, &dims).contains(bore));
    let typed = across("w")
        .replace("in std.front {", "param w: Length := dims.bore\nin std.front {");
    assert!(made(&typed, &dims).diags.iter().any(|d| d.message.contains(bore)));
    let files = [("dims", DIMS), ("bars", BAR)];
    let said = refused("unit in\nuse dims\nuse bars (Bar)\nb := Bar(w: dims.bore)\n", &files);
    assert!(said.contains(bore), "{said}");
}

#[test]
fn a_count_a_ratio_and_a_length_of_another_file_are_what_they_are() {
    let dims = [("dims", DIMS)];
    let long = |d: &str, files: Files| apart(&solved(&across(d), files), "a", "b");
    near(long("dims.length", &dims), 30.0 / INCH);
    near(long("dims.teeth * 2mm", &dims), 24.0 / INCH);
    near(long("dims.bore / dims.wall * 1in", &dims), 5.0);
    near(long("if(dims.teeth + 1 > 12, 3, 4)", &dims), 3.0);
    // two files of the one unit are as one
    near(long("2 * dims.bore", &[("dims", "unit in\nbore := 3\n")]), 6.0);
}

#[test]
fn a_function_of_numbers_reads_its_own_files_unit() {
    let f = "unit mm\ncomponent added(w: Length, by: Length = 10) := w + by\n";
    let e = made(&across("dims.added(2)"), &[("dims", f)]);
    if e.ok() {
        near(apart(&solved(&across("dims.added(2)"), &[("dims", f)]), "a", "b"), 2.0 + 10.0 / INCH);
    } else {
        panic!("{:?}", e.diags.iter().map(|d| &d.message).collect::<Vec<_>>());
    }
}

#[test]
fn a_part_is_the_size_used_that_it_is_opened() {
    // the only unit named is the preview's: opened by itself the bar is ten inches wide, and used
    let shown = format!("{BAR}preview {{\n  unit in\n  b := Bar()\n}}\n");
    let e = solved("unit mm\nuse bars (Bar)\nb := Bar()\n", &[("bars", &shown)]);
    near(volume(&e, "b.bar"), 4000.0 * INCH.powi(3));
    // the file's own line is what it is in, whatever its preview shows it in
    let own = format!("unit mm\n{BAR}preview {{\n  unit in\n  b := Bar()\n}}\n");
    let e = solved("unit in\nuse bars (Bar)\nb := Bar()\n", &[("bars", &own)]);
    near(volume(&e, "b.bar"), 4000.0 / INCH.powi(3));
}

/// What stands alone as a name is read as the name it is, in a part's file as in any: a word's
/// argument handed to another word, a place given whole, a point's seed at a call.
#[test]
fn a_name_alone_in_a_part_is_the_name_it_is() {
    let part = "\
unit mm
use std
at := {x: 12, y: 5}
b beyond(d) a := {
  a distance(d, along: u) b
  a distance(0, along: v) b
}
b past(d) a := {
  b beyond(d) a
}
component Held(on: plane, p: point in on) {
  in on {
    q := point
    fix(at) q
    r := point hint((20, 5))
    r past(3) q
    s := point hint((30, 5))
    s past(4) r
  }
}
";
    let e = solved("unit in\nuse std\nuse held (Held)\nh := Held(std.front, p: hint((25, 5)))\n",
                   &[("held", part)]);
    let q = e.sketch.world_point(e.map.ent_named("h.q").unwrap().i());
    near(gcs_core::space::norm(q), 13.0 / INCH);
    near(apart(&e, "h.q", "h.r"), 3.0 / INCH);
    near(apart(&e, "h.r", "h.s"), 4.0 / INCH);
    // the call's own, where the drawing says it is
    near(gcs_core::space::norm(e.sketch.world_point(e.map.ent_named("h.p").unwrap().i())),
         650.0f64.sqrt());
}

#[test]
fn std_takes_its_callers_unit_where_it_names_none() {
    let line = |unit: &str| format!("unit {unit}\nuse std\nuse std.place (horizontal)\nin std.front {{\n  \
        a := point hint((0, 0))\n  b := point hint((1, 0))\n  a coincident std.front.origin\n  \
        horizontal line(a, b)\n  a distance(3) b\n}}\n");
    for unit in ["mm", "in"] {
        near(apart(&solved(&line(unit), &[]), "a", "b"), 3.0);
    }
}
