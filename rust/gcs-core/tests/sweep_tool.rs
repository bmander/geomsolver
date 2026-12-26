//! **Sweep** (#243 L10): a click inside a region and one on a path write the face, the frame along
//! the path and the solid the face sweeps carried by it, as one splice (`edit::sweep`).  The path is
//! the edge clicked and every line and arc that goes on from it along one tangent; the frame's home
//! is where the section's plane crosses it.  Each volume is Pappus's: a section square to its path
//! sweeps its area times its centroid's way.

use gcs_core::edit::{self, Edit, Kind};
use gcs_core::model::EntRef;
use gcs_core::overview::region::{region_at, written};
use gcs_core::program::Elaborated;
use gcs_core::syntax::BodyWord;
use std::f64::consts::PI;
use crate::common::gestures::build;

/// In plan a line, a quarter turn to the left about R25, a line on from it and one square to that,
/// and a spline and a circle by themselves.  On the side, where the path starts, a ring about (3, 5);
/// and one more on a plane across the far end of the run.
const DRAWN: &str = "unit mm
use std
use std.solids (cut, union)
in std.top {
  a := point
  fix((0, 0)) a
  b := point
  fix((20, 0)) b
  c := point
  fix((20, 25)) c
  d := point
  fix((45, 25)) d
  e := point
  fix((45, 45)) e
  g := point
  fix((60, 45)) g
  l0 := line(a, b)
  k1 := arc(center: c, start: b, end: d)
  l2 := line(d, e)
  l3 := line(e, g)
  s1 := point
  fix((0, 30)) s1
  s2 := point
  fix((-20, 50)) s2
  s3 := point
  fix((-60, 50)) s3
  curvy := spline(a, s1, s2, s3)
  o1 := point
  fix((100, 0)) o1
  round := circle(center: o1)
  radius(5) round
}
in std.side {
  o := point
  fix((3, 5)) o
  k := circle(center: o)
  radius(4) k
  h := circle(center: o)
  radius(2) h
}
far := plane
fix(origin == (45mm, 45mm, 0mm)) far
fix(dir == (1, 0, 0)) far.u
fix(dir == (0, 0, 1)) far.v
in far {
  p := point
  fix((0, 0)) p
  j := circle(center: p)
  radius(4) j
}
";

/// The region around `at` on `plane` swept along the edge called `path`.
fn sweep(e: &Elaborated, plane: &str, at: (f64, f64), path: EntRef,
         with: Option<(BodyWord, &str)>) -> Edit {
    let i = e.map.ent_named(plane).unwrap().i();
    let r = region_at(&e.sketch, Some(i), at, 0.05).unwrap().unwrap();
    let (outer, holes) = written(&e.map, &r).unwrap();
    edit::sweep(&e.program, &e.map, &e.sketch, &outer, &holes, path, with)
}

fn named(e: &Elaborated, n: &str) -> EntRef {
    e.map.ent_named(n).unwrap_or_else(|| panic!("no `{n}`"))
}

/// What the edit wrote, past `src`.
fn tail<'a>(out: &'a Edit, last: &str) -> &'a str {
    assert_eq!((out.refused.as_deref(), out.kind), (None, Kind::Structural));
    &out.text[out.text.rfind(last).unwrap() + last.len()..]
}

/// The exact volume of `name` in `src`, solved, in mm³, against `want`.
fn exact(src: &str, name: &str, want: f64) {
    exact_to(src, name, want, 1e-9);
}

fn exact_to(src: &str, name: &str, want: f64, within: f64) {
    let e = build(src);
    let s = e.sketch.exact_solid(named(&e, name).i()).unwrap_or_else(|x| panic!("{x}\n{src}"));
    let got = gcs_core::brep::props::volume(&s.brep) / s.mm.powi(3);
    assert!((got / want - 1.0).abs() < within, "{got}, not {want}");
}

/// The way of a centroid 3 mm inside the turn: the two straights and a quarter of R22.
const WAY: f64 = 40.0 + 11.0 * PI;

/// Any link clicked is the whole run, up to where it turns a corner: the ring along it.
#[test]
fn a_click_on_any_link_sweeps_the_run_it_is_of() {
    let e = build(DRAWN);
    let dof = crate::common::dof(&mut e.sketch.clone());
    let mut texts = Vec::new();
    for link in ["l0", "k1", "l2"] {
        let out = sweep(&e, "std.side", (6.0, 5.0), named(&e, link), None);
        assert_eq!(tail(&out, "radius(4) j\n}\n"), "f0 := face(k, holes: h)\nroute := l0 -> k1 -> l2\n\
            along := std.stations.Along(route, up: std.z)\nparam s: Scalar over (0, 3)\n\
            b0 := solid({ p | some s: p in f0 at(under: along.f) s })\n");
        assert!(out.text.contains("\nuse std.stations\n"), "{}", out.text);
        assert_eq!(out.names, ["b0", "f0", "along"]);
        texts.push(out.text);
    }
    assert!(texts.windows(2).all(|w| w[0] == w[1]));
    exact(&texts[0], "b0", 12.0 * PI * WAY);
    assert_eq!(crate::common::dof(&mut build(&texts[0]).sketch), dof, "nothing drawn is moved or freed");
}

/// A section across the far end is carried back from there: the frame's home is that end.
#[test]
fn a_section_at_the_other_end_is_carried_from_there() {
    let e = build(DRAWN);
    let out = sweep(&e, "far", (0.0, 0.0), named(&e, "k1"), None);
    assert!(tail(&out, "radius(4) j\n}\n").contains("along := std.stations.Along(route, up: std.z, home: 3)\n"),
        "{}", out.text);
    exact(&out.text, "b0", 16.0 * PI * (40.0 + 12.5 * PI));
}

/// A chain the document names is the path by its name, its links written with none of their own.
#[test]
fn a_run_the_document_names_is_swept_by_its_name() {
    let src = DRAWN.replace("  l0 := line(a, b)\n  k1 := arc(center: c, start: b, end: d)\n  l2 := line(d, e)\n",
        "  way := line(a, b) -> arc(center: c, start: b, end: d) -> line(d, e)\n");
    let e = build(&src);
    let out = sweep(&e, "std.side", (6.0, 5.0), EntRef::line(0), None);
    assert!(tail(&out, "radius(4) j\n}\n").starts_with("f0 := face(k, holes: h)\nalong := std.stations.Along(way, up: std.z)\n"),
        "{}", out.text);
    exact(&out.text, "b0", 12.0 * PI * WAY);
}

/// A spline is a path by itself, over its own interval; the section stands across its start, the
/// front plane, and the parameter the document has is read again.
#[test]
fn a_spline_is_a_path_and_a_number_declared_is_read_again() {
    let e = build(&format!("{DRAWN}param t: Scalar over (0, 1)\nin std.front {{\n  q := point\n  fix((3, 5)) q\n  \
        m := circle(center: q)\n  radius(2) m\n}}\n"));
    let out = sweep(&e, "std.front", (3.0, 5.0), named(&e, "curvy"), None);
    assert!(out.text.ends_with("f0 := face(m)\nalong := std.stations.Along(curvy, up: std.z)\n\
        b0 := solid({ p | some t: p in f0 at(under: along.f) t })\n"), "{}", out.text);
    let s = build(&out.text);
    s.sketch.exact_solid(named(&s, "b0").i()).unwrap_or_else(|x| panic!("{x}"));
}

/// A curve traced in space is a path as a drawn one is: `coil.sv`'s helix, three turns of radius 10
/// rising 5 a turn, under a square of side 2 upright where it starts.  The frame turns about the
/// tangent alone, so the square leans to the path as it did there: its area square to it times the way.
#[test]
fn a_curve_in_space_is_a_path() {
    let coil = include_str!("../../examples/paths/coil.sv");
    let drawn = &coil[..coil.find("// a square of side `w` centred").unwrap()];
    let guide = coil.lines().find(|l| l.starts_with("helix := ")).unwrap();
    let mut src = format!("{drawn}{guide}\nuse std.solids\nin std.front {{\n");
    for (n, x, y) in [("a", 9, -1), ("b", 11, -1), ("c", 11, 1), ("d", 9, 1)] {
        src += &format!("  {n} := point\n  fix(({x}mm, {y}mm)) {n}\n");
    }
    src += "  ab := line(a, b)\n  bc := line(b, c)\n  cd := line(c, d)\n  da := line(d, a)\n}\n";
    let e = build(&src);
    let out = sweep(&e, "std.front", (10.0, 0.5), named(&e, "helix"), None);
    assert_eq!((out.refused.as_deref(), out.kind), (None, Kind::Structural));
    assert!(out.text.contains("along := std.stations.Along(helix, up: std.z)\n"), "{}", out.text);
    exact_to(&out.text, "b0", 4.0 * 3.0 * 20.0 * PI, 1e-6);
}

#[test]
fn with_a_body_selected_it_joins_or_cuts() {
    let e = build(&format!("{DRAWN}in std.side {{\n  q0 := point\n  fix((-10, -10)) q0\n  q1 := point\n  \
        fix((20, -10)) q1\n  q2 := point\n  fix((20, 20)) q2\n  q3 := point\n  fix((-10, 20)) q3\n}}\n\
        block := solid(std.solids.Prism(face(q0, q1, q2, q3, -> close), from: 0, to: 10))\n"));
    let out = sweep(&e, "std.side", (6.0, 5.0), named(&e, "l0"), Some((BodyWord::Cut, "block")));
    assert!(out.text.ends_with("b0 cut block\n"), "{}", out.text);
    exact(&out.text, "block", 10.0 * (900.0 - 12.0 * PI));
}

#[test]
fn what_no_sweep_is_is_refused_saying_why() {
    let e = build(DRAWN);
    let refused = |e: &Elaborated, plane: &str, at: (f64, f64), path: &str, why: &str| {
        let out = sweep(e, plane, at, named(e, path), None);
        assert!(out.refused.as_deref().is_some_and(|w| w.contains(why)), "{:?}, not {why}", out.refused);
        assert_eq!(out.text, e.program.text());
    };
    refused(&e, "std.side", (6.0, 5.0), "round", "a circle closes");
    refused(&e, "std.side", (6.0, 5.0), "k", "a side of the section itself");
    refused(&e, "std.side", (6.0, 5.0), "a", "a line, an arc, a curve");
    refused(&e, "std.side", (6.0, 5.0), "l3", "crosses the path at neither end");
    refused(&e, "std.top", (100.0, 0.0), "l3", "runs along the section's own plane");
    // two lines of the run drawn from their far ends toward each other
    let e = build(&DRAWN.replace("l2 := line(d, e)", "l2 := line(e, d)"));
    refused(&e, "std.side", (6.0, 5.0), "k1", "drawn opposite ways");
}
