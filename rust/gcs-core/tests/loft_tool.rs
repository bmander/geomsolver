//! **Loft** (#243 L10): a click inside each of two regions writes a face over each one's corners
//! and the solid `std.stations.Ruled` sweeps between them, as one splice (`edit::loft`): each walk
//! starts at the corner its click was nearest (`Region::corners`), the second going the way round
//! the first does, seen from one to the other.  Each volume is the prismatoid's closed form, a
//! ruled pair's area being quadratic along it.

use gcs_core::edit::{self, Kind, LoftSection};
use gcs_core::overview::region::{corners_written, region_at, written};
use gcs_core::program::Elaborated;
use gcs_core::syntax::BodyWord;
use crate::common::gestures::build;

/// A square of side `2h` about the origin of `plane`, its corners `{n}0` to `{n}3` counter-clockwise
/// from the least, each of its lines `{n}ab`… drawn the way `way` says: `1` on, `0` back.
fn square(plane: &str, n: &str, h: f64, way: [bool; 4]) -> String {
    let at = [(-h, -h), (h, -h), (h, h), (-h, h)];
    let mut s = format!("in {plane} {{\n");
    for (k, (x, y)) in at.iter().enumerate() {
        s += &format!("{n}{k} := point\nfix(({x}, {y})) {n}{k}\n");
    }
    for (k, on) in way.iter().enumerate() {
        let (p, q) = if *on { (k, (k + 1) % 4) } else { ((k + 1) % 4, k) };
        s += &format!("{n}l{k} := line({n}{p}, {n}{q})\n");
    }
    s + "}\n"
}

/// A plane 40 up whose `v` runs along `y` or, `flipped`, against it: it then faces down.
fn lid(flipped: bool) -> String {
    let v = if flipped { -1 } else { 1 };
    format!("lid := plane\nfix(origin == (0mm, 0mm, 40mm)) lid\nfix(dir == (1, 0, 0)) lid.u\n\
             fix(dir == (0, {v}, 0)) lid.v\n")
}

const HEAD: &str = "unit mm\nuse std\nuse std.solids (cut, union)\n";
const ON: [bool; 4] = [true; 4];

fn drawn(flipped: bool, way: [bool; 4]) -> Elaborated {
    build(&format!("{HEAD}{}{}{}", lid(flipped), square("std.top", "a", 10.0, way),
                   square("lid", "b", 5.0, way)))
}

/// The region around `at` on `plane`, as a click there hands it to the loft.
fn section(e: &Elaborated, plane: &str, at: (f64, f64)) -> LoftSection {
    let i = e.map.ent_named(plane).unwrap().i();
    let r = region_at(&e.sketch, Some(i), at, 0.05).unwrap().unwrap();
    let (outer, holes) = written(&e.map, &r).unwrap();
    LoftSection { outer, holes, corners: corners_written(&e.map, &r) }
}

fn loft(e: &Elaborated, a: (f64, f64), b: (f64, f64)) -> gcs_core::edit::Edit {
    edit::loft(&e.program, &e.map, &e.sketch, &section(e, "std.top", a), &section(e, "lid", b), None)
}

/// The exact volume of `name` in `src`, solved, in mm³.
fn exact(src: &str, name: &str) -> f64 {
    let e = build(src);
    let s = e.sketch.exact_solid(e.map.ent_named(name).unwrap().i()).unwrap_or_else(|x| panic!("{x}\n{src}"));
    gcs_core::brep::props::volume(&s.brep) / s.mm.powi(3)
}

/// The frustum's: 40/3 · (400 + 200 + 100).
const FRUSTUM: f64 = 28000.0 / 3.0;

fn near(got: f64, want: f64) {
    assert!((got / want - 1.0).abs() < 1e-9, "{got}, not {want}");
}

#[test]
fn two_clicks_write_the_faces_and_the_loft_as_one_splice() {
    let e = drawn(false, ON);
    let out = loft(&e, (-8.0, -8.0), (-4.0, -4.0));
    assert_eq!((out.refused.as_deref(), out.kind), (None, Kind::Structural));
    assert_eq!(out.names, vec!["b4", "f0", "f1"]);
    assert!(out.text.contains("\nuse std.stations\n"), "{}", out.text);
    assert!(out.text.ends_with("f0 := face(a0, a1, a2, a3, -> close)\nf1 := face(b0, b1, b2, b3, -> close)\n\
        param s: Scalar over (0, 1)\n\
        b4 := solid({ p | some s: p in std.stations.Ruled(f0, f1).f at s })\n"), "{}", out.text);
    near(exact(&out.text, "b4"), FRUSTUM);
}

/// The corner a click is nearest is where its walk starts: the second square's next corner twists
/// the loft a quarter turn, the area half way (10 + 5·i)/2 on its half diagonal: 125, and the
/// volume 40/6 · (400 + 4·125 + 100).
#[test]
fn the_corner_clicked_is_where_the_walk_starts() {
    let e = drawn(false, ON);
    let out = loft(&e, (-8.0, -8.0), (4.0, -4.0));
    assert!(out.text.contains("f1 := face(b1, b2, b3, b0, -> close)"), "{}", out.text);
    near(exact(&out.text, "b4"), 40.0 / 6.0 * 1000.0);
}

/// Two planes that face opposite ways, and lines drawn either way along, are lofted as any: both
/// walks go one way round, seen from one section to the other.
#[test]
fn both_sections_are_walked_one_way_round() {
    // the lid's `v` runs against `y`: over (-10, -10) it reads (-5, 5), its `b3`
    let e = drawn(true, [true, false, false, true]);
    let out = loft(&e, (-8.0, -8.0), (-4.0, 4.0));
    assert!(out.text.contains("f0 := face(a0, a1, a2, a3, -> close)\nf1 := face(b3, b2, b1, b0, -> close)"),
        "{}", out.text);
    near(exact(&out.text, "b4"), FRUSTUM);
}

/// The section between is placed by the first three rails, so a point on a side, where a walk
/// starts, moves both walks on alike: the corners joined are the ones that were.
#[test]
fn a_walk_does_not_set_off_along_a_side() {
    let split = |plane: &str, n: &str, h: f64| {
        let s = square(plane, n, h, ON);
        let line = format!("{n}l0 := line({n}0, {n}1)\n");
        assert!(s.contains(&line));
        s.replace(&line, &format!("{n}m := point\nfix((0, {})) {n}m\n{n}l0 := line({n}0, {n}m)\n\
                                   {n}l4 := line({n}m, {n}1)\n", -h))
    };
    let e = build(&format!("{HEAD}{}{}{}", lid(false), split("std.top", "a", 10.0), split("lid", "b", 5.0)));
    let out = loft(&e, (-8.0, -8.0), (-4.0, -4.0));
    assert!(out.text.contains("face(am, a1, a2, a3, a0, -> close)\nf1 := face(bm, b1, b2, b3, b0, -> close)"),
        "{}", out.text);
    near(exact(&out.text, "b4"), FRUSTUM);
}

#[test]
fn with_a_body_selected_it_joins_or_cuts_and_a_number_declared_is_read_again() {
    let e = build(&format!("{HEAD}{}{}{}{}block := solid(std.solids.Prism(face(cl0, cl1, cl2, cl3), \
        from: 0, to: 40))\nparam t: Scalar over (0, 1)\n", lid(false), square("std.top", "a", 10.0, ON),
        square("lid", "b", 5.0, ON), square("std.top", "c", 20.0, ON)));
    let sections = [section(&e, "std.top", (-8.0, -8.0)), section(&e, "lid", (-4.0, -4.0))];
    for (word, volume) in [(BodyWord::Cut, 64000.0 - FRUSTUM), (BodyWord::Union, 64000.0)] {
        let out = edit::loft(&e.program, &e.map, &e.sketch, &sections[0], &sections[1],
                             Some((word, "block")));
        assert_eq!(out.refused, None);
        assert!(out.text.ends_with(&format!("b4 := solid({{ p | some t: p in std.stations.Ruled(f0, f1, s: t).f \
            at t }})\nb4 {} block\n", word.as_str())), "{}", out.text);
        assert_eq!(out.text.matches("param ").count(), 1);
        near(exact(&out.text, "block"), volume);
    }
}

#[test]
fn what_no_straight_loft_joins_is_refused_saying_why() {
    let refused = |e: &Elaborated, a: LoftSection, b: LoftSection, why: &str| {
        let out = edit::loft(&e.program, &e.map, &e.sketch, &a, &b, None);
        assert!(out.refused.as_deref().is_some_and(|w| w.contains(why)), "{:?}, not {why}", out.refused);
        assert_eq!(out.text, e.program.text());
    };
    let top = square("std.top", "a", 10.0, ON);
    // a circle
    let e = build(&format!("{HEAD}{}{top}in lid {{\no := point\nfix((0, 0)) o\nk := circle(center: o)\n\
                            radius(5) k\n}}\n", lid(false)));
    refused(&e, section(&e, "std.top", (0.0, 0.0)), section(&e, "lid", (0.0, 0.0)), "`k` is a circle");
    // a hole
    let e = build(&format!("{HEAD}{}{top}{}{}", lid(false), square("std.top", "h", 2.0, ON),
                           square("lid", "b", 5.0, ON)));
    refused(&e, section(&e, "std.top", (5.0, 5.0)), section(&e, "lid", (0.0, 0.0)), "a hole");
    // three corners to four
    let e = build(&format!("{HEAD}{}{top}in lid {{\nt0 := point\nt1 := point\nt2 := point\nfix((-5, -5)) t0\n\
        fix((5, -5)) t1\nfix((0, 5)) t2\nu0 := line(t0, t1)\nu1 := line(t1, t2)\nu2 := line(t2, t0)\n}}\n",
        lid(false)));
    refused(&e, section(&e, "std.top", (0.0, 0.0)), section(&e, "lid", (0.0, 0.0)), "4 and 3 corners");
    // one plane: a section to itself
    refused(&e, section(&e, "std.top", (0.0, 0.0)), section(&e, "std.top", (0.0, 0.0)), "in one plane");
}
