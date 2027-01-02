//! **Parts** (#461, #562, `docs/parts-plan.md` §3): every braced definition is a function of its
//! arguments and of the frame its instance stands in, and the elaborator holds it to that over
//! each drawn instance — every unknown it makes reached by its own rows, its inputs held (PT2,
//! **E108**), and no row about its operands alone (PT3, **E109**) — and then solves it flat.  The
//! frame an instance stands in is one of its inputs, and the rows that put what it makes in that
//! frame are its own.  `part`, which made the promise through 0.175, is refused.
use gcs_core::program::Elaborated;
use gcs_core::space::{dot, norm, sub};

use crate::common::{at, ent, read};

/// `src` parsed and linked, and elaborated whatever it says.
fn elaborated(src: &str) -> Elaborated {
    crate::common::linked::build(src)
}

/// The errors of `src`, as `(code, the text they are shown at, message)`.
fn errors(src: &str) -> Vec<(String, String, String)> {
    let e = elaborated(src);
    e.errors().map(|d| (d.code.as_str().to_string(), d.span.slice(e.text()).to_string(),
        d.message.clone())).collect()
}

/// The common tangent of two circles, the left one from the first to the second:
/// two points of its own and four rows, the root chosen by `ccw` — the direction paper's noun.
const TANGENT: &str = "\
unit mm
use std
component CommonTangent(a: circle, b: circle) {
  in a.center.plane {
    s := point hint(at: a.center, toward: b.center, by: 0.1, turn: 90deg)
    e := point hint(at: b.center, toward: a.center, by: 0.1, turn: -90deg)
    run := line(s, e)
    s in a
    e in b
    run tangent(at: p1) a
    run tangent(at: p2) b
    ccw(a.center, b.center, s)
    ccw(a.center, b.center, e)
  }
}
in std.front {
  o1 := point
  o2 := point
  fix((0, 0)) o1
  fix((120, 0)) o2
  small := circle(center: o1)
  large := circle(center: o2)
  radius(20mm) small
  radius(45mm) large
}
upper := CommonTangent(small, large)
lower := CommonTangent(large, small)
";

/// **A definition is held to a promise**: one whose rows place everything it makes from what it
/// is given elaborates and is solved flat, both runs where the closed form puts them — the small rim's tangent point at `r₁ (sin φ, cos φ)` above and below, with
/// `sin φ = (r₂ − r₁) / c`.
#[test]
fn a_part_whose_rows_place_what_it_makes_is_a_component() {
    let e = read(TANGENT);
    assert!(e.diags.is_empty(), "{:?}", e.diags);
    let mut e = e;
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let s = (45.0_f64 - 20.0) / 120.0;
    let want = [-20.0 * s, 20.0 * (1.0 - s * s).sqrt()];
    for (n, sign) in [("upper.s", 1.0), ("lower.e", -1.0)] {
        let p = at(&e, n);
        assert!((p[0] - want[0]).abs() < 1e-7 && (p[2] - sign * want[1]).abs() < 1e-7,
            "{n}: {p:?} against {want:?}");
    }
}

/// **PT2: what a part makes, its own rows place** (E108): a tip held only at a distance from its
/// pin turns about it, and the part is refused at its definition naming the tip — once, however
/// many instances there are — with the two remedies.
#[test]
fn a_part_that_leaves_a_freedom_is_refused_naming_it() {
    let got = errors("\
unit mm
use std
component Loose(o: point) {
  in o.plane {
    tip := point hint((30, 0))
    o distance(30mm) tip
  }
}
in std.front {
  o := point
  fix((0, 0)) o
}
a := Loose(o)
b := Loose(o)
");
    assert_eq!(got.len(), 1, "{got:?}");
    let (code, shown, message) = &got[0];
    assert_eq!((code.as_str(), shown.as_str()), ("E108", "Loose"));
    assert!(message.contains("moving `a.tip`") && message.contains("make the freedom a formal"),
        "{message}");
}

/// **A freedom is exported as a formal** (FR2): the crank's angle, a formal the call leaves
/// unbound, is an input, so the definition whose rows place its arm from it stands — while the
/// same body that leaves the angle to an instance inside it, unbound there, owns that number, and
/// is refused for leaving it free.
#[test]
fn a_freedom_is_a_formal_and_not_a_number_of_the_body() {
    let crank = |head: &str, angle: &str, call: &str| format!("\
unit mm
use std
component Arm(o: point, datum: line, t: Angle) gives (tip: point) {{
  in o.plane {{
    tip := point hint((20, 20))
    arm := line(o, tip)
    o distance(30mm) tip
    datum angle(t) arm
  }}
}}
component Crank(o: point, datum: line{head}) {{
  turn := Arm(o, datum, t: {angle})
}}
in std.front {{
  o := point
  fix((0, 0)) o
  d := line(o, hint((10, 0)))
  fix((10, 0)) d.p2
}}
c := {call}
");
    let given = read(&crank(", t: Angle", "t", "Crank(o, d, t: hint(30deg))"));
    assert!(given.diags.is_empty(), "{:?}", given.diags);
    let own = errors(&crank("", "hint(30deg)", "Crank(o, d)"));
    assert!(own.iter().any(|(code, shown, _)| code == "E108" && shown == "Crank"), "{own:?}");
}

/// **PT3: no fact about its operands alone** (E109): a row between two of the part's operands
/// is about what it is given — said at the row, which belongs where they are given — and a row
/// past what its own unknowns take is said so too.
#[test]
fn a_part_stating_a_fact_about_its_operands_is_refused_at_the_row() {
    let fused = errors("\
unit mm
use std
component Apex(a: point, b: point) {
  in a.plane {
    m := point hint((3, 4))
    m distance(5mm) a
    m distance(5mm) b
    a distance(6mm) b
  }
}
in std.front {
  o := point
  fix((0, 0)) o
  q := point hint((6, 0))
  fix(y == 0) q
}
x := Apex(o, q)
");
    assert_eq!(fused.len(), 1, "{fused:?}");
    assert_eq!((fused[0].0.as_str(), fused[0].1.as_str()), ("E109", "a distance(6mm) b"));
    assert!(fused[0].2.contains("a fact about what it is given"), "{}", fused[0].2);
    let over = errors("\
unit mm
use std
component Apex(a: point, b: point) {
  in a.plane {
    m := point hint((3, 4))
    m distance(5mm) a
    m distance(5mm) b
    m distance(5mm, along: v) a
  }
}
in std.front {
  o := point
  fix((0, 0)) o
  q := point
  fix((6, 0)) q
}
x := Apex(o, q)
");
    assert!(over.iter().any(|(code, _, m)| code == "E109" && m.contains("past what its own unknowns take")),
        "{over:?}");
}

/// **A row too many is one fault** (#1056): a square closed twice over is refused once, at the
/// last statement written among those that place it, the others named as what may be dropped
/// instead — where each of the eight was an error of its own.  Two blocks with nothing of their
/// own between them are two.
#[test]
fn a_row_too_many_is_said_once_and_the_others_named() {
    let square = |k: &str| format!("\
    a{k} := point hint((0, 0))
    a{k} coincident std.origin
    b{k} := point hint((1, 0))
    a{k} distance(1mm, along: u) b{k}
    b{k} level(v) a{k}
    c{k} := point hint((1, 1))
    b{k} distance(1mm, along: v) c{k}
    c{k} level(u) b{k}
    e{k} := point hint((0, 1))
    e{k} level(v) c{k}
    e{k} level(u) a{k}
    a{k} distance(1mm, along: v) e{k}
");
    let src = |body: &str| format!("unit mm\nuse std\ncomponent Sq() {{\n  in std.front {{\n{body}  }}\n}}\n\
        s := Sq()\nt := Sq()\n");
    let one = errors(&src(&square("")));
    assert_eq!(one.len(), 1, "{one:?}");
    let (code, shown, message) = &one[0];
    assert_eq!((code.as_str(), shown.as_str()), ("E109", "a distance(1mm, along: v) e"), "{message}");
    assert!(message.contains("may be any that place the same: `a coincident std.origin`, ")
        && message.ends_with("`e level(v) c` and 1 more"), "{message}");
    let two = errors(&src(&(square("") + &square("2"))));
    let at: Vec<&str> = two.iter().map(|(_, shown, _)| shown.as_str()).collect();
    assert_eq!(at, ["a distance(1mm, along: v) e", "a2 distance(1mm, along: v) e2"], "{two:?}");
}

/// **Arcs that close on themselves say nothing twice** (#1688): a circle drawn as arcs has one row
/// that its others imply, and nothing in the source to drop, so a definition may draw one.  It
/// places nothing either: a point only that row could place is free.  A statement of the same is
/// the one too many, and one that says something of what is given is refused as it was.
#[test]
fn a_circle_closed_out_of_arcs_is_drawn_inside_a_component() {
    let disc = |body: &str| format!("unit mm\nuse std\nuse std.place (horizontal)\ncomponent Disc() {{\n  in std.front {{
    o := fix((0mm, 0mm)) point
    b0 := fix((10mm, 0mm)) point
    b1 := point hint((-10mm, 1mm))
    l := line(b1, o)
    k0 := arc(o, b0, b1)
{body}  }}\n}}\nd := Disc()\n");
    let level = "    horizontal l\n";
    let last = "    k1 := arc(o, b1, b0)\n";
    let quarter = "    b2 := point hint((0mm, -10mm))\n    o level(u) b2
    k1 := arc(o, b1, b2)\n    k2 := arc(o, b2, b0)\n";
    // corners held on a circle too, the arcs then saying what the circle does
    let held = format!("    c := circle(center: o)\n    b0 in c\n    b1 in c\n{last}");
    let equal = format!("{last}    k0 equal k1\n");
    // about a centre made one with the first's
    let beside = "    c := point hint((1mm, 1mm))\n    c coincident o\n    k1 := arc(c, b1, b0)\n";
    for arcs in [last, quarter, beside, &held, &equal] {
        let src = disc(&format!("{level}{arcs}"));
        assert_eq!(errors(&src), [], "{src}");
        let mut e = elaborated(&src);
        assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).settled(), "{src}");
        let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
        assert_eq!(d.dof, 0, "{src}");
        let b1 = e.map.ent_named("d.b1").unwrap();
        let (x, y) = e.sketch.point_xy(b1.i());
        assert!((x + 10.0).abs() < 1e-9 && y.abs() < 1e-9, "{src}: {x} {y}");
    }
    let one = |body: &str| {
        let said = errors(&disc(body));
        assert_eq!(said.len(), 1, "{body}: {said:?}");
        let (code, shown, _) = said[0].clone();
        (code, shown)
    };
    let is = |code: &str, shown: &str| (code.to_string(), shown.to_string());
    assert_eq!(one(last), is("E108", "Disc"));
    let thrice = "k0 equal k1\n    k1 equal k2\n    k2 equal k0";
    assert_eq!(one(&format!("{level}{quarter}    {thrice}\n")), is("E109", "k2 equal k0"));
    let far = "b1 distance(20mm) b0";
    assert_eq!(one(&format!("{level}{last}    {far}\n")), is("E109", far));
}

/// A ring that a component closes round the arcs of another inside it is one repeat, counted once,
/// and one placed as its mirror image is the ring; over points it is given, arcs state a fact of
/// them and are refused (#1688).
#[test]
fn a_ring_of_arcs_closes_across_components_and_not_over_what_is_given() {
    let half = "unit mm\nuse std\ncomponent Half(o: point, a: point) gives (b: point) {\n  in o.plane {
    b := point hint((-10mm, 1mm))\n    b level(v) o\n    k := arc(o, a, b)\n  }\n}
component Disc() {\n  in std.front {\n    o := fix((0mm, 0mm)) point
    a := fix((10mm, 0mm)) point\n  }\n  h := Half(o, a)
  in std.front {\n    k := arc(o, h.b, a)\n  }\n}\n";
    for d in ["d := Disc()", "d := Disc() mirrored(side)", "d := Disc()\ne := Disc()"] {
        assert_eq!(errors(&format!("{half}{d}\n")), [], "{d}");
    }
    let given = "unit mm\nuse std\ncomponent Ring(o: point, a: point, b: point) {\n  in o.plane {
    k0 := arc(o, a, b)\n    k1 := arc(o, b, a)\n  }\n}\nin std.front {\n  o := point\n  a := point
  b := point\n}\nr := Ring(o, a, b)\n";
    let said = errors(given);
    assert!(!said.is_empty() && said.iter().all(|(code, _, _)| code == "E109"), "{said:?}");
}

/// **A parent's statement over a part's output is the parent's** (IO2): it is no row of the
/// part, so a part placed from outside is still refused for what it leaves free — while a part
/// whose outputs a parent relates further is accepted.
#[test]
fn a_parent_cannot_complete_a_part_and_may_relate_its_outputs() {
    let src = |part_rows: &str| format!("\
unit mm
use std
component Arm(o: point) gives (tip: point) {{
  in o.plane {{
    tip := point hint((30, 0))
    o distance(30mm) tip
    {part_rows}
  }}
}}
in std.front {{
  o := point
  fix((0, 0)) o
  r := point hint((40, 0))
}}
a := Arm(o)
in std.front {{
  r distance(10mm) a.tip
  fix(y == 0) r
}}
");
    let placed_outside = errors(&src(""));
    assert!(placed_outside.iter().any(|(code, _, m)| code == "E108" && m.contains("`a.tip`")),
        "{placed_outside:?}");
    let e = read(&src("fix(y == 0) tip"));
    assert!(e.diags.is_empty(), "{:?}", e.diags);
}

/// **`part` is retired** (#562): `part Name(…) {` is refused, saying what to write, and `part` is a
/// name like any other — a document may call a thing `part`, read its members and apply a word to
/// it.
#[test]
fn part_is_refused_and_stays_a_name() {
    let e = read("\
unit mm
use std
use std.place (horizontal)
a above(d) b := a distance(d, along: v) b
in std.front {
  part := point hint((0, 5))
  q := point
  fix((0, 0)) q
  part horizontal q
  q above(5mm) part
}
");
    assert!(e.diags.is_empty(), "{:?}", e.diags);
    let (_, errs) = crate::common::parse("component C(p: point) { }\npart D(p: point) { }\n");
    assert_eq!(errs.len(), 1, "{errs:?}");
    assert!(errs[0].message.contains("`part` is retired")
        && errs[0].message.contains("write `component Name(…) { … }`"), "{}", errs[0].message);
}

/// The diagnosis of `src` once solved, read through its parts (#461 D1–D3).
fn reading(src: &str) -> gcs_core::parts::Reading {
    let e = read(src);
    let mut sk = e.sketch.clone();
    let r = gcs_core::solve::solve(&mut sk, Default::default());
    let settled = r.settled();
    let d = gcs_core::diagnose::diagnose(&mut sk,
        gcs_core::diagnose::DiagnoseOptions { settled, ..Default::default() });
    gcs_core::parts::read(&e, &sk, &d, settled)
}

/// An arm whose tip a parent holds 10 from a point 45 out: the arm places its tip 30 along from
/// its pin, so the parent's statement is the one that cannot hold.
const HELD_FROM_OUTSIDE: &str = "\
unit mm
use std
use std.place (horizontal)
component Arm(o: point) gives (tip: point) {
  in o.plane {
    tip := point hint((30, 0))
    o distance(30mm) tip
    o horizontal tip
  }
}
in std.front {
  o := point
  fix((0, 0)) o
  r := point hint((40, 0))
  fix((45, 0)) r
}
a := Arm(o)
in std.front {
  r distance(10mm) a.tip
}
";

/// **D1: an over-constraint through a part's outputs is the parent's.**  The conflict holds the
/// arm's row and the parent's; the reading names the parent's as the one to remove, the part's as
/// the reason, and what the part is given — and does not say the part failed as well.
#[test]
fn an_over_constraint_through_a_part_is_said_as_the_parents() {
    let r = reading(HELD_FROM_OUTSIDE);
    assert_eq!((r.instances, r.definitions), (1, 1));
    assert_eq!(r.over, ["`r distance(10mm) a.tip` over-constrains part `a` (`Arm`): what it makes \
        is placed by what it is given (`o`), so remove this, not `o distance(30mm) a.tip`"]);
    assert!(r.unmet.is_empty(), "{:?}", r.unmet);
}

/// **D2: a part that does not hold is named, with what it is given.**  A point 5 from two points
/// 12 apart has no pose: the solve stops with the part's rows unmet, and the reading names the
/// part, its rows and where its operands stood.
#[test]
fn a_part_that_does_not_hold_is_named_with_its_inputs() {
    let r = reading("\
unit mm
use std
component Apex(a: point, b: point) {
  in a.plane {
    m := point hint((5, 0.5))
    m distance(5mm) a
    m distance(5mm) b
  }
}
in std.front {
  o := point
  fix((0, 0)) o
  q := point
  fix((12, 0)) q
}
x := Apex(o, q)
");
    assert!(r.over.is_empty(), "{:?}", r.over);
    assert_eq!(r.unmet.len(), 1, "{:?}", r.unmet);
    assert!(r.unmet[0].starts_with("part `x` (`Apex`) does not hold where the solve stopped") &&
        r.unmet[0].contains("`o` at (0, 0, 0), `q` at (12, 0, 0)"), "{}", r.unmet[0]);
}

/// **D3: a part singular at what it is given.**  Its rows reach both numbers of its point, so it
/// is a part; but with its two operands one point its two rows are one, and at the solved pose
/// they place one number of two — said, with the rank.  Apart, it is not.
#[test]
fn a_part_singular_at_its_inputs_is_said_with_its_rank() {
    let apex = |q: &str| format!("\
unit mm
use std
component Apex(a: point, b: point) {{
  in a.plane {{
    m := point hint((3, 4))
    m distance(5mm) a
    m distance(5mm) b
  }}
}}
in std.front {{
  o := point
  fix((0, 0)) o
  q := point
  fix({q}) q
}}
x := Apex(o, q)
");
    let one = reading(&apex("(0, 0)"));
    assert_eq!(one.singular.len(), 1, "{one:?}");
    assert!(one.singular[0].contains("its rows place 1 of its 2 own unknowns"), "{}", one.singular[0]);
    assert!(reading(&apex("(6, 0)")).singular.is_empty());
}

/// **PT5, which root a part takes is stated** (W207, by `--lint`): a point 5 from two points 6
/// apart has two poses; the part that leaves the choice to its seed is named, and the ones that
/// state it, with `ccw` or with a bound (the hub motor's slot corners, ahead of the axle), are not.
/// Nor is an axis held along a line that says which way it runs (#535), where one that does not
/// is named: a point 5 along it stands on the line's side or the other.
#[test]
fn a_part_that_leaves_its_root_to_its_seeds_is_named() {
    let e = read("\
unit mm
use std
component Apex(a: point, b: point) {
  in a.plane {
    m := point hint((3, 4))
    m distance(5mm) a
    m distance(5mm) b
  }
}
component Chosen(a: point, b: point) {
  in a.plane {
    m := point hint((3, 4))
    m distance(5mm) a
    m distance(5mm) b
    ccw(a, b, m)
  }
}
component Bounded(a: point, b: point) {
  in a.plane {
    m := point hint((3, 4))
    m distance(5mm) a
    m distance(5mm) b
    a distance(>= 0, along: v) m
  }
}
in std.front {
  o := point
  fix((0, 0)) o
  q := point
  fix((6, 0)) q
}
component Unsensed(a: point, b: point) {
  l := line(a, b)
  t := axis hint(dir: (0.3, 0.9, 0.3))
  t parallel l
  a in t
  m := point hint((3, 3, 3))
  m in t
  a distance(5mm, along: t) m
}
component Sensed(a: point, b: point) {
  l := line(a, b)
  t := axis hint(dir: (0.3, 0.9, 0.3))
  t parallel(sense: same) l
  a in t
  m := point hint((3, 3, 3))
  m in t
  a distance(5mm, along: t) m
}
x := Apex(o, q)
y := Chosen(o, q)
z := Bounded(o, q)
w := Unsensed(o, q)
v := Sensed(o, q)
");
    let mut sk = e.sketch.clone();
    assert!(gcs_core::solve::solve(&mut sk, Default::default()).success);
    let said: Vec<(String, String)> = gcs_core::parts::roots(&e, &sk).iter()
        .map(|d| (d.code.as_str().to_string(), d.span.slice(e.text()).to_string()))
        .collect();
    assert_eq!(said, [("W207".to_string(), "Apex".to_string()),
                      ("W207".to_string(), "Unsensed".to_string())]);
}

/// The W207s of `src`, each as the text it is said at and its message, read where it solves.
fn left_to_seeds(src: &str) -> Vec<(String, String)> {
    let e = read(src);
    let mut sk = e.sketch.clone();
    assert!(gcs_core::solve::solve(&mut sk, Default::default()).success);
    gcs_core::parts::roots(&e, &sk).iter()
        .map(|d| (d.span.slice(e.text()).to_string(), d.message.clone())).collect()
}

/// **A drawing at the document's root is asked it too** (#1596): the apex of a triangle on a given
/// base stands on either side of it, and is named where it is drawn, with no component in the
/// document.  Stated by an orientation, a bound or a distance along a direction, it is not.
#[test]
fn a_drawing_at_the_root_that_leaves_its_root_to_its_seeds_is_named() {
    let triangle = |more: &str| left_to_seeds(&format!("\
unit m
use std
in std.front {{
  a := point hint((0, 0))
  a coincident std.front.origin
  b := point hint((1, 0))
  a distance(1m, along: u) b
  b level(v) a
  c := point hint((0.5, -0.8))
  a distance(1m) c
  b distance(1m) c
  {more}
}}
"));
    let said = triangle("");
    assert_eq!(said.len(), 1, "{said:#?}");
    assert_eq!(said[0].0, "c := point hint((0.5, -0.8))");
    assert!(said[0].1.contains("which root `c` takes") && said[0].1.contains("2 poses"),
        "{}", said[0].1);
    for stated in ["ccw(a, c, b)", "a distance(<= 0, along: v) c"] {
        let said = triangle(stated);
        assert!(said.is_empty(), "{stated}: {said:#?}");
    }
}

/// **One solve component at a time** (#1596): each of a document's figures with two poses is named
/// for itself, one drawn by a repeated statement once, and one that has a single pose is not.
#[test]
fn each_figure_at_the_root_is_named_once() {
    let said = left_to_seeds("\
unit mm
use std
in std.front {
  a := point
  fix((0, 0)) a
  one := point hint((3, 4))
  a distance(3mm, along: u) one
  a distance(4mm, along: v) one
  two := point hint((5, 0))
  a level(v) two
  a distance(5mm) two
  repeat 3 as i {
    q := point
    fix((10 * i, 20)) q
    r := point hint((10 * i + 3, 20))
    q level(v) r
    q distance(3mm) r
  }
}
");
    let at: Vec<&str> = said.iter().map(|s| s.0.split(' ').next().unwrap()).collect();
    assert_eq!(at, ["two", "r"], "{said:#?}");
}

/// **Another pose is one of the whole document** (#1596).  `c` is as far from `q` as the mark
/// `Above` puts over it, so `c` stands half the mark's rise under `q` and nowhere else; with the
/// mark held where it is, `c` could stand on it instead.
#[test]
fn a_root_the_parts_do_not_follow_is_none() {
    let said = left_to_seeds("\
unit mm
use std
component Above(c: point) gives (m: point) {
  in c.plane {
    m := point hint((3, 5))
    c distance(1mm, along: v) m
    c distance(0mm, along: u) m
  }
}
in std.front {
  a := point
  fix((0, 0)) a
  q := point
  fix((6, 4.5)) q
  c := point hint((3, 4))
  a distance(3mm, along: u) c
  up := Above(c)
  near := line(q, c)
  far := line(q, up.m)
  near equal far
}
");
    assert!(said.is_empty(), "{said:#?}");
}

/// **A row solved at every reading is not searched** (#1596): a rope hung between two points and
/// touched at one, whose dozen starts took over a minute.
#[test]
fn a_rope_is_not_searched_for_another_root() {
    let rope = gcs_core::examples::source("sag").unwrap();
    let e = read(rope);
    assert!(e.sketch.constraints.iter().any(|c| c.solves(&e.sketch)));
    assert!(left_to_seeds(rope).is_empty());
    let square = read(TANGENT);
    assert!(!square.sketch.constraints.iter().any(|c| c.solves(&square.sketch)));
}

/// **The library's rectangle states its root** (#630): its corners run counter-clockwise from the
/// lower left, so `--lint` names neither it nor the component that draws one, whose author could
/// not state it from outside.  One a seed has the wrong way round is solved to the same corners.
#[test]
fn a_centered_rectangle_states_which_corner_is_which() {
    let e = read("\
unit mm
use std
use std.shapes
component Board(c: point) {
  in c.plane {
    outline := std.shapes.CenteredRectangle(c, w: 4mm, h: 2mm)
  }
}
in std.top {
  c := point
  fix((10mm, 5mm)) c
  r := std.shapes.CenteredRectangle(c, w: 4mm, h: 2mm)
  s := Board(c)
}
");
    for turned in [false, true] {
        let mut sk = e.sketch.clone();
        if turned {
            for (p, q) in [("r.a", "r.c"), ("r.b", "r.d")] {
                let of = |n: &str| sk.point_params(ent(&e, n).i());
                for (a, c) in of(p).into_iter().zip(of(q)) {
                    let was = sk.params[a as usize].value;
                    sk.params[a as usize].value = sk.params[c as usize].value;
                    sk.params[c as usize].value = was;
                }
            }
        }
        assert!(gcs_core::solve::solve(&mut sk, Default::default()).success);
        for (name, want) in [("r.a", (8.0, 4.0)), ("r.b", (12.0, 4.0)), ("r.c", (12.0, 6.0)),
                             ("r.d", (8.0, 6.0))] {
            let p = sk.point_xy(ent(&e, name).i());
            assert!((p.0 - want.0).abs() < 1e-9 && (p.1 - want.1).abs() < 1e-9, "{name} {p:?}");
        }
        let said: Vec<String> = gcs_core::parts::roots(&e, &sk).iter().map(|d| d.message.clone())
            .collect();
        assert!(said.is_empty(), "{said:#?}");
    }
}

/// **The engine states every root its parts take** (#503): `--lint` names none of its parts, and
/// each choice it states holds through the turn — at the dead centres of both revolutions of the
/// cycle, where the pins stand in line with the bores, and between them.
#[test]
fn the_engine_states_the_root_of_every_part() {
    let engine = |cycle: &str| {
        let (mut prog, errs) = gcs_core::syntax::parse(gcs_core::examples::source("engine").unwrap());
        let linked = gcs_core::modules::link(&mut prog, &mut |name| {
            let text = gcs_core::library::resolve(name)?;
            Some(match name {
                "engine.dims" => text.replace("cycle := 400deg", &format!("cycle := {cycle}")),
                _ => text,
            })
        });
        assert!(errs.is_empty() && linked.is_empty(), "{errs:?} {linked:?}");
        let e = gcs_core::program::elaborate(&prog);
        assert!(e.ok(), "{:?}", e.diags);
        let mut sk = e.sketch.clone();
        let r = gcs_core::solve::solve(&mut sk, Default::default());
        assert!(r.success, "at {cycle}: {}", r.message);
        assert!(gcs_core::solve::orientations_broken(&sk).is_empty(), "at {cycle}");
        (e, sk)
    };
    let (e, sk) = engine("400deg");
    let said: Vec<String> = gcs_core::parts::roots(&e, &sk).iter().map(|d| d.message.clone())
        .collect();
    assert!(said.is_empty(), "{said:#?}");
    for cycle in ["0deg", "90deg", "180deg", "360deg", "540deg", "630deg"] {
        engine(cycle);
    }
}

/// **What a lift reads is its point's and its plane's** (#501): a point drawn in a plane and read
/// in space gets a hidden point, held to it by a row over the plane's axes and origin, and the
/// plane's axes are numbers of their own.  None of that is the instance's that happened to read
/// it.  `Mark` measures along a frame it turns through its operands, so their hidden points are
/// read; `two` turns its frame through `one`'s mark, which `one` lifted for itself, and `disc`
/// draws in a frame the parent turned, its own frame turned in that one.  Every instance is a
/// part: the parent's frame is placed by the parent's rows, `one`'s mark by `one`'s.
#[test]
fn a_part_reading_its_operands_in_space_is_given_their_lifts() {
    let e = read("\
unit mm
use std
component Mark(a: point, b: point) gives (m: point) {
  in a.plane {
    t := std.Turned(a, b)
    m := point hint(at: t.axes, (4mm, 1mm))
    m distance(4mm, along: u) t.axes
    m distance(1mm, along: v) t.axes
  }
}
component Disc(f: group) gives (f: group) {
  in f.axes {
    se := point hint((3mm, -4mm))
    f.axes.origin distance(3mm, along: u) se
    se distance(4mm, along: v) f.axes.origin
    screw := Mark(f.axes.origin, se)
  }
}
in std.front {
  o := point
  fix((0, 0)) o
  q := point
  fix((10, 10)) q
  f := std.Turned(o, q)
}
one := Mark(o, q)
two := Mark(one.m, o)
disc := Disc(f)
");
    assert!(e.diags.is_empty(), "{:?}", e.diags.iter().map(|d| &d.message).collect::<Vec<_>>());
    let mut e = e;
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    // `one`'s mark 4 along the line from `o` to `q` and 1 to its left
    let (c, s) = (0.5_f64.sqrt(), 0.5_f64.sqrt());
    let m = at(&e, "one.m");
    assert!((m[0] - (4.0 * c - s)).abs() < 1e-9 && (m[2] - (4.0 * s + c)).abs() < 1e-9, "{m:?}");
}

/// A post in the front of the frame it stands in, `len` up and 3 out, its own `std` read for it
/// (#542) — and, with `lean`, a statement about where that frame stands.
fn post(lean: &str) -> String {
    format!("\
unit mm
use std
use std.place (horizontal)
component Post(len: Length) gives (a: point, b: point) {{
  in std.front {{
    a := point
    a coincident std.origin
    b := point hint((3, len))
    b distance(3mm, along: u) std.front
    a distance(len) b
  }}
  {lean}
}}
seat := point
fix((10, 20, 30)) seat
bore := axis
fix(dir == (0, 1, 0), origin == (10, 0, 30)) bore
")
}

/// **The frame an instance stands in is one of its inputs** (#562): a body standing `in` a frame
/// the parent places by relations reads that placement as given, and the rows that put what it
/// makes in the frame (the lifts of its points) are its own — so it stands, as it does where the
/// parent mates it by its datums (#548), `p.std.x` and the rest, in a frame of its own.
#[test]
fn a_body_standing_in_a_frame_is_given_where_the_frame_stands() {
    let within = format!("{}in (f := frame) {{\n  p := Post(len: 40mm)\n}}\n\
                          f.origin coincident seat\nf.u parallel bore\nf.v parallel std.z\n\
                          f.u perpendicular f.v\n", post(""));
    let e = read(&within);
    assert!(e.diags.is_empty(), "{:?}", e.diags);
    let mated = format!("{}p := Post(len: 40mm)\np.std.origin coincident seat\n\
                         p.std.x parallel bore\np.std.y parallel std.z\n", post(""));
    let mut e = read(&mated);
    assert!(e.diags.is_empty(), "{:?}", e.diags);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    // 3 along its x, the bore, and the rest of 40 along its z, x × y: the world's x
    let (b, up) = (at(&e, "p.b"), (40.0f64 * 40.0 - 9.0).sqrt());
    assert!((b[0] - (10.0 + up)).abs() < 1e-9 && (b[1] - 23.0).abs() < 1e-9
        && (b[2] - 30.0).abs() < 1e-9, "{b:?}");
}

/// **A statement about the frame's own placement is still a fact about what it is given**: the
/// post saying its frame's axes are square, which the parent places, is refused at the row.
#[test]
fn a_body_placing_the_frame_it_stands_in_is_refused_at_the_row() {
    let got = errors(&format!("{}in (f := frame) {{\n  p := Post(len: 40mm)\n}}\n\
                               f.origin coincident seat\nf.u parallel bore\nf.v parallel std.z\n",
                              post("std.x perpendicular std.y")));
    assert_eq!(got.len(), 1, "{got:?}");
    assert_eq!((got[0].0.as_str(), got[0].1.as_str()), ("E109", "std.x perpendicular std.y"));
    assert!(got[0].2.contains("a fact about what it is given"), "{}", got[0].2);
}

/// **A point a definition draws in two plane formals is its own** (#529): the twin's ties are the
/// definition's rows, so one ordinate along their common line places it — and the run with a
/// level beside it says one thing twice there, which is refused.  At the root the level is implied, and
/// it is the row named, not the run that places the point.
#[test]
fn a_point_drawn_in_two_plane_formals_is_placed_by_its_own_rows() {
    let twin = |placed: &str| format!("\
unit mm
use std
use std.place (right_of)
component Twin(s: plane, t: plane) {{
  q := point in s, t
  in s {{
    {placed}
  }}
}}
w := Twin(std.side, std.top)
");
    let mut e = read(&twin("s.origin distance(30mm, along: u) q"));
    assert!(e.diags.is_empty(), "{:?}", e.diags);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    assert!((at(&e, "w.q")[1] - 30.0).abs() < 1e-9, "{:?}", at(&e, "w.q"));
    let twice = errors(&twin("q right_of(d: 30mm) s.origin"));
    assert!(twice.iter().all(|(code, _, _)| code == "E109") && !twice.is_empty(), "{twice:?}");

    let mut e = read("\
unit mm
use std
use std.place (right_of)
q := point in std.side, std.top
in std.side {
  q right_of(d: 30mm) std.side.origin
}
");
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
    let name = |x| e.map.name_of(x).cloned();
    let said = |ids: &[u32]| -> Vec<String> {
        ids.iter().map(|&id| gcs_core::io::describe_among(
            &e.sketch, &e.map, e.sketch.constraint(id).unwrap(), ids, &name)).collect()
    };
    assert_eq!((d.dof, d.implied.len()), (0, 1), "{d:?}");
    assert_eq!(said(&d.implied), ["q level(v) std.side, of q right_of(d: 30mm) std.side.origin"]);
    // both of the word's rows named, it is the word that is said
    let whole: Vec<u32> = e.sketch.user_constraints().iter()
        .filter(|c| e.map.word_of(c.id).is_some())
        .map(|c| c.id).collect();
    assert_eq!(said(&whole), ["q right_of(d: 30mm) std.side.origin"; 2]);
}

/// A section in a plane leaned about `std.y` (#819): the plane over a construction line from
/// `std.origin` and the frame's `y`, which meet there by construction — `tie` said after it, and
/// `place` how the instance stands (each with `std.place` imported).
fn leaned(tie: &str, place: &str) -> String {
    format!("\
unit mm
use std
use std.place (horizontal, coords, raised, seats)
component Leaned() {{
  in std.front {{
    lean_at := point hint((9, 4))
    lean_at coords(du: 10mm * cos(25deg), dv: 10mm * sin(25deg)) std.front
    construction lean := line(std.origin, lean_at)
  }}
  normal := plane(u: lean, v: std.y)
  {tie}
  in normal {{
    a := point hint((0, 5))
    a coords(du: 0mm, dv: 5mm) normal
    b := point hint((2, 5))
    b coords(du: 2mm, dv: 5mm) normal
  }}
}}
{place}")
}

/// The three places a `Leaned` stands in: at the root, seated at the root, and seated by a
/// definition of its own — each with the name its instance's points are read by.
const STANDS: [(&str, &str); 3] = [
    ("x := Leaned()\n", "x"),
    ("st := point\nfix((0, 0, 12)) st\ng := Leaned()\ng seats(turn: 30deg, up: std.z, east: std.x) st\n",
     "g"),
    ("component Wrap() {\n  st := point\n  st raised(d: 12mm, along: std.z) std.origin\n  \
      g := Leaned()\n  g seats(turn: 30deg, up: std.z, east: std.x) st\n}\nw := Wrap()\n", "w.g"),
];

/// **A plane over two axes that meet by construction stands where they meet** (#819): a plane
/// over a line from `std.origin` and `std.y`, and one over a seated part's own `std.x` and
/// `std.y`, are placed by their own rows wherever the instance stands — three rows on the
/// plane's place where its two `PlaneAxis` rows were four, and the frame's axes not the part's
/// for a plane drawn over them — so each solves with every number placed, `b` two along the lean
/// and five along `y`, the frame's.
#[test]
fn a_plane_over_axes_meeting_by_construction_is_the_parts_own() {
    for (place, inst) in STANDS {
        let src = leaned("", place);
        let mut e = read(&src);
        let mut sk = e.sketch.clone();
        let d = gcs_core::diagnose::diagnose(&mut sk, Default::default());
        assert_eq!((d.n_params, d.structural_rank), (d.n_equations, d.n_params), "{src}");
        assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success, "{src}");
        // in the frame the instance stands in: its origin and its x and y, read off the frame's
        // own datums as the body reads them
        let o = at(&e, &format!("{inst}.normal.origin"));
        let (a, b) = (at(&e, &format!("{inst}.a")), at(&e, &format!("{inst}.b")));
        let (along, up) = (sub(b, a), sub(a, o));
        assert!((norm(along) - 2.0).abs() < 1e-9 && (norm(up) - 5.0).abs() < 1e-9, "{a:?} {b:?}");
        assert!(dot(along, up).abs() < 1e-9);
        if inst == "x" {
            let (c, s) = (25f64.to_radians().cos(), 25f64.to_radians().sin());
            assert!(norm(o) < 1e-9 && (a[1] - 5.0).abs() < 1e-9, "{o:?} {a:?}");
            assert!((b[0] - 2.0 * c).abs() < 1e-9 && (b[2] - 2.0 * s).abs() < 1e-9, "{b:?}");
        }
    }
    let flat = "\
unit mm
use std
use std.place (coords, seats)
component Flat() {
  normal := plane(u: std.x, v: std.y)
  in normal {
    a := point hint((0, 5))
    a coords(du: 0mm, dv: 5mm) normal
  }
}
st := point
fix((0, 0, 12)) st
g := Flat()
g seats(turn: 30deg, up: std.z, east: std.x) st
";
    let mut e = read(flat);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let a = at(&e, "g.a");
    let (c, s) = (30f64.to_radians().cos(), 30f64.to_radians().sin());
    assert!((a[0] + 5.0 * s).abs() < 1e-9 && (a[1] - 5.0 * c).abs() < 1e-9
        && (a[2] - 12.0).abs() < 1e-9, "{a:?}");
}

/// **Each fault said once, at the statement, in the body's names** (#819): tied to where its
/// axes already stand it, the plane is placed twice, and that is one E109 at the tie — not the
/// rows the language built, not once a row and an instance, and not again by the definition the
/// part is seated in — naming the declaration whose construction it repeats.
#[test]
fn a_tie_a_plane_says_already_is_said_once_at_the_tie() {
    let tie = "normal.origin coincident std.origin";
    for (place, _) in STANDS {
        let many = format!("{place}y := Leaned()\nz := Leaned()\n");
        let got = errors(&leaned(tie, &many));
        assert_eq!(got.len(), 1, "{got:?}");
        let (code, shown, message) = &got[0];
        assert_eq!((code.as_str(), shown.as_str()), ("E109", tie), "{message}");
        assert!(message.contains(&format!("states `{tie}` past what its own unknowns take"))
            && message.contains("beside what `normal`'s declaration builds"), "{message}");
    }
}

/// **A plane whose axes do not meet as given is refused once, at its declaration** (#819): over
/// an operand line from off `std.y`, what places the plane twice is its own construction — no
/// statement of the body is among the rows — so it is named by its statement, with the spelling
/// that places it once.
#[test]
fn a_plane_over_axes_that_miss_is_refused_at_its_declaration() {
    let src = |from: &str| format!("\
unit mm
use std
use std.place (coords)
component Leaned(lean: line) {{
  normal := plane(u: lean, v: std.y)
  in normal {{
    a := point hint((0, 5))
    a coords(du: 0mm, dv: 5mm) normal
  }}
}}
in std.front {{
  p := point
  fix(({from}, 0)) p
  q := point
  fix((9, 4)) q
  construction l := line(p, q)
}}
x := Leaned(l)
y := Leaned(l)
");
    let got = errors(&src("1"));
    assert_eq!(got.len(), 1, "{got:?}");
    let (code, shown, message) = &got[0];
    assert_eq!((code.as_str(), shown.as_str()), ("E109", "normal := plane(u: lean, v: std.y)"));
    assert!(message.contains("builds `normal` over what places it more than once")
        && message.contains("plane(u: hint(dir: l))"), "{message}");
    // from the origin, held where the frame's `y` is: they meet, and it is placed once
    read(&src("0"));
}

/// **A part placed by two of its axes inside a component states nothing twice** ([0.271],
/// `parts::stands_over`): the frame an instance stands in is held square by a row of the
/// language's own, which two axes stated along square directions say already, so
/// `t.std.top aligned std.top` was a false E109 in a component where it is the usual mate at the
/// top level.  One axis and an angle still take the row, one axis alone still leaves the turn
/// free, and a third relation past the two axes is still said.
#[test]
fn a_part_placed_by_two_axes_in_a_component_states_nothing_twice() {
    let src = |mate: &str| format!("\
unit mm
use std
use std.place (aligned, raised)
component Thing() {{ in std.top {{ p := fix((1mm, 2mm)) point }} }}
component Near() {{
  t := Thing()
  t.std.origin raised(d: 3mm, along: std.x) std.origin
  {mate}
}}
n := Near()
");
    for mate in [
        "t.std.top aligned std.top",
        "t.std.x parallel(sense: same) std.x\n  t.std.z parallel(sense: same) std.z",
        "t.std.z parallel(sense: same) std.z\n  std.x angle(0deg, about: std.z) t.std.x",
    ] {
        let got = errors(&src(mate));
        assert!(got.is_empty(), "{mate}: {got:?}");
    }
    let codes = |mate: &str| -> Vec<String> {
        errors(&src(mate)).into_iter().map(|(code, ..)| code).collect()
    };
    assert_eq!(codes("t.std.z parallel(sense: same) std.z"), ["E108"]);
    let past = codes("t.std.top aligned std.top\n  t.std.x perpendicular std.z");
    assert!(!past.is_empty() && past.iter().all(|c| c == "E109"), "{past:?}");
}
