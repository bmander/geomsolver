//! **One word for membership** (§6.21, #1922): `p in X` puts a point in a line, a circle, an arc,
//! a curve, an axis and a plane as it does in a set — each name the whole of what it draws, an
//! arc no more than the arc — and `coincident` stays between two like things.
use gcs_core::constraints::CKind;
use gcs_core::diagnose::{diagnose, Diagnosis, DiagnoseOptions};
use gcs_core::model::Sketch;
use gcs_core::program::{dumps, Elaborated};

use crate::common::{read, refused, text::{dof, solved}};

/// Two points a foot apart, a line, a circle, an arc of a quarter turn, a plane, a frame.
const PAGE: &str = "use std\nuse std.sets\nin std.front {\n  a := point hint((0, 0))\n  \
    b := point hint((40, 0))\n  fix((0mm, 0mm)) a\n  fix((40mm, 0mm)) b\n  l := line(a, b)\n  \
    d := point hint((3, 30))\n  n := line(a, d)\n  k := radius(10mm) circle(center: a)\n  \
    w0 := point hint((20, 0))\n  w1 := point hint((0, 20))\n  fix((20mm, 0mm)) w0\n  \
    a level(u) w1\n  w := arc(center: a, start: w0, end: w1)\n  \
    s := spline(w0, d, w1, b)\n  p := point hint((7, 3))\n  q := point hint((9, 6))\n}\n\
    P := plane(u: std.x, v: std.y)\nf := frame\nax := axis hint(dir: (0, 0, 1))\n";

fn page(lines: &str) -> String {
    format!("{PAGE}{lines}\n")
}

/// The kinds `lines` state beside the page's own, in order.
fn stated(lines: &str) -> Vec<CKind> {
    let kinds = |sk: &Sketch| sk.user_constraints().iter().map(|c| c.kind).collect::<Vec<_>>();
    kinds(&read(&page(lines)).sketch).split_off(kinds(&read(PAGE).sketch).len())
}

fn diagnosed(src: &str) -> (Elaborated, Diagnosis) {
    let mut e = solved(src);
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    (e, d)
}

/// Every kind the ruling names, by the row it is.
#[test]
fn a_point_is_in_what_is_drawn() {
    for (line, kinds) in [
        ("p in l", &[CKind::PointOnLine][..]),
        ("p in k", &[CKind::PointOnCircle]),
        // the arc and no more of its circle
        ("p in w", &[CKind::PointOnCircle, CKind::ArcFraction]),
        ("p in s", &[CKind::PointOnSpline]),
        ("p in line(a, q)", &[CKind::PointOnLine]),
        ("m := point hint((1, 2, 3))\nm in P", &[CKind::PointOnPlane]),
        ("m := point hint((1, 2, 3))\nm in ax", &[CKind::PointOnAxis]),
        ("ax in P", &[CKind::AxisOnPlane]),
        // what stood in the parentheses goes with the word
        ("p in(t == 0.25) l", &[CKind::PointAlongLine]),
        ("p in(t == 0.5) w", &[CKind::PointAlongArc]),
        ("p in(t in (0, 1)) l", &[CKind::PointOnLine, CKind::LineFraction]),
    ] {
        assert_eq!(stated(line), kinds, "{line}");
    }
}

/// A name only its own declaration tells the kind of: a member of an instance, a `path` formal,
/// the point a set is read at.
#[test]
fn a_name_known_late_is_read_as_what_it_is() {
    let on = "component Rail(o: point) \
        gives (l: line, w: arc) {\n  e := point hint((30, 5))\n  f := point hint((-5, 30))\n  \
              l := line(o, e)\n  w := arc(center: o, start: e, end: f)\n  length(30mm) l\n  o level(v) e\n  o level(u) f\n}\n";
    let base = dof(&page(&format!("{on}r := Rail(a) in std.front")));
    assert_eq!(dof(&page(&format!("{on}r := Rail(a) in std.front\np in r.l"))), base - 1);
    assert_eq!(dof(&page(&format!("{on}r := Rail(a) in std.front\np in r.w"))), base - 1);
    let rides = "component Rides(g: path) {\n  m := point hint((5, 5))\n  m in g\n}\n";
    for (g, kind) in [("l", CKind::PointOnLine), ("w", CKind::PointOnCircle),
                      ("s", CKind::PointOnSpline)] {
        // (its point runs on along what it is given, which the promise refuses and this reads past)
        let e = crate::common::read_past_promise(&page(&format!("{rides}r := Rides({g}) in std.front")));
        assert!(e.sketch.user_constraints().iter().any(|c| c.kind == kind), "{g}");
    }
    for g in ["l", "k", "w", "s"] {
        let free = dof(PAGE);
        assert_eq!(dof(&page(&format!("T := {{ z | z in {g} }}\np in T"))), free - 1, "{g}");
    }
}

/// **An arc is only the arc**: a point seeded past its end is brought to it, where its circle
/// would have kept it there; and the whole circle is said by its radius.
#[test]
fn an_arc_is_the_arc_alone() {
    let at = |line: &str| {
        let e = solved(&page(&format!("{line}\na distance(-12mm, along: v) p")).replace("(7, 3)", "(16, -12)"));
        let p = e.map.ent_named("p").unwrap();
        e.sketch.point_xy(p.i())
    };
    assert!((at("p distance(20mm) a").1 + 12.0).abs() < 1e-6);
    let src = page("p in w\na distance(-12mm, along: v) p").replace("(7, 3)", "(16, -12)");
    let mut e = read(&src);
    let r = gcs_core::solve::solve(&mut e.sketch, Default::default());
    assert!(!r.success, "nothing of the arc is below its start");
}

/// One statement is one claim, whose verdict is the arc's and not its circle's.
#[test]
fn a_claim_of_an_arc_is_one_claim() {
    let counts = |at: &str| {
        let (_, d) = diagnosed(&page(&format!("fix({at}) p\nclaim p in w")));
        [d.claims_theorem.len(), d.claims_consuming.len(), d.claims_violated.len()]
    };
    assert_eq!(counts("(12mm, 16mm)"), [1, 0, 0], "on the arc");
    assert_eq!(counts("(12mm, -16mm)"), [0, 0, 1], "on its circle alone");
    assert_eq!(counts("(12mm, 15mm)"), [0, 0, 1], "on neither");
}

/// What is no membership is refused, once, in the words that say what it is.
#[test]
fn what_no_point_is_in_is_refused() {
    let no = |line: &str, needle: &str, at: &str| {
        refused(&page(line), "E040", needle, at);
        let (prog, _, _) = gcs_core::library::parse_linked(&page(line));
        let said = gcs_core::program::elaborate(&prog).diags;
        assert_eq!(said.len(), 1, "{line}: {:?}", said.iter().map(|d| &d.message).collect::<Vec<_>>());
    };
    no("p in q", "`p coincident q`", "in");
    no("l in n", "`l coincident n`", "in");
    no("p not in l", "have no inside", "not in");
    no("p not in P", "have no inside", "not in");
    no("P in p", "`p in P`", "in");
    no("k in l", "`in` does not relate a circle to a line", "in");
    no("p in(t in (0, 1)) k", "a circle has no start or end", "t");
}

/// The printer and the lift write the word back.
#[test]
fn it_prints_as_it_was_written() {
    for line in ["p in l", "p in w", "p in s hint(t: 1)", "p in(t == 0.25) l",
                 "p in(t in (0, 1)) w"] {
        let src = page(line);
        let (mut prog, errs) = crate::common::parse(&src);
        assert!(errs.is_empty(), "{line}: {errs:?}");
        let text = gcs_core::syntax::render_flat(&mut prog).unwrap().to_string();
        assert!(text.contains(line), "{line}\n{text}");
        let flat = dumps(&read(&src).sketch);
        assert!(!flat.contains("coincident"), "{flat}");
        assert_eq!(read(&flat).sketch.user_constraints().len(),
                   read(&src).sketch.user_constraints().len(), "{line}\n{flat}");
    }
}

/// **The retired spelling** (#1922): a point `coincident` with what it is in is refused, once and
/// either way round, naming the membership; and so is the shorthand.  Two like things are
/// `coincident` as ever.
#[test]
fn a_point_and_what_holds_it_are_not_coincident() {
    for (line, needle) in [
        ("p coincident l", "`p in l`"), ("l coincident p", "`p in l`"), ("p @ l", "`p in l`"),
        ("p coincident k", "`p in k`"), ("p coincident P", "`p in P`"),
        ("P coincident p", "`p in P`"), ("l coincident P", "`l in P`"),
        ("p coincident(t == 0.25) l", "`p in(…) l`"), ("claim p coincident l", "`p in l`"),
        ("p coincident w", "k equal w"),
    ] {
        let (prog, _, _) = gcs_core::library::parse_linked(&page(line));
        let said = gcs_core::program::elaborate(&prog).diags;
        assert_eq!(said.len(), 1, "{line}: {:?}", said.iter().map(|d| &d.message).collect::<Vec<_>>());
        assert_eq!(said[0].code.as_str(), "E040", "{line}");
        assert!(said[0].message.contains(needle), "{line}: {}", said[0].message);
    }
    for line in ["p coincident q", "p @ q", "l coincident n"] {
        solved(&page(line));
    }
}

/// A line is the infinite line after `every` and `some` too, where no bound is kept all along it:
/// the piece of it is a `Segment`.
#[test]
fn a_whole_line_is_not_ranged_over() {
    for line in ["every m in l: m distance(<= 90mm) q", "some m in l: m distance(<= 90mm) q",
                 "claim every m in l: m distance(<= 90mm) q"] {
        refused(&page(line), "E040", "std.sets.Segment(a, b)", "l");
    }
    let solid = page("cap := solid({ x | some z in l: x in std.sets.Segment(d, z) })");
    refused(&solid, "E040", "std.sets.Segment(l.p1, l.p2)", "l");
}

/// A line remembers the two points it is drawn between: how far past them a point in it stands.
#[test]
fn a_point_past_the_ends_is_said() {
    let said = |x: &str| {
        let e = solved(&page(&format!("p in(t == {x}) l")));
        gcs_core::report::past_ends(&e.sketch, &e.map, "p")
    };
    assert!(said("0.5").is_empty() && said("0").is_empty() && said("1").is_empty());
    for (x, end) in [("1.5", "past b"), ("-0.5", "past a")] {
        let one = said(x);
        assert!(one.len() == 1 && one[0].contains(end) && one[0].contains("an end of `l`"), "{one:?}");
    }
}
