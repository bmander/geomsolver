//! **A mistake made in a call or a use is said there, once** (#1970): what a component, a set or a
//! relation word is given is held to what its body asks, the library's and an author's own by one
//! rule, and what the body would make of it is not said besides.

use crate::common::parse;
use gcs_core::program::elaborate;

const SHEET: &str = "\
unit mm
use std
use std.sets
use std.solids (cut)
use std.place (horizontal)
use std.rounds (round, chamfer, shell)
in std.front {
  a := point
  b := point hint((9mm, 2mm))
  fix((0mm, 0mm)) a
  fix((9mm, 2mm)) b
  ring := circle(center: a)
  radius(4mm) ring
  p0 := point hint((0, 0))
  p1 := point hint((20, 0))
  p2 := point hint((20, 20))
  p3 := point hint((0, 20))
  fix((0mm, 0mm)) p0
  fix((20mm, 0mm)) p1
  fix((20mm, 20mm)) p2
  fix((0mm, 20mm)) p3
  pa := line(p0, p1)
  pb := line(p1, p2)
  pc := line(p2, p3)
  pd := line(p3, p0)
}
p := face(pa, pb, pc, pd)
body := solid(std.solids.Prism(p, from: 0mm, to: 10mm))
";

/// What is said of `SHEET` and `doc`, and the text each is said at, as it is written.
fn said(doc: &str) -> Vec<(String, String)> {
    let (p, errs) = parse(&format!("{SHEET}{doc}\n"));
    assert!(errs.is_empty(), "{doc}: {errs:?}");
    let mut says: Vec<_> = elaborate(&p).diags.iter().map(|d| (d.span.lo, (
        p.span_text(d.span).unwrap_or("").to_string(),
        format!("{} {}", d.code.as_str(), d.message)))).collect();
    says.sort();
    says.into_iter().map(|(_, s)| s).collect()
}

fn told(doc: &str, says: &[(&str, &str)]) {
    let want: Vec<_> = says.iter().map(|(at, m)| (at.to_string(), m.to_string())).collect();
    assert_eq!(said(doc), want, "{doc}");
}

/// The components and words an author might write beside the library's, each asking what one of
/// those does.
const OWN: &str = "\
component Bb(c: point, r: Length) := { q | q distance(<= r) c }
component Cc(c: point, r: Length) { in std.front { z := point
  z distance(r) c
  z distance(r, along: u) c } }
component Oo(c: point, r: Length) { i := Cc(c, r: r)
  j := Cc(c, r: 2 * r) }
q near(d) c := q distance(d) c
q nearer(d) c := { q distance(d + 1mm) c
  q distance(d + 2mm, along: u) c }
q about(d) c := { q nearer(d: d) c }
";

fn own(doc: &str, says: &[(&str, &str)]) {
    told(&format!("{OWN}{doc}"), says);
}

const PAST: &str = "E101 no such entity: `ring.nosuch`";

/// A path past what is drawn was said where the body read it, or nowhere.
#[test]
fn a_path_past_what_is_drawn_is_said_where_it_is_given() {
    // (a line has no `u`, which `tangent(at:)` reads of a plane: no text of the author's)
    told("cone := std.sets.Cone(pa, half: 30deg)\npa tangent(at: b) boundary(cone)",
         &[("tangent(at: b)", "E040 a set is touched at a point by a plane, `P tangent(at: b) \
                               boundary(cone)`, not by a line")]);
    for call in ["std.sets.Ball(ring.nosuch, r: 3mm)", "std.Turned(ring.nosuch, a)",
                 "Bb(ring.nosuch, r: 3mm)", "Cc(ring.nosuch, r: 3mm)", "Oo(ring.nosuch, r: 3mm)"] {
        own(&format!("hh := {call}"), &[("ring.nosuch", PAST)]);
    }
    for set in ["std.sets.Ball(ring.nosuch, r: 3mm)", "Bb(ring.nosuch, r: 3mm)"] {
        own(&format!("hh := {set}\nbb := solid(hh)"), &[("ring.nosuch", PAST)]);
        own(&format!("hh := {{ q | q in {set} }}"), &[("ring.nosuch", PAST)]);
        own(&format!("bb := solid({set})"), &[("ring.nosuch", PAST)]);
    }
    own("repeat 3 { hh := Cc(ring.nosuch, r: 3mm) }", &[("ring.nosuch", PAST)]);
    own("in std.front { a horizontal ring.nosuch }", &[("ring.nosuch", PAST)]);
    own("hh := std.sets.Ball(ring.center.nosuch, r: 3mm)",
        &[("ring.center.nosuch", "E101 no such entity: `ring.center.nosuch`")]);
    own("hh := std.sets.Ball(std.front.nosuch, r: 3mm)",
        &[("std.front.nosuch", "E040 a plane has u, v, origin, not `nosuch`")]);
    told("component G(g: group) \
        gives (z: Length) { in std.front { z := point\n  z distance(2mm) g.c } }\n\
          h := G({ c: ring.nosuch })", &[("ring.nosuch", PAST)]);
    // and a number a thing has is no entity
    for call in ["std.sets.Ball(ring.radius, r: 3mm)", "Bb(ring.radius, r: 3mm)",
                 "Cc(ring.radius, r: 3mm)"] {
        let f = if call.starts_with("std") { "center" } else { "c" };
        own(&format!("hh := {call}"), &[("ring.radius",
            &format!("E103 `{f}` wants an entity, and `ring.radius` is a number"))]);
    }
}

/// A number given for what is drawn, or nothing given, is that alone.
#[test]
fn what_is_given_no_entity_is_that_alone() {
    let twice = "(face(p)) * 1mm";
    told(&format!("bb := solid(std.solids.Prism({twice}, from: 0mm, to: 5mm))"),
         &[(twice, &format!("E103 `section` wants an entity, and `{twice}` is a number"))]);
    for (call, f) in [("std.Turned(p * 1mm, a)", "o"), ("Cc(p * 1mm, r: 2mm)", "c"),
                      ("Oo(p * 1mm, r: 2mm)", "c"), ("Bb(p * 1mm, r: 2mm)", "c"),
                      ("std.sets.Ball(p * 1mm, r: 2mm)", "center")] {
        let why = format!("E103 `{f}` wants an entity, and `p * 1mm` is a number");
        own(&format!("hh := {call}"), &[("p * 1mm", &why)]);
        if f == "center" || call.starts_with("Bb") {
            own(&format!("bb := solid({call})"), &[("p * 1mm", &why)]);
            own(&format!("hh := {{ q | q in {call} }}"), &[("p * 1mm", &why)]);
        }
    }
    own("hh := Oo(r: 2mm)", &[("hh := Oo(r: 2mm)", "E103 missing point argument `c`")]);
    own("hh := Cc(hint((1, 2)), r: 2mm)",
        &[("hint((1, 2))", "E103 `c` is not a number, so there is nothing to seed")]);
    // and a curve of the call is none
    let arm = "component Arm(a: point, t: Length) \
        gives (c: point) {\n  c := point hint((5mm, 1mm))\n  a distance(t, \
               along: v) c\n  a distance(1mm, along: u) c\n}\n";
    for (given, why) in [("p * 1mm", "E103 `a` wants an entity, and `p * 1mm` is a number"),
                         ("nosuch", "E101 no such entity: `nosuch`"), ("ring.nosuch", PAST),
                         ("ring", "E040 `ring` is a circle, and `a` of `Arm` is a point")] {
        told(&format!("{arm}k := trace(Arm({given}).c over t in (1mm, 4mm))"), &[(given, why)]);
    }
}

/// A circle for a point was said by each statement of the body, in the library's text.
#[test]
fn a_call_is_given_the_kind_its_body_asks_for() {
    // (a set of a circle's points is the circle, and a solid is the inside of a set: #1922)
    let on = "component On(b: solid) := { q | q in b }\n";
    told(&format!("{on}k := On(ring)"), &[]);
    told("component Of(b: solid) { on := { q | q in b }\n  s := solid(on) }\nk := Of(ring)",
         &[("ring", "E040 `ring` is a circle, and `b` of `Of` is a solid")]);
    // (a closed curve stands for the face it bounds, handed on or not: #1923)
    told("component Slab(f: face, h: Length) { s := solid(std.solids.Prism(f, from: 0mm, to: h)) }\n\
          s0 := Slab(ring, h: 2mm)\ns1 := solid(std.solids.Prism(ring, from: 0mm, to: 2mm))", &[]);
    for (call, f, of, is) in [
        ("std.Turned(ring, a)", "o", "std.Turned", "a point"),
        ("std.rounds.Grown(ring, d: 2mm)", "B", "std.rounds.Grown", "a solid"),
        ("Cc(ring, r: 2mm)", "c", "Cc", "a point"), ("Oo(ring, r: 2mm)", "c", "Oo", "a point"),
        ("Bb(ring, r: 2mm)", "c", "Bb", "a point"),
    ] {
        own(&format!("hh := {call}"),
            &[("ring", &format!("E040 `ring` is a circle, and `{f}` of `{of}` is {is}"))]);
    }
    // through a word the body uses, and a kind the body takes as well is taken
    own("component Ww(c: point) { in std.front { z := point\n  z near(2mm) c } }\nhh := Ww(ring)",
        &[("ring", "E040 `ring` is a circle, and `c` of `Ww` is a point")]);
    told("component Ll(c: line) { in std.front { z := point hint((3mm, 0mm))\n  \
          z in c } }\nhh := Ll(std.x)", &[]);
    // what a `when` that does not hold would make of it is nothing
    told("component Mm(c: point, r: Length) {\n  when r > 1mm { in std.front { z := point\n    \
          z distance(r) c } }\n}\nhh := Mm(ring, r: 0mm)", &[]);
}

/// The definition's own mistake is said in the definition, whatever a call gives it.
#[test]
fn a_definitions_own_mistake_is_said_there() {
    told("component Dd(c: circle) { in std.front { z := point\n  z distance(2mm) c } }\n\
          hh := Dd(ring)",
         &[("distance(2mm)", "E040 `distance` does not relate a point to a circle")]);
    told("component Dd(c: point) { in std.front { z := point\n  z distance(2mm) c\n  w := point\n  \
          z distance(2deg) w } }\nhh := Dd(ring.nosuch)",
         &[("z distance(2deg) w", "E103 `2deg`: `d` is Length, and this is Angle"),
           ("ring.nosuch", PAST)]);
    // a word's, once for the use that states it
    let says = said("q near(d) c := { q distance(d + 1mm + 1deg) c }\n\
                     in std.front { a near(2mm) b }");
    assert_eq!(says.len(), 1, "{says:?}");
    assert!(says[0].1.starts_with("E103 `d + 1mm + 1deg`: `Length` and `Angle`"), "{says:?}");
}

/// What a word's number is, is what its body reads it as: said of the one given.
#[test]
fn a_words_number_is_held_to_what_its_body_reads_it_as() {
    for (used, at, name) in [
        ("body.pa round(r: 2deg) body.far", "2deg", "r"),
        ("body.pa chamfer(d: 2deg) body.far", "2deg", "d"),
        ("body.near shell(t: 2deg) body", "2deg", "t"),
        ("round(2deg) body", "2deg", "r"), ("shell(2deg) body", "2deg", "t"),
        ("claim body.pa round(r: 2deg) body.far", "2deg", "r"),
        ("param r0: Angle\nbody.pa round(r: r0) body.far", "r0", "r"),
        ("in std.front { a near(2deg) b }", "2deg", "d"),
        ("in std.front { a nearer(2deg) b }", "2deg", "d"),
        ("in std.front { a about(2deg) b }", "2deg", "d"),
        ("hh := { q | q near(2deg) a }", "2deg", "d"),
        ("hh := { q | q nearer(2deg) a }\nbb := solid(hh)", "2deg", "d"),
    ] {
        own(used, &[(at, &format!("E103 `{at}`: `{name}` is Length, and this is Angle"))]);
    }
    // a plain number is of the slot it is put in, and each use says its own
    for fits in ["body.pa round(r: 2) body.far", "body.pa round(r: 2mm) body.far",
                 "in std.front { b nearer(3) a }"] {
        let says = said(&format!("{OWN}{fits}"));
        assert!(says.iter().all(|(_, m)| !m.starts_with("E103")), "{fits}: {says:?}");
    }
    let why = "E103 `2deg`: `r` is Length, and this is Angle";
    told("body.pa round(r: 2deg) body.far\nbody.pb round(r: 2deg) body.far",
         &[("2deg", why), ("2deg", why)]);
}

/// A second mistake beside the first is said as well.
#[test]
fn two_mistakes_are_two() {
    let turned = "E103 `2deg`: `r` is Length, and this is Angle";
    own("nosuch round(r: 2deg) body.far",
        &[("nosuch", "E101 no such entity: `nosuch`"), ("2deg", turned)]);
    own("hh := std.sets.Ball(ring.nosuch, r: 3deg)",
        &[("ring.nosuch", PAST), ("r: 3deg", "E103 `r` is Length, and this is Angle")]);
    own("bb := solid(std.solids.Prism(p * 1mm, from: 2deg, to: 5mm))",
        &[("p * 1mm", "E103 `section` wants an entity, and `p * 1mm` is a number"),
          ("from: 2deg", "E103 `from` is Length, and this is Angle")]);
    own("hh := std.Turned(ring, p * 1mm)",
        &[("ring", "E040 `ring` is a circle, and `o` of `std.Turned` is a point"),
          ("p * 1mm", "E103 `t` wants an entity, and `p * 1mm` is a number")]);
    let none = "E101 no such entity: `nob`";
    let way = "E040 `along` is a direction — `u`, `v` or `n`, an axis or a line — not `nowhere`";
    told("in std.front { a distance(3deg) nob }",
         &[("3deg", "E103 `3deg`: `d` is Length, and this is Angle"), ("nob", none)]);
    told("in std.front { a distance(3mm, along: nowhere) nob }",
         &[("nowhere", way), ("nob", none)]);
}

/// A relation with nothing to relate was refused besides for not knowing what its operands are.
#[test]
fn a_relation_of_what_is_nothing_is_said_of_that() {
    for stated in ["a distance(3mm) nob", "a distance(3mm, along: u) nob", "a coincident nob",
                   "pa parallel nob", "a distance(<= 3mm) nob", "radius(3mm) nob"] {
        told(&format!("in std.front {{ {stated} }}"), &[("nob", "E101 no such entity: `nob`")]);
    }
}

/// A curve over a body a relation was left out of would be told what is left free in it, which
/// follows from that: of an instance, or along a parameter of the whole drawing.
#[test]
fn nothing_is_traced_of_what_a_relation_was_left_out_of() {
    let body = "component Arm(a: point, t: Length) \
        gives (c: point) {\n  c := point hint((5mm, 1mm))\n  a \
                distance(t, along: u) c\n  c distance(1mm) nob\n}\n";
    let none = ("nob", "E101 no such entity: `nob`");
    told(&format!("{body}in std.front {{ k := Arm(a, t: 2mm) }}\nw := trace(k.c over t in (1mm, \
                   4mm))"), &[none]);
    told(&format!("param s: Length over (1mm, 4mm)\n{body}in std.front {{ k := Arm(a, t: s) }}\n\
                   w := trace(k.c over s)"), &[none]);
}

/// A solid of what is nothing says so once, in the list as in what is printed of it.
#[test]
fn a_solid_of_what_is_nothing_is_said_once() {
    told("bb := solid(std.solids.Prism(nosuch, from: 0mm, to: 5mm))",
         &[("nosuch", "E101 no such entity: `nosuch`")]);
    told("bb := solid(std.solids.Revolution(p, about: nosuch))",
         &[("nosuch", "E101 no such entity: `nosuch`")]);
}

/// The ends of an interval were refused for being no number, whatever was wrong with them.
#[test]
fn an_interval_whose_ends_do_not_add_says_so() {
    for (range, end, x, y) in [("(1mm, 3mm + 2deg)", "3mm + 2deg", "Length", "Angle"),
                               ("(1mm + 2, 3mm)", "1mm + 2", "Length", "Scalar")] {
        let says = said(&format!("in std.front {{ a distance(in: {range}) b }}"));
        assert_eq!(says.iter().map(|(_, m)| m.clone()).collect::<Vec<_>>(),
                   [format!("E103 `{end}`: `{x}` and `{y}` cannot be added: + needs one dimension, \
                             not two")], "{range}");
    }
}

const NO_LIMITS: &str = "E103 a number is given its limits in a drawing or a component, and not in \
    what a relation word, a set or a traced body states: take it as a number, `word(w)`, and give \
    it its limits where that is used";

/// Limits given to a word in a set stood nowhere in the text, and unused said nothing.
#[test]
fn limits_given_a_word_in_a_set_are_said_there() {
    for doc in ["hh := { q | q near(3mm +/- 0.1mm) a }",
                "hh := { q | q near(3mm +/- 0.1mm) a }\nbb := solid(hh)"] {
        own(doc, &[("3mm +/- 0.1mm", NO_LIMITS)]);
    }
}

/// A direction that is none was told, in a traced body, that it was one in space.
#[test]
fn a_traced_direction_that_is_none_is_told_so() {
    let body = "component Arm(a: point, t: Length) \
        gives (c: point) {\n  c := point hint((5mm, 1mm))\n  a \
                distance(t, along: v) c\n  a distance(1mm, along: nob) c\n}\n";
    let why = "E040 `along` is a direction — `u`, `v` or `n`, an axis or a line — not `nob`";
    told(&format!("{body}k := trace(Arm(a).c over t in (1mm, 4mm))"), &[("nob", why)]);
    told(&format!("{body}in std.front {{ k := Arm(a, t: 2mm) }}"), &[("nob", why)]);
}
