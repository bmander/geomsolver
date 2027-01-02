//! **A mistake in a set is said, once, where it is written** (#1952): the two sides of a bound on
//! measurements, what a library's family is given, a number with limits, and what follows of each.
//! A document here says exactly what is listed, each at its text.

use gcs_core::program::elaborate;
use crate::common::parse;

const SHEET: &str = "\
unit mm
use std
use std.sets
len := 3mm
ang := 30deg
in std.front {
  o := point
  p0 := point hint((9mm, 2mm))
  fix((0mm, 0mm)) o
  fix((9mm, 2mm)) p0
  l := line(o, p0)
  ring := circle(center: o)
  radius(4mm) ring
}
";

/// What is said of `SHEET` and `body`, and the text each is said at.
fn said(body: &str) -> Vec<(String, String)> {
    let (p, errs) = parse(&format!("{SHEET}{body}\n"));
    assert!(errs.is_empty(), "{body}: {errs:?}");
    elaborate(&p).diags.iter().map(|d| (p.span_text(d.span).unwrap_or("").to_string(),
                                        format!("{} {}", d.code.as_str(), d.message))).collect()
}

fn told(body: &str, says: &[(&str, &str)]) {
    let want: Vec<_> = says.iter().map(|(at, m)| (at.to_string(), m.to_string())).collect();
    assert_eq!(said(body), want, "{body}");
}

/// A set of the condition `cond`, and the same with a solid of it.
fn used_or_not(cond: &str, says: &[(&str, &str)]) {
    told(&format!("hh := {{ q | {cond} }}"), says);
    told(&format!("hh := {{ q | {cond} }}\nb := solid(hh)"), says);
}

/// `distance(q, o) <= 30deg` was a ball of radius 30 mm.  The side that measures nothing is a slot
/// of what the other comes to.
#[test]
fn the_number_a_measurement_is_bounded_by_is_what_it_measures() {
    for (cond, at, slot, want, is) in [
        ("distance(q, o) <= 30deg", "30deg", "distance(q, o)", "Length", "Angle"),
        ("distance(q, o) <= ang", "ang", "distance(q, o)", "Length", "Angle"),
        ("distance(q, o) <= 6mm^2", "6mm^2", "distance(q, o)", "Length", "Length^2"),
        ("distance(q, o) + distance(q, p0) <= 30deg", "30deg", "distance(q, o) + distance(q, p0)",
         "Length", "Angle"),
        ("2 * distance(q, o) <= 30deg", "30deg", "2 * distance(q, o)", "Length", "Angle"),
        ("len * distance(q, o) <= 30mm", "30mm", "len * distance(q, o)", "Length^2", "Length"),
        ("distance(q, o) / len <= 4mm", "4mm", "distance(q, o) / len", "Scalar", "Length"),
    ] {
        let why = format!("E103 `{at}`: `{slot}` is {want}, and this is {is}");
        used_or_not(cond, &[(at, &why)]);
    }
    // the same of the point outside the bound, beside one that holds the solid
    used_or_not("distance(q, o) >= 30deg; distance(q, o) <= 9mm",
                &[("30deg", "E103 `30deg`: `distance(q, o)` is Length, and this is Angle")]);
}

/// A plain number stands for a length where the slot is one, and where the sides agree the
/// dimension is whatever they come to.
#[test]
fn a_bound_of_what_it_measures_says_nothing() {
    for cond in ["distance(q, o) <= 3", "distance(q, o) <= len", "distance(q, o) <= 6mm / 2",
                 "distance(q, o) + distance(q, p0) <= 30mm", "2 * distance(q, o) <= 30",
                 "distance(q, o) + 3mm <= 30mm", "distance(q, o) <= 2 * distance(q, p0) + 3mm",
                 "len * distance(q, o) + len * distance(q, p0) <= len * 30mm",
                 "distance(q, o) / len + distance(q, p0) / len <= 9",
                 "distance(q, o) - distance(q, p0) <= 0"] {
        used_or_not(cond, &[]);
    }
}

/// Two operands do not mix, as they do not in any other number.
#[test]
fn what_is_added_to_a_measurement_is_what_it_is() {
    for (sum, x, y) in [("distance(q, o) + 30deg", "Length", "Angle"),
                        ("distance(q, o) + 3", "Length", "Scalar")] {
        let at = sum.rsplit(' ').next().unwrap();
        let why = format!("E103 `{sum}`: `{x}` and `{y}` cannot be added: + needs one dimension, \
                           not two");
        used_or_not(&format!("{sum} <= 40mm"), &[(at, &why)]);
    }
}

/// A component's own set is read the same, and a number its formal is given is its formal's.
#[test]
fn a_components_bound_is_held_too() {
    told("component F(c: point) := { q | distance(q, c) <= 30deg }\nb := solid(F(o))",
         &[("30deg", "E103 `30deg`: `distance(q, c)` is Length, and this is Angle")]);
    told("component F(c: point, r: Length) := { q | distance(q, c) <= r }\nb := solid(F(o, r: 3))",
         &[]);
}

/// An angle between two faces is bounded by an angle.
#[test]
fn an_angle_measured_is_bounded_by_an_angle() {
    let body = "cyl := solid(std.sets.Rod(l, r: 2mm))\n";
    let says = said(&format!("{body}hh := {{ q | angle(cyl.wall, cyl.wall, at: q) <= 3mm }}"));
    assert!(says.iter().any(|(at, m)| at == "3mm" && m.starts_with("E103")
        && m.ends_with("is Angle, and this is Length")), "{says:?}");
}

/// A ball about a circle, unused, was silent, and used was refused at the use.
#[test]
fn a_family_is_given_what_its_body_asks_for() {
    for (call, at, why) in [
        ("Ball(ring, r: 3mm)", "ring", "`ring` is a circle, and `center` of `std.sets.Ball` is a \
                                         point"),
        ("Ball(center: ring, r: 3mm)", "ring", "`ring` is a circle, and `center` of \
                                                 `std.sets.Ball` is a point"),
        ("Cylinder(ring, r: 3mm)", "ring", "`ring` is a circle, and `about` of \
                                             `std.sets.Cylinder` is a line"),
        ("HalfSpace(l, along: l, d: 2mm)", "l", "`l` is a line, and `o` of `std.sets.HalfSpace` \
                                                  is a point"),
        ("HalfSpace(o, along: p0, d: 2mm)", "p0", "`p0` is a point, and `along` of \
                                                    `std.sets.HalfSpace` is a line"),
        ("Rod(p0, r: 2mm)", "p0", "`p0` is a point, and `about` of `std.sets.Rod` is a line"),
    ] {
        let why = format!("E040 {why}");
        for body in [format!("hh := std.sets.{call}"),
                     format!("hh := std.sets.{call}\nb := solid(hh)"),
                     format!("hh := {{ q | q in std.sets.{call} }}"),
                     format!("b := solid(std.sets.{call})")] {
            told(&body, &[(at, &why)]);
        }
    }
    // what a body takes, whatever its formal is declared, it is given
    for call in ["Ball(l, r: 3mm)", "Ball(std.x, r: 3mm)", "Cylinder(std.x, r: 3mm)",
                 "Cylinder(p0, r: 3mm)", "HalfSpace(o, along: std.x, d: 2mm)", "Rod(l, r: 2mm)"] {
        told(&format!("hh := std.sets.{call}\nb := solid(hh)"), &[]);
    }
}

const NO_LIMITS: &str = "E103 a number is given its limits in a drawing or a component, and not in \
    what a relation word, a set or a traced body states: take it as a number, `word(w)`, and give \
    it its limits where that is used";

/// Each use of a set would state its number anew.  One drawn as a circle states it once.
#[test]
fn a_sets_own_number_is_given_no_limits() {
    used_or_not("q distance(<= 3mm +/- 0.1mm) o", &[("3mm +/- 0.1mm", NO_LIMITS)]);
    told("hh := { q | q distance(3mm +/- 0.1mm) std.origin }", &[("3mm +/- 0.1mm", NO_LIMITS)]);
    told("k := { q | q in std.front; q distance(3mm +/- 0.1mm) o }", &[]);
    told("w := 3mm +/- 0.1mm\nhh := { q | q distance(<= w) o }\nb := solid(hh)", &[]);
}

/// A word's number refused inside a set is the word's, and not besides a solid of nothing.
#[test]
fn what_a_sets_point_is_refused_is_said_once() {
    let says = said("q near(d) c := { q distance(<= d) c }\nk := { q | q near(3mm +/- 0.1mm) o }\n\
                     b := solid(k)");
    assert_eq!(says.iter().map(|(_, m)| &m[..4]).collect::<Vec<_>>(), ["E103"], "{says:?}");
    told("param m: Scalar\nhh := { q | m * distance(q, o) <= 3mm }\nb := solid(hh)",
         &[("b := solid(hh)", "E040 a bound on measurements is a sum of them, each times a number: \
                               two measured are not multiplied")]);
}

/// A solid whose set was refused is not there to be read, and what reads it does not say so.
#[test]
fn what_reads_the_solid_of_a_refused_set_says_nothing() {
    let own = "component F(c: point, r: Length) := { p | p in F(c, r: r + 1mm) }\nparam m: Scalar\n";
    for set in ["{ q | distance(q, o) <= 30deg }", "{ q | m * distance(q, o) <= 3mm }",
                "F(o, r: 1mm)", "std.sets.Ball(ring, r: 3mm)", "std.sets.Ball(o, r: 2deg)"] {
        for read in ["p cut t", "t cut p", "claim p clear(1mm) t", "claim t clear(1mm) p",
                     "u := solid(p)", "u := solid({ q | q in p })"] {
            let says = said(&format!("use std.solids (cut)\n{own}t := solid(std.sets.Ball(o, r: \
                                      2mm))\np := solid({set})\n{read}"));
            assert_eq!(says.len(), 1, "{set}, {read}: {says:?}");
        }
    }
}

/// A family that calls itself without end is that alone, however it is read.
#[test]
fn a_family_without_end_is_said_once() {
    let family = "component F(o: point, r: Length) := { p | p in F(o, r: r + 1mm) }\n\
                  f := F(std.origin, r: 1mm)\n";
    for read in ["b := solid({ q | q distance(<= 3mm) f })",
                 "b := solid({ q | distance(q, f) <= 3mm })",
                 "b := solid({ q | q in f })", "p0 distance(<= 2mm) f"] {
        let says = said(&format!("{family}{read}"));
        assert_eq!(says.len(), 1, "{read}: {says:?}");
        assert!(says[0].1.starts_with("E103 nested more than"), "{read}: {says:?}");
    }
}

/// Of `p in x`, `x` a circle or a line, nothing is a mistake (#1922); of two points, `in` is.
#[test]
fn a_point_is_in_what_is_drawn_and_in_no_point() {
    for not in ["", "claim "] {
        for x in ["ring", "l"] {
            told(&format!("{not}p0 in {x}"), &[]);
        }
        told(&format!("{not}p0 in o"), &[("in", "E040 two points are one point by `p0 coincident o`: \
            `in` puts a point in a set, a line or a curve, and a line in a plane")]);
    }
}

/// A set is no direction, and that is what is said of one given for one.
#[test]
fn a_set_given_for_a_direction_is_said_once() {
    for stated in ["distance(3mm, along: pts)", "distance(<= 3mm, along: pts)"] {
        let says = said(&format!("pts := {{ q | q distance(<= 3mm) o }}\no {stated} p0"));
        assert_eq!(says.len(), 1, "{stated}: {says:?}");
        assert!(says[0].0 == "pts" && says[0].1.starts_with("E040 `along` is a direction")
            && says[0].1.ends_with("not `pts`"), "{stated}: {says:?}");
    }
}

/// A body traced is refused in the code it is where it is drawn, and once for all the curves of it.
#[test]
fn a_traced_bodys_mistake_is_in_its_own_code() {
    for (line, at, code) in [("c distance(nob) a", "nob", "E101"),
                             ("c frob(3mm) a", "frob", "E102"),
                             ("radius(3mm) c", "radius", "E040"),
                             ("c distance(3deg) a", "3deg", "E103")] {
        let arm = format!("component Arm(a: point, t: Length) \
            gives (c: point) {{\n  c := point hint((5mm, 1mm))\n  \
                           a distance(t, along: v) c\n  {line}\n}}\n");
        let trace = "k := trace(Arm(o).c over t in (1mm, 4mm))\n";
        for curves in [trace.to_string(), format!("{trace}{}", trace.replace("k :=", "k2 :="))] {
            let says = said(&format!("{arm}{curves}"));
            assert_eq!(says.len(), 1, "{line}: {says:?}");
            assert!(says[0].0 == at && says[0].1.starts_with(code), "{line}: {says:?}");
        }
        let drawn = said(&format!("{arm}in std.front {{ k := Arm(o, t: 2mm) }}"));
        assert!(drawn.iter().any(|(_, m)| m.starts_with(code)), "{line}: {drawn:?}");
    }
}
