//! **What a face measures** (#993, [0.318]): `radius(a)` and `area(a)` in a set of faces' condition,
//! compared with a number.  Asked of `faces_queried`'s block, drawn and given by a file: 40 × 30 ×
//! 20, drilled through along z by a hole of radius 6.
use std::f64::consts::PI;

use gcs_core::model::EntRef;
use gcs_core::program::solid_diagnostics;

use crate::common::close;
use crate::common::linked::{linked_with, solving};
use crate::common::rounds::exported;
use crate::faces_queried::{one, read, whole, DRAWN, GIVEN, USES};

/// How many faces of `of` are in the set of condition `cond`, over `body` with `more` before it, and
/// what is said.
pub(crate) fn chosen(body: &str, more: &str, of: &str, cond: &str) -> (usize, Vec<String>) {
    let (_, e, diags) = read(body, &format!("{more}chosen := {{ a | a in {of}.faces; {cond} }}\n\
        repeat a in chosen {{\n  m := point\n  fix((0mm, 0mm, 0mm)) m\n}}\n"));
    let mut said: Vec<String> = diags.iter().map(|d| format!("{}: {}", d.code.as_str(), d.message)).collect();
    if !e.ok() {
        return (0, said);
    }
    let e = solving(e);
    said.extend(solid_diagnostics(&e.sketch, &e.map, &e.program).iter()
        .map(|d| format!("{}: {}", d.code.as_str(), d.message)));
    let made = (0..e.sketch.points.len()).filter_map(|i| e.map.name_of(EntRef::point(i)))
        .filter(|n| n.as_str() == "m" || n.ends_with(".m")).count();
    (made, said)
}

/// **Chosen by a radius and by an area**, exactly, in the document's arithmetic and beside every
/// other condition.  A face with no one radius is in no set by its radius, `!=` included, and in
/// the set of those a comparison does not hold of.
#[test]
fn faces_are_chosen_by_what_they_measure() {
    for body in [DRAWN, GIVEN] {
        for (cond, n) in [
            ("radius(a) == 6mm", 1), ("radius(a) == 0.6cm", 1), ("radius(a) * 2 == 12mm", 1),
            ("radius(a) == r", 1), ("radius(a) > 5mm; radius(a) < 7mm", 1), ("radius(a) >= 6mm", 1),
            ("radius(a) == 6mm; a parallel std.z", 1), ("radius(a) == 6mm or t in a", 2),
            ("not (radius(a) == 6mm); area(a) > 0mm^2", 6),
            ("area(a) > 1000mm^2", 2), ("area(a) == 800mm^2", 2), ("area(a) == 40mm * 15mm", 2),
            ("area(a) == 2 * pi * r * 20mm", 1), ("area(a) > 700mm^2 and a parallel std.z", 3),
            ("area(a) == 1200mm^2 - pi * r^2; a perpendicular std.z", 2),
            ("area(a) / radius(a) > 125mm", 1),
        ] {
            assert_eq!(chosen(body, "r := 6mm\n", "part", cond), (n, vec![]), "{cond}");
        }
        for cond in ["radius(a) != 6mm", "radius(a) == 3mm", "area(a) < 1mm^2"] {
            let (n, said) = chosen(body, "", "part", cond);
            assert!(n == 0 && said.len() == 1 && said[0].starts_with("W116")
                    && said[0].contains(&format!("of which `{cond}` does not hold")), "{cond}: {said:?}");
        }
    }
    // two faces compared, one of them a block's
    let more = "wall := { a | a in part.faces; radius(a) == 6mm }\nrepeat w in wall {\n  \
        more := { a | a in part.faces; area(a) > area(w) }\n  more round(r: 1mm) more\n}\n";
    for body in [DRAWN, GIVEN] {
        let (_, e, diags) = read(body, more);
        assert!(diags.is_empty(), "{diags:?}");
        let v = gcs_core::brep::props::volume(&exported(&solving(e), "part"));
        // the four edges 40 long, of the two long sides with the top and the bottom
        close(v, whole() - 4.0 * 40.0 * (1.0 - PI / 4.0));
    }
}

/// A sphere's radius is its own and a cone has none; a document in inches measures in inches; and
/// a face a Boolean ate has nothing to measure.
#[test]
fn what_measures_what() {
    let ball = "ball := solid(std.sets.Ball(p, r: 5mm))\n";
    assert_eq!(chosen(DRAWN, ball, "ball", "radius(a) == 5mm; area(a) == 100mm^2 * pi"), (1, vec![]));
    let cap = "cap := solid(std.solids.Prism(face(south, east, north, west), from: 19mm, to: 30mm))\n\
               cap cut part\n";
    let (n, said) = chosen(DRAWN, cap, "part", "area(a) < 1mm^2");
    assert!(n == 0 && said.len() == 1, "{said:?}");
    assert_eq!(chosen(DRAWN, cap, "part", "area(a) == 40mm * 19mm").0, 2);
    let inches = |t: &str| t.replace("unit mm", "unit in").replace("0mm", "0in");
    for (cond, n) in [("radius(a) == 6in", 1), ("radius(a) == 152.4mm", 1), ("area(a) > 1000in^2", 2)] {
        let text = inches(&format!("{USES}{DRAWN}")) + &format!(
            "chosen := {{ a | a in part.faces; {cond} }}\nrepeat a in chosen {{\n  m := point\n  \
             fix((0in, 0in, 0in)) m\n}}\n");
        let (prog, said) = linked_with(&text, &|_| None);
        assert!(said.is_empty(), "{said:?}");
        let e = gcs_core::program::elaborate(&prog);
        assert!(e.diags.is_empty(), "{:?}", e.diags);
        let made = (0..e.sketch.points.len()).filter_map(|i| e.map.name_of(EntRef::point(i)))
            .filter(|n| n.ends_with("m")).count();
        assert_eq!(made, n, "{cond}");
    }
}

/// **Measured where the drawing solves**: a hole seeded at a third of the radius it is held to.
#[test]
fn a_face_is_measured_where_the_drawing_solves() {
    let seeded = DRAWN.replace("hint(r: 6)", "hint(r: 2)");
    assert_ne!(seeded, DRAWN);
    assert_eq!(chosen(&seeded, "", "part", "radius(a) == 6mm"), (1, vec![]));
    assert_eq!(chosen(&seeded, "", "part", "area(a) < 700mm^2"), (2, vec![]));
}

/// What is not a face's to measure, a number of another dimension, and a `when` that asks: refused
/// once, naming what is.
#[test]
fn what_is_no_measure_of_a_face() {
    let set = |cond: &str| format!("l := line(p, t)\nc := {{ a | a in part.faces; {cond} }}\nround(r: 1mm) c\n");
    for (cond, code, words) in [
        ("radius(a) == 3", "E103", "cannot be compared"),
        ("area(a) > 3mm", "E103", "cannot be compared"),
        ("radius(a.side) == 3mm", "E103", "a path past the face `a`"),
        ("area(part) > 3mm^2", "E103", "`part` is not one face"),
        ("radius(nought) > 3mm", "E101", "`nought` is nothing drawn here"),
        ("radius(a) > nought", "E101", "`nought` is not a number"),
        ("length(l) > 3mm", "E107", "`length(l)`"),
        ("area(l) > 3mm^2", "E107", "`area(l)`"),
        ("radius(a) > length(l)", "E107", "`length(l)`"),
    ] {
        one(&set(cond), code, &[words]);
    }
    for cond in ["radius(part.near) == 3mm", "area(part.near) > 3mm^2"] {
        let (_, _, d) = read(DRAWN, &format!("when {cond} {{ m := point }}\n"));
        assert!(d.len() == 1 && d[0].code.as_str() == "E100" && d[0].message.contains("a set of them"),
                "{d:?}");
    }
    // the word of `std.measures` is a word still, and a function called `area` a function
    let (_, _, d) = read(DRAWN, "use std.measures (area)\nclaim area(>= 80mm^2) part.near\n");
    assert!(d.is_empty(), "{d:?}");
}
