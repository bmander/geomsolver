//! **Faces chosen by a point on them** (#993 stage 3, [0.291]): `when p in a`, `p` a drawn point
//! and `a` a face a block runs over, holds where the point is on the face — the notation of sets,
//! asked — so a face of a body a file gives, which has no name to write, is chosen by what is true
//! of it, and the same face is chosen whatever order the file lists them in.  And a given body's
//! faces are run over as any solid's are: `round(r: …) part` was silently nothing over one.
use std::f64::consts::PI;

use gcs_core::brep::props;
use gcs_core::program::{elaborate, Diag, Elaborated};

use crate::common::linked::{linked_with, solving};
use crate::common::rounds::{exported, kinds};
use crate::common::close;

const DRILLED: &str = include_str!("../../cad-kernel/tests/step_file/drilled_ap214.step");
const INCH: &str = include_str!("../../cad-kernel/tests/step_file/drilled_inch.step");

/// A 40 × 30 × 20 block, drilled through along z by a hole of radius 6 about (20, 15).
const GIVEN: &str = "unit mm\nuse bracket\nuse std\nuse std.solids\nuse std.rounds (round)\n\
    part := solid(bracket)\n";

/// `GIVEN` and `more`, the file read being `file`, solved; and every diagnostic.
fn read(file: &str, more: &str) -> (Elaborated, Vec<Diag>) {
    let (prog, mut diags) = linked_with(&format!("{GIVEN}{more}"),
                                        &|name| (name == "bracket").then(|| file.to_string()));
    let e = elaborate(&prog);
    diags.extend(e.diags.iter().cloned());
    (solving(e), diags)
}

fn part(file: &str, more: &str) -> gcs_core::brep::topo::Brep {
    let (e, diags) = read(file, more);
    let solved = gcs_core::program::solid_diagnostics(&e.sketch, &e.map, &e.program);
    assert!(diags.is_empty() && solved.is_empty(), "{more}: {diags:?} {solved:?}");
    exported(&e, "part")
}

/// The block's volume, and what rounding each rim of its hole to 1 takes: the corner a quarter
/// disc leaves of a unit square, `1 − π/4`, carried round at its centroid.
fn whole() -> f64 { 40.0 * 30.0 * 20.0 - PI * 36.0 * 20.0 }
fn rim() -> f64 {
    // the square less the quarter disc: area, and its moment from the wall
    let (area, moment) = (1.0 - PI / 4.0, 0.5 - (PI / 4.0 - 1.0 / 3.0));
    2.0 * PI * (6.0 * area + moment)
}

/// Every edge of a body a file gives, in one word: twelve quarter cylinders, eight balls and the
/// hole's two rims, to the closed form.
#[test]
fn every_edge_of_a_given_body_is_rounded() {
    let b = part(DRILLED, "round(r: 1mm) part\n");
    let k = kinds(&b);
    assert_eq!((k["cylinder"], k["sphere"], k["torus"], k["plane"]), (13, 8, 2, 6), "{k:?}");
    let (x, y, z) = (38.0, 28.0, 18.0);
    let ball = x * y * z + 2.0 * (x * y + y * z + z * x) + PI * (x + y + z) + 4.0 * PI / 3.0;
    close(props::volume(&b), ball - PI * 36.0 * 20.0 - 2.0 * rim());
}

/// The face through a point: the hole's wall, by a point of it, rounded where it meets the block —
/// two rims and nothing else — the same whichever way the file lists its faces, and from the file
/// in inches.
#[test]
fn the_face_through_a_point_is_chosen() {
    let at = DRILLED.find("CLOSED_SHELL(").unwrap();
    let open = at + DRILLED[at..].find("(#").unwrap() + 1;
    let close_at = open + DRILLED[open..].find(')').unwrap();
    let mut faces: Vec<&str> = DRILLED[open..close_at].split(',').collect();
    faces.reverse();
    let turned = format!("{}{}{}", &DRILLED[..open], faces.join(","), &DRILLED[close_at..]);
    for file in [DRILLED, INCH, &turned] {
        let b = part(file, "p := point\nfix((26mm, 15mm, 10mm)) p\n\
            repeat a in part { when p in a { a round(r: 1mm) part } }\n");
        let k = kinds(&b);
        assert_eq!((k["torus"], k["cylinder"], k["plane"]), (2, 1, 6), "{k:?}");
        close(props::volume(&b), whole() - 2.0 * rim());
    }
}

/// A point on the edge of two faces is on both, and `p in a and q in b` is that edge.
#[test]
fn a_point_on_an_edge_is_on_both_its_faces() {
    let points = "in std.top {\n  p := point hint((40, 12))\n  fix((40, 12)) p\n}\n";
    let b = part(DRILLED, &format!("{points}repeat a in part {{ repeat b in part {{\n\
        when p in a and p in b and a != b {{ a round(r: 1mm) b }} }} }}\n"));
    assert_eq!(kinds(&b)["cylinder"], 2);
    close(props::volume(&b), whole() - 30.0 * (1.0 - PI / 4.0));
}

/// The point is the drawing's, read where it solves: seeded off the body, stood on the hole's rim
/// side of the top by its distances, it chooses the top.
#[test]
fn the_point_is_read_where_the_drawing_solves() {
    let b = part(DRILLED, "in std.front {\n  o := point\n  fix((0, 0)) o\n  p := point hint((90, 90))\n\
        o distance(35mm, along: u) p\n  o distance(20mm, along: v) p\n}\n\
        repeat a in part { when p in a { a round(r: 1mm) part } }\n");
    // the edge `y = 0`, `z = 20` is the top's and the front's: every edge of the two
    let k = kinds(&b);
    assert_eq!((k["torus"], k["cylinder"]), (1, 1 + 7), "{k:?}");
}

/// **A point on no face is said** (W122), once, at the statement, and how far the nearest is;
/// and what is no point drawn is refused.
#[test]
fn a_point_on_no_face_is_said() {
    let off = "p := point\nfix((26mm, 15mm, 22.5mm)) p\n\
        repeat a in part { when p in a { a round(r: 1mm) part } }\n";
    let (e, _) = read(DRILLED, off);
    let said = gcs_core::program::solid_diagnostics(&e.sketch, &e.map, &e.program);
    assert_eq!(said.len(), 1, "{said:?}");
    assert_eq!((said[0].code.as_str(), said[0].message.as_str()), ("W122",
        "`p` is on none of the faces of `part` asked of it, the nearest 2.5mm away, so nothing is \
         made of a face it is on"));
    // a face chosen by the point's being off it is a face chosen
    let (e, diags) = read(DRILLED, &off.replace("p in a", "p not in a and a perpendicular std.z"));
    assert!(diags.is_empty(), "{diags:?}");
    let said = gcs_core::program::solid_diagnostics(&e.sketch, &e.map, &e.program);
    assert!(said.is_empty(), "{said:?}");
    let (prog, _) = linked_with(&format!("{GIVEN}in std.top {{\n  l := line\n}}\n\
        repeat a in part {{ when l in a {{ a round(r: 1mm) part }} }}\n"),
        &|name| (name == "bracket").then(|| DRILLED.to_string()));
    let diags = elaborate(&prog).diags;
    assert!(diags.iter().any(|d| d.code.as_str() == "E103" && d.message.contains(
        "asks whether the point `l` is on the face `a`, and `l` is no point drawn")), "{diags:?}");
}

/// A path past the binder names no face of a given body either: refused, where `p in a.side` chose
/// nothing and `p not in a.side` every face.
#[test]
fn a_path_past_the_binder_is_refused() {
    for cond in ["p in a.side", "p not in a.side", "p in a.nonsense", "a in a.side"] {
        let (prog, _) = linked_with(&format!("{GIVEN}p := point\nfix((26mm, 15mm, 10mm)) p\n\
            repeat a in part {{ when {cond} {{ a round(r: 1mm) part }} }}\n"),
            &|name| (name == "bracket").then(|| DRILLED.to_string()));
        let diags = elaborate(&prog).diags;
        assert!(diags.iter().any(|d| d.code.as_str() == "E103"
            && d.message.contains("it is a path past the face `a`")), "{cond}: {diags:?}");
    }
}
