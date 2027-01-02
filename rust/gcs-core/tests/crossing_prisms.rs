//! **Two prisms through everything that cross end each other** (#1968): what they have in common is within
//! the four sides about each, which leave no way out unless the two run one way.  Each volume is its
//! closed form, in every order of the members, and no face of the body is an end a prism was given.  Two
//! that run one way are refused, each once, whether that is known as the drawing is read or once it is
//! solved.
use std::f64::consts::PI;

use gcs_core::program::{solid_diagnostics, Elaborated};
use gcs_core::solid::ApproximationPolicy::{Mesh, Report};

use crate::common::{ent, text::solved};
use crate::through_first::{close, orders, refused, set};
use crate::through_rounds::built;

/// A strip 16 by 40 on the ground and a bar 6 by 10 standing across it, each through everything; a third
/// across both; a disc of 5 each way; a plate and a motion about x.
const DRAWN: &str = "unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.sets\n\
    use std.rounds (round, chamfer)\nuse std.motion (turns)\nin std.top {\n\
    s := step(u: -8mm, v: -20mm) (sa := line) -> step(u: 8mm) (sb := line) ->\n\
    step(v: 20mm) (sc := line) -> step(u: -8mm) (sd := line) -> close\n\
    w := step(u: 1mm, v: -20mm) (wa := line) -> step(u: 8mm) (wb := line) ->\n\
    step(v: 20mm) (wc := line) -> step(u: 1mm) (wd := line) -> close\n\
    p := step(u: -10mm, v: -10mm) (pa := line) -> step(u: 10mm) (pb := line) ->\n\
    step(v: 10mm) (pc := line) -> step(u: -10mm) (pd := line) -> close\n\
    co := point hint((0, 0))\nfix((0, 0)) co\ndisc := circle(co)\nradius(5mm) disc\n}\n\
    in std.front {\n\
    bs := step(u: -3mm, v: -4mm) (qa := line) -> step(u: 3mm) (qb := line) ->\n\
    step(v: 6mm) (qc := line) -> step(u: -3mm) (qd := line) -> close\n\
    do := point hint((0, 0))\nfix((0, 0)) do\nrim := circle(do)\nradius(5mm) rim\n\
    c0 := point hint((-3, -4))\nc1 := point hint((3, -4))\nc2 := point hint((6, 6))\nc3 := point hint((-3, 6))\n\
    fix((-3, -4)) c0\nfix((3, -4)) c1\nfix((6, 6)) c2\nfix((-3, 6)) c3\n\
    sp := spline(c0, c1, c2, c3)\ncl := line(c3, c0)\n}\n\
    in std.side {\n\
    e := step(u: -7mm, v: -2mm) (ea := line) -> step(u: 7mm) (eb := line) ->\n\
    step(v: 2mm) (ec := line) -> step(u: -7mm) (ed := line) -> close\n}\n\
    m := frame\nm turns(1) std.x\n\
    low := std.sets.HalfSpace(std.origin, std.z, d: 2mm)\n\
    bot := { q | std.origin distance(>= 0mm, along: std.z) q }\n\
    top5 := std.sets.HalfSpace(std.origin, std.z, d: 5mm)\n";

/// What a case may name, each drawn only where it is used: a prism nothing ends is refused.
const PARTS: [(&str, &str); 9] = [
    ("strip", "construction strip := solid(std.solids.Through(face(s)))\n"),
    ("bar", "construction bar := solid(std.solids.Through(face(bs)))\n"),
    ("beside", "construction beside := solid(std.solids.Through(face(w)))\n"),
    ("third", "construction third := solid(std.solids.Through(face(e)))\n"),
    ("up", "construction up := solid(std.solids.Through(face(disc)))\n"),
    ("along", "construction along := solid(std.solids.Through(face(rim)))\n"),
    ("bulged", "construction bulged := solid(std.solids.Through(face(sp, cl)))\n"),
    ("plate", "construction plate := solid(std.solids.Prism(face(p), from: 0mm, to: 5mm))\n"),
    ("moved", "construction moved := strip at(under: m) 30deg\n"),
];

/// The drawing of `rest` and the parts it names.
fn with(rest: &str) -> String {
    let named = |text: &str, n: &str| text.split(|c: char| !c.is_alphanumeric()).any(|w| w == n);
    let parts: String = PARTS.iter()
        .filter(|(n, _)| named(rest, n) || *n == "strip" && named(rest, "moved")).map(|(_, text)| *text).collect();
    format!("{DRAWN}{parts}{rest}")
}

/// `body` of `text`, of its exact boundary and of both its evaluations, `want`, none of its faces an end a
/// prism was given (`near`, `far`, which only the plate has).
fn holds(text: &str, want: f64) -> Elaborated {
    let e = solved(text);
    close(built(&e, "body"), want, text);
    for policy in [Report, Mesh] {
        let m = e.sketch.evaluated_solid(ent(&e, "body").i(), policy).unwrap();
        close(m.volume(), want, text);
        for f in m.surviving_faces().iter().filter(|f| !f.starts_with("plate.")) {
            assert!(!f.ends_with(".near") && !f.ends_with(".far"), "{f}\n{text}");
        }
    }
    e
}

/// `body` the set of `terms` in every order.
fn every_way(terms: &[&str], want: f64) {
    for of in orders(terms) { holds(&with(&set(&of)), want); }
}

/// Straight sides, by a set and by a statement either way about, and written in the set itself; round
/// sides, two cylinders of one radius square to each other; a spline's; three of them.
#[test]
fn two_prisms_that_cross_end_each_other() {
    every_way(&["q in strip", "q in bar"], 2400.0);
    every_way(&["q in strip", "q in std.solids.Through(face(bs))"], 2400.0);
    for (stock, by) in [("strip", "bar"), ("bar", "strip")] {
        holds(&with(&format!("body := solid({stock})\n{by} common body\n")), 2400.0);
    }
    every_way(&["q in up", "q in along"], 16.0 / 3.0 * 125.0);
    // the area the spline and its chord bound, 45, over the strip's 40
    every_way(&["q in strip", "q in bulged"], 1800.0);
    every_way(&["q in strip", "q in bar", "q in third"], 6.0 * 4.0 * 14.0);
}

/// Beside a half-space, one kept out, a member of an `or`; what they make cut from a body and joined to
/// one; and one of the two cutting another body, far longer, as well: the prism goes through that,
/// and the body the two make is as it was.
#[test]
fn what_two_crossing_prisms_make_is_used_as_any_body() {
    every_way(&["q in strip", "q in bar", "q in low"], 6.0 * 40.0 * 6.0);
    every_way(&["q in strip", "q in bar", "q not in third"], 2400.0 - 336.0);
    every_way(&["q in strip or q in plate", "q in bar"], 2400.0);
    every_way(&["q in bar or q in along", "q in strip"],
              40.0 * (25.0 * PI + past_the_disc()));
    let both = "construction both := solid({ q | q in strip; q in bar })\n";
    holds(&with(&format!("{both}body := solid(plate)\nboth cut body\n")), 2000.0 - 600.0);
    holds(&with(&format!("{both}body := solid(plate)\nboth union body\n")), 2000.0 + 2400.0 - 600.0);
    let long = "other := solid(std.solids.Prism(face(w), from: -500mm, to: 900mm))\nstrip cut other\n\
        rest := solid(plate)\nstrip cut rest\n";
    for of in orders(&["q in strip", "q in bar"]) {
        let e = holds(&with(&format!("{}{long}", set(&of))), 2400.0);
        close(built(&e, "rest"), 400.0, "the plate beside the strip");
    }
}

/// The edges the two make of each other rounded and chamfered: as the strip and the bar drawn with ends
/// well past each other have them, and under the same names, no end in any.
#[test]
fn what_is_put_on_two_crossing_prisms_is_put_on_their_body() {
    let long = "construction strip := solid(std.solids.Prism(face(s), from: -90mm, to: 70mm))\n\
        construction bar := solid(std.solids.Prism(face(bs), from: -60mm, to: 80mm))\n";
    let names = |e: &Elaborated| {
        let m = e.sketch.evaluated_solid(ent(e, "body").i(), Report).unwrap();
        m.surviving_faces().iter().map(|f| f.to_string()).collect::<std::collections::BTreeSet<_>>()
    };
    for on in ["body.strip round(r: 0.5mm) body.bar\n", "body.strip.sb chamfer(d: 1mm) body.bar.qa\n"] {
        for of in orders(&["q in strip", "q in bar"]) {
            let ended = solved(&format!("{DRAWN}{long}{}{on}", set(&of)));
            let want = built(&ended, "body");
            assert!(want < 2400.0 - 1e-3, "{want}");
            let e = solved(&with(&format!("{}{on}", set(&of))));
            close(built(&e, "body"), want, on);
            assert_eq!(names(&e), names(&ended), "{on}");
        }
    }
}

/// **A prism kept with its own copy, turned** (#1968): each goes past all the other leaves, whichever is
/// the body's own material, and where plain sets end them both; the copy used to be as long as the prism
/// and no longer, so its ends stood in the body.
#[test]
fn a_prism_and_its_turned_copy_end_each_other() {
    // two strips 40 wide leaning 30 degrees apart leave a rhombus of 40²/sin 30
    every_way(&["q in strip", "q in moved"], 16.0 * 1600.0 / 0.5);
    every_way(&["q in strip", "q in moved", "q in bot", "q in top5"], 3200.0);
    // the copy's side takes the bar's far corner: `y cos 30 + z sin 30 <= 20` under `y <= 20`, to z = 6
    let (s, c) = (PI / 6.0).sin_cos();
    let from = 20.0 * (1.0 - c) / s;
    every_way(&["q in strip", "q in moved", "q in bar"], 2400.0 - 6.0 * (6.0 - from).powi(2) / 2.0 * s / c);
    // and a hundredth of a degree apart, where what they share is a hundred and more metres long
    let hair = "construction strip := solid(std.solids.Through(face(s)))\n\
        construction turned := strip at(under: m) 0.01deg\n";
    for of in orders(&["q in strip", "q in turned"]) {
        holds(&format!("{DRAWN}{hair}{}", set(&of)), 16.0 * 1600.0 / 0.01f64.to_radians().sin());
    }
}

/// The section of a plane the solve turns: hinted to run as the strip does and stood across it, the two
/// end each other; hinted across and left running as it does, neither ends, which is refused once the
/// drawing is solved, and once.
#[test]
fn whether_two_prisms_cross_is_read_of_the_solved_drawing() {
    let plane = |hints: [&str; 2], stood: [&str; 2]| format!("go := point hint((0, 0, 0))\nfix((0, 0, 0)) go\n\
        gu := point hint({})\ngv := point hint({})\nlu := line(go, gu)\nlv := line(go, gv)\n\
        length(10mm) lu\nlength(10mm) lv\nlu parallel(sense: same) {}\nlv parallel(sense: same) {}\n\
        g := plane(u: lu, v: lv)\nin g {{\n\
        h := step(u: -3mm, v: -4mm) (ha := line) -> step(u: 3mm) (hb := line) ->\n\
        step(v: 6mm) (hc := line) -> step(u: -3mm) (hd := line) -> close\n}}\n\
        construction turned := solid(std.solids.Through(face(h)))\n", hints[0], hints[1], stood[0], stood[1]);
    let (across, running) = (["(0, 1, 10)", "(10, 1, 0)"], ["(10, 0, 1)", "(1, 10, 0)"]);
    for hints in [across, running] {
        for of in orders(&["q in strip", "q in turned"]) {
            holds(&with(&format!("{}{}", plane(hints, ["std.z", "std.x"]), set(&of))), 2400.0);
        }
    }
    for of in orders(&["q in strip", "q in turned"]) {
        let text = with(&format!("{}{}", plane(across, ["std.x", "std.y"]), set(&of)));
        let (e, p, said) = refused(&text);
        assert!(said.is_empty(), "{said:?}\n{text}");
        let sk = crate::common::solved(&e);
        let said: Vec<String> = solid_diagnostics(&sk, &e.map, &p).iter()
            .filter(|d| d.code.as_str().starts_with('E')).map(|d| d.message.clone()).collect();
        assert_eq!(said.len(), 1, "{said:?}\n{text}");
        assert!(said[0].contains("is a prism through everything"), "{said:?}\n{text}");
    }
}

/// Two that run one way leave each other the way they run, whatever their sections: each is refused, once,
/// and so is a union of two that cross, which neither ends.
#[test]
fn prisms_that_run_one_way_are_refused() {
    for of in orders(&["q in strip", "q in beside"]) {
        let (_, _, said) = refused(&with(&set(&of)));
        assert_eq!(said.len(), 2, "{said:?}");
        for none in ["strip", "beside"] {
            assert!(said.iter().any(|m| m.starts_with(&format!("E080 `{none}` is a prism through everything"))), "{said:?}");
        }
    }
    let (_, _, said) = refused(&with("body := solid(strip)\nbar union body\n"));
    assert_eq!(said.len(), 2, "{said:?}");
}

/// What the bar, 6 by 10 from -4 to 6, has of its section outside the disc of 5.
fn past_the_disc() -> f64 {
    // over -3..3 the disc reaches √(25 - x²), at least 4, so only past the top: 6 less that
    let under = 3.0 * 4.0 + 25.0 * 0.6f64.asin();
    6.0 * 6.0 - under
}
