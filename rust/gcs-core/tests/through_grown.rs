//! **A tool through everything cuts a body and what is made off that body's faces** (#1904): the
//! body grown, shrunk, a lid standing on it.  The tool is ended by the material of both, and that
//! of the second is read off the first as the tool's cut leaves it, so neither the reading of the
//! first's faces nor the second's recipe may ask where the tool ends at the second.  Each case is
//! held to the same drawing with a tool that states its ends, well past everything.
use gcs_core::brep::props::volume;
use gcs_core::model::SolidDef;
use gcs_core::solid::ApproximationPolicy;
use std::f64::consts::PI;

use crate::common::{ent, text::solved};
use crate::through_rounds::{as_with_ends, built, DRAWN, ENDED, THROUGH};

const GROWN: &str = "big := std.rounds.Grown(part, d: 2mm)\n";
const MOVED: &str = "moved := drill at(under: turn) 90deg\n";

/// The block, `with` what is made of it, the drill, and the cuts `cuts`.
fn drawn(with: &str, cuts: &str) -> String { format!("{DRAWN}{with}{THROUGH}{cuts}") }

/// What a block `a` by `a` by `c` grown `d` holds.
fn grown(a: f64, c: f64, d: f64) -> f64 {
    a * a * c + d * (2.0 * a * a + 4.0 * a * c) + PI * d * d * (2.0 * a + c) + 4.0 / 3.0 * PI * d.powi(3)
}

/// The issue's document, its two cuts written either way round, and each cut alone.
#[test]
fn a_drill_cuts_a_body_and_the_body_grown() {
    // the hole is drawn in by the reach where the body it is grown from has it: a bore of 1
    let want = grown(40.0, 20.0, 2.0) - PI * 9.0 * 24.0;
    for cuts in ["drill cut part\ndrill cut big.body\n", "drill cut big.body\ndrill cut part\n", "drill cut big.body\n"] {
        let text = drawn(GROWN, cuts);
        let v = as_with_ends(&text, "big.body");
        assert!((v - 45411.563).abs() < 1e-3 && (v - want).abs() < 1e-3, "{v} against {want}\n{cuts}");
        let part = as_with_ends(&text, "part");
        let bore = if cuts.contains("cut part") { PI * 9.0 * 20.0 } else { 0.0 };
        assert!((part - (32000.0 - bore)).abs() < 1e-6 * part, "{part}\n{cuts}");
    }
}

/// The body shrunk, which the recipe writes as a shell's cavity; and the body grown twice over,
/// the middle one cut and not.
#[test]
fn a_drill_cuts_a_body_shrunk_and_one_grown_again() {
    let cuts = "drill cut part\ndrill cut big.body\n";
    let v = as_with_ends(&drawn("big := std.rounds.Grown(part, d: -2mm)\n", cuts), "big.body");
    let want = 16.0 * (36.0 * 36.0 - PI * 25.0);
    assert!((v - want).abs() < 1e-6 * want, "{v} against {want}");
    let twice = format!("{GROWN}bigger := std.rounds.Grown(big.body, d: 0.5mm)\n");
    let want = grown(40.0, 20.0, 2.5) - PI * 9.0 * 25.0;
    for cuts in [format!("{cuts}drill cut bigger.body\n"), "drill cut part\ndrill cut bigger.body\n".into()] {
        let v = as_with_ends(&drawn(&twice, &cuts), "bigger.body");
        assert!((v - want).abs() < 1e-2, "{v} against {want}\n{cuts}");
    }
}

/// A cut previewed, or taken back, closes the loop or opens it on the same drawing, whose memos the
/// copy starts from: the body shrunk built before the drill cut it is built again.
#[test]
fn a_cut_joined_to_a_drawing_already_built_is_read_afresh() {
    for d in ["-2mm", "2mm"] {
        let shape = format!("big := std.rounds.Grown(part, d: {d})\nwhole := solid(big.body)\n");
        let e = solved(&drawn(&shape, "drill cut part\n"));
        built(&e, "whole");
        let mut cut = e.sketch.clone();
        let (whole, drill) = (ent(&e, "whole").i(), ent(&e, "drill").i());
        cut.join_body(whole, gcs_core::vocab::BodyWord::Cut, drill).unwrap();
        let v = volume(&cut.exact_solid(whole).unwrap().brep);
        let want = built(&solved(&drawn(&shape, "drill cut part\ndrill cut whole\n")), "whole");
        assert!((v - want).abs() < 1e-9 * want, "{d}: {v} against {want}");
    }
}

/// A copy of the drill a motion places, cutting both, and cutting the first where the drill it is a
/// copy of cuts the second.
#[test]
fn a_placed_copy_of_the_drill_cuts_a_body_and_the_body_grown() {
    for cuts in ["moved cut part\nmoved cut big.body\n", "moved cut part\ndrill cut big.body\n"] {
        let text = drawn(GROWN, &format!("{MOVED}{cuts}"));
        as_with_ends(&text, "big.body");
        as_with_ends(&text, "part");
    }
}

/// What stands on the body and is no growth of it: a lid drawn off its faces, which goes on 50 past
/// them, and a body united with the body grown.  The drill goes through the whole of each.
#[test]
fn a_drill_goes_through_what_stands_on_the_body() {
    let lid = "lid := solid({ q | q not in part.near.side; q distance(<= 50mm, side: outside) part.near\n\
        q in part.l.side; q in part.r.side; q in part.f.side; q in part.b.side })\ntop := solid(lid)\n";
    let v = as_with_ends(&drawn(lid, "drill cut part\ndrill cut top\n"), "top");
    let want = 50.0 * (1600.0 - PI * 9.0);
    assert!((v - want).abs() < 1e-6 * want, "{v} against {want}");
    let whole = format!("{GROWN}whole := solid(part)\nbig.body union whole\n");
    let v = as_with_ends(&drawn(&whole, "drill cut part\ndrill cut whole\n"), "whole");
    assert!((v - 45411.563).abs() < 1e-3, "{v}");
    let whole = format!("{GROWN}whole := solid(big.body)\n");
    let v = as_with_ends(&drawn(&whole, "drill cut part\ndrill cut whole\n"), "whole");
    assert!((v - 45411.563).abs() < 1e-3, "{v}");
}

/// Kept in common with both, where they were cut: the drill, and a set of no end, a cylinder up
/// through both.
#[test]
fn a_tool_of_no_end_is_kept_with_a_body_and_the_body_grown() {
    let text = drawn(GROWN, "drill common part\ndrill common big.body\n").replace("(cut, union)", "(cut, union, common)");
    for (name, high) in [("part", 20.0), ("big.body", 24.0)] {
        let (v, want) = (as_with_ends(&text, name), PI * 9.0 * high);
        // the rod the body is kept to is grown past the drill, so the drill bounds both
        assert!((v - want).abs() < 1e-6 * want, "`{name}`: {v} against {want}");
    }
    let post = format!("{DRAWN}{GROWN}post := solid(std.sets.Cylinder(spin, r: 6mm))\npost common part\n\
        post common big.body\n").replace("(cut, union)", "(cut, union, common)");
    for (name, high) in [("part", 20.0), ("big.body", 24.0)] {
        let (v, want) = (built(&solved(&post), name), PI * 36.0 * high);
        assert!((v - want).abs() < 1e-6 * want, "`{name}`: {v} against {want}");
    }
}

/// **A roll through everything** (#271) cuts both as one over a stated roll does.
#[test]
fn a_roll_through_everything_cuts_a_body_and_the_body_grown() {
    let ball = "mo := point hint((48, 30, 0))\nmt := point hint((48, 30, 1))\nfix((48, 30, 0)) mo\n\
        fix((48, 30, 1)) mt\nmid := line(mo, mt)\nwheel := frame\nwheel turns(1) mid\n\
        tc := point hint((38, 30, 20))\nfix((38, 30, 20)) tc\nball := std.sets.Sphere(tc, r: 3mm)\n\
        construction tool := solid(ball)\n\
        construction removal := solid({ p | some t: p in tool at(under: wheel) t })\n";
    let through = format!("{DRAWN}{GROWN}{ball}removal cut part\nremoval cut big.body\n");
    let stated = through.replace("some t:", "some t in (-120deg, 120deg):");
    for name in ["part", "big.body"] {
        let [v, over] = [&through, &stated].map(|s| {
            let e = solved(s);
            e.sketch.evaluated_solid(ent(&e, name).i(), ApproximationPolicy::Mesh)
                .unwrap_or_else(|m| panic!("`{name}`: {m}")).volume()
        });
        assert!((v - over).abs() < 1e-3 * over, "`{name}`: {v} against {over}");
    }
}

/// **What is made of itself is refused by the name of a solid, and never out of stack**: a body cut by
/// the drill and by a placed copy of itself grown, which no statement of the document's order
/// forbids; and one a program writes, cut by itself grown twice over.
#[test]
fn a_body_made_from_its_own_faces_is_refused_by_name() {
    let refused = |e: &gcs_core::program::Elaborated, name: &str| {
        let i = ent(e, name).i();
        let why = gcs_core::solid::validate(&e.sketch, i).expect_err("a cycle");
        assert!(why.contains("`part`") && why.contains("makes itself"), "`{name}`: {why}");
        assert!(e.sketch.exact_solid(i).is_err() && gcs_core::solid::cad::recipe(&e.sketch, i).is_err());
    };
    // (with ends of its own the drill closes no cycle, and the copy closes this one all the same)
    let text = drawn(GROWN, "drill cut part\ndrill cut big.body\nagain := big.body at(under: turn) 90deg\nagain cut part\n");
    for text in [text.replace(THROUGH, ENDED), text] {
        let e = solved(&text);
        for name in ["part", "big.body"] {
            refused(&e, name);
            assert!(e.sketch.evaluated_solid(ent(&e, name).i(), ApproximationPolicy::Report).is_err());
        }
    }
    let twice = format!("{GROWN}bigger := std.rounds.Grown(big.body, d: 0.5mm)\n");
    let mut e = solved(&drawn(&twice, "drill cut part\ndrill cut big.body\ndrill cut bigger.body\n"));
    let (part, bigger) = (ent(&e, "part").i(), ent(&e, "bigger.body").i());
    let SolidDef::Body { stock, .. } = e.sketch.solids[bigger].def else { panic!("a body") };
    let SolidDef::Body { through, .. } = &mut e.sketch.solids[part].def else { panic!("a body") };
    through.push(stock);
    for name in ["part", "big.body", "bigger.body"] { refused(&e, name); }
}
