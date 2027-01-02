//! **A tool through everything is not kept from one body by another with no exact build** (#1912): a
//! drill that only cuts bodies, or is kept in common with them, leaves the same of each wherever it
//! ends past it, so where one of them is not built the rest are, ended by the bodies the solid asked for
//! is made of.  Each case is held to the same drawing with a tool that states its ends.
use gcs_core::brep::{export, recipe::Node};
use gcs_core::program::Elaborated;
use gcs_core::solid::{cad, ApproximationPolicy};
use std::f64::consts::PI;

use crate::common::{ent, text::solved};
use crate::through_rounds::{as_with_ends, built, DRAWN, ENDED, THROUGH};

/// A body grown over a round, which no exact construction builds, standing where the block does.
pub const BIG: &str = "disc := solid(part)\ndisc.part.r round(r: 3mm) disc.part.b\nbig := std.rounds.Grown(disc, d: 2mm)\n";
pub const WHY: &str = "`big.body`: a body grown whose faces a term of it reads (a round) is read by the field";
const MOVED: &str = "moved := drill at(under: turn) 90deg\n";
const BORE: f64 = PI * 9.0;

fn drawn(with: &str, cuts: &str) -> String {
    format!("{DRAWN}{with}{THROUGH}{cuts}").replace("(cut, union)", "(cut, union, common)")
}

/// Why `name` is not built, the same said by the reader of its faces and by the export.
fn refused(e: &Elaborated, name: &str) -> String {
    let i = ent(e, name).i();
    let why = e.sketch.exact_solid(i).expect_err(name);
    let say = gcs_core::brep::sweep::Say { stage: &|_| {}, mark: &|_| {} };
    let exported = export::exact(&e.sketch, i, None, None, &say).expect_err(name).to_string();
    assert!(exported.contains(&why), "`{name}`: {why}\nexported: {exported}");
    why
}

/// `name`'s faces by name, in their order.
fn faces(text: &str, name: &str) -> Vec<String> {
    let e = solved(text);
    let x = e.sketch.exact_solid(ent(&e, name).i()).unwrap();
    x.brep.faces().iter().map(|f| f.name.joined()).collect()
}

/// The issue's document, its cuts written either way round: the block is built, its faces those of a
/// drill with ends, and the body with no exact build is refused in its own name, as it is alone.
#[test]
fn a_drill_cuts_a_body_beside_one_with_no_exact_build() {
    for cuts in ["drill cut part\ndrill cut big.body\n", "drill cut big.body\ndrill cut part\n"] {
        let text = drawn(BIG, cuts);
        let v = as_with_ends(&text, "part");
        assert!((v - 31434.513).abs() < 1e-3, "{v}\n{cuts}");
        assert_eq!(faces(&text, "part"), faces(&text.replace(THROUGH, ENDED), "part"));
        for text in [text.replace(THROUGH, ENDED), text] {
            assert_eq!(refused(&solved(&text), "big.body"), WHY);
        }
    }
}

/// Three bodies, one of them not built: each of the others is, a body made of the first and standing
/// taller than it through its whole height, and the first grown, whose recipe reads its faces.
#[test]
fn a_drill_cuts_every_body_that_is_built() {
    let with = format!("{BIG}cap := solid(std.solids.Prism(face(loop), from: 10mm, to: 70mm))\nwhole := solid(part)\n\
        cap union whole\nother := solid(std.solids.Prism(face(loop), from: -30mm, to: -25mm))\n\
        fat := std.rounds.Grown(part, d: 2mm)\n");
    let text = drawn(&with, "drill cut part\ndrill cut big.body\ndrill cut whole\ndrill cut other\ndrill cut fat.body\n");
    for (name, want) in [("part", 20.0 * (1600.0 - BORE)), ("whole", 70.0 * (1600.0 - BORE)), ("other", 5.0 * (1600.0 - BORE)),
                         ("fat.body", 45411.563)] {
        let v = as_with_ends(&text, name);
        assert!((v - want).abs() < 1e-3, "`{name}`: {v} against {want}");
    }
    assert_eq!(refused(&solved(&text), "big.body"), WHY);
}

/// A copy of the drill a motion places, cutting both, and each cut by one of the two.
#[test]
fn a_placed_copy_of_the_drill_cuts_beside_a_body_with_no_exact_build() {
    for cuts in ["moved cut part\nmoved cut big.body\n", "moved cut part\ndrill cut big.body\n",
                 "drill cut part\nmoved cut big.body\n"] {
        let text = drawn(BIG, &format!("{MOVED}{cuts}"));
        let v = as_with_ends(&text, "part");
        assert!((v - 20.0 * (1600.0 - BORE)).abs() < 1e-3, "{v}\n{cuts}");
        assert_eq!(refused(&solved(&text), "big.body"), WHY);
    }
}

/// Kept in common with both: the drill, a set of no end, and a half-space.
#[test]
fn a_tool_of_no_end_is_kept_with_a_body_beside_one_with_no_exact_build() {
    let kept = drawn(BIG, "drill common part\ndrill common big.body\n");
    let v = as_with_ends(&kept, "part");
    assert!((v - 20.0 * BORE).abs() < 1e-6 * v, "{v}");
    for (set, want) in [("std.sets.Cylinder(spin, r: 6mm)", PI * 36.0 * 20.0), ("std.sets.HalfSpace(so, std.z, d: 5mm)", 8000.0)] {
        let text = drawn(BIG, &format!("post := solid({set})\npost common part\npost common big.body\n")).replace(THROUGH, "");
        let v = built(&solved(&text), "part");
        assert!((v - want).abs() < 1e-6 * want, "{set}: {v} against {want}");
    }
}

/// **A roll through everything** (#271) cuts both as one over a stated roll does.
#[test]
fn a_roll_through_everything_cuts_beside_a_body_with_no_exact_build() {
    let ball = "mo := point hint((48, 30, 0))\nmt := point hint((48, 30, 1))\nfix((48, 30, 0)) mo\n\
        fix((48, 30, 1)) mt\nmid := line(mo, mt)\nwheel := frame\nwheel turns(1) mid\n\
        tc := point hint((38, 30, 20))\nfix((38, 30, 20)) tc\nball := std.sets.Ball(tc, r: 3mm)\n\
        construction tool := solid(ball)\n\
        construction removal := solid({ p | some t: p in tool at(under: wheel) t })\n";
    let through = format!("{DRAWN}{BIG}{ball}removal cut part\nremoval cut big.body\n");
    let stated = through.replace("some t:", "some t in (-120deg, 120deg):");
    let [v, over] = [&through, &stated].map(|s| {
        let e = solved(s);
        let i = ent(&e, "part").i();
        assert!(cad::recipe_static(&e.sketch, i).unwrap().graph.is_ok(), "{s}");
        e.sketch.evaluated_solid(i, ApproximationPolicy::Mesh).unwrap_or_else(|m| panic!("{m}")).volume()
    });
    assert!((v - over).abs() < 1e-3 * over, "{v} against {over}");
}

/// Bodies refused for other reasons beside the block: a sum of distances, which only the field reads;
/// a drafted spline, whose recipe is written and which the kernel refuses; and one that is no sound
/// solid at all, its section turned about a line across it.
#[test]
fn a_drill_cuts_beside_a_body_refused_for_another_reason() {
    let field = "su := point hint((20, 5, 9))\nfix((20, 5, 9)) su\n\
        egg := { q | distance(q, so) + distance(q, st) + distance(q, su) <= 45 }\nother := solid(egg)\n";
    let kernel = "in std.top {\nk0 := point hint((0mm, 0mm))\nk1 := point hint((10mm, -8mm))\n\
        k2 := point hint((30mm, 8mm))\nk3 := point hint((40mm, 0mm))\nk4 := point hint((20mm, 40mm))\n\
        fix((0mm, 0mm)) k0\nfix((10mm, -8mm)) k1\nfix((30mm, 8mm)) k2\nfix((40mm, 0mm)) k3\nfix((20mm, 40mm)) k4\n\
        wave := spline(k0, k1, k2, k3)\nright := line(k3, k4)\nleft := line(k4, k0)\n}\n\
        other := solid(std.solids.Drafted(face(wave, right, left), from: 0mm, to: 1mm, draft: 1deg))\n";
    let unsound = "in std.top {\nm1 := point hint((20mm, -5mm))\nm2 := point hint((20mm, 45mm))\nfix((20mm, -5mm)) m1\n\
        fix((20mm, 45mm)) m2\nmid := line(m1, m2)\n}\nother := solid(std.solids.Revolution(face(loop), mid))\n";
    for (with, why) in [(field, "is read by the field"), (kernel, "a drafted side of a spline is not built yet"),
                        (unsound, "the revolution axis crosses the profile")] {
        let text = drawn(&format!("{with}big := solid(other)\n"), "drill cut part\ndrill cut big\n");
        let v = as_with_ends(&text, "part");
        assert!((v - 20.0 * (1600.0 - BORE)).abs() < 1e-3, "{v}\n{with}");
        let said = refused(&solved(&text), "big");
        assert!(said.contains(why), "{said}");
    }
}

/// **A body made of the drill has no end** (#1966), and is made as far as no body the drill cuts reaches, built
/// exactly or not: refused, where nothing ends it, and the bodies cut built without it as they were.
#[test]
fn a_body_made_of_the_drill_is_ended_by_no_body_the_drill_cuts() {
    for pin in ["pin := solid(drill)\n", "moved := drill at(under: turn) 90deg\npin := solid(moved)\n",
                "pin := solid(std.solids.Prism(face(loop), from: 0mm, to: 1mm))\ndrill union pin\n"] {
        let (e, _, said) = crate::through_first::refused(&drawn(BIG, &format!("drill cut part\ndrill cut big.body\n{pin}")));
        let name = if pin.starts_with("moved") { "moved" } else { "pin" };
        assert!(said.len() == 1 && said[0].starts_with(&format!("E080 `{name}` has no end")), "{said:?}");
        assert!(e.sketch.exact_solid(ent(&e, "pin").i()).is_err(), "{pin}");
    }
    let e = solved(&drawn(BIG, "drill cut part\ndrill cut big.body\n"));
    assert!((built(&e, "part") - 31434.513).abs() < 1e-3);
    // kept within what has an end it is ended by that, and by no body beside
    for of in ["q in drill; q in part", "q in part; q in drill"] {
        let pin = format!("drill cut part\ndrill cut big.body\nwhole := solid(std.solids.Prism(face(loop), from: 0mm, to: 1mm))\n\
            pin := solid({{ q | {} }})\n", of.replace("part", "whole"));
        assert!((built(&solved(&drawn(BIG, &pin)), "pin") - BORE).abs() < 1e-6, "{of}");
    }
}

/// **Where every body is built, nothing is ended otherwise**: the drill's node reads the material of
/// both, whichever is asked for.
#[test]
fn a_drill_whose_bodies_are_built_is_ended_by_them_all() {
    let other = "other := solid(std.solids.Prism(face(loop), from: -30mm, to: -25mm))\n";
    let e = solved(&drawn(other, "drill cut part\ndrill cut other\n"));
    for name in ["part", "other"] {
        let r = cad::recipe(&e.sketch, ent(&e, name).i()).unwrap();
        let ended: Vec<usize> = r.nodes.iter().filter_map(|n| match &n.node {
            Node::Through { uses, .. } => Some(uses.iter().map(|u| u.sources.len()).sum()),
            _ => None,
        }).collect();
        assert_eq!(ended, [2], "`{name}`");
    }
}
