//! **A tool through everything cuts a body and a body made of a placed copy of it** (#1913): the
//! tool is ended by the copy's material, and the copy is of the body cut, so what ends the tool there
//! is the body's stock and additions where the copy puts them, never the copy whole.  Each case is
//! held to the same drawing with a tool that states its ends, well past everything.
use gcs_core::brep::props::volume;
use gcs_core::solid::{cad, ApproximationPolicy, MaterialField};
use std::f64::consts::PI;

use crate::common::{ent, lenient, text::solved};
use crate::through_inexact::{BIG, WHY};
use crate::through_rounds::{as_with_ends, built, DRAWN, THROUGH};

const COPY: &str = "copy := part at(under: turn) 90deg\nbody2 := solid(copy)\n";
/// A frame sliding a millimetre a degree along the drill's own axis.
const SLIDE: &str = "adv := frame\nadv slides(360) spin\n";
const BLOCK: f64 = 32000.0;
const BORE: f64 = PI * 9.0 * 20.0;

fn drawn(with: &str, cuts: &str) -> String {
    format!("{DRAWN}{with}{THROUGH}{cuts}").replace("(cut, union)", "(cut, union, common)")
        .replace("(turns)", "(turns, slides)")
}

/// Each named body of `text` as with the drill that has ends, of the volume it says.
fn hold(text: &str, want: &[(&str, f64)]) {
    for &(name, want) in want {
        let v = as_with_ends(text, name);
        assert!((v - want).abs() < 1e-6 * want, "`{name}`: {v} against {want}\n{text}");
    }
}

/// The issue's document, its cuts either way round, each alone, and a copy of the drill for one.
#[test]
fn a_drill_cuts_a_body_and_a_copy_of_it() {
    let both = [("part", BLOCK - BORE), ("body2", BLOCK - 2.0 * BORE)];
    for cuts in ["drill cut part\ndrill cut body2\n", "drill cut body2\ndrill cut part\n"] {
        let text = drawn(COPY, cuts);
        hold(&text, &both);
        let e = solved(&text);
        assert!((built(&e, "part") - 31434.513).abs() < 1e-3 && (built(&e, "body2") - 30869.027).abs() < 1e-3);
    }
    hold(&drawn(COPY, "drill cut body2\n"), &[("part", BLOCK), ("body2", BLOCK - BORE)]);
    // (the copied drill's bore falls on the one the copy brings)
    let one = BLOCK - BORE;
    hold(&drawn(COPY, "moved := drill at(under: turn) 90deg\ndrill cut part\nmoved cut body2\n"),
         &[("part", one), ("body2", one)]);
}

/// A copy of a copy, by a body between them and with none; and a mirror image.
#[test]
fn a_drill_cuts_a_copy_of_a_copy_and_an_image() {
    let between = format!("{COPY}copy2 := body2 at(under: turn) 60deg\nbody3 := solid(copy2)\n");
    hold(&drawn(&between, "drill cut part\ndrill cut body2\ndrill cut body3\n"),
         &[("part", BLOCK - BORE), ("body2", BLOCK - 2.0 * BORE), ("body3", BLOCK - 3.0 * BORE)]);
    let chain = "copy := part at(under: turn) 90deg\ncopy2 := copy at(under: turn) 60deg\nbody3 := solid(copy2)\n";
    hold(&drawn(chain, "drill cut part\ndrill cut body3\n"), &[("part", BLOCK - BORE), ("body3", BLOCK - 2.0 * BORE)]);
    // (drawn off the plane it is reflected in, the image stands clear of the drill)
    for word in ["front", "side", "top"] {
        let image = format!("copy := part mirrored({word})\nbody2 := solid(copy)\npart union body2\n");
        let text = drawn(&image, "drill cut part\ndrill cut body2\n");
        as_with_ends(&text, "part");
        as_with_ends(&text, "body2");
    }
}

/// Far along the drill's own axis, the drill reaches the copy, and the copy's hole is the body's
/// where the copy puts it: down the middle of the drill, through and through, and nowhere else.
#[test]
fn a_drill_reaches_a_copy_far_along_its_axis() {
    for far in [5000.0, -5000.0] {
        let slid = format!("{SLIDE}copy := part at(under: adv) {far}deg\nbody2 := solid(copy)\n\
                            whole := solid(part)\ncopy union whole\n");
        // turned as well, so that the copy's own hole and the drill's are apart
        let turned = "last := copy at(under: turn) 90deg\nbody3 := solid(last)\n";
        let text = drawn(&format!("{slid}{turned}"), "drill cut part\ndrill cut body2\ndrill cut whole\ndrill cut body3\n");
        let wants = [("part", BLOCK - BORE), ("body2", BLOCK - BORE), ("whole", 2.0 * (BLOCK - BORE)),
                     ("body3", BLOCK - 2.0 * BORE)];
        // (the helper's drill ends 200 away)
        let ended = text.replace(THROUGH, &crate::through_rounds::ENDED.replace("200mm", "9000mm"));
        let e = solved(&text);
        let long = solved(&ended);
        for (name, want) in wants {
            let (v, w) = (built(&e, name), built(&long, name));
            assert!((v - want).abs() < 1e-6 * want && (v - w).abs() < 1e-6 * want, "`{name}`: {v}, {w} against {want}");
        }
        // the field, asked at the hole and beside it over the copy's height
        for name in ["body2", "body3"] {
            let field = MaterialField::read(&e.sketch, ent(&e, name).i(), cad::AXIS_TOLERANCE).unwrap();
            for z in [0.5, 10.0, 19.5] {
                assert!(field.value([8.0, 8.0, far + z]) > 0.4, "`{name}` at {z}");
                assert!(field.value([13.0, 8.0, far + z]) < 0.0, "`{name}` at {z}");
            }
        }
    }
}

/// The copy put back on the body it is of.
#[test]
fn a_drill_cuts_a_body_with_its_copy_on_it() {
    let whole = "copy := part at(under: turn) 90deg\nwhole := solid(part)\ncopy union whole\n";
    as_with_ends(&drawn(whole, "drill cut part\ndrill cut whole\n"), "whole");
    let back = "lifted := part at(under: adv) 15deg\nwhole := solid(lifted)\npart union whole\n";
    // (the copy's bore comes down on the body's own)
    hold(&drawn(&format!("{SLIDE}{back}"), "drill cut part\ndrill cut whole\n"), &[("whole", 35.0 * 1600.0 - PI * 9.0 * 35.0)]);
}

/// Kept in common with both: the drill; a half-space; a cylinder.
#[test]
fn a_tool_of_no_end_is_kept_with_a_body_and_a_copy_of_it() {
    let up = format!("{SLIDE}copy := part at(under: adv) 3000deg\nbody2 := solid(copy)\n");
    let e = solved(&drawn(&up, "drill common part\ndrill common body2\n"));
    for name in ["part", "body2"] {
        assert!((built(&e, name) - BORE).abs() < 1e-6 * BORE, "`{name}`");
    }
    let low = "low := solid({ p | p in std.sets.HalfSpace(std.origin, std.z, d: 9mm) })\nlow common part\nlow common body2\n";
    let e = solved(&drawn(COPY, low).replace(THROUGH, ""));
    for name in ["part", "body2"] {
        assert!((built(&e, name) - 14400.0).abs() < 1e-6 * 14400.0, "`{name}`");
    }
    let post = "post := solid(std.sets.Cylinder(spin, r: 6mm))\npost common part\npost common body2\n";
    for with in [COPY, &up] {
        let e = solved(&drawn(with, post).replace(THROUGH, ""));
        for name in ["part", "body2"] {
            let want = PI * 36.0 * 20.0;
            assert!((built(&e, name) - want).abs() < 1e-6 * want, "`{name}`");
        }
    }
}

/// Two drills, each through a copy of what the other cuts: neither is made of itself, and each copy is
/// opened for the drill the other one is ended by.
#[test]
fn two_drills_through_copies_of_what_the_other_cuts() {
    let with = "slab := solid(std.solids.Prism(face(loop), from: 0mm, to: 10mm))\nc1 := slab at(under: turn) 90deg\n\
        body2 := solid(c1)\nc2 := part at(under: turn) 90deg\nbody3 := solid(c2)\n";
    let two = THROUGH.replace("drill", "other");
    let text = drawn(with, &format!("{two}drill cut part\ndrill cut body2\nother cut slab\nother cut body3\n"));
    hold(&text, &[("part", BLOCK - BORE), ("slab", (BLOCK - BORE) / 2.0), ("body2", BLOCK / 2.0 - BORE),
                  ("body3", BLOCK - 2.0 * BORE)]);
}

/// Of a mirrored instance's body, which everything outside it reads reflected: the drill reaches the
/// image's copy, not the copy of what the instance made.
#[test]
fn a_drill_reaches_a_copy_of_a_mirrored_instance() {
    let block = DRAWN.find("part := solid(").unwrap();
    let (before, _) = DRAWN.split_at(block);
    let comp = "component Block() \
        gives (body: solid) {\n  in std.top {\n    k := step(u: 40mm, v: 0mm) (r := line) -> step(v: 40mm) (b := line) ->\n\
        step(u: 0mm) (l := line) -> step(v: 0mm) (f := line) -> close\n  }\n\
        body := solid(std.solids.Prism(face(k), from: 0mm, to: 20mm))\n}\n";
    let text = format!("{before}{comp}held := Block() mirrored(top)\n{SLIDE}copy := held.body at(under: adv) -4000deg\n\
        far := solid(copy)\n{THROUGH}drill cut held.body\ndrill cut far\n").replace("(turns)", "(turns, slides)");
    let e = solved(&text);
    for name in ["held.body", "far"] {
        let v = built(&e, name);
        assert!((v - (BLOCK - BORE)).abs() < 1e-6 * BLOCK, "`{name}`: {v}");
    }
    let field = MaterialField::published(&e.sketch, ent(&e, "far").i(), cad::AXIS_TOLERANCE).unwrap();
    for z in [-19.5, -0.5] {
        assert!(field.value([8.0, 8.0, z - 4000.0]) > 0.4 && field.value([13.0, 8.0, z - 4000.0]) < 0.0);
    }
}

/// The body rounded, its copy, and the copy's body rounded: the drill goes through each fill.
#[test]
fn a_drill_cuts_a_rounded_body_and_its_copy() {
    let boss = "ba := point hint((20, 10, 10))\nbb := point hint((26, 10, 30))\nfix((20, 10, 10)) ba\nfix((26, 10, 30)) bb\n\
        bx := line(ba, bb)\np := solid({ q | q in std.sets.Cylinder(bx, r: 4mm); ba distance(in: (0mm, 40mm), along: bx) q })\n\
        p union part\n";
    let round = "part.p round(r: 1mm) part.near\n";
    let text = drawn(&format!("{boss}{COPY}"), &format!("{round}drill cut part\ndrill cut body2\n"));
    let part = as_with_ends(&text, "part");
    assert!((part - 32926.739).abs() < 1e-3, "{part}");
    as_with_ends(&text, "body2");
}

/// The mesh drawn, a claim over both, and the drawing changed under what is remembered of it: the
/// copy moved off along the drill, whose ends are found again.
#[test]
fn a_copy_is_drawn_claimed_and_moved() {
    let text = drawn(&format!("in std.top {{\nmid := point hint((25mm, 25mm))\nfix((25mm, 25mm)) mid\n\
            bar := circle(center: mid)\nradius(2mm) bar\npip := circle(center: c)\nradius(2mm) pip\n}}\n\
            {SLIDE}copy := part at(under: adv) 100deg\nbody2 := solid(copy)\n\
            rod := solid(std.solids.Prism(face(bar), from: 102mm, to: 118mm))\n\
            plug := solid(std.solids.Prism(face(pip), from: 102mm, to: 118mm))\n"),
        "drill cut part\ndrill cut body2\nclaim every q in rod: q in body2\nclaim every q in plug: q in body2\n");
    let mut e = solved(&text);
    let i = ent(&e, "body2").i();
    for policy in [ApproximationPolicy::Mesh, ApproximationPolicy::Report] {
        let v = e.sketch.evaluated_solid(i, policy).unwrap().volume();
        assert!((v - (BLOCK - BORE)).abs() < 0.01 * v, "{v}");
    }
    // the bar stands in the copy's material, and the plug in its bore
    let said: Vec<String> = gcs_core::diagnose::judge_solids(&e.sketch).iter()
        .map(gcs_core::report::solid_claim_text).collect();
    assert!(said.len() == 2 && said[0].contains("holds") && !said[1].contains("holds"), "{said:?}");
    let copy = ent(&e, "copy").i();
    for to in [100.0f64, 2000.0, -700.0, 100.0] {
        let gcs_core::model::SolidDef::Placed { at, .. } = &mut e.sketch.solids[copy].def else { panic!("a copy") };
        at.value = to.to_radians();
        for name in ["part", "body2"] {
            let i = ent(&e, name).i();
            let x = e.sketch.exact_solid(i).unwrap();
            let v = volume(&x.brep);
            assert!((v - (BLOCK - BORE)).abs() < 1e-6 * v, "`{name}` at {to}: {v}");
            let drawn = e.sketch.evaluated_solid(i, ApproximationPolicy::Report).unwrap().volume();
            assert!((drawn - v).abs() < 0.01 * v, "`{name}` at {to}: {drawn} drawn");
        }
    }
}

/// **A roll through everything** (#271) rolls through the copy too.
#[test]
fn a_roll_through_everything_cuts_a_body_and_a_copy_of_it() {
    let ball = "mo := point hint((48, 30, 0))\nmt := point hint((48, 30, 1))\nfix((48, 30, 0)) mo\n\
        fix((48, 30, 1)) mt\nmid := line(mo, mt)\nwheel := frame\nwheel turns(1) mid\n\
        tc := point hint((38, 30, 20))\nfix((38, 30, 20)) tc\nball := std.sets.Ball(tc, r: 3mm)\n\
        construction tool := solid(ball)\n\
        construction removal := solid({ p | some t: p in tool at(under: wheel) t })\n";
    let through = format!("{DRAWN}{COPY}{ball}removal cut part\nremoval cut body2\n");
    let stated = through.replace("some t:", "some t in (-170deg, 170deg):");
    for name in ["part", "body2"] {
        let [v, over] = [&through, &stated].map(|s| {
            let e = solved(s);
            e.sketch.evaluated_solid(ent(&e, name).i(), ApproximationPolicy::Mesh)
                .unwrap_or_else(|m| panic!("`{name}`: {m}")).volume()
        });
        assert!((v - over).abs() < 1e-3 * over, "`{name}`: {v} against {over}");
    }
}

/// **What is made of itself is E041 still**, said by a solid's name and never out of stack: a body with
/// its own copy on it or cut by it, whatever the drill; and a drill that what it cuts is made of
/// otherwise than by a copy — swept — which nothing says the end of.
#[test]
fn a_body_truly_made_of_itself_is_refused_by_name() {
    let refused = |text: &str, says: &str| {
        let (e, said) = lenient::read(text);
        assert!(!e.ok() && said.iter().any(|m| m.contains("E041") && m.contains(says) && m.contains("made of itself")),
                "{said:?}\n{text}");
    };
    for word in ["union", "cut"] {
        for cut in ["drill cut part\n", ""] {
            let text = drawn("copy := part at(under: turn) 90deg\n", &format!("copy {word} part\n{cut}"));
            refused(&text, "`part`");
            refused(&text.replace(THROUGH, crate::through_rounds::ENDED), "`part`");
        }
    }
    let swept = "construction dragged := solid({ p | some t in (0deg, 90deg): p in part at(under: turn) t })\n\
        body2 := solid(dragged)\n";
    refused(&drawn(swept, "drill cut part\ndrill cut body2\n"), "`drill`");
}

/// **Beside a body with no exact build** (#1912): the body and its copy are built, by a drill, and by a
/// half-space and a cylinder kept with each, whichever is written first, and the other is refused where
/// it has its round.
#[test]
fn a_tool_of_no_end_is_applied_to_a_copy_beside_a_body_with_no_exact_build() {
    let with = format!("{COPY}{BIG}");
    for cuts in ["drill cut part\ndrill cut body2\ndrill cut big.body\n", "drill cut big.body\ndrill cut body2\ndrill cut part\n"] {
        let text = drawn(&with, cuts);
        hold(&text, &[("part", BLOCK - BORE), ("body2", BLOCK - 2.0 * BORE)]);
        let e = solved(&text);
        assert_eq!(e.sketch.exact_solid(ent(&e, "big.body").i()).expect_err("big.body"), WHY);
    }
    for (set, want) in [("std.sets.Cylinder(spin, r: 6mm)", PI * 36.0 * 20.0), ("std.sets.HalfSpace(so, std.z, d: 5mm)", 8000.0)] {
        let e = solved(&drawn(&with, &format!("post := solid({set})\npost common part\npost common body2\npost common big.body\n"))
            .replace(THROUGH, ""));
        for name in ["part", "body2"] {
            let v = built(&e, name);
            assert!((v - want).abs() < 1e-6 * want, "{set}, `{name}`: {v} against {want}");
        }
        // (the cylinder leaves `part` no corner, so the third body, made of it, has no round to refuse)
        match e.sketch.exact_solid(ent(&e, "big.body").i()) {
            Ok(_) => assert!((built(&e, "big.body") - PI * 36.0 * 24.0).abs() < 1e-3 && set.contains("Cylinder")),
            Err(why) => assert!(why == WHY && set.contains("HalfSpace"), "{set}: {why}"),
        }
    }
}

/// **A cone grown** (#1896) kept with a body and with its copy, turned about the cone's own axis: the
/// frustum its generators cut the block in, the ball at its tip below them.
#[test]
fn a_cone_grown_is_kept_with_a_body_and_a_copy_of_it() {
    let e = solved(&drawn(COPY, "pitch := std.sets.Cone(spin, half: 20deg)\nfat := { q | q distance(<= 2mm) pitch }\n\
        post := solid(fat)\npost common part\npost common body2\n").replace(THROUGH, ""));
    let half = 20f64.to_radians();
    let (a, b) = (2.0 / half.cos(), 2.0 / half.cos() + 20.0 * half.tan());
    let want = PI * 20.0 / 3.0 * (a * a + a * b + b * b);
    for name in ["part", "body2"] {
        let v = built(&e, name);
        assert!((v - want).abs() < 1e-6 * want, "`{name}`: {v} against {want}");
    }
}

/// **A set of the drill and the copy** (#1911), either written first, the copy of a body it cuts too.
#[test]
fn a_set_of_a_drill_and_a_copy_reads_the_same_in_either_order() {
    for terms in ["q in drill; q in copy", "q in copy; q in drill"] {
        hold(&drawn("copy := part at(under: turn) 90deg\n", &format!("drill cut part\npin := solid({{ q | {terms} }})\n")),
             &[("part", BLOCK - BORE), ("pin", BORE)]);
    }
}
