//! **What is made of a tool with no end has none, whatever the tool cuts** (#1966): a prism through
//! everything, a roll through everything and a set its terms do not close are ended by the bodies
//! they cut or are kept with, for those alone.  So a copy or a body made of one is refused (E080)
//! unless something ends *it*, in every order of the statements; the tool itself, which the drawing
//! keeps, is measured, claimed of, written and drawn by nobody; and what it cuts is what it was.
use gcs_core::model::objects;
use gcs_core::program::{elaborate, solid_diagnostics};
use gcs_core::solid::{endless, ApproximationPolicy::{Mesh, Report}};

use crate::common::{ent, text::solved};
use crate::through_first::{close, orders, read_through, refused};
use crate::through_rounds::built;

/// A square of 20, a strip 16 wide and 40 long right across it, and a frame turning about x.
const DRAWN: &str = "unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.sets\n\
    use std.rounds (round)\nuse std.motion (turns)\nuse std.measures (volume)\nin std.top {\n\
    p := step(u: -10mm, v: -10mm) (pa := line) -> step(u: 10mm) (pb := line) ->\n\
    step(v: 10mm) (pc := line) -> step(u: -10mm) (pd := line) -> close\n\
    s := step(u: -8mm, v: -20mm) (sa := line) -> step(u: 8mm) (sb := line) ->\n\
    step(v: 20mm) (sc := line) -> step(u: -8mm) (sd := line) -> close\n}\nm := frame\nm turns(1) std.x\n";
const SLOT: &str = "slot := solid(std.solids.Through(face(s)))";
const PLATE: &str = "plate := solid(std.solids.Prism(face(p), from: 0mm, to: 5mm))";
const BIG: &str = "big := solid(std.solids.Prism(face(p), from: 0mm, to: 20mm))";

fn drawn(of: &[&str]) -> String { format!("{DRAWN}{}\n", of.join("\n")) }

/// The E080s of a drawing refused, each said of `name`, which is the only solid refused.
fn refuses(text: &str, name: &str) {
    let (mut e, p, said) = refused(text);
    assert!(said.len() == 1 && said[0].starts_with(&format!("E080 `{name}` has no end: it is made of ")), "{said:?}\n{text}");
    read_through(&mut e, &p, &[name], text);
}

/// The issue's document in every order of its statements, and its tool kept with a body and not cut
/// from one.
#[test]
fn a_body_that_is_a_tool_with_no_end_is_refused_in_every_order() {
    for tool in ["slot cut plate", "slot common plate"] {
        for of in orders(&[SLOT, PLATE, tool, "body := solid(slot)"]) {
            refuses(&drawn(&of), "body");
        }
    }
}

/// However it is made of the tool, and whatever else the tool cuts: a set, either way round an
/// `or`, a statement, a copy and an image, one with a cut or a round of its own, and what leaves it
/// a way out.
#[test]
fn whatever_is_made_of_a_tool_with_no_end_is_refused() {
    let low = "low := std.sets.HalfSpace(std.origin, std.z, d: 3mm)";
    let across = "across := solid(std.solids.Through(face(p)))\nacross cut plate";
    for made in [
        "body := solid({ q | q in slot })",
        "body := solid({ q | q in slot or q in big })",
        "body := solid({ q | q in big or q in slot })",
        "body := solid({ q | q in slot; q not in big })",
        "body := solid(big)\nslot union body",
        "body := solid(slot)\nbig cut body",
        "body := slot at(under: m) 90deg",
        "body := slot mirrored(side)",
        "body := solid(slot)\nbody.slot.sa round(r: 1mm) body.slot.sb",
        &format!("{low}\nbody := solid({{ q | q in slot; q in low }})"),
        &format!("{across}\nbody := solid({{ q | q in slot; q in across }})"),
    ] {
        refuses(&drawn(&[SLOT, PLATE, BIG, "slot cut plate\nslot cut big", made]), "body");
        refuses(&drawn(&[made, "slot cut big", PLATE, "slot cut plate", BIG, SLOT]), "body");
    }
}

/// What is made of what is refused is not said as well: the innermost is, once.
#[test]
fn the_innermost_is_refused_once() {
    for of in orders(&["inner := solid(slot)", "body := solid(inner)", "slot cut plate"]) {
        refuses(&drawn(&[&[SLOT, PLATE][..], &of].concat()), "inner");
    }
    refuses(&drawn(&[SLOT, PLATE, "slot cut plate", "inner := slot at(under: m) 90deg", "body := solid(inner)"]), "inner");
}

/// A half-space and a cylinder, sets with no end kept with a plate, and a roll through everything, as
/// a prism is.
#[test]
fn no_other_tool_ends_what_is_made_of_it() {
    let roll = "tc := point hint((8, 0, 0))\nfix((8, 0, 0)) tc\nball := std.sets.Ball(tc, r: 2mm)\n\
        mo := point hint((16, 0, 0))\nmt := point hint((16, 1, 0))\nfix((16, 0, 0)) mo\nfix((16, 1, 0)) mt\n\
        mid := line(mo, mt)\nr := frame\nr turns(1) mid\nconstruction b := solid(ball)\n\
        tool := solid({ q | some t: q in b at(under: r) t })\ntool cut plate";
    for tool in ["tool := solid(std.sets.HalfSpace(std.origin, std.z, d: 3mm))\ntool common plate",
                 "tool := solid(std.sets.Cylinder(std.z, r: 3mm))\ntool common plate",
                 roll] {
        refuses(&drawn(&[PLATE, tool, "body := solid(tool)"]), "body");
    }
    // a plain set cut from one body and made into another is no tool (#1923): refused itself, once
    let said = told(&drawn(&[PLATE, "tool := solid(std.sets.Cylinder(std.z, r: 3mm))\ntool cut plate",
                             "body := solid(tool)"]));
    assert!(said.len() == 1 && said[0].starts_with("E080 `tool` has no end"), "{said:?}");
}

/// Each of two instances of a component refuses its own, and a mirrored one its.
#[test]
fn each_instance_refuses_its_own() {
    let (uses, rest) = DRAWN.split_at(DRAWN.find("in std.top").unwrap());
    let drawing = &rest[..rest.find("m := frame").unwrap()];
    let text = format!("{uses}component Part() \
        gives (q: point) {{\n{drawing}construction t := solid(std.solids.Through(face(p)))\n\
        q := solid(std.solids.Prism(face(p), from: 0mm, to: 4mm))\nt cut q\nbody := solid(t)\n}}\n\
        one := Part()\nin (g := frame) {{ two := Part() }}\nfix(dir == (0, 0, 1)) g.u\nfix(dir == (1, 0, 0)) g.v\n\
        fix(origin == (-90, 5, 12)) g\nthree := Part() mirrored(side)\n");
    let (_, _, said) = refused(&text);
    assert_eq!(said.len(), 3, "{said:?}");
    for name in ["one.body", "two.body", "three.body"] {
        let of = |s: &&String| s.starts_with(&format!("E080 `{name}` has no end"));
        assert_eq!(said.iter().filter(of).count(), 1, "{said:?}");
    }
}

/// **What ends the body itself ends it**, the tool cutting another or not, and what it cuts is what
/// it was: two bodies of different sizes, one the body made of it is cut from, a copy.
#[test]
fn what_is_ended_itself_is_built_as_it_was() {
    let sets = "low := std.sets.HalfSpace(std.origin, std.z, d: 3mm)\nbot := { q | std.origin distance(>= 0mm, along: std.z) q }";
    for (made, want) in [
        ("body := solid({ q | q in slot; q in big })", 6400.0),
        ("body := solid(slot)\nbig common body", 6400.0),
        ("body := solid({ q | q in slot; q in low; q in bot })", 1920.0),
        ("inner := solid(slot)\nbody := solid({ q | q in inner; q in big })", 6400.0),
        ("inner := solid(slot)\nbody := solid(big)\ninner cut body", 1600.0),
        ("inner := solid(slot)\ncopy := inner at(under: m) 90deg\nbody := solid(big)\ncopy common body", 16.0 * 20.0 * 20.0),
    ] {
        for of in orders(&["slot cut plate", made]) {
            let text = drawn(&[&[SLOT, PLATE, BIG, sets][..], &of].concat());
            let e = solved(&text);
            close(built(&e, "body"), want, &text);
            close(built(&e, "plate"), 400.0, &text);
        }
    }
    let e = solved(&drawn(&[SLOT, PLATE, BIG, "slot cut plate", "slot cut big"]));
    close(built(&e, "plate"), 400.0, "plate");
    close(built(&e, "big"), 1600.0, "big");
}

/// The tool, and a body made of it that is one too, is measured, drawn, meshed and written by
/// nobody: no evaluation, no exact boundary, no file, each saying why; and it is no object.
#[test]
fn a_tool_with_no_end_is_no_solid_to_read() {
    let e = solved(&drawn(&[SLOT, PLATE, BIG, "slot cut plate", "body := solid(slot)", "body cut big"]));
    let sk = &e.sketch;
    let say = gcs_core::brep::sweep::Say { stage: &|_| {}, mark: &|_| {} };
    for name in ["slot", "body"] {
        let i = ent(&e, name).i();
        let why = [
            endless::why(sk, i).expect("it has no end"),
            sk.evaluated_solid(i, Report).unwrap_err(),
            sk.evaluated_solid(i, Mesh).unwrap_err(),
            sk.evaluated_for_file(i, Mesh).err().expect("no file"),
            sk.exact_solid(i).err().expect("no boundary"),
            gcs_core::gltf::checked_glb(sk, &[i], Mesh).err().expect("no glTF"),
            gcs_core::brep::export::exact(sk, i, None, None, &say).err().expect("no STEP").to_string(),
        ];
        assert!(why.iter().all(|w| w.contains(&format!("`{name}` has no end"))), "{why:?}");
    }
    let of: Vec<&str> = objects(sk).into_iter().map(|i| sk.solids[i].name.as_str()).collect();
    assert_eq!(of, ["plate", "big"]);
    // nor is one whose copies alone cut, drawn where nothing ends it
    let e = solved(&drawn(&[SLOT, BIG, "moved := slot at(under: m) 90deg", "moved cut big"]));
    let of: Vec<&str> = objects(&e.sketch).into_iter().map(|i| e.sketch.solids[i].name.as_str()).collect();
    assert_eq!(of, ["big"]);
}

/// A claim of it has no answer, which a box of its working extent once gave: a volume, a clearance
/// it goes right through, and what lies within it either way.
#[test]
fn no_claim_is_judged_of_a_tool_with_no_end() {
    let far = "far := solid(std.solids.Prism(face(p), from: 6mm, to: 9mm))";
    for claim in ["claim far clear(0.5mm) slot", "claim every q in slot: q in big", "claim every q in big: q in slot"] {
        let e = solved(&drawn(&[SLOT, PLATE, BIG, far, "slot cut plate", claim]));
        let judged = gcs_core::diagnose::judge_solids(&e.sketch);
        assert_eq!(judged.len(), 1);
        assert_eq!(judged[0].holds(), None, "{claim}");
    }
    let e = solved(&drawn(&[SLOT, PLATE, "slot cut plate", "claim volume(3200mm^3) slot"]));
    let why = gcs_core::measured::read(&e.sketch, &e.sketch.measured[0]).err().expect("no volume");
    assert!(why.contains("`slot` has no end"), "{why}");
}

/// What `text` is told once it is solved, its errors.
fn told(text: &str) -> Vec<String> {
    let (p, errs, linked) = gcs_core::library::parse_linked(text);
    assert!(errs.is_empty() && linked.is_empty(), "{errs:?} {linked:?}\n{text}");
    let e = elaborate(&p);
    assert_eq!(e.errors().count(), 0, "{text}");
    let sk = crate::common::solved(&e);
    solid_diagnostics(&sk, &e.map, &p).iter().map(|d| format!("{} {}", d.code.as_str(), d.message))
        .filter(|d| d.starts_with('E')).collect()
}

/// Nor is a set grown from it, one a distance from it, a sweep of it, or a round at an end it has
/// not; where a round along its side is the tool's own.
#[test]
fn nothing_is_read_off_a_tool_with_no_end_but_its_sides() {
    for made in ["body := std.rounds.Grown(slot, d: 1mm)", "body := solid({ q | q distance(<= 1mm) slot })",
                 "body := solid({ q | some t in (0deg, 30deg): q in slot at(under: m) t })",
                 "slot.sa round(r: 1mm) slot.near"] {
        let said = told(&drawn(&[SLOT, PLATE, "slot cut plate", made]));
        assert!(!said.is_empty() && said.iter().all(|s| s.starts_with("E080") && s.contains("`slot` has no end")),
                "{made}: {said:?}");
    }
    // the strip's corners lie past a square of 20, so the block cut is as wide as they are
    let wide = "wide := solid(std.solids.Prism(face(w), from: 0mm, to: 5mm))";
    let face = "in std.top {\nw := step(u: -30mm, v: -30mm) (wa := line) -> step(u: 30mm) (wb := line) ->\n\
        step(v: 30mm) (wc := line) -> step(u: -30mm) (wd := line) -> close\n}";
    let text = drawn(&[face, wide, SLOT, "slot cut wide", "slot.sa round(r: 1mm) slot.sb"]);
    close(built(&solved(&text), "wide"), 5.0 * (3600.0 - 640.0 + 1.0 - std::f64::consts::FRAC_PI_4), &text);
}

/// **What the solve leaves open is refused once it is solved**: half-spaces along a line hinted
/// square to the strip's section and solved to lie in it, about a body whose tool cuts another.
#[test]
fn a_body_the_solve_leaves_open_is_refused_then() {
    let line = |stood: &str| format!("lo := point hint((0, 0, 0))\nlt := point hint((1, 0, 10))\nfix((0, 0, 0)) lo\n\
        ll := line(lo, lt)\nll {stood}\nlength(10mm) ll\nunder := std.sets.HalfSpace(lo, ll, d: 0mm)\n\
        over := std.sets.HalfSpace(lo, ll, d: 5mm)\nbody := solid({{ q | q in slot; q not in under; q in over }})");
    let text = |stood: &str| drawn(&[SLOT, PLATE, "slot cut plate", &line(stood)]);
    let square = text("parallel(sense: same) std.z");
    close(built(&solved(&square), "body"), 3200.0, &square);
    let said = told(&text("parallel(sense: same) std.x"));
    assert!(said.len() == 1 && said[0].starts_with("E080 `body` has no end"), "{said:?}");
}

/// A tool and its own copy turned across it end each other (#1968), whatever the tool cuts, and a body
/// of either alone is refused: a prism's own sides, put round by a copy, end no more of it.
#[test]
fn a_tool_and_its_turned_copy_are_a_body_and_neither_alone_is() {
    let turned = "turned := slot at(under: m) 90deg";
    for of in orders(&["both := solid({ q | q in slot; q in turned })", turned, "slot cut plate"]) {
        let text = drawn(&[&[SLOT, PLATE][..], &of, &["body := solid(both)"]].concat());
        let e = solved(&text);
        for (name, v) in [("both", 16.0 * 40.0 * 40.0), ("body", 16.0 * 40.0 * 40.0), ("plate", 400.0)] {
            close(built(&e, name), v, &text);
        }
        // (the copy written alone is itself a solid with no end, so only what is asked of stands)
        for (keep, made, last) in [("", "solid(slot)", "other"), (turned, "solid(turned)", "turned")] {
            let text = text.replace("both := solid({ q | q in slot; q in turned })", "").replace(turned, keep)
                .replace("body := solid(both)", &format!("other := {made}"));
            refuses(&text, last);
        }
    }
}
