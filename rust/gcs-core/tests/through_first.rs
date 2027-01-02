//! **A body kept within a prism through everything, whichever member of its set is written first**
//! (#1911): `{ q | q in slot; q in plate }` is `{ q | q in plate; q in slot }`, and `plate` ends
//! `slot` in both.  And a solid nothing ends is refused once, by its name, and is then nothing: it
//! names no solid, so nothing that reads the drawing walks it round.  And so for a member of an `or`
//! (#1935): `{ q | q in slot or q in block; q in plate }` is ended by `plate`.
use gcs_core::diagnose::{diagnose, judge_solids, DiagnoseOptions};
use gcs_core::model::{objects, EntKind, SolidDef};
use gcs_core::program::{elaborate, solid_diagnostics, Elaborated};
use gcs_core::solid::{self, ApproximationPolicy};

use crate::common::{ent, text::solved};
use crate::through_rounds::built;

/// A plate 20 square and 5 high, and a slot 16 wide through everything, standing across it; a
/// block of the plate's outline from -2 to 3.
const DRAWN: &str = "unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.sets\n\
    use std.rounds (round, chamfer)\nuse std.motion (turns)\n\
    in std.front {\nsec := step(u: -10mm, v: -10mm) (a := line) -> step(u: 10mm) (b := line) ->\n\
    step(v: 10mm) (c := line) -> step(u: -10mm) (d := line) -> close\n}\n\
    in std.top {\no := step(u: -8mm, v: -20mm) (e := line) -> step(u: 8mm) (f := line) ->\n\
    step(v: 20mm) (g := line) -> step(u: -8mm) (i := line) -> close\n}\n";
const PLATE: &str = "construction plate := solid(std.solids.Prism(face(sec), from: 0mm, to: 5mm))\n";
const BLOCK: &str = "construction block := solid(std.solids.Prism(face(sec), from: -2mm, to: 3mm))\n";
const SLOT: &str = "construction slot := solid(std.solids.Through(face(o)))\n";
const ENDED: &str = "construction slot := solid(std.solids.Prism(face(o), from: -30mm, to: 30mm))\n";
const ROUND: &str = "body.slot round(r: 0.5mm) body.plate\n";
const CHAMFER: &str = "body.slot chamfer(d: 0.5mm) body.plate\n";

fn drawn(rest: &str) -> String { format!("{DRAWN}{PLATE}{BLOCK}{SLOT}{rest}") }

/// `body` of the points in every one of `terms`, written in that order.
pub fn set(terms: &[&str]) -> String { format!("body := solid({{ q | {} }})\n", terms.join("; ")) }

/// Every order of `of`.
pub fn orders<'a>(of: &[&'a str]) -> Vec<Vec<&'a str>> {
    if of.len() < 2 {
        return vec![of.to_vec()];
    }
    (0..of.len()).flat_map(|k| {
        let mut rest = of.to_vec();
        let first = rest.remove(k);
        orders(&rest).into_iter().map(move |o| std::iter::once(first).chain(o).collect())
    }).collect()
}

pub fn close(v: f64, want: f64, of: &str) { assert!((v - want).abs() < 1e-6 * want, "{v} against {want}\n{of}"); }

/// The issue's document in both orders, with the slot through everything and with ends, the body
/// written below its members and above them; with a chamfer, and with neither.
#[test]
fn a_prism_through_everything_is_written_first_or_last() {
    for (edge, about) in [(ROUND, 1594.731), (CHAMFER, 1587.833), ("", 1600.0)] {
        let ended = built(&solved(&format!("{DRAWN}{PLATE}{ENDED}{}{edge}", set(&["q in slot", "q in plate"]))), "body");
        assert!((ended - about).abs() < 1e-3, "{ended} against {about}");
        for terms in orders(&["q in slot", "q in plate"]) {
            let body = set(&terms);
            for text in [format!("{DRAWN}{PLATE}{SLOT}{body}{edge}"), format!("{DRAWN}{body}{edge}{SLOT}{PLATE}")] {
                close(built(&solved(&text), "body"), ended, &text);
            }
        }
    }
}

/// **A set the drawing sizes ends what one of a stated size does** (#1911): a ball and a cylinder whose
/// radius a point on each sets, unknown when the drawing is read, cut by the slot, kept with it either
/// way round, and written before or after a plate.
#[test]
fn a_set_sized_by_a_point_on_it_ends_a_prism_through_everything() {
    let at = "so := point hint((0, 0, 0))\nsp := point hint((0, 9, 0))\nst := point hint((0, 0, 1))\nfix((0, 0, 0)) so\n\
        fix((0, 9, 0)) sp\nfix((0, 0, 1)) st\nup := line(so, st)\nlow := std.sets.HalfSpace(so, std.z, d: 4mm)\n";
    let ends = "q in rod; q in low; so distance(>= -4mm, along: std.z) q";
    for (free, stated, can) in [
        ("rod := std.sets.Ball(so)\nsp in boundary(rod)\n", "rod := std.sets.Ball(so, r: 9mm)\n", "q in rod"),
        ("rod := std.sets.Cylinder(up)\nsp in boundary(rod)\n", "rod := std.sets.Cylinder(up, r: 9mm)\n", ends),
    ] {
        let can = format!("can := {{ q | {can} }}\n");
        let cut = [free, stated].map(|rod| {
            built(&solved(&format!("{DRAWN}{at}{rod}{can}{SLOT}body := solid(can)\nslot cut body\n")), "body")
        });
        close(cut[0], cut[1], free);
        let want = built(&solved(&format!("{DRAWN}{at}{stated}{can}{ENDED}{}", set(&["q in can", "q in slot"]))), "body");
        let plated = built(&solved(&format!("{DRAWN}{at}{stated}{PLATE}{}", set(&["q in plate", "q in rod"]))), "body");
        for terms in orders(&["q in slot", "q in can"]) {
            let text = format!("{DRAWN}{at}{free}{can}{SLOT}{}", set(&terms));
            close(built(&solved(&text), "body"), want, &text);
        }
        for terms in orders(&["q in plate", "q in rod"]) {
            let text = format!("{DRAWN}{at}{free}{PLATE}{}", set(&terms));
            close(built(&solved(&text), "body"), plated, &text);
        }
    }
}

/// A cone shrunk and then grown (#1920), two offsets that are not one, has no end either: with the slot
/// alone both are refused, and with a plate it reads the same in every order.
#[test]
fn a_cone_shrunk_and_then_grown_ends_no_prism_through_everything() {
    let cone = "so := point hint((0, 0, 0))\nst := point hint((0, -1, 0))\nfix((0, 0, 0)) so\nfix((0, -1, 0)) st\n\
        up := line(so, st)\ncone := std.sets.Cone(up, half: 40deg)\nthin := { q | q distance(<= -2mm) cone }\n\
        fat := { q | q distance(<= 1mm) thin }\n";
    for terms in orders(&["q in slot", "q in fat"]) {
        let (_, _, said) = refused(&format!("{DRAWN}{cone}{SLOT}{}", set(&terms)));
        assert!(said.iter().any(|m| m.contains("`slot` is a prism through everything")), "{said:?}");
    }
    let of = orders(&["q in slot", "q in fat", "q in plate"]);
    let v: Vec<f64> = of.iter()
        .map(|t| built(&solved(&format!("{DRAWN}{cone}{PLATE}{SLOT}{}", set(t))), "body")).collect();
    // the cone's apex 2 / sin 40° into the plate, rounded by the millimetre about it, to its far side
    let (a, h) = (40f64.to_radians(), 5.0 - 2.0 / 40f64.to_radians().sin());
    let past = |x: f64| (x * a.tan() + 1.0 / a.cos()).powi(2);
    let from = -a.sin();
    let cap = 1.0 + from; // the ball below where the cone touches it
    let steps = 20000;
    let side: f64 = (0..steps).map(|k| past(from + (h - from) * (k as f64 + 0.5) / steps as f64)).sum::<f64>()
        * (h - from) / steps as f64;
    let want = std::f64::consts::PI * (side + cap * cap * (3.0 - cap) / 3.0);
    for (v, t) in v.iter().zip(&of) { close(*v, want, &t.join("; ")); }
}

/// Three members in every order: another body, one kept out, a half-space and a cylinder, sets with
/// no end of their own.
#[test]
fn a_set_of_three_reads_the_same_in_every_order() {
    let sets = "low := std.sets.HalfSpace(std.origin, std.z, d: 3mm)\nrod := std.sets.Cylinder(std.z, r: 6mm)\n";
    for (third, want) in [("q in block", 960.0), ("q not in block", 640.0), ("q in low", 1040.0), ("q in rod", f64::NAN)] {
        let mut first = want;
        for terms in orders(&["q in slot", "q in plate", third]) {
            let text = drawn(&format!("{sets}{}", set(&terms)));
            let v = built(&solved(&text), "body");
            if first.is_nan() { first = v; }
            close(v, first, &text);
        }
    }
}

/// What ends it may be a statement's, a copy of the slot is ended as the slot is, a roll through
/// everything as a prism is, and a set of no end named as a solid too.
#[test]
fn whatever_has_no_end_is_ended_by_the_member_that_has() {
    for (rest, want) in [
        (format!("body := solid(slot)\nplate common body\n{ROUND}"), 1594.731),
        (format!("body := solid(plate)\nslot common body\n{ROUND}"), 1594.731),
    ] {
        let v = built(&solved(&drawn(&rest)), "body");
        assert!((v - want).abs() < 1e-3, "{v}\n{rest}");
    }
    let moved = "m := frame\nm turns(1) std.x\nmoved := slot at(under: m) 20deg\n";
    let below = "construction below := solid(std.sets.HalfSpace(std.origin, std.z, d: 3mm))\n";
    for (made, name, want) in [(moved, "moved", 1600.0), (below, "below", 1300.0)] {
        for terms in orders(&[&format!("q in {name}"), "q in plate"]) {
            let text = format!("{DRAWN}{PLATE}{}{made}{}", if name == "moved" { SLOT } else { "" }, set(&terms));
            close(built(&solved(&text), "body"), want, &text);
        }
    }
    let roll = "tc := point hint((8, 0, 0))\nfix((8, 0, 0)) tc\nball := std.sets.Ball(tc, r: 2mm)\n\
        mo := point hint((16, 0, 0))\nmt := point hint((16, 1, 0))\nfix((16, 0, 0)) mo\nfix((16, 1, 0)) mt\n\
        mid := line(mo, mt)\nm := frame\nm turns(1) mid\nconstruction tool := solid(ball)\n\
        construction removal := solid({ p | some t: p in tool at(under: m) t })\n";
    let [a, b] = [["q in removal", "q in plate"], ["q in plate", "q in removal"]].map(|terms| {
        let e = solved(&format!("{DRAWN}{PLATE}{roll}{}", set(&terms)));
        e.sketch.evaluated_solid(ent(&e, "body").i(), ApproximationPolicy::Mesh)
            .unwrap_or_else(|m| panic!("{terms:?}: {m}")).volume()
    });
    close(a, b, "a roll");
}

/// **What an `or` is kept within ends each of its members that has no end** (#1935), in every order of
/// the `or` and of the set, against its volume by hand: the plate to 3 deep, and the slot's 16 of its 20
/// across from there to 5.  With a third member, one kept out, two kept within, two members with no end,
/// another tool of no end and a half-space named as a solid beside what ends it; and the edges the slot
/// makes of the plate's top rounded.
#[test]
fn what_an_or_is_kept_within_ends_each_of_its_members() {
    let more = "construction high := solid(std.solids.Prism(face(sec), from: 4mm, to: 9mm))\n\
        construction across := solid(std.solids.Through(face(sec)))\n\
        construction below := solid(std.sets.HalfSpace(std.origin, std.z, d: 1mm))\n";
    let used = |t: &str| more.lines().filter(|l| t.contains(&format!("q in {}", l.split(' ').nth(1).unwrap()))
        || t.contains(&format!("not in {}", l.split(' ').nth(1).unwrap()))).map(|l| format!("{l}\n")).collect::<String>();
    let round = "body.slot round(r: 0.5mm) body.plate.near\n";
    let cases: [(&[&str], &[&str], f64); 8] = [
        (&["q in slot", "q in block"], &[], 1840.0),
        (&["q in slot", "q in block", "q in high"], &[], 1920.0),
        (&["q in slot", "q in block"], &["q not in high"], 1520.0),
        (&["q in slot", "q in block"], &["q in high"], 320.0),
        (&["q in slot", "q in across"], &[], 2000.0),
        (&["q in slot", "q in block"], &["q in across"], 1840.0),
        (&["q in slot", "q in block"], &["q in below"], 1012.0),
        (&["q in below", "q in high"], &[], 1280.0),
    ];
    for (of, kept, want) in cases {
        for or in orders(of) {
            let or = or.join(" or ");
            let members: Vec<&str> = [or.as_str(), "q in plate"].into_iter().chain(kept.iter().copied()).collect();
            for terms in orders(&members) {
                let body = set(&terms);
                let slot = if body.contains("slot") { SLOT } else { "" };
                let text = format!("{DRAWN}{PLATE}{}{slot}{}{body}", if body.contains("block") { BLOCK } else { "" }, used(&body));
                close(built(&solved(&text), "body"), want, &text);
                if of.len() == 2 && of[1] == "q in block" && kept.is_empty() {
                    // two edges 20 long
                    let off = 2.0 * 20.0 * 0.25 * (1.0 - std::f64::consts::FRAC_PI_4);
                    close(built(&solved(&format!("{text}{round}")), "body"), want - off, &text);
                    let above = format!("{DRAWN}{body}{round}{SLOT}{BLOCK}{PLATE}");
                    close(built(&solved(&above), "body"), want - off, &above);
                }
            }
        }
    }
}

/// The same whatever is the member with no end and whatever ends it: a copy of the slot, a roll through
/// everything, a set named and used, a body the statements make, and a ball a point on it sizes, unknown
/// when the drawing is read.
#[test]
fn an_or_is_ended_by_a_statement_and_ends_a_copy() {
    let moved = "m := frame\nm turns(1) std.x\nmoved := slot at(under: m) 20deg\n";
    for rest in [
        "body := solid({ q | q in slot or q in block })\nplate common body\n".to_string(),
        "body := solid(block)\nslot union body\nplate common body\n".to_string(),
        "body := solid(slot)\nblock union body\nplate common body\n".to_string(),
        format!("u := {{ q | q in slot or q in block }}\n{}", set(&["q in u", "q in plate"])),
        format!("u := {{ q | q in block or q in slot }}\n{}", set(&["q in plate", "q in u"])),
        format!("{moved}{}", set(&["q in moved or q in block", "q in plate"])),
        format!("{moved}{}", set(&["q in plate", "q in block or q in moved"])),
    ] {
        let text = drawn(&rest);
        close(built(&solved(&text), "body"), 1840.0, &text);
    }
    let ball = |r: &str| format!("so := point hint((0, 0, 0))\nsp := point hint((0, 9, 0))\nfix((0, 0, 0)) so\n\
        fix((0, 9, 0)) sp\nconstruction ball := solid(std.sets.Ball(so{r}))\n");
    let want = built(&solved(&format!("{DRAWN}{}{BLOCK}{ENDED}{}", ball(", r: 9mm"),
        set(&["q in slot or q in block", "q in ball"]))), "body");
    for or in ["q in slot or q in block", "q in block or q in slot"] {
        for terms in orders(&[or, "q in ball"]) {
            let text = format!("{DRAWN}{}{BLOCK}{SLOT}{}", ball(", r: 9mm"), set(&terms));
            close(built(&solved(&text), "body"), want, &text);
        }
    }
    let free = "so := point hint((0, 0, 0))\nsp := point hint((0, 9, 0))\nfix((0, 0, 0)) so\nfix((0, 9, 0)) sp\n\
        rod := std.sets.Ball(so)\nsp in boundary(rod)\nconstruction ball := solid(rod)\n";
    for terms in orders(&["q in slot or q in block", "q in ball"]) {
        let text = format!("{DRAWN}{free}{BLOCK}{SLOT}{}", set(&terms));
        close(built(&solved(&text), "body"), want, &text);
    }
    let roll = |t: &str| format!("tc := point hint((8, 0, 0))\nfix((8, 0, 0)) tc\nball := std.sets.Ball(tc, r: 2mm)\n\
        mo := point hint((16, 0, 0))\nmt := point hint((16, 1, 0))\nfix((16, 0, 0)) mo\nfix((16, 1, 0)) mt\n\
        mid := line(mo, mt)\nm := frame\nm turns(1) mid\nconstruction tool := solid(ball)\n\
        construction removal := solid({{ p | some t{t}: p in tool at(under: m) t }})\n\
        construction high := solid(std.solids.Prism(face(sec), from: 4mm, to: 9mm))\n");
    let v: Vec<f64> = [("", ["q in removal or q in high", "q in plate"]), ("", ["q in plate", "q in high or q in removal"]),
                       (" in (0deg, 360deg)", ["q in removal or q in high", "q in plate"])].iter().map(|(t, terms)| {
        let e = solved(&format!("{DRAWN}{PLATE}{}{}", roll(t), set(terms)));
        e.sketch.evaluated_solid(ent(&e, "body").i(), ApproximationPolicy::Mesh)
            .unwrap_or_else(|m| panic!("{terms:?}: {m}")).volume()
    }).collect();
    close(v[1], v[0], "a roll");
    assert!((v[2] - v[0]).abs() < 1e-3 * v[0], "{v:?}");
}

/// What a statement puts on the body goes on the same body in either order.
#[test]
fn a_union_reads_the_same_body_in_either_order() {
    let boss = "boss := solid(std.solids.Prism(face(sec), from: 4mm, to: 9mm))\nboss union body\n";
    let [a, b] = [["q in slot", "q in plate"], ["q in plate", "q in slot"]]
        .map(|terms| built(&solved(&drawn(&format!("{}{boss}", set(&terms)))), "body"));
    close(a, b, boss);
}

/// `text`'s elaboration, refused, and its errors.
pub fn refused(text: &str) -> (Elaborated, gcs_core::syntax::Program, Vec<String>) {
    let (p, errs, linked) = gcs_core::library::parse_linked(text);
    assert!(errs.is_empty() && linked.is_empty(), "{errs:?} {linked:?}\n{text}");
    let e = elaborate(&p);
    let said = e.errors().map(|d| format!("{} {}", d.code.as_str(), d.message)).collect();
    (e, p, said)
}

/// No solid of `e` is made of itself, however far down: what every walk over a solid's operands ends by.
fn acyclic(e: &Elaborated, text: &str) {
    let sk = &e.sketch;
    for i in 0..sk.solids.len() {
        let (mut pending, mut seen) = (sk.solids[i].operands(), std::collections::BTreeSet::new());
        while let Some(o) = pending.pop() {
            assert_ne!(o as usize, i, "`{}` is made of itself\n{text}", sk.solids[i].name);
            if seen.insert(o) {
                pending.extend(sk.solids[o as usize].operands());
            }
        }
    }
}

/// Everything a front end asks of a drawing, asked of `e`, whose solids `none` are refused: each reader
/// comes to an end, and a build of one refused says so by its name.
pub fn read_through(e: &mut Elaborated, p: &gcs_core::syntax::Program, none: &[&str], text: &str) {
    acyclic(e, text);
    let says = |why: &str| none.iter().any(|n| why.contains(&format!("`{n}`")));
    let sk = &e.sketch;
    let say = gcs_core::brep::sweep::Say { stage: &|_| {}, mark: &|_| {} };
    for i in 0..sk.solids.len() {
        solid::resolve(sk, i, 0.1);
        solid::faces::face_paths(sk, i);
        solid::built_on(sk, i);
        solid::unproven_sweep(sk, i);
        solid::faces::stratum_is_whole(sk, i);
        let empty = matches!(sk.solids[i].def, SolidDef::Empty);
        assert_eq!(empty, none.contains(&sk.solids[i].name.as_str()), "`{}`\n{text}", sk.solids[i].name);
        let refusals = [
            solid::validate(sk, i).err(),
            solid::cad::recipe(sk, i).err(),
            sk.exact_solid(i).err(),
            sk.evaluated_solid(i, ApproximationPolicy::Mesh).err(),
            sk.evaluated_solid(i, ApproximationPolicy::Report).err(),
            gcs_core::brep::export::exact(sk, i, None, None, &say).err().map(|r| r.to_string()),
        ];
        if empty {
            for why in refusals {
                let why = why.unwrap_or_else(|| panic!("`{}` was built\n{text}", sk.solids[i].name));
                assert!(says(&why), "{why}\n{text}");
            }
        }
    }
    let all: Vec<usize> = (0..sk.solids.len()).collect();
    gcs_core::clear::interference(sk, &all);
    gcs_core::brep::export::all_built(sk, &objects(sk));
    let _ = gcs_core::gltf::checked_glb(sk, &all, ApproximationPolicy::Mesh);
    judge_solids(sk);
    gcs_core::overview::outline::outline(e);
    // a refusal said as the document was read is not said again: only what follows from it is
    for d in solid_diagnostics(&e.sketch, &e.map, p) {
        assert!(!none.iter().any(|n| d.message.starts_with(&format!("`{n}`"))), "{}\n{text}", d.message);
    }
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert!(!d.warnings.iter().any(|w| none.iter().any(|n| w.starts_with(&format!("`{n}`")))), "{:?}\n{text}", d.warnings);
}

/// **A slot nothing ends is refused once, by its name**, whether or not something reads the body: a
/// round, a chamfer, a body grown from it, a claim of it; alone, within a set of no end, and a member
/// of a union.  And two of them end neither, whichever is written first.
#[test]
fn a_prism_nothing_ends_is_refused_by_name_and_read_by_nothing() {
    let low = "low := std.sets.HalfSpace(std.origin, std.z, d: 3mm)\n";
    let mut bodies = vec!["body := solid(slot)\n".to_string(), set(&["q in slot"])];
    bodies.extend(orders(&["q in slot", "q in low"]).iter().map(|t| format!("{low}{}", set(t))));
    bodies.extend(["q in slot or q in block", "q in block or q in slot"].map(|t| set(&[t])));
    // kept with a set of no end a union is ended by nothing
    bodies.extend(orders(&["q in slot or q in block", "q in low"]).iter().map(|t| format!("{low}{}", set(t))));
    // nor is one declared a solid of its own, where nothing keeps that
    bodies.push(format!("{low}both := solid({{ q | q in slot or q in block }})\n{}", set(&["q in both", "q in low"])));
    let readers = [
        "", "body.e round(r: 0.5mm) body.f\n", "body.slot.e chamfer(d: 0.5mm) body.slot.f\n",
        "big := std.rounds.Grown(body, d: 1mm)\nplate union big.body\n",
        "claim body clear(2mm) plate\nclaim every q in body: q in plate\n",
    ];
    for body in &bodies {
        for reader in readers {
            let text = drawn(&format!("{body}{reader}"));
            let (mut e, p, said) = refused(&text);
            let of = |s: &String| s.starts_with("E080 `slot` is a prism through everything");
            assert_eq!(said.iter().filter(|s| of(s)).count(), 1, "{said:?}\n{text}");
            assert!(!said.iter().any(|s| s.starts_with("E041")), "{said:?}\n{text}");
            read_through(&mut e, &p, &["slot"], &text);
        }
    }
    // nor by another prism through everything that runs its way (one across it does, #1968,
    // `crossing_prisms`)
    let beside = "in std.top {\nw := step(u: 1mm, v: -20mm) (wa := line) -> step(u: 9mm) (wb := line) ->\n\
        step(v: 20mm) (wc := line) -> step(u: 1mm) (wd := line) -> close\n}\n\
        construction beside := solid(std.solids.Through(face(w)))\n";
    for terms in orders(&["q in slot", "q in beside"]) {
        let text = drawn(&format!("{beside}{}{ROUND}", set(&terms)));
        let (mut e, p, said) = refused(&text);
        for name in ["slot", "beside"] {
            assert!(said.iter().any(|s| s.starts_with(&format!("E080 `{name}` is a prism"))), "{said:?}");
        }
        assert!(!said.iter().any(|s| s.starts_with("E041")), "{said:?}\n{text}");
        read_through(&mut e, &p, &["slot", "beside"], &text);
    }
    for terms in orders(&["q in slot or q in block", "q in beside"]) {
        let text = drawn(&format!("{beside}{}", set(&terms)));
        let (mut e, p, said) = refused(&text);
        assert!(said.iter().any(|s| s.starts_with("E080 `slot` is a prism")), "{said:?}");
        read_through(&mut e, &p, &["slot"], &text);
    }
}

/// The other refusals that leave nothing of a solid: an empty body nothing joins, a body made of
/// itself, and a roll through everything cut from nothing — each read by a round and by a body grown.
#[test]
fn whatever_a_refusal_empties_is_read_by_nothing() {
    let reader = "body.near round(r: 0.5mm) body.c\nbig := std.rounds.Grown(body, d: 1mm)\nplate union big.body\n";
    let text = drawn(&format!("body := solid()\n{reader}slot cut plate\n"));
    let (mut e, p, said) = refused(&text);
    assert!(said.iter().any(|s| s.starts_with("E080 `body` is an empty body")), "{said:?}");
    read_through(&mut e, &p, &["body"], &text);

    let text = drawn(&format!("body := solid({{ q | q in other; q in plate }})\n\
        other := solid({{ q | q in body; q in block }})\n{reader}slot cut plate\n"));
    let (mut e, p, said) = refused(&text);
    assert!(said.iter().any(|s| s.starts_with("E041 ") && s.ends_with("is made of itself")), "{said:?}");
    let none: Vec<String> = e.sketch.solids.iter().filter(|s| matches!(s.def, SolidDef::Empty)).map(|s| s.name.clone()).collect();
    assert!(!none.is_empty());
    read_through(&mut e, &p, &none.iter().map(String::as_str).collect::<Vec<_>>(), &text);

    let text = drawn("m := frame\nm turns(1) std.z\nconstruction body := solid({ p | some t: p in block at(under: m) t })\n\
        copy := solid(body)\nbig := std.rounds.Grown(copy, d: 1mm)\nslot cut plate\n");
    let (mut e, p, said) = refused(&text);
    assert!(said.iter().any(|s| s.starts_with("E080 `body` is what a body occupies")), "{said:?}");
    read_through(&mut e, &p, &["body"], &text);
}

/// **A solid that is nothing is of no solid**: it is copied, it is no object of the drawing, and it
/// leads to nothing.
#[test]
fn a_refused_solid_names_nothing() {
    let (e, _, _) = refused(&drawn("body := solid(slot)\n"));
    let slot = e.map.ent_named("slot").expect("its name stands for it");
    assert_eq!(slot.kind, EntKind::Solid);
    assert!(matches!(e.sketch.solids[slot.i()].def, SolidDef::Empty));
    assert!(e.sketch.solids[slot.i()].operands().is_empty() && e.sketch.children(slot).is_empty());
    assert!(!objects(&e.sketch).contains(&slot.i()));
    assert!(matches!(gcs_core::graft::copy(&e.sketch, &[slot]).solids[0].def, SolidDef::Empty));
}
