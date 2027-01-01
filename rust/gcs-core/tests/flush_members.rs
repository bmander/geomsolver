//! **Members of a body with flush faces** (#1930): a face on the boundary of two of them is a face of both,
//! so what a statement picks by either's name is the same in every order the members are written in.
//! Every solid here is held to its closed form in every order; on `main` a round of `slot` and `plate`
//! left the four uprights sharp where `block` was written first, and nothing was said.
use gcs_core::program::{solid_diagnostics, Elaborated};

use crate::common::rounds::{inset, kinds, square_run};
use crate::common::{close, rounds, solid_named, text::solved};
use std::collections::BTreeSet;
use std::f64::consts::PI;

const R: f64 = 0.5;

/// A 20 mm square `p`, a strip `s` 16 wide down the middle of it, and prisms of them: `plate` from 0 to
/// 5, `block` from −2 to 3, `third` from −1 to 4 and `slot` past them all; two rods on one axis, `rod`
/// from 0 to 5 and `bar` from −2 to 3; then `more`.
fn drawn(more: &str) -> Elaborated {
    let (e, said) = read(more);
    assert!(said.is_empty(), "{more}: {said:?}");
    e
}

/// `drawn`, and the code of everything said of it.
fn read(more: &str) -> (Elaborated, Vec<&'static str>) {
    let e = solved(&format!("unit mm\nuse std\nuse std.solids\nuse std.rounds (round, chamfer)\nin std.top {{\n  \
        p := step(u: -10mm, v: -10mm) (c := line) -> step(u: 10mm) (d := line) ->\n    \
          step(v: 10mm) (e := line) -> step(u: -10mm) (f := line) -> close\n  \
        s := step(u: -8mm, v: -20mm) (g := line) -> step(u: 8mm) (h := line) ->\n    \
          step(v: 20mm) (i := line) -> step(u: -8mm) (j := line) -> close\n  \
        o := point\n  fix((0mm, 0mm)) o\n  rim := circle(center: o) hint(r: 10)\n  radius(10mm) rim\n}}\n\
        construction plate := solid(std.solids.Prism(face(p), from: 0mm, to: 5mm))\n\
        construction block := solid(std.solids.Prism(face(p), from: -2mm, to: 3mm))\n\
        construction third := solid(std.solids.Prism(face(p), from: -1mm, to: 4mm))\n\
        construction slot := solid(std.solids.Prism(face(s), from: -30mm, to: 30mm))\n\
        construction rod := solid(std.solids.Prism(face(rim), from: 0mm, to: 5mm))\n\
        construction bar := solid(std.solids.Prism(face(rim), from: -2mm, to: 3mm))\n{more}\n"));
    let said = solid_diagnostics(&e.sketch, &e.map, &e.program);
    let codes = e.diags.iter().chain(&said).map(|d| d.code.as_str()).collect();
    (e, codes)
}

/// The volume of `body` in `drawn(more)`, its STEP and STL written and read back.
fn volume(more: &str) -> f64 {
    gcs_core::brep::props::volume(&rounds::exported(&drawn(more), "body"))
}

/// `body` of `members` kept in common, in each order.
fn orders(members: &[&str]) -> Vec<String> {
    fn of<'a>(m: &[&'a str]) -> Vec<Vec<&'a str>> {
        let Some((first, rest)) = m.split_first() else { return vec![vec![]] };
        of(rest).into_iter().flat_map(|o| (0..m.len()).map(move |k| {
            let mut o = o.clone();
            o.insert(k, first);
            o
        })).collect()
    }
    of(members).into_iter().map(|o| {
        let members: Vec<String> = o.iter().map(|m| format!("q {m}")).collect();
        format!("body := solid({{ q | {} }})\n", members.join("; "))
    }).collect()
}

const ISSUE: [&str; 3] = ["in plate", "in block", "in slot"];

/// How much two rounds of radius `r` ending on one corner take twice: `∫ δ²` over the radius.
fn twice(r: f64) -> f64 { (5.0 / 3.0 - PI / 2.0) * r * r * r }

/// The issue's body with the edges of `slot` and `plate` rounded: two of 20 and four uprights of 3.
fn rounded() -> f64 { 960.0 - 52.0 * square_run(R) + 4.0 * twice(R) }

/// Each word the issue measures, written by either name and over a set, in all six orders.
#[test]
fn a_round_of_two_members_is_the_same_in_every_order() {
    for body in orders(&ISSUE) {
        close(volume(&body), 960.0);
        for word in ["body.slot round(r: 0.5mm) body.plate",
                     "body.plate round(r: 0.5mm) body.slot",
                     "body.slot round(r: 0.5mm) { a | a in body.plate.faces }",
                     // an edge is rounded once, whoever else has it
                     "body.slot round(r: 0.5mm) body.plate\nbody.slot round(r: 0.5mm) body.plate"] {
            close(volume(&format!("{body}{word}")), rounded());
        }
    }
}

/// A chamfer: the flat's section `d²/2`, two of them taking `d³/3` twice at each corner.
#[test]
fn a_chamfer_of_two_members_is_the_same_in_every_order() {
    for body in orders(&ISSUE) {
        let v = volume(&format!("{body}body.slot chamfer(d: 0.5mm) body.plate"));
        close(v, 960.0 - 52.0 * R * R / 2.0 + 4.0 * R * R * R / 3.0);
    }
}

/// **An edge two names reach is rounded once**: the whole body, every edge by every name, and the faces
/// of both flush members taken one after the other.  The body rounded all over is Steiner's, in each order
/// of the two that are flush.
#[test]
fn an_edge_of_two_names_is_rounded_once() {
    for body in orders(&ISSUE) {
        let last = body.contains("in slot })");
        for word in ["round(r: 0.5mm) body", "round(r: 0.5mm) body.faces"].into_iter().filter(|_| last) {
            close(volume(&format!("{body}{word}")), rounds::rounded_box([16.0, 20.0, 3.0], R));
        }
        // the slot's edges with either: the plate's rim below, the block's above, the uprights both's
        let both = volume(&format!("{body}body.slot round(r: 0.5mm) body.plate\nbody.slot round(r: 0.5mm) body.block"));
        close(both, 960.0 - 92.0 * square_run(R) + 8.0 * twice(R));
    }
}

/// **Three members flush together**, in each of twenty-four orders.
#[test]
fn three_members_flush_together() {
    for body in orders(&["in plate", "in block", "in third", "in slot"]) {
        close(volume(&format!("{body}body.slot round(r: 0.5mm) body.plate")), rounded());
    }
}

/// **Faces flush over a part of each**: `plate` and `block` joined stand 7 high, the plate's sides the top
/// 5 of it, in either order.
#[test]
fn faces_flush_over_a_part() {
    for of in ["q in plate or q in block", "q in block or q in plate"] {
        for body in [format!("body := solid({{ q | {of}; q in slot }})\n"), format!("body := solid({{ q | q in slot; {of} }})\n")] {
            close(volume(&body), 16.0 * 20.0 * 7.0);
            let v = volume(&format!("{body}body.slot round(r: 0.5mm) body.plate"));
            close(v, 2240.0 - 60.0 * square_run(R) + 4.0 * twice(R));
            // every edge, those the two share reached by both names over the part they share
            close(volume(&format!("{body}round(r: 0.5mm) body")), rounds::rounded_box([16.0, 20.0, 7.0], R));
        }
    }
}

/// **An edge both of whose faces are both members' is each one's own**, and none where one meets the other:
/// `plate` and `block` joined go on from one another smoothly all round, and a round between them takes
/// nothing and says so (W120), though either's sides meet along the stretch the two share.
#[test]
fn an_edge_both_sides_of_which_are_both_s_is_each_ones_own() {
    for of in ["q in plate or q in block", "q in block or q in plate"] {
        let body = format!("body := solid({{ q | {of} }})\n");
        for word in ["body.plate round(r: 0.5mm) body.block", "body.block chamfer(d: 0.5mm) body.plate"] {
            let (e, said) = read(&format!("{body}{word}"));
            assert_eq!(said, ["W120"], "{word}");
            close(gcs_core::brep::props::volume(&rounds::exported(&e, "body")), 20.0 * 20.0 * 7.0);
        }
        // the whole body's round has them, as an edge of either
        close(volume(&format!("{body}round(r: 0.5mm) body")), rounds::rounded_box([20.0, 20.0, 7.0], R));
    }
}

/// **Members flush all over are one**: kept in common, every side of `plate` is the side of `block` and no
/// more, so a round between the two is a round of every edge.
#[test]
fn members_flush_all_over_are_one() {
    for body in orders(&["in plate", "in block"]) {
        let v = volume(&format!("{body}body.plate round(r: 0.5mm) body.block"));
        close(v, rounds::rounded_box([20.0, 20.0, 3.0], R));
    }
}

/// **Sides flush only where the drawing solves**: the second member's outline seeded up to a millimetre off the
/// first's, and fixed on it.  The faces are named again where it solves.
#[test]
fn sides_flush_only_where_the_drawing_solves() {
    let member = "in std.top {\n  a1 := point hint((-9, -9))\n  a2 := point hint((9.5, -9.2))\n  \
        a3 := point hint((9.2, 9.3))\n  a4 := point hint((-9.4, 9.1))\n  \
        fix((-10, -10)) a1\n  fix((10, -10)) a2\n  fix((10, 10)) a3\n  fix((-10, 10)) a4\n  \
        k := line(a1, a2)\n  l := line(a2, a3)\n  m := line(a3, a4)\n  n := line(a4, a1)\n}\n\
        construction moved := solid(std.solids.Prism(face(k, l, m, n), from: -2mm, to: 3mm))\n";
    for body in orders(&["in plate", "in moved", "in slot"]) {
        close(volume(&format!("{member}{body}body.slot round(r: 0.5mm) body.plate")), rounded());
    }
}

/// **Curved faces flush**: two rods on one axis, the rim of `rod`'s own end rounded.
#[test]
fn two_cylinders_on_one_axis() {
    for body in orders(&["in rod", "in bar"]) {
        let taken = 2.0 * PI * (10.0 - inset(R)) * square_run(R);
        close(volume(&format!("{body}body.rod round(r: 0.5mm) body.rod")), 300.0 * PI - taken);
        close(volume(&format!("{body}round(r: 0.5mm) body")), 300.0 * PI - 2.0 * taken);
    }
}

/// **A `not in` member's face is a face of it**: `block` taken from `plate` leaves the block's top as the
/// body's bottom, and two cuts whose walls are one plane leave one wall, of both.
#[test]
fn a_member_taken_away() {
    for body in orders(&["in plate", "not in block", "in slot"]).into_iter().filter(|b| !b.contains("{ q | q not")) {
        // the face at z = 3, and round it the slot's two edges of 20
        let v = volume(&format!("{body}body.slot round(r: 0.5mm) body.block"));
        close(v, 640.0 - 40.0 * square_run(R));
    }
    // `third` and `block` both end short of the plate's top: what they leave is the higher's
    let cut = |of: &str| format!("construction gap := solid(std.solids.Prism(face(s), from: -30mm, to: 2mm))\n\
        construction gone := solid(std.solids.Prism(face(s), from: -30mm, to: 3mm))\n\
        body := solid({{ q | q in plate; {of} }})\n");
    for of in ["q not in gap; q not in gone", "q not in gone; q not in gap"] {
        let body = cut(of);
        close(volume(&body), 2000.0 - 16.0 * 20.0 * 3.0);
        let e = drawn(&body);
        let rep = gcs_core::report::positions_where(&e.sketch, &e.map, &|n: &str| n.starts_with("body"));
        // the walls at x = ±8 the two cut flush, 20 by 3 of the one and 20 by 2 of the other
        for (n, a) in [("body.gone.g", 60.0), ("body.gap.g", 40.0), ("body.gone.i", 60.0), ("body.gap.i", 40.0)] {
            close(rep.iter().find(|(k, _)| k.as_str() == format!("{n}.area")).unwrap_or_else(|| panic!("{n}: {rep:?}")).1, a);
        }
    }
}

/// What `--where body` says of each face: its area under each of its names, and the whole's once.
#[test]
fn a_face_is_measured_under_each_name() {
    let mut said = BTreeSet::new();
    for body in orders(&ISSUE) {
        let e = drawn(&body);
        let rep = gcs_core::report::positions_where(&e.sketch, &e.map, &|n: &str| n.starts_with("body"));
        let at = |n: &str| rep.iter().find(|(k, _)| k.as_str() == n).map(|(_, v)| *v).unwrap_or_else(|| panic!("{n}: {rep:?}"));
        close(at("body.area"), 2.0 * (16.0 * 20.0 + 16.0 * 3.0 + 20.0 * 3.0));
        for (n, a) in [("plate.d", 48.0), ("plate.f", 48.0), ("block.d", 48.0), ("block.f", 48.0),
                       ("slot.g", 60.0), ("slot.i", 60.0), ("plate.far", 320.0), ("block.near", 320.0)] {
            close(at(&format!("body.{n}.area")), a);
        }
        said.insert(rep.iter().map(|(k, v)| format!("{k} {v:.9}")).collect::<Vec<_>>());
    }
    assert_eq!(said.len(), 1, "one answer, in every order: {said:?}");
}

/// **What is asked of a name is asked of the face**: `==`, `in`, `not in` and `meets` come out alike by
/// either, and a claim over such a face holds in every order.
#[test]
fn a_condition_over_a_face_of_two() {
    // (the faces a set holds, by the edges a round of them with the slot takes)
    let with = |set: &str| format!("picked := {{ a | {set} }}\nbody.slot round(r: 0.5mm) picked");
    for body in orders(&ISSUE) {
        let uprights = 960.0 - 12.0 * square_run(R);
        // the sides the two share, by either's name, among the other's
        for set in ["a in body.plate.faces; a in body.block.faces", "a in body.block.faces; a in body.plate.faces",
                    "a in body.faces; a in body.plate.faces; a in body.block.faces",
                    "a in body.block.faces; a != body.block.near"] {
            close(volume(&format!("{body}{}", with(set))), uprights);
        }
        // what is no face of the plate is the block's top, and not its sides
        for set in ["a in body.block.faces; a not in body.plate.faces",
                    "a in body.block.faces; a != body.plate.d; a != body.plate.f"] {
            close(volume(&format!("{body}{}", with(set))), 960.0 - 40.0 * square_run(R));
        }
        drawn(&format!("{body}sides := {{ a | a in body.faces; area(a) == 48mm^2 }}\n\
            claim every a in sides: a in body.plate.faces\nclaim every a in sides: a in body.block.faces\n\
            claim every a in body.plate.faces: area(a) >= 48mm^2\n\
            claim every a in body.block.faces: a == body.block.near or a in body.plate.faces"));
        // a claim asks it of each face once, whoever's it is
        let e = drawn(&format!("{body}claim every a in body.faces: area(a) > 1mm^2"));
        let [claim] = &e.face_claims[..] else { panic!("one claim") };
        let judged = gcs_core::program::judge_faces(&e.sketch, &e.map, claim);
        assert_eq!((judged.holds, judged.of), (Ok(true), 6), "{body}");
    }
}

/// **A face has one name in a file**, the first member's, and each name once in the reading of it: the
/// body is six planes, whoever they are named for.
#[test]
fn a_file_names_a_face_once() {
    for (body, sides) in [("q in plate; q in block; q in slot", "plate"), ("q in block; q in plate; q in slot", "block")] {
        let b = rounds::exported(&drawn(&format!("body := solid({{ q | {body} }})\n")), "body");
        assert_eq!(kinds(&b).into_iter().collect::<Vec<_>>(), [("plane", 6)]);
        let named: Vec<String> = b.faces().iter().map(|f| f.name.joined()).collect();
        for side in ["d", "f"] {
            assert!(named.contains(&format!("{sides}.{side}")), "{named:?}");
        }
        assert_eq!(named.iter().collect::<BTreeSet<_>>().len(), 6, "{named:?}");
    }
}

/// **The smooth faces a face goes on into** (`body.smooth`) are the same by either name: a ball rolled on
/// the plate's side and on the block's is one ball.
#[test]
fn a_smooth_chain_is_the_same_by_either_name() {
    for body in orders(&["in rod", "in bar"]) {
        let e = drawn(&body);
        let faces = gcs_core::solid::faces::cached(&e.sketch, solid_named(&e, "body")).unwrap();
        let named = |n: &str| (0..faces.paths().len()).filter(|&k| faces.names(k).any(|p| p.text() == n)).collect::<Vec<_>>();
        assert_eq!(named("rod.rim"), named("bar.rim"));
        assert_eq!(faces.smooth(&named("rod.rim")), faces.smooth(&named("bar.rim")));
    }
}

/// **A gear's blank**, `blank` of its members, all turned about one axis: `tube` and `bar` (from 0 to 5 and
/// from −2 to 3) and `third` (from −1 to 4), each from 3 to 9.8 off it; `rod`, `tube` with no bore; `low`
/// and `deep`, bores of 3 up to 2 and to 1.  One tooth space is cut in it by a rack rolling on it, which a
/// body's blank is built by its meridian for, its members' sections combined in the plane (#1958).
fn geared(blank: &str, more: &str) -> Elaborated {
    let (mut sections, mut solids) = (String::new(), String::new());
    for (n, r0, r1, z0, z1) in [("tube", 3.0, 9.8, 0.0, 5.0), ("bar", 3.0, 9.8, -2.0, 3.0), ("third", 3.0, 9.8, -1.0, 4.0),
                                ("rod", 0.0, 9.8, 0.0, 5.0), ("low", 0.0, 3.0, -9.0, 2.0), ("deep", 0.0, 3.0, -9.0, 1.0)] {
        let corners = [(r0, z0), (r1, z0), (r1, z1), (r0, z1)];
        corners.iter().enumerate().for_each(|(k, (r, z))| sections += &format!("  {n}{k} := point\n  fix(({r}, {z})) {n}{k}\n"));
        ["lo", "out", "hi", "in"].iter().enumerate()
            .for_each(|(k, side)| sections += &format!("  {n}_{side} := line({n}{k}, {n}{})\n", (k + 1) % 4));
        solids += &format!("construction {n} := solid(std.solids.Revolution(face({n}_lo, {n}_out, {n}_hi, {n}_in), about: axle))\n");
    }
    let e = solved(&format!("unit mm\nuse std\nuse std.solids\nuse std.solids (cut)\nuse std.rounds (round, chamfer)\n\
        use std.place (right_of, above)\nuse std.motion (spins, slides)\nin std.top {{\n  o := point\n  o coincident std.top.origin\n  \
        s0 := point\n  s1 := point\n  s0 right_of(d: 9mm) o\n  s1 above(d: 10mm) s0\n  construction pitch := line(s0, s1)\n  \
        t0 := point\n  t1 := point\n  t2 := point\n  t3 := point\n  fix((8, -0.42)) t0\n  fix((8, 0.42)) t1\n  \
        fix((11, 1.51)) t2\n  fix((11, -1.51)) t3\n  tip := line(t0, t1)\n  right := line(t1, t2)\n  back := line(t2, t3)\n  \
        left := line(t3, t0)\n}}\nin std.front {{\n  ax0 := point\n  ax1 := point\n  fix((0, 0)) ax0\n  fix((0, 1)) ax1\n  \
        construction axle := line(ax0, ax1)\n{sections}}}\n{solids}\
        construction tooth := solid(std.solids.Prism(face(tip, right, back, left), from: -20mm, to: 20mm))\n\
        turn := frame\nturn spins(1) o\nfeed := frame\nfeed slides(2 * pi * 9mm) pitch\n\
        construction space := solid({{ p | some t: p in tooth at(under: feed, seen_from: turn) t }})\n\
        body := solid({{ q | {blank} }})\nspace cut body\n{more}\n"));
    let said = solid_diagnostics(&e.sketch, &e.map, &e.program);
    assert!(e.diags.is_empty() && said.is_empty(), "{blank}, {more}: {:?} {said:?}", e.diags);
    // (a round laid on it is the built blank's, and no part of its meridian)
    if more.is_empty() {
        let recipe = gcs_core::solid::cad::recipe_static(&e.sketch, solid_named(&e, "body")).unwrap().recipe;
        recipe.meridian([1.0, 0.0, 0.0]).unwrap_or_else(|why| panic!("{blank}: not by its meridian: {why}"));
    }
    e
}

/// The area of each face of `body` by each of its names, but for the tooth space's, as `--where` reads it:
/// of its exact build.
fn named_areas(e: &Elaborated) -> Vec<(String, f64)> {
    gcs_core::brep::export::supply_exact_where(&e.sketch, &|i| e.sketch.solids[i].name == "body");
    gcs_core::report::positions_where(&e.sketch, &e.map, &|n: &str| n.starts_with("body")).iter()
        .filter_map(|(k, v)| Some((k.strip_prefix("body.")?.strip_suffix(".area")?.to_string(), *v)))
        .filter(|(k, _)| !k.starts_with("space")).collect()
}

/// **A gear's blank says a shared face by each of its names** (#1958), in every order of its members: kept in
/// common, two and three, joined, flush over a part, and cut.  The bore is in closed form, and the walls the
/// tooth space reaches one answer in every order.
#[test]
fn a_gears_blank_names_a_shared_face_by_each() {
    let bore = |z: f64| 6.0 * PI * z;
    let cases: [(&[&str], &[(&str, f64)]); 4] = [
        (&["q in tube; q in bar", "q in bar; q in tube"], &[("tube.tube_in", bore(3.0)), ("bar.bar_in", bore(3.0))]),
        (&["q in tube; q in bar; q in third", "q in third; q in bar; q in tube", "q in bar; q in third; q in tube"],
         &[("tube.tube_in", bore(3.0)), ("bar.bar_in", bore(3.0)), ("third.third_in", bore(3.0))]),
        (&["q in tube or q in bar", "q in bar or q in tube"], &[("tube.tube_in", bore(5.0)), ("bar.bar_in", bore(5.0))]),
        (&["q in rod; q not in low; q not in deep", "q in rod; q not in deep; q not in low"],
         &[("low.low_out", bore(2.0)), ("deep.deep_out", bore(1.0))]),
    ];
    for (orders, want) in cases {
        let read: Vec<Vec<(String, f64)>> = orders.iter().map(|b| named_areas(&geared(b, ""))).collect();
        for (of, by) in orders.iter().zip(&read) {
            for (n, a) in want {
                close(by.iter().find(|(k, _)| k == n).unwrap_or_else(|| panic!("{of}: no `{n}`: {by:?}")).1, *a);
            }
            assert_eq!(by.len(), read[0].len(), "{of}: {by:?}, and {:?}", read[0]);
            for ((k, a), (l, b)) in by.iter().zip(&read[0]) {
                assert!(k == l && (a - b).abs() < 1e-6, "{of}: `{k}` is {a}, and `{l}` {b}");
            }
        }
    }
}

/// **What reads a gear's shared face by a name reads it by either** (#1958): the bore `tube` and `bar` share,
/// chamfered and rounded at its lower end, and the points near it.  Through 0.407 a word given the
/// second member's name took nothing, and said nothing.
#[test]
fn a_gears_shared_face_is_read_by_either_name() {
    let (r, d) = (3.0, 0.3);
    let mut near = None;
    let volume = |e: &Elaborated, name: &str| gcs_core::brep::props::volume(&rounds::exported(e, name));
    for blank in ["q in tube; q in bar", "q in bar; q in tube"] {
        let whole = volume(&geared(blank, ""), "body");
        let chamfered = 2.0 * PI * (r + d / 3.0) * d * d / 2.0;
        let rounded = 2.0 * PI * (r + inset(d)) * square_run(d);
        for face in ["body.tube.tube_in", "body.bar.bar_in"] {
            for (word, taken) in [(format!("chamfer(d: {d}mm)"), chamfered), (format!("round(r: {d}mm)"), rounded)] {
                let e = geared(blank, &format!("{face} {word} body.tube.tube_lo"));
                let got = whole - volume(&e, "body");
                assert!((got - taken).abs() < 1e-6, "{blank}: {face} {word} took {got}, not {taken}");
            }
            // the points of the rod within half a millimetre of it, its field's mesh and so to that mesh's
            // sag: the ring about it, and past its upper end half a disc turned about the axis.  By either
            // name they are one set, in either order
            let e = geared(blank, &format!("near := solid({{ p | p in rod; p distance(<= 0.5mm) {face} }})"));
            let got = e.sketch.evaluated_solid(solid_named(&e, "near"), gcs_core::solid::ApproximationPolicy::Report).unwrap().volume();
            let want = PI * (3.5f64.powi(2) - 2.5f64.powi(2)) * 3.0 + 2.0 * PI * r * PI * 0.25 / 2.0;
            assert!((got / want - 1.0).abs() < 1e-2, "{blank}: near {face} is {got}, not {want}");
            assert!((got - *near.get_or_insert(got)).abs() < 1e-9, "{blank}: near {face} is {got}, and {near:?} by another");
        }
    }
}
