//! **A member with no end is ended by whatever its set is kept within that has one** (#1953), another
//! solid, a plain set that has an end, or plain sets that have none and close about it: two half-spaces
//! across a prism through everything, one for a prism ended the other way.  In each of several `or`s,
//! through a nested set, a copy, an instance and its mirror image, and where the `or` is a solid of its
//! own that something else ends.  Every volume is its closed form, read of the exact boundary, in every
//! order of the set's members and of each `or`'s.  And what has no end is refused once, and no more is
//! said of it.
use std::f64::consts::PI;

use gcs_core::program::Elaborated;
use gcs_core::solid::ApproximationPolicy::Report;

use crate::common::{ent, text::solved};
use crate::through_first::{close, orders, read_through, refused, set};
use crate::through_rounds::built;

/// A square of 20 and a strip 16 wide and 40 long right across it.
const DRAWN: &str = "unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.sets\n\
    use std.rounds (round)\nuse std.motion (turns)\nin std.top {\n\
    p := step(u: -10mm, v: -10mm) (pa := line) -> step(u: 10mm) (pb := line) ->\n\
    step(v: 10mm) (pc := line) -> step(u: -10mm) (pd := line) -> close\n\
    s := step(u: -8mm, v: -20mm) (sa := line) -> step(u: 8mm) (sb := line) ->\n\
    step(v: 20mm) (sc := line) -> step(u: -8mm) (sd := line) -> close\n}\n";

/// What a case may name, each drawn only where it is used: a prism nothing is cut by is refused.
const PARTS: [(&str, &str); 14] = [
    ("slot", "construction slot := solid(std.solids.Through(face(s)))\n"),
    ("block", "construction block := solid(std.solids.Prism(face(p), from: -2mm, to: 3mm))\n"),
    ("plate", "construction plate := solid(std.solids.Prism(face(p), from: 0mm, to: 5mm))\n"),
    ("high", "construction high := solid(std.solids.Prism(face(p), from: 4mm, to: 9mm))\n"),
    ("tall", "construction tall := solid(std.solids.Prism(face(p), from: 0mm, to: 30mm))\n"),
    ("across", "construction across := solid(std.solids.Through(face(p)))\n"),
    ("bot", "bot := { q | std.origin distance(>= 0mm, along: std.z) q }\n"),
    ("top4", "top4 := std.sets.HalfSpace(std.origin, std.z, d: 4mm)\n"),
    ("top5", "top5 := std.sets.HalfSpace(std.origin, std.z, d: 5mm)\n"),
    ("leant", "lo := point hint((0, 0, 0))\nlt := point hint((-1, 0, 10))\nfix((0, 0, 0)) lo\n\
        fix((-1, 0, 10)) lt\nll := line(lo, lt)\nleant := std.sets.HalfSpace(lo, ll, d: 5mm)\n"),
    ("before", "before := std.sets.HalfSpace(std.origin, std.y, d: 4mm)\n"),
    ("behind", "behind := { q | std.origin distance(>= 0mm, along: std.y) q }\n"),
    ("ball", "ball := std.sets.Ball(std.origin, r: 9mm)\n"),
    ("rod", "rod := std.sets.Cylinder(std.z, r: 9mm)\n"),
];

/// Whether `text` names `word`, whole.
fn names(text: &str, word: &str) -> bool {
    text.split(|c: char| !c.is_alphanumeric() && c != '_').any(|w| w == word)
}

/// The drawing of `rest` and the parts it names.
fn with(rest: &str) -> String {
    let parts: String = PARTS.iter().filter(|(name, _)| names(rest, name)).map(|(_, text)| *text).collect();
    format!("{DRAWN}{parts}{rest}")
}

/// `body` of `text`, of its exact boundary and of its evaluation, `want`, with nothing said of it.
fn holds(text: &str, want: f64) -> Elaborated {
    let e = solved(text);
    close(built(&e, "body"), want, text);
    close(e.sketch.evaluated_solid(ent(&e, "body").i(), Report).unwrap().volume(), want, text);
    e
}

/// `term` and, an `or`, its members the other way round.
fn turned(term: &str) -> String {
    let mut members: Vec<&str> = term.split(" or ").collect();
    members.reverse();
    members.join(" or ")
}

/// `body` the set of `terms` in every order, each `or` both ways, after `before` and before `after`.
fn every_way(before: &str, terms: &[&str], after: &str, want: f64) {
    let back: Vec<String> = terms.iter().map(|t| turned(t)).collect();
    let back: Vec<&str> = back.iter().map(String::as_str).collect();
    let ways = if back == terms { vec![terms.to_vec()] } else { vec![terms.to_vec(), back] };
    for of in ways.iter().flat_map(|w| orders(w)) {
        holds(&with(&format!("{before}{}{after}", set(&of))), want);
    }
}

const OR: &str = "q in slot or q in block";
const BOTH: &str = "construction both := solid({ q | q in slot or q in block })\n";
/// The strip and the block's two sides beyond it, between 0 and 5.
const BETWEEN: f64 = 16.0 * 40.0 * 5.0 + 4.0 * 20.0 * 3.0;
/// The same within the square.
const WITHIN: f64 = 16.0 * 20.0 * 5.0 + 4.0 * 20.0 * 3.0;

/// What of a disc of radius `r` lies further than `d` from a line through its middle, on one side.
fn beyond(r: f64, d: f64) -> f64 { r * r * (d / r).acos() - d * (r * r - d * d).sqrt() }

/// Two half-spaces; one of them leaning; a ball; a cylinder between two distances; a solid and a
/// half-space.
#[test]
fn a_plain_set_ends_a_member_with_no_end() {
    every_way("", &[OR, "q in plate", "q in top4"], "", 16.0 * 20.0 * 4.0 + 4.0 * 20.0 * 3.0);
    every_way("", &[OR, "q in bot", "q in top5"], "", BETWEEN);
    // the leaning one stands 5·√101/10 up over the strip's middle
    every_way("", &[OR, "q in bot", "q in leant"], "", 640.0 * 0.5 * 101f64.sqrt() + 240.0);
    // the ball less its two caps past the strip, each 1 deep, but for what of them the tall prism holds
    let cap = PI * 1.0 * (27.0 - 1.0) / 3.0;
    every_way("", &["q in slot or q in tall", "q in ball"], "", 4.0 / 3.0 * PI * 729.0 - cap);
    every_way("", &[OR, "q in rod", "q in bot", "q in top4"], "", 4.0 * 81.0 * PI - 2.0 * beyond(9.0, 8.0));
}

/// A cylinder lying across the strip, which the strip ends and which ends the strip.
#[test]
fn a_cylinder_across_it_ends_a_prism_through_everything() {
    let lying = "lo := point hint((0, 0, 0))\nlx := point hint((1, 0, 0))\nfix((0, 0, 0)) lo\nfix((1, 0, 0)) lx\n\
        ll := line(lo, lx)\npin := std.sets.Cylinder(ll, r: 3mm)\n";
    every_way(lying, &[OR, "q in pin"], "", 16.0 * 9.0 * PI + 4.0 * (9.0 * PI - beyond(3.0, 2.0)));
}

/// The prism alone, kept between the two, as with an `or`; and a prism ended one way by its own set,
/// whether that is a solid declared or the set itself, by one half-space the other way, or by a solid.
#[test]
fn one_half_space_ends_a_prism_ended_the_other_way() {
    every_way("", &["q in slot", "q in bot", "q in top5"], "", 3200.0);
    let half = "construction half := solid({ q | q in std.solids.Through(face(s)); q in bot })\n";
    every_way(half, &["q in half", "q in top5"], "", 3200.0);
    every_way(half, &["q in half", "q in plate"], "", 1600.0);
    every_way(half, &["q in half or q in block", "q in top5"], "", 3200.0 + 2000.0 - 960.0);
    every_way(half, &["q in half or q in block", "q in plate"], "", WITHIN);
    every_way("", &["q in std.solids.Through(face(s))", "q in bot", "q in plate"], "", 1600.0);
}

/// Two `or`s, each with a member of no end or one of them alone, and three members in one.
#[test]
fn each_of_several_ors_is_ended() {
    every_way("", &[OR, "q in plate or q in high"], "", 16.0 * 20.0 * 9.0 + 4.0 * 20.0 * 3.0);
    every_way("", &[OR, "q in across or q in high", "q in plate"], "", WITHIN);
    every_way("", &[OR, "q in across or q in high", "q in bot", "q in top5"], "", WITHIN);
    every_way("", &["q in slot or q in block or q in high", "q in tall"], "", 16.0 * 20.0 * 30.0 + 4.0 * 20.0 * 8.0);
}

/// `or q not in …`: outside a solid, with an end and with none; a plain set a member, in and out.
#[test]
fn a_member_kept_out_of_a_solid_is_cut_from_the_rest() {
    every_way("", &["q in slot or q not in block", "q in plate"], "", 1600.0 + 4.0 * 20.0 * 2.0);
    every_way("", &["q in block or q not in slot", "q in plate"], "", 1200.0 + 4.0 * 20.0 * 2.0);
    every_way("", &["q in slot or q in top4", "q in plate"], "", 1600.0 + 4.0 * 20.0 * 4.0);
    every_way("", &["q in slot or q not in top4", "q in plate"], "", 1600.0 + 4.0 * 20.0);
}

/// An `or` declared a solid of its own, used only where something else keeps it: a solid, plain sets,
/// another `or`; cut from a body, two of them, and kept in common with one by a statement; and
/// kept out.
#[test]
fn an_or_of_its_own_is_ended_by_what_it_is_used_in() {
    every_way(BOTH, &["q in both", "q in plate"], "", WITHIN);
    every_way(BOTH, &["q in both", "q in bot", "q in top5"], "", BETWEEN);
    every_way(BOTH, &["q in both", "q in plate or q in high"], "", 16.0 * 20.0 * 9.0 + 4.0 * 20.0 * 3.0);
    every_way(BOTH, &["q in both or q in high", "q in tall"], "", 16.0 * 20.0 * 30.0 + 4.0 * 20.0 * 8.0);
    every_way(BOTH, &["q in plate", "q not in both"], "", 2000.0 - WITHIN);
    holds(&with(&format!("{BOTH}body := solid(plate)\nboth cut body\n")), 2000.0 - WITHIN);
    holds(&with(&format!("{BOTH}body := solid(plate)\nboth common body\n")), WITHIN);
    let e = solved(&with(&format!("{BOTH}body := solid(plate)\nboth cut body\nother := solid(tall)\nboth cut other\n")));
    close(built(&e, "body"), 2000.0 - WITHIN, "two cut by one");
    close(built(&e, "other"), 4.0 * 20.0 * 27.0, "two cut by one");
}

/// Through a set named and used, within another `or` too; a copy a motion places, of the prism and
/// of the `or`; kept by a solid and by plain sets.
#[test]
fn a_member_is_ended_through_a_nested_set_and_a_copy() {
    let u = "u := { q | q in slot or q in block }\n";
    every_way(u, &["q in u", "q in plate"], "", WITHIN);
    every_way(u, &["q in u", "q in bot", "q in top5"], "", BETWEEN);
    every_way("u := { q | q in slot; q in plate }\n", &["q in u or q in high", "q in tall"], "", 1600.0 + 2000.0 - 320.0);
    // turned a quarter about x, the strip stands 16 wide and 40 high, through everything along y, and
    // the block lies from -3 to 2 along y
    let m = "m := frame\nm turns(1) std.x\n";
    let moved = format!("{m}construction moved := slot at(under: m) 90deg\n");
    every_way(&moved, &["q in moved or q in block", "q in plate"], "", WITHIN);
    every_way(&moved, &["q in moved", "q in behind", "q in before"], "", 16.0 * 40.0 * 4.0);
    every_way(&moved, &["q in moved or q in block", "q in behind", "q in before"], "", 2560.0 + 4.0 * 5.0 * 4.0);
    let copy = format!("{m}{BOTH}construction copy := both at(under: m) 90deg\n");
    every_way(&copy, &["q in copy", "q in plate"], "", 1600.0 + 4.0 * 5.0 * 5.0);
    every_way(&copy, &["q in copy", "q in behind", "q in before"], "", 2560.0 + 4.0 * 2.0 * 20.0);
}

/// What a statement does to the body after acts on the set's points: a `cut`, by the member itself
/// too, a `union` and rounds, of an edge the member makes and of one a half-space does.
#[test]
fn a_later_statement_acts_on_the_set() {
    let between = [OR, "q in bot", "q in top5"];
    every_way("", &between, "high union body\n", BETWEEN + 2000.0 - 320.0);
    every_way("", &between, "slot cut body\n", 4.0 * 20.0 * 3.0);
    every_way("", &between, "high cut body\n", BETWEEN - 320.0);
    let off = 1.0 - PI / 4.0;
    every_way("", &between, "body.slot.sa round(r: 1mm) body.slot.sb\n", BETWEEN - 5.0 * off);
    // along the strip's side, 40 long
    every_way("", &between, "body.slot.sa round(r: 1mm) body.top5\n", BETWEEN - 40.0 * off);
    every_way(BOTH, &["q in both", "q in plate"], "high union body\n", WITHIN + 2000.0 - 320.0);
}

/// The set drawn in a component: two instances of it, one standing in a frame turned, and a mirrored
/// one, the strip off the square's middle, so that its image is another solid.
#[test]
fn an_instance_and_its_mirror_image_end_their_members() {
    let corners = |n: &str, at: [(&str, i32); 4]| -> String {
        let points: String = at.iter().enumerate().map(|(k, (x, y))|
            format!("{n}{k} := point hint(({x}, {y}))\n{n}{k} offset(dx: {x}mm, dy: {y}mm) std.top.origin\n")).collect();
        let lines: String = (0..4).map(|k| format!("{n}l{k} := line({n}{k}, {n}{})\n", (k + 1) % 4)).collect();
        points + &lines
    };
    let square = corners("p", [("-10", -10), ("10", -10), ("10", 10), ("-10", 10)]);
    let strip = corners("s", [("-8", -20), ("5", -20), ("5", 20), ("-8", 20)]);
    let sets = "top5 := std.sets.HalfSpace(std.origin, std.z, d: 5mm)\n\
        bot := { q | std.origin distance(>= 0mm, along: std.z) q }\n";
    let plate = "construction plate := solid(std.solids.Prism(face(pl0, pl1, pl2, pl3), from: 0mm, to: 5mm))\n";
    let frame = "in (g := frame) { two := Part() }\nfix(dir == (0, 0, 1)) g.u\nfix(dir == (1, 0, 0)) g.v\n\
        fix(origin == (-90, 5, 12)) g\n";
    let within = 13.0 * 20.0 * 5.0 + 7.0 * 20.0 * 3.0;
    let between = 13.0 * 40.0 * 5.0 + 7.0 * 20.0 * 3.0;
    let both = "construction both := solid({ q | q in slot or q in block })\n";
    for (parts, body, want) in [
        (plate.to_string(), set(&[OR, "q in plate"]), within),
        (sets.to_string(), set(&[OR, "q in bot", "q in top5"]), between),
        (format!("{plate}{both}"), set(&["q in both", "q in plate"]), within),
        (format!("{plate}{both}"), "body := solid(plate)\nboth cut body\n".to_string(), 2000.0 - within),
        (sets.to_string(), format!("{}body.slot.sl0 round(r: 1mm) body.slot.sl1\n", set(&[OR, "q in bot", "q in top5"])),
         between - 5.0 * (1.0 - PI / 4.0)),
    ] {
        for mirror in ["side", "front", "top"] {
            let text = format!("unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.sets\n\
                use std.rounds (round)\nuse std.place (offset)\ncomponent Part() {{\nin std.top {{\n{square}{strip}}}\n\
                construction slot := solid(std.solids.Through(face(sl0, sl1, sl2, sl3)))\n\
                construction block := solid(std.solids.Prism(face(pl0, pl1, pl2, pl3), from: -2mm, to: 3mm))\n\
                {parts}{body}}}\none := Part()\n{frame}three := Part() mirrored({mirror})\n");
            let e = solved(&text);
            for name in ["one.body", "two.body", "three.body"] {
                close(built(&e, name), want, &text);
                close(e.sketch.evaluated_solid(ent(&e, name).i(), Report).unwrap().volume(), want, &text);
            }
            // the image's strip is on the other side of the square's middle, where its instance stands
            let corners = |name: &str| {
                let b = e.sketch.evaluated_solid(ent(&e, name).i(), Report).unwrap().world_bounds();
                [b.lo, b.hi]
            };
            let ([a, b], [c, d]) = (corners("one.body"), corners("three.body"));
            let k = match mirror { "side" => 0, "front" => 1, _ => 2 };
            for q in 0..3 {
                let want = if q == k { [-b[q], -a[q]] } else { [a[q], b[q]] };
                assert!((c[q] - want[0]).abs() < 1e-6 && (d[q] - want[1]).abs() < 1e-6, "{mirror}: {a:?} {b:?}, {c:?} {d:?}\n{text}");
            }
        }
    }
}

/// What a mirrored instance made, read from outside it, is ended where that reads it (#1953): the prism
/// alone and the `or`, kept with the block over the ground, which the preimage is under; cut from it; and
/// read the other way about, a mirrored instance's block kept with a prism outside.
#[test]
fn a_mirrored_instances_member_is_ended_outside_it() {
    let strip = "s0 := point hint((-8, -20))\ns1 := point hint((8, -20))\ns2 := point hint((8, 20))\n\
        s3 := point hint((-8, 20))\ns0 offset(dx: -8mm, dy: -20mm) std.top.origin\n\
        s1 offset(dx: 8mm, dy: -20mm) std.top.origin\ns2 offset(dx: 8mm, dy: 20mm) std.top.origin\n\
        s3 offset(dx: -8mm, dy: 20mm) std.top.origin\na := line(s0, s1)\nb := line(s1, s2)\nc := line(s2, s3)\n\
        d := line(s3, s0)\n";
    let part = format!("use std.place (offset)\ncomponent Part() \
        gives (chan: solid, bar: solid, both: solid) {{\nin std.top {{\n{strip}}}\n\
        chan := solid(std.solids.Through(face(a, b, c, d)))\n\
        bar := solid(std.solids.Prism(face(a, b, c, d), from: -2mm, to: 3mm))\n\
        both := solid({{ q | q in chan or q in bar }})\nkept := solid(bar)\nboth common kept\n}}\n");
    let drawn = |rest: &str| with(&format!("left := Part() mirrored(top)\n{rest}")).replace("in std.top {\np :=", &format!("{part}in std.top {{\np :="));
    let strip = 16.0 * 20.0 * 30.0;
    for name in ["chan", "both"] {
        for terms in orders(&[&format!("q in left.{name}"), "q in tall"]) {
            holds(&drawn(&set(&terms)), strip);
        }
        holds(&drawn(&format!("body := solid(tall)\nleft.{name} common body\n")), strip);
        holds(&drawn(&format!("body := solid(tall)\nleft.{name} cut body\n")), 12000.0 - strip);
    }
    for terms in orders(&["q in left.both", "q in bot", "q in top5"]) {
        holds(&drawn(&set(&terms)), 3200.0);
    }
    // the image of the bar stands from -3 to 2
    for terms in orders(&["q in slot", "q in left.bar"]) {
        holds(&drawn(&set(&terms)), 3200.0);
    }
}

/// **Two half-spaces close about a prism where the solve turns them, not where a hint left them**: along a
/// line hinted to lie in the prism's own section and stood square to it by its relations, they end
/// it, by name or as the section written there, alone and in an `or`; and hinted square but left
/// lying in it, they end nothing, which is refused once the drawing is solved, and once.
#[test]
fn a_direction_the_solve_finds_is_not_read_of_its_hint() {
    let line = |hinted: &str, stood: &str| format!("lo := point hint((0, 0, 0))\nlt := point hint({hinted})\n\
        fix((0, 0, 0)) lo\nll := line(lo, lt)\nll {stood}\nlength(10mm) ll\n\
        under := std.sets.HalfSpace(lo, ll, d: 0mm)\nover := std.sets.HalfSpace(lo, ll, d: 5mm)\n");
    let square = line("(10, 1, 0)", "parallel(sense: same) std.z");
    for (term, want) in [("q in slot", 3200.0), (OR, BETWEEN), ("q in std.solids.Through(face(s))", 3200.0)] {
        for of in orders(&[term, "q not in under", "q in over"]) {
            let text = with(&format!("{square}{}", set(&of)));
            holds(&text, want);
        }
    }
    let lying = line("(1, 0, 10)", "parallel(sense: same) std.x");
    for of in orders(&["q in slot", "q not in under", "q in over"]) {
        let text = with(&format!("{lying}{}", set(&of)));
        let (p, errs, linked) = gcs_core::library::parse_linked(&text);
        assert!(errs.is_empty() && linked.is_empty(), "{errs:?} {linked:?}\n{text}");
        let e = gcs_core::program::elaborate(&p);
        assert_eq!(e.errors().count(), 0, "{text}");
        let sk = crate::common::solved(&e);
        let said = gcs_core::program::solid_diagnostics(&sk, &e.map, &p);
        let said: Vec<String> = said.iter().map(|d| format!("{} {}", d.code.as_str(), d.message)).collect();
        assert_eq!(said.iter().filter(|d| d.starts_with('E')).count(), 1, "{said:?}\n{text}");
        assert!(said[0].contains("`slot`"), "{said:?}\n{text}");
    }
}

/// **What has no end is refused once, at the member, and nothing warned of beside it**: kept within
/// nothing; within another prism through everything; within one half-space, or two that leave it a way
/// out; an `or` of its own that nothing keeps, or only put in `union`; a prism its own set ends one
/// way, by the name of the solid that is.
#[test]
fn what_has_no_end_is_refused_once_and_nothing_beside_it() {
    let half = "half := solid({ q | q in std.solids.Through(face(s)); q in bot })\n";
    let mut cases: Vec<(String, Vec<&str>, &str)> = Vec::new();
    for terms in [vec![OR], vec![OR, "q in across"], vec![OR, "q in top5"], vec![OR, "q in top4", "q in top5"],
                  vec![OR, "q in behind", "q in before"]] {
        cases.push((String::new(), terms, "slot"));
    }
    cases.push((BOTH.to_string(), vec!["q in both"], "slot"));
    cases.push((BOTH.to_string(), vec!["q in both", "q in top5"], "slot"));
    cases.push((BOTH.to_string(), vec!["q in both or q in plate"], "slot"));
    cases.push((half.to_string(), vec!["q in half or q in block"], "half"));
    for (before, terms, none) in &cases {
        for or in [false, true] {
            let back: Vec<String> = terms.iter().map(|t| if or { turned(t) } else { t.to_string() }).collect();
            let back: Vec<&str> = back.iter().map(String::as_str).collect();
            for of in orders(&back) {
                refused_once(&with(&format!("{before}{}", set(&of))), none);
            }
        }
    }
    refused_once(&with(&format!("{BOTH}body := solid(plate)\nboth union body\n")), "slot");
    refused_once(&with(half), "half");
}

/// `text` has one error, the prism's `none`, and no reader of the drawing says another thing of it.
fn refused_once(text: &str, none: &str) {
    let (mut e, p, said) = refused(text);
    assert_eq!(said.len(), 1, "{said:?}\n{text}");
    assert!(said[0].starts_with(&format!("E080 `{none}` is a prism through everything")), "{said:?}\n{text}");
    assert!(!e.diags.iter().any(|d| !d.code.as_str().starts_with('E') && d.message.contains(&format!("`{none}`"))),
            "{text}");
    read_through(&mut e, &p, &[none], text);
}
