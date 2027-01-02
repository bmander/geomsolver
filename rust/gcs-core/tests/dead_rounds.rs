//! **Each round and chamfer of a body is judged by itself** (#1901, W120): one that selects no edge
//! is said where it is written, naming the instance, whatever else the body rounds.
use gcs_core::program::{elaborate, solid_diagnostics};

/// `modules` beside the library.
fn w120_with(src: &str, modules: &[(&str, &str)]) -> Vec<(u32, String)> {
    let (mut prog, errs) = gcs_core::syntax::parse(src);
    assert!(errs.is_empty(), "{errs:?}\n{src}");
    let linked = gcs_core::modules::link(&mut prog, &mut |name: &str| {
        modules.iter().find(|m| m.0 == name).map(|m| m.1.to_string())
            .or_else(|| gcs_core::library::resolve(name))
    });
    assert!(linked.is_empty(), "{linked:?}");
    let mut e = elaborate(&prog);
    assert!(e.ok(), "{:?}\n{src}", e.diags);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success, "{src}");
    solid_diagnostics(&e.sketch, &e.map, &e.program).into_iter()
        .filter(|d| d.code.as_str() == "W120")
        .map(|d| (gcs_core::syntax::line_col(src, d.span.lo).0, d.message)).collect()
}

fn w120(src: &str) -> Vec<(u32, String)> { w120_with(src, &[]) }

const USES: &str = "unit mm\nuse std\nuse std.solids\nuse std.solids (cut)\n\
    use std.rounds (round, chamfer, sharp)\n";

/// A block 50 × 40 × 20 with a blind pocket in its top, its outer sides `body.block.south`, `.east`,
/// `.north` and `.west` and the pocket's `body.pocket.s0` to `.s3`.
const PLATE: &str = "in std.top {\n\
    out := step(u: 50mm, v: 0mm) (south := line) -> step(v: 40mm) (east := line) -> \
      step(u: 0mm) (north := line) -> step(v: 0mm) (west := line) -> close\n\
    slot := step(u: 20mm, v: 10mm) (s0 := line) -> step(v: 30mm) (s1 := line) -> \
      step(u: 10mm) (s2 := line) -> step(v: 10mm) (s3 := line) -> close\n}\n\
    construction block := solid(std.solids.Prism(face(out), from: 0mm, to: 20mm))\n\
    construction pocket := solid(std.solids.Prism(face(slot), from: 10mm, to: 30mm))\n\
    body := solid(block)\npocket cut body\n";

const LIVE: &str = "body.block.south round(r: 2mm) body.block.east\n";
const DEAD: &str = "body.pocket.s1 round(r: 1mm) body.block.east\n";
const DEAD_TOO: &str = "body.block.west chamfer(d: 1mm) body.block.east\n";

/// A component of `formals`, `PLATE` and then `more`.
fn plate(formals: &str, more: &str) -> String {
    format!("component Plate({formals}) {{\n{PLATE}{more}}}\n")
}

/// The line of `src` that `text` begins, the only one.
fn line(src: &str, text: &str) -> u32 {
    let at: Vec<usize> = src.lines().enumerate().filter(|(_, l)| l.trim_start().starts_with(text.trim()))
        .map(|(k, _)| k + 1).collect();
    assert_eq!(at.len(), 1, "{text} in\n{src}");
    at[0] as u32
}

/// That `src` says W120 at the lines of `texts` and nowhere else: what each says.
#[track_caller]
fn at(src: &str, texts: &[&str]) -> Vec<String> {
    let said = w120(src);
    let lines: Vec<u32> = said.iter().map(|s| s.0).collect();
    assert_eq!(lines, texts.iter().map(|t| line(src, t)).collect::<Vec<_>>(), "{said:#?}\n{src}");
    said.into_iter().map(|s| s.1).collect()
}

/// The four rows of the issue's table.
#[test]
fn a_dead_round_is_said_though_another_of_the_body_works() {
    let nowhere = |a: &str, b: &str, of: &str| format!(
        "`{of}{a}` and `{of}{b}` meet in no edge of `{of}body`: they meet nowhere, so nothing is \
         made over them");
    let first = nowhere("body.pocket.s1", "body.block.east", "plate.");
    let within = |more: &str| format!("{USES}{}plate := Plate()\n", plate("", more));

    let said = at(&within(&format!("{LIVE}{DEAD}")), &[DEAD]);
    assert_eq!(said, [format!("in `plate`: {first}")]);
    // at the top level, as it was
    let said = at(&format!("{USES}{PLATE}{LIVE}{DEAD}"), &[DEAD]);
    assert_eq!(said, [nowhere("body.pocket.s1", "body.block.east", "")]);
    // alone, at the round and not at the instance
    assert_eq!(at(&within(DEAD), &[DEAD]), [format!("in `plate`: {first}")]);
    // and both, where both are dead
    let said = at(&within(&format!("{DEAD}{DEAD_TOO}")), &[DEAD, DEAD_TOO]);
    let second = nowhere("body.block.west", "body.block.east", "plate.");
    assert_eq!(said, [format!("in `plate`: {first}"), format!("in `plate`: {second}")]);
    // nothing of a body whose every round works
    at(&within(LIVE), &[]);
}

/// **Once for the statement, however many instances it is dead in**, naming them and no other.
#[test]
fn a_statement_dead_in_some_instances_names_those() {
    let sides = "when k > 0 {\nbody.pocket.s1 round(r: 1mm) body.pocket.s2\n}\n";
    // a pocket's side against the block's, by a hole as deep as the block or not: its floor is
    // no face where it goes through
    let through = PLATE.replace("from: 10mm, to: 30mm", "from: floor, to: 30mm");
    let foot = "body.pocket.s1 chamfer(d: 1mm) body.pocket.far\n";
    let src = format!("{USES}component Plate(floor: Length, k: Scalar) {{\n{through}{LIVE}{sides}\
        {DEAD}{foot}}}\na := Plate(floor: 10mm, k: 0)\nb := Plate(floor: -5mm, k: 1)\n\
        c := Plate(floor: -5mm, k: 0)\n");
    let said = at(&src, &[DEAD, foot]);
    assert!(said[0].starts_with("in `a`, `b` and `c`: `a.body.pocket.s1` and "), "{said:?}");
    assert!(said[1].starts_with("in `b` and `c`: `b.body.pocket.s1` and "), "{said:?}");
    // a component in a component, by its whole name
    let src = format!("{USES}{}component Outer() {{\ninner := Plate()\n}}\no := Outer()\n",
                      plate("", &format!("{LIVE}{DEAD}")));
    assert!(at(&src, &[DEAD])[0].starts_with("in `o.inner`: "));
    // the copies of a ring, and of a block of many
    let made = plate("", &format!("{LIVE}{DEAD}"));
    let ring = format!("{USES}{made}in std.top {{\no := fix((-60mm, -60mm)) point\n}}\n\
        ring 3 about o {{\nplate := Plate()\n}}\n");
    assert!(at(&ring, &[DEAD])[0].starts_with("in `plate[0]`, `plate[1]` and `plate[2]`: "));
    let many = format!("{USES}{made}repeat 6 {{\nplate := Plate()\n}}\n");
    assert!(at(&many, &[DEAD])[0]
        .starts_with("in `plate[0]`, `plate[1]`, `plate[2]` and 3 more instances: "));
}

/// **A statement in a `repeat` is alive where any copy of it is**, whichever comes first, and each
/// statement of the block is its own; so is a word of the author's, whatever its body states.
#[test]
fn a_statement_is_alive_where_any_of_its_copies_or_pairs_is() {
    let both = |tail: &str, dead: &[&str]| {
        at(&format!("{USES}{PLATE}{tail}"), dead);
        at(&format!("{USES}{}plate := Plate()\n", plate("", tail)), dead)
    };
    for list in ["body.pocket.s1, body.block.south", "body.block.south, body.pocket.s1"] {
        both(&format!("repeat q in [{list}] {{\nq round(r: 1mm) body.block.east\n}}\n"), &[]);
    }
    // over sets, of which few pairs meet
    let sides = "sides := { f | f in body.block.faces; f perpendicular std.x }\n";
    both(&format!("{sides}sides round(r: 1mm) body.block\n"), &[]);
    // a set picked in a copy, given to the round as its first operand and as its second
    let near = "near := { b | b in body.block.faces; b meets f; b parallel std.z }\n";
    both(&format!("{sides}repeat f in sides {{\n{near}near round(r: 1mm) f\n}}\n"), &[]);
    both(&format!("{sides}repeat f in sides {{\n{near}f round(r: 1mm) near\n}}\n"), &[]);
    let said = both(&format!("{sides}repeat f in sides {{\nf round(r: 1mm) sides\n\
        f round(r: 1mm) body.block.south\n}}\n"), &["f round(r: 1mm) sides"]);
    assert!(said[0].contains("they meet nowhere") && said[0].ends_with(
        "the first of 2 pairs of operands it is over, and none meets in an edge"), "{said:?}");

    let soften = "A soften B := {\nA round(r: 1mm) B\nB chamfer(d: 1mm) body.block.north\n}\n";
    let src = |a: &str| format!("{USES}{}{PLATE}{LIVE}{a} soften body.block.west\n",
        soften.replace("body.block.north", "A"));
    at(&src("body.block.near"), &[]);
    at(&src("body.pocket.s1"), &["body.pocket.s1 soften"]);
}

/// **What a hand-written block makes in a copy is something**: a block over the faces that meet one
/// along a seam alone makes what it says, and no W120 says nothing is made.
#[test]
fn a_block_written_by_hand_that_makes_its_copies_says_nothing() {
    let slab = "in std.front {\n  o := fix((0, 0)) point\n  a := fix((30, 0)) point\n  \
        b := fix((30, 10)) point\n  c := fix((0, 10)) point\n  m := fix((30, 5)) point\n  \
        bot := line(o, a)\n  cap := arc(center: m, start: a, end: b)\n  top := line(b, c)\n  \
        left := line(c, o)\n  f := face(bot, cap, top, left)\n}\n\
        part := solid(std.solids.Prism(f, from: 0mm, to: 10mm))\n";
    let near = "repeat g in part.bot {\nnear := { h | h in part.cap.faces; h meets g }\n\
        repeat h in near {\nmark := point\nfix((0mm, 0mm, 0mm)) mark\n}\n}\n";
    at(&format!("{USES}{slab}{near}"), &[]);
    let seam = "part.bot round(r: 1mm) part.cap\n";
    assert!(at(&format!("{USES}{slab}{seam}"), &[seam])[0].contains("a seam and no edge"));
}

/// **A module's round is said at the document's instance, led by its place in the module**; one of
/// the library's own component at that instance alone, never inside the library.
#[test]
fn a_round_of_a_module_is_said_by_its_place_there() {
    let module = format!("{USES}{}", plate("", &format!("{LIVE}{DEAD}")));
    let there = line(&module, DEAD);
    let src = "unit mm\nuse std\nuse parts\nx := parts.Plate()\ny := parts.Plate()\n";
    let said = w120_with(src, &[("parts", &module)]);
    let [(4, m)] = &said[..] else { panic!("{said:?}") };
    assert!(m.starts_with(&format!("parts:{there}:1: in `x` and `y`: `x.body.pocket.s1` and ")), "{m}");

    // a component of `std`'s is one statement, its instance's: alive where any round of it is
    let of = |more: &str| w120_with(
        &format!("unit mm\nuse std\nuse std.trial\n{}w := Wrap()\n",
                 "component Wrap() {\nx := std.trial.Plate()\n}\n"),
        &[("std.trial", &format!("{USES}{}", plate("", more)))]);
    assert_eq!(of(&format!("{LIVE}{DEAD}")), []);
    let said = of(&format!("{DEAD}{DEAD_TOO}"));
    let [(5, m)] = &said[..] else { panic!("{said:?}") };
    assert!(m.starts_with("in `w`: `w.x.body.pocket.s1` and ") && !m.contains("trial"), "{m}");
}

/// **A round taken off is judged apart from the rounds beside it**: `sharp` in a component whose
/// dead round is said, and which itself says nothing where it takes its round off.
#[test]
fn a_round_beside_one_taken_off_is_judged_by_itself() {
    let tail = |walls: &str| format!("one := body.block.south round(r: 5mm) body.block.east\n\
        part := solid(body)\nblend := {{ q | q in part.body.one.faces }}\n\
        walls := {{ q | q in part.body.block.faces; {walls} }}\n\
        walls sharp blend\npart.body.pocket.s1 round(r: 1mm) part.body.block.west\n");
    let src = |walls: &str| format!("{USES}{}plate := Plate()\n", plate("", &tail(walls)));
    let dead = "part.body.pocket.s1 round";
    at(&src("q parallel std.z"), &[dead]);
    at(&src("q perpendicular std.x"), &["walls sharp", dead]);
}

/// **A cut body's edge is rounded whatever its set is written as**: a set of one member is that member's
/// body, and a hole cut in it has its edge — named, or in a set of the body's faces.
#[test]
fn a_cut_bodys_edge_is_rounded_whatever_its_set_is_written_as() {
    let of = |body: &str, chamfer: &str| {
        let src = format!("unit mm\nuse std\nuse std.solids\nuse std.solids (cut)\nuse std.rounds (chamfer)\nin std.top {{\n  \
            a := point\n  b := point\n  c := point\n  d := point\n  fix((-10, -10)) a\n  fix((10, -10)) b\n  \
            fix((10, 10)) c\n  fix((-10, 10)) d\n  s := line(a, b)\n  e := line(b, c)\n  n := line(c, d)\n  w := line(d, a)\n  \
            o := point\n  o coincident std.top.origin\n  rim := circle(center: o) hint(r: 3)\n  radius(3mm) rim\n}}\n\
            construction block := solid(std.solids.Prism(face(s, e, n, w), from: 0mm, to: 5mm))\n\
            construction slab := solid(std.solids.Prism(face(s, e, n, w), from: 0mm, to: 9mm))\n\
            construction hole := solid(std.solids.Prism(face(rim), from: -5mm, to: 15mm))\n\
            body := solid({body})\nhole cut body\n{chamfer}\n");
        assert!(w120(&src).is_empty(), "{body}; {chamfer}: {:?}", w120(&src));
        let e = crate::common::read(&src);
        gcs_core::brep::props::volume(&crate::common::rounds::exported(&e, "body"))
    };
    // a cone's frustum round the hole, 1 up and 1 out
    let want = 20.0 * 20.0 * 5.0 - std::f64::consts::PI * (9.0 * 5.0 + (9.0 + 12.0 + 16.0) / 3.0 - 9.0);
    for body in ["{ q | q in block }", "{ q | q in block; q in slab }", "{ q | q in slab; q in block }"] {
        for chamfer in ["body.block.far chamfer(d: 1mm) body.hole.rim",
                        "picked := { a | a in body.faces; a == body.hole.rim }\nbody.block.far chamfer(d: 1mm) picked"] {
            crate::common::close(of(body, chamfer), want);
        }
    }
}
