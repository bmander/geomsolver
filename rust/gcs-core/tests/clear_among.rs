//! **That no two of an assembly's parts share material, claimed in the document** (#1894):
//! `claim clear pump`, judged by the check of every pair (`--interference`'s) and reported beside
//! the other claims.
use crate::common::lenient::{read, solved};
use gcs_core::diagnose::{diagnose, AmongVerdict, DiagnoseOptions, SolidOutcome};
use gcs_core::json::Json;
use gcs_core::program::Elaborated;
use gcs_core::report::{clear_among_json, clear_among_texts};

const HEAD: &str = "unit mm\nuse std\nuse std.solids (cut, common)\nuse std.rounds (round)\n";

/// The issue's drawing, a screw's head beside a rib whose fillet it cuts into, its centre `x` out.
fn screwed(x: f64) -> String {
    format!("unit mm\nuse std\nuse std.solids\nuse std.solids (union)\nuse std.rounds (round)\n\
        in std.top {{\n\
        pad := step(u: 40mm, v: 0mm) (p0 := line) -> step(v: 30mm) (p1 := line) ->\n\
          step(u: 0mm) (p2 := line) -> step(v: 0mm) (p3 := line) -> close\n\
        wall := step(u: 10mm, v: 0mm) (w0 := line) -> step(v: 30mm) (w1 := line) ->\n\
          step(u: 0mm) (w2 := line) -> step(v: 0mm) (w3 := line) -> close\n\
        at := fix(({x}mm, 15mm)) point\nhead_ := circle(center: at)\nradius(7mm) head_\n}}\n\
        part := solid(std.solids.Prism(face(pad), from: 0mm, to: 8mm))\n\
        construction rise := solid(std.solids.Prism(face(wall), from: 0mm, to: 30mm))\n\
        rise union part\npart.rise round(r: 5mm) part.near\n\
        head := solid(std.solids.Prism(face(head_), from: 8mm, to: 14mm))\n")
}

/// A block `name`, ten square in the front and `from` to `to` through, its corner at `(x, 0)`.
fn slab(name: &str, x: f64, from: f64, to: f64) -> String {
    let e = x + 10.;
    format!("in std.front {{\n{name}a := point\n{name}b := point hint(({e}, 0))\n\
        {name}c := point hint(({e}, 10))\n{name}d := point hint(({x}, 10))\nfix(({x}, 0)) {name}a\n\
        fix(({e}, 0)) {name}b\nfix(({e}, 10)) {name}c\nfix(({x}, 10)) {name}d\n}}\n\
        {name} := solid(std.solids.Prism(face({name}a, {name}b, {name}c, {name}d, -> close), \
        from: {from}mm, to: {to}mm))\n")
}

fn block(name: &str, x: f64) -> String {
    slab(name, x, -5., 0.)
}

/// `a` two deep in `b`, and `c` against `b`'s far side.
fn blocks() -> String {
    format!("{HEAD}{}{}{}", block("a", 0.), block("b", 8.), block("c", 18.))
}

/// The claims of `e` that no two of several solids share material, as its report judges them.
fn judged(e: &mut Elaborated) -> Vec<AmongVerdict> {
    diagnose(&mut e.sketch, DiagnoseOptions::default()).clear_among
}

/// Each claim's report, lines and all.
fn said(src: &str) -> Vec<Vec<String>> {
    let mut e = solved(src);
    let found = judged(&mut e);
    found.iter().map(|v| clear_among_texts(&e.sketch, v)).collect()
}

/// Each claim's first line, up to what was read.
fn heads(src: &str) -> Vec<String> {
    said(src).iter().map(|l| l[0].split(" near)").next().unwrap().to_string()).collect()
}

fn text<'a>(o: &'a Json, k: &str) -> &'a str {
    o.get(k).unwrap_or_else(|| panic!("no `{k}`")).as_str()
}

#[test]
fn a_clash_nobody_thought_of_is_refuted_with_the_pair_the_depth_and_the_faces() {
    let mut e = solved(&format!("{}claim clear\n", screwed(18.5)));
    let v = &judged(&mut e)[0];
    assert_eq!(v.outcome(), SolidOutcome::Refuted);
    let lines = clear_among_texts(&e.sketch, v);
    assert_eq!(lines[0], "claim clear — refuted, 2 solids, 1 pair (1 near): 1 sharing material");
    // (its last figures are of where the drawing's solve started, within the 0.0024 it is read to)
    assert!(lines[1].starts_with("  `part` and `head` overlap 0.924"), "{lines:?}");
    assert!(lines[1].contains("deepest at (11.96") && lines[1].contains(".round and head.far"),
            "{lines:?}");
    // by the check a run asks for, and no other
    let whole = gcs_core::clear::interference(&e.sketch, &gcs_core::model::objects(&e.sketch));
    let gcs_core::clear::Checked::Here(here) = v.found().unwrap() else { panic!("a pose") };
    assert_eq!(format!("{here:?}"), format!("{whole:?}"));

    let json = clear_among_json(&e.sketch, v);
    assert_eq!((text(&json, "statement"), text(&json, "verdict")), ("claim clear", "refuted"));
    assert!((json.get("measured").unwrap().as_f64() + 0.9241).abs() < 2.4e-3);
    assert!(text(json.get("nearest").unwrap(), "a").ends_with(".round"));
    let pairs = json.get("interference").unwrap().get("overlapping").unwrap();
    assert_eq!((text(&pairs.arr()[0], "a"), text(&pairs.arr()[0], "b")), ("part", "head"));

    // moved out of the fillet, onto the plate, which it touches
    assert_eq!(said(&format!("{}claim clear\n", screwed(23.))),
               [["claim clear — holds, 2 solids, 1 pair (1 near): none shares material"]]);
}

#[test]
fn it_is_of_the_solids_named_and_touching_is_clear() {
    assert_eq!(heads(&format!("{}claim clear\nclaim clear [b, c]\nclaim clear [a, b]\n\
                               claim clear [a, a]\nclaim clear a\nclear [a, c]\n", blocks())), [
        "claim clear — refuted, 3 solids, 3 pairs (2",
        "claim clear [b, c] — holds, 2 solids, 1 pair (1",
        "claim clear [a, b] — refuted, 2 solids, 1 pair (1",
        // one solid is no pair
        "claim clear [a, a] — holds, 1 solid, 0 pairs (0",
        "claim clear a — holds, 1 solid, 0 pairs (0",
        // a claim, said with the word or not, as every one about solids is
        "claim clear [a, c] — holds, 2 solids, 1 pair (0",
    ]);
}

/// A claim says what is so and changes nothing: no row, no unknown.
#[test]
fn it_adds_nothing_to_what_is_solved() {
    let (bare, claimed) = (solved(&blocks()), solved(&format!("{}claim clear\n", blocks())));
    let size = |e: &Elaborated| (e.sketch.params.len(), e.sketch.constraints.len());
    assert_eq!(size(&bare), size(&claimed));
}

/// The parts of a drawing are what nothing else is made of and no construction: a body's own cutter
/// and the solid it was cut by stand where it has none of their material or all of it.  One named
/// is itself, whatever it is.
#[test]
fn a_body_is_not_held_clear_of_what_it_is_made_of() {
    let cut = format!("{HEAD}{}{}{}k common a\n", block("a", 0.), slab("k", 8., -3., 2.),
                      block("c", 18.));
    assert_eq!(heads(&format!("{cut}claim clear\nclaim clear [a, k]\n")), [
        "claim clear — holds, 2 solids, 1 pair (0",
        "claim clear [a, k] — refuted, 2 solids, 1 pair (1",
    ]);
    let construction = blocks().replace("\na := ", "\nconstruction a := ");
    assert_eq!(heads(&format!("{construction}claim clear\nclaim clear [a, b]\n")), [
        "claim clear — holds, 2 solids, 1 pair (1",
        "claim clear [a, b] — refuted, 2 solids, 1 pair (1",
    ]);
}

/// Two discs of radius 5, `gap` between their centres, which claim themselves apart.
const PAIR: &str = "\
unit mm
use std
use std.solids
component Pair(x: Length, gap: Length) gives (right: solid) {
  in std.front {
    o := fix((x, 0mm)) point
    q := fix((x + gap, 0mm)) point
    r := radius(5mm) circle(center: o)
    s := radius(5mm) circle(center: q)
  }
  left := solid(std.solids.Prism(face(r), from: 0mm, to: 5mm))
  right := solid(std.solids.Prism(face(s), from: 0mm, to: 5mm))
  claim clear
}
";

#[test]
fn a_part_of_an_assembly_states_its_own() {
    // written in the component, it is each instance's own, whatever stands beside it
    let src = format!("{PAIR}p := Pair(x: 0mm, gap: 12mm)\nq := Pair(x: 20mm, gap: 8mm)\n\
        claim clear p\nclaim clear [p, q]\nclaim clear [p, q.right]\n");
    let lines = said(&src);
    assert_eq!(lines.iter().map(|l| l[0].as_str()).collect::<Vec<_>>(), [
        "claim clear, all of p — holds, 2 solids, 1 pair (0 near): none shares material",
        "claim clear, all of q — refuted, 2 solids, 1 pair (1 near): 1 sharing material",
        "claim clear p — holds, 2 solids, 1 pair (0 near): none shares material",
        "claim clear [p, q] — refuted, 4 solids, 6 pairs (2 near): 2 sharing material",
        "claim clear [p, q.right] — holds, 3 solids, 3 pairs (0 near): none shares material",
    ]);
    assert!(lines[1][1].starts_with("  `q.left` and `q.right` overlap"), "{lines:?}");

    // copies by their index, and an instance within another by its own path or its own body's
    let src = format!("{PAIR}component Two(x: Length) \
        gives (u: group) {{\n  u := Pair(x: x, gap: 8mm)\n  \
        v := Pair(x: x + 30mm, gap: 12mm)\n  claim clear v\n  claim clear\n}}\nt := Two(x: 5mm)\n\
        claim clear t.u\nrepeat 2 as i {{\n  m := Pair(x: 100mm + i * 9mm, gap: 30mm)\n}}\n\
        claim clear m[1]\nclaim clear [m[0], m[1]]\n");
    assert_eq!(heads(&src), [
        "claim clear, all of t.u — refuted, 2 solids, 1 pair (1",
        "claim clear, all of t.v — holds, 2 solids, 1 pair (0",
        "claim clear t.v — holds, 2 solids, 1 pair (0",
        "claim clear, all of t — refuted, 4 solids, 6 pairs (1",
        "claim clear t.u — refuted, 2 solids, 1 pair (1",
        "claim clear, all of m[0] — holds, 2 solids, 1 pair (0",
        "claim clear, all of m[1] — holds, 2 solids, 1 pair (0",
        "claim clear m[1] — holds, 2 solids, 1 pair (0",
        "claim clear [m[0], m[1]] — refuted, 4 solids, 6 pairs (2",
    ]);
}

/// A shaft of radius `r` pressed 0.02 into its collar at 8.02, with `claim` said of the two.
fn pressed(claim: &str) -> String {
    format!("{HEAD}in std.front {{\no := point\nfix((0, 0)) o\nrim := radius(20mm) circle(center: o)\n\
        eye := radius(8mm) circle(center: o)\njournal := radius(8.02mm) circle(center: o)\n}}\n\
        collar := solid(std.solids.Prism(face(rim, holes: eye), from: -10mm, to: 0))\n\
        shaft := solid(std.solids.Prism(face(journal), from: -20mm, to: 10mm))\n{claim}\nclaim clear\n")
}

#[test]
fn a_pair_that_may_share_by_its_own_claim_is_held_to_that_one() {
    assert_eq!(said(&pressed("claim shaft clear(-0.03mm) collar")),
        [["claim clear — holds, 2 solids, 1 pair (1 near): 1 sharing material, as claimed"]]);
    for claim in ["", "claim shaft clear(-0.01mm) collar", "claim shaft clear(0mm) collar"] {
        assert!(heads(&pressed(claim))[0].starts_with("claim clear — refuted"), "{claim}");
    }
}

/// What the pair's own claim may allow and is not decided of refutes nothing, and holds nothing.
#[test]
fn a_pair_whose_own_claim_is_undecided_is_not_refuted() {
    use gcs_core::clear::{Checked, Checking};
    let e = solved(&blocks());
    let mut checking = Checking::new(&[0, 1]);
    while !checking.done() { checking.step(&e.sketch); }
    let Checked::Here(mut found) = checking.found() else { panic!("a pose") };
    found.overlapping[0].open = Some("within geometric uncertainty".into());
    let mut sk = solved(&format!("{}claim clear\n", blocks())).sketch;
    let v = AmongVerdict::of(&sk.clear_among.remove(0), Ok(Checked::Here(found)));
    assert_eq!((v.outcome(), v.witness().is_none()), (SolidOutcome::Indeterminate, true));
    let lines = clear_among_texts(&sk, &v);
    assert!(lines[0].starts_with("claim clear — undecided"), "{lines:?}");
    assert!(lines[1].starts_with("  `a` and `b` overlap 2mm deep, and whether its own claim allows \
                                  that is undecided: within geometric uncertainty"), "{lines:?}");
}

/// **What could not be judged is never said to hold**: a solid that does not build is named, and
/// what stands where the drawing does not meet its constraints is not read at all.
#[test]
fn what_could_not_be_judged_is_undecided() {
    // a ball too big for the block it is to roll in, whose three edges none shares with `c`
    let unbuilt = format!("{HEAD}{}{}round(r: 30mm) a\nclaim clear\n", block("a", 0.), block("c", 40.));
    let lines = &said(&unbuilt)[0];
    assert!(lines[0].starts_with("claim clear — undecided, 1 solid, 0 pairs"), "{lines:?}");
    assert!(lines[0].ends_with(", 1 solid not checked"), "{lines:?}");
    assert!(lines[1].starts_with("  `a` not checked: "), "{lines:?}");
    // a pair that clashes beside it is refuted all the same
    let beside = unbuilt.replace("claim clear", &format!("{}claim clear", block("b", 48.)));
    assert!(said(&beside)[0][0].starts_with("claim clear — refuted"));

    let mut e = solved(&format!("{PAIR}p := Pair(x: 0mm, gap: 12mm)\n"));
    let r = e.sketch.params.iter().position(|p| p.value == 5.).expect("a radius");
    e.sketch.params[r].value = 9.;
    let v = &gcs_core::diagnose::judge_all_solids(&e.sketch).1[0];
    assert_eq!(v.outcome(), SolidOutcome::Indeterminate);
    let lines = clear_among_texts(&e.sketch, v);
    assert!(lines[0].contains("does not satisfy the drawing's constraints"), "{lines:?}");
}

/// The arm of `interference.rs`, swung through a post by a declared parameter.
const SWUNG: &str = "\
unit mm
use std
use std.solids (union)
use std.place (vertical, coords, on_u)
use std.motion (turns)
use std.shapes
param t: Angle over (0deg, 90deg)
in std.front {
  construction pivot := vertical line(std.origin, hint((0, 10)))
  length(10mm) pivot
}
in std.top {
  ac := point hint((20, 0))
  ac on_u(d: 20mm) std.top
  arm_r := std.shapes.CenteredRectangle(ac, w: 40mm, h: 6mm)
  pc := point hint((25, 25))
  pc coords(du: 25mm, dv: 25mm) std.top
  post_r := radius(4mm) circle(center: pc)
}
swing := frame
swing turns(1) pivot
fix(value == t) swing
construction arm := solid(std.solids.Prism(face(arm_r.loop), from: 0mm, to: 5mm))
post := solid(std.solids.Prism(face(post_r), from: 0mm, to: 5mm))
arm_at := arm at swing
";

#[test]
fn it_is_said_over_a_declared_parameter() {
    let lines = said(&format!("{SWUNG}claim clear\nclaim every t: clear\n\
                               claim every t in (0deg, 20deg): clear [arm_at, post]\n"));
    assert_eq!(lines.iter().map(|l| l[0].as_str()).collect::<Vec<_>>(), [
        "claim clear — holds, 2 solids, 1 pair (0 near): none shares material",
        "claim every t in (0, 90): clear — refuted, sampled at 37, 2 solids, 1 pair (1 near): 1 \
         sharing material",
        "claim every t in (0, 20): clear [arm_at, post] — sampled success (continuous interval \
         unproven), sampled at 37, 2 solids, 1 pair (0 near): none shares material",
    ]);
    // the closed form of `interference.rs`: from 42.5deg to 47.5deg the post is in by its height
    assert!(lines[1][1].contains("overlap 5mm deep") && lines[1][1].contains(" at t = 4")
            && lines[1][1].contains("the deepest of 9 samples"), "{lines:?}");
}

/// A parameter of a whole turn is claimed over a window past its start, read there as it is at the
/// angles the window comes round to.
#[test]
fn a_window_past_a_whole_turns_start_is_read_where_it_comes_round() {
    let round = SWUNG.replace("over (0deg, 90deg)", "over (0deg, 360deg)");
    let lines = said(&format!("{round}claim every t in (320deg, 380deg): clear\n\
                               claim every t in (320deg, 410deg): clear\n"));
    assert!(lines[0][0].contains("sampled success"), "{lines:?}");
    assert!(lines[1][0].contains("refuted") && lines[1][1].contains(" at t = 40"), "{lines:?}");
}

#[test]
fn what_it_is_not_said_of() {
    for (claim, code, words) in [
        ("claim clear(2mm) [a, b]", "syntax", "`a clear(2mm) b`"),
        ("claim clear(2mm) a", "syntax", "`a clear(2mm) b`"),
        ("claim clear []", "syntax", "`clear [a, b]`"),
        ("claim clear aa", "E040", "`aa` is a point"),
        ("claim clear nought", "E101", "no such entity: `nought`"),
        ("claim clear [a, nought]", "E101", "no such entity: `nought`"),
        ("claim clear e", "E040", "`e` is an instance with no solid in it"),
        // between two it is the room between them, and touching is said as every two of two
        ("claim a clear b", "E040", "may touch, is `claim clear [a, b]`"),
    ] {
        let src = format!("{}component Empty(c: point) {{\n  d := point\n  d coincident c\n}}\n\
                           e := Empty(aa)\n{claim}\n", blocks());
        let (_, d) = read(&src);
        assert!(d.iter().any(|m| m.starts_with(code) && m.contains(words)), "{claim}: {d:?}");
        assert_eq!(d.len(), 1, "{claim}: {d:?}");
    }
    // a frame's roll moves the solids under it and no others: said over what turns the frame
    let (_, d) = read(&format!("{SWUNG}claim every swing in (0deg, 20deg): clear\n"));
    assert!(d.len() == 1 && d[0].contains("`fix(value == t) swing`"), "{d:?}");
}

/// A solid called `clear` is named as any other, and the claim prints as it is written.
#[test]
fn it_is_read_and_printed_as_it_is_written() {
    let named = format!("{HEAD}{}{}clear := solid({{ p | p in a }})\nclaim c clear(1mm) clear\n\
                         claim clear clear\nclaim clear [clear, c]\n", block("a", 0.), block("c", 40.));
    let mut e = solved(&named);
    assert_eq!(e.sketch.solid_claims.len(), 1);
    assert!(judged(&mut e).iter().all(|v| v.holds() == Some(true)));

    let src = format!("{}claim clear\nclaim clear a\nclaim clear [a, c]\n", blocks());
    let (mut prog, errs, _) = gcs_core::library::parse_linked(&src);
    assert!(errs.is_empty(), "{errs:?}");
    let printed = gcs_core::syntax::render_flat(&mut prog).unwrap().to_string();
    let claims: Vec<&str> = printed.lines().filter(|l| l.starts_with("claim")).collect();
    assert_eq!(claims, ["claim clear", "claim clear a", "claim clear [a, c]"]);
    assert_eq!(solved(&printed).sketch.clear_among.len(), 3);
}

/// A page's judge steps a solid or a pair at a time, after the claims about two, says which it is
/// at, and comes to the report's own lines.
#[test]
fn a_page_judges_it_a_step_at_a_time() {
    use gcs_core::program::{stated_json, ClaimsJudge};
    let e = solved(&format!("{}claim a clear(1mm) c\nclaim clear\n", blocks()));
    let stated = stated_json(&e.sketch, &[]);
    assert_eq!(stated.arr().iter().map(|c| text(c, "text")).collect::<Vec<_>>(),
               ["claim a clear(1mm) c", "claim clear"]);
    let mut judge = ClaimsJudge::new(e.sketch.clone(), e.map.clone(), vec![]);
    let (mut doing, mut last) = (vec![], -1.);
    loop {
        let p = judge.progress();
        assert!(p.fraction() >= last, "{} after {last}", p.fraction());
        last = p.fraction();
        doing.push(p.doing());
        if judge.step() { break; }
    }
    assert_eq!(doing[1..], [
        "judging claim clear (2 of 2)",
        "judging claim clear (2 of 2), building `b`, solid 2 of 3",
        "judging claim clear (2 of 2), building `c`, solid 3 of 3",
        "judging claim clear (2 of 2), pair 1 of 2: `a` and `b`",
        "judging claim clear (2 of 2), pair 2 of 2: `b` and `c`",
    ]);
    assert_eq!((judge.progress().fraction(), judge.progress().doing()),
               (1., "judged 2 claims".to_string()));
    let said = judge.verdicts_json();
    let v = &said.arr()[1];
    assert_eq!(text(v, "verdict"), "refuted");
    assert!(text(v, "line").contains("\n  `a` and `b` overlap 2mm deep"));
    assert_eq!(v.get("stmt").unwrap().as_i64(), stated.arr()[1].get("stmt").unwrap().as_i64());
}

/// Beside a claim that two faces touch (#1895) and one about a pair, the last written first: each is
/// judged once, and the verdicts come in the order the claims are stated in.
#[test]
fn a_page_judges_it_beside_faces_that_touch() {
    use gcs_core::program::{stated_json, ClaimsJudge};
    let e = solved(&format!("{}{}claim c.far touches b.near\nclaim clear\nclaim b clear(1mm) c\n",
                            slab("b", 0., -5., 0.), slab("c", 4., 0., 6.)).replacen("", HEAD, 1));
    let stated = stated_json(&e.sketch, &[]);
    let mut judge = ClaimsJudge::new(e.sketch.clone(), e.map.clone(), vec![]);
    let mut last = -1.;
    loop {
        let p = judge.progress();
        assert!(p.fraction() >= last, "{} after {last}", p.fraction());
        last = p.fraction();
        if judge.step() { break; }
    }
    assert_eq!(judge.progress().doing(), "judged 3 claims");
    let said = judge.verdicts_json();
    assert_eq!(said.arr().len(), 3);
    for (v, c) in said.arr().iter().zip(stated.arr()) {
        assert_eq!(v.get("stmt").unwrap().as_i64(), c.get("stmt").unwrap().as_i64());
    }
    let lines: Vec<&str> = said.arr().iter().map(|v| text(v, "line")).collect();
    assert!(lines[0].contains("refuted") && lines[1].starts_with("claim clear — holds"), "{lines:?}");
    assert!(lines[2].contains("touches b.near — holds: over 60"), "{lines:?}");
}
