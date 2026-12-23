//! What a build that evaluates no solids says of one.
use crate::common::linked::linked_with;
use crate::common::text::solved;
use gcs_core::brep::{export, sweep::Say};
use gcs_core::diagnose::{diagnose, judge_solids, DiagnoseOptions, SolidOutcome};
use gcs_core::program::solid_diagnostics;
use gcs_core::solid::UNEVALUATED;
use gcs_core::solve::{solve, SolveOpts};

/// Two blocks 5 mm apart, the second stated clear of the first by 2 mm.
const BLOCKS: &str = "unit mm\nuse std\nuse std.solids\n\
    in std.top {\n\
    \x20 a := point\n  fix((0, 0)) a\n  ca := circle(center: a) hint(r: 9)\n  radius(10) ca\n\
    \x20 b := point hint((24, 1))\n  fix((25, 0)) b\n\
    \x20 cb := circle(center: b) hint(r: 9)\n  radius(10) cb\n\
    }\n\
    left := solid(std.solids.Prism(face(ca), from: 0mm, to: 10mm))\n\
    right := solid(std.solids.Prism(face(cb), from: 0mm, to: 10mm))\n\
    claim left clear(2mm) right\n";

/// How many of `said` say this build evaluates no solids.
fn refusals<S: AsRef<str>>(said: impl IntoIterator<Item = S>) -> usize {
    said.into_iter().filter(|m| m.as_ref().contains(UNEVALUATED)).count()
}

/// The drawing under the solids is solved, and its diagnosis is the drawing's.  That no solid was
/// checked is said once, however many there are.
#[test]
fn a_drawing_of_solids_solves_and_its_solids_are_said_unchecked_once() {
    let mut e = solved(BLOCKS);
    assert_eq!(e.sketch.solids.len(), 2);
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert_eq!(d.dof, 0);
    assert_eq!(refusals(&d.warnings), 1, "{:?}", d.warnings);
}

/// Each solid asked for is refused with the reason, not found empty, and none is exported.
#[test]
fn a_solid_asked_for_is_refused_by_name() {
    let e = solved(BLOCKS);
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    for i in 0..e.sketch.solids.len() {
        assert_eq!(gcs_core::solid::validate(&e.sketch, i), Err(UNEVALUATED.to_string()));
        assert_eq!(gcs_core::solid::unkept(&e.sketch, i).err().as_deref(), Some(UNEVALUATED));
        let written = export::exact(&e.sketch, i, None, None, &say).map(|_| ());
        assert_eq!(written.map_err(|r| r.message), Err(UNEVALUATED.to_string()));
    }
}

/// A claim about solids is neither held nor refuted: nothing measured it.
#[test]
fn a_claim_about_solids_is_undecided() {
    let e = solved(BLOCKS);
    let verdicts = judge_solids(&e.sketch);
    assert_eq!(verdicts.len(), 1);
    assert_eq!(verdicts[0].outcome(), SolidOutcome::Indeterminate);
    assert_eq!(verdicts[0].holds(), None);
    let why: Vec<&str> = verdicts[0].failures()
        .filter_map(|p| p.evaluation().err()).collect();
    assert_eq!(refusals(why), 1);
}

/// A document that imports a body from a STEP file is refused at its `use`, and not read as a
/// drawing with nothing in it.
#[test]
fn a_step_file_is_refused_at_its_use() {
    let step = include_str!("../../../examples/given/drilled_block.step");
    let src = "unit mm\nuse std\nuse drilled_block\nblock := solid(drilled_block)\n";
    let (p, refused) =
        linked_with(src, &|name| (name == "drilled_block").then(|| step.to_string()));
    assert!(refused.is_empty(), "{refused:?}");
    let e = gcs_core::program::elaborate(&p);
    let said: Vec<&str> = e.errors().map(|d| d.message.as_str()).collect();
    assert_eq!((said.len(), refusals(&said)), (1, 1), "{said:?}");
    let at = e.errors().next().unwrap();
    assert_eq!((at.code.as_str(), at.span.slice(p.text())), ("E072", "use drilled_block"));
}

/// A round is made over the faces that meet, which no one reads here: its statement is not built
/// like the solids under it, and the one note says so for them all.
#[test]
fn a_round_is_not_built_and_adds_nothing_to_what_is_said() {
    let words = BLOCKS.replace("use std.solids\n", "use std.solids\nuse std.rounds (round)\n");
    let src = format!("{words}left.far round(r: 1mm) left\n");
    let e = solved(&src);
    let said = solid_diagnostics(&e.sketch, &e.map, &e.program);
    assert_eq!((said.len(), refusals(said.iter().map(|d| &d.message))), (1, 1), "{said:?}");
}

/// A block made where a face lies along a direction cannot be decided, and its refusal says why.
#[test]
fn a_face_read_along_a_direction_is_refused_with_the_reason() {
    let src = format!("{BLOCKS}repeat f in left {{ when f parallel std.z {{ p := point }} }}\n");
    let e = crate::common::linked::build(&src);
    let said: Vec<&str> = e.errors().map(|d| d.message.as_str()).collect();
    assert_eq!((said.len(), refusals(&said)), (1, 1), "{said:?}");
}

/// The library's cases where an equation of the drawing reads a solid's own boundary, so this build
/// refuses the document.
const DRIVEN_BY_A_SOLID: &[&str] = &["box_barge", "sized_plate", "drilled_plate", "sized_plank"];

/// **The library is solved as the whole engine solves it**: each case draws the entities, leaves
/// the freedoms and gets the diagnosis `examples_sv` holds it to.  A case driven by a solid's
/// boundary is refused instead, each of its errors saying why, and which cases those are is listed.
#[test]
fn every_case_solves_as_it_does_or_is_refused_by_name() {
    let mut driven = Vec::new();
    for &(key, shape, dof, status) in crate::examples_sv::DOCS {
        let (prog, errs, linked) =
            gcs_core::library::parse_linked(gcs_core::examples::source(key).unwrap());
        assert!(errs.is_empty() && linked.is_empty(), "{key}: {errs:?} {linked:?}");
        let mut e = gcs_core::program::elaborate(&prog);
        if !e.ok() {
            let said: Vec<&str> = e.errors().map(|d| d.message.as_str()).collect();
            assert_eq!(refusals(&said), said.len(), "{key}: {said:?}");
            driven.push(key);
            continue;
        }
        let sk = &e.sketch;
        assert_eq!((sk.points.len(), sk.lines.len(), sk.circles.len(), sk.arcs.len()), shape,
                   "{key}");
        let _ = solve(&mut e.sketch, SolveOpts::default());
        let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
        assert_eq!((d.dof, d.status), (dof, status), "{key}");
        let once = usize::from(!e.sketch.solids.is_empty());
        assert_eq!(refusals(&d.warnings), once, "{key}: {:?}", d.warnings);
        let said = solid_diagnostics(&e.sketch, &e.map, &prog);
        assert_eq!(refusals(said.iter().map(|d| &d.message)), once, "{key}: {said:?}");
        assert!(said.iter().all(|d| d.code.as_str() != "E080"), "{key}: {said:?}");
    }
    assert_eq!(driven, DRIVEN_BY_A_SOLID);
}
