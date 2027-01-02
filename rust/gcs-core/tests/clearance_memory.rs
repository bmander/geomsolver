//! **What judging a drawing's clearances meshes, and how long it keeps it** (#1888): a claim the
//! solids' boxes settle meshes neither, and what the others mesh is let go once no claim to come
//! reads it, without a solid many claims name being meshed for each.  Held by counts — B-reps
//! meshed on this thread (`solid::brep_meshes`), facets held (`Caches::facets_held`) — and never by
//! a clock or the process's size.

use crate::common::linked::solved;
use gcs_core::clear::Measurement;
use gcs_core::diagnose::{diagnose, judge_solids, ClaimJudge, DiagnoseOptions, SolidVerdict};
use gcs_core::model::Sketch;
use gcs_core::report::{certified_solids_text, solid_claim_json, solid_claim_text};
use gcs_core::solid::{brep_meshes, ApproximationPolicy, REPORT_UNIT};

/// Discs 40 mm tall about one axis, each `(z, r)`: standing at `z`, of radius `r`, and each a build
/// of its own.  `round` rounds each at its top rim.
fn discs(at: &[(f64, f64)], round: bool, claims: &str) -> Sketch {
    let mut src = format!(
        "unit mm\nuse std\nuse std.solids\nuse std.rounds (round)\n\
         component Disc(z: Length, r: Length) gives (body: solid) {{\n  in std.front {{\n\
         sec := step(u: 0mm, v: z) (bottom := line) -> step(u: r) (side := line) ->\n\
         step(v: z + 40mm) (top := line) -> step(u: 0mm) (axis_ := line) -> close\n}}\n\
         body := solid(std.solids.Revolution(face(sec), about: std.z))\n{}}}\n",
        if round { "body.side round(r: 4mm) body.top\n" } else { "" });
    for (i, (z, r)) in at.iter().enumerate() {
        src += &format!("d{i} := Disc(z: {z}mm, r: {r}mm)\n");
    }
    solved(&(src + claims)).sketch
}

/// `n` discs of 30 mm on one axis, 20 mm apart.
fn stacked(n: usize) -> Vec<(f64, f64)> {
    (0..n).map(|i| (60.0 * i as f64, 30.0)).collect()
}

/// Each claim judged, and the most facets held between one and the next.
fn judged(sk: &Sketch) -> (Vec<SolidVerdict>, usize) {
    judged_by(ClaimJudge::new(sk), sk)
}

fn judged_by(mut judge: ClaimJudge, sk: &Sketch) -> (Vec<SolidVerdict>, usize) {
    let mut most = 0;
    while !judge.step(sk) {
        most = most.max(sk.caches.facets_held());
    }
    (judge.into_verdicts(), most)
}

/// The facets solid `name` is meshed in for a claim.
fn facets(sk: &Sketch, name: &str) -> usize {
    let i = sk.solid_called(name).unwrap();
    sk.clone().evaluated_solid(i, ApproximationPolicy::from_unit(REPORT_UNIT)).unwrap().boundary().len()
}

#[test]
fn a_claim_the_boxes_settle_meshes_neither_solid() {
    let sk = discs(&stacked(3), true, "claim d0.body clear(0.1mm) d1.body\nclaim d1.body clear(19.9mm) d2.body\n");
    let before = brep_meshes();
    let v = judge_solids(&sk);
    assert_eq!(brep_meshes(), before, "the boxes stand 20 mm apart, and a solid was meshed");
    assert_eq!(sk.caches.facets_held(), 0);
    for v in &v {
        assert_eq!(v.holds(), Some(true), "{}", solid_claim_text(v));
        let Some(Measurement::AtLeast(d)) = v.measurement() else { panic!("{v:?}") };
        // no more than the discs stand apart, less what a reading of them is trusted to
        assert!(*d < 20.0 && *d > 19.99, "{d}");
        // said as the bound it is, and never as a distance measured
        let said = solid_claim_text(v);
        assert!(said.contains(" — holds, at least 19.99") && said.contains(" apart by their boxes")
                && !said.contains("measured"), "{said}");
        let json = solid_claim_json(v).dump(None);
        assert!(json.contains("\"atLeast\"") && json.contains("\"measured\":null")
                && json.contains("\"nearest\":null"), "{json}");
    }
}

/// A claim the boxes settle is certified as a measured one is, and what is said beneath the claims
/// says what its bound is nearer than.
#[test]
fn a_claim_the_boxes_settle_is_certified() {
    let said = |gap: &str| {
        let mut sk = discs(&stacked(2), false, &format!("claim d0.body clear({gap}) d1.body\n"));
        let d = diagnose(&mut sk, DiagnoseOptions { certify: true, ..DiagnoseOptions::default() });
        let v = &d.solid_claims[0];
        let by = v.certified().expect("asked").unwrap_or_else(|why| panic!("{why}"));
        assert!(v.measured().unwrap() - by <= 20.0);
        (v.measurement().unwrap().at_least().is_some(), certified_solids_text(&d.solid_claims).unwrap())
    };
    let (boxed, text) = said("1mm");
    assert!(boxed && text.contains("or than their boxes are said to stand apart"), "{text}");
    let (boxed, text) = said("19.999mm");
    assert!(!boxed && !text.contains("boxes"), "{text}");
}

/// Boxes only ever say that a claim holds: where they meet or are too near, the pair is measured
/// and what is measured is said.
#[test]
fn a_claim_the_boxes_do_not_settle_is_measured() {
    let measured = |rest: &str| {
        let sk = discs(&stacked(2), false, rest);
        let before = brep_meshes();
        let v = judge_solids(&sk).remove(0);
        assert!(brep_meshes() > before, "{rest} was read off the boxes");
        let Some(Measurement::Bounded(i)) = v.measurement().cloned() else { panic!("{v:?}") };
        assert!(i.lower() <= 20.0 && 20.0 <= i.upper(), "{i:?}");
        v
    };
    // as far as they stand, which the boxes tell only to what the build may be off
    assert_eq!(measured("claim d0.body clear(20mm) d1.body\n").holds(), Some(true));
    assert_eq!(measured("claim d0.body clear(25mm) d1.body\n").holds(), Some(false));
    // a sweep says where the two come nearest, so each of its poses is measured
    let swept = "use std.motion (turns)\nparam t: Angle over (0deg, 90deg)\n\
                 swing := frame\nswing turns(1) std.z\nfix(value == t) swing\n\
                 e := d1.body at swing\nclaim every t: d0.body clear(1mm) e\n";
    let v = measured(swept);
    assert_eq!(v.holds(), Some(true));
    assert!(v.poses().iter().all(|p| p.evaluation().unwrap().measurement().interval().is_some()));
}

#[test]
fn what_is_held_is_the_pairs_in_hand_and_not_every_solid() {
    // twenty apart and twenty-five asked: each is measured
    let chain = |n: usize| (1..n).map(|i| format!("claim d{}.body clear(25mm) d{i}.body\n", i - 1))
        .collect::<String>();
    let held = |n: usize| {
        let sk = discs(&stacked(n), false, &chain(n));
        let one = facets(&sk, "d0.body");
        let before = brep_meshes();
        let (v, most) = judged(&sk);
        assert_eq!(v.len(), n - 1);
        assert!(v.iter().all(|v| v.holds() == Some(false)));
        assert_eq!(brep_meshes() - before, n, "each disc is meshed once");
        assert_eq!(sk.caches.facets_held(), 0, "facets are held with every claim judged");
        (one, most)
    };
    // between two claims: the disc both read
    for n in [4, 12] {
        let (one, most) = held(n);
        assert!(one > 0 && most <= one, "{n} discs hold {most} facets, {one} each");
    }
}

/// Copies of one binding are one mesh placed, kept for as long as a copy is to come.
#[test]
fn a_solid_placed_for_its_copies_is_meshed_once_and_its_copies_let_go() {
    let n = 5;
    let mut src = String::from("unit mm\nuse std\nuse std.solids\ncomponent Disc(r: Length) gives (body: solid) {\n  in std.front {\n\
        sec := step(u: 0mm, v: 0mm) (bottom := line) -> step(u: r) (side := line) ->\n\
        step(v: 40mm) (top := line) -> step(u: 0mm) (axis_ := line) -> close\n}\n\
        body := solid(std.solids.Revolution(face(sec), about: std.z))\n}\n");
    for i in 0..n {
        src += &format!("in (f{i} := frame) {{ d{i} := Disc(r: 30mm) }}\nfix(dir == (1, 0, 0)) f{i}.u\n\
                         fix(dir == (0, 1, 0)) f{i}.v\nfix(origin == (0, 0, {})) f{i}\n", 60 * i);
    }
    for i in 1..n { src += &format!("claim d{}.body clear(25mm) d{i}.body\n", i - 1); }
    let sk = solved(&src).sketch;
    let one = facets(&sk, "d0.body");
    let before = brep_meshes();
    let (v, most) = judged(&sk);
    assert!(v.iter().all(|v| v.holds() == Some(false)), "{v:?}");
    assert_eq!(brep_meshes() - before, 1);
    assert!(most <= 2 * one, "{most} facets held: the copy two claims read, and the disc it is of, are {one} each");
    assert_eq!(sk.caches.facets_held(), 0);
}

#[test]
fn a_solid_many_claims_name_is_meshed_once() {
    // discs of radii apart, so each is a mesh of its own, all claimed of the first
    let n = 8;
    let at: Vec<_> = (0..n).map(|i| (60.0 * i as f64, 30.0 - i as f64)).collect();
    let claims: String = (1..n).map(|i| format!("claim d0.body clear({}mm) d{i}.body\n", 60 * i)).collect();
    let sk = discs(&at, false, &claims);
    let one = facets(&sk, "d0.body");
    let before = brep_meshes();
    let (v, most) = judged(&sk);
    assert!(v.iter().all(|v| v.holds() == Some(false)));
    assert_eq!(brep_meshes() - before, n, "each disc is meshed once");
    assert!(most <= one, "{most} facets are held between claims that share a disc of {one}");
}

/// A drawing whose claims come back to every solid in the end is held to a bound, the soonest read
/// kept, and what an earlier reader had evaluated is that reader's.
#[test]
fn what_waits_for_a_later_claim_is_bounded() {
    let n = 6;
    let pairs = [(0, 1), (2, 3), (4, 5)];
    let claims: String = pairs.iter().chain(pairs.iter().rev())
        .map(|(a, b)| format!("claim d{a}.body clear(25mm) d{b}.body\n")).collect();
    let sk = discs(&stacked(n), false, &claims);
    let one = facets(&sk, "d0.body");
    let before = brep_meshes();
    let (v, most) = judged_by(ClaimJudge::new(&sk).keeping(2 * one), &sk);
    assert!(v.iter().all(|v| v.holds() == Some(false)));
    // the next claim's two, and two that wait: the middle pair, and the first meshed once more
    assert_eq!(most, 4 * one);
    assert_eq!(brep_meshes() - before, n + 2);
    assert_eq!(sk.caches.facets_held(), 0);
    // held before the judging, held after it
    let i = sk.solid_called("d0.body").unwrap();
    let held = sk.evaluated_solid(i, ApproximationPolicy::from_unit(REPORT_UNIT)).unwrap();
    judge_solids(&sk);
    let again = sk.evaluated_solid(i, ApproximationPolicy::from_unit(REPORT_UNIT)).unwrap();
    assert!(std::rc::Rc::ptr_eq(&held, &again));
}

/// **A facet is held once** (#1907): the piece of the boundary it is reads its own corners, and
/// every piece of a face that face's one path.
#[test]
fn a_facets_corners_and_its_faces_path_are_held_once() {
    use std::sync::Arc;
    let once = |pieces: &[gcs_core::csg::Piece], what: &str| {
        // (a corner list is the facet's and the piece's; one read by the piece alone is a copy)
        let copied = pieces.iter().filter(|p| Arc::strong_count(&p.pts) < 2).count();
        assert_eq!(copied, 0, "{what}: {copied} of {} pieces hold corners of their own", pieces.len());
        let held: std::collections::BTreeSet<*const u8> = pieces.iter().map(|p| p.path.as_ptr()).collect();
        let paths: std::collections::BTreeSet<&str> = pieces.iter().map(|p| &*p.path).collect();
        assert_eq!(held.len(), paths.len(), "{what}: a path is held more than once");
    };
    let sk = discs(&stacked(2), true, "");
    for name in ["d0.body", "d1.body"] {
        let s = sk.evaluated_solid(sk.solid_called(name).unwrap(), ApproximationPolicy::from_unit(REPORT_UNIT)).unwrap();
        assert!(s.boundary().len() > 1000 && s.boundary().iter().any(|p| p.path.starts_with("d")));
        once(s.boundary(), name);
    }
}
