//! `claim` (Solvent §9.7): a relation stated as *expected to add no rank*.
//!
//! The contract has two halves and this file holds both.  A claim never acts: the solve, the
//! status, the degrees of freedom and every diagnostic set are exactly what they would be with
//! the claim deleted — a false claim cannot bend the drawing to itself, and cannot paint the
//! sketch Over or Conflict.  And a claim is always judged: the diagnosis reads it against the
//! drawing the rest of the document made and files it as a *theorem* (holds, adds no rank),
//! *violated* (does not hold), or *consuming* (holds only by the pose — enforcing it would have
//! taken a freedom, so the claim claims too much).
//!
//! `peaucellier.sv` is the case the feature was built for, and the last section here holds the
//! diagnosis to reading its straight line as a theorem — at any numbers, since a dependency that
//! held only at the shipped ones would be a coincidence.

use gcs_core::constraints::CKind;
use gcs_core::diagnose::{diagnose, DiagnoseOptions, State};
use gcs_core::model::Sketch;

fn drawn(src: &str) -> Sketch {
    let (prog, errs) = crate::common::parse(src);
    assert!(errs.is_empty(), "does not parse: {errs:?}");
    let e = gcs_core::program::elaborate(&prog);
    assert!(
        e.ok(),
        "does not elaborate: {:?}",
        e.errors().map(|d| (d.code.as_str(), d.message.clone())).collect::<Vec<_>>()
    );
    let mut sk = e.sketch;
    let r = gcs_core::solve::solve(&mut sk, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "does not solve: {}", r.message);
    sk
}

/// §2.2's rectangle, with room after it for one claim.
const RECT: &str = "\
use std
use std.place (horizontal, vertical)

in std.front {
p0 := point
p1 := point hint((60, 0))
p2 := point hint((60, 40))
p3 := point hint((0, 40))
horizontal (bottom := line(p0, p1)) ->
vertical   (right := line(p1, p2)) ->
horizontal (top := line(p2, p3)) ->
vertical   (left := line(p3, p0)) -> close
p0 distance(60) p1
p1 distance(40) p2
fix((0, 0)) p0
}
";

#[test]
fn a_true_claim_is_a_theorem() {
    // two levelled sides are parallel — the drawing already says it, so the claim adds no rank
    let mut sk = drawn(&format!("{RECT}claim bottom parallel top\n"));
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!((d.dof, d.status), (0, State::Well), "a claim joins no count");
    let c = sk.constraints.iter().find(|c| c.claim).unwrap().id;
    assert_eq!(d.claims_theorem, vec![c]);
    assert!(d.claims_violated.is_empty() && d.claims_consuming.is_empty());
    assert!(d.over.is_empty() && d.implied.is_empty(), "a claim is its own report");
}

#[test]
fn a_false_claim_is_violated_and_moves_nothing() {
    // the bottom is horizontal by statement; claiming it vertical is simply untrue — and must
    // neither pull the rectangle out of shape nor read as a conflict
    let mut sk = drawn(&format!("{RECT}claim vertical bottom\n"));
    let (x1, y1) = sk.point_xy(1);
    assert!((x1 - 60.0).abs() < 1e-9 && y1.abs() < 1e-9, "the claim pulled the drawing");
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!((d.dof, d.status), (0, State::Well), "a false claim is not a conflict");
    let c = sk.constraints.iter().find(|c| c.claim).unwrap().id;
    assert_eq!(d.claims_violated, vec![c]);
    assert!(d.violated.is_empty() && d.conflicts.is_none());
}

#[test]
fn a_claim_the_pose_happens_to_satisfy_is_consuming() {
    // nothing holds `c` above `a` — the seed just put it there.  The claim holds at this
    // solution, but enforcing it would have taken one of the two freedoms `c` keeps, so it is
    // not a theorem and the diagnosis says which kind of not
    let mut sk = drawn(
        "\
use std
use std.place (vertical)

in std.front {
a := point
c := point hint((0, 9))
ac := line(a, c)
fix((0, 0)) a
claim vertical ac
}
",
    );
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!((d.dof, d.status), (2, State::Under), "the claim consumed no freedom in fact");
    let c = sk.constraints.iter().find(|c| c.claim).unwrap().id;
    assert_eq!(d.claims_consuming, vec![c]);
    assert!(d.claims_theorem.is_empty() && d.claims_violated.is_empty());
}

#[test]
fn a_claim_may_not_own_an_unknown() {
    let src = "\
use std

in std.front {
o := point hint((0, 0))
k := circle(center: o) hint(r: 20)
p := point hint((20, 0))
claim p in k
q := point hint((25, 8))
s := spline(o, p, q, o, p, q, o)
claim q in s
}
";
    let (prog, errs) = crate::common::parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let e = gcs_core::program::elaborate(&prog);
    // `point_on_circle` owns nothing and is a fine claim; a spline contact carries its own
    // curve parameter, which a claim may not
    let msgs: Vec<String> = e.errors().map(|d| d.message.clone()).collect();
    assert_eq!(msgs.len(), 1, "{msgs:?}");
    assert!(msgs[0].contains("a claim may add none"), "{msgs:?}");
}

#[test]
fn a_claim_travels_like_any_flag() {
    let sk = drawn(&format!("{RECT}claim bottom parallel top\n"));
    // the JSON export and back
    let json = gcs_core::io::dumps(&sk, None);
    assert!(json.contains("\"claim\""), "the flag is document state");
    let back = gcs_core::io::loads(&json).unwrap();
    assert_eq!(back.constraints.iter().filter(|c| c.claim).count(), 1);
    // the rebuild walk (deletion, copy, paste are all this walk)
    let kept = gcs_core::graft::without(&sk, &[], &[]);
    assert_eq!(kept.constraints.iter().filter(|c| c.claim).count(), 1);
    // and the lifted program prints the word back
    let mut p = gcs_core::program::to_program(&back);
    let text = gcs_core::syntax::render_flat(&mut p).unwrap().to_string();
    assert!(text.contains("claim l0 parallel l2"), "{text}");
    // a claim-free document dumps exactly as it always has
    let plain = drawn(RECT);
    assert!(!gcs_core::io::dumps(&plain, None).contains("\"claim\""));
}

#[test]
fn a_claim_does_not_weld_drag_parts() {
    // two separate dimensioned lines, and a claim spanning them: the claim must not make them
    // one part, or dragging either would cost both
    let sk = drawn(
        "\
use std
use std.place (horizontal)

in std.front {
a := point
b := point hint((30, 0))
ab := line(a, b)
horizontal ab
a distance(30) b
fix((0, 0)) a
c := point
d := point hint((30, 20))
cd := line(c, d)
horizontal cd
c distance(30) d
fix((0, 20)) c
claim ab equal cd
}
",
    );
    let part = gcs_core::graft::Part::around(&sk, gcs_core::model::EntRef::point(1));
    // the part brings the plane its points are drawn in, and the plane its origin, as a wall
    let origins: Vec<u32> = part.sketch.frames.iter().map(|q| q.origin).collect();
    let drawn = (0..part.sketch.points.len() as u32).filter(|i| !origins.contains(i)).count();
    assert_eq!(drawn, 2, "the claim welded two figures into one part");
}

#[test]
fn a_claim_restating_a_relation_is_not_a_duplicate_of_it() {
    // `same_constraint` compares what is said, not whether it is said, so a claim matches the
    // relation it restates exactly.  Counted as a duplicate it moves that relation out of
    // `implied` and into `over` — a claim making the sketch over-constrained, which is the one
    // thing §9.7 promises cannot happen.  `altitudes` is the case, since it is the sketch whose
    // reading turns on `implied`.
    let mut plain = gcs_core::examples::altitudes();
    assert!(gcs_core::solve::solve(&mut plain, gcs_core::solve::SolveOpts::default()).success);
    let before = diagnose(&mut plain, DiagnoseOptions::default());

    let mut sk = gcs_core::examples::altitudes();
    let first = &sk.constraints[0];
    let mut c = gcs_core::constraints::Constraint::new(first.kind, first.args.clone());
    c.claim = true;
    sk.add(c);
    assert!(gcs_core::solve::solve(&mut sk, gcs_core::solve::SolveOpts::default()).success);
    let after = diagnose(&mut sk, DiagnoseOptions::default());

    assert_eq!((after.dof, after.status), (before.dof, before.status), "the claim moved the count");
    assert_eq!(after.over, before.over, "a claim painted the sketch Over");
    assert_eq!(after.implied, before.implied, "a claim moved a relation out of `implied`");
}

#[test]
fn a_claim_is_not_a_number_the_decomposition_reads() {
    // `cgraph::known_radii` takes its working set from `Sketch::hard_constraints`, which is where
    // "everything that must be satisfied" is written down once.  A claimed radius states no
    // radius, so the decomposition must not be able to tell it from an absent one.
    const CIRCLE: &str = "\
use std

in std.front {
o := point
k := circle(center: o) hint(r: 20)
fix((0, 0)) o
}
";
    let plain = drawn(CIRCLE);
    let claimed = drawn(&format!("{CIRCLE}claim radius(20) k\n"));
    let stated = drawn(&format!("{CIRCLE}radius(20) k\n"));
    assert_eq!(gcs_core::cgraph::known_radii(&claimed), gcs_core::cgraph::known_radii(&plain));
    assert_ne!(gcs_core::cgraph::known_radii(&stated), gcs_core::cgraph::known_radii(&plain));
}

#[test]
fn a_document_may_not_smuggle_a_claim_onto_an_unknown() {
    // elaboration refuses it with a span (above); a document is untrusted input and arrives by
    // another road entirely, so the flag is dropped there rather than honoured
    let sk = drawn(
        "\
use std

in std.front {
o := point
p := point hint((20, 0))
q := point hint((25, 8))
s := spline(o, p, q, o, p, q, o)
q in s
fix((0, 0)) o
}
",
    );
    let json = gcs_core::io::dumps(&sk, None)
        .replace("\"type\":\"PointOnSpline\"", "\"type\":\"PointOnSpline\",\"claim\":true");
    let back = gcs_core::io::loads(&json).unwrap();
    assert_eq!(back.constraints.iter().filter(|c| c.claim).count(), 0);
}

#[test]
fn a_claims_rows_are_the_rows_the_compiler_would_have_built() {
    // The verdict rests on rows the diagnosis assembles by hand (`System::conditioned_with`)
    // rather than on a compiled block, so the two must agree.  The check that cannot be fooled by
    // a wrong scale or a mismapped column: a claim is *consuming* exactly when stating it for
    // real would have cost the drawing a freedom, so make it real and count.
    for (src, tail) in [
        (RECT, "bottom parallel top\n"),      // a theorem: adds nothing
        (RECT, "horizontal top\n"),          // a duplicate: adds nothing either
        ("\
use std
use std.place (vertical)

in std.front {
a := point
c := point hint((0, 9))
ac := line(a, c)
fix((0, 0)) a
}
", "vertical ac\n"),                         // consuming: the pose alone satisfies it
        ("\
use std
use std.place (horizontal, vertical)

in std.front {
a := point
b := point hint((30, 0))
c := point hint((30, 40))
ab := line(a, b)
bc := line(b, c)
horizontal ab
fix((0, 0)) a
}
", "vertical bc\n"),                         // consuming as well, with a bigger base
    ] {
        let mut claimed = drawn(&format!("{src}claim {tail}"));
        let d = diagnose(&mut claimed, DiagnoseOptions::default());
        let id = claimed.constraints.iter().find(|c| c.claim).unwrap().id;
        let consuming = d.claims_consuming.contains(&id);
        assert!(consuming || d.claims_theorem.contains(&id), "neither, for `{tail}`");

        // the same statement, stated
        let mut stated = drawn(&format!("{src}{tail}"));
        let s = diagnose(&mut stated, DiagnoseOptions::default());
        let cost = d.dof - s.dof;
        assert_eq!(
            consuming,
            cost > 0,
            "`{tail}`: judged consuming={consuming}, but stating it cost {cost} DOF",
        );
    }
}

#[test]
fn a_claim_reads_as_one_wherever_it_is_read_out() {
    // the constraint list, the banner and both bindings all ask `describe` what a constraint is,
    // so the word the document spells it with is the word they get
    let sk = drawn(&format!("{RECT}claim bottom parallel top\n"));
    let c = sk.constraints.iter().find(|c| c.claim).unwrap();
    assert_eq!(gcs_core::io::describe(c), "claim L0 parallel L2");
    let plain = sk.constraints.iter().find(|c| c.kind == CKind::Distance).unwrap();
    assert!(!gcs_core::io::describe(plain).starts_with("claim "));
}

#[test]
fn a_claimed_dimension_is_drawn_as_a_reference_dimension() {
    // parentheses are the drafting convention for a dimension that is measured rather than
    // controlling, which is a claim exactly — and they go round the whole label, so a claimed
    // radius reads `(R20)` and never `R(20)`
    let src = "\
use std
use std.place (horizontal)

in std.front {
o := point
p := point hint((60, 0))
k := circle(center: o) hint(r: 20)
fix((0, 0)) o
l := horizontal line(o, p)
o distance(60) p
}
";
    let label = |sk: &Sketch, kind: CKind| -> String {
        let id = sk.constraints.iter().find(|c| c.kind == kind).unwrap().id;
        gcs_core::callout::layout(sk, 1.0)
            .into_iter()
            .find(|k| k.id == id)
            .expect("a dimension is drawn")
            .text
    };
    let stated = drawn(&format!("{src}radius(20) k\n"));
    assert_eq!(label(&stated, CKind::Radius), "R20");
    assert_eq!(label(&stated, CKind::Distance), "60");

    let claimed = drawn(&format!("{src}claim radius(20) k\n"));
    assert_eq!(label(&claimed, CKind::Radius), "(R20)", "the parentheses go round the whole label");
    assert_eq!(label(&claimed, CKind::Distance), "60", "an ordinary dimension is untouched");
}

// -- the case: the Peaucellier cell's straight line ---------------------------------------
//
// `peaucellier.sv` ends on `claim vertical rail`.  What the diagnosis must say is *theorem* —
// not `violated`, not `consuming`, and not `over` — and it must keep saying it when the rods
// change length.  (`examples_sv.rs` pins what the library advertises: dof 0, Well — the crank is
// driven by `t`, its freedom `1 DOF over t`.)

/// Solve a cell built from the document's own three lengths, and hold the diagnosis to the
/// theorem: dof 0 (the crank runs with `t`), state Well, and the claim judged a theorem.
fn straight_line_holds(arm: f64, side: f64, crank: f64, rail_x: f64) {
    let mut sk = gcs_core::examples::peaucellier(arm, side, crank);
    let r = gcs_core::solve::solve(&mut sk, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "does not solve: {}", r.message);

    // both pinned trace points sit on the rail the closed form predicts — the straight line,
    // measured off the drawing
    for g in [7, 8] {
        let (px, _) = sk.point_xy(g);
        assert!((px - rail_x).abs() < 1e-6, "point {g} at x = {px}, the rail at {rail_x}");
    }
    // and so is the drawn cell's own pen, its kite open: folded, it stands on the crank pin (#1636)
    let [b, pen] = ["cell.b", "cell.pen"].map(|n| {
        let at = (0..sk.points.len()).find(|&i| sk.point_label(i) == n);
        sk.point_xy(at.unwrap_or_else(|| panic!("no `{n}` drawn")))
    });
    assert!((pen.0 - rail_x).abs() < 1e-6, "the pen drawn at {pen:?}, the rail at {rail_x}");
    assert!((pen.0 - b.0).hypot(pen.1 - b.1) > 1.0, "the cell is folded: {pen:?} on {b:?}");

    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!((d.dof, d.status), (0, State::Well), "over={:?} violated={:?}", d.over, d.violated);
    assert_eq!(d.parameters.iter().map(|p| (p.name.as_str(), p.dof)).collect::<Vec<_>>(),
               vec![("t", Some(1))], "the crank is the freedom `t` drives");
    assert!(d.over.is_empty(), "a theorem painted as a surplus: {:?}", d.over);

    let claim = sk.constraints.iter().find(|c| c.claim).expect("the file ends on a claim");
    assert_eq!(claim.kind, CKind::Level);
    assert_eq!(d.claims_theorem, vec![claim.id], "the claim is a theorem");
    assert!(d.claims_violated.is_empty() && d.claims_consuming.is_empty());
}

#[test]
fn the_straight_line_is_implied() {
    straight_line_holds(100.0, 60.0, 40.0, 80.0);
}

/// The theorem survives every number in the file: rewrite a rod length, and the rail moves to
/// (arm² − side²) / (2 · crank) — but the claim stays implied.  A dependency that held only at
/// the shipped numbers would be a coincidence, not a theorem.
#[test]
fn the_theorem_does_not_care_what_the_rods_measure() {
    straight_line_holds(90.0, 60.0, 40.0, 56.25);
    straight_line_holds(100.0, 70.0, 40.0, 63.75);
    straight_line_holds(100.0, 60.0, 50.0, 64.0);
}

/// The same theorem, proved without a curve — `peaucellier_rail.sv`.  The rail joins the pen to
/// a grounded point, and what makes it a proof rather than an observation is the *rank* test: a
/// claim is a theorem only when stating it would cost the mechanism no freedom, so a theorem
/// here says the pen's x cannot change as the crank turns.
#[test]
fn the_rail_proves_the_line_without_tracing_it() {
    let mut sk = gcs_core::examples::example("peaucellier_rail").expect("a registered case");
    let r = gcs_core::solve::solve(&mut sk, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "does not solve: {}", r.message);

    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!((d.dof, d.status), (1, State::Under), "the crank is still free");
    assert!(d.over.is_empty(), "a claim must never paint the drawing Over: {:?}", d.over);
    let claim = sk.constraints.iter().find(|c| c.claim).expect("the file ends on a claim");
    assert_eq!(claim.kind, CKind::Level);
    assert_eq!(d.claims_theorem, vec![claim.id], "the straight line is a theorem");
}

/// And it is a test rather than a decoration: move the anchor off the line the pen actually
/// draws and the same claim comes back *refuted*.  Without this the theorem above could be
/// passing for any reason at all.
#[test]
fn the_rail_is_refuted_when_it_is_not_where_the_pen_goes() {
    let src = gcs_core::examples::source("peaucellier_rail").unwrap()
        .replace("fix((80, 0)) anchor", "fix((70, 0)) anchor");
    let (prog, errs) = crate::common::parse(&src);
    assert!(errs.is_empty(), "{errs:?}");
    let mut e = gcs_core::program::elaborate(&prog);
    assert!(e.ok());
    assert!(gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default()).success);

    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    let claim = e.sketch.constraints.iter().find(|c| c.claim).unwrap();
    assert_eq!(d.claims_violated, vec![claim.id], "a rail in the wrong place is a counterexample");
    assert!(d.claims_theorem.is_empty());
}

/// What each claim over measurements in `src` says, the document elaborated and solved.
fn judged(src: &str) -> Vec<String> {
    let (prog, errs) = crate::common::parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let mut e = gcs_core::program::elaborate(&prog);
    assert!(e.ok(), "{:?}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    e.measured_claims.iter().map(|c| {
        let j = gcs_core::program::judge_measured(&e.sketch, &e.map, c);
        gcs_core::report::measured_claim_text(e.sketch.units, &j)
    }).collect()
}

/// **A curve that is not all there has no length to claim** (#1636): a crank's pin traced over the whole
/// turn, where the crank stops at 87.6359°.  A claim of its length held of the stretch that is drawn;
/// it has no answer, and says why.  Traced over what the crank does turn through it is measured.
#[test]
fn a_curve_not_all_there_has_no_length_to_claim() {
    let src = |to: f64| format!("unit mm\nuse std\nuse std.place (horizontal, vertical)\ncomponent Pin(a: point, d: point, u: Angle) gives (c: point) {{\n  \
        b := point hint((a.x + 30mm * cos(u), a.y + 30mm * sin(u)))\n  c := point hint((37, 24))\n  \
        base := line(a, d)\n  crank := line(a, b)\n  a distance(30) b\n  base angle(u) crank\n  \
        b distance(25) c\n  c distance(24) d\n}}\n\
        in std.front {{\n  a := point\n  d := point\n  fix((0, 0)) a\n  fix((40, 0)) d\n}}\n\
        path := trace(Pin(a, d).c over u in (0, {to}))\nclaim length(path) <= 100mm\n");
    assert_eq!(judged(&src(360.0)), ["claim length(path) <= 100mm — no answer: `path` is not all there \
        to measure: singular at u = 87.6359deg: no drawing stands past it, the motion turns back"]);
    let said = judged(&src(80.0));
    assert!(said[0].starts_with("claim length(path) <= 100mm — holds: length(path) = "), "{said:?}");
}

/// **A claim over measurements is judged after the solve** (#940): `claim length(post) <= board`
/// compares where the solve put the post with the document's number, holds or refuted, saying
/// what it measured — a line's length, a distance from a point to a line, the angle of two lines,
/// a member's in each instance of a component.  A measurement compared with a plain number, or
/// of geometry that has no such measure, is refused before the solve; and the drawing is the same
/// with the claims deleted.
#[test]
fn a_claim_over_measurements_is_judged_where_the_drawing_solved() {
    let src = |claims: &str| format!("unit in\nuse std\nboard := 8'\n\
        component Post(f: group, run: Length) \
            gives (a: point, c: point, post: line, rise: line) {{\n  in f.front {{\n    a := point\n    \
        b := point hint((run, 1))\n    c := point hint((1, 30))\n    fix((0, 0)) a\n    \
        a level(v) b\n    a level(u) c\n    post := line(a, b)\n    rise := line(a, c)\n  }}\n  \
        a distance(run) b\n  a distance(30) c\n  claim length(post) <= 90in\n}}\n\
        frame := {{ front: std.front }}\nshort := Post(frame, run: 80in)\nlong := Post(frame, \
        run: 100in)\n{claims}\n");
    let judged = |claims: &str| judged(&src(claims));
    assert_eq!(judged("claim length(short.post) <= board\n\
                       claim distance(long.c, long.post) == 30in and angle(long.post, long.rise) \
                       == 90deg\nclaim 2 * length(short.post) - length(long.post) > 6ft"), [
        "claim length(post) <= 90in — holds: length(short.post) = 80 in",
        "claim length(post) <= 90in — refuted: length(long.post) = 100 in",
        "claim length(short.post) <= board — holds: length(short.post) = 80 in, board = 96 in",
        "claim distance(long.c, long.post) == 30in and angle(long.post, long.rise) == 90deg — \
         holds: distance(long.c, long.post) = 30 in, angle(long.post, long.rise) = 90 deg",
        "claim 2 * length(short.post) - length(long.post) > 6ft — refuted: length(short.post) = \
         80 in, length(long.post) = 100 in",
    ]);
    // the drawing is what it was without them
    let bare = drawn(&src(""));
    let claimed = drawn(&src("claim length(short.post) <= board"));
    assert_eq!(bare.params.iter().map(|p| p.value).collect::<Vec<_>>(),
               claimed.params.iter().map(|p| p.value).collect::<Vec<_>>());
    let refused = |claims: &str| {
        let (prog, _) = crate::common::parse(&src(claims));
        let e = gcs_core::program::elaborate(&prog);
        e.errors().map(|d| format!("{}: {}", d.code.as_str(), d.message)).collect::<Vec<_>>()
    };
    assert_eq!(refused("claim length(short.post) <= 96"), ["E103: `length(short.post) <= 96`: \
        Length cannot be compared with Scalar: `<=` needs one dimension, not two"]);
    assert_eq!(refused("claim length(short.a) <= 96in"), ["E101: `length(short.a) <= 96in`: \
        `short.a` is a point, and a length is a line's, an arc's, a circle's or a curve's"]);
    assert_eq!(refused("claim angle(short.a, short.post) <= 9deg"), ["E101: `angle(short.a, \
        short.post) <= 9deg`: `short.a` is a point, and an angle is between two lines"]);
    assert_eq!(refused("claim length(nope) <= 96in"), ["E101: `length(nope) <= 96in`: `nope` \
        names no geometry here"]);
    // a radius stays a relation: `radius(10) rim` names its operand after the call
    let (prog, errs) = crate::common::parse("use std\nin std.front {\n  o := point\n  \
        rim := circle(center: o) hint(r: 10)\n  fix((0, 0)) o\n}\nradius(10) rim\nclaim radius(10) rim\n");
    assert!(errs.is_empty(), "{errs:?}");
    let e = gcs_core::program::elaborate(&prog);
    assert!(e.ok() && e.measured_claims.is_empty(), "{:?}", e.diags);
}

/// **A fraction of a unit in a claim over measurements is one number** (#1056): `3/16"` after a
/// measurement and a `*` is three sixteenths of an inch, not the product over sixteen inches,
/// and a foot and a half inch is one length — the literal ends where the expression's reader says.
#[test]
fn a_fraction_of_a_unit_in_a_measured_claim_is_one_number() {
    let src = "unit in\nuse std\nin std.front {\n  a := point\n  b := point hint((80, 1))\n  \
        fix((0, 0)) a\n  a level(u) b\n  post := line(a, b)\n}\na distance(80) b\n\
        claim length(post) / 1\" * 3/16\" == 15\"\nclaim length(post) / 1\" * 1' 1/2\" == 1000\"\n";
    assert_eq!(judged(src), [
        "claim length(post) / 1\" * 3/16\" == 15\" — holds: length(post) = 80 in",
        "claim length(post) / 1\" * 1' 1/2\" == 1000\" — holds: length(post) = 80 in",
    ]);
}

/// A crank of 10 turned by `t`, a line 11 below its axle, and a rod on a slide: the tip's
/// distance from the line is `11 + 10 sin t`.
fn crank(claims: &str) -> String {
    format!("unit mm\nuse std\nuse std.place (horizontal, vertical)\nlow := 2mm\n\
        param t: Angle over (0deg, 360deg)\nin std.front {{\n  o := point\n  \
        tip := point hint((10, 0))\n  e := point hint((5, 0))\n  a := point\n  b := point\n  \
        fix((0, 0)) o\n  fix((-20, -11)) a\n  fix((20, -11)) b\n  ground := line(a, b)\n  \
        datum := line(o, e)\n  arm := line(o, tip)\n  length(10mm) arm\n  length(5mm) datum\n  \
        horizontal datum\n  datum angle(t) arm\n}}\n{claims}\n")
}

/// **A claim over measurements is judged over a sweep** (#74): `claim every t: { distance(tip,
/// ground) >= 2mm }` reads the drawing at each sample as it is followed, `claim` written before
/// it or not, and reports the sample it fails by most at, or where it holds the one with the
/// least room.
#[test]
fn a_swept_claim_judges_what_the_drawing_measures() {
    let said = |claims: &str| judged(&crank(claims));
    assert_eq!(said("claim distance(tip, ground) >= 2mm\n\
                     claim every t: distance(tip, ground) >= low\n\
                     claim every t in (0deg, 90deg): claim distance(tip, ground) >= low\n\
                     claim every t: distance(tip, ground) >= 0.5mm\n\
                     claim every t in (0deg, 90deg): distance(tip, ground) <= 30mm and \
                     angle(datum, arm) <= 45deg"), [
        "claim distance(tip, ground) >= 2mm — holds: distance(tip, ground) = 11 mm",
        "claim every t: distance(tip, ground) >= low — refuted at t = 270 deg, read at 206 places \
         and refined: \
         distance(tip, ground) = 1 mm, low = 2 mm",
        "claim every t: distance(tip, ground) >= low — holds, read at 78 places and refined, its least room at \
         t = 0 deg: distance(tip, ground) = 11 mm, low = 2 mm",
        "claim every t: distance(tip, ground) >= 0.5mm — holds, read at 206 places and refined, its least room \
         at t = 270 deg: distance(tip, ground) = 1 mm",
        "claim every t: distance(tip, ground) <= 30mm and angle(datum, arm) <= 45deg — refuted at t \
         = 90 deg, read at 78 places and refined: distance(tip, ground) = 21 mm, angle(datum, arm) = 90 deg",
    ]);
}

/// **The worst place is found between the samples** (#74): over (0°, 350°) no sample stands at the
/// top of the crank's turn, 21 above the line at 90°, and the nearest of 37 is 20.997 above it.
#[test]
fn a_swept_claim_finds_the_worst_place_between_its_samples() {
    let (prog, errs) = crate::common::parse(&crank(
        "claim every t in (0deg, 350deg): distance(tip, ground) <= 20.9999999mm\n\
         claim every t in (0deg, 350deg): distance(tip, ground) <= 21mm\n\
         claim every t in (0deg, 350deg): distance(tip, ground) >= 1.0000001mm"));
    assert!(errs.is_empty(), "{errs:?}");
    let mut e = gcs_core::program::elaborate(&prog);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let said: Vec<_> = e.measured_claims.iter().map(|c| {
        let j = gcs_core::program::judge_measured(&e.sketch, &e.map, c);
        (j.holds, j.swept.unwrap().at.value, j.reads[0].1.value)
    }).collect();
    let near = |k: usize, holds: bool, at: f64, reads: f64| {
        assert_eq!(said[k].0, Ok(holds), "{said:?}");
        assert!((said[k].1 - at).abs() < 1e-3 && (said[k].2 - reads).abs() < 1e-9, "{said:?}");
    };
    near(0, false, 90.0, 21.0);
    near(1, true, 90.0, 21.0);
    near(2, false, 270.0, 1.0);
}

/// **A window passes the start of a whole turn** (#74), where the drawing comes round: written on
/// past its end or from before its start.  One the drawing stands elsewhere after has no answer
/// there, and a window longer than a turn, or of a parameter that runs less, is refused.
#[test]
fn a_swept_claims_window_passes_the_start_of_a_whole_turn() {
    let said = judged(&crank(
        "claim every t in (290deg, 410deg): distance(tip, ground) <= 15mm\n\
         claim every t in (-70deg, 50deg): distance(tip, ground) <= 15mm\n\
         claim every t in (260deg, 380deg): distance(tip, ground) >= 0.5mm"));
    // 11 + 10 sin 50°, and the bottom of the turn
    assert!(said[0].contains("refuted at t = 410 deg") && said[0].contains("= 18.6604 mm"), "{said:?}");
    assert!(said[1].contains("refuted at t = 50 deg") && said[1].contains("= 18.6604 mm"), "{said:?}");
    assert!(said[2].contains("holds") && said[2].contains("at t = 270 deg: distance(tip, ground) = \
                              1 mm"), "{said:?}");
    // geared two to one, the arm stands half a turn on where the parameter ends
    let geared = |claims: &str| crank(claims).replace("angle(t)", "angle(t / 2)");
    let said = judged(&geared("claim every t in (290deg, 410deg): distance(tip, ground) <= 25mm\n\
                               claim every t in (290deg, 360deg): distance(tip, ground) <= 25mm"));
    assert!(said[0].contains("no answer") && said[0].contains("the drawing does not come round: at \
            t = 360deg it does not stand where it did at t = 0deg"), "{said:?}");
    assert!(said[1].contains("holds"), "{said:?}");
    let refused = |src: String| {
        let e = gcs_core::program::elaborate(&crate::common::parse(&src).0);
        e.errors().map(|d| format!("{}: {}", d.code.as_str(), d.message)).collect::<Vec<_>>()
    };
    let long = "claim every t in (290deg, 660deg): distance(tip, ground) <= 15mm";
    let e = refused(crank(long));
    assert!(e.len() == 1 && e[0].starts_with("E103") && e[0].contains("a turn at most"), "{e:?}");
    let e = refused(crank(&long.replace("660", "410")).replace("360deg)", "350deg)"));
    assert!(e.len() == 1 && e[0].starts_with("E103") && !e[0].contains("a turn"), "{e:?}");
}

/// Over a free variable the drawing is solved again at each sample, a formal left unbound among
/// them; and a sample the drawing is not had at leaves a claim no other sample refutes with no
/// answer.
#[test]
fn a_swept_measurement_is_solved_at_each_sample_of_an_unknown() {
    let arm = |claims: &str| format!("unit mm\nuse std\n\
        component Rod(o: point, reach: Length) gives (tip: point, far: point, reach: Length) {{\n  \
        tip := point hint((20, 5))\n  far := point\n  fix((0, 20)) far\n  \
        o distance(25mm) tip\n  far distance(reach) tip\n}}\n\
        in std.front {{\n  o := point\n  fix((0, 0)) o\n}}\n\
        rod := Rod(o, reach: hint(20mm)) in std.front\n{claims}\n");
    assert_eq!(judged(&arm("claim every rod.reach in (10mm, 40mm): distance(rod.far, rod.tip) \
                            <= 30mm\n\
                            claim every rod.reach in (10mm, 100mm): distance(rod.far, rod.tip) \
                            <= 90mm")), [
        "claim every rod.reach: distance(rod.far, rod.tip) <= 30mm — refuted at rod.reach = 40 mm, \
         read at 37 places and refined: distance(rod.far, rod.tip) = 40 mm",
        "claim every rod.reach: distance(rod.far, rod.tip) <= 90mm — no answer at rod.reach = 47.5 \
         mm, read at 37 places and refined: solve failed: max iterations reached",
    ]);
}

/// What a sweep does not judge is refused, never dropped: a relation, a drawing's declaration, a
/// comparison of values alone, and a measurement over a frame's roll, which turns no geometry.
#[test]
fn a_swept_claim_refuses_what_it_does_not_judge() {
    let refused = |claims: &str, code: &str, words: &str| {
        let (prog, errs) = crate::common::parse(&crank(claims));
        assert!(errs.is_empty(), "{errs:?}");
        let e = gcs_core::program::elaborate(&prog);
        let said: Vec<String> =
            e.errors().map(|d| format!("{}: {}", d.code.as_str(), d.message)).collect();
        assert!(said.len() == 1 && said[0].starts_with(code) && said[0].contains(words),
                "{claims}: {said:?}");
    };
    refused("claim every t: ground parallel arm", "E040", "`parallel` is neither");
    refused("claim every t: claim ground parallel arm", "E040", "`parallel` is neither");
    refused("claim every t: low >= 1mm", "E103", "stands outside a swept claim");
    refused("claim every t: distance(tip, ground) >= 2", "E103", "cannot be compared");
    refused("claim every t: distance(tip, nope) >= 2mm", "E101", "`nope` names no geometry");
    refused("spin := frame\nfix(ratio == 1, advance == 0mm) spin\n\
             claim every spin in (0deg, 90deg): distance(tip, ground) >= 2mm",
            "E040", "turns no geometry a claim measures");
    // a bound is a limit claimed, along a parameter alone
    refused("spin := frame\nfix(ratio == 1, advance == 0mm) spin\n\
             claim every spin in (0deg, 90deg): tip distance(>= 2mm) ground",
            "E040", "`distance` is neither");
}
