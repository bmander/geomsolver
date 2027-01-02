//! **A solve that did not settle is no answer, and nothing is judged on its pose** (#449).
//!
//! Two equal circles, their two external tangents, and a point stated on both: the tangents are
//! parallel, so no finite point is on both and the document has no solution.  The solve runs the
//! point off towards infinity, and a drawing ten kilometres across measures every row against
//! that extent: a contact 0.13 mm inside its 20 mm circle read as 3e-8, and a recompile at the
//! runaway's size (`System::resized`) accepted it on the iteration limit as *solved* — whereupon
//! the diagnosis judged the claim a theorem on a pose that does not hold its own premises.  A
//! recovery is now kept only where it settles (`SolveResult::settled`), the solve's outcome says
//! so (`SolveResult::outcome`), and a diagnosis told the pose is no settled answer
//! (`DiagnoseOptions::settled`) judges no claim on it.  The controls, unequal radii and equal ones
//! without the point, solve and settle where they always did.
use gcs_core::diagnose::{diagnose, DiagnoseOptions, State};
use gcs_core::program::Elaborated;
use gcs_core::solve::{solve, SolveOpts, SolveResult};

use crate::common::{at, read};

/// The belt: two runs tangent to both circles, `upper` and `lower`, with `rb` the second radius;
/// `meet` the point stated on both runs and claimed on the line of centres, seeded at that `x`.
/// The circles start a millimetre round, off the radii stated, so the runs are found with them.
pub(crate) fn belt(rb: f64, meet: Option<f64>) -> String {
    let mut src = format!(
        "unit mm\nuse std\n\
         component Run(view: plane, a: circle, b: circle, up: Scalar) gives (span: line) {{\n\
           in view {{\n\
             s := point hint((a.center.x, a.center.y + up * a.r))\n\
             e := point hint((b.center.x, b.center.y + up * b.r))\n\
             span := line(s, e)\n\
             s in a\n\
             e in b\n\
             span tangent(at: p1) a\n\
             span tangent(at: p2) b\n\
           }}\n\
         }}\n\
         in std.front {{\n\
           a := point\nb := point\nfix((0, 0)) a\nfix((120, 0)) b\n\
           ca := circle(center: a) hint(r: 1mm)\ncb := circle(center: b) hint(r: 1mm)\n\
           radius(20mm) ca\nradius({rb}mm) cb\n\
           centres := line(a, b)\n\
         }}\n\
         upper := Run(std.front, ca, cb, up: 1)\n\
         lower := Run(std.front, ca, cb, up: -1)\n"
    );
    if let Some(seed) = meet {
        src.push_str(&format!(
            "in std.front {{\n\
               x := point hint(({seed}, 0))\n\
               x in upper.span\n\
               x in lower.span\n\
               claim x in centres\n\
             }}\n",
        ));
    }
    src
}

fn solved(src: &str) -> (Elaborated, SolveResult) {
    let mut e = read(src);
    let r = solve(&mut e.sketch, SolveOpts::default());
    (e, r)
}

fn claimed(e: &Elaborated) -> u32 {
    e.sketch.constraints.iter().find(|c| c.claim).expect("the claim").id
}

#[test]
fn parallel_tangents_held_to_meet_do_not_solve_and_judge_no_claim() {
    let (mut e, r) = solved(&belt(20.0, Some(-96.0)));
    assert!(!r.settled(), "no point is on two parallel lines: {r:?}");
    assert_ne!(r.outcome(), "solved", "{r:?}");
    let d = diagnose(&mut e.sketch, DiagnoseOptions { settled: r.settled(), ..Default::default() });
    let c = claimed(&e);
    assert!(
        !d.claims_theorem.contains(&c) && !d.claims_consuming.contains(&c),
        "a claim judged on a pose that holds none of its premises: {:?}",
        d.claims_theorem
    );
    assert!(matches!(d.status, State::Unsolved | State::Conflict), "{:?}", d.status);
    assert!(
        gcs_core::diagnose::summary(&d).contains("UNSOLVED")
            || gcs_core::diagnose::summary(&d).contains("CONFLICT"),
        "{}",
        gcs_core::diagnose::summary(&d)
    );
}

/// **A recovery runs no farther for having run off already.**  `c` is `d` from `a` and `d` along `u`
/// past `b`: no length does both, and the miss falls no lower than 1.5 mm however far `c` runs out,
/// which a pose 1.65 km across read as holding.  The solve at the rows' own sizes may end four
/// times as wide as it began (`System::at_own_sizes`), after a recovery as wide as *that* began
/// (`System::recompiled`), and not as the runaway had come to.
#[test]
fn a_recovery_that_runs_off_is_not_let_run_on() {
    for hint in [-20.0, -8.0, -3.0, -1.0, 1.0, 8.0] {
        for by in [1.0, 100.0] {
            let (e, r) = solved(&format!(
                "unit mm\nuse std\nin std.front {{\na := fix((0mm, 0mm)) point\n\
                 b := fix(({}mm, {}mm)) point\nc := point hint(({}mm, {}mm))\n}}\n\
                 param d: Length hint({}mm)\na distance(d) c\nb distance(d, along: u) c\n\
                 c distance({}mm, along: v) b\n",
                3.0 * by, 4.0 * by, 2.0 * by, by, hint * by, by));
            let c = at(&e, "c");
            assert!(!r.settled(), "from {hint} at {by}: {} with c at {c:?}", r.outcome());
        }
    }
}

/// Unequal radii: the external tangents meet on the line of centres at the external centre of
/// similitude, `−r_a·|ab|/(r_b − r_a)` = −96 from `a`, and the claim is a theorem.
#[test]
fn unequal_circles_tangents_meet_where_they_did() {
    let (mut e, r) = solved(&belt(45.0, Some(-96.0)));
    assert!(r.settled() && r.outcome() == "solved", "{r:?}");
    let x = at(&e, "x");
    assert!((x[0] + 96.0).abs() < 1e-9 && x[1].abs() < 1e-9 && x[2].abs() < 1e-9, "{x:?}");
    let d = diagnose(&mut e.sketch, DiagnoseOptions { settled: r.settled(), ..Default::default() });
    assert_eq!(d.claims_theorem, vec![claimed(&e)]);
    assert_eq!(d.status, State::Well);
}

/// Equal radii without the point: the runs lie along the circles' common tangents at ±20 (the
/// front view's up is the world's z).
#[test]
fn equal_circles_belt_alone_solves_where_it_did() {
    let (e, r) = solved(&belt(20.0, None));
    assert!(r.settled(), "{r:?}");
    for (run, up) in [("upper", 1.0), ("lower", -1.0)] {
        let (s, t) = (at(&e, &format!("{run}.s")), at(&e, &format!("{run}.e")));
        assert!(s[0].abs() < 1e-9 && (s[2] - 20.0 * up).abs() < 1e-9, "{run}.s {s:?}");
        assert!((t[0] - 120.0).abs() < 1e-9 && (t[2] - 20.0 * up).abs() < 1e-9, "{run}.e {t:?}");
    }
}

/// A diagnosis told its pose is no settled answer judges no claim on it, even where the pose is
/// a solution, and a drawing whose rows all read as holding is unsolved rather than well: the
/// verdict rests on the solve, which the caller holds and the pose does not.
#[test]
fn a_pose_no_solve_settled_at_is_judged_for_nothing() {
    let (mut e, r) = solved(&belt(45.0, Some(-96.0)));
    assert!(r.settled());
    let d = diagnose(&mut e.sketch, DiagnoseOptions { settled: false, ..Default::default() });
    assert!(d.claims_theorem.is_empty() && d.claims_violated.is_empty());
    assert!(d.claims_consuming.is_empty());
    assert_eq!((d.status, d.dof), (State::Unsolved, 0));
}

/// What a solve came to, in the words every surface says it in.
#[test]
fn a_stop_on_the_iteration_limit_is_said_as_one() {
    let mut r = SolveResult::plain("dogleg", true, 1e-8, 100);
    assert_eq!(r.outcome(), "solved");
    r.status = 4;
    assert!(!r.settled());
    assert_eq!(r.outcome(), "stopped at the iteration limit");
    r.success = false;
    assert_eq!(r.outcome(), "did not solve");
}

/// **A drawing is not solved by how far it ran** (`solve::RUN_OFF`): each of these is off by a
/// length that no distance takes away, and is let run until that is nothing beside the drawing's
/// size.  Two lines along x from points a hundredth apart are held to meet; a length reaches both
/// `a` and, along x, a point a hundredth past `a` and 4 mm above it.  Both read as solved from a
/// kilometre out, at the first solve, no recovery in it.
#[test]
fn a_drawing_that_ran_off_is_not_solved() {
    let from = [(20.0, 5.0), (-14.0, 9.0), (3.0, -25.0)];
    for (x, y) in from {
        let lines = format!(
            "unit mm\nuse std\nin std.front {{\n\
             a := fix((0, 0)) point\nb := fix((0mm, 0.01mm)) point\np := point hint(({x}, {y}))\n\
             l := line(a, p)\nm := line(b, p)\nl parallel std.x\nm parallel std.x\n}}\n");
        let reach = format!(
            "unit mm\nuse std\nin std.front {{\n\
             a := fix((0, 0)) point\nb := fix((0.01mm, 4mm)) point\nc := point hint(({x}, {y}))\n}}\n\
             param d: Length hint(20mm)\n\
             a distance(d) c\nb distance(d, along: u) c\nc distance(1mm, along: v) b\n");
        for (what, src) in [("lines", lines), ("reach", reach)] {
            let (e, r) = solved(&src);
            assert!(!r.success, "{what} from ({x}, {y}): {} over {}", r.outcome(),
                    e.sketch.extent());
        }
    }
}

/// **Nor by how fast what is left of it falls** (#1798): with the first cone at 24° and less the
/// second, free, runs off until its tip stands some 200 m away and it opens 0.006°.  A tangency to
/// a cone is a rate of its angle, which falls faster than the distance, so it read as touching.
/// There is a cone that touches at 24°, 48.55° wide (`asin(25 cos² 24° / r)`), and it is found
/// from hints near it.
#[test]
fn a_cone_run_off_does_not_touch() {
    let src = include_str!("../../examples/sphere_cone_cylinder.sv");
    let leaning = |half: f64| src.replacen("half: 30deg", &format!("half: {half}deg"), 1);
    for half in [25.0, 24.0, 23.0, 20.0] {
        let (e, r) = solved(&leaning(half));
        assert!(!r.success, "{half}: {} over {}", r.outcome(), e.sketch.extent());
    }
    let near = leaning(24.0).replacen("hint(38deg)", "hint(48.5deg)", 1)
        .replacen("M := point hint((-25, 61))", "M := point hint((-17.4, 68.4))", 1);
    let (e, r) = solved(&near);
    assert!(r.settled() && e.sketch.extent() < 200.0, "{} over {}", r.outcome(),
            e.sketch.extent());
}
