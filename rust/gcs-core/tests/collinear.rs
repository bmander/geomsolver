//! **Two lines on one line** (#904 B5, Solvent 0.311): `a coincident b` between two drawn lines
//! holds both ends of `b` on the endless line through `a` — two rows, whichever way each runs and
//! however long it is, and `claim`ed as any relation is.  Lines joined at an end state the far
//! end's alone, and lines of two views are held in space.
use gcs_core::constraints::CKind;
use gcs_core::decompose::PlanSolver;
use gcs_core::diagnose::{diagnose, DiagnoseOptions, State};
use gcs_core::newton::Method;
use gcs_core::solve::{solve, SolveOpts};

use crate::common::{dof, ent, freedoms, kinds, read, read_solved, refused};

/// Line `a` held from (0, 0) to (30, 40), and `b` drawn between the seeds given.
fn two(p: &str, q: &str, stated: &str) -> String {
    format!("unit mm\nuse std\nin std.front {{\n  a := line(hint((0, 0)), hint((30, 40)))\n  \
             fix((0, 0)) a.p1\n  fix((30, 40)) a.p2\n  b := line(hint({p}), hint({q}))\n  \
             {stated}\n}}\n")
}

/// Both ends come onto the line, past its ends or between them and running either way, and two of
/// `b`'s four freedoms are left; written the other way round, the same.
#[test]
fn both_ends_come_onto_the_endless_line() {
    for (p, q) in [("(50, 60)", "(80, 110)"), ("(20, 20)", "(5, 9)"), ("(-9, -20)", "(70, 80)")] {
        for stated in ["a coincident b", "b coincident a"] {
            let src = two(p, q, stated);
            let (e, mut sk) = read_solved(&src);
            assert_eq!(kinds(&e).iter().filter(|k| **k == CKind::LineOnLine).count(), 1);
            for end in ["b.p1", "b.p2"] {
                let (x, y) = sk.point_xy(ent(&e, end).i());
                assert!((0.8 * x - 0.6 * y).abs() < 1e-8, "{p} {q} {stated}: {end} at {x}, {y}");
            }
            assert_eq!(dof(&mut sk), 2, "{p} {q} {stated}");
            // and the constructive path, which reads it as two points on a line
            let mut sk = read(&src).sketch;
            let r = PlanSolver::new(&sk, false).solve(&mut sk, 1e-9, true, Method::DogLeg);
            assert!(r.success, "{r:?}");
            assert_eq!(freedoms(&sk).0, 2);
        }
    }
}

/// **A joint is on both lines already**: two lines that share an end are on one line when the far
/// end of the second is, one row, and nothing is said twice — whichever ends meet.
#[test]
fn joined_lines_state_the_far_end() {
    for b in ["line(q, r)", "line(r, q)", "line(p, r)", "line(r, p)"] {
        let src = format!("unit mm\nuse std\nin std.front {{\n  p := point\n  fix((0, 0)) p\n  \
                           q := point\n  fix((10, 0)) q\n  r := point hint((20, 3))\n  \
                           a := line(p, q)\n  b := {b}\n  a coincident b\n}}\n");
        let (e, mut sk) = read_solved(&src);
        assert!(kinds(&e).contains(&CKind::PointOnLine), "{b}: {:?}", kinds(&e));
        assert!(sk.point_xy(ent(&e, "r").i()).1.abs() < 1e-9, "{b}");
        let d = diagnose(&mut sk, DiagnoseOptions::default());
        assert_eq!((d.dof, d.status), (1, State::Under), "{b}");
        assert!(d.implied.is_empty() && d.geometric_dependency == 0, "{b}: {d:?}");
    }
}

/// Claimed, it is judged and moves nothing.
#[test]
fn a_claim_of_it_is_judged() {
    for (to, holds) in [("(60, 80)", true), ("(60, 81)", false)] {
        let src = two("(45, 60)", to, &format!("fix((45, 60)) b.p1\n  fix({to}) b.p2\n  \
                                                claim a coincident b"));
        let (_, mut sk) = read_solved(&src);
        let c = sk.constraints.iter().find(|c| c.claim).unwrap().id;
        let d = diagnose(&mut sk, DiagnoseOptions::default());
        assert_eq!(d.claims_theorem.contains(&c), holds, "{to}");
        assert_eq!(d.claims_violated.contains(&c), !holds, "{to}");
    }
}

/// Lines of two views are on one line in space, which can only be the one the planes meet in.
#[test]
fn lines_of_two_views_meet_in_space() {
    let src = "unit mm\nuse std\n\
               in std.front {\n  a := line(hint((2, 1)), hint((3, 20)))\n}\n\
               in std.side {\n  b := line(hint((4, 30)), hint((3, 45)))\n}\n\
               a coincident b\n";
    let mut e = read(src);
    assert!(kinds(&e).contains(&CKind::LineOnLine3), "{:?}", kinds(&e));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{r:?}");
    for end in ["a.p1", "a.p2", "b.p1", "b.p2"] {
        let [x, y, _] = e.sketch.world_point(ent(&e, end).i());
        assert!(x.abs().max(y.abs()) < 1e-7, "{end} stands {x}, {y} off the planes' line");
    }
    assert_eq!(dof(&mut e.sketch), 4);
}

/// It owns no place along the line and takes no word of which way.
#[test]
fn a_key_it_has_no_slot_for_is_refused() {
    refused(&two("(50, 60)", "(80, 110)", "a coincident(t == 0.5) b"), "E040", "`t`", "t");
    refused(&two("(50, 60)", "(80, 110)", "a coincident(side: left) b"), "E040", "`side`", "side");
}
