//! **A side of no length is no perpendicular side** (#479): `parallel` and `perpendicular` were
//! the cross and the dot of the two lines' `b − a`, which held whatever the other line once one
//! had no length.  A rectangle of four lines threaded `perpendicular`, two lengths stated and every
//! corner unseeded, starts about the origin at the size of a unit and grew its stated sides
//! first: its third side ended a point and the fourth closed across the diagonal, residual nil,
//! and that was reported solved.  The rows now read the sine and the cosine of the angle between
//! the lines' unit directions, which a shrinking side comes no nearer, and the rectangle is
//! reached.  A side held at a point still holds them (its floored unit is nil): that fails
//! (`solve::COLLAPSED`), the relations named (`Diagnosis::collapsed`).
use gcs_core::decompose::PlanSolver;
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::newton::Method;
use gcs_core::program::Elaborated;
use gcs_core::solve::{solve, SolveOpts, COLLAPSED};

use crate::common::ent;

/// `src` elaborated as it was drawn: a rectangle no row places, and in the second case held from
/// outside, is a definition the language refuses (#562, E108 and E109) — its sketch built all the
/// same, and solved here as before.
fn read(src: &str) -> Elaborated {
    let e = crate::common::linked::build(src);
    let other: Vec<_> = e.errors()
        .filter(|d| !matches!(d.code, gcs_core::program::Code::E108 | gcs_core::program::Code::E109))
        .collect();
    assert!(other.is_empty(), "{other:?}");
    e
}

/// The document as it was drawn: the four corners unseeded, the circle a bystander.
const RECT: &str = "use std\n\n\
                    c0 := circle(center: std.front.origin) hint(r: 26.8) in std.front\n\n\
                    component Rectangle(w: Length, h: Length) {\n  length(w) (l1 := line) -> \
                    perpendicular length(h) (l2 := line) -> perpendicular (l3 := line) -> \
                    perpendicular (l4 := line) -> close\n}\n\n\
                    r0 := Rectangle(w: 30, h: 26.9) in std.front\n";

/// The four sides' lengths, in order.
fn sides(e: &Elaborated) -> [f64; 4] {
    ["r0.l1", "r0.l2", "r0.l3", "r0.l4"].map(|n| e.sketch.line_length(ent(e, n).i()))
}

fn rectangle(e: &Elaborated) -> bool {
    let s = sides(e);
    [30.0, 26.9, 30.0, 26.9].iter().zip(s).all(|(w, l)| (w - l).abs() < 1e-6)
}

#[test]
fn an_unseeded_rectangle_solves_to_a_rectangle() {
    let mut e = read(RECT);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{r:?}");
    assert!(rectangle(&e), "{:?}", sides(&e));
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert!(d.collapsed.is_empty(), "{d:?}");

    let mut e = read(RECT);
    let mut ps = PlanSolver::new(&e.sketch, false);
    let r = ps.solve(&mut e.sketch, 1e-9, true, Method::DogLeg);
    assert!(r.success && rectangle(&e), "{r:?}: {:?}", sides(&e));
}

/// Held on the collapsed root itself, at its size, the solve has nowhere to go: it fails,
/// never solved, and the two perpendiculars on the third side are named.
#[test]
fn a_side_seeded_as_a_point_is_not_solved() {
    let seeded = format!("{RECT}fix((0, 0)) r0.l1.p1\nfix((30, 0)) r0.l2.p1\n\
                          fix((30, 26.9)) r0.l3.p1\nfix((30, 26.9)) r0.l4.p1\n");
    let mut e = read(&seeded);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(!r.success && r.status == COLLAPSED, "{r:?}: {:?}", sides(&e));
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert_eq!(d.collapsed.len(), 2, "{d:?}");
}

/// A line `n` from a point held at the front view's origin to `q`, seeded on it: `stated` places
/// `q`, and the rows after read `n` by its direction.
fn seeded_short(stated: &str, after: &str) -> Elaborated {
    let src = format!("unit mm\nuse std\nin std.front {{\n  p := point\n  fix((0, 0)) p\n  \
        q := point hint(at: p)\n  {stated}\n  n := line(p, q)\n}}\n{after}\n");
    let e = crate::common::linked::build(&src);
    assert!(e.errors().next().is_none(), "{:?}", e.diags);
    e
}

/// **Two points seeded in one place are a line the solve has still to stretch** (#1056): a point
/// `hint(at: p)` set off `p` by a level and a distance was refused with "no length in space"
/// (E061), read off its seed.  The rows place it, so the solve is asked, and the lines that start
/// with no direction are given one where it fails (`System::parted`).
#[test]
fn a_line_seeded_at_one_point_is_stretched_by_its_rows() {
    let set_off = "q level(right) p\n  p distance(5mm, along: up) q";
    for after in ["t := axis hint(dir: (1, 0, 0))\nt parallel n",
                  "t := axis hint(dir: (1, 0, 0))\nt parallel(sense: same) n",
                  "t := axis hint(dir: (1, 0, 0))\nt angle(30deg) n",
                  "t := axis hint(dir: (1, 0, 0))\nt perpendicular n"] {
        let mut e = seeded_short(set_off, after);
        let r = solve(&mut e.sketch, SolveOpts::default());
        assert!(r.success, "{after}: {r:?}");
        let n = e.sketch.line_length(ent(&e, "n").i());
        assert!((n - 5.0).abs() < 1e-6, "{after}: {n}");
        let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
        assert!(d.collapsed.is_empty(), "{after}: {d:?}");
    }
}

/// **A line the rows hold at one point is no direction**, sensed or not: the solve ends there
/// failed and the relation named, never "solved" at a line a millionth of a millionth long.
#[test]
fn a_line_its_rows_hold_at_one_point_is_never_solved() {
    for word in ["parallel", "parallel(sense: same)"] {
        let mut e = seeded_short("q coincident p",
                                 &format!("t := axis hint(dir: (0, 0, 1))\nt {word} n"));
        let r = solve(&mut e.sketch, SolveOpts::default());
        assert!(!r.success, "{word}: {r:?}");
    }
}

/// And one held there, both its ends `fix`ed at one place, is refused where it is written.
#[test]
fn a_line_held_at_one_point_is_refused() {
    let src = "unit mm\nuse std\nin std.front {\n  p := point\n  fix((0, 0)) p\n  q := point\n  \
        fix((0, 0)) q\n  n := line(p, q)\n}\nt := axis hint(dir: (0, 0, 1))\n\
        t parallel(sense: same) n\n";
    let e = crate::common::linked::build(src);
    assert!(e.errors().any(|d| d.message.contains("has no length in space")), "{:?}", e.diags);
}
