//! **A tangency at a cusp is no tangency** (#70): where a curve stops, `C′ = 0`, every line through
//! the point reads as tangent, so a contact that comes to rest there says nothing of the line.  The
//! solve either finds the regular contact or fails saying the tangency stands at a cusp, and the
//! diagnosis names it.
use gcs_core::decompose::PlanSolver;
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::newton::Method;
use gcs_core::solve::{solve, SolveOpts, SolveResult, COLLAPSED};

use crate::common::{ent, read};

/// The involute of the circle of radius 10 about `o`, its cusp at `(10, 0)`, and a line from
/// `(20, 1)` tangent to it, seeded toward `b` and at the roll `t`.
fn involute(b: (f64, f64), t: f64) -> String {
    format!("use std\ncomponent Inv(o: point, u: Angle) gives (p: point) {{\n  \
             p := point(x: o.x + 10mm * (cos(u) + (u / 1rad) * sin(u)),\n             \
             y: o.y + 10mm * (sin(u) - (u / 1rad) * cos(u)))\n}}\n\
             in std.front {{\n  o := point\n  fix((0, 0)) o\n  a := point\n  fix((20, 1)) a\n  \
             b := point hint(({}, {}))\n  l := line(a, b)\n  a distance(30) b\n}}\n\
             k := trace(Inv(o).p over u in (-60deg, 60deg))\nk tangent l hint(t: {t})\n", b.0, b.1)
}

/// A solve reported solved stands at the regular contact, off the cusp and the line square to the
/// string there; one that is not says why.
fn regular_or_said(sk: &gcs_core::model::Sketch, r: &SolveResult, l: usize) -> bool {
    if !r.success {
        assert_eq!(r.status, COLLAPSED, "{}", r.message);
        assert!(r.message.contains("cusp"), "{}", r.message);
        return false;
    }
    let c = sk.constraints.iter().find(|c| !c.aux_params().is_empty()).unwrap();
    let t = sk.params[c.aux_params()[0] as usize].value;
    let ln = &sk.lines[l];
    let (a, b) = (sk.point_xy(ln.p1 as usize), sk.point_xy(ln.p2 as usize));
    // an involute's tangent at the roll `t` runs at the angle `t` itself
    let (dx, dy) = ((b.0 - a.0) / 30.0, (b.1 - a.1) / 30.0);
    let (s, c) = t.to_radians().sin_cos();
    assert!(t.abs() > 1e-2 && (dx * s - dy * c).abs() < 1e-6, "roll {t}: ({dx}, {dy})");
    true
}

/// Seeded beside the cusp, either side of it, the solve came to rest on it and said it was solved.
#[test]
fn a_tangency_seeded_beside_a_cusp_never_reports_it() {
    let mut found = 0;
    for (b, t) in [((-9.0, 0.0), 3.0), ((-9.0, 0.0), 0.5), ((-9.0, -1.0), -3.0),
                   ((-9.0, -3.0), 20.0), ((-9.0, -3.0), 0.0)] {
        let e = read(&involute(b, t));
        let l = ent(&e, "l").i();
        let mut sk = e.sketch.clone();
        let r = solve(&mut sk, SolveOpts::default());
        found += usize::from(regular_or_said(&sk, &r, l));
        let named = diagnose(&mut sk, DiagnoseOptions::default()).collapsed;
        assert_eq!(named.is_empty(), r.success, "{named:?}: {}", r.message);
        let mut sk = e.sketch.clone();
        let r = PlanSolver::new(&sk, false).solve(&mut sk, 1e-9, true, Method::DogLeg);
        assert!(!r.success || gcs_core::solve::collapsed(&sk).is_empty(), "{r:?}");
    }
    assert!(found > 0, "the regular contact is found from some of them");
}

/// Pinned to the cusp, there is nothing else to find: refused, and the tangency named.
#[test]
fn a_tangency_pinned_at_a_cusp_is_refused() {
    let mut e = read(&involute((-9.0, -1.0), 0.0).replace("tangent l hint(t: 0)", "tangent(t == 0) l"));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(!regular_or_said(&e.sketch, &r, ent(&e, "l").i()));
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).collapsed.len(), 1);
}

/// A spline whose first two control points are one stops at its start; a line tangent there is
/// refused, and one tangent along it is solved as ever.
#[test]
fn a_splines_stopped_end_is_a_cusp() {
    let at = |t: &str| format!(
        "use std\nin std.front {{\n  c0 := point\n  c1 := point\n  c2 := point\n  c3 := point\n  \
         fix((0, 0)) c0\n  fix((0, 0)) c1\n  fix((10, 8)) c2\n  fix((20, 0)) c3\n  \
         s := spline(c0, c1, c2, c3)\n  a := point hint((-5, 1))\n  b := point hint((25, 2))\n  \
         l := line(a, b)\n  a distance(30) b\n  s tangent{t} l\n}}\n");
    let mut e = read(&at("(t == 0)"));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert_eq!((r.success, r.status), (false, COLLAPSED), "{}", r.message);
    let mut e = read(&at("(t == 0.5)"));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
}
