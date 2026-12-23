//! **A line of no length holds no point and mirrors no pair** (#495): `p coincident l` was the
//! cross `(b − a) × (p − a)`, and `symmetric` the cross and the dot of the line's `b − a` with
//! the pair's midpoint and join, which all held for every point once the line's ends met, and
//! whose gradients shrank with the line.  A solve then came to its root by shrinking the line
//! rather than by carrying it onto its points, and was reported solved.  Both read the line's
//! unit direction now, so a shrinking line is no nearer a root; one held at a point still has no
//! direction, and a solve ending there fails (`solve::COLLAPSED`), the relations named
//! (`Diagnosis::collapsed`).
use gcs_core::constraints::CKind;
use gcs_core::decompose::PlanSolver;
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::newton::Method;
use gcs_core::program::Elaborated;
use gcs_core::rng::Rng;
use gcs_core::solve::{solve, SolveOpts, COLLAPSED};

use crate::common::{ent, read};

/// A line through two points 6 apart, and the one they are mirrored in, its ends otherwise free and
/// seeded where `{a}` and `{b}` say.
const THROUGH: &str = "p coincident l\n  q coincident l";
const MIRROR: &str = "p symmetry(l) q";

fn seeded(src: &str, a: (f64, f64), b: (f64, f64)) -> Elaborated {
    let at = |p: (f64, f64)| format!("({:.6}, {:.6})", p.0, p.1);
    read(&format!("unit mm\nuse std\nin std.front {{\n  p := point\n  q := point\n  \
                   fix((0, 0)) p\n  fix((6, 0)) q\n  l := line(hint({}), hint({}))\n  {src}\n}}\n",
                  at(a), at(b)))
}

/// From scattered starts, the line short and well off the figure, every solve carries it there: it
/// ends no shorter than it was seeded, on the axis or square across it at the middle.  Over the raw
/// `b − a` most ended with the line's ends met.
#[test]
fn a_scattered_line_reaches_its_points_and_its_mirror() {
    let mut rng = Rng::new(495);
    for (what, src) in [("through", THROUGH), ("mirror", MIRROR)] {
        for n in 0..60 {
            let a = (rng.uniform(-10.0, 20.0), rng.uniform(-10.0, 20.0));
            let b = (a.0 + rng.uniform(-2.0, 2.0), a.1 + rng.uniform(-2.0, 2.0));
            let mut e = seeded(src, a, b);
            let l = ent(&e, "l").i();
            let from = e.sketch.line_length(l);
            let r = solve(&mut e.sketch, SolveOpts::default());
            assert!(r.success, "{what} {n}: {r:?}");
            let len = e.sketch.line_length(l);
            assert!(len > 0.99 * from, "{what} {n}: {len} long, seeded {from}");
            let [p1, p2] = ["l.p1", "l.p2"].map(|n| e.sketch.point_xy(ent(&e, n).i()));
            let off = |p: (f64, f64)| if what == "through" { p.1 } else { p.0 - 3.0 };
            // to the solve's tolerance, carried to the end from the points along the line
            assert!(off(p1).abs().max(off(p2).abs()) < 1e-3, "{what} {n}: {p1:?} {p2:?}");
        }
    }
}

/// Held at a point, the line still satisfies every row, so the solve ends there and is not
/// reported solved; the relation reading its direction is named.
#[test]
fn a_line_held_at_a_point_holds_nothing() {
    for (stmt, kind) in [
        ("p coincident l", CKind::PointOnLine),
        ("p symmetry(l) q", CKind::Symmetric),
    ] {
        let src = format!("unit mm\nuse std\nin std.front {{\n  p := point\n  q := point\n  \
                           fix((0, 0)) p\n  fix((6, 0)) q\n  \
                           l := line(hint((3, 4)), hint((8, 6)))\n  fix((3, 4)) l.p1\n  \
                           l.p2 coincident l.p1\n  {stmt}\n}}\n");
        let mut e = read(&src);
        assert!(e.sketch.user_constraints().iter().any(|c| c.kind == kind), "{stmt}");
        let r = solve(&mut e.sketch, SolveOpts::default());
        assert!(!r.success && r.status == COLLAPSED, "{stmt}: {r:?}");
        let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
        assert_eq!(d.collapsed.len(), 1, "{stmt}: {d:?}");
        let mut e = read(&src);
        let mut ps = PlanSolver::new(&e.sketch, false);
        let r = ps.solve(&mut e.sketch, 1e-9, true, Method::DogLeg);
        assert!(!r.success, "{stmt}: {r:?}");
    }
}
