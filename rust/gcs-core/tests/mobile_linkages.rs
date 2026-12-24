//! **Linkages that move though their count says they are rigid** (#67).  The dimensions of one
//! are dependent wherever it stands, as a surplus is, but by the numbers they have: change one and
//! the linkage locks, where a surplus changed is a conflict.  The diagnosis tells the two apart by
//! asking the drawing (`diagnose::mobile`): the first are `moving`, and only the second `over`.
use gcs_core::diagnose::{diagnose, DiagnoseOptions, Diagnosis, State};
use gcs_core::examples;
use gcs_core::model::Sketch;
use gcs_core::solve::{solve, SolveOpts};
use gcs_core::system::System;

use crate::common::{ent, read};

fn diagnosed(sk: &mut Sketch) -> Diagnosis {
    let r = solve(sk, SolveOpts::default());
    assert!(r.success, "{r:?}");
    diagnose(sk, DiagnoseOptions::default())
}

/// The library's three cranks and a coupler: one freedom, `under` and not `over`, and the nine
/// numbers of the moving loops named as what it moves by.
#[test]
fn three_equal_cranks_move_by_their_numbers() {
    let mut sk = examples::example("coupling_rods").expect("a registered case");
    let d = diagnosed(&mut sk);
    assert_eq!((d.dof, d.status), (1, State::Under), "{d:?}");
    assert!(d.over.is_empty() && d.shaky == 0, "{d:?}");
    assert_eq!(d.moving.len(), 9, "three cranks and the two triangles' sides: {d:?}");
}

/// **Change one and it locks**: each crank and each side of the coupler, longer or shorter, is a
/// drawing that still solves, with no freedom left and nothing surplus.
#[test]
fn a_number_it_moves_by_changed_locks_it() {
    let src = examples::source("coupling_rods").unwrap();
    for (from, to) in [
        ("length(crank) c2", "length(crank - 2mm) c2"),
        ("length(crank) c0", "length(crank + 1mm) c0"),
        ("b0 distance(wheelbase) b1", "b0 distance(wheelbase + 1mm) b1"),
    ] {
        assert!(src.contains(from), "{from}");
        let mut e = read(&src.replace(from, to));
        let d = diagnosed(&mut e.sketch);
        assert_eq!((d.dof, d.status), (0, State::Well), "{to}: {d:?}");
        assert!(d.moving.is_empty() && d.over.is_empty(), "{to}: {d:?}");
    }
}

/// The coupler goes a finite way round, every pose solved: its first pin dragged round its crank's
/// circle, the other two following it without the coupler turning.
#[test]
fn dragged_it_goes_round() {
    let src = examples::source("coupling_rods").unwrap();
    let mut e = read(src);
    assert!(solve(&mut e.sketch, SolveOpts::default()).success);
    let [b0, b1, b2] = ["b0", "b1", "b2"].map(|n| ent(&e, n).i());
    let (x, y) = e.sketch.point_xy(b0);
    let from = y.atan2(x);
    let mut drag = gcs_core::decompose::PlanDrag::new(&e.sketch, b0, x, y, None, 0.05);
    for k in 1..=30 {
        let th = from + 2.0 * k as f64 * std::f64::consts::PI / 180.0;
        let at = (32.0 * th.cos(), 32.0 * th.sin());
        drag.move_to(&mut e.sketch, None, at.0, at.1);
        let mut sys = System::new(&e.sketch);
        let z = sys.z0(&e.sketch);
        assert!(sys.max_relative_residual(&z) <= 1e-6, "frame {k}");
        let p = e.sketch.point_xy(b0);
        assert!((p.0 - at.0).hypot(p.1 - at.1) < 1e-4, "frame {k}: {p:?} against {at:?}");
        for (q, d) in [(b1, (40.0, 0.0)), (b2, (15.05, -(30.0f64 * 30.0 - 15.05 * 15.05).sqrt()))] {
            let q = e.sketch.point_xy(q);
            assert!((q.0 - p.0 - d.0).hypot(q.1 - p.1 - d.1) < 1e-4, "frame {k}: {q:?}");
        }
    }
    drag.end();
}

/// The controls.  Two collinear bars holding a point flex to first order and move nowhere: no
/// freedom, `shaky`, and nothing it moves by.  A brace too many is a surplus, `over`: its number
/// changed is a conflict.
#[test]
fn a_flex_and_a_surplus_are_neither() {
    let mut e = read("unit mm\nuse std\nin std.front {\n  a := point\n  b := point hint((20, 0))\n  \
                      m := point hint((10, 0))\n  fix((0mm, 0mm)) a\n  fix((20mm, 0mm)) b\n  \
                      a distance(10mm) m\n  b distance(10mm) m\n}\n");
    let d = diagnosed(&mut e.sketch);
    assert_eq!((d.dof, d.shaky), (0, 1), "{d:?}");
    assert!(d.moving.is_empty() && d.over.is_empty(), "{d:?}");

    let mut sk = examples::example("truss_redundant").unwrap();
    let d = diagnosed(&mut sk);
    assert!(d.moving.is_empty() && d.status == State::Over, "{d:?}");
}
