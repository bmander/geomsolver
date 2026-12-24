//! **Linkages that move though their count says they are rigid** (#67).  The dimensions of one
//! are dependent wherever it stands, as a surplus is, but by the numbers they have: change one and
//! the linkage locks, where a surplus changed is a conflict.  The diagnosis tells the two apart by
//! asking the drawing (`diagnose::mobile`): the first are `moving`, and only the second `over`.
//! A linkage whose rows are more than its unknowns take — Hoberman's ring, Bennett's four bars —
//! moves with every one of its dimensions `over`: any one can go, and any one changed conflicts.
use gcs_core::constraints::Arg;
use gcs_core::decompose::PlanDrag;
use gcs_core::diagnose::{diagnose, DiagnoseOptions, Diagnosis, State, NUMERIC_MAX};
use gcs_core::examples;
use gcs_core::model::Sketch;
use gcs_core::solve::{solve, SolveOpts};
use gcs_core::system::System;

use crate::common::{at_path, dir, ent, read};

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

/// The library's document `key`, solved, and what the diagnosis says of it.
fn case(key: &str) -> (gcs_core::program::Elaborated, Diagnosis) {
    let mut e = read(examples::source(key).unwrap());
    let d = diagnosed(&mut e.sketch);
    (e, d)
}

/// Every row of `sk` held to 1e-6 where it stands.
fn holds(sk: &Sketch) -> bool {
    let mut sys = System::new(sk);
    let z = sys.z0(sk);
    sys.max_relative_residual(&z) <= 1e-6
}

/// **Three cranks on one straight bar** move by their numbers at every pose, though a changed crank
/// is answered only near dead centre, where the cranks lie along the bar: beside any other pose no
/// solution holds it, and each crank was called `over` there.
#[test]
fn a_bar_on_three_cranks_moves_by_every_number_wherever_it_stands() {
    let (mut e, d) = case("double_parallelogram");
    assert_eq!((d.dof, d.status), (1, State::Under), "{d:?}");
    let end = ent(&e, "bar.p1").i();
    for deg in [25.0f64, 48.0, 75.0, 100.0, 140.0] {
        let (y, x) = deg.to_radians().sin_cos();
        let (fx, fy) = e.sketch.point_xy(end);
        let mut drag = PlanDrag::new(&e.sketch, end, fx, fy, None, 0.05);
        drag.move_to(&mut e.sketch, None, 30.0 * x, 30.0 * y);
        drag.end();
        let d = diagnosed(&mut e.sketch);
        assert_eq!(d.dof, 1, "at {deg}: {d:?}");
        assert!(d.over.is_empty(), "at {deg}: {d:?}");
        assert_eq!(d.moving.len(), 6, "at {deg}: three cranks, two bays and the pin's place: {d:?}");
    }
}

/// An outer crank longer or the middle one shorter locks it, solved from its own seeds; the other
/// way there is no such linkage.
#[test]
fn a_bar_on_three_cranks_locks_one_way_and_conflicts_the_other() {
    let src = examples::source("double_parallelogram").unwrap();
    for (from, to, locks) in [
        ("length(crank) c0", "length(crank + 0.5mm) c0", true),
        ("length(crank) c1", "length(crank - 0.5mm) c1", true),
        ("length(crank) c0", "length(crank - 0.5mm) c0", false),
        ("length(crank) c1", "length(crank + 0.5mm) c1", false),
    ] {
        assert!(src.contains(from), "{from}");
        let mut e = read(&src.replace(from, to));
        let solved = solve(&mut e.sketch, SolveOpts::default()).success;
        assert_eq!(solved, locks, "{to}");
        if locks {
            let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
            assert_eq!((d.dof, d.status), (0, State::Well), "{to}: {d:?}");
        }
    }
}

/// Every dimension `d` calls `over` is one whose change no solution answers, and none is a number
/// the drawing merely moves by.
fn every_number_over_conflicts(sk: &Sketch, d: &Diagnosis, tried: usize) {
    let numbered: Vec<u32> = d.over.iter().copied()
        .filter(|&id| !sk.constraint(id).unwrap().dimensions().is_empty())
        .collect();
    assert!(!numbered.is_empty() && d.moving.is_empty(), "{d:?}");
    for id in numbered.into_iter().step_by(tried) {
        for by in [1.01, 0.99] {
            let mut k = sk.clone();
            let c = k.constraint_mut(id).unwrap();
            let (slot, ..) = c.dimensions()[0];
            c.args[slot] = Arg::Num(c.args[slot].num() * by);
            assert!(!solve(&mut k, SolveOpts::default()).success, "{:?} by {by}", sk.constraint(id));
        }
    }
}

/// **Hoberman's ring**: eight scissors, one freedom, its hinges running out along the spokes (the
/// claims, all theorems), and three statements more than its hinges take.  Dragged by a hinge it
/// opens and closes, every hinge at the one radius and every pose solved.
#[test]
fn a_hoberman_ring_opens_along_its_spokes() {
    let (mut e, d) = case("hoberman_ring");
    assert_eq!((d.dof, d.status, d.shaky), (1, State::Over, 0), "{d:?}");
    assert_eq!((d.claims_theorem.len(), d.claims_violated.len(), d.claims_consuming.len()), (16, 0, 0));
    every_number_over_conflicts(&e.sketch, &d, 11);
    let inner: Vec<usize> = (0..8).map(|i| at_path(&e, &format!("inner[{i}]")).i()).collect();
    let radius = |sk: &Sketch, i: usize| {
        let (x, y) = sk.point_xy(inner[i]);
        x.hypot(y)
    };
    let from = radius(&e.sketch, 0);
    let mut drag = PlanDrag::new(&e.sketch, inner[0], from, 0.0, None, 0.05);
    for r in (0..=20).map(|k| from + (45.0 - from) * k as f64 / 20.0)
        .chain((0..=20).map(|k| 45.0 + 35.0 * k as f64 / 20.0)) {
        drag.move_to(&mut e.sketch, None, r, 0.0);
        assert!(holds(&e.sketch), "at {r}");
        for i in 0..8 {
            assert!((radius(&e.sketch, i) - r).abs() < 1e-3, "hinge {i} at {}, not {r}", radius(&e.sketch, i));
        }
    }
    drag.end();
}

/// **Hoberman's sphere**: three rings of sixteen, past the size read whole (`NUMERIC_MAX`), so the
/// numbers are read by parts, and still one freedom: a hinge of one ring drawn in, those of the
/// other two follow, and every pose is solved.
#[test]
fn a_hoberman_sphere_has_one_freedom() {
    let (mut e, d) = case("hoberman_sphere");
    assert!(d.n_params > NUMERIC_MAX && d.by_parts, "{} unknowns", d.n_params);
    assert_eq!((d.dof, d.status, d.shaky), (1, State::Over, 0));
    every_number_over_conflicts(&e.sketch, &d, 97);
    let hinge = |sk: &Sketch, n: &str| gcs_core::space::norm(sk.world_point(at_path(&e, n).i()));
    let end = at_path(&e, "fi[1]").i();
    let mut sk = e.sketch.clone();
    let (x, y) = sk.point_xy(end);
    let r0 = x.hypot(y);
    let mut drag = PlanDrag::new(&sk, end, x, y, None, 0.05);
    for k in 1..=8 {
        let r = r0 - k as f64;
        drag.move_to(&mut sk, None, x * r / r0, y * r / r0);
        assert!(holds(&sk), "at {r}");
        for n in ["fi[1]", "fi[6]", "ti[3]", "si[14]"] {
            assert!((hinge(&sk, n) - r).abs() < 1e-3, "{n} at {}, not {r}", hinge(&sk, n));
        }
    }
    drag.end();
    e.sketch = sk;
}

/// The angle at hinge `h` from bar `p → q`, run on, to bar `q → r`, about the hinge.
fn joint(p: [f64; 3], q: [f64; 3], r: [f64; 3], h: [f64; 3]) -> f64 {
    use gcs_core::space::{cross, dot, sub};
    let (a, b) = (sub(q, p), sub(r, q));
    dot(cross(a, b), h).atan2(dot(a, b))
}

/// **Bennett's linkage** moves, though four bodies on four hinges count to two fewer freedoms than
/// none, and its joint angles keep Bennett's relation: opposite ones equal, and neighbours by
/// `tan(θ₁/2) · tan(θ₂/2) = sin((β + α)/2) / sin((β − α)/2)`.
#[test]
fn bennetts_linkage_turns_by_bennetts_relation() {
    let (e, d) = case("bennett");
    assert_eq!((d.dof, d.status, d.shaky), (1, State::Over, 0), "{d:?}");
    every_number_over_conflicts(&e.sketch, &d, 1);
    let (alpha, beta) = (40f64.to_radians(), 75f64.to_radians());
    let want = ((beta + alpha) / 2.0).sin() / ((beta - alpha) / 2.0).sin();
    let mut sk = e.sketch.clone();
    let corner = ["a", "b", "c", "d"].map(|n| ent(&e, n).i());
    let hinge = ["ha", "hb", "hc", "hd"].map(|n| ent(&e, n).i());
    let angles = |sk: &Sketch| -> [f64; 4] {
        std::array::from_fn(|k| {
            let c = |i: usize| sk.world_point(corner[(k + i) % 4]);
            joint(c(3), c(0), c(1), dir(sk, hinge[k]))
        })
    };
    // the crank `d` is turned about the upright hinge at `a`, seen from above
    let from = sk.world_point(corner[3]);
    let (r, th0) = (from[0].hypot(from[1]), from[1].atan2(from[0]));
    let eye = (-std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2);
    let mut drag = PlanDrag::seen(&mut sk, None, corner[3], from[0], from[1], eye, 0.05);
    for k in 0..=24 {
        let th = th0 + k as f64 * 5f64.to_radians();
        drag.move_to(&mut sk, None, r * th.cos(), r * th.sin());
        assert!(holds(&sk), "frame {k}");
        let p = sk.world_point(corner[3]);
        assert!((p[0] - r * th.cos()).hypot(p[1] - r * th.sin()) < 1e-3, "frame {k}: {p:?}");
        let t = angles(&sk);
        // opposite joints alike, the drawn hinges of the second pair the other way up
        for i in 0..2 {
            assert!((t[i] + t[i + 2]).sin().abs() < 1e-6, "frame {k}: {t:?}");
        }
        let got = (t[0] / 2.0).tan() * (t[1] / 2.0).tan();
        assert!((got - want).abs() < 1e-6, "frame {k}: {got}, not {want}");
    }
    drag.end();
}
