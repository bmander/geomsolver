//! Stage 5 torture suite: recorded drag trajectories must keep constraints satisfied, move
//! continuously (no solution jumps), keep/flag chirality, and branches must survive save/load.
use crate::bench_documents::documents::chains;
use gcs_core::constraints::{CKind, Constraint};
use gcs_core::decompose::{PlanDrag, PlanSolver};
use gcs_core::examples;
use gcs_core::fmath;
use gcs_core::io;
use gcs_core::model::{EntRef, Sketch};
use gcs_core::newton::Method;
use gcs_core::solve::{solve, Drag, RadiusDrag, SolveOpts};
use gcs_core::system::System;

fn circle_path(cx: f64, cy: f64, r: f64, n: usize) -> Vec<(f64, f64)> {
    (0..=n)
        .map(|i| {
            // the core's own trigonometry, not the platform's: a path is the same bits on every
            // target, so a hash of the frames along it is too
            let t = 2.0 * std::f64::consts::PI * i as f64 / n as f64;
            (cx + r * fmath::cos(t), cy + r * fmath::sin(t))
        })
        .collect()
}

struct TrajectoryInfo {
    flips: usize,
    on_plan: bool,
}

/// Drag `p` along `path`; assert constraints hold after every frame and nothing teleports.
fn run_trajectory(
    sk: &mut Sketch,
    p: usize,
    path: &[(f64, f64)],
    jump_factor: f64,
) -> TrajectoryInfo {
    let mut sys = System::new(sk);
    let (x0, y0) = sk.point_xy(p);
    let mut drag = PlanDrag::new(sk, p, x0, y0, None, 0.05);
    let mut prev = sk.get_x();
    for &(x, y) in path {
        let (px, py) = sk.point_xy(p);
        let cursor_step = (x - px).hypot(y - py);
        let res = drag.move_to(sk, None, x, y);
        assert!(res.success, "{res:?}");
        sys.refresh_consts(sk);
        let z = sys.z0(sk);
        assert!(sys.max_hard_residual(&z) <= 1e-6 * sys.scale);
        let now = sk.get_x();
        let moved =
            now.iter().zip(&prev).map(|(a, b)| (a - b).abs()).fold(0.0f64, f64::max);
        if cursor_step > 1e-9 {
            assert!(
                moved <= jump_factor * cursor_step + 1e-9,
                "jump: moved {moved:.3e} for cursor step {cursor_step:.3e}"
            );
        }
        prev = now;
    }
    let info = TrajectoryInfo { flips: drag.flips().len(), on_plan: drag.usable() };
    drag.end();
    info
}

#[test]
fn a_floating_truss_rides_along_with_the_cursor() {
    let mut sk = examples::truss_floating(6);
    let p = 3;
    let (x, y) = sk.point_xy(p);
    let info = run_trajectory(&mut sk, p, &circle_path(x, y, 15.0, 40), 8.0);
    assert!(info.on_plan && info.flips == 0);
}

#[test]
fn an_under_constrained_rect_slides() {
    let mut sk = examples::rect_fillets_under();
    let p = sk.lines[0].p2 as usize;
    let (x0, y0) = sk.point_xy(p);
    let mut path: Vec<(f64, f64)> =
        (0..20).map(|i| (x0 + 40.0 * i as f64 / 19.0, y0)).collect();
    path.extend((0..30).map(|i| (x0 + 40.0 - 60.0 * i as f64 / 29.0, y0)));
    let info = run_trajectory(&mut sk, p, &path, 10.0);
    assert_eq!(info.flips, 0);
    assert!((sk.point_xy(p).0 - (x0 - 20.0)).abs() < 1e-6);
}

#[test]
fn a_fully_constrained_point_stays_put_without_jumping() {
    let mut sk = examples::rect_fillets(100.0, 60.0, 10.0, 0.0);
    let p = sk.lines[0].p2 as usize;
    let x0 = sk.get_x();
    let (x, y) = sk.point_xy(p);
    run_trajectory(&mut sk, p, &circle_path(x, y, 20.0, 40), 10.0);
    for (a, b) in sk.get_x().iter().zip(&x0) {
        assert!((a - b).abs() < 1e-6);
    }
}

#[test]
fn a_polygon_vertex_far_drag_is_continuous() {
    let mut sk = examples::polygon_chain(10, 50.0);
    let p = 5;
    let (x, y) = sk.point_xy(p);
    let path: Vec<(f64, f64)> = (0..12)
        .map(|i| {
            let t = i as f64 / 11.0;
            (x + 60.0 * t, y + 30.0 * t)
        })
        .collect();
    let info = run_trajectory(&mut sk, p, &path, 6.0);
    // EqualLength is not decomposable: the numeric path with continuation takes over
    assert!(!info.on_plan);
}

#[test]
fn a_fully_constrained_apex_never_jumps_across_the_base() {
    let mut sk = Sketch::new();
    let a = sk.point(0.0, 0.0, true, "a");
    let b = sk.point(10.0, 0.0, true, "b");
    let c = sk.point(5.0, 4.0, false, "c");
    sk.add(Constraint::distance(EntRef::point(a), EntRef::point(c), 6.0));
    sk.add(Constraint::distance(EntRef::point(b), EntRef::point(c), 6.0));
    let (x, y) = sk.point_xy(c);
    let mut d = PlanDrag::new(&sk, c, x, y, None, 0.05);
    // the apex is determined by its two distances: it is part of the ground's rigid body, and
    // the drag starts from the solved configuration and then has nothing it may move
    assert!(d.usable());
    let mut ys = Vec::new();
    for i in 0..17 {
        let yy = 4.0 - 8.0 * i as f64 / 16.0;
        let r = d.move_to(&mut sk, None, 5.0, yy);
        assert!(r.success && r.message.contains("held"), "{r:?}");
        ys.push(sk.point_xy(c).1);
    }
    d.end();
    assert!(d.flips().is_empty());
    let y_solved = (36.0f64 - 25.0).sqrt();
    assert!(ys.iter().all(|&v| (v - y_solved).abs() < 1e-9), "{ys:?}");
}

/// A drag moves the plan's roots as rigid bodies, and only the ones it has to: on a chain of
/// levelled segments the dragged corner, and the two next to it sliding along their own lines.
/// Everything further along is not computed, let alone written — the cost of a frame is the
/// region, not the chain.
#[test]
fn a_drag_on_a_levelled_chain_moves_three_corners_and_leaves_the_rest_untouched() {
    let n = 64;
    let mut sk = examples::zigzag(n, 1);
    let p = n / 2;
    let (x0, y0) = sk.point_xy(p);
    let before = sk.get_x();
    let mut d = PlanDrag::new(&sk, p, x0, y0, None, 0.05);
    assert!(d.usable());
    let r = d.move_to(&mut sk, None, x0 + 1.5, y0 - 2.5);
    assert!(r.success && r.message == "plan-drag", "{r:?}");
    assert_eq!(sk.point_xy(p), (x0 + 1.5, y0 - 2.5));
    d.end();
    let after = sk.get_x();
    for k in 0..n {
        let [ix, iy] = sk.point_params(k);
        let moved = before[ix as usize] != after[ix as usize] || before[iy as usize] != after[iy as usize];
        // the neighbours slide: one along the vertical line into p, one along the horizontal
        assert_eq!(moved, (k as i64 - p as i64).abs() <= 1, "point {k}");
    }
    // and the constraints hold exactly
    let mut sys = System::new(&sk);
    let z = sys.z0(&sk);
    assert!(sys.max_relative_residual(&z) < 1e-9);
}

/// A chain pulled straight takes in a link at a time (#1714), and what its region is too short to
/// reach is not solved for on the way to the region that does.  Each try that could not land spent
/// some 250 steps finding it out, on more bodies every time.
#[test]
fn a_region_too_short_to_reach_the_pointer_is_not_solved_for() {
    let (prog, _, _) = gcs_core::library::parse_linked(&chains(64, 1));
    let mut e = gcs_core::program::elaborate(&prog);
    let sk = &mut e.sketch;
    assert!(gcs_core::solve::solve(sk, Default::default()).settled());
    let p = (0..sk.points.len()).max_by(|&a, &b| sk.point_xy(a).0.total_cmp(&sk.point_xy(b).0));
    let p = p.unwrap();
    let (x0, y0) = sk.point_xy(p);
    let mut d = PlanDrag::new(sk, p, x0, y0, None, 0.05);
    for i in 1..=40 {
        let x = x0 + 2.0 * i as f64;
        let r = d.move_to(sk, None, x, y0);
        assert!(r.success && r.message == "plan-drag", "frame {i}: {r:?}");
        assert!(r.njev < 60, "frame {i} took {} steps", r.njev);
        let (at, _) = sk.point_xy(p);
        assert!((at - x).abs() < 1e-6, "frame {i}: {at} and not {x}");
    }
    d.end();
    assert!(System::new(sk).max_relative_residual(&System::new(sk).z0(sk)) < 1e-9);
}

/// **A frame that says it stands does.**  An arc that runs on from a line is held to the line's
/// direction by the bodies and not to its sense, so with a side let go of, its contact swung to the
/// far side of its centre, half a turn off, and the frame was called good.
#[test]
fn a_frame_of_bodies_breaks_no_row_the_bodies_do_not_read() {
    for name in ["rect_fillets.sv", "rect_fillets_under.sv"] {
        let path = crate::guarantees::examples().join(name);
        let text = std::fs::read_to_string(path).unwrap();
        let loose = text.replace("horizontal (bottom := line(b1, b2))", "(bottom := line(b1, b2))");
        assert_ne!(loose, text, "{name}");
        let (prog, errs, _) = gcs_core::library::parse_linked(&loose);
        assert!(errs.is_empty(), "{name}: {errs:?}");
        let mut e = gcs_core::program::elaborate(&prog);
        let sk = &mut e.sketch;
        assert!(gcs_core::solve::solve(sk, Default::default()).settled(), "{name}");
        let reach = 0.4 * sk.extent();
        let (x0, y0) = sk.point_xy(0);
        let mut d = PlanDrag::new(sk, 0, x0, y0, None, 0.05);
        assert!(d.usable(), "{name}: the bodies are not what this drags");
        for i in 1..=8 {
            let q = reach * i as f64 / 8.0;
            let r = d.move_to(sk, None, x0 + q * fmath::cos(3.6), y0 + q * fmath::sin(3.6));
            let z = System::new(sk).z0(sk);
            let off = System::new(sk).max_relative_residual(&z);
            assert!(!r.success || off < 1e-6, "{name}, frame {i}: off by {off:.1e}: {r:?}");
        }
    }
}

/// A point on a circle about a fixed centre is a body with one degree of freedom: pulled away
/// from the circle it goes round it, as near the cursor as it may, and says so.
#[test]
fn a_point_held_on_a_circle_goes_round_it() {
    let mut sk = Sketch::new();
    let c = sk.point(0.0, 0.0, true, "c");
    let p = sk.point(10.0, 0.0, false, "p");
    sk.add(Constraint::distance(EntRef::point(c), EntRef::point(p), 10.0));
    let mut d = PlanDrag::new(&sk, p, 10.0, 0.0, None, 1.0);
    assert!(d.usable());
    let r = d.move_to(&mut sk, None, 0.0, 20.0);
    assert!(r.success && r.message.contains("held"), "{r:?}");
    let (x, y) = sk.point_xy(p);
    assert!((x.hypot(y) - 10.0).abs() < 1e-9 && y > 9.0, "{:?}", (x, y));
    d.end();
}

#[test]
fn a_guard_flags_an_unavoidable_crossing() {
    let mut sk = Sketch::new();
    let a = sk.point(0.0, 0.0, true, "a");
    let b = sk.point(10.0, 0.0, true, "b");
    let c = sk.point(5.0, 4.0, false, "c");
    sk.add(Constraint::distance(EntRef::point(a), EntRef::point(c), 6.0));
    let (x, y) = sk.point_xy(c);
    let mut d = Drag::new(&mut sk, c, x, y, Method::DogLeg, 1.0, vec![(a, b, c)], 0.05);
    let mut msgs = Vec::new();
    for i in 0..9 {
        let yy = 4.0 - 8.0 * i as f64 / 8.0;
        msgs.push(d.move_to(&mut sk, 5.0, yy).message);
    }
    d.end(&mut sk);
    assert_eq!(d.flips, vec![(a, b, c)]);
    assert!(msgs.iter().any(|m| m.contains("flip")));
    assert!(sk.point_xy(c).1 < 0.0);
}

#[test]
fn branches_survive_save_load_and_replay_sticky() {
    let mut sk = Sketch::new();
    let a = sk.point(0.0, 0.0, true, "a");
    let b = sk.point(10.0, 0.0, true, "b");
    let c = sk.point(5.0, 4.0, false, "c");
    sk.add(Constraint::distance(EntRef::point(a), EntRef::point(c), 6.0));
    sk.add(Constraint::distance(EntRef::point(b), EntRef::point(c), 6.0));
    let mut ps = PlanSolver::new(&sk, true);
    ps.solve(&mut sk, 1e-9, true, Method::DogLeg);
    let el = gcs_core::cgraph::El::p(ps.plan.graph.point_of[c]);
    ps.flip(&mut sk, el);
    ps.solve(&mut sk, 1e-9, true, Method::DogLeg);
    assert!(sk.point_xy(c).1 < 0.0);
    let mut sk2 = io::loads(&io::dumps(&sk, Some(1))).unwrap();
    assert_eq!(sk2.branches, sk.branches);
    let cy = sk2.points[2].y as usize;
    sk2.params[cy].value = 4.0; // sketch moved to the other side...
    PlanSolver::new(&sk2, true).solve(&mut sk2, 1e-9, true, Method::DogLeg);
    assert!(sk2.point_xy(2).1 < 0.0); // ...the recorded root wins
}

#[test]
fn continuation_subdivides_large_moves() {
    let mut sk = examples::truss_floating(4);
    let p = 2;
    let (x, y) = sk.point_xy(p);
    let mut d = PlanDrag::new(&sk, p, x, y, None, 0.05);
    let res = d.move_to(&mut sk, None, x + 200.0, y); // far beyond one increment
    d.end();
    assert!(res.success && res.nfev > 1);
}

#[test]
fn radius_drag_resizes_a_free_circle() {
    let mut sk = Sketch::new();
    let o = sk.point(0.0, 0.0, true, "o");
    let c = sk.circle(o, 10.0, "c");
    let mut d = RadiusDrag::new(&mut sk, EntRef::circle(c), 10.0, Method::DogLeg);
    for target in [25.0, 4.0, 12.5] {
        let res = d.move_to(&mut sk, target);
        assert!(res.success);
        assert!((sk.radius_value(EntRef::circle(c)) - target).abs() < 1e-6);
    }
    d.end(&mut sk);
    assert!(!sk.constraints.iter().any(|c| c.soft));
}

#[test]
fn radius_drag_leaves_a_dimensioned_circle_alone() {
    let mut sk = Sketch::new();
    let o = sk.point(0.0, 0.0, true, "o");
    let c = sk.circle(o, 10.0, "c");
    sk.add(Constraint::radius(EntRef::circle(c), 10.0));
    let mut d = RadiusDrag::new(&mut sk, EntRef::circle(c), 10.0, Method::DogLeg);
    d.move_to(&mut sk, 30.0);
    d.end(&mut sk);
    assert!((sk.radius_value(EntRef::circle(c)) - 10.0).abs() < 1e-6);
}

#[test]
fn radius_drag_carries_the_geometry_that_depends_on_it() {
    let mut sk = Sketch::new();
    let o = sk.point(0.0, 0.0, true, "o");
    let s = sk.point(10.0, 0.0, false, "s");
    let e = sk.point(0.0, 10.0, false, "e");
    let arc = sk.arc(o, s, e, "a");
    solve(&mut sk, SolveOpts::default());
    let mut d = RadiusDrag::new(&mut sk, EntRef::arc(arc), 10.0, Method::DogLeg);
    assert!(d.move_to(&mut sk, 17.0).success);
    d.end(&mut sk);
    assert!((sk.radius_value(EntRef::arc(arc)) - 17.0).abs() < 1e-6);
    for p in [s, e] {
        let (px, py) = sk.point_xy(p);
        let (cx, cy) = sk.point_xy(o);
        assert!(((px - cx).hypot(py - cy) - 17.0).abs() < 1e-6);
    }
}

#[test]
fn radius_drag_respects_an_equal_radius_chain() {
    let mut sk = Sketch::new();
    let o1 = sk.point(0.0, 0.0, true, "o1");
    let o2 = sk.point(40.0, 0.0, true, "o2");
    let a = sk.circle(o1, 10.0, "a");
    let b = sk.circle(o2, 10.0, "b");
    sk.add(Constraint::new(
        CKind::EqualRadius,
        vec![
            gcs_core::constraints::Arg::Ent(EntRef::circle(a)),
            gcs_core::constraints::Arg::Ent(EntRef::circle(b)),
        ],
    ));
    let mut d = RadiusDrag::new(&mut sk, EntRef::circle(a), 10.0, Method::DogLeg);
    assert!(d.move_to(&mut sk, 18.0).success);
    d.end(&mut sk);
    assert!((sk.radius_value(EntRef::circle(a)) - 18.0).abs() < 1e-6);
    assert!((sk.radius_value(EntRef::circle(b)) - 18.0).abs() < 1e-6);
}

/// When a cursor jump would flip a guard, the drag bisects the interval to keep as much of it as
/// stays on the branch.  Bisecting means halving the *suspect* end each time: re-testing the same
/// midpoint just spends the sub-step budget, and the point lands wherever that one midpoint put
/// it — a long way past the crossing it was supposed to stop at.
#[test]
fn a_flip_in_the_first_half_is_bisected_not_re_tested() {
    let mut sk = Sketch::new();
    let a = sk.point(0.0, 0.0, true, "a");
    let b = sk.point(10.0, 0.0, true, "b");
    let c = sk.point(5.9875, 0.3873, false, "c"); // on the circle |ac| = 6, just above a→b
    sk.add(Constraint::distance(EntRef::point(a), EntRef::point(c), 6.0));

    let (x, y) = sk.point_xy(c);
    // one frame, one increment, and the midpoint of it is already across the guard
    let mut d = Drag::new(&mut sk, c, x, y, Method::DogLeg, 1.0, vec![(a, b, c)], 10.0);
    d.move_to(&mut sk, 6.0, -20.0);
    d.end(&mut sk);

    assert_eq!(d.flips, vec![(a, b, c)], "the crossing is unavoidable and has to be reported");
    let (cx, cy) = sk.point_xy(c);
    assert!(cy < 0.0, "it did not cross at all: {:?}", (cx, cy));
    assert!(cy > -1.0, "it overshot the crossing: {:?}", (cx, cy));
}

/// A drag is built on the dragged point's part of the document — what is connected to it — and
/// solves, decomposes and writes only that.  Dragging a point of the middle of three separate
/// staircases is, parameter for parameter, dragging a lone staircase: the other two are never
/// touched, and the systems are the lone one's size.
#[test]
fn a_drag_costs_the_figure_not_the_document() {
    let n = 16;
    let mut one = examples::zigzag(n, 1);
    let mut three = examples::zigzag(n, 3);
    let (p1, p3) = (n / 2, n + n / 2); // the same point of the lone chain and of the middle one
    let dx = three.point_xy(p3).0 - one.point_xy(p1).0;
    let (x0, y0) = one.point_xy(p1);
    let before = three.get_x();
    let mut d1 = PlanDrag::new(&one, p1, x0, y0, None, 0.05);
    let mut d3 = PlanDrag::new(&three, p3, x0 + dx, y0, None, 0.05);
    // the chain's points, and the origin of the plane they are drawn in, which comes with them
    assert_eq!(d3.part().unwrap().sketch.points.len(), n + 1);
    assert_eq!(d3.own_plan().unwrap().system.n_free, d1.own_plan().unwrap().system.n_free);
    assert_eq!(d3.own_plan().unwrap().plan.steps.len(), d1.own_plan().unwrap().plan.steps.len());
    for i in 1..=12 {
        let t = i as f64 * 0.4;
        let (x, y) = (x0 + 6.0 * t.cos(), y0 + 4.0 * t.sin());
        let r1 = d1.move_to(&mut one, None, x, y);
        let r3 = d3.move_to(&mut three, None, x + dx, y);
        assert_eq!(r1.success, r3.success);
        for k in 0..n {
            let (ax, ay) = one.point_xy(k);
            let (bx, by) = three.point_xy(n + k);
            assert!((ax + dx - bx).abs() < 1e-9 && (ay - by).abs() < 1e-9, "point {k} frame {i}");
        }
    }
    d1.end();
    d3.end();
    let after = three.get_x();
    let middle: Vec<u32> = (n..2 * n).flat_map(|k| three.point_params(k)).collect();
    for (i, (a, b)) in before.iter().zip(&after).enumerate() {
        if !middle.contains(&(i as u32)) {
            assert_eq!(a, b, "param {i} outside the dragged figure was written");
        }
    }
    assert!(three.user_constraints().len() == 3 * (n - 1), "the document itself was restructured");
}

/// A body nothing holds rides along with the cursor: it slides, it does not spin about its own
/// centre — turning is the dear way to move a point, taken only when an anchor leaves no other.
#[test]
fn a_free_body_slides_rather_than_spins() {
    let mut sk = examples::truss_floating(6);
    let p = 3;
    let (x, y) = sk.point_xy(p);
    let before = sk.get_x();
    let mut d = PlanDrag::new(&sk, p, x, y, None, 1.0);
    assert!(d.usable());
    d.move_to(&mut sk, None, x + 10.0, y + 4.0);
    d.end();
    let after = sk.get_x();
    // every point of the body: not the standard planes' origins, which are held
    for k in (0..sk.points.len()).filter(|&k| !sk.point_fixed(k)) {
        let [ix, iy] = sk.point_params(k);
        let (dx, dy) = (after[ix as usize] - before[ix as usize], after[iy as usize] - before[iy as usize]);
        assert!((dx - 10.0).abs() < 0.2 && (dy - 4.0).abs() < 0.2, "point {k} moved by {:?}", (dx, dy));
    }
}

/// The wave never re-reads what it moved: a long drag that goes round and round leaves the
/// constraints as exactly satisfied as it found them, and stays on the plan throughout.
#[test]
fn a_long_drag_does_not_drift() {
    let mut sk = examples::zigzag(32, 1);
    let p = 16;
    let (x, y) = sk.point_xy(p);
    let mut d = PlanDrag::new(&sk, p, x, y, None, 0.05);
    for i in 0..3000 {
        let a = 0.05 * i as f64;
        let r = d.move_to(&mut sk, None, x + 2.0 * a.cos(), y + 1.5 * (1.7 * a).sin());
        assert!(r.success && r.message == "plan-drag", "frame {i}: {r:?}");
    }
    assert!(d.usable());
    d.end();
    let mut sys = System::new(&sk);
    let z = sys.z0(&sk);
    assert!(sys.max_relative_residual(&z) < 1e-10, "{:e}", sys.max_relative_residual(&z));
}

/// Made on the document's own plan — the one its owner caches per topology — a drag starts with
/// nothing more than a pass over the residuals, runs on the document itself, and moves exactly
/// what a drag of its own would: the roots are the same bodies either way.
#[test]
fn a_drag_on_the_documents_plan_does_what_a_drag_of_its_own_does() {
    let n = 24;
    let mut a = examples::zigzag(n, 2);
    let mut b = examples::zigzag(n, 2);
    let p = n + n / 2; // in the second chain
    let (x0, y0) = a.point_xy(p);
    let mut own = PlanDrag::new(&a, p, x0, y0, None, 0.05);
    let mut ps = PlanSolver::new(&b, true);
    ps.solve(&mut b, 1e-9, true, Method::DogLeg);
    let mut on = PlanDrag::on(&mut b, &mut ps, p, x0, y0, None, 0.05);
    assert!(own.usable() && on.usable());
    for i in 1..=10 {
        let t = i as f64 * 0.5;
        let (x, y) = (x0 + 4.0 * t.cos(), y0 + 3.0 * t.sin());
        let r1 = own.move_to(&mut a, None, x, y);
        let r2 = on.move_to(&mut b, Some(&ps.plan), x, y);
        assert_eq!(r1.message, r2.message);
        for (k, (u, v)) in a.get_x().iter().zip(b.get_x()).enumerate() {
            assert!((u - v).abs() < 1e-9, "param {k} differs on frame {i}");
        }
    }
    assert_eq!(own.branches(None), on.branches(Some(&ps.plan)));
    own.end();
    on.end();
}

/// A drag keeps the geometry consistent; it cannot make it so.  Made on a plan whose document
/// does not satisfy its constraints, it solves first, and then drives as usual.
#[test]
fn a_drag_on_an_unsolved_document_solves_it_first() {
    let mut sk = examples::rect_fillets(100.0, 60.0, 10.0, 2.0);
    let mut ps = PlanSolver::new(&sk, true);
    let p = sk.lines[0].p2 as usize;
    let (x, y) = sk.point_xy(p);
    let mut d = PlanDrag::on(&mut sk, &mut ps, p, x, y, None, 0.05);
    let r = d.move_to(&mut sk, Some(&ps.plan), x + 5.0, y);
    assert!(r.success && d.usable(), "{r:?}");
    d.end();
    let mut sys = System::new(&sk);
    let z = sys.z0(&sk);
    assert!(sys.max_relative_residual(&z) < 1e-9);
}

/// Guards are the document's triangles, and a drag that works on a part has to renumber them
/// into it: one whose points did not come along names geometry this drag cannot move, so it is
/// dropped rather than guarding whatever inherited those indices.  Given none, the drag derives
/// them from its own plan instead — lazily, so a drag the plan carries never pays for them.
#[test]
fn guards_are_renumbered_into_the_part_or_dropped() {
    let n = 12;
    let sk = examples::zigzag(n, 2);
    let p = n + 1; // in the second chain, so the part is that chain alone
    let (x, y) = sk.point_xy(p);
    let mine = (p, p + 1, p + 2);
    let theirs = (0, 1, 2); // the other chain: not in this drag's part
    let mut d = PlanDrag::new(&sk, p, x, y, Some(vec![mine, theirs]), 0.05);
    let want = d.part().expect("a drag of its own works on a part").triangle_in(mine).unwrap();
    assert_eq!(d.guard_triangles(None), vec![want]);
    d.end();

    // none given: derived from the drag's own plan, in the same numbering
    let mut sk = examples::truss_floating(6);
    let (x, y) = sk.point_xy(3);
    let mut d = PlanDrag::new(&sk, 3, x, y, None, 0.05);
    let derived = d.guard_triangles(None);
    assert!(!derived.is_empty(), "a truss decomposes by closed-form merges");
    let np = d.part().unwrap().sketch.points.len();
    assert!(derived.iter().all(|t| t.0 < np && t.1 < np && t.2 < np));
    d.move_to(&mut sk, None, x + 1.0, y);
    d.end();
}

/// **A drag is not rescued** (docs/iteration-limit-rescue-plan.md): its pull and polish run with
/// `retry` off and deliberately short iteration caps, where stopping at the cap is the point, so
/// the one-shot solve's rescue of a pose that stopped on its limit never reaches them.  Every
/// frame of a `Drag` (the pull and polish alone) on three figures — a rectangle with fillets, a
/// floating truss and the traced gear — is hashed, pose, status and success together, against
/// the hash recorded before the rescue existed — re-recorded since when the core's trigonometry
/// became its own (`fmath`, the same bits native and in wasm), when the path walked became
/// `fmath`'s too (`circle_path`: the platform's `sin`/`cos` made the hash glibc's or macOS's), and
/// when `parallel`, `perpendicular` and a tangency at a contact came to read the lines' unit
/// directions (#479): the fillet rectangle's frames, every one stopped on its cap before, settle,
/// the truss's are the bits they were and the gear's within `1e-11`; and when a traced body's
/// unseeded points came to start apart (#9): every status is what it was, and the gear's numbers
/// within `1e-15`; and when a chain's `-> tangent` came to run on (0.273): the truss's and the
/// gear's are the bits they were, and seven of the fillet rectangle's, which had one fillet turned
/// over into 270° (`runs_on::a_dragged_rectangle_keeps_its_fillets`), keep it a quarter turn.  With
/// that joint's row a length (the turn times the radius), the truss and the gear, which have no
/// such joint, are the bits they were; the fillet rectangle's 25 frames, whose eight corners are
/// it, move by `3.4e-11` at most, and each solves.  And when a trace came to be carried along its
/// tangent (#1636): every status is what it was, and no number moves by more than `7.2e-15`.
#[test]
fn pull_polish_frames_are_the_bits_they_were() {
    // FNV-1a over 64-bit words
    fn mix(h: &mut u64, w: u64) {
        for b in w.to_le_bytes() {
            *h ^= b as u64;
            *h = h.wrapping_mul(0x100000001b3);
        }
    }
    let mut h = 0xcbf29ce484222325u64;
    let mut sketches = vec![(examples::rect_fillets(60., 40., 8., 0.), 0), (examples::truss_floating(6), 3),
        (examples::gear_trace(), 0)];
    for (sk, p) in &mut sketches {
        solve(sk, SolveOpts::default());
        let (x, y) = sk.point_xy(*p);
        let mut d = Drag::new(sk, *p, x, y, Method::DogLeg, 1.0, Vec::new(), 0.05);
        for &(tx, ty) in &circle_path(x, y, 0.2 * sk.extent(), 24) {
            let r = d.move_to(sk, tx, ty);
            mix(&mut h, r.status as u64);
            mix(&mut h, r.success as u64);
            // the document's own: not the standard datums every `use std` brings, which a
            // `fix` holds and the hash was recorded without
            for (v, q) in sk.get_x().into_iter().zip(&sk.params) {
                if !q.name.starts_with("std.") && q.name != "zero" {
                    mix(&mut h, v.to_bits());
                }
            }
        }
        d.end(sk);
    }
    println!("pull/polish hash {h:#018x}");
    // gear_trace's teeth are a ring since #96: one tooth's unknowns, the rest its turns
    assert_eq!(h, 0x83e4cec3c86de3bc);
}

/// Where the eye at bearing `az` and elevation `el` sees a place in space, and the way it looks.
fn seen_by((az, el): (f64, f64), x: [f64; 3]) -> ((f64, f64), [f64; 3]) {
    let (right, up) = ([-az.sin(), az.cos(), 0.0], [-az.cos() * el.sin(), -az.sin() * el.sin(), el.cos()]);
    let dot = |a: [f64; 3]| a[0] * x[0] + a[1] * x[1] + a[2] * x[2];
    let toward = [az.cos() * el.cos(), az.sin() * el.cos(), el.sin()];
    ((dot(right), dot(up)), toward)
}

/// **A point in space is dragged where the eye sees it** (`PlanDrag::seen`): a lone `line`'s end
/// follows the pointer across a three-quarter view, keeps its depth along the line of sight (a
/// free point's step is minimum-norm), and the other end stays put.
#[test]
fn a_point_in_space_follows_the_pointer_where_the_eye_sees_it() {
    let e = crate::common::read("l := line\n");
    let mut sk = e.sketch.clone();
    let l = &sk.lines[crate::common::ent(&e, "l").i()];
    let (p, q) = (l.p2 as usize, l.p1 as usize);
    assert!(sk.points[p].z.is_some(), "a line no `in` reaches stands in space");
    let eye = (0.6, 0.4);
    let (start, toward) = seen_by(eye, sk.world_point(p));
    let depth = |x: [f64; 3]| toward.iter().zip(x).map(|(a, b)| a * b).sum::<f64>();
    let d0 = depth(sk.world_point(p));
    let q0 = sk.world_point(q);
    let mut ps = PlanSolver::new(&sk, true);
    let mut d = PlanDrag::seen(&mut sk, Some(&mut ps), p, start.0, start.1, eye, 0.05);
    for &(x, y) in &circle_path(start.0 + 3.0, start.1, 3.0, 12) {
        let r = d.move_to(&mut sk, Some(&ps.plan), x, y);
        assert!(r.success, "{r:?}");
        let (at, _) = seen_by(eye, sk.world_point(p));
        assert!((at.0 - x).abs() < 1e-6 && (at.1 - y).abs() < 1e-6, "seen at {at:?}, not ({x}, {y})");
        assert!((depth(sk.world_point(p)) - d0).abs() < 1e-6, "the drag moved the point in depth");
        assert_eq!(sk.world_point(q), q0, "the other end moved");
    }
    d.end();
    assert!(sk.constraints.iter().all(|c| !c.soft), "the drag target left behind");
}

/// **A plane is dragged where the eye sees it, as a point in space is**: the drag takes hold of its
/// origin, which is held at the plane's (0, 0), and moves where the plane stands — its own three
/// numbers — so the plane keeps its attitude and its depth along the line of sight, and what is
/// drawn on it goes with it.
#[test]
fn a_plane_follows_the_pointer_by_its_origin_where_the_eye_sees_it() {
    let e = crate::common::read(
        "use std\nv0 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 0, 1))) \
         hint(origin: (0, -10, 0))\np := point hint((5, 5)) in v0\nfix((5, 5)) p\n",
    );
    let mut sk = e.sketch.clone();
    solve(&mut sk, SolveOpts::default());
    let v0 = crate::common::ent(&e, "v0").i();
    let p = crate::common::ent(&e, "p").i();
    let origin = sk.frames[v0].origin as usize;
    assert!(sk.points[origin].z.is_none(), "an origin is drawn in its plane");
    let eye = (0.6, 0.4);
    let (start, toward) = seen_by(eye, sk.basis(v0).o);
    let depth = |x: [f64; 3]| toward.iter().zip(x).map(|(a, b)| a * b).sum::<f64>();
    let d0 = depth(sk.basis(v0).o);
    let n0 = sk.basis(v0).normal();
    let off = |sk: &Sketch| {
        let (w, o) = (sk.world_point(p), sk.basis(v0).o);
        [w[0] - o[0], w[1] - o[1], w[2] - o[2]]
    };
    let rel = off(&sk);
    let mut ps = PlanSolver::new(&sk, true);
    let mut d = PlanDrag::seen(&mut sk, Some(&mut ps), origin, start.0, start.1, eye, 0.05);
    for &(x, y) in &circle_path(start.0 + 3.0, start.1, 3.0, 12) {
        let r = d.move_to(&mut sk, Some(&ps.plan), x, y);
        assert!(r.success, "{r:?}");
        let b = sk.basis(v0);
        let (at, _) = seen_by(eye, b.o);
        assert!((at.0 - x).abs() < 1e-6 && (at.1 - y).abs() < 1e-6, "seen at {at:?}, not {x}, {y}");
        let dd = depth(b.o) - d0;
        assert!(dd.abs() < 1e-6, "the drag moved the plane {dd} in depth, to {:?}", b.o);
        let n = b.normal();
        assert!(n.iter().zip(n0).all(|(a, b)| (a - b).abs() < 1e-9), "turned: {n:?} {n0:?}");
        assert!(off(&sk).iter().zip(rel).all(|(a, b)| (a - b).abs() < 1e-9), "p was left behind");
    }
    d.end();
    assert!(sk.constraints.iter().all(|c| !c.soft), "the drag target left behind");
    let may_turn = |sk: &Sketch| {
        let pl = &sk.frames[v0];
        let d = [pl.u, pl.v].map(|r| sk.axes[r as usize].d);
        d.into_iter().flatten().any(|q| !sk.params[q as usize].fixed)
    };
    assert!(may_turn(&sk), "the plane's axes were left held");
    // and where it was left is written into its `hint(origin: …)`, reading back to the same place
    let out = gcs_core::edit::commit_seeds(&e, &sk, &e.program);
    let back = crate::common::read(&out.text);
    let (was, now) = (sk.basis(v0).o, back.sketch.basis(crate::common::ent(&back, "v0").i()).o);
    let same = was.iter().zip(now).all(|(a, b)| (a - b).abs() < 1e-6);
    assert!(same, "{was:?} {now:?}\n{}", out.text);
}

/// A point in space held to a sphere about a fixed one slides over it, read where the eye sees
/// the pointer: the distance holds every frame, and the pointer is met wherever the sphere's
/// outline reaches it.
#[test]
fn a_point_in_space_dragged_on_a_sphere_keeps_its_distance() {
    let e = crate::common::read(
        "a := point hint((0, 0, 0))\nfix((0, 0, 0)) a\n\
         b := point hint((10, 0, 0))\na distance(10) b\n",
    );
    let mut sk = e.sketch.clone();
    solve(&mut sk, SolveOpts::default());
    let b = crate::common::ent(&e, "b").i();
    let eye = (0.6, 0.4);
    let (start, _) = seen_by(eye, sk.world_point(b));
    let mut d = PlanDrag::seen(&mut sk, None, b, start.0, start.1, eye, 0.05);
    for &(x, y) in &circle_path(0.0, 0.0, 6.0, 12) {
        let r = d.move_to(&mut sk, None, x, y);
        assert!(r.success, "{r:?}");
        let w = sk.world_point(b);
        let len = (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt();
        assert!((len - 10.0).abs() < 1e-6, "off the sphere: {len}");
        let (at, _) = seen_by(eye, w);
        assert!((at.0 - x).hypot(at.1 - y) < 1e-3, "seen at {at:?}, not ({x}, {y})");
    }
    d.end();
}

/// Issue #134: a drag's part is grafted out of the document and its entities paired with the
/// document's by kind and order, so a held entity the walk stops at — a line, a circle, a spline
/// over fixed points — must come along with what it is made of, or the graft drops it and every
/// entity after it pairs with the wrong one.
#[test]
fn a_drag_against_held_geometry_keeps_what_it_is_made_of() {
    let text = "use std
in std.front {
  a := point
  b := point
  fix((0, 0)) a
  fix((40, 0)) b
  rail := line(a, b)
  o := point
  fix((0, 30)) o
  ring := circle(center: o) hint(r: 10)
  fix(r == 10) ring
  k0 := point
  k1 := point
  k2 := point
  k3 := point
  fix((60, 0)) k0
  fix((70, 20)) k1
  fix((80, -20)) k2
  fix((90, 0)) k3
  cam := spline(k0, k1, k2, k3)
  p := point hint((10, 1))
  p coincident rail
  q := point hint((10, 30))
  q coincident ring
  s := point hint((75, 1))
  s coincident cam
}
";
    let (prog, perr, lerr) = gcs_core::library::parse_linked(text);
    assert!(perr.is_empty() && lerr.is_empty(), "{perr:?} {lerr:?}");
    let e = gcs_core::program::elaborate(&prog);
    assert!(e.ok(), "{:?}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
    let mut sk = e.sketch;
    assert!(solve(&mut sk, SolveOpts::default()).success);
    for (name, to) in [("p", (25.0, 5.0)), ("q", (0.0, 50.0)), ("s", (80.0, 5.0))] {
        let i = e.map.ent_named(name).unwrap().i();
        let (x, y) = sk.point_xy(i);
        let mut d = PlanDrag::new(&sk, i, x, y, None, 0.05);
        assert!(d.move_to(&mut sk, None, to.0, to.1).success, "{name}");
        let mut sys = System::new(&sk);
        let z = sys.z0(&sk);
        let r = sys.max_relative_residual(&z);
        assert!(r <= 1e-6, "{name}: residual {r} after the drag");
    }
    let (x, y) = sk.point_xy(e.map.ent_named("p").unwrap().i());
    assert!((0.0..=40.0).contains(&x) && y.abs() < 1e-9, "p left the rail: ({x}, {y})");
    let (x, y) = sk.point_xy(e.map.ent_named("q").unwrap().i());
    assert!((x.hypot(y - 30.0) - 10.0).abs() < 1e-6, "q left the ring: ({x}, {y})");
}
