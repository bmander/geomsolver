//! A curve traced from a component's statements — `Unwind(…).p over u` — solved against.
//!
//! The involute here is written the way Wikipedia writes it: a point `t` on the base circle at
//! bearing `u`, the string leaving perpendicular to the radius there, and taut — as long as the
//! arc it unwound.  No closed form appears in any constraint; the seeds carry one, because a
//! seed is where the search starts and which winding the string takes, and that is all a seed
//! is ever trusted with.  The tests below check the block against the closed form it never
//! states, check the kernel's implicit-function-theorem Jacobian against a finite difference of
//! the assembled system, and check that an ill-posed block is a diagnostic rather than a curve.

use gcs_core::program::elaborate;
use gcs_core::solve::{solve, SolveOpts};
use crate::common::{parse, parsed::build};
use gcs_core::system::System;

/// The taut-string involute, and its closed form beside it, both over one base circle.  The
/// trace's seeds are deliberately *wrong by a factor of three* in the string term: a seed picks
/// the branch, and the constraints do the rest — if the block were decoration, `p` would stay
/// where the seed put it and every comparison below would fail.
const DOC: &str = "\
use std
component involute(c: circle, phase: Angle, u: Angle) gives (p: point) {
  p := point(x: c.center.x + c.r * (cos(u + phase) + u / 1rad * sin(u + phase)), y: c.center.y + c.r * (sin(u + phase) - u / 1rad * cos(u + phase)))
}

component unwind(c: circle, datum: line, phase: Angle, u: Angle) gives (p: point) {
  t := point hint((c.center.x + c.r * cos(u + phase), c.center.y + c.r * sin(u + phase)))
  p := point hint((c.center.x + c.r * (cos(u + phase) + 3 * u / 1rad * sin(u + phase)), c.center.y + c.r * (sin(u + phase) - 3 * u / 1rad * cos(u + phase))))
  rad := line(c.center, t)
  s := line(t, p)
  t in c
  rad perpendicular s
  datum angle(u + phase) rad
  t distance(c.r * u / 1rad) p
}

in std.front {
o := point
ax := point
datum := line(o, ax)
base := circle(center: o) hint(r: 20)
}

formula := trace(involute(base, phase: 0).p over u in (5, 60))
string := trace(unwind(base, datum, phase: 0).p over u in (5, 60))

in std.front {
radius(20) base
fix((0, 0)) o
fix((1, 0)) ax
}
";

use crate::common::{fd_jacobian, involute_at};

/// **The taut string traces the involute.**  Nothing in the `unwind` family states the closed
/// form (its seeds are wrong by design), yet the curve it draws is the involute to solver
/// precision, everywhere along the domain.
#[test]
fn the_taut_string_traces_the_involute() {
    let e = build(DOC);
    assert!(
        e.ok(),
        "{:?}",
        e.errors().map(|d| (d.code.as_str(), &d.message)).collect::<Vec<_>>()
    );
    assert_eq!(e.sketch.curve_defs.len(), 2);
    assert_eq!(e.sketch.curves.len(), 2);
    for k in 0..=10 {
        let u = 5.0 + 55.0 * k as f64 / 10.0;
        let want = e.sketch.curve_point(0, u);
        let got = e.sketch.curve_point(1, u);
        assert!(
            (got.0 - want.0).abs() < 1e-8 && (got.1 - want.1).abs() < 1e-8,
            "at u = {u}: formula {want:?}, trace {got:?}",
        );
    }
    // and the drawn polyline runs along it too — the sweep is one march, not many cold solves
    let poly = e.sketch.curve_polyline(1);
    assert!(poly.len() > 32);
    let last = poly[poly.len() - 1];
    let end = involute_at(0.0, 0.0, 20.0, 60.0);
    assert!((last.0 - end.0).abs() < 1e-8 && (last.1 - end.1).abs() < 1e-8);
}

/// **A point solves onto the traced curve**, and what it lands on really is the taut string:
/// perpendicular to the radius at the tangent point, as long as the arc unwound.
#[test]
fn a_point_lands_on_a_traced_curve() {
    let src = format!("{DOC}in std.front {{\nq := point hint((28, 22))\nq in string hint(t: 30)\n}}\n");
    let mut e = build(&src);
    assert!(e.ok());
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let q = e.map.ent_named("q").unwrap();
    let got = e.sketch.point_xy(q.i());
    let c = e.sketch.constraints.iter().find(|c| !c.aux_params().is_empty()).unwrap();
    let u = e.sketch.params[c.aux_params()[0] as usize].value;
    let want = involute_at(0.0, 0.0, 20.0, u);
    assert!(
        (got.0 - want.0).abs() < 1e-7 && (got.1 - want.1).abs() < 1e-7,
        "at u = {u}: involute {want:?}, point {got:?}",
    );
    // the string, measured directly: t is on the circle at bearing u, the string is
    // perpendicular to the radius there and as long as the arc unwound
    let t = (20.0 * u.to_radians().cos(), 20.0 * u.to_radians().sin());
    let string = (got.0 - t.0, got.1 - t.1);
    assert!((t.0 * string.0 + t.1 * string.1).abs() < 1e-5, "perpendicular at the tangent point");
    let arc = 20.0 * u.to_radians();
    assert!((string.0.hypot(string.1) - arc).abs() < 1e-6, "taut: |string| = arc unwound");
}

/// **The implicit-function-theorem Jacobian is the system's own derivative.**  A finite
/// difference of the assembled residuals against the assembled Jacobian, so the inner solve,
/// the IFT, the chain through the derived value's tape and `params_on`'s column order are all
/// checked at once.
#[test]
fn the_trace_jacobian_matches_a_finite_difference() {
    let src = format!("{DOC}in std.front {{\nq := point hint((28, 22))\nq in string hint(t: 30)\n}}\n");
    let e = build(&src);
    assert!(e.ok());
    fd_jacobian(&e.sketch, 1e-4);
}

/// The curve moves when the geometry it is written over does, and the point comes with it —
/// `∂C/∂θ` through the inner solve.  Note the centre is also the datum line's root, so its
/// columns are reached down *two* formal paths and the merged Jacobian must still be right.
#[test]
fn moving_the_circle_carries_the_traced_curve() {
    let doc = DOC.replace("radius(20) base", "radius(26) base");
    let src = format!("{doc}in std.front {{\nq := point hint((28, 22))\nq in string hint(t: 30)\n}}\n");
    let mut e = build(&src);
    assert!(e.ok());
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let q = e.map.ent_named("q").unwrap();
    let c = e.sketch.constraints.iter().find(|c| !c.aux_params().is_empty()).unwrap();
    let u = e.sketch.params[c.aux_params()[0] as usize].value;
    let want = involute_at(0.0, 0.0, 26.0, u);
    let got = e.sketch.point_xy(q.i());
    assert!(
        (got.0 - want.0).abs() < 1e-6 && (got.1 - want.1).abs() < 1e-6,
        "the point followed the resized circle: {got:?} against {want:?}",
    );
}

/// A block that does not determine its points is a diagnostic naming the family — an
/// under-constrained locus is a curve that does not exist, and it must not elaborate quietly.
#[test]
fn an_underconstrained_block_is_refused() {
    let src = "\
use std
component wander(c: circle, u: Angle) gives (p: point) {
  t := point
  p := point
  t in c
  t distance(c.r * u / 1rad) p
}
in std.front {
o := point hint((0, 0))
base := circle(center: o) hint(r: 20)
}
w := trace(wander(base).p over u in (0, 90))
";
    let (prog, errs) = parse(src);
    assert!(errs.is_empty());
    let e = elaborate(&prog);
    assert!(!e.ok());
    assert!(
        e.errors().any(|d| d.message.contains("must determine")),
        "{:?}",
        e.errors().map(|d| &d.message).collect::<Vec<_>>()
    );
}

/// The statements a block cannot hold are refused with a reason, not elaborated into nonsense.
#[test]
fn a_block_holds_declarations_and_constraints_only() {
    let src = "\
use std
component odd(c: circle, u: Angle) gives (p: point) {
  p := point
  fix((0, 0)) p
  p coincident c.center
}
in std.front {
o := point hint((0, 0))
base := circle(center: o) hint(r: 20)
}
w := trace(odd(base).p over u in (0, 1))
";
    let (prog, errs) = parse(src);
    assert!(errs.is_empty());
    let e = elaborate(&prog);
    assert!(!e.ok());
    assert!(
        e.errors().any(|d| d.message.contains("declarations and constraints")),
        "{:?}",
        e.errors().map(|d| &d.message).collect::<Vec<_>>()
    );
}

/// **A gear whose flanks are traced, not computed.**  The shipped example document: `gear.sv`
/// with the involute family swapped for the taut-string trace — the solver finds the two rolls
/// where each flank crosses the root and tip circles, and every point of the flank in between.
/// Twelve teeth, so the test also runs in the stub-tooth regime where the root stands clear of
/// the base circle.
#[test]
fn a_gear_runs_on_a_traced_involute() {
    let n = 12usize;
    let mut e = build(gcs_core::examples::GEAR_TRACE);
    assert!(
        e.ok(),
        "{:?}",
        e.errors().map(|d| (d.code.as_str(), &d.message)).collect::<Vec<_>>()
    );
    assert_eq!(e.sketch.curves.len(), 2 * n, "two traced flanks per tooth");

    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    // and on the flank each contact names, not its mirror: every roll inside the interval its
    // instance was drawn over.  The radii below cannot tell the two branches apart — the
    // mirror crosses the root and the tip circles too — and a gear once solved onto it, tooth
    // tips fifteen degrees from where the drawn flanks ended, with nothing said (#43.10).
    for c in e.sketch.constraints.iter() {
        if let Some((cv, t)) = c.family_contact() {
            let (a, b) = e.sketch.curve_domain(cv.i());
            let u = e.sketch.params[t as usize].value;
            assert!(
                u >= a.min(b) - 1e-6 && u <= a.max(b) + 1e-6,
                "a contact at u = {u} on a flank drawn over ({a}, {b})"
            );
        }
    }

    // the wheel's numbers, worked out here rather than asked of the core
    let (m, ded, phi) = (3.0f64, 1.0f64, 25.0f64);
    let r_pitch = m * n as f64 / 2.0;
    let rb = r_pitch * phi.to_radians().cos();
    let rt = r_pitch + m;
    let rr = (r_pitch - ded * m).max(rb * 1.02);

    // every flank end landed on the circle its statement named — the rolls are the solver's
    let (mut on_root, mut on_tip) = (0, 0);
    for i in 0..e.sketch.points.len() {
        let (x, y) = e.sketch.point_xy(i);
        let rad = x.hypot(y);
        if rad < 1e-9 || (rad - r_pitch).abs() < 1e-9 {
            continue;   // the centre, each tooth's datum anchor, and the standard planes' origins
        } else if (rad - rr).abs() < 1e-6 {
            on_root += 1;
        } else if (rad - rt).abs() < 1e-6 {
            on_tip += 1;
        } else {
            panic!("a flank end at radius {rad}, which is neither {rr} nor {rt}");
        }
    }
    assert_eq!(on_root, 2 * n);
    assert_eq!(on_tip, 2 * n);

    // and every flank is an involute: the string test, sampled along each traced curve
    for ci in 0..e.sketch.curves.len() {
        let ph = crate::common::curve_phase(&e.sketch, ci);
        let (u0, u1) = e.sketch.curve_domain(ci);
        for k in 0..=6 {
            let u = u0 + (u1 - u0) * k as f64 / 6.0;
            let (x, y) = e.sketch.curve_point(ci, u);
            let a = (u + ph).to_radians();
            let t = (rb * a.cos(), rb * a.sin());
            let string = (x - t.0, y - t.1);
            assert!(
                (t.0 * string.0 + t.1 * string.1).abs() < 1e-6 * rb * rb,
                "curve {ci} at u = {u}: the string is not perpendicular to the radius",
            );
            let arc = rb * u.to_radians().abs();
            assert!(
                (string.0.hypot(string.1) - arc).abs() < 1e-6,
                "curve {ci} at u = {u}: string {} against arc {arc}",
                string.0.hypot(string.1),
            );
        }
    }

    // fully constrained: the wheel has no freedom left, and nothing is over- or under-drawn
    let d = gcs_core::diagnose::diagnose(
        &mut e.sketch,
        gcs_core::diagnose::DiagnoseOptions::default(),
    );
    assert_eq!(d.status, gcs_core::diagnose::State::Well, "{:?}", d.status);
    assert_eq!(d.dof, 0, "no degree of freedom is left");
}

/// **An evaluation is a function of what it is asked, and not of what it was asked before.**
///
/// A contact's pose is remembered so the next evaluation may *resume* the continuation rather
/// than replay it from the home (`locus::eval_at`), which is what keeps a traced drawing
/// solvable — but a warm start is only ever an optimisation if the answer is the same one.  A
/// resume that slipped onto the mirror branch would still converge, still satisfy every
/// residual, and be wrong; and it would show up here, because the same parameters asked in a
/// different order would come back different.
///
/// So: the same list of poses, evaluated in two orders and once as a scrambled walk that jumps
/// the length of the domain between neighbours — worst case for a warm start, since every step
/// is far.  The block carries a `ccw`, the case that never trusts a direct solve.  It is kept
/// **on purpose** now that `angle` is directed and pins the side by itself: what is under test
/// here is the resume, and a block with a predicate is the branch of it worth testing.  The
/// shipped documents shed theirs; this one holds that path open.
#[test]
fn an_evaluation_does_not_depend_on_what_was_evaluated_before() {
    let src = "\
use std
component involute(c: circle, datum: line, phase: Angle, u: Angle) gives (p: point) {
  t := point
  p := point
  rad := line(c.center, t)
  s := line(t, p)
  t in c
  datum angle(u + phase) rad
  rad perpendicular s
  p distance(-(c.r * u / 1rad)) rad
  ccw(datum.p1, datum.p2, t)
}

in std.front {
o := point
ax := point
datum := line(o, ax)
base := circle(center: o) hint(r: 20)
}
w := trace(involute(base, datum, phase: 0).p over u in (5, 60))
in std.front {
radius(20) base
fix((0, 0)) o
fix((1, 0)) ax
q := point hint((28, 22))
q in w hint(t: 30)
}
";
    let e = build(src);
    assert!(
        e.ok(),
        "{:?}",
        e.errors().map(|d| (d.code.as_str(), &d.message)).collect::<Vec<_>>()
    );
    let mut sys = System::new(&e.sketch);
    let z0 = sys.z0(&e.sketch);

    // the contact: its parameter is a column of the system, and it owns the two rows `q - C(u)`
    let c = e.sketch.constraints.iter().find(|c| !c.aux_params().is_empty()).unwrap();
    let col = sys.col_of[c.aux_params()[0] as usize] as usize;
    let row = sys.row_of(c.id).expect("the contact is compiled into the plan");

    // poses spread over the whole domain
    let us: Vec<f64> = (0..24).map(|k| 6.0 + 52.0 * k as f64 / 23.0).collect();
    let at = |sys: &mut System, u: f64| {
        let mut z = z0.clone();
        z[col] = u;
        sys.residuals(&z)
    };

    let forward: Vec<Vec<f64>> = us.iter().map(|&u| at(&mut sys, u)).collect();
    let mut backward: Vec<Vec<f64>> = us.iter().rev().map(|&u| at(&mut sys, u)).collect();
    backward.reverse();
    // a walk that jumps the domain each step: 0, 23, 1, 22, … — every warm start is a far one
    let mut scrambled = vec![Vec::new(); us.len()];
    for k in 0..us.len() {
        let i = if k % 2 == 0 { k / 2 } else { us.len() - 1 - k / 2 };
        scrambled[i] = at(&mut sys, us[i]);
    }

    let qxy = e.sketch.point_xy(e.map.ent_named("q").unwrap().i());
    for (k, &u) in us.iter().enumerate() {
        for (tag, got) in [("backward", &backward[k]), ("scrambled", &scrambled[k])] {
            for i in 0..sys.n_res {
                assert!(
                    (got[i] - forward[k][i]).abs() < 1e-9,
                    "at u = {u}, row {i}: {tag} read {}, forward read {}",
                    got[i],
                    forward[k][i],
                );
            }
        }
        // and it is the involute, not merely a repeatable answer: the row is q - C(u), handed
        // out over its own units (`System::row_scale`)
        let want = involute_at(0.0, 0.0, 20.0, u);
        let got = (
            qxy.0 - forward[k][row] * sys.row_scale[row],
            qxy.1 - forward[k][row + 1] * sys.row_scale[row + 1],
        );
        assert!(
            (got.0 - want.0).abs() < 1e-7 && (got.1 - want.1).abs() < 1e-7,
            "at u = {u}: involute {want:?}, trace {got:?}",
        );
    }
}

/// **The march is the fallback, and it carries the branch.**  This family's seeds collapse onto
/// the circle's centre past `u = 30` — where `point_on_circle`'s gradient vanishes and the
/// direct solve cannot even factorise — so evaluating at `u = 60` *must* march from the domain's
/// low end, where the seeds still stand, warm-starting step by step.  The curve still comes out
/// the involute.
#[test]
fn the_march_carries_a_branch_past_bad_seeds() {
    let src = "\
use std
component limp(c: circle, datum: line, phase: Angle, u: Angle) gives (p: point) {
  t := point hint((c.center.x + c.r * cos(u + phase) * max(0, 1 - u / 30deg), c.center.y + c.r * sin(u + phase) * max(0, 1 - u / 30deg)))
  p := point hint((c.center.x + c.r * cos(u + phase) * max(0, 1 - u / 30deg), c.center.y + c.r * (sin(u + phase) - 2 * u / 1rad) * max(0, 1 - u / 30deg)))
  rad := line(c.center, t)
  s := line(t, p)
  t in c
  rad perpendicular s
  datum angle(u + phase) rad
  t distance(c.r * u / 1rad) p
}

in std.front {
o := point hint((0, 0))
ax := point hint((1, 0))
datum := line(o, ax)
base := circle(center: o) hint(r: 20)
}
w := trace(limp(base, datum, phase: 0).p over u in (5, 60))
";
    let e = build(src);
    assert!(
        e.ok(),
        "{:?}",
        e.errors().map(|d| (d.code.as_str(), &d.message)).collect::<Vec<_>>()
    );
    let want = involute_at(0.0, 0.0, 20.0, 60.0);
    let got = e.sketch.curve_point(0, 60.0);
    assert!(
        (got.0 - want.0).abs() < 1e-8 && (got.1 - want.1).abs() < 1e-8,
        "marched to u = 60: involute {want:?}, trace {got:?}",
    );
}

/// A flat form that cannot be read comes back NaN and not-ok — a residual through it must never
/// read as satisfied, and `System` treats NaN as "not converged", never as "no error".
#[test]
fn a_malformed_flat_is_nan_not_a_curve() {
    let mut s = gcs_core::locus::Scratch::new();
    for junk in [&[][..], &[3.0, 1.0][..], &[f64::NAN; 8][..], &[1e300; 12][..]] {
        let anchor = gcs_core::locus::Anchor { u: 0.0, pose: None };
        let v = gcs_core::locus::eval_flat(junk, &[0.0; 4], anchor, &mut s);
        assert!(!v.ok && v.x.is_nan() && v.y.is_nan(), "{junk:?}");
    }
}

/// Over-determined is refused the same way under-determined is: a locus with more equations
/// than coordinates is a curve that does not exist.
#[test]
fn an_overconstrained_block_is_refused() {
    let doc = DOC.replace(
        "  t distance(c.r * u / 1rad) p",
        "  t distance(c.r * u / 1rad) p\n  p in datum",
    );
    let (prog, errs) = parse(&doc);
    assert!(errs.is_empty());
    let e = elaborate(&prog);
    assert!(!e.ok());
    assert!(
        e.errors().any(|d| d.message.contains("must determine")),
        "{:?}",
        e.errors().map(|d| &d.message).collect::<Vec<_>>()
    );
}

/// A circle declared inside a block: its radius is an unknown of the block like a coordinate,
/// and a dimension may tie it to `u` through the free twin.
#[test]
fn a_block_may_draw_a_circle_of_its_own() {
    let src = "\
use std
component dot(c: circle, u: Angle) gives (p: point) {
  p := point hint((1, 1))
  k := circle(center: p) hint(r: 2)
  p coincident c.center
  radius(5mm + u * 1mm / 1deg) k
}
in std.front {
o := point hint((3, -2))
base := circle(center: o) hint(r: 20)
}
w := trace(dot(base).p over u in (0, 10))
";
    let e = build(src);
    assert!(
        e.ok(),
        "{:?}",
        e.errors().map(|d| (d.code.as_str(), &d.message)).collect::<Vec<_>>()
    );
    // the traced point is the centre at every u; the circle's radius is the block's own affair
    for u in [0.0, 4.0, 10.0] {
        let got = e.sketch.curve_point(0, u);
        assert!((got.0 - 3.0).abs() < 1e-9 && (got.1 + 2.0).abs() < 1e-9, "at u = {u}: {got:?}");
    }
}

/// A circle of a block starts at the radius the block states of it, along the family (#1925): the
/// curve is the one it is with the number written twice, to the bit.
#[test]
fn a_blocks_circle_starts_at_the_radius_it_states() {
    let traced = |seed: &str| {
        let e = build(&format!("\
use std
component dot(c: circle, l: line, u: Angle) gives (p: point) {{
  p := point hint((9, 9))
  k := circle(center: c.center){seed}
  p in k
  p in l
  radius(5mm + u * 1mm / 1deg) k
}}
in std.front {{
  o := fix((3, -2)) point
  q := fix((40, 30)) point
  base := circle(center: o) hint(r: 20)
  l := line(o, q)
}}
w := trace(dot(base, l).p over u in (0, 10))
"));
        assert!(e.ok(), "{:?}", e.errors().map(|d| &d.message).collect::<Vec<_>>());
        [0.0, 4.0, 10.0].map(|u| e.sketch.curve_point(0, u))
    };
    let twice = traced(" hint(r: 5mm + u * 1mm / 1deg)");
    assert!((twice[1].0 - 3.0).hypot(twice[1].1 + 2.0) - 9.0 < 1e-9, "{twice:?}");
    assert_eq!(traced(""), twice);
}

/// The block's own mistakes each say what is wrong: a traced point that is not the block's, a
/// name declared twice, a reference to nothing, and an inferred flag left unstated.
#[test]
fn a_blocks_mistakes_are_named() {
    let cases = [
        ("c", "p := point\n  p coincident c.center", "does not move with `u`"),
        ("p", "p := point\n  p := point\n  p coincident c.center", "declared twice"),
        ("p", "p := point\n  l := line(p, zzz)\n  p coincident c.center", "no such entity"),
        ("p", "p := point\n  q := point\n  l := line(p, q)\n  l tangent c\n  p coincident c.center",
         "must be stated"),
        ("q", "p := point\n  p coincident c.center", "must be a point the component declares"),
    ];
    for (point, body, want) in cases {
        let src = format!(
            "use std\ncomponent b(c: circle, u: Angle) gives ({point}: point) {{\n  {body}\n}}\nin std.front {{\n\
             o := point hint((0, 0))\nbase := circle(center: o) hint(r: 5)\n}}\nw := trace(b(base).{point} over u in (0, 1))\n"
        );
        let (prog, errs) = parse(&src);
        assert!(errs.is_empty(), "{want}: {errs:?}");
        let e = elaborate(&prog);
        assert!(!e.ok(), "{want}: elaborated cleanly");
        assert!(
            e.errors().any(|d| d.message.contains(want)),
            "wanted `{want}` in {:?}",
            e.errors().map(|d| &d.message).collect::<Vec<_>>()
        );
    }
}

/// **A seed is a place, and a place is named geometrically.**  `hint(at: c, bearing: u)` is
/// the point at the edge of the circle — said the way a draughtsman says it, lowered to the same
/// tapes the trigonometry would be — and `hint(at: t)` is wherever another point starts.  The
/// bearing may read `u`, which is what lets one seed follow the whole rim.
#[test]
fn a_seed_is_a_place_named_geometrically() {
    let src = "\
use std
component rim(c: circle, datum: line, u: Angle) gives (t: point) {
  t := point hint(at: c, bearing: u)
  p := point hint(at: t)
  rad := line(c.center, t)
  t in c
  datum angle(u) rad
  p coincident t
}
in std.front {
o := point hint((2, 1))
ax := point hint((3, 1))
datum := line(o, ax)
base := circle(center: o) hint(r: 7)
}
w := trace(rim(base, datum, u: 90).t over u in (10, 170))
";
    let e = build(src);
    assert!(
        e.ok(),
        "{:?}",
        e.errors().map(|d| (d.code.as_str(), &d.message)).collect::<Vec<_>>()
    );
    // the full circle, mod-180 branch and all: the bearing seed reads u, so every sample starts
    // on the right side
    for u in [0.0f64, 90.0, 200.0, 350.0] {
        let want = (2.0 + 7.0 * u.to_radians().cos(), 1.0 + 7.0 * u.to_radians().sin());
        let got = e.sketch.curve_point(0, u);
        assert!(
            (got.0 - want.0).abs() < 1e-8 && (got.1 - want.1).abs() < 1e-8,
            "at u = {u}: rim {want:?}, trace {got:?}",
        );
    }
}

/// A geometric seed's own mistakes each say what is wrong.
#[test]
fn a_geometric_seeds_mistakes_are_named() {
    let cases = [
        ("q := point\n  p := point hint(at: q, bearing: 0)\n  p coincident c.center\n  q coincident c.center",
         "a bearing needs a circle"),
        ("p := point hint(at: c)\n  p coincident c.center", "says the bearing"),
        ("p := point\n  q := point\n  l := line(p, q) hint(at: c)\n  p coincident c.center\n  q coincident c.center",
         "only a point takes a geometric seed"),
        ("p := point hint(at: zzz)\n  p coincident c.center", "no such entity"),
        // two points each seeded at the other start nowhere
        ("p := point hint(at: q)\n  q := point hint(at: p)\n  p coincident c.center\n  q coincident c.center",
         "no such entity: `p`"),
    ];
    for (body, want) in cases {
        let src = format!(
            "use std\ncomponent b(c: circle, u: Angle) gives (p: point) {{\n  {body}\n}}\nin std.front {{\n\
             o := point hint((0, 0))\nbase := circle(center: o) hint(r: 5)\n}}\nw := trace(b(base).p over u in (0, 1))\n"
        );
        let (prog, errs) = parse(&src);
        assert!(errs.is_empty(), "{want}: {errs:?}");
        let e = elaborate(&prog);
        assert!(!e.ok(), "{want}: elaborated cleanly");
        assert!(
            e.errors().any(|d| d.message.contains(want)),
            "wanted `{want}` in {:?}",
            e.errors().map(|d| &d.message).collect::<Vec<_>>()
        );
    }
}

/// A traced point may start at one written below it (P2, #61; refused through 0.277), as a drawn
/// one may.
#[test]
fn a_geometric_seed_may_name_a_point_below_it() {
    let [p, q] = ["  p := point hint(at: q)\n", "  q := point hint((3, 4))\n"];
    let at = |body: String| {
        let e = crate::common::linked::build(&format!(
            "use std\ncomponent b(c: circle, u: Angle) gives (p: point) {{\n{body}  p in c\n  \
             c.center level(u) p\n  q coincident c.center\n}}\nin std.front {{\n\
             o := point hint((0, 0))\nbase := circle(center: o) hint(r: 5)\n}}\n\
             w := trace(b(base).p over u in (0deg, 1deg))\n"));
        assert!(e.ok(), "{:?}", e.diags);
        format!("{:?}", e.sketch.curves[0])
    };
    assert_eq!(at(format!("{p}{q}")), at(format!("{q}{p}")));
}

/// Outside a trace block the geometric form means the same place it means inside one (§6.4):
/// the point starts on the circle's edge at that bearing, the seed is never written back, and
/// the drawing says nothing more than it did.
#[test]
fn a_geometric_seed_outside_a_trace_block_is_a_place() {
    let src = "use std\nin std.front {\no := point hint((0, 0))\nc0 := circle(center: o) hint(r: 5)\nq := point hint(at: c0, bearing: 30)\n}\n";
    let (prog, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let e = elaborate(&prog);
    assert!(e.ok(), "{:?}", e.errors().map(|d| &d.message).collect::<Vec<_>>());
    let (x, y) = e.sketch.point_xy(1);
    let (ex, ey) = (5.0 * 30f64.to_radians().cos(), 5.0 * 30f64.to_radians().sin());
    assert!((x - ex).abs() < 1e-9 && (y - ey).abs() < 1e-9, "{x} {y}");
}

/// **A branch is a stated fact.**  No seed anywhere: the block's point starts wherever the
/// deterministic restarts land it, and `ccw(datum.p1, datum.p2, t)` — an orientation predicate,
/// the spec's own instrument for selecting among discrete solution components — says which of
/// the circle's two crossings of the vertical `x = centre.x + r·cos u` is meant.  `from (90)`
/// anchors the reading a quarter turn from either crossing, where the two stand farthest apart.
///
/// The point of the test is the second half of §6.5.1's rule: a predicate is read **at the home
/// only**, and an implementation MUST NOT re-enforce it elsewhere — so the branch is carried on
/// to where the predicate itself reads *false*, and the curve stays on it.
///
/// **The datum is deliberately not the mirror axis, and levelling it would gut this test.**  The
/// two solutions are mirrored in the horizontal through the centre (that is what the
/// `horizontal_distance` row says); the predicate is read against `datum`, tilted to (2, 1).
/// Because the two lines differ, the chosen branch crosses the datum at `tan u = 1/2` while the
/// pair itself never merges — so the predicate flips partway along a branch that stays
/// unambiguous.  Were the datum horizontal, a predicate flip and a branch fold would be the same
/// event (an *angle* stated mod 180 was the old fixture, and that is exactly how it read), the
/// domain would have to stop short of both, and the test would pass without ever exercising the
/// rule in its name.
#[test]
fn a_branch_is_a_stated_fact() {
    let family = "\
component rim(c: circle, datum: line, u: Angle) gives (t: point) {
  t := point
  t in c
  c.center distance(c.r * cos(u), along: u) t
  ccw(datum.p1, datum.p2, t)
}
";
    // `ax` puts the datum along (2, 1).  Not chosen by eye: at 45° the restart path reflects the
    // point to where the `horizontal_distance` gradient is parallel to the circle's and the home
    // solve has a singular Jacobian.
    let doc = "\
use std
in std.front {
o := point hint((2, 1))
ax := point hint((4, 2))
datum := line(o, ax)
base := circle(center: o) hint(r: 7)
}
w := trace(rim(base, datum, u: 90).t over u in (10, 170))
";
    // `ccw(o, ax, t)` read on the traced point: the datum's direction crossed into o→t.  Taken
    // off the elaborated sketch rather than written out, so that levelling the datum in `doc`
    // changes this reading too — which is what makes the assertion below a real guard.
    let reads_true = |sk: &gcs_core::model::Sketch, t: (f64, f64)| {
        let l = &sk.lines[0];
        let (ax, ay) = sk.point_xy(l.p1 as usize);
        let (bx, by) = sk.point_xy(l.p2 as usize);
        (bx - ax) * (t.1 - ay) - (by - ay) * (t.0 - ax) > 0.0
    };
    for (pred, flip) in [("ccw(datum.p1, datum.p2,", 1.0f64), ("ccw(datum.p2, datum.p1,", -1.0)] {
        let src = format!("{}{doc}", family.replace("ccw(datum.p1, datum.p2,", pred));
        let e = build(&src);
        assert!(
            e.ok(),
            "{pred}: {:?}",
            e.errors().map(|d| (d.code.as_str(), &d.message)).collect::<Vec<_>>()
        );
        // the whole arc, on the component the predicate names: cw is the mirror reading, and
        // picks the bearing on the other side of the centre
        let mut seen = (false, false);
        for u in [10.0f64, 90.0, 170.0] {
            let b = (flip * u).to_radians();
            let want = (2.0 + 7.0 * b.cos(), 1.0 + 7.0 * b.sin());
            let got = e.sketch.curve_point(0, u);
            assert!(
                (got.0 - want.0).abs() < 1e-8 && (got.1 - want.1).abs() < 1e-8,
                "{pred} at u = {u}: rim {want:?}, trace {got:?}",
            );
            match reads_true(&e.sketch, got) {
                true => seen.0 = true,
                false => seen.1 = true,
            }
        }
        // and the branch was carried past the predicate's own truth: had the datum been levelled
        // onto the mirror axis the predicate would read one way for the whole domain, the curve
        // above would still be traced correctly, and this test would guard nothing
        assert_eq!(seen, (true, true), "{pred}: the predicate never flips along the branch");
    }
}

/// An orientation's own mistakes each say what is wrong.
#[test]
fn an_orientations_mistakes_are_named() {
    let cases = [
        ("p := point\n  ccw(c, c.center, p)\n  p coincident c.center", "about points"),
        ("p := point\n  ccw(p, c.center, c.center)\n  p coincident c.center",
         "must be one the block places"),
    ];
    for (body, want) in cases {
        let src = format!(
            "use std\ncomponent b(c: circle, u: Angle) gives (p: point) {{\n  {body}\n}}\nin std.front {{\n\
             o := point hint((0, 0))\nbase := circle(center: o) hint(r: 5)\n}}\nw := trace(b(base).p over u in (0, 1))\n"
        );
        let (prog, errs) = parse(&src);
        assert!(errs.is_empty(), "{want}: {errs:?}");
        let e = elaborate(&prog);
        assert!(!e.ok(), "{want}: elaborated cleanly");
        assert!(
            e.errors().any(|d| d.message.contains(want)),
            "wanted `{want}` in {:?}",
            e.errors().map(|d| &d.message).collect::<Vec<_>>()
        );
    }
}

/// **A whole turn closes a curve only when it comes back.**  The string unwound a whole turn
/// ends a circumference out from where it began: open, so a contact is clamped at its ends.
/// The circle a point on it traces (`rim`) comes back: closed, so a contact wraps.
#[test]
fn a_whole_turn_closes_a_curve_only_when_it_comes_back() {
    let src = DOC.replace("over u in (5, 60)", "over u in (5, 365)")
        + "component rim(c: circle, u: Angle) \
            gives (p: point) {\n  p := point(x: c.center.x + c.r * cos(u), \
           y: c.center.y + c.r * sin(u))\n}\nround := trace(rim(base).p over u in (0, 360))\n\
           half := trace(rim(base).p over u in (0, 180))\n";
    let e = build(&src);
    assert!(e.ok(), "{:?}", e.errors().map(|d| &d.message).collect::<Vec<_>>());
    let closed: Vec<bool> = (0..e.sketch.curves.len()).map(|i| e.sketch.curve_closed(i)).collect();
    assert_eq!(closed, vec![false, false, true, false], "formula, string, round, half");
}

/// Peaucellier's cell, no point of it seeded: the kite's elbows and its two ends are each a pair
/// the rows treat alike, told apart by the predicates alone.
const CELL: &str = "\
use std
use std.place (horizontal)
param arm := 100
param side := 60
param crank := {crank}
component Cell(orbit: circle, datum: line, arm: Length, side: Length, u: Angle) gives (pen: point) {
  b := point
  c := point
  d := point
  pen := point
  swing := line(datum.p2, b)
  b in orbit
  datum angle(u) swing
  datum.p1 distance(arm) c
  datum.p1 distance(arm) d
  b distance(side) c
  b distance(side) d
  pen distance(side) c
  pen distance(side) d
  ccw(datum.p1, b, c)
  ccw(b, datum.p1, d)
  ccw(c, d, pen)
}
in std.front {
  o := point
  q := point hint((crank, 0))
  datum := line(o, q)
  orbit := circle(center: q) hint(r: crank)
  horizontal datum
  radius(crank) orbit
  o in orbit
  fix((0, 0)) o
}
path := trace(Cell(orbit, datum, arm: arm, side: side, u: 90).pen over u in (85, 100))
";

/// **The home solve never folds flat** (#9).  The collapsed cell, `c` on `d` or `pen` on `b`,
/// satisfies every row and puts every predicate on its boundary, and whether a solve from
/// unseeded points came to it turned on the crank's length.  At every length the pen is on the line
/// the inversion draws, `x = (arm² − side²) / (2·crank)` at bearing `u / 2`: the collapsed one
/// traces the crank pin.  Past a crank of 54 the pin crosses `cd`, and the pin itself is the one
/// answer on the side `ccw(c, d, pen)` names, so the lengths stop there.
#[test]
fn an_unseeded_cell_never_folds_flat() {
    for crank in 34..=54 {
        let e = build(&CELL.replace("{crank}", &crank.to_string()));
        assert!(e.ok(), "{:?}", e.errors().map(|d| &d.message).collect::<Vec<_>>());
        for u in [85.0f64, 90.0, 100.0] {
            let x = (100.0 * 100.0 - 60.0 * 60.0) / (2.0 * crank as f64);
            let want = (x, x * (u / 2.0).to_radians().tan());
            let got = e.sketch.curve_point(0, u);
            assert!((got.0 - want.0).hypot(got.1 - want.1) < 1e-7,
                    "crank {crank}, u {u}: {got:?}, the line at {want:?}");
        }
    }
}

/// **A traced body with no home says so** (#46, W121): where the curve starts from, no place of
/// its points meets its relations, or none turned as it states — said once at the trace, on the
/// solved drawing, and never where a home is had, off a drawn instance's pose or the seeds.
#[test]
fn a_traced_body_with_no_home_is_said() {
    let said = |reach: &str, turns: &str, tail: &str| {
        let src = format!("\
unit mm
use std
use std.place (horizontal)
component Knee(o: point, u: Angle) gives (p: point) {{
  e := point hint((o.x + 50mm, o.y))
  d := line(o, e)
  horizontal d
  length(50mm) d
  q := point hint((o.x + 10mm * cos(u), o.y + 10mm * sin(u)))
  r := line(o, q)
  length(10mm) r
  d angle(u) r
  p := point hint((o.x + 30mm, o.y + 5mm))
  q distance({reach}) p
  e distance({reach}) p
{turns}}}
in std.front {{
  o := point
  fix((0, 0)) o
}}
{tail}
");
        let (p, errs) = crate::common::parse(&src);
        assert!(errs.is_empty(), "{errs:?}");
        let mut e = gcs_core::program::elaborate(&p);
        assert!(e.ok(), "{:?}", e.diags);
        assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).settled());
        gcs_core::program::solid_diagnostics(&e.sketch, &e.map, &p).into_iter()
            .filter(|d| d.code.as_str() == "W121")
            .map(|d| (src[d.span.lo as usize..d.span.hi as usize].to_string(), d.message))
            .collect::<Vec<_>>()
    };
    let trace = "path := trace(Knee(o, u: 30deg).p over u in (0deg, 90deg))";
    // |qe| is at least 40, and two reaches of 5 span 10
    assert_eq!(said("5mm", "", trace), [(trace.to_string(), "`path` traces nothing: where it \
        starts from, at u = 30 deg, no place of its points was found that meets its relations"
        .to_string())]);
    let both = said("30mm", "  ccw(q, e, p)\n  ccw(e, q, p)\n", trace);
    assert!(both.len() == 1 && both[0].1.contains("turned against an orientation"), "{both:?}");
    for turns in ["", "  ccw(q, e, p)\n", "  ccw(e, q, p)\n"] {
        assert_eq!(said("30mm", turns, trace), []);
    }
    assert_eq!(said("30mm", "  ccw(q, e, p)\n", "leg := Knee(o, u: 30deg) in std.front\n\
                     path := trace(leg.p over u in (0deg, 90deg))"), []);
}

/// **A curve is drawn as far as its body goes** (#1636): a four-bar's pin traced round the whole turn
/// of a crank that stops at 87.6359°, coupler and rocker in line.  Up to there it is the closed
/// form's; every sample past it stands at the last place the pin came to, where it was left wherever
/// Newton's method had gone, off the rocker's circle.
#[test]
fn a_curve_is_drawn_as_far_as_its_body_goes() {
    let src = "unit mm\nuse std\ncomponent Pin(a: point, d: point, u: Angle) gives (c: point) {\n  \
        b := point hint((a.x + 30mm * cos(u), a.y + 30mm * sin(u)))\n  c := point hint((37, 24))\n  \
        base := line(a, d)\n  crank := line(a, b)\n  a distance(30) b\n  base angle(u) crank\n  \
        b distance(25) c\n  c distance(24) d\n}\n\
        in std.front {\n  a := point\n  d := point\n  fix((0, 0)) a\n  fix((40, 0)) d\n}\n\
        path := trace(Pin(a, d).c over u in (0, 360))\n";
    let mut e = build(src);
    assert!(e.ok(), "{:?}", e.errors().map(|d| &d.message).collect::<Vec<_>>());
    assert!(solve(&mut e.sketch, SolveOpts::default()).success);
    let limit = ((900.0 + 1600.0 - 49.0f64.powi(2)) / 2400.0).acos().to_degrees();
    let poly = e.sketch.curve_polyline(0);
    let n = poly.len() - 1;
    let reached = (limit / 360.0 * n as f64).floor() as usize;
    for (k, &(x, y)) in poly.iter().enumerate() {
        if k <= reached {
            let u = 360.0 * k as f64 / n as f64;
            let c = crate::continuation::closed_c(40.0, 30.0, 25.0, 24.0, u, 1.0).unwrap();
            assert!((x - c.0).hypot(y - c.1) < 1e-6, "at {u}: ({x}, {y}) against {c:?}");
        } else {
            assert_eq!((x, y), poly[n], "sample {k}");
        }
    }
    let end = crate::continuation::closed_c(40.0, 30.0, 25.0, 24.0, limit - 1e-9, 1.0).unwrap();
    assert!((poly[n].0 - end.0).hypot(poly[n].1 - end.1) < 0.05, "{:?} against {end:?}", poly[n]);
}
