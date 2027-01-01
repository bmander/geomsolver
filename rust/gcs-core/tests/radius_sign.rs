//! A radius is a length: no document solve ends on a negative one (`System::positive`).

use crate::common::build;
use gcs_core::diagnose::{diagnose, summary, DiagnoseOptions, State};
use gcs_core::model::Sketch;
use gcs_core::newton::Method;
use gcs_core::solve::{solve, SolveOpts};

fn radii(sk: &Sketch) -> Vec<f64> {
    sk.circles.iter().map(|c| c.radius).chain(sk.arcs.iter().map(|a| a.radius))
        .map(|r| sk.params[r as usize].value).collect()
}

const HEAD: &str = "unit mm
use std
use std.place (horizontal)
in std.front {
  a := fix((0, 0)) point
  b := fix((3mm, 4mm)) point
  p := fix((0mm, 9mm)) point
  q := fix((9mm, 9mm)) point
  c := point hint((20, 3))
  l := line(p, q)
}
";

/// **Two circles that touch from outside do, from every start**: `k` through a fixed point, `j`
/// touching it, their radii started from 0.05 to 190.  Solved squared, `|c1 − c2|² = (r1 + r2)²`, 13
/// of these 60 ended with a radius negative and said *solved*, and in 12 one circle stood inside
/// the other.
#[test]
fn circles_touch_from_outside_whatever_their_radii_start_at() {
    for i in 0..60 {
        let h = 0.05 * 1.15f64.powi(i);
        let e = build(&format!("{HEAD}k := circle(center: a) hint(r: {h:.4})
j := circle(center: c) hint(r: {h:.4})
b coincident k
k tangent j
q coincident j
horizontal line(b, c)
"));
        let mut sk = e.sketch.clone();
        assert!(solve(&mut sk, SolveOpts::default()).settled(), "from {h}");
        let (r, c) = (radii(&sk), sk.point_xy(sk.circles[1].center as usize));
        assert!(r.iter().all(|r| *r > 0.0), "from {h}: {r:?}");
        assert!((r[0] - 5.0).abs() < 1e-6, "from {h}: {r:?}");
        assert!((c.0.hypot(c.1) - r[0] - r[1]).abs() < 1e-6, "from {h}: {r:?} at {c:?}");
        assert!(((c.0 - 9.0).hypot(c.1 - 9.0) - r[1]).abs() < 1e-6, "from {h}: {r:?} at {c:?}");
    }
}

/// **A circle met only by a negative radius does not solve, and says so**: `k` about `a`, which
/// stands right of `l`, held to touch it from the left.  Its radius came out −9 and the drawing
/// said *solved*.
#[test]
fn a_side_no_circle_is_on_is_refused_by_name() {
    for h in [0.1, 3.0, 9.0, 40.0] {
        let e = build(&format!("{HEAD}k := circle(center: a) hint(r: {h})\nl tangent(side: left) k\n"));
        let mut sk = e.sketch.clone();
        assert!(!solve(&mut sk, SolveOpts::default()).success, "from {h}: {:?}", radii(&sk));
        let d = diagnose(&mut sk, DiagnoseOptions::default());
        assert!(summary(&d).contains("CONFLICT — met only by a length below nothing"),
                "{}", summary(&d));
        assert_eq!(d.negative.len(), 1);
        assert_eq!(d.out_of_reach[0].1,
                   "the solve meets it only with a radius of -9mm, and no radius is negative");
    }
    let e = build(&format!("{HEAD}k := circle(center: a) hint(r: 3)\nl tangent(side: right) k\n"));
    let mut sk = e.sketch.clone();
    assert!(solve(&mut sk, SolveOpts::default()).settled());
    assert!((radii(&sk)[0] - 9.0).abs() < 1e-9);
}

/// **A tangency that names no side is met on either** ([0.361]): the circle stays on the side it is
/// started on, a held centre is touched from every start, and the statement is written back as it
/// was.  Left out, the side was `left`: this circle came to a radius of −9 and said *solved*.
#[test]
fn a_tangency_that_names_no_side_is_met_on_the_one_it_starts_on() {
    for h in [0.1, 3.0, 9.0, 40.0] {
        let src = format!("{HEAD}k := circle(center: a) hint(r: {h})\nl tangent k\n");
        let e = build(&src);
        let mut sk = e.sketch.clone();
        assert!(solve(&mut sk, SolveOpts::default()).settled(), "from {h}");
        assert!((radii(&sk)[0] - 9.0).abs() < 1e-9, "from {h}: {:?}", radii(&sk));
        // `c` alone is loose
        assert_eq!(diagnose(&mut sk, DiagnoseOptions::default()).dof, 2);
    }
    for (y, side, want) in [(3.0, "", 7.0), (15.0, "", 11.0), (3.0, "(side: left)", 11.0),
                            (15.0, "(side: right)", 7.0)] {
        let e = build(&format!("{HEAD}k := circle(center: c)\nfix(r == 2mm) k\n\
                                l tangent{side} k\np distance(4mm, along: u) c\n")
            .replace("hint((20, 3))", &format!("hint((4, {y}))")));
        let mut sk = e.sketch.clone();
        assert!(solve(&mut sk, SolveOpts::default()).settled(), "{side} from {y}");
        let at = sk.point_xy(sk.circles[0].center as usize).1;
        assert!((at - want).abs() < 1e-9, "{side} from {y}: {at}");
        // and through the plan, which places the circle in closed form
        let mut sk = e.sketch.clone();
        let mut plan = gcs_core::decompose::PlanSolver::new(&sk, false);
        let r = plan.solve(&mut sk, 1e-9, true, Method::DogLeg);
        assert!(r.success, "{side} from {y}");
        let at = sk.point_xy(sk.circles[0].center as usize).1;
        assert!((at - want).abs() < 1e-7, "{side} from {y}, planned: {at}");
    }
}

/// **Where only the number was wrong it alone is changed**: a circle through a point, and an arc
/// about a centre its ends place, started at a negative radius.
#[test]
fn a_radius_whose_sign_no_row_reads_is_turned() {
    let e = build(&format!("{HEAD}k := circle(center: a)
b coincident k
in std.front {{
  o := fix((30mm, 0mm)) point
  s := fix((34mm, 3mm)) point
  t := point hint((27, 4))
  m := arc(center: o, start: s, end: t)
  s distance(-7mm, along: u) t
}}
"));
    let mut sk = e.sketch.clone();
    for r in sk.circles.iter().map(|c| c.radius).chain(sk.arcs.iter().map(|a| a.radius))
        .collect::<Vec<_>>() {
        sk.params[r as usize].value = -5.0;
    }
    let end = sk.arcs[0].end as usize;
    let r = solve(&mut sk, SolveOpts::default());
    assert!(r.settled());
    assert!(radii(&sk).iter().all(|r| (r - 5.0).abs() < 1e-9), "{:?}", radii(&sk));
    let (x, y) = sk.point_xy(end);
    assert!(((x - 30.0).hypot(y) - 5.0).abs() < 1e-9);
}

/// `k` through the origin, its centre on the line `x = 0`, touching the line `x = 3`: the centre is
/// always 3 mm to the line's **left**, so `r = 3` and it stands at `(0, ±3)`.  Held to the right it
/// was *solved* at `r = −3` with nothing said: it is a conflict that names the tangency.  With no
/// side said it is found from a start on either.
#[test]
fn a_circle_that_only_touches_on_the_other_side_is_said() {
    let doc = |side: &str, x: f64| format!(
        "unit mm\nuse std\nin std.front {{\n a := fix((0,0)) point\n b := fix((3mm,-5mm)) point\n \
         b2 := fix((3mm,9mm)) point\n w := line(b, b2)\n q := fix((0mm,3mm)) point\n \
         c := point hint(({x},3))\n k := circle(center: c)\n a coincident k\n \
         w tangent{side} k\n c level(u) q\n}}\n");
    for x in [6.0, 1.0] {
        let mut e = crate::common::build(&doc("(side: right)", x));
        let r = solve(&mut e.sketch, SolveOpts::default());
        assert!(!r.settled(), "from {x}: {} at {:?}", r.outcome(), radii(&e.sketch));
        let d = diagnose(&mut e.sketch, DiagnoseOptions { settled: false, ..Default::default() });
        assert_eq!(d.status, State::Conflict, "from {x}: {}", summary(&d));
        let said = format!("{:?}", d.out_of_reach);
        assert!(said.contains("no radius is negative"), "from {x}: {said}");
        for side in ["(side: left)", ""] {
            let mut e = crate::common::build(&doc(side, x));
            let r = solve(&mut e.sketch, SolveOpts::default());
            assert!(r.settled(), "`w tangent{side} k` from {x}: {}", r.outcome());
            assert!((radii(&e.sketch)[0] - 3.0).abs() < 1e-9, "{side} from {x}");
        }
    }
}
