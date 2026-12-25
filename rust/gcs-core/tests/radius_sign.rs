//! A radius is a length: no document solve ends on a negative one (`System::positive`).

use crate::common::build;
use gcs_core::diagnose::{diagnose, summary, DiagnoseOptions};
use gcs_core::model::Sketch;
use gcs_core::solve::{solve, SolveOpts};

fn radii(sk: &Sketch) -> Vec<f64> {
    sk.circles.iter().map(|c| c.radius).chain(sk.arcs.iter().map(|a| a.radius))
        .map(|r| sk.params[r as usize].value).collect()
}

const HEAD: &str = "unit mm
use std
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
  s distance(7mm, along: left) t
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
