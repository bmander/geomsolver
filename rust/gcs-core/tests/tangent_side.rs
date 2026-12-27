//! **Which side a line touches a round on, at its own end** (#904 B6, Solvent 0.312): `l
//! tangent(at: p1, side: left) c` is the tangency at `p1`, one equation, and the orientation that
//! has `c`'s centre on `l`'s left — what a drawing wrote as `ccw(l.p1, l.p2, c.center)`.
use gcs_core::constraints::CKind;
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::solve::{solve, SolveOpts};

use crate::common::{ent, kinds, read, read_solved, refused};

/// A pulley of radius 10 at the origin and one of 4 at (30, 0), and a belt's run between them,
/// from `p` on the first to `q` on the second, its ends seeded at the bottom of each.
fn belt(near: &str, far: &str) -> String {
    format!("unit mm\nuse std\nin std.front {{\n  o := point\n  c := point\n  fix((0, 0)) o\n  \
             fix((30, 0)) c\n  big := circle(center: o)\n  small := circle(center: c)\n  \
             radius(10mm) big\n  radius(4mm) small\n  p := point hint((1, -10))\n  \
             q := point hint((30, -4))\n  p coincident big\n  q coincident small\n  \
             l := line(p, q)\n  l tangent({near}) big\n  l tangent({far}) small\n}}\n")
}

/// The four belts there are, each from the one seed: a centre on the left of the run stands `r`
/// to the left of it, and on the right as far the other way.
#[test]
fn a_side_beside_an_end_picks_the_belt() {
    for (near, a) in [("left", 1.), ("right", -1.)] {
        for (far, b) in [("left", 1.), ("right", -1.)] {
            let src = belt(&format!("at: p1, side: {near}"), &format!("side: {far}, at: p2"));
            let (e, mut sk) = read_solved(&src);
            let ((px, py), (qx, qy)) = (sk.point_xy(ent(&e, "p").i()), sk.point_xy(ent(&e, "q").i()));
            let (dx, dy) = (qx - px, qy - py);
            let gap = |x: f64| (dx * (0. - py) - dy * (x - px)) / dx.hypot(dy);
            assert!((gap(0.) - 10. * a).abs() < 1e-7, "{near} {far}: {}", gap(0.));
            assert!((gap(30.) - 4. * b).abs() < 1e-7, "{near} {far}: {}", gap(30.));
            // one row each, the regular one, and nothing over
            assert_eq!(kinds(&e).iter().filter(|k| **k == CKind::TangentLineCircleAt).count(), 2);
            let d = diagnose(&mut sk, DiagnoseOptions::default());
            assert_eq!((d.dof, d.geometric_dependency), (0, 0), "{near} {far}");
            assert!(d.orientations_violated.is_empty(), "{near} {far}");
        }
    }
}

/// It is what `ccw` and `cw` said, to the bit.
#[test]
fn it_is_the_orientation_a_drawing_wrote() {
    let said = belt("at: p1, side: right", "at: p2, side: left");
    let wrote = belt("at: p1", "at: p2").replace("  l tangent(at: p1) big", "  ccw(l.p2, l.p1, o)\n  \
        ccw(l.p1, l.p2, c)\n  l tangent(at: p1) big");
    let (mut a, mut b) = (read(&said), read(&wrote));
    assert_eq!(a.sketch.orientations, b.sketch.orientations);
    for e in [&mut a, &mut b] {
        assert!(solve(&mut e.sketch, SolveOpts::default()).success);
    }
    assert_eq!(crate::common::bits(&a.sketch), crate::common::bits(&b.sketch));
}

/// A component takes the side it is drawn on.
#[test]
fn a_component_hands_its_side_on() {
    let src = "unit mm\nuse std\ncomponent Run(s: Side) {\n  in std.front {\n    o := point\n    \
               fix((0, 0)) o\n    k := circle(center: o)\n    radius(10mm) k\n    \
               p := point hint((3, 9))\n    q := point\n    fix((30, 0)) q\n    p coincident k\n    \
               l := line(p, q)\n    l tangent(at: p1, side: s) k\n  }\n}\n\
               a := Run(s: left)\nb := Run(s: right)\n";
    let (e, sk) = read_solved(src);
    let up = |n: &str| sk.point_xy(ent(&e, n).i()).1;
    assert!(up("a.p") < -1. && up("b.p") > 1., "{} {}", up("a.p"), up("b.p"));
}

#[test]
fn what_it_cannot_say_is_refused_at_the_key() {
    refused(&belt("at: p1, side: up", "at: p2"), "E040", "`side", "side");
    let claimed = belt("at: p1", "at: p2").replace("  l tangent(at: p2)", "  claim l tangent(at: p2, side: left)");
    refused(&claimed, "E040", "chooses a root", "side");
}
