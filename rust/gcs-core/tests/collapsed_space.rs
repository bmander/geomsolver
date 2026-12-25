//! **A line of no length is square to nothing in space either** (#496): `perpendicular` and
//! `parallel` written across views lower to `Perpendicular3` and `Parallel3`, whose rows read the
//! two lines' unit directions — `â·b̂` and `(â × b̂)·e_k` — so, like the words in a view (#479),
//! they hold at a line whose ends are together whatever the other line, and so does a point on a
//! line in space, a line along a plane's normal and a line touching a round at a point of it
//! across planes (`TangentCircleAt3`, #521).  Which lines a row reads so was a hand list
//! that named the words in a view only, and such a figure was reported solved; the list is now
//! exhaustive over the kinds (`Constraint::direction_lines`), and the solve fails `COLLAPSED`,
//! the relations named (`Diagnosis::collapsed`).
use gcs_core::constraints::CKind;
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::solve::{solve, SolveOpts, COLLAPSED};

use crate::common::read;

/// A line in the side view held where it stands, and one in the front view seeded with a length
/// (a line in space with none is refused where it is written) whose ends the solve brings
/// together at a point: `la` ends with no direction.
const HELD: &str = "unit mm\nuse std\n\
                    in std.side {\n  lb := line(hint((0, 0)), hint((10, 5)))\n  \
                    fix((0, 0)) lb.p1\n  fix((10, 5)) lb.p2\n}\n\
                    in std.front {\n  la := line(hint((3, 4)), hint((8, 6)))\n  \
                    fix((3, 4)) la.p1\n  la.p2 coincident la.p1\n}\n";

/// Every statement holds on the collapsed line, so the solve ends there with nowhere else to
/// go: it fails, never solved, and the one relation reading `la` by direction is named —
/// whichever word in space it is.
#[test]
fn a_line_held_at_a_point_is_not_square_in_space() {
    for (stmt, kind) in [
        ("la perpendicular lb", CKind::Perpendicular3),
        ("la parallel lb", CKind::Parallel3),
        ("lb parallel la", CKind::Parallel3),
        ("lb.p2 coincident la", CKind::PointOnLine3),
        ("la perpendicular std.side", CKind::LinePerpendicularPlane),
    ] {
        let mut e = read(&format!("{HELD}{stmt}\n"));
        let kinds: Vec<CKind> = e.sketch.user_constraints().iter().map(|c| c.kind).collect();
        assert!(kinds.contains(&kind), "{stmt}: {kinds:?}");
        let r = solve(&mut e.sketch, SolveOpts::default());
        assert!(!r.success && r.status == COLLAPSED, "{stmt}: {r:?}");
        let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
        assert_eq!(d.collapsed.len(), 1, "{stmt}: {d:?}");
    }
}

/// **Nor does it lie along another** (#904 B5): `la coincident lb` across views (`LineOnLine3`)
/// reads its first line's direction, so a line held at a point *of* `lb`, where nothing else
/// fights, ends `COLLAPSED` with the relation named.  Written second its ends are held to `lb`,
/// which has a direction, and are on it: no row holds for want of one.  With a length it lies
/// along `lb` either way.
#[test]
fn a_line_held_at_a_point_is_not_along_another_in_space() {
    let drawn = |second: &str| format!("unit mm\nuse std\n\
        in std.side {{\n  lb := line(hint((0, 0)), hint((0, 10)))\n  fix((0, 0)) lb.p1\n  \
        fix((0, 10)) lb.p2\n}}\nin std.front {{\n  la := line(hint((0, 4)), hint((1, 6)))\n  \
        fix((0, 4)) la.p1\n  {second}\n}}\n");
    for (stmt, ends) in [("la coincident lb", false), ("la coincident lb", true),
                         ("lb coincident la", true)] {
        let mut e = read(&format!("{}{stmt}\n", drawn(if ends { "length(3mm) la" }
                                                      else { "la.p2 coincident la.p1" })));
        assert!(e.sketch.user_constraints().iter().any(|c| c.kind == CKind::LineOnLine3), "{stmt}");
        let r = solve(&mut e.sketch, SolveOpts::default());
        let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
        if ends {
            assert!(r.success && d.collapsed.is_empty(), "{stmt}: {r:?} {d:?}");
        } else {
            assert!(!r.success && r.status == COLLAPSED, "{stmt}: {r:?}");
            assert_eq!(d.collapsed.len(), 1, "{stmt}: {d:?}");
        }
    }
    let mut e = read(&format!("{}lb coincident la\n", drawn("la.p2 coincident la.p1")));
    assert!(solve(&mut e.sketch, SolveOpts::default()).success);
}

/// The controls: a line of the front view with a length, one end held, square to the side
/// view's line and along a vertical one, solves as it did, nothing collapsed.
#[test]
fn a_line_with_a_length_is_still_square_in_space() {
    let free = "unit mm\nuse std\n\
                in std.side {\n  lb := line(hint((0, 0)), hint((10, 5)))\n  \
                lv := line(hint((20, 0)), hint((20, 10)))\n  fix((0, 0)) lb.p1\n  \
                fix((10, 5)) lb.p2\n  fix((20, 0)) lv.p1\n  fix((20, 10)) lv.p2\n}\n\
                in std.front {\n  la := line(hint((0, 0)), hint((7, 3)))\n  \
                fix((0, 0)) la.p1\n  length(10mm) la\n}\n";
    for stmt in ["la perpendicular lb", "la parallel lv"] {
        let mut e = read(&format!("{free}{stmt}\n"));
        let r = solve(&mut e.sketch, SolveOpts::default());
        assert!(r.success, "{stmt}: {r:?}");
        let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
        assert!(d.collapsed.is_empty(), "{stmt}: {d:?}");
    }
}

/// **A tangency at a contact in space is no tangency along a line of no length** (#521):
/// `k tangent(at: p) la` across planes (`TangentCircleAt3`) reads the line's unit direction
/// `d̂ = (B − A)/|B − A|` (`r̂·d̂` and `n̂·d̂`, degree 0), so a line held at a point ends
/// `COLLAPSED` with the tangency named, while a line with a length solves.
#[test]
fn a_line_held_at_a_point_is_not_tangent_in_space() {
    let collapsed = "unit mm\nuse std\n\
                     in std.side {\n  c := point\n  fix((0, 0)) c\n  \
                     p := point\n  fix((0, 5)) p\n  k := circle(center: c)\n  \
                     p coincident k\n}\n\
                     in std.front {\n  la := line(hint((3, 4)), hint((8, 6)))\n  \
                     fix((3, 4)) la.p1\n  la.p2 coincident la.p1\n}\n\
                     k tangent(at: p) la\n";
    let mut e = read(collapsed);
    let kinds: Vec<CKind> = e.sketch.user_constraints().iter().map(|c| c.kind).collect();
    assert!(kinds.contains(&CKind::TangentCircleAt3), "{kinds:?}");
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(!r.success && r.status == COLLAPSED, "{r:?}");
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert_eq!(d.collapsed.len(), 1, "{d:?}");

    let control = "unit mm\nuse std\n\
                   in std.side {\n  c := point\n  fix((0, 0)) c\n  \
                   p := point hint((2, 4))\n  k := circle(center: c)\n  \
                   radius(5mm) k\n  p coincident k\n}\n\
                   in std.front {\n  la := line(hint((0, 0)), hint((1, 9)))\n  \
                   fix((0, 0)) la.p1\n  length(10mm) la\n}\n\
                   k tangent(at: p) la\n";
    let mut e = read(control);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{r:?}");
    // what was solved is the tangency: the line keeps its length, runs square to the radius at
    // `p` and lies in the circle's plane, `std.side`, whose normal is `x`
    let at = |n: &str| e.sketch.world_point(e.map.ent_named(n).unwrap().i());
    let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let (d, r) = (sub(at("la.p2"), at("la.p1")), sub(at("p"), at("c")));
    let (len, rad) = (dot(d, d).sqrt(), dot(r, r).sqrt());
    assert!((len - 10.0).abs() <= 1e-9, "the line is {len} long");
    assert!((rad - 5.0).abs() <= 1e-9, "the radius is {rad}");
    assert!((dot(r, d) / (rad * len)).abs() <= 1e-9, "not square to the radius: {r:?} {d:?}");
    assert!((d[0] / len).abs() <= 1e-9, "not in the circle's plane: {d:?}");
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert!(d.collapsed.is_empty(), "{d:?}");
}
