//! **A button drops a datum** (#162 F1): a free plane or axis, constrained to what is selected —
//! through a point, along a line, square to a plane, where two planes meet — each relation an
//! ordinary statement, the whole one splice, seeded off the drawing so the first solve lands on
//! the answer meant.  `edit::add_datum`'s table, row by row: the text, and the geometry solved.

use gcs_core::edit::{self, Kind};
use gcs_core::model::{EntKind, Sketch};
use gcs_core::program::Elaborated;
use gcs_core::solve;
use crate::common::read as build;

/// On the front: `a` at the origin, `m` and `b` along x, `c` at (30, 40) — in space (30, 0, 40)
/// — with `ab` along x and a circle `k`; `s` in space at (10, 20, 30); and an axis `t` along y
/// through (10, 0, 0), where it crosses `ab`.
const DRAWN: &str = "unit mm\nuse std\nin std.front {\n\
    a := point hint((0, 0))\nm := point hint((15, 0))\nb := point hint((30, 0))\n\
    c := point hint((30, 40))\nab := line(a, b)\nk := circle(center: c) hint(r: 5)\n\
    fix((0, 0)) a\nfix((15, 0)) m\nfix((30, 0)) b\nfix((30, 40)) c\nfix(r == 5) k\n}\n\
    s := point hint((10, 20, 30))\nfix((10, 20, 30)) s\n\
    t := axis hint(dir: (0, 1, 0))\nfix(dir == (0, 1, 0), origin == (10, 0, 0)) t\n";

/// Drop a datum over the drawing, and the document it makes, solved.
fn drop(kind: EntKind, from: &[&str], current: Option<&str>) -> (String, Elaborated) {
    let e = build(DRAWN);
    let from: Vec<String> = from.iter().map(|n| n.to_string()).collect();
    let out = edit::add_datum(&e, &e.sketch, kind, &from, current, None);
    assert_eq!(out.refused, None, "{from:?}");
    assert_eq!(out.kind, Kind::Structural);
    let mut next = build(&out.text);
    assert!(solve::solve(&mut next.sketch, Default::default()).success, "{}", out.text);
    (out.text, next)
}

fn refused(kind: EntKind, from: &[&str]) -> String {
    let e = build(DRAWN);
    let from: Vec<String> = from.iter().map(|n| n.to_string()).collect();
    let out = edit::add_datum(&e, &e.sketch, kind, &from, Some("std.front"), None);
    assert_eq!(out.text, e.program.text());
    out.refused.unwrap_or_else(|| panic!("{from:?} is not refused"))
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn len(a: [f64; 3]) -> f64 { dot(a, a).sqrt() }
/// Alike either way along.
fn along(a: [f64; 3], b: [f64; 3]) -> bool { len(cross(a, b)) < 1e-7 * len(a) * len(b) }

fn point(e: &Elaborated, n: &str) -> [f64; 3] {
    e.sketch.world_point(e.map.ent_named(n).unwrap().i())
}

/// A plane's normal and origin, solved.
fn plane(e: &Elaborated, n: &str) -> ([f64; 3], [f64; 3]) {
    let b = e.sketch.basis(e.map.ent_named(n).unwrap().i());
    (b.normal(), b.o)
}

/// An axis's direction and its place, solved.
fn axis(e: &Elaborated, n: &str) -> ([f64; 3], [f64; 3]) {
    let sk: &Sketch = &e.sketch;
    let ax = &sk.axes[e.map.ent_named(n).unwrap().i()];
    (ax.d.map(|q| sk.params[q as usize].value), ax.a.map(|q| sk.params[q as usize].value))
}

fn on_plane(e: &Elaborated, pl: &str, x: [f64; 3]) -> bool {
    let (n, o) = plane(e, pl);
    dot(sub(x, o), n).abs() < 1e-7
}

fn on_axis(e: &Elaborated, ax: &str, x: [f64; 3]) -> bool {
    let (d, a) = axis(e, ax);
    len(cross(sub(x, a), d)) < 1e-7
}

#[test]
fn a_plane_dropped_on_nothing_is_free_and_set_off_the_one_being_drawn_on() {
    let (text, e) = drop(EntKind::Frame, &[], Some("std.front"));
    assert!(text.contains("v0 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 0, 1))) hint(origin: (0, "),
        "{text}");
    let (n, o) = plane(&e, "v0");
    assert!(along(n, [0.0, 1.0, 0.0]) && o[1].abs() > 1.0, "{n:?} {o:?}");
}

#[test]
fn a_plane_through_a_point_and_square_to_a_ray() {
    let (text, e) = drop(EntKind::Frame, &["c"], Some("std.top"));
    assert!(text.contains("v0 coincident c\n"), "{text}");
    assert!(on_plane(&e, "v0", point(&e, "c")));
    // square to an axis, said outright
    let (text, e) = drop(EntKind::Frame, &["s", "t"], None);
    assert!(text.contains("v0 coincident s\nt perpendicular v0\n"), "{text}");
    assert!(on_plane(&e, "v0", point(&e, "s")) && along(plane(&e, "v0").0, [0.0, 1.0, 0.0]));
    // square to a drawn line, by standing square to both the plane's own axes
    let (text, e) = drop(EntKind::Frame, &["s", "ab"], None);
    assert!(text.contains("v0 coincident s\nab perpendicular v0.u\nab perpendicular v0.v\n"), "{text}");
    assert!(on_plane(&e, "v0", point(&e, "s")) && along(plane(&e, "v0").0, [1.0, 0.0, 0.0]));
}

#[test]
fn a_plane_holds_two_rays_or_three_points() {
    let (text, e) = drop(EntKind::Frame, &["ab", "t"], None);
    assert!(text.contains("ab coincident v0\nt coincident v0\n"), "{text}");
    assert!(along(plane(&e, "v0").0, [0.0, 0.0, 1.0]));
    assert!(on_plane(&e, "v0", point(&e, "b")));
    let (text, e) = drop(EntKind::Frame, &["a", "b", "s"], None);
    assert!(text.contains("v0 coincident a\nv0 coincident b\nv0 coincident s\n"), "{text}");
    for p in ["a", "b", "s"] {
        assert!(on_plane(&e, "v0", point(&e, p)), "{p}");
    }
}

/// An offset plane (#162 F5): parallel, and as far off as it is set, said — so the number is
/// there to size.
#[test]
fn a_plane_from_a_plane_is_parallel_and_set_off_by_a_stated_distance() {
    let (text, e) = drop(EntKind::Frame, &["std.top"], None);
    assert!(text.contains("v0 parallel std.top\n"), "{text}");
    let d: f64 = text.split("std.top distance(").nth(1).and_then(|t| t.split(") v0\n").next())
        .and_then(|t| t.parse().ok()).unwrap_or_else(|| panic!("no distance stated\n{text}"));
    let (n, o) = plane(&e, "v0");
    assert!(along(n, [0.0, 0.0, 1.0]) && (o[2] - d).abs() < 1e-9 && d > 1.0, "{n:?} {o:?} {d}");
}

/// A 40 × 30 block on the front plane (normal −y), 20 deep behind it.
const BLOCK: &str = "use std
use std.solids\nin std.front {\n  a := point hint((0, 0))\n  b := point hint((40, 0))\n\
    c := point hint((40, 30))\n  d := point hint((0, 30))\n  ab := line(a, b)\n\
    bc := line(b, c)\n  cd := line(c, d)\n  da := line(d, a)\n}\n\
    fix((0, 0)) a\nfix((40, 0)) b\nfix((40, 30)) c\nfix((0, 30)) d\n\
    f0 := face(ab, bc, cd, da)\nb0 := solid(std.solids.Prism(f0, from: -20, to: 0))\n";

/// Sketch on `face` of the block where the eye's ray met it, and the document it makes, solved.
fn on_face(face: &str, at: Option<[f64; 3]>) -> (String, Elaborated) {
    let mut e = build(BLOCK);
    assert!(solve::solve(&mut e.sketch, Default::default()).success);
    let b0 = e.map.ent_named("b0").unwrap().i();
    let out = edit::sketch_on_face(&e, &e.sketch, b0, face, at, None);
    assert_eq!(out.refused, None, "{face}");
    assert_eq!(out.kind, Kind::Structural);
    let mut next = build(&out.text);
    assert!(solve::solve(&mut next.sketch, Default::default()).success, "{}", out.text);
    (out.text, next)
}

/// **Sketch on a face** (#162 F5): a plane lying on the face, its origin where the eye's ray met
/// the face, said as the set the face is — and found lying there afterwards, so a second sketch
/// on the face is drawn on it.
#[test]
fn sketching_on_a_cap_writes_a_plane_touching_it_where_it_was_clicked() {
    let (text, e) = on_face("b0.far", Some([10.0, 23.0, 12.0]));
    assert!(text.contains("v0 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 0, 1))) \
                           hint(origin: (10, 20, 12))\n"), "{text}");
    assert!(text.ends_with("v0.origin in boundary(b0.far.side)\n\
                            v0 tangent(at: v0.origin) boundary(b0.far.side)\n"), "{text}");
    let (n, o) = plane(&e, "v0");
    assert!(along(n, [0.0, 1.0, 0.0]) && (o[1] - 20.0).abs() < 1e-9, "{n:?} {o:?}");
    let b0 = e.map.ent_named("b0").unwrap().i();
    assert_eq!(edit::face_plane(&e, &e.sketch, b0, "b0.far").as_deref(), Some("v0"));
    // the cap on the profile is the profile's own plane
    assert_eq!(edit::face_plane(&e, &e.sketch, b0, "b0.near").as_deref(), Some("std.front"));
    assert_eq!(edit::face_plane(&e, &e.sketch, b0, "b0.cd"), None);
}

/// A side is the plane through its edge along the profile's normal; with no click the sketch
/// starts at the side's middle.
#[test]
fn sketching_on_a_side_starts_at_its_middle() {
    let (text, e) = on_face("b0.cd", None);
    assert!(text.contains("hint(origin: (20, 10, 30))"), "{text}");
    let (n, o) = plane(&e, "v0");
    assert!(along(n, [0.0, 0.0, 1.0]) && (o[2] - 30.0).abs() < 1e-9, "{n:?} {o:?}");
}

/// A cup turned about the upright through the origin: a foot (`base`, a flat), a leaning side
/// (`side`, a cone) and a round lip (`lip`, a torus).
const CUP: &str = "use std
use std.solids\nin std.front {\n  o := point hint((0, 0))\n  e := point hint((20, 0))\n\
    g := point hint((26, 30))\n  k := point hint((23, 30))\n  h := point hint((20, 30))\n\
    i := point hint((0, 30))\n  base := line(o, e)\n  side := line(e, g)\n\
    lip := arc(center: k, start: g, end: h)\n  top := line(h, i)\n  up := line(i, o)\n}\n\
    fix((0, 0)) o\nfix((20, 0)) e\nfix((26, 30)) g\nfix((23, 30)) k\nfix((20, 30)) h\n\
    fix((0, 30)) i\n\
    cup := solid(std.solids.Revolution(face(base, side, lip, top, up), about: up))\n";

/// Sketch on `face` of `src`'s solid at `at`: the plane written, as the gesture seeded it and as
/// it solves, its origin and its normal each.
fn touching(src: &str, solid: &str, face: &str, at: Option<[f64; 3]>)
    -> (String, [([f64; 3], [f64; 3]); 2]) {
    let mut e = build(src);
    assert!(solve::solve(&mut e.sketch, Default::default()).success);
    let s = e.map.ent_named(solid).unwrap().i();
    let out = edit::sketch_on_face(&e, &e.sketch, s, face, at, None);
    assert_eq!(out.refused, None, "{face}");
    let mut next = build(&out.text);
    let seeded = plane(&next, "v0");
    assert!(solve::solve(&mut next.sketch, Default::default()).success, "{}", out.text);
    assert_eq!(edit::face_plane(&next, &next.sketch, s, face), None,
               "a plane touching {face} is not one lying on it");
    (out.text, [seeded, plane(&next, "v0")])
}

/// **Sketch on a revolution's face** (#162 F5): the plane touches it where the eye's ray met it, facing
/// out of it, and the drawing it is seeded in already holds it there, so the solve moves nothing.
#[test]
fn sketching_on_a_turned_face_writes_the_plane_touching_it_where_it_was_clicked() {
    let r = 0.5f64.sqrt();
    // a cone leaning 6 out over 30 up, seen off the profile's plane
    let lean = 6f64.hypot(30.);
    let slope = [30. / lean, -6. / lean];
    let on_cone = |z: f64| 20. + z / 5.;
    let cases: [(&str, &str, &str, [f64; 3], [f64; 3], [f64; 3]); 2] = [
        (CUP, "cup", "cup.side", [0., on_cone(10.), 10.], [0., on_cone(10.), 10.],
         [0., slope[0], slope[1]]),
        (CUP, "cup", "cup.lip", [-23. - 3.1 * r, 0., 30. + 3.1 * r],
         [-23. - 3. * r, 0., 30. + 3. * r], [-r, 0., r]),
    ];
    for (src, solid, face, at, o, n) in cases {
        let (text, planes) = touching(src, solid, face, Some(at));
        assert!(text.ends_with(&format!("v0.origin in boundary({face}.side)\n\
                                         v0 tangent(at: v0.origin) boundary({face}.side)\n")), "{text}");
        for (normal, origin) in planes {
            assert!(len(sub(origin, o)) < 1e-6, "{face}: {origin:?}, not {o:?}");
            assert!(len(sub(normal, n)) < 1e-6, "{face}: {normal:?}, not {n:?}");
        }
    }
}

/// **Sketch on a prism's round side** (#162): over an arc bowing out of the profile, over one bowing
/// into it and round a hole, touching it where it was clicked and facing out of the material; with
/// no click at the middle of the edge, half way along the prism.
#[test]
fn sketching_on_a_prisms_round_side_writes_the_plane_touching_it() {
    let plate = "use std\nuse std.solids\nin std.front {\n  a := point hint((0, 0))\n  \
        b := point hint((40, 0))\n  c := point hint((40, 20))\n  d := point hint((0, 20))\n  \
        m := point hint((40, 10))\n  n := point hint((0, 10))\n  o := point hint((20, 10))\n  \
        ab := line(a, b)\n  nose := arc(center: m, start: b, end: c)\n  cd := line(c, d)\n  \
        notch := arc(center: n, start: a, end: d)\n  bore := circle(center: o) hint(r: 5)\n}\n\
        fix((0, 0)) a\nfix((40, 0)) b\nfix((40, 20)) c\nfix((0, 20)) d\nfix((20, 10)) o\n\
        a distance(40, along: u) m\na distance(0, along: u) n\nradius(5) bore\n\
        b0 := solid(std.solids.Prism(face(ab, nose, cd, notch, holes: bore), from: -8, to: 0))\n";
    let r = 0.5f64.sqrt();
    type Case = (&'static str, Option<[f64; 3]>, [f64; 3], [f64; 3]);
    let cases: [Case; 4] = [
        ("b0.nose", Some([40. + 10.2 * r, 3., 10. + 10.2 * r]),
         [40. + 10. * r, 3., 10. + 10. * r], [r, 0., r]),
        ("b0.nose", None, [50., 4., 10.], [1., 0., 0.]),
        ("b0.notch", Some([10.1, 2., 10.]), [10., 2., 10.], [-1., 0., 0.]),
        ("b0.bore", Some([20., 6., 15.1]), [20., 6., 15.], [0., 0., -1.]),
    ];
    for (face, at, o, n) in cases {
        let (text, planes) = touching(plate, "b0", face, at);
        assert!(text.ends_with(&format!("v0.origin in boundary({face}.side)\n\
                                         v0 tangent(at: v0.origin) boundary({face}.side)\n")), "{text}");
        for (normal, origin) in planes {
            assert!(len(sub(origin, o)) < 1e-6, "{face}: {origin:?}, not {o:?}");
            assert!(len(sub(normal, n)) < 1e-6, "{face}: {normal:?}, not {n:?}");
        }
    }
}

/// **Sketch on a side over a spline, on what one sweeps about an axis, and on a drafted round
/// side**
/// (#162): each touched where it was clicked, facing out of the material, and seeded already there.
#[test]
fn sketching_on_a_curved_wall_writes_the_plane_touching_it() {
    let lens = "unit mm\nuse std\nuse std.solids\nin std.front {\n  k0 := point\n  k1 := point\n  \
        k2 := point\n  k3 := point\n  s := spline(k0, k1, k2, k3)\n  base := line(k3, k0)\n}\n\
        fix((10, 0)) k0\nfix((18, 10)) k1\nfix((18, 20)) k2\nfix((10, 30)) k3\n";
    // the spline's middle: x = (10 + 3·18 + 3·18 + 10) / 8 = 16, z = 15, running straight up
    let wall = format!("{lens}b0 := solid(std.solids.Prism(face(s, base), from: 0, to: 20))\n");
    let ring = format!("{lens}b0 := solid(std.solids.Revolution(face(s, base), about: std.z))\n");
    let peg = "unit mm\nuse std\nuse std.solids\nin std.front {\n  o := point\n  \
        k := circle(center: o) hint(r: 10)\n}\nfix((0, 0)) o\nradius(10) k\n\
        b0 := solid(std.solids.Drafted(face(k), from: 0, to: 20, draft: 5deg))\n";
    let (sin, cos) = 5f64.to_radians().sin_cos();
    let at = 10. - 8. * sin / cos;
    type Case<'a> = (&'a str, &'a str, Option<[f64; 3]>, [f64; 3], [f64; 3]);
    let cases: [Case; 6] = [
        (&wall, "b0.s", Some([16., -7., 15.]), [16., -7., 15.], [1., 0., 0.]),
        (&wall, "b0.s", None, [16., -10., 15.], [1., 0., 0.]),
        (&ring, "b0.s", Some([0., 16., 15.]), [0., 16., 15.], [0., 1., 0.]),
        (&ring, "b0.s", None, [-16., 0., 15.], [-1., 0., 0.]),
        (peg, "b0.k", Some([0., -8., at]), [0., -8., at], [0., -sin, cos]),
        (peg, "b0.k", None, [10. - 10. * sin / cos, -10., 0.], [cos, -sin, 0.]),
    ];
    for (src, face, click, o, n) in cases {
        let (text, planes) = touching(src, "b0", face, click);
        assert!(text.ends_with(&format!("v0.origin in boundary({face}.side)\n\
                                         v0 tangent(at: v0.origin) boundary({face}.side)\n")), "{text}");
        for (normal, origin) in planes {
            assert!(len(sub(origin, o)) < 1e-6, "{face}: {origin:?}, not {o:?}");
            assert!(len(sub(normal, n)) < 1e-6, "{face}: {normal:?}, not {n:?}");
        }
    }
    let why = unsketched(&wall.replace("Prism(face(s, base), from: 0, to: 20)",
        "Drafted(face(s, base), from: 0, to: 20, draft: 5deg)"), "b0", "b0.s");
    assert!(why.contains("a side over a spline drafted"), "{why}");
}

/// With no click the plane stands at the face's middle — half the way round a turn, half the way
/// along its edge — and a line square to the axis sweeps a flat, whose plane is found again.
#[test]
fn a_turned_flat_is_a_plane_and_a_curved_face_is_touched_at_its_middle() {
    let (_, planes) = touching(CUP, "cup", "cup.side", None);
    assert!(len(sub(planes[1].1, [-23., 0., 15.])) < 1e-6, "{planes:?}");
    let mut e = build(CUP);
    assert!(solve::solve(&mut e.sketch, Default::default()).success);
    let cup = e.map.ent_named("cup").unwrap().i();
    let out = edit::sketch_on_face(&e, &e.sketch, cup, "cup.base", Some([0., 7., 0.]), None);
    assert_eq!(out.refused, None);
    let mut next = build(&out.text);
    assert!(solve::solve(&mut next.sketch, Default::default()).success, "{}", out.text);
    assert!(along(plane(&next, "v0").0, [0., 0., 1.]));
    assert!(len(sub(plane(&next, "v0").1, [0., 7., 0.])) < 1e-6);
    // `std.top` already lies on it, and is what a sketch there is drawn on
    assert_eq!(edit::face_plane(&e, &e.sketch, cup, "cup.base").as_deref(), Some("std.top"));
}

/// Sketch on the flat face `face` of `src`'s solid at `at`: the plane's origin and normal as it
/// solves, the plane found lying on the face from then on.
fn lying(src: &str, solid: &str, face: &str, at: Option<[f64; 3]>) -> ([f64; 3], [f64; 3]) {
    let mut e = build(src);
    assert!(solve::solve(&mut e.sketch, Default::default()).success);
    let s = e.map.ent_named(solid).unwrap().i();
    let out = edit::sketch_on_face(&e, &e.sketch, s, face, at, None);
    assert_eq!(out.refused, None, "{face}");
    assert!(out.text.ends_with(&format!("v0.origin in boundary({face}.side)\n\
                                         v0 tangent(at: v0.origin) boundary({face}.side)\n")), "{}", out.text);
    let mut next = build(&out.text);
    assert!(solve::solve(&mut next.sketch, Default::default()).success, "{}", out.text);
    let (n, o) = plane(&next, "v0");
    assert_eq!(edit::face_plane(&next, &next.sketch, s, face).as_deref(), Some("v0"), "{face}");
    (o, n)
}

/// Why a sketch on `face` of `src`'s solid is refused.
fn unsketched(src: &str, solid: &str, face: &str) -> String {
    let mut e = build(src);
    assert!(solve::solve(&mut e.sketch, Default::default()).success);
    let s = e.map.ent_named(solid).unwrap().i();
    let out = edit::sketch_on_face(&e, &e.sketch, s, face, None, None);
    assert_eq!(out.text, e.program.text());
    out.refused.unwrap_or_else(|| panic!("{face} was sketched on"))
}

/// **Sketch on the cut of a partial turn** (#162): the far end is the profile's plane turned as far
/// as the solid goes, whichever way, and the near one the profile's own plane.
#[test]
fn sketching_on_the_end_of_a_turn_lies_where_the_turn_stops() {
    // `up` runs down the page, so a turn right-handed about it carries +x to −y
    for (turn, end) in [("to: 90deg", -1.), ("from: -90deg, to: 0deg", 1.), ("to: 270deg", 1.)] {
        let part = CUP.replace("about: up)", &format!("about: up, {turn})"));
        let (o, n) = lying(&part, "cup", "cup.end", Some([0.2, end * 10., 15.]));
        assert!(len(sub(o, [0., end * 10., 15.])) < 1e-6, "{turn}: {o:?}");
        assert!(along(n, [1., 0., 0.]), "{turn}: {n:?}");
        // with no click, somewhere on the cut itself
        let (o, _) = lying(&part, "cup", "cup.end", None);
        assert!(o[1] * end > 5. && o[1] * end < 20. && o[2] > 5. && o[2] < 25., "{turn}: {o:?}");
        let mut e = build(&part);
        assert!(solve::solve(&mut e.sketch, Default::default()).success);
        let cup = e.map.ent_named("cup").unwrap().i();
        assert_eq!(edit::face_plane(&e, &e.sketch, cup, "cup.start").as_deref(), Some("std.front"));
    }
    assert!(unsketched(CUP, "cup", "cup.end").contains("a whole turn stops nowhere"));
}

/// **Sketch on a drafted side** (#162), which leans into the material as it leaves the face's plane,
/// a hole's into the metal round it; one either side of that plane is two planes, and refused.
#[test]
fn sketching_on_a_drafted_side_leans_with_it() {
    let tan = 10f64.to_radians().tan();
    let holed = BLOCK.replace("}\nfix((0, 0)) a", "  p := point hint((10, 10))\n  \
        q := point hint((20, 10))\n  r := point hint((20, 20))\n  pq := line(p, q)\n  \
        qr := line(q, r)\n  rp := line(r, p)\n  slot := face(pq, qr, rp)\n}\nfix((0, 0)) a\n\
        fix((10, 10)) p\nfix((20, 10)) q\nfix((20, 20)) r");
    let drafted = |ends: &str| holed.replace("std.solids.Prism(f0, from: -20, to: 0)",
        &format!("std.solids.Drafted(face(ab, bc, cd, da, holes: slot), {ends}, draft: 10deg)"));
    // the ordinate runs along the front plane's normal, −y
    for (ends, y) in [("from: -20, to: 0", 5.), ("from: 0, to: 20", -5.)] {
        let part = drafted(ends);
        let (x, z) = (40. - 5. * tan, 10. - 5. * tan);
        let (o, n) = lying(&part, "b0", "b0.bc", Some([x, y, 12.]));
        assert!(len(sub(o, [x, y, 12.])) < 1e-6, "{ends}: {o:?}");
        assert!(along(n, [1., tan * y.signum(), 0.]), "{ends}: {n:?}");
        let (o, n) = lying(&part, "b0", "b0.slot.pq", Some([15., y, z]));
        assert!(len(sub(o, [15., y, z])) < 1e-6, "{ends}: {o:?}");
        assert!(along(n, [0., tan * y.signum(), 1.]), "{ends}: {n:?}");
    }
    let why = unsketched(&drafted("from: -5, to: 5"), "b0", "b0.bc");
    assert!(why.contains("two planes under one name"), "{why}");
}

/// **Sketch on a loft's ends** (#162), on the plane its section stands in there, at the section's
/// middle with no click.
#[test]
fn sketching_on_a_lofts_end_lies_where_its_section_stands() {
    let loft = include_str!("../../../docs/lofts/l0/reducer.sv");
    let (o, n) = lying(loft, "body", "body.end", Some([3., 40., 2.]));
    assert!(len(sub(o, [3., 40., 2.])) < 1e-6 && along(n, [0., 1., 0.]), "{o:?} {n:?}");
    let (o, n) = lying(loft, "body", "body.end", None);
    assert!(len(sub(o, [0., 40., 0.])) < 1e-6 && along(n, [0., 1., 0.]), "{o:?} {n:?}");
}

/// **Sketch on a loft's wall** (#1576): the plane touches it where it is clicked, or at the middle
/// of the wall with no click, facing out of the material — a hole's wall facing into the hole.
#[test]
fn sketching_on_a_lofts_wall_touches_where_it_is_clicked() {
    let loft = include_str!("../../../docs/lofts/l0/reducer.sv");
    let mut e = build(loft);
    assert!(solve::solve(&mut e.sketch, Default::default()).success);
    let s = e.map.ent_named("body").unwrap().i();
    let l = (1.0f64 + 0.15 * 0.15).sqrt();
    for (face, half, way) in [("body.sec.bc", 12.0, 1.0), ("body.sec.inner.loop.bc", 10.0, -1.0)] {
        for click in [Some(10.0), None] {
            let y = click.unwrap_or(20.0);
            let x = -(half - 0.15 * y);
            let on = click.map(|_| [x, y, 2.0]);
            let out = edit::sketch_on_face(&e, &e.sketch, s, face, on, None);
            assert_eq!(out.refused, None, "{face}");
            let mut next = build(&out.text);
            assert!(solve::solve(&mut next.sketch, Default::default()).success, "{}", out.text);
            let (n, o) = plane(&next, "v0");
            assert!(len(sub(o, on.unwrap_or([x, y, 0.0]))) < 1e-6, "{face} {on:?}: {o:?}");
            assert!(len(sub(n, [-way / l, way * 0.15 / l, 0.0])) < 1e-6, "{face} {on:?}: {n:?}");
        }
    }
}

/// On the wall of a loft along a chain, on whichever link is clicked (#1576): facing out of the
/// pipe, 4 round its path.
#[test]
fn sketching_on_a_pipes_wall_touches_the_link_that_is_clicked() {
    let mut e = build(include_str!("../../../docs/lofts/l0/pipe.sv"));
    assert!(solve::solve(&mut e.sketch, Default::default()).success);
    let s = e.map.ent_named("pipe").unwrap().i();
    // where the path runs nearest a point: the first line, the second bend, the last line
    type Foot = fn([f64; 3]) -> [f64; 3];
    let bend: Foot = |p| {
        let d = [p[0] - 20., p[1] - 45.];
        let r = d[0].hypot(d[1]);
        [20. + 25. * d[0] / r, 45. + 25. * d[1] / r, 0.]
    };
    let half = 20. + 29. * 0.5f64.sqrt();
    let clicks: [([f64; 3], Foot); 3] = [([10., -4., 0.], |p| [p[0], 0., 0.]),
                                         ([half, half + 25., 0.], bend),
                                         ([10., 74., 0.], |p| [p[0], 70., 0.])];
    for (on, foot) in clicks {
        let drawn = edit::sketch_on_face(&e, &e.sketch, s, "pipe.k", Some(on), None);
        assert_eq!(drawn.refused, None, "{on:?}");
        let mut next = build(&drawn.text);
        assert!(solve::solve(&mut next.sketch, Default::default()).success, "{}", drawn.text);
        let (n, o) = plane(&next, "v0");
        // (a click is taken to the pipe's facets)
        assert!(len(sub(o, on)) < 0.3, "{on:?}: {o:?}");
        assert!(len(sub(sub(o, foot(o)), n.map(|x| 4. * x))) < 1e-6, "{on:?}: {o:?} {n:?}");
    }
}

#[test]
fn a_face_with_nothing_to_sketch_on_is_refused() {
    let e = build(BLOCK);
    let b0 = e.map.ent_named("b0").unwrap().i();
    let out = edit::sketch_on_face(&e, &e.sketch, b0, "b0.top", None, None);
    assert!(out.refused.is_some_and(|m| m.contains("names no face")));
    assert_eq!(out.text, e.program.text());
}

#[test]
fn an_axis_dropped_on_nothing_or_a_point_stands_square_to_the_plane_drawn_on() {
    let (text, e) = drop(EntKind::Axis, &[], Some("std.front"));
    assert!(text.contains("x0 := axis hint(dir: (0, -1, 0), origin: ("), "{text}");
    assert!(along(axis(&e, "x0").0, [0.0, 1.0, 0.0]));
    let (text, e) = drop(EntKind::Axis, &["c"], Some("std.front"));
    assert!(text.contains("c coincident x0\n"), "{text}");
    assert!(on_axis(&e, "x0", point(&e, "c")) && along(axis(&e, "x0").0, [0.0, 1.0, 0.0]));
}

#[test]
fn an_axis_through_two_points_or_along_a_line() {
    let (text, e) = drop(EntKind::Axis, &["a", "c"], None);
    assert!(text.contains("x0 := axis hint(dir: (0.6, 0, 0.8))\na coincident x0\nc coincident x0\n"),
        "{text}");
    assert!(on_axis(&e, "x0", point(&e, "a")) && on_axis(&e, "x0", point(&e, "c")));
    let (text, e) = drop(EntKind::Axis, &["ab"], None);
    assert!(text.contains("x0 := axis hint(dir: (1, 0, 0))\nab coincident x0\n"), "{text}");
    assert!(on_axis(&e, "x0", point(&e, "m")));
}

#[test]
fn an_axis_from_planes_is_a_normal_or_where_two_meet() {
    let (text, e) = drop(EntKind::Axis, &["s", "std.top"], None);
    assert!(text.contains("s coincident x0\nx0 perpendicular std.top\n"), "{text}");
    assert!(on_axis(&e, "x0", point(&e, "s")) && along(axis(&e, "x0").0, [0.0, 0.0, 1.0]));
    let (text, e) = drop(EntKind::Axis, &["std.top"], None);
    assert!(text.contains("x0 perpendicular std.top\nstd.top.origin coincident x0\n"), "{text}");
    assert!(on_axis(&e, "x0", [0.0, 0.0, 0.0]));
    let (text, e) = drop(EntKind::Axis, &["std.front", "std.side"], None);
    assert!(text.contains("x0 coincident std.front\nx0 coincident std.side\n"), "{text}");
    let (d, _) = axis(&e, "x0");
    assert!(along(d, [0.0, 0.0, 1.0]) && on_axis(&e, "x0", [0.0, 0.0, 7.0]), "{d:?}");
}

#[test]
fn a_selection_no_rule_takes_or_that_says_nothing_is_refused_with_the_cause() {
    assert!(refused(EntKind::Axis, &["a", "a"]).contains("one place"));
    assert!(refused(EntKind::Frame, &["a", "m", "b"]).contains("on a line"));
    assert!(refused(EntKind::Axis, &["std.front", "std.front"]).contains("parallel"));
    assert!(refused(EntKind::Frame, &["k"]).contains("does not place"));
    assert!(refused(EntKind::Axis, &["a", "b", "c"]).contains("an axis is dropped"));
    assert!(refused(EntKind::Frame, &["nothing"]).contains("nothing in this drawing"));
}

/// The user's sketch (#170): a plane through a free point, square to the line from the front's
/// origin to it.  Dragging the point carries the plane — through the point, square to the line —
/// at every frame.
#[test]
fn dragging_a_point_carries_a_plane_held_to_it() {
    use gcs_core::decompose::PlanDrag;
    let src = "use std\np0 := point hint((0.235, 0.18)) in std.front\n\
        l0 := line(std.front.origin, p0) in std.front\n\
        v0 := plane(u: hint(dir: (-0.608, 0, 0.794)), v: hint(dir: (0, -1, 0))) \
        hint(origin: (0.235, 0, 0.18))\np0 coincident v0\nl0 perpendicular v0.u\n\
        l0 perpendicular v0.v\n";
    let mut e = build(src);
    assert!(solve::solve(&mut e.sketch, Default::default()).success);
    let p = e.map.ent_named("p0").unwrap().i();
    let (x0, y0) = e.sketch.point_xy(p);
    let mut drag = PlanDrag::new(&e.sketch, p, x0, y0, None, 0.05);
    for k in 1..=10 {
        let (x, y) = (x0 + 0.1 * k as f64, y0 + 0.05 * k as f64);
        let res = drag.move_to(&mut e.sketch, None, x, y);
        assert!(res.success, "frame {k}: {res:?}");
        let at = e.sketch.point_xy(p);
        assert!((at.0 - x).hypot(at.1 - y) < 1e-6, "frame {k}: the point lags the cursor: {at:?}");
        let world = e.sketch.world_point(p);
        assert!(on_plane(&e, "v0", world), "frame {k}: the plane stayed behind");
        assert!(along(plane(&e, "v0").0, world), "frame {k}: the plane is not square to the line");
    }
    drag.end();
}

/// **A point on a face** (#373): put where the eye's ray met it, held to the face as the set it is
/// — a flat side, and the torus of a ring reached through the body it is a part of — and a face
/// that is no set yet refused with the document as it was.
#[test]
fn a_point_put_on_a_face_is_held_to_it() {
    let put = |src: &str, face: &str, at: [f64; 3]| {
        let e = build(src);
        let out = edit::point_on_face(&e, face, at, None);
        assert_eq!(out.refused, None, "{face}");
        let mut next = build(&out.text);
        assert!(solve::solve(&mut next.sketch, Default::default()).success, "{}", out.text);
        let q = point(&next, &out.names[0]);
        (out.text, out.names[0].clone(), q)
    };
    let (text, name, q) = put(BLOCK, "b0.cd", [10.0, 7.0, 30.4]);
    assert!(text.ends_with(&format!("{name} := point hint((10, 7, 30.4))\n\
                                     {name} in boundary(b0.cd.side)\n")), "{text}");
    assert!((q[2] - 30.0).abs() < 1e-9, "{q:?}");

    let ring = include_str!("../../examples/solid_dimpled_ring.sv");
    let (text, name, q) = put(ring, "part.ring.section", [20.0, -21.0, 9.9]);
    assert!(text.contains(&format!("{name} in boundary(part.ring.section.side)\n")), "{text}");
    assert!(((q[0].hypot(q[1]) - 30.0).hypot(q[2]) - 10.0).abs() < 1e-8, "{q:?}");

    let e = build(BLOCK);
    let out = edit::point_on_face(&e, "b0.top", [0.0; 3], None);
    assert!(out.refused.is_some_and(|m| m.contains("names no face")));
    assert_eq!(out.text, e.program.text());
}

/// **A sketch on the end of a loft along a spline stays where it is clicked**: the end's station
/// starts on its path, where it is stated. Started where its points were scattered, the solve
/// swung it into place and carried the sketch 0.15 mm along.
#[test]
fn sketching_on_a_splines_loft_end_stays_where_it_is_clicked() {
    let loft = include_str!("../../../docs/lofts/l0/reducer.sv").replace("guide := line(entry, exit)
  vertical guide
  length(length) guide", "p1 := point
  fix((0mm, 15mm)) p1
  p2 := point
  fix((10mm, 30mm)) p2
  fix((10mm, 45mm)) exit
  guide := spline(entry, p1, p2, exit)");
    let (o, n) = lying(&loft, "body", "body.end", Some([13., 45., 2.]));
    assert!(len(sub(o, [13., 45., 2.])) < 1e-6 && along(n, [0., 1., 0.]), "{o:?} {n:?}");
}
