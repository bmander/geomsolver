//! **A face of a solid is a set** (§6.9, §6.21, #162 F5, [0.68]): `b0.near`, `b0.far`, a side
//! `b0.ab` and `body.b0.near` name the face, and `boundary(b0.ab.side)` the surface it lies on, made from the
//! solid's own text, so a point is put on one as on any set and a plane lies on one by touching
//! it at its own origin — sketching on a face.  The carrier follows the extents and the profile
//! wherever they move.
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::program::Elaborated;
use gcs_core::solve::{solve, SolveOpts};
use gcs_core::space::{cross, dot};

use crate::common::{at, ent, read, refused};

/// A 40 × 30 rectangle on the front plane (normal −y), a corner held at the origin.
const PROFILE: &str = "use std
use std.solids (cut)\n\
    in std.front {\n  a := point hint((0, 0))\n  b := point hint((40, 0))\n  \
    c := point hint((40, 30))\n  d := point hint((0, 30))\n  ab := line(a, b)\n  \
    bc := line(b, c)\n  cd := line(c, d)\n  da := line(d, a)\n}\n\
    fix((0, 0)) a\nhorizontal ab\nvertical bc\nhorizontal cd\nvertical da\n\
    a distance(40) b\nb distance(30) c\nf0 := face(ab, bc, cd, da)\n";

fn solved(src: &str) -> Elaborated {
    let mut e = read(&format!("{PROFILE}{src}"));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    e
}

/// A point put on a cap stands at the cap's ordinate along the profile's normal (−y here):
/// `from: -d, to: 0` runs behind the profile, so `far` is behind it and `near` is on it.
#[test]
fn a_point_on_a_cap_stands_at_its_ordinate() {
    let y = |sweep: &str, face: &str| {
        let e = solved(&format!("b0 := solid(std.solids.Prism(f0, {sweep}))\n\
                                 m := point hint((5, 3, 5))\n\
                                 m in boundary(b0.{face}.side)\n"));
        at(&e, "m")[1]
    };
    assert!((y("from: -20, to: 0", "far") - 20.0).abs() < 1e-9);
    assert!(y("from: -20, to: 0", "near").abs() < 1e-9);
    assert!((y("from: 5, to: 25", "near") + 25.0).abs() < 1e-9);
    assert!((y("from: 5, to: 25", "far") + 5.0).abs() < 1e-9);
    // the ends written the other way round say no point at all: the prism's set is empty (#737)
    let reversed = "b0 := solid(std.solids.Prism(f0, from: 25, to: 5))";
    refused(&format!("{PROFILE}{reversed}\n"), "E080", "the prism's set is empty", reversed);
}

/// The carrier is written over the solid's own extent, so editing it moves what stands on it.
#[test]
fn the_carrier_follows_the_extent() {
    let doc = "h := 20\nb0 := solid(std.solids.Prism(f0, from: -h, to: 0))\nm := point hint((5, 3, 5))\n\
               m in boundary(b0.far.side)\n";
    assert!((at(&solved(doc), "m")[1] - 20.0).abs() < 1e-9);
    let edited = doc.replace("h := 20", "h := 35");
    assert!((at(&solved(&edited), "m")[1] - 35.0).abs() < 1e-9);
}

/// **Sketching on a face**: a plane touching a cap at its own origin lies on it — its normal
/// the profile's, its origin at the cap — and keeps the freedom to slide and turn there, four,
/// with nothing implied or over.
#[test]
fn a_plane_touching_a_cap_at_its_origin_lies_on_it() {
    let mut e = solved("b0 := solid(std.solids.Prism(f0, from: -20, to: 0))\n\
        v1 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 0, 1))) hint(origin: (10, 18, 10))\n\
        v1.origin in boundary(b0.far.side)\nv1 tangent(at: v1.origin) boundary(b0.far.side)\n");
    let n = e.sketch.basis(ent(&e, "v1").i()).normal();
    assert!(n[0].abs() < 1e-9 && n[2].abs() < 1e-9, "{n:?}");
    assert!((at(&e, "v1.origin")[1] - 20.0).abs() < 1e-9);
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert!(d.implied.is_empty() && d.over.is_empty(), "{:?} {:?}", d.implied, d.over);
    assert_eq!(d.dof, 4, "{:?}", d.warnings);
}

/// A side over a straight edge is the plane through the edge along the profile's normal: the
/// bottom edge `ab` runs along x at z = 0, so a plane on `b0.ab` faces along z.
#[test]
fn a_plane_on_a_side_holds_the_edge_and_the_normal() {
    let mut e = solved("b0 := solid(std.solids.Prism(f0, from: -20, to: 0))\n\
        v1 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0))) hint(origin: (10, 8, 1))\n\
        v1.origin in boundary(b0.ab.side)\nv1 tangent(at: v1.origin) boundary(b0.ab.side)\n");
    let n = e.sketch.basis(ent(&e, "v1").i()).normal();
    assert!(n[0].abs() < 1e-9 && n[1].abs() < 1e-9, "{n:?}");
    assert!(at(&e, "v1.origin")[2].abs() < 1e-9);
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert!(d.implied.is_empty() && d.over.is_empty(), "{:?} {:?}", d.implied, d.over);
    assert_eq!(d.dof, 4, "{:?}", d.warnings);
    // a slanted edge: the side's normal is square to it and to the profile's normal
    let slant = PROFILE.replace("vertical bc\n", "").replace("b distance(30) c\n", "");
    let mut e = read(&format!("{slant}b0 := solid(std.solids.Prism(f0, from: -20, to: 0))\nfix((50, 30)) c\n\
        v1 := plane(u: hint(dir: (0, 0, 1)), v: hint(dir: (0, 1, 0))) hint(origin: (45, 8, 15))\n\
        v1.origin in boundary(b0.bc.side)\nv1 tangent(at: v1.origin) boundary(b0.bc.side)\n"));
    assert!(solve(&mut e.sketch, SolveOpts::default()).success);
    let n = e.sketch.basis(ent(&e, "v1").i()).normal();
    let edge = gcs_core::space::sub(at(&e, "c"), at(&e, "b"));
    assert!(dot(n, edge).abs() < 1e-9 && n[1].abs() < 1e-9, "{n:?}");
    assert!(dot(cross(n, edge), cross(n, edge)) > 1.0);
}

/// Through a body the operand keeps its own name (§6.9 [0.18]), and a solid a feature made a
/// body keeps its own sweep's faces.
#[test]
fn a_face_is_reached_through_bodies() {
    let y = |src: &str| at(&solved(src), "m")[1];
    let stock = "b0 := solid(std.solids.Prism(f0, from: -20, to: 0))\nbody := solid(b0)\nm := point hint((5, 3, 5))\n";
    assert!((y(&format!("{stock}m in boundary(body.b0.far.side)\n")) - 20.0).abs() < 1e-9);
    let cut = "b0 := solid(std.solids.Prism(f0, from: -20, to: 0))\n\
               in std.front {\n  e := point hint((10, 10))\n  r := circle(center: e) hint(r: 3)\n}\n\
               fix((10, 10)) e\nradius(3) r\ng0 := face(r)\nbore := solid(std.solids.Prism(g0, from: -30, to: 0))\n\
               bore cut b0\nm := point hint((5, 3, 5))\nm in boundary(b0.far.side)\n";
    assert!((y(cut) - 20.0).abs() < 1e-9);
}

/// What has no carrier yet is refused at the use, in its words.
#[test]
fn a_face_with_no_carrier_is_refused_where_it_is_named() {
    let src = |s: &str| format!("{PROFILE}b0 := solid(std.solids.Prism(f0, from: -20, to: 0))\nm := point hint((5, 3, 5))\n{s}\n");
    refused(&src("m in boundary(b0.top.side)"), "E040", "names no face", "boundary(b0.top.side)");
    refused(&src("t := solid(std.solids.Through(f0))\nm in boundary(t.near.side)"), "E040",
            "known only once", "boundary(t.near.side)");
    refused(&src("r0 := solid(std.solids.Revolution(f0, about: da))\nm in boundary(r0.end.side)"), "E040",
            "an end of a turn", "boundary(r0.end.side)");
    refused(&src("r0 := solid(std.solids.Revolution(f0, about: da))\nm in boundary(r0.da.side)"), "E040",
            "sweeps nothing", "boundary(r0.da.side)");
    refused(&src("r0 := solid(std.solids.Revolution(f0, about: da))\nm in boundary(r0.top.side)"), "E040",
            "a side for each edge", "boundary(r0.top.side)");
    refused(&src("body := solid(b0)\nm in boundary(body.near.side)"), "E040", "is a body",
            "boundary(body.near.side)");
}

/// **A face is the face** (§6.9 [0.68]): what a point or a plane is drawn on is the surface the
/// face lies on, `boundary(b0.far.side)`, and the face itself, bounded by its edges, is refused there in
/// words that say so — a region's point reads it (`tests/region_faces.rs`).
#[test]
fn a_drawn_point_is_put_on_a_faces_surface() {
    let src = |s: &str| {
        format!("{PROFILE}b0 := solid(std.solids.Prism(f0, from: -20, to: 0))\nm := point hint((5, 3, 5))\n{s}\n")
    };
    refused(&src("m coincident b0.far"), "E040", "`boundary(b0.far.side)`", "b0.far");
    refused(&src("m in boundary(b0.side)"), "E040", "every face of `b0`", "boundary(b0.side)");
}

/// A curved side is no set yet.
#[test]
fn a_curved_side_is_refused() {
    let src = "use std
use std.solids (cut)\nin std.front {\n  o := point hint((0, 0))\n  k := circle(center: o) hint(r: 5)\n}\n\
               fix((0, 0)) o\nradius(5) k\ng0 := face(k)\nb0 := solid(std.solids.Prism(g0, from: -10, to: 0))\n\
               m := point hint((5, 3, 5))\nm in boundary(b0.k.side)\n";
    refused(src, "E040", "curved side", "boundary(b0.k.side)");
}

/// A solid swept from a face written in place has the same faces: `solid(face(ab, …), …)`.
#[test]
fn a_face_written_in_place_is_a_set_too() {
    let inline = PROFILE.replace("f0 := face(ab, bc, cd, da)\n", "");
    let mut e = read(&format!("{inline}b0 := solid(std.solids.Prism(face(ab, bc, cd, da), from: -20, to: 0))\n\
        m := point hint((5, 3, 5))\nm in boundary(b0.far.side)\n\
        q := point hint((5, 3, 25))\nq in boundary(b0.cd.side)\n"));
    assert!(solve(&mut e.sketch, SolveOpts::default()).success);
    assert!((at(&e, "m")[1] - 20.0).abs() < 1e-9);
    assert!((at(&e, "q")[2] - 30.0).abs() < 1e-9);
}

/// How far `q` stands from the z axis, and how far up it.
fn out_and_up(q: [f64; 3]) -> (f64, f64) {
    (q[0].hypot(q[1]), q[2])
}

/// **A revolution's face is a set** (#373): the dimpled ring's torus, through the body the ring is
/// a part of.  A point on it keeps two freedoms, off the front plane, and stands on it still where
/// the ring and its tube are other sizes.
#[test]
fn a_point_on_a_rings_torus_follows_the_ring_and_its_tube() {
    let ring = include_str!("../../examples/solid_dimpled_ring.sv");
    let freedoms = |src: &str| {
        let mut e = read(src);
        assert!(solve(&mut e.sketch, SolveOpts::default()).success);
        let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
        assert!(d.implied.is_empty() && d.over.is_empty(), "{:?} {:?}", d.implied, d.over);
        (d.dof, e)
    };
    let (alone, _) = freedoms(ring);
    let put = format!("{ring}\nq := point hint((25mm, -25mm, 12mm))\n\
                       q in boundary(part.ring.section.side)\n");
    for (r, tube) in [(30., 10.), (42., 7.)] {
        let src = put.replace("ring_r := 30mm", &format!("ring_r := {r}mm"))
            .replace("tube_r := 10mm", &format!("tube_r := {tube}mm"));
        let (dof, e) = freedoms(&src);
        assert_eq!(dof, alone + 2, "a point on a surface has two freedoms");
        let q = at(&e, "q");
        let (out, up) = out_and_up(q);
        assert!(((out - r).hypot(up) - tube).abs() < 1e-8, "{q:?} on a ring of {r} and {tube}");
        assert!(q[1] < -1.0, "off the page: {q:?}");
    }
}

/// What a straight edge turns into: a cylinder where it runs along the axis, a plane where it is
/// square to it, and a cone between, its tip on the axis — each read to its closed form, each
/// carried past the edge's ends, and the profile's own unknowns moved by the point.
#[test]
fn a_straight_edge_turned_is_a_cylinder_a_plane_or_a_cone() {
    // a cup's half section: out 40 along the bottom, up 30, and back to the axis at 50
    let cup = "unit mm\nuse std\nuse std.solids (cut)\nin std.front {\n  a := point\n  b := point hint((40, 0))\n  \
        c := point hint((40, 30))\n  d := point hint((0, 50))\n  ab := line(a, b)\n  bc := line(b, c)\n  \
        cd := line(c, d)\n  da := line(d, a)\n}\nfix((0, 0)) a\nfix((40, 0)) b\nfix((40, 30)) c\n\
        fix((0, 50)) d\nr0 := solid(std.solids.Revolution(face(ab, bc, cd, da), about: da))\n";
    let stand = |edge: &str, seed: &str| {
        let mut e = read(&format!("{cup}q := point hint({seed})\nq in boundary(r0.{edge}.side)\n"));
        assert!(solve(&mut e.sketch, SolveOpts::default()).success);
        let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
        assert_eq!((d.dof, d.over.len()), (2, 0));
        out_and_up(at(&e, "q"))
    };
    assert!((stand("bc", "(20, 25, 70)").0 - 40.).abs() < 1e-9);
    assert!(stand("ab", "(50, 25, 7)").1.abs() < 1e-9);
    let (out, up) = stand("cd", "(10, 18, 30)");
    assert!((up - (50. - 0.5 * out)).abs() < 1e-8, "{out} out, {up} up");

    // the tip free along the axis, and a point held that the cone is to pass through
    let free = cup.replace("fix((0, 50)) d\n", "vertical da\n");
    let mut e = read(&format!("{free}q := point hint((12, 16, 60))\nfix((12, 16, 60)) q\n\
                               q in boundary(r0.cd.side)\n"));
    assert!(solve(&mut e.sketch, SolveOpts::default()).success);
    // out 20 at 60, out 40 at 30: the tip at 90
    assert!((at(&e, "d")[2] - 90.).abs() < 1e-8, "{:?}", at(&e, "d"));
}

/// A half disc turned about its diameter is a ball: the arc's face is the sphere, the centre on
/// the axis — and the axis an `axis` as well as a line, the relation written by hand.
#[test]
fn an_arc_turned_about_its_diameter_is_a_sphere() {
    let ball = "unit mm\nuse std\nuse std.solids (cut)\nin std.front {\n  o := point\n  s := point hint((0, -8))\n  \
        t := point hint((0, 8))\n  up := line(t, s)\n  rim := arc(center: o, start: s, end: t) hint(r: 8)\n}\n\
        fix((0, 0)) o\nfix((0, -8)) s\nfix((0, 8)) t\n";
    let on = |tail: &str| {
        let mut e = read(&format!("{ball}q := point hint((3, 4, 5))\n{tail}\n"));
        assert!(solve(&mut e.sketch, SolveOpts::default()).success);
        let q = at(&e, "q");
        assert!((dot(q, q).sqrt() - 8.).abs() < 1e-8, "{tail}: {q:?}");
    };
    on("b0 := solid(std.solids.Revolution(face(rim, up), about: up))\nq in boundary(b0.rim.side)");
    on("q coincident(about: up) rim");
    on("q coincident(about: std.z) rim");
}

/// A plane touches a turned face as it touches a flat one (#373): its origin on the torus and its
/// normal the torus's there — through the middle of the tube — with the four freedoms a plane on
/// any face keeps.
#[test]
fn a_plane_touches_a_rings_torus() {
    let ring = include_str!("../../examples/solid_dimpled_ring.sv");
    let mut alone = read(ring);
    assert!(solve(&mut alone.sketch, SolveOpts::default()).success);
    let was = diagnose(&mut alone.sketch, DiagnoseOptions::default()).dof;
    let mut e = read(&format!("{ring}\nv1 := plane(u: hint(dir: (1, 0.2, 0)), v: hint(dir: (0, 1, 0.3))) \
        hint(origin: (30, 12, 7))\nv1.origin in boundary(ring.section.side)\n\
        v1 tangent(at: v1.origin) boundary(ring.section.side)\n"));
    assert!(solve(&mut e.sketch, SolveOpts::default()).success);
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, was + 4);
    let (o, n) = (at(&e, "v1.origin"), e.sketch.basis(ent(&e, "v1").i()).normal());
    let (out, up) = out_and_up(o);
    assert!(((out - 30.).hypot(up) - 10.).abs() < 1e-8, "{o:?}");
    let middle = [30. * o[0] / out, 30. * o[1] / out, 0.];
    let arm = [0, 1, 2].map(|k| (o[k] - middle[k]) / 10.);
    assert!((dot(arm, n).abs() - 1.).abs() < 1e-9, "{arm:?} {n:?}");
}

/// **A side is found through what the profile is written over** — a named loop, another
/// component's outline (`outer.loop`, private or not), a hole's loop by its own path — as the
/// solid names it.
#[test]
fn a_side_through_a_loop_and_a_holes_is_a_set() {
    let e = read("use std\nuse std.solids\nuse std.shapes\nin std.top {\n  c := point\n  fix((0mm, 0mm)) c\n  \
        o := std.shapes.CenteredRectangle(c, w: 20mm, h: 10mm)\n  \
        private i := std.shapes.CenteredRectangle(c, w: 6mm, h: 4mm)\n  \
        f := face(o.loop, holes: i.loop)\n}\nb0 := solid(std.solids.Prism(f, from: 0mm, to: 5mm))\n\
        q := point hint((11mm, 2mm, 3mm))\nq in boundary(b0.bc.side)\n\
        t := point hint((2mm, 2mm, 3mm))\nt in boundary(b0.i.loop.bc.side)\n");
    assert!(e.errors().next().is_none(), "{:?}", crate::common::said(&e));
    let mut sk = e.sketch.clone();
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let x = |n: &str| sk.world_point(e.map.ent_named(n).unwrap().i())[0];
    assert!((x("q") - 10.0).abs() < 1e-9 && (x("t") - 3.0).abs() < 1e-9, "{} {}", x("q"), x("t"));
}

const REDUCER: &str = include_str!("../../../docs/lofts/l0/reducer.sv");
const ELBOW: &str = include_str!("../../../docs/lofts/l0/elbow.sv");
const PYRAMID: &str = include_str!("../../../docs/lofts/l0/pyramid.sv");

/// `src` and `more` after it, solved.
fn beside(src: &str, more: &str) -> Elaborated {
    let mut e = read(&format!("{src}\n{more}\n"));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    e
}

/// **What a face family's edge sweeps is a set** (#243, #737): the reducer's side `bc`, half its
/// size from the guide, `12 − 6s` at `40s` along it, so a point on it is `12 − 0.15y` out — and
/// two freedoms are left it, along the edge and from station to station, its number the solve's.
/// Its hole's sides are the loop's they came from.
#[test]
fn a_point_on_a_lofts_side_follows_its_section() {
    for (side, inset) in [("sec.bc", 0.0), ("sec.da", 0.0), ("sec.inner.loop.bc", 2.0)] {
        for y in [4.0, 20.0, 33.0] {
            let e = beside(REDUCER, &format!("q := point hint((9mm, {y}mm, 3mm))\n\
                                              q in boundary(body.{side}.side)\n"));
            let q = at(&e, "q");
            assert!((q[0].abs() - (12.0 - inset - 0.15 * q[1])).abs() < 1e-8, "{side}: {q:?}");
        }
    }
    let plain = crate::common::dof(&mut beside(REDUCER, "").sketch);
    let e = beside(REDUCER, "q := point hint((9mm, 20mm, 3mm))\nq in boundary(body.sec.bc.side)\n");
    assert_eq!(crate::common::dof(&mut e.sketch.clone()) - plain, 2);
}

/// Each use is at a station of its own: a point on two sides is on the edge between them, and
/// held 10 along it the drawing is determined — `12 − 0.15·10` out both ways.
#[test]
fn a_point_on_two_sides_of_a_loft_is_on_their_edge() {
    let e = beside(REDUCER, "q := point hint((11mm, 10mm, 10mm))\nq in boundary(body.sec.bc.side)\n\
                             q in boundary(body.sec.cd.side)\nq distance(10mm, along: v) std.top\n");
    let q = at(&e, "q");
    assert!((q[0].abs() - 10.5).abs() < 1e-8 && (q[2].abs() - 10.5).abs() < 1e-8, "{q:?}");
}

/// A family along an arc, whose number is a place on it alone, and one whose section shrinks to
/// nothing: the elbow's wall is a cylinder about the arc's axis, the pyramid's a plane.
#[test]
fn a_bends_and_a_pyramids_sides_are_sets() {
    let e = beside(ELBOW, "q := point hint((20mm, 12mm, 2mm))\nq in boundary(body.sec.bc.side)\n");
    let (q, c, m) = (at(&e, "q"), at(&e, "turn_center"), at(&e, "entry"));
    let out = |p: [f64; 3]| (p[0] - c[0]).hypot(p[1] - c[1]);
    assert!(((out(q) - out(m)).abs() - 9.0).abs() < 1e-8, "{q:?}");
    let e = beside(PYRAMID, "q := point hint((8mm, 5mm, 1mm))\nq in boundary(pyramid.bc.side)\n");
    let (q, l) = (at(&e, "q"), at(&e, "e"));
    let along = (q[0] * l[0] + q[1] * l[1] + q[2] * l[2]) / l.iter().map(|x| x * x).sum::<f64>();
    let half = 10.0 * (1.0 - along);
    assert!(q.iter().any(|x| (x.abs() - half.abs()).abs() < 1e-8), "{q:?} at {along}");
}

/// **A loft's caps are planes to sketch on**: `start` and `end` where the section stands at the
/// ends of its interval, whatever the drawing makes of them.
#[test]
fn a_plane_lies_on_a_lofts_cap() {
    let e = beside(REDUCER, "v1 := plane\nv1.origin in boundary(body.end.side)\n\
        v1 tangent(at: v1.origin) boundary(body.end.side)\n\
        q := point hint((3mm, 9mm, 3mm))\nq in boundary(body.start.side)\n");
    let n = e.sketch.basis(e.map.ent_named("v1").unwrap().i()).normal();
    assert!((n[1].abs() - 1.0).abs() < 1e-9, "{n:?}");
    assert!((at(&e, "v1.origin")[1] - 40.0).abs() < 1e-9 && at(&e, "q")[1].abs() < 1e-9);
}

/// What a loft's side cannot say yet it says at the use: nothing is read along the family at a
/// point (a tangency), a claim cannot find the station, a name the section has no
/// edge for is refused with the names it has, and over a chain each link's faces are its own.
#[test]
fn what_a_lofts_side_cannot_say_is_refused() {
    let src = |s: &str| format!("{REDUCER}\n{s}\n");
    let along = "nothing is read along the family";
    refused(&src("v1 := plane\nv1 tangent(at: v1.origin) boundary(body.sec.bc.side)"), "E040",
            along, "tangent(at: v1.origin)");
    refused(&src("guide tangent boundary(body.sec.bc.side)"), "E040", along,
            "tangent");
    refused(&src("q := point\nclaim q in boundary(body.sec.bc.side)"), "E040",
            "which a claim cannot add", "boundary(body.sec.bc.side)");
    refused(&src("q := point\nq in boundary(body.sec.zz.side)"), "E040", "here `sec.ab`",
            "boundary(body.sec.zz.side)");
    let pipe = include_str!("../../../docs/lofts/l0/pipe.sv");
    refused(&format!("{pipe}\nq := point\nq in boundary(pipe.w.side)\n"), "E040", "run over a chain",
            "boundary(pipe.w.side)");
}
