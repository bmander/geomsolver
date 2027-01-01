//! **A face of a solid is a set** (§6.9, §6.21, #162 F5, [0.68]): `b0.near`, `b0.far`, a side
//! `b0.ab` and `body.b0.near` name the face, and `boundary(b0.ab.side)` the surface it lies on, made from the
//! solid's own text, so a point is put on one as on any set and a plane lies on one by touching
//! it at its own origin — sketching on a face.  The carrier follows the extents and the profile
//! wherever they move.
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::model::{EntKind, EntRef};
use gcs_core::program::Elaborated;
use gcs_core::solve::{solve, SolveOpts};
use gcs_core::space::{cross, distance, dot};

use crate::common::{at, ent, read, refused};

/// A 40 × 30 rectangle on the front plane (normal −y), a corner held at the origin.
const PROFILE: &str = "use std
use std.place (horizontal, vertical)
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
    // a whole turn stops nowhere, however it is written
    for turn in ["", ", to: 360deg", ", from: -360deg, to: 0deg"] {
        for end in ["start", "end"] {
            refused(&src(&format!("r0 := solid(std.solids.Revolution(f0, about: da{turn}))\n\
                                   m in boundary(r0.{end}.side)")), "E040",
                    "stops nowhere", &format!("boundary(r0.{end}.side)"));
        }
    }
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

/// A half section in the front plane, its corners held, and a spline up its outer side.
const TURNED: &str = "unit mm\nuse std\nuse std.sets\nuse std.solids\nin std.front {\n  a := point\n  \
    b := point hint((10, 0))\n  c := point hint((14, 3))\n  d := point hint((9, 7))\n  \
    e := point hint((12, 12))\n  f := point hint((0, 12))\n  ab := line(a, b)\n  \
    s := spline(b, c, d, e)\n  ef := line(e, f)\n  fa := line(f, a)\n}\n\
    fix((0, 0)) a\nfix((10, 0)) b\nfix((14, 3)) c\nfix((9, 7)) d\nfix((12, 12)) e\n\
    fix((0, 12)) f\nsec := face(ab, s, ef, fa)\n";

/// `src` solved, with the freedoms it keeps and nothing in it said twice.
fn free(src: &str) -> (i64, Elaborated) {
    let mut e = read(src);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}\n{src}", r.message);
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert!(d.implied.is_empty() && d.over.is_empty(), "{:?} {:?}\n{src}", d.implied, d.over);
    (d.dof, e)
}

/// How far round the z axis from the front plane's +x `q` stands, in degrees.
fn round(q: [f64; 3]) -> f64 {
    q[1].atan2(q[0]).to_degrees()
}

/// **The ends of a partial turn are sets** (#373): `start` the plane the face is drawn in, and
/// `end` where it stands turned — either way round, past a half turn, about a line of the drawing
/// or an axis, by a number the document names.  A point on one keeps two freedoms.
#[test]
fn a_point_on_an_end_of_a_turn_stands_where_the_face_stops() {
    let axis = "in std.front {\n  t0 := point hint((0, 0))\n  t1 := point hint((0, 20))\n  \
                up := line(t0, t1)\n}\nfix((0, 0)) t0\nfix((0, 20)) t1\n";
    for (about, turn, end, stands) in [
        ("std.z", "to: 70deg", "start", 0.),
        ("std.z", "to: 70deg", "end", 70.),
        ("std.z", "from: -70deg, to: 0deg", "start", 0.),
        ("std.z", "from: -70deg, to: 0deg", "end", -70.),
        ("std.z", "to: 160deg", "end", 160.),
        ("std.z", "to: 200deg", "end", 200.),
        ("std.z", "to: opened", "end", 90.),
        ("up", "to: 70deg", "end", 70.),
    ] {
        let (sin, cos) = f64::to_radians(stands + 12.).sin_cos();
        let (dof, e) = free(&format!("opened := 90deg\n{TURNED}{axis}\
            r0 := solid(std.solids.Revolution(sec, about: {about}, {turn}))\n\
            q := point hint(({}, {}, 5))\nq in boundary(r0.{end}.side)\n", 8. * cos, 8. * sin)
            .replacen("opened := 90deg\nunit mm\n", "unit mm\nopened := 90deg\n", 1));
        assert_eq!(dof, 2, "{turn}, {end}");
        let off = (round(at(&e, "q")) - stands).rem_euclid(180.);
        assert!(off.min(180. - off) < 1e-7, "{about}, {turn}, {end}: {:?}", at(&e, "q"));
    }
}

/// A plane touching a turn's end at its own origin lies on it: a sketch on the cut.
#[test]
fn a_plane_lies_on_the_end_of_a_turn() {
    let (dof, e) = free(&format!("{TURNED}r0 := solid(std.solids.Revolution(sec, about: std.z, to: 70deg))\n\
        v1 := plane(u: hint(dir: (0.3, 0.9, 0)), v: hint(dir: (0, 0, 1))) hint(origin: (4, 11, 1))\n\
        v1.origin in boundary(r0.end.side)\nv1 tangent(at: v1.origin) boundary(r0.end.side)\n"));
    assert_eq!(dof, 4, "as on any face: where on it, and how its axes turn");
    let n = e.sketch.basis(ent(&e, "v1").i()).normal();
    let (sin, cos) = 70f64.to_radians().sin_cos();
    assert!((dot(n, [-sin, cos, 0.]).abs() - 1.).abs() < 1e-9, "{n:?}");
    assert!((round(at(&e, "v1.origin")) - 70.).abs() < 1e-7);
}

/// **What a spline turned sweeps is a set** (#373): a point on it stands as far out as the spline
/// does at its height, and round the axis as it likes.
#[test]
fn a_point_on_what_a_spline_sweeps_stands_out_as_the_spline_does() {
    for q0 in [[5., 11., 5.], [-8., -7., 8.], [0.5, 13., 2.]] {
        let seed = format!("({}, {}, {})", q0[0], q0[1], q0[2]);
        let (dof, e) = free(&format!("{TURNED}r0 := solid(std.solids.Revolution(sec, about: std.z))\n\
            q := point hint({seed})\nq in boundary(r0.s.side)\n"));
        assert_eq!(dof, 2, "{seed}");
        let (out, up) = out_and_up(at(&e, "q"));
        assert!(distance(at(&e, "q"), q0) < 3., "{seed} was drawn beside it: {:?}", at(&e, "q"));
        // the same height on the spline itself, in the plane it is drawn in
        let (_, f) = free(&format!("{TURNED}in std.front {{\n  m := point hint(({out}, {up}))\n}}\n\
            m coincident s\na distance({up}, along: v) m\n"));
        assert!((at(&f, "m")[0] - out).abs() < 1e-6, "{seed}: {out} out at {up}, {:?}", at(&f, "m"));
    }
}

/// **A prism's curved sides are sets** (#737): what a circle, an arc and a spline carried square
/// to their plane sweep, wherever along the prism the point is.
#[test]
fn a_point_on_a_curved_side_is_on_the_curve_carried() {
    let disc = "unit mm\nuse std\nuse std.sets\nuse std.solids\nin std.front {\n  o := point\n  \
        k := circle(center: o) hint(r: 5)\n}\nfix((0, 0)) o\nradius(5) k\n\
        b0 := solid(std.solids.Prism(face(k), from: -10, to: 0))\n";
    let (dof, e) = free(&format!("{disc}m := point hint((4, 3.5, 3))\nm in boundary(b0.k.side)\n"));
    assert_eq!(dof, 2);
    let m = at(&e, "m");
    assert!((m[0].hypot(m[2]) - 5.).abs() < 1e-9 && m[1] > 1., "{m:?}");

    let (dof, e) = free(&format!("{TURNED}b0 := solid(std.solids.Prism(sec, from: 0, to: 6))\n\
        q := point hint((11, -4, 6))\nq in boundary(b0.s.side)\n"));
    assert_eq!(dof, 2);
    let q = at(&e, "q");
    assert!(distance(q, [11., -4., 6.]) < 3., "it was drawn beside it: {q:?}");
    let (_, f) = free(&format!("{TURNED}in std.front {{\n  m := point hint(({}, {}))\n}}\n\
        m coincident s\na distance({}, along: v) m\n", q[0], q[2], q[2]));
    assert!((at(&f, "m")[0] - q[0]).abs() < 1e-6, "{q:?} {:?}", at(&f, "m"));
}

/// **A prism's side over a circle or an arc is one set** (#162): the cylinder about the edge's
/// centre, a hole's as well, wherever the centre stands and whichever way the prism runs.  A plane
/// touches it and keeps the four freedoms one on a cylinder has: along it, round it, and its two
/// directions turned within it; and it is claimed of.
#[test]
fn a_plane_touches_a_prisms_round_side() {
    let plate = "unit mm\nuse std\nuse std.sets\nuse std.solids\nin std.front {\n  a := point\n  \
        b := point hint((40, 0))\n  c := point hint((40, 20))\n  d := point hint((0, 20))\n  \
        m := point hint((35, 10))\n  o := point hint((15, 10))\n  ab := line(a, b)\n  \
        nose := arc(center: m, start: b, end: c)\n  cd := line(c, d)\n  da := line(d, a)\n  \
        bore := circle(center: o) hint(r: 5)\n}\nfix((0, 0)) a\nfix((40, 0)) b\nfix((40, 20)) c\n\
        fix((0, 20)) d\na distance(36, along: u) m\nfix((15, 10)) o\nradius(5) bore\n\
        b0 := solid(std.solids.Prism(face(ab, nose, cd, da, holes: bore), from: -8, to: 4))\n";
    let was = free(plate).0;
    for (side, centre, r, seed) in [("nose", [36., 10.], 116f64.sqrt(), [44., 3., 17.]),
                                    ("bore", [15., 10.], 5., [12., -1., 14.])] {
        let set = format!("boundary(b0.{side}.side)");
        let (dof, e) = free(&format!("{plate}q := point hint(({}, {}, {}))\nq in {set}\n",
                                     seed[0], seed[1], seed[2]));
        assert_eq!(dof, was + 2, "{side}");
        let out = |q: [f64; 3]| [q[0] - centre[0], q[2] - centre[1]];
        let q = out(at(&e, "q"));
        assert!((q[0].hypot(q[1]) - r).abs() < 1e-9, "{side}: {q:?}");
        assert!(distance(at(&e, "q"), seed) < 3., "{side}: drawn beside it, {:?}", at(&e, "q"));

        let (dof, e) = free(&format!("{plate}v1 := plane(u: hint(dir: (0.1, 1, 0)), \
            v: hint(dir: ({}, 0.2, {}))) hint(origin: ({}, {}, {}))\nv1.origin in {set}\n\
            v1 tangent(at: v1.origin) {set}\n", -(seed[2] - centre[1]), seed[0] - centre[0],
            seed[0], seed[1], seed[2]));
        assert_eq!(dof, was + 4, "{side}: along it, round it, and its two directions within it");
        let (o, n) = (out(at(&e, "v1.origin")), e.sketch.basis(ent(&e, "v1").i()).normal());
        assert!((o[0].hypot(o[1]) - r).abs() < 1e-9, "{side}: {o:?}");
        assert!(((o[0] * n[0] + o[1] * n[2]).abs() / r - 1.).abs() < 1e-9, "{side}: {o:?} {n:?}");
    }
    for (up, holds) in [(20, true), (21, false)] {
        let mut e = read(&format!("{plate}q := point\nfix((40, 2, {up})) q\n\
                                   claim q in boundary(b0.nose.side)\n"));
        assert!(solve(&mut e.sketch, SolveOpts::default()).success);
        let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
        assert_eq!((d.claims_theorem.len(), d.claims_violated.len()),
                   (holds as usize, !holds as usize), "{up}");
    }
}

/// **A drafted prism's flat side is a set** (#737, [0.280]): the plane through its edge leaning into
/// the material as it leaves the face's plane, above it or below, whichever way round the loop is
/// drawn, and a hole's side out of the hole: the section at the ordinate `h` is the face's, each
/// side moved `|h| tan θ` into the material (§6.9).
#[test]
fn a_point_on_a_drafted_side_leans_with_it() {
    let plate = "unit mm\nuse std\nuse std.sets\nuse std.solids\nin std.front {\n  a := point\n  \
        b := point hint((40, 0))\n  c := point hint((40, 30))\n  d := point hint((0, 30))\n  \
        ab := line(a, b)\n  bc := line(b, c)\n  cd := line(c, d)\n  da := line(d, a)\n  \
        e := point hint((10, 10))\n  f := point hint((20, 10))\n  g := point hint((20, 20))\n  \
        ef := line(e, f)\n  fg := line(f, g)\n  ge := line(g, e)\n  slot := face(ef, fg, ge)\n}\n\
        fix((0, 0)) a\nfix((40, 0)) b\nfix((40, 30)) c\nfix((0, 30)) d\n\
        fix((10, 10)) e\nfix((20, 10)) f\nfix((20, 20)) g\n";
    let tan = 10f64.to_radians().tan();
    for loops in ["ab, bc, cd, da", "da, cd, bc, ab"] {
        // the ordinate runs along the front plane's normal, −y
        for (ends, h) in [("from: 0, to: 8", 5.), ("from: -8, to: 0", -5.), ("from: 2, to: 8", 5.)] {
            // on the side over `bc`, x = 40 − |h| tan θ; over the hole's `ef`, z = 10 − |h| tan θ
            for (side, q0) in [("bc", [39., -h, 12.]), ("slot.ef", [15., -h, 9.])] {
                let (dof, e) = free(&format!("{plate}b0 := solid(std.solids.Drafted(\
                    face({loops}, holes: slot), {ends}, draft: 10deg))\n\
                    q := point hint(({}, {}, {}))\nq in boundary(b0.{side}.side)\n",
                    q0[0], q0[1], q0[2]));
                assert_eq!(dof, 2, "{loops}, {ends}, {side}");
                let q = at(&e, "q");
                assert!(distance(q, q0) < 2., "{q:?} was drawn at {q0:?}");
                let lean = q[1].abs() * tan;
                let off = if side == "bc" { q[0] - (40. - lean) } else { q[2] - (10. - lean) };
                assert!(off.abs() < 1e-8, "{loops}, {ends}, {side}: {off} off at {q:?}");
            }
        }
    }
}

/// A drafted side either side of the face's plane is two planes under one name, or two cones, and
/// one
/// over a spline is no set yet.
#[test]
fn a_drafted_side_that_is_no_one_plane_is_refused() {
    let src = |s: &str| format!("{TURNED}m := point\n{s}\n");
    refused(&src("b0 := solid(std.solids.Drafted(sec, from: -5, to: 5, draft: 3deg))\n\
                  m in boundary(b0.ab.side)"), "E040", "either side of the face's plane",
            "boundary(b0.ab.side)");
    refused(&src("b0 := solid(std.solids.Drafted(sec, from: 0, to: 5, draft: 3deg))\n\
                  m in boundary(b0.s.side)"), "E040", "side over a spline drafted",
            "boundary(b0.s.side)");
    let peg = "use std\nuse std.solids\nin std.front {\n  o := point\n  k := circle(center: o) hint(r: 5)\n\
               }\nfix((0, 0)) o\nradius(5) k\nm := point\n\
               b0 := solid(std.solids.Drafted(face(k), from: -5, to: 5, draft: 3deg))\n\
               m in boundary(b0.k.side)\n";
    refused(peg, "E040", "either side of the face's plane", "boundary(b0.k.side)");
}

/// A half section like `TURNED`'s, sampled along its spline: the turned and the carried surface's
/// normal
/// at a point, read off the curve itself.
fn along_the_spline(e: &Elaborated, p: (f64, f64)) -> (f64, f64) {
    let s = ent(e, "s").i();
    let (t, off) = gcs_core::curve::closest(&e.sketch, s, p.0, p.1);
    assert!(off < 1e-7, "{p:?} is {off} off the spline");
    let d = gcs_core::curve::eval(&e.sketch, s, t).d1;
    let l = d.0.hypot(d.1);
    (d.1 / l, -d.0 / l)
}

/// **A plane touches what a spline sweeps** (#162, [0.356]), square to its plane or about an axis:
/// where
/// its origin is on the face, whichever is said first, holding the curve's direction there and the
/// direction swept.  It keeps the four freedoms one touching a cylinder does, and no row is said
/// twice.  Two planes at one point touch it alike.
#[test]
fn a_plane_touches_what_a_spline_sweeps() {
    let on = "v1.origin in boundary(b0.s.side)\n";
    let touch = "v1 tangent(at: v1.origin) boundary(b0.s.side)\n";
    for (solid, turned) in [("std.solids.Prism(sec, from: 0, to: 6)", false),
                            ("std.solids.Revolution(sec, about: std.z)", true)] {
        for up in [2., 5., 8.] {
            for said in [[on, touch], [touch, on]] {
                let (o, u, v) = match turned {
                    false => ([11., -4., up], [0.2, 0., 1.], [0., 1., 0.1]),
                    true => ([8., -8., up], [1., 1., 0.1], [0., 0., 1.]),
                };
                let q = |p: [f64; 3]| format!("({}, {}, {})", p[0], p[1], p[2]);
                let (dof, mut e) = free(&format!("{TURNED}b0 := solid({solid})\n\
                    v1 := plane(u: hint(dir: {}), v: hint(dir: {})) hint(origin: {})\n{}{}",
                    q(u), q(v), q(o), said[0], said[1]));
                assert_eq!(dof, 4, "{solid} at {up}");
                let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
                assert_eq!(d.n_redundant, 0, "{solid} at {up}");
                let (p, n) = (at(&e, "v1.origin"), e.sketch.basis(ent(&e, "v1").i()).normal());
                assert!(distance(p, o) < 5., "{solid}: drawn beside it, {p:?}");
                let out = if turned { p[0].hypot(p[1]) } else { p[0] };
                let (x, z) = along_the_spline(&e, (out, p[2]));
                let want = match turned {
                    false => [x, 0., z],
                    true => [x * p[0] / out, x * p[1] / out, z],
                };
                assert!((dot(n, want).abs() - 1.).abs() < 1e-9, "{solid} at {up}: {n:?}, not {want:?}");
            }
        }
    }
}

/// **A drafted prism's side over a circle or an arc is a cone** (#162, [0.356]), leaning into the
/// material as it leaves the face's plane, above it or below: inward over a boss's edge, outward
/// round a hole.  A point is on it, and a plane touches it.
#[test]
fn a_plane_touches_a_drafted_round_side() {
    let plate = "unit mm\nuse std\nuse std.solids\nin std.front {\n  a := point\n  \
        b := point hint((40, 0))\n  c := point hint((40, 20))\n  d := point hint((0, 20))\n  \
        m := point hint((40, 10))\n  n := point hint((0, 10))\n  o := point hint((20, 10))\n  \
        ab := line(a, b)\n  nose := arc(center: m, start: b, end: c)\n  cd := line(c, d)\n  \
        notch := arc(center: n, start: a, end: d)\n  bore := circle(center: o) hint(r: 5)\n}\n\
        fix((0, 0)) a\nfix((40, 0)) b\nfix((40, 20)) c\nfix((0, 20)) d\nfix((20, 10)) o\n\
        a distance(40, along: u) m\na distance(0, along: u) n\nradius(5) bore\n";
    let (tan, r) = (4f64.to_radians().tan(), 0.5f64.sqrt());
    for (ends, h) in [("from: 0, to: 8", 5.), ("from: -8, to: 0", -5.)] {
        for (side, x, radius, grows) in [("nose", 40., 10., -1.), ("bore", 20., 5., 1.),
                                         ("notch", 0., 10., 1.)] {
            let b0 = format!("{plate}b0 := solid(std.solids.Drafted(\
                face(ab, nose, cd, notch, holes: bore), {ends}, draft: 4deg))\n");
            let set = format!("boundary(b0.{side}.side)");
            let (px, pz) = (x + radius * r, 10. + radius * r);
            let (dof, e) = free(&format!("{b0}v1 := plane(u: hint(dir: (-1, 0, 1)), \
                v: hint(dir: (0, 1, 0.1))) hint(origin: ({px}, {}, {pz}))\nv1.origin in {set}\n\
                v1 tangent(at: v1.origin) {set}\n", -h));
            assert_eq!(dof, 4, "{ends} {side}");
            let (p, n) = (at(&e, "v1.origin"), e.sketch.basis(ent(&e, "v1").i()).normal());
            let (dx, dz) = (p[0] - x, p[2] - 10.);
            let (out, up) = (dx.hypot(dz), -p[1]);
            let want = radius + grows * up.abs() * tan;
            assert!((out - want).abs() < 1e-8, "{ends} {side}: {out} at {up}, not {want}");
            // square to the cone's own generator and to the round
            let slope = grows * tan * up.signum();
            assert!(dot(n, [slope * dx / out, -1., slope * dz / out]).abs() < 1e-9, "{side} {n:?}");
            assert!(dot(n, [-dz, 0., dx]).abs() < 1e-8, "{ends} {side}: {n:?}");
        }
    }
}

/// Nothing is read along a side over a spline but a plane touching it at a point said to be on it:
/// off it
/// no one plane does, and a claim cannot find the place on the curve a point is read at.
#[test]
fn what_a_curved_side_cannot_say_is_refused() {
    let src = |s: &str| format!("{TURNED}b0 := solid(std.solids.Prism(sec, from: 0, to: 6))\n\
                                 v1 := plane\nq := point\n{s}\n");
    refused(&src("v1 tangent(at: v1.origin) boundary(b0.s.side)"), "E040",
            "say `v1.origin in boundary(b0.s.side)`", "boundary(b0.s.side)");
    refused(&src("claim q in boundary(b0.s.side)"), "E040", "which a claim cannot add",
            "boundary(b0.s.side)");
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
    let cup = "unit mm\nuse std\nuse std.place (vertical)\nuse std.solids (cut)\nin std.front {\n  a := point\n  b := point hint((40, 0))\n  \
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

/// The elbow along its bend by `std.stations.On`, whose frame is stated by its rate.
fn bend_by_rate() -> String {
    let src = ELBOW.replace("std.stations.OnArc(", "std.stations.On(").replace("g: arc", "g: path");
    assert!(src.contains("std.stations.On(g"), "{src}");
    src
}

/// `src` with an `up` that leans in the plane its path is drawn in.
fn leaning_up(src: &str, of: &str) -> String {
    let tilt = "tilt := axis\nfix(dir == (0, 1, 2), origin == (0, 0, 0)) tilt\nparam s:";
    let out = src.replace("param s:", tilt)
        .replace(&format!("({of}, std.z"), &format!("({of}, tilt"));
    assert!(out.contains(&format!("({of}, tilt")), "{out}");
    out
}

/// **A station whose frame turns by its rate is one too, where it keeps level** (#1576): along the
/// bend, which lies in one plane, `std.stations.On`'s `u` stays square to `up`, that plane's
/// normal, so its sides are what `OnArc`'s are, 9 from the arc.
#[test]
fn a_side_whose_frame_is_carried_round_a_bend_is_a_set() {
    let src = bend_by_rate();
    let away = |e: &Elaborated, p: [f64; 3]| {
        let c = at(e, "turn_center");
        (p[0] - c[0]).hypot(p[1] - c[1])
    };
    let e = beside(&src, "q := point hint((20mm, 12mm, 2mm))\nq in boundary(body.sec.bc.side)\n");
    assert!((away(&e, at(&e, "q")) - 21.0).abs() < 1e-8, "{:?}", at(&e, "q"));
    let e = beside(&src, &touching("body.sec.bc", "20mm, 12mm, 2mm"));
    let (o, c) = (at(&e, "v1.origin"), at(&e, "turn_center"));
    let r = away(&e, o);
    assert!((r - 21.0).abs() < 1e-7, "{o:?}");
    let out = [(o[0] - c[0]) / r, (o[1] - c[1]) / r, 0.0];
    near(plane_at(&e, "v1", out).1, out, "the bend");
}

/// Where `up` leans in the path's plane, how far the frame has turned is integrated from the
/// family's own station, which no other station of the drawing knows: refused at the use, for a
/// point and for a plane, saying when it would be read.
#[test]
fn a_side_of_a_loft_whose_frame_turns_is_refused() {
    let bend = leaning_up(&bend_by_rate(), "guide");
    for more in ["q := point\nq in boundary(body.sec.bc.side)\n".to_string(),
                 touching("body.sec.bc", "20mm, 12mm, 2mm")] {
        for said in ["`rate(st.n.u over s) perpendicular st.n.v`: its frame turns",
                     "only along a path in one plane, `up` square to that plane"] {
            refused(&format!("{bend}\n{more}"), "E040", said, "boundary(body.sec.bc.side)");
        }
    }
}

/// **A point is put on the side near where it starts** (#1576): the station drawn for it begins at
/// the place on the path nearest it, solved alone there, so the point moves out to the side and not
/// along it — and it faces the way the family's own does, so `bc` is the side to the left of the
/// guide and `da` the one to its right, whichever side the point starts on.
#[test]
fn a_point_starts_its_station_where_it_stands() {
    for y in [2.0, 13.0, 37.0] {
        for (side, hand) in [("bc", -1.0), ("da", 1.0)] {
            for x in [9.0, -9.0] {
                let e = beside(REDUCER, &format!("q := point hint(({x}mm, {y}mm, 3mm))\n\
                                                  q in boundary(body.sec.{side}.side)\n"));
                let q = at(&e, "q");
                let half = 12.0 - 0.15 * q[1];
                assert!((q[0] - hand * half).abs() < 1e-8, "{side} from {x}: {q:?}");
                assert!((q[1] - y).abs() < 5.0 && (q[2] - 3.0).abs() < 1e-6, "from {y}: {q:?}");
            }
        }
    }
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

/// `v1` lying on `side`, begun at `at`, as two statements of the document.
fn touching(side: &str, at: &str) -> String {
    format!("v1 := plane hint(origin: ({at}))\nv1.origin in boundary({side}.side)\n\
             v1 tangent(at: v1.origin) boundary({side}.side)\n")
}

/// Plane `name`'s origin and its normal, turned to face `out`.
fn plane_at(e: &Elaborated, name: &str, out: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let b = e.sketch.basis(e.map.ent_named(name).expect("drawn").i());
    let n = b.normal();
    let s = if n[0] * out[0] + n[1] * out[1] + n[2] * out[2] < 0.0 { -1.0 } else { 1.0 };
    (b.o, n.map(|x| s * x))
}

fn near(a: [f64; 3], b: [f64; 3], what: &str) {
    assert!(a.iter().zip(&b).all(|(x, y)| (x - y).abs() < 1e-7), "{what}: {a:?}, not {b:?}");
}

/// The closed form's unit normal of a wall leaning `lean` inward for each unit along the guide,
/// facing out along `out`, square to the guide's +y.
fn leaning(out: [f64; 3], lean: f64) -> [f64; 3] {
    let l = (1.0 + lean * lean).sqrt();
    [out[0] / l, lean / l, out[2] / l]
}

/// **A plane touches a loft's side** (#1576), at a point said to be on it, in either order: the
/// reducer's `bc` is the plane `|x| = 12 − 0.15y`, its hole's 2 within it.  Two freedoms are the
/// point's and two the plane's, its turn on the side and its lean out of square; a second plane on
/// the side has as many of its own, and nothing the side is read as is drawn.
#[test]
fn a_plane_touches_a_lofts_side() {
    let plain = crate::common::dof(&mut beside(REDUCER, "").sketch);
    for (side, inset) in [("body.sec.bc", 0.0), ("body.sec.inner.loop.bc", 2.0)] {
        let stated = touching(side, "-8mm, 15mm, 3mm");
        let [decl, on, touch] = [0, 1, 2].map(|i| stated.lines().nth(i).unwrap());
        for order in [[decl, on, touch], [decl, touch, on]] {
            let e = beside(REDUCER, &order.join("\n"));
            let (o, n) = plane_at(&e, "v1", [-1.0, 0.0, 0.0]);
            near([o[0].abs(), 0.0, 0.0], [12.0 - inset - 0.15 * o[1], 0.0, 0.0], side);
            near(n, leaning([o[0].signum(), 0.0, 0.0], 0.15), side);
            assert_eq!(crate::common::dof(&mut e.sketch.clone()) - plain, 4, "{side}");
        }
    }
    let two = format!("{}v2 := plane hint(origin: (-9mm, 5mm, 0mm))\n\
        v2.origin in boundary(body.sec.bc.side)\n\
        v2 tangent(at: v2.origin) boundary(body.sec.bc.side)\n\
        q := point hint((-9mm, 30mm, 2mm))\nq in boundary(body.sec.bc.side)\n",
        touching("body.sec.bc", "-8mm, 15mm, 3mm"));
    let e = beside(REDUCER, &two);
    for v in ["v1", "v2"] {
        let (o, n) = plane_at(&e, v, [-1.0, 0.0, 0.0]);
        near(n, leaning([o[0].signum(), 0.0, 0.0], 0.15), v);
    }
    assert_eq!(crate::common::dof(&mut e.sketch.clone()) - plain, 10);
    // the surface, the point it is traced by and the station are the solve's alone
    let undrawn = e.sketch.undrawn();
    assert!((0..e.sketch.traced.len()).all(|i| undrawn.contains(&EntRef::new(EntKind::Traced, i))));
    assert_eq!(e.sketch.traced.len(), 1, "one surface a side");
}

/// **A side over a circle or an arc**: a cone's, whose circle the section draws whole, from every
/// quarter of it, and a bend's wall over a straight edge, the cylinder about the bend's axis.
#[test]
fn a_plane_touches_a_round_side_of_a_loft() {
    let cone = "unit mm\nuse std\nuse std.stations\n\
        component Cone(g: line, up: axis, a: Length, b: Length, s: Scalar) {\n  \
        st := std.stations.On(g, up: up, s: s)\n  in st.n {\n    \
        w := circle(center: st.n.origin)\n    radius(a + (b - a) * s) w\n  }\n  f := face(w)\n}\n\
        in std.top {\n  o := point\n  fix((0mm, 0mm)) o\n  e := point\n  fix((0mm, 40mm)) e\n  \
        guide := line(o, e)\n}\nparam s: Scalar over (0, 1)\n\
        body := solid({ p | some s: p in Cone(guide, std.z, a: 12mm, b: 6mm).f at s })\n";
    for (x, z) in [(8.0, 3.0), (-3.0, 8.0), (-8.0, -3.0), (3.0, -8.0)] {
        let e = beside(cone, &touching("body.w", &format!("{x}mm, 15mm, {z}mm")));
        let o = at(&e, "v1.origin");
        let r = o[0].hypot(o[2]);
        assert!((r - (12.0 - 0.15 * o[1])).abs() < 1e-7, "{o:?}");
        assert!(o[0] * x + o[2] * z > 0.8 * r * f64::hypot(x, z), "the quarter begun in: {o:?}");
        let out = [o[0] / r, 0.0, o[2] / r];
        near(plane_at(&e, "v1", out).1, leaning(out, 0.15), "the cone");
    }
    let e = beside(ELBOW, &touching("body.sec.bc", "20mm, 12mm, 2mm"));
    let (o, c) = (at(&e, "v1.origin"), at(&e, "turn_center"));
    let out = [o[0] - c[0], o[1] - c[1], 0.0];
    let l = out[0].hypot(out[1]);
    near(plane_at(&e, "v1", out).1, out.map(|x| x / l), "the bend");
}

/// **The plane stays on the side as the drawing changes**: a point of it held 10 along the guide,
/// the inlet, the outlet and the length edited, it leans as the side then does.
#[test]
fn a_plane_on_a_lofts_side_follows_the_drawing() {
    for (inlet, outlet, length) in [(24.0, 12.0, 40.0), (30.0, 12.0, 40.0), (10.0, 24.0, 25.0)] {
        let src = REDUCER.replace("inlet: 24mm, outlet: 12mm",
                                  &format!("inlet: {inlet}mm, outlet: {outlet}mm"))
            .replace("length := 40mm", &format!("length := {length}mm"));
        let e = beside(&src, &format!("{}v1.origin distance(10mm, along: guide) entry\n",
                                      touching("body.sec.bc", "-10mm, 9mm, 1mm")));
        let lean = (inlet - outlet) / 2.0 / length;
        let (o, n) = plane_at(&e, "v1", [-1.0, 0.0, 0.0]);
        assert!((o[0].abs() - (inlet / 2.0 - lean * o[1])).abs() < 1e-7, "{o:?}");
        near(n, leaning([o[0].signum(), 0.0, 0.0], lean), "the side");
    }
}

/// What a loft's side cannot say yet it says at the use: a plane touches it at a point said to be
/// on it, a line is held to none, a claim cannot find the station, and a name the section has no
/// edge for is refused with the names it has.
#[test]
fn what_a_lofts_side_cannot_say_is_refused() {
    let src = |s: &str| format!("{REDUCER}\n{s}\n");
    let along = "nothing is read along the face";
    refused(&src("v1 := plane\nv1 tangent(at: v1.origin) boundary(body.sec.bc.side)"), "E040",
            "say `p in boundary(body.sec.bc.side)` of the point `p`", "boundary(body.sec.bc.side)");
    refused(&src("guide tangent boundary(body.sec.bc.side)"), "E040", along,
            "tangent");
    refused(&src("q := point\nclaim q in boundary(body.sec.bc.side)"), "E040",
            "which a claim cannot add", "boundary(body.sec.bc.side)");
    refused(&src("q := point\nq in boundary(body.sec.zz.side)"), "E040", "here `sec.ab`",
            "boundary(body.sec.zz.side)");
}

/// The reducer along a spline of three spans, half its size `12 − 2s` where the guide's parameter
/// is `s`.
fn along_a_spline(weights: &str) -> String {
    let src = REDUCER.replace("g: line,", "g: spline,").replace("stations.On(", "stations.OnSpline(")
        .replace("guide := line(entry, exit)", &format!("a := point\n  fix((0mm, 20mm)) a\n  \
            b := point\n  fix((12mm, 35mm)) b\n  c := point\n  fix((25mm, 60mm)) c\n  \
            d := point\n  fix((25mm, 80mm)) d\n  guide := spline(entry, a, b, c, d, exit){weights}"))
        .replace("outlet: 12mm", "outlet: 20mm")
        .replace("exit := point hint((0mm, 40mm))", "exit := point\n  fix((30mm, 95mm)) exit")
        .replace("vertical guide", "").replace("length(length) guide", "")
        .replace("over (0, 1)", "over (0, 3)");
    assert!(src.contains("OnSpline(g") && src.contains("spline(entry") && src.contains("(0, 3)")
            && src.contains("fix((30mm, 95mm))") && !src.contains("vertical guide"));
    src
}

/// **A side carried along a spline** (#1576), touched on each of its spans whichever the station is
/// drawn on: the point stands `12 − 2s` from the guide, square to it at `s`, and the plane holds
/// the surface's rate there, read off the guide itself.
#[test]
fn a_plane_touches_a_side_carried_along_a_spline() {
    touches_each_span(&along_a_spline(""));
}

/// The same where the spline is weighted, so its rate is a rational curve's (#1576).
#[test]
fn a_plane_touches_a_side_carried_along_a_weighted_spline() {
    touches_each_span(&along_a_spline(" weights [1, 2, 1, 3, 0.5, 1]"));
}

/// The same by the frames that are stated by a rate, `On` and `Minimal`, the spline lying in one
/// plane with `up` its normal (#1576).
#[test]
fn a_plane_touches_a_side_whose_frame_is_carried_along_a_spline() {
    let on = along_a_spline("").replace("stations.OnSpline(g", "stations.On(g")
        .replace("g: spline", "g: path");
    let minimal = along_a_spline("")
        .replace("sec := Section(st.n.origin", "mm := std.stations.Minimal(st.n, up: up, s: s)\n  \
                                                sec := Section(mm.f.origin")
        .replace(") in st.n", ") in mm.f");
    assert!(on.contains("stations.On(g") && minimal.contains(") in mm.f"), "{on}{minimal}");
    touches_each_span(&on);
    touches_each_span(&minimal);
}

fn touches_each_span(src: &str) {
    let mut spans = std::collections::BTreeSet::new();
    for at in ["-11mm, 10mm, 1mm", "4mm, 45mm, -2mm", "19mm, 78mm, 1mm"] {
        let begun = touching("body.sec.bc", at)
            .replace("plane hint(",
                     "plane(u: hint(dir: (0.3, 1, 0)), v: hint(dir: (0, 0, 1))) hint(");
        let e = beside(src, &begun);
        let g = e.map.ent_named("guide").expect("the guide").i();
        let guide = |s: f64| gcs_core::curve::point_at(&e.sketch, g, s);
        let dir = |s: f64| {
            let (a, b) = (guide(s - 1e-5), guide(s + 1e-5));
            let l = (b.0 - a.0).hypot(b.1 - a.1);
            [(b.0 - a.0) / l, (b.1 - a.1) / l]
        };
        let (o, n) = plane_at(&e, "v1", [0.0, 0.0, 1.0]);
        // where the point is square to the guide, of all of it the place nearest
        let along = |s: f64| (o[0] - guide(s).0) * dir(s)[0] + (o[1] - guide(s).1) * dir(s)[1];
        let away = |s: f64| (o[0] - guide(s).0).hypot(o[1] - guide(s).1);
        let near = (1..300).map(|k| k as f64 * 0.01).min_by(|a, b| away(*a).total_cmp(&away(*b)))
            .expect("a place");
        let (mut a, mut b) = (near - 0.01, near + 0.01);
        assert!(along(a) * along(b) < 0.0, "{at}: {o:?} is beside the guide");
        for _ in 0..60 {
            let m = (a + b) / 2.0;
            if along(a) * along(m) <= 0.0 { b = m } else { a = m }
        }
        let (c, d) = (guide(a), dir(a));
        let hand = ((o[0] - c.0) * d[1] - (o[1] - c.1) * d[0]).signum();
        assert!((away(a) - (12.0 - 2.0 * a)).abs() < 1e-6, "{at}: {} at {a}", away(a));
        // the surface runs along z and along this
        let wall = |s: f64| {
            let (c, d, h) = (guide(s), dir(s), hand * (12.0 - 2.0 * s));
            [c.0 + h * d[1], c.1 - h * d[0]]
        };
        let (p, q) = (wall(a - 1e-3), wall(a + 1e-3));
        let run = [(q[0] - p[0]) / 2e-3, (q[1] - p[1]) / 2e-3];
        let across = (n[0] * run[0] + n[1] * run[1]) / run[0].hypot(run[1]);
        assert!(n[2].abs() < 1e-8 && across.abs() < 1e-5, "{at}: {n:?} across {run:?}");
        spans.insert(a.floor() as i64);
    }
    assert_eq!(spans.len(), 3, "a span each: {spans:?}");
}

/// **A side a screw carries** (#1576): a coil's wire is a tube about its helix, so the plane's
/// normal runs through the helix, 1.5 from the point it touches at.
#[test]
fn a_plane_touches_a_coils_wire() {
    let spring = include_str!("../../../docs/lofts/l0/spring.sv");
    let coil: String = spring.lines().filter(|l| !l.starts_with("thread :="))
        .map(|l| format!("{l}\n")).collect();
    let e = beside(&coil, &touching("spring.w", "11mm, 0mm, 11mm"));
    let (o, n) = plane_at(&e, "v1", [0.0, 0.0, 1.0]);
    let on = [1.5, -1.5].map(|d| {
        let c = [0, 1, 2].map(|k| o[k] + d * n[k]);
        let turn = c[1].atan2(c[0]).to_degrees() / 360.0;
        // off the helix of radius 10, rising 5 a turn, and out of square to it
        let t = [-c[1], c[0], 5.0 / std::f64::consts::TAU];
        let out = c[0].hypot(c[1]) - 10.0;
        let rise = (c[2] / 5.0 - turn) - (c[2] / 5.0 - turn).round();
        out.abs().max(rise.abs()).max((t[0] * n[0] + t[1] * n[1] + t[2] * n[2]).abs() / 10.0)
    });
    assert!(on[0].min(on[1]) < 1e-7, "{o:?} {n:?}: {on:?}");
}

const PIPE: &str = include_str!("../../../docs/lofts/l0/pipe.sv");

/// The pipe with a section 8 across and 4 up in place of its circle, so a side is on one hand of
/// the path.
fn square_pipe() -> String {
    let round = "  in st.n {\n    k := circle(center: st.n.origin)\n    radius(r) k\n  }\n  \
                 f := face(k)";
    let square = "  k := std.shapes.CenteredRectangle(st.n.origin, w: 2 * r, h: r) in st.n\n  \
                  f := face(k.loop)";
    let src = PIPE.replace(round, square)
        .replace("use std.stations", "use std.stations\nuse std.shapes");
    assert!(src.contains("CenteredRectangle"), "{src}");
    src
}

/// Where `p` is along the pipe's path, link by link, how far to the left of it and which way that
/// is.
fn beside_the_route(p: [f64; 3], link: usize) -> (f64, f64, [f64; 3]) {
    let turned = |c: [f64; 2], from: f64| {
        let d = [p[0] - c[0], p[1] - c[1]];
        let r = d[0].hypot(d[1]);
        let turn = (d[1].atan2(d[0]).to_degrees() - from) / 90.0;
        (turn, 25.0 - r, [-d[0] / r, -d[1] / r, 0.0])
    };
    match link {
        0 => (p[0] / 20.0, p[1], [0.0, 1.0, 0.0]),
        1 => turned([20.0, 25.0], -90.0),
        2 => ((p[1] - 25.0) / 20.0, 45.0 - p[0], [-1.0, 0.0, 0.0]),
        3 => turned([20.0, 45.0], 0.0),
        _ => ((20.0 - p[0]) / 20.0, 70.0 - p[1], [0.0, -1.0, 0.0]),
    }
}

/// A point near the middle of each link of the pipe's path.
const ON_THE_ROUTE: [&str; 5] =
    ["10mm, 0mm", "38mm, 7mm", "45mm, 35mm", "38mm, 63mm", "10mm, 70mm"];

/// **A side of a family run over a chain is a set** (#1576), on each link the one its section
/// sweeps there: the point put on it is on the link it starts nearest, and stays within it, `bc` 4
/// to the left of the path on every one of them and `da` 4 to the right, the frame being carried
/// across each joint.
#[test]
fn a_point_on_a_pipes_side_is_on_the_link_it_starts_by() {
    let src = square_pipe();
    for (link, near) in ON_THE_ROUTE.iter().enumerate() {
        for (side, left) in [("bc", 4.0), ("da", -4.0)] {
            let e = beside(&src, &format!("q := point hint(({near}, 0.5mm))\n\
                                           q in boundary(pipe.{side}.side)\n"));
            let q = at(&e, "q");
            let (along, away, _) = beside_the_route(q, link);
            assert!((away - left).abs() < 1e-8 && (0.0..=1.0).contains(&along) && q[2].abs() < 2.0,
                    "{side} of link {link}: {q:?}");
        }
        for (side, up) in [("ab", -2.0), ("cd", 2.0)] {
            let e = beside(&src, &format!("q := point hint(({near}, 0.5mm))\n\
                                           q in boundary(pipe.{side}.side)\n"));
            let q = at(&e, "q");
            assert!((q[2] - up).abs() < 1e-8, "{side} of link {link}: {q:?}");
        }
    }
    // two points of one side, each on a link of its own
    let e = beside(&src, "p := point hint((10mm, 3mm, 0mm))\nq := point hint((42mm, 35mm, 0mm))\n\
                          p in boundary(pipe.bc.side)\nq in boundary(pipe.bc.side)\n");
    assert!((at(&e, "p")[1] - 4.0).abs() < 1e-8 && (at(&e, "q")[0] - 41.0).abs() < 1e-8);
}

/// **A plane touches it there** (#1576): square to the side of the link its point starts by, flat
/// along a line and across the radius round an arc; and round the pipe's own circle.
#[test]
fn a_plane_touches_a_pipes_side_on_each_link() {
    let facing = |at: &str| touching("pipe.bc", at)
        .replace("plane hint(", "plane(u: hint(dir: (0, 0, 1)), v: hint(dir: FACE)) hint(");
    let src = square_pipe();
    for (link, near_by) in ON_THE_ROUTE.iter().enumerate() {
        let face = ["(1, 0, 0)", "(1, 1, 0)", "(0, 1, 0)", "(-1, 1, 0)", "(-1, 0, 0)"][link];
        let e = beside(&src, &facing(&format!("{near_by}, 0.5mm")).replace("FACE", face));
        let o = at(&e, "v1.origin");
        let (along, away, left) = beside_the_route(o, link);
        assert!((away - 4.0).abs() < 1e-7 && (0.0..=1.0).contains(&along), "link {link}: {o:?}");
        near(plane_at(&e, "v1", left).1, left, "square to the side");
    }
    let e = beside(PIPE, &touching("pipe.k", "35mm, 9mm, 2mm"));
    let o = at(&e, "v1.origin");
    let (_, away, left) = beside_the_route(o, 1);
    assert!((away.hypot(o[2]) - 4.0).abs() < 1e-7, "{o:?}");
    let out = [left[0] * away / 4.0, left[1] * away / 4.0, o[2] / 4.0];
    near(plane_at(&e, "v1", out).1, out, "the round pipe");
}

/// The pipe's caps are the planes across its path at the two ends of the chain.
#[test]
fn a_plane_lies_on_a_pipes_caps() {
    for (cap, y) in [("start", 0.0), ("end", 70.0)] {
        let e = beside(PIPE, &format!("v1 := plane\nv1.origin in boundary(pipe.{cap}.side)\n\
            v1 tangent(at: v1.origin) boundary(pipe.{cap}.side)\nv1.origin coincident {}\n",
            if cap == "start" { "a" } else { "g" }));
        let (o, n) = plane_at(&e, "v1", [1.0, 0.0, 0.0]);
        near(o, [0.0, y, 0.0], cap);
        near(n, [1.0, 0.0, 0.0], cap);
    }
}

/// **A frame is known on a link where it kept level on every one before** (#1576): with an `up`
/// leaning out of square to the path's plane the first link's, a line, does not turn and the
/// second's does, so past the first the side is refused, the straight ones too.
#[test]
fn a_pipes_side_past_a_link_that_turns_its_frame_is_refused() {
    let src = leaning_up(&square_pipe(), "route");
    let on = |near: &str| {
        format!("q := point hint(({near}, 0.5mm))\nq in boundary(pipe.bc.side)\n")
    };
    beside(&src, &on(ON_THE_ROUTE[0]));
    for near in &ON_THE_ROUTE[1..] {
        refused(&format!("{src}\n{}", on(near)), "E040", "its frame turns along its path",
                "boundary(pipe.bc.side)");
    }
}
