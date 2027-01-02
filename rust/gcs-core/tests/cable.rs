//! A free curve between points in space (#138).

use crate::common::*;
use gcs_core::extremal::space::{self, Hung};
use gcs_core::extremal::Lagrangian;
use gcs_core::model::{EntKind, EntRef, Sketch};
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::program::Elaborated;
use gcs_core::space::{norm, sub};
use gcs_core::units::Units;
use gcs_core::variational::Extremum;

fn lag(text: &str) -> Lagrangian {
    Lagrangian::over(&[(1.0, text)], false, Units::default(), true).unwrap()
}

/// The catenary's scale for a chord `d` across, `h` up and a length `len`:
/// `2a sinh(d/2a) = √(L² − h²)`.
fn catenary(d: f64, h: f64, len: f64) -> f64 {
    let want = (len * len - h * h).sqrt();
    let (mut lo, mut hi) = (1e-3 * d, 1e3 * d);
    for _ in 0..200 {
        let a = 0.5 * (lo + hi);
        if 2.0 * a * (d / (2.0 * a)).sinh() > want { lo = a } else { hi = a }
    }
    0.5 * (lo + hi)
}

/// A rope between two posts in space hangs in the vertical plane through them as a catenary.
#[test]
fn a_rope_between_two_posts_hangs_in_the_vertical_plane_through_them() {
    let lag = lag("p.z");
    for (b, len) in [([60.0, 80.0, 0.0], 130.0), ([60.0, 80.0, 25.0], 130.0), ([30.0, -40.0, 10.0], 260.0)] {
        let o = [0.0, 0.0, 0.0, b[0], b[1], b[2], len];
        let s = space::solve(&lag, &o, None).unwrap();
        let d = f64::hypot(b[0], b[1]);
        let a = catenary(d, b[2], len);
        let x0 = 0.5 * d - a * (b[2] / len).atanh();
        let z = |x: f64| a * (((x - x0) / a).cosh() - (x0 / a).cosh());
        for i in 0..=20 {
            let c = space::at(&lag, &o, &s, i as f64 / 20.0, false).unwrap().c[0];
            let along = (c[0] * b[0] + c[1] * b[1]) / d;
            let off = (c[0] * b[1] - c[1] * b[0]) / d;
            assert!(off.abs() < 1e-8 * len, "{off} off the plane");
            assert!((c[2] - z(along)).abs() < 1e-7 * len, "{} for {}", c[2], z(along));
        }
    }
}

/// Every derivative the curve is read by agrees with a difference of solves.
#[test]
fn a_curve_in_space_is_read_with_its_exact_derivatives() {
    let lag = lag("p.z + 0.1*(p.x*t.y - p.y*t.x)");
    let o = [0.0, 0.0, 5.0, 60.0, 30.0, 20.0, 90.0];
    let s = space::solve(&lag, &o, None).unwrap();
    assert!(matches!(s, Hung::Shape(_)));
    for u in [0.0, 0.31, 0.77, 1.0] {
        let r = space::at(&lag, &o, &s, u, true).unwrap();
        for c in 0..8 {
            if c == 0 && (u == 0.0 || u == 1.0) { continue; }
            let h = if c == 0 { 1e-5 } else { 1e-4 };
            let of = |sign: f64| {
                let mut oo = o;
                if c > 0 { oo[c - 1] += sign * h }
                let ss = space::solve(&lag, &oo, Some((&o, &s))).unwrap();
                space::at(&lag, &oo, &ss, if c == 0 { u + sign * h } else { u }, false).unwrap()
            };
            let (p, m) = (of(1.0), of(-1.0));
            for i in 0..3 {
                for k in 0..2 {
                    let fd = (p.c[k][i] - m.c[k][i]) / (2.0 * h);
                    assert!((fd - r.g[k][i][c]).abs() < 1e-5 * (1.0 + fd.abs()),
                            "u {u} C^{k}[{i}] over {c}: {fd} for {}", r.g[k][i][c]);
                }
                if c == 0 {
                    let fd = (p.c[1][i] - m.c[1][i]) / (2.0 * h);
                    assert!((fd - r.c[2][i]).abs() < 1e-4 * (1.0 + fd.abs()));
                }
            }
            let fd = (p.h - m.h) / (2.0 * h);
            assert!((fd - r.gh[c]).abs() < 1e-5 * (1.0 + fd.abs()), "H over {c}: {fd} for {}", r.gh[c]);
        }
    }
}

/// An energy that leaves every plane: a wire carrying a current in a field along `z`,
/// `∫ (T + (B/2)(x t_y − y t_x)) ds`, turns about the field at a constant rate and climbs at one — a
/// helix, `|t_xy|` constant, whose turn is `B/T` a unit of length at the length where `H = 0`.
#[test]
fn a_wire_in_a_field_is_a_helix() {
    let lag = lag("1 + 0.01*(p.x*t.y - p.y*t.x)");
    let o = [40.0, 0.0, 0.0, 0.0, 40.0, 30.0, 80.0];
    let s = space::solve(&lag, &o, None).unwrap();
    let r: Vec<_> = (0..=20).map(|i| space::at(&lag, &o, &s, i as f64 / 20.0, false).unwrap()).collect();
    let flat = |v: [f64; 3]| f64::hypot(v[0], v[1]);
    let turn = |a: &space::At| (a.c[1][0] * a.c[2][1] - a.c[1][1] * a.c[2][0]) / flat(a.c[1]).powi(2);
    for a in &r {
        assert!((a.c[1][2] - 30.0).abs() < 1e-7, "climbs at a constant rate");
        assert!((flat(a.c[1]) - flat(r[0].c[1])).abs() < 1e-7);
        assert!((turn(a) - turn(&r[0])).abs() < 1e-6 && turn(a).abs() > 0.1, "{}", turn(a));
    }
}

/* -- as a document writes it ----------------------------------------------------------------- */

const POSTS: &str = "\
unit mm
a := point
b := point
fix((0, 0, 140)) a
fix((60, 80, 165)) b
rope := curve(a, b)
rope minimizes integral(p.z over p)
";

fn rope(more: &str) -> String {
    format!("{POSTS}{more}")
}

fn space_of(e: &Elaborated, sk: &Sketch, n: &str) -> [f64; 3] {
    sk.lifted(ent(e, n).i())
}

fn length(sk: &Sketch, i: usize) -> f64 {
    sk.params[sk.curves[i].length.expect("a free curve's length") as usize].value
}

/// Where `(x, y)` along the ground from the first post the catenary `rope` of length `len` is.
fn height(len: f64, along: f64) -> f64 {
    let a = catenary(100.0, 25.0, len);
    let x0 = 50.0 - a * (25.0 / len).atanh();
    140.0 + a * (((along - x0) / a).cosh() - (x0 / a).cosh())
}

/// The degrees of freedom left, the constraints said over and what each energy found.
fn judged(sk: &Sketch) -> (i64, usize, Vec<Extremum>) {
    let d = diagnose(&mut sk.clone(), DiagnoseOptions::default());
    (d.dof, d.over.len(), d.extrema.iter().map(|(_, v)| *v).collect())
}

/// `rope := curve(a, b)` between two points in space, its height its energy, is the catenary in
/// the upright plane through them, and a point held to it slides along it and nowhere else.
#[test]
fn a_document_hangs_a_rope_between_points_in_space() {
    let (e, sk) = read_solved(&rope("length(130) rope\nm := point hint(x: 20, y: 30, z: 120)\n\
                                     m in rope\n"));
    assert_eq!(judged(&sk), (1, 0, vec![Extremum::Minimum]));
    let m = space_of(&e, &sk, "m");
    assert!((m[0] * 0.8 - m[1] * 0.6).abs() < 1e-8, "{m:?}");
    assert!((m[2] - height(130.0, m[0].hypot(m[1]))).abs() < 1e-7, "{m:?}");
    fd_jacobian(&sk, 1e-5);
}

/// A placed point the rope passes sets the length nothing states.
#[test]
fn a_placed_point_sets_a_ropes_length_in_space() {
    let at = height(130.0, 50.0);
    let (_, sk) = read_solved(&rope(&format!(
        "m := point\nfix((30, 40, {at})) m\nm in rope\n")));
    assert!((length(&sk, 0) - 130.0).abs() < 1e-6, "{}", length(&sk, 0));
    assert_eq!(judged(&sk).0, 0);
}

/// A line held tangent at an end, and at a point on the rope between them, lies along it there.
#[test]
fn a_line_lies_along_a_rope_in_space_at_an_end_and_between() {
    let (e, sk) = read_solved(&rope("length(130) rope\n\
        q := point hint(x: 10, y: 14, z: 120)\nl := line(a, q)\nlength(20) l\nrope tangent(at: a) l\n\
        m := point hint(x: 30, y: 40, z: 115)\nm in rope\n\
        r := point hint(x: 40, y: 54, z: 117)\nk := line(m, r)\nlength(10) k\nrope tangent(at: m) k\n"));
    assert_eq!(judged(&sk).0, 1);
    let slope = |x: f64| (height(130.0, x + 1e-4) - height(130.0, x - 1e-4)) / 2e-4;
    for (p, q) in [("a", "q"), ("m", "r")] {
        let (p, q) = (space_of(&e, &sk, p), space_of(&e, &sk, q));
        let d = sub(q, p);
        assert!((d[0] * 0.8 - d[1] * 0.6).abs() < 1e-7, "{d:?}");
        let across = d[0] * 0.6 + d[1] * 0.8;
        let x = p[0].hypot(p[1]);
        assert!((d[2] / across - slope(x)).abs() < 1e-5, "{} for {}", d[2] / across, slope(x));
    }
    fd_jacobian(&sk, 1e-4);
}

/// Its ends drawn in two planes, or one in a plane and one in none, a free curve is in space; in
/// one plane it is that plane's, as it was.
#[test]
fn a_free_curve_is_in_space_where_no_one_plane_holds_its_ends() {
    let src = |b: &str| format!("unit mm\nuse std\nin std.top {{\n  a := point\n  fix((0, 0)) a\n}}\n\
        {b}\nk := curve(a, b)\nlength(90) k\nk minimizes integral(p.x over p)\n");
    for (b, traced) in [("in std.front {\n  b := point\n  fix((50, 40)) b\n}", 1),
                        ("b := point\nfix((50, 0, 40)) b", 1),
                        ("in std.top {\n  b := point\n  fix((50, 40)) b\n}", 0)] {
        let (_, sk) = read_solved(&src(b));
        assert_eq!(sk.traced.len(), traced, "{b}");
        assert!((length(&sk, 0) - 90.0).abs() < 1e-9);
    }
}

/// An end that moves takes the rope with it, and the drawing has the end's freedoms alone.
#[test]
fn an_end_in_space_carries_its_rope() {
    let src = rope("length(130) rope\nm := point hint(x: 20, y: 30, z: 120)\nm in rope\n\
                    m distance(40) a\n").replace("fix((60, 80, 165)) b\n", "")
        .replace("b := point\n", "b := point hint(x: 60, y: 80, z: 165)\n");
    let (e, sk) = read_solved(&src);
    assert_eq!(judged(&sk).0, 3);
    let (a, m) = (space_of(&e, &sk, "a"), space_of(&e, &sk, "m"));
    assert!((norm(sub(a, m)) - 40.0).abs() < 1e-8);
}

/// What it found is judged: hung upward it is the greatest, and shorter than its chord it is
/// nothing.
#[test]
fn a_rope_in_space_is_judged() {
    let of = |s: String| judged(&read_solved(&s).1).2;
    assert_eq!(of(rope("length(130) rope\n").replace("minimizes", "maximizes")), [Extremum::Maximum]);
    assert_eq!(of(rope("length(90) rope\n")), [Extremum::Unsolved]);
}

/// A copied rope is a rope, hung from its own ends.
#[test]
fn a_copied_rope_in_space_hangs_again() {
    let (_, sk) = read_solved(&rope("length(130) rope\nm := point hint(x: 20, y: 30, z: 120)\n\
                                     m in rope\n"));
    let all: Vec<EntRef> = (0..sk.points.len()).map(EntRef::point)
        .chain([EntRef::new(EntKind::Curve, 0), EntRef::new(EntKind::Traced, 0)]).collect();
    let mut copied = gcs_core::graft::copy(&sk, &all);
    let r = gcs_core::solve::solve(&mut copied, Default::default());
    assert!(r.success, "{}", r.message);
    assert_eq!(copied.traced.len(), 1);
    assert_eq!(judged(&copied), judged(&sk));
}

/// Two of one component's ropes meet at a post, each its own.
#[test]
fn a_component_hangs_its_own_rope_in_space() {
    let (e, sk) = read_solved("unit mm\nuse std\n\
        component Span(p: point, q: point, L: Length) \
            gives (k: curve) {\n  k := curve(p, q)\n  length(L) k\n  \
        k minimizes integral(p.z over p)\n}\n\
        a := point\nb := point\nc := point\nfix((0, 0, 140)) a\nfix((60, 80, 165)) b\n\
        fix((120, 0, 140)) c\none := Span(p: a, q: b, L: 130mm)\ntwo := Span(p: b, q: c, L: 160mm)\n\
        m := point hint(x: 20, y: 30, z: 120)\nm in one.k\n");
    assert_eq!(judged(&sk), (1, 0, vec![Extremum::Minimum; 2]));
    let m = space_of(&e, &sk, "m");
    assert!((m[2] - height(130.0, m[0].hypot(m[1]))).abs() < 1e-7, "{m:?}");
}

/// What a rope in space does not take yet is refused by name.
#[test]
fn what_a_rope_in_space_does_not_take_is_refused() {
    let held = "length(130) rope\n";
    let post = "g := point\nh := point\nfix((0, 0, 0)) g\nfix((0, 50, 0)) h\nl := line(g, h)\n";
    refused(&rope(&format!("{held}m := point\nfix((30, 40, 100)) m\nm in rope\n")),
            "E040", "at its two ends alone",
            "m in rope");
    refused(&rope(&format!("{held}{post}rope touches l\n")), "E040", "a free curve in space", "touches");
    refused(&rope(&format!("{held}rope tangent l\n{post}")), "E040", "at a point of it", "tangent");
    refused(&rope(&format!("{held}f := face(rope, -> close)\n")), "E080", "drawn in no plane", "rope");
    refused(&rope(&format!("use std\nuse std.stations\n{held}al := std.stations.Along(rope, up: std.z, \
                            home: 0)\n")).replace("unit mm\n", ""),
            "E103", "a free curve is no path yet", "use std.stations");
    refused(&rope(held).replace("p.z over p", "kappa^2 over (p, t, kappa)"), "E101",
            "no signed curvature", "kappa^2");
    let flat = "unit mm\nuse std\nin std.top {\n  a := point\n  b := point\n  fix((0, 0)) a\n  \
                fix((60, 0)) b\n  k := curve(a, b)\n}\nk minimizes integral(p.z over p)\n";
    refused(flat, "E101", "no `z`", "p.z");
}

/// **A ray in space whose length nothing holds** (#1792): through a lens it is the great circle of the
/// sphere, straight through the centre, its length found with it.  Past the antipode the sphere
/// brings back every neighbour at once, both ways across the ray, and it is a saddle for that.
#[test]
fn a_ray_in_space_finds_its_length() {
    let src = |a: &str, b: &str| format!(
        "unit mm\nuse std\nR := 50mm\na := point\nb := point\nfix({a}) a\nfix({b}) b\nray := curve(a, b)\n\
         ray minimizes integral(2 / (1 + (p.x^2 + p.y^2 + p.z^2) / R^2) over p)\n");
    for (a, b, want) in [
        ("(-20mm, -15mm, 5mm)", "(30mm, 15mm, 10mm)", Extremum::Minimum),
        ("(-50mm, 0mm, 0mm)", "(80mm, 0mm, 0mm)", Extremum::Saddle),
    ] {
        let (e, sk) = read_solved(&src(a, b));
        assert_eq!(judged(&sk), (0, 0, vec![want]), "{a} to {b}");
        crate::common::fd_jacobian(&sk, 1e-6);
        let (p, q) = (space_of(&e, &sk, "a"), space_of(&e, &sk, "b"));
        let (_, o, s) = sk.hung_shape(0).unwrap();
        let chord = (0..3).map(|i| (q[i] - p[i]).powi(2)).sum::<f64>().sqrt();
        // the circle of radius `ρ`, `|c|² + R² = ρ²`: in the plane of the centre and both ends the
        // chord's distance `d` from the centre and its middle's place along it `m` give `ρ`
        let mid = (0..3).map(|i| (q[i] * q[i] - p[i] * p[i]) / (2.0 * chord)).sum::<f64>();
        let reach = (0..3).map(|i| p[i] * p[i]).sum::<f64>();
        let d = (reach - (mid - 0.5 * chord).powi(2)).max(0.0).sqrt();
        let arc = if d < 1e-9 { chord } else {
            // the centre stands `y` past the chord, `2c·p = |p|² − R²`
            let y = (reach - 2500.0 - 2.0 * mid * (mid - 0.5 * chord)) / (2.0 * d);
            let rho = (2500.0 + mid * mid + y * y).sqrt();
            2.0 * rho * (0.5 * chord / rho).asin()
        };
        assert!((s.len(&o) - arc).abs() < 1e-8, "{a} to {b}: {} against {arc}", s.len(&o));
        assert!((length(&sk, 0) - arc).abs() < 1e-8, "{a} to {b}: {}", length(&sk, 0));
    }
}
