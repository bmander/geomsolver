//! The elastica (#136): `strip minimizes integral(kappa^2 over (p, t, kappa))`, a strip of held
//! length bent between its ends, held to Euler's closed form in elliptic functions — pinned, where
//! each end turns until it carries no moment, and clamped, each end held in a direction.

use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::extremal::{bend, Ends, Lagrangian};
use gcs_core::model::Sketch;
use gcs_core::program::Elaborated;
use gcs_core::units::Units;
use crate::common::lenient::{read, solved};
use crate::catenary::{bisect, samples};

/// The complete elliptic integrals `K(k)` and `E(k)`, by the arithmetic–geometric mean.
fn elliptic(k: f64) -> (f64, f64) {
    let (mut a, mut b, mut c) = (1.0f64, (1.0 - k * k).sqrt(), k);
    let (mut sum, mut p) = (c * c / 2.0, 1.0);
    // quadratic: far fewer reach the rounding of any modulus asked here
    for _ in 0..12 {
        (a, b, c) = ((a + b) / 2.0, (a * b).sqrt(), (a - b) / 2.0);
        sum += p * c * c;
        p *= 2.0;
    }
    let kk = std::f64::consts::FRAC_PI_2 / a;
    (kk, kk * (1.0 - sum))
}

/// The modulus of the elastica `len` long whose inflections are the ends of a chord `d`:
/// `d/len = 2E/K − 1`, the direction there `2 asin k` off the chord.
fn modulus(d: f64, len: f64) -> f64 {
    bisect(1e-6, 0.999, |k| {
        let (kk, e) = elliptic(k);
        2.0 * e / kk - 1.0 - d / len
    })
}

const HEAD: &str = "\
use std
in std.front {
  a := point
  b := point
  fix((0, 0)) a
  fix((60, 0)) b
  strip := curve(a, b)
  length(100) strip
  floor := line(hint((-20, 0)), hint((0, 0)))
  fix((-20, 0)) floor.p1
  fix((0, 0)) floor.p2
";
const TAIL: &str = "}\nstrip minimizes integral(kappa^2 over (p, t, kappa))\n";

fn strip(more: &str) -> String {
    format!("{HEAD}{more}{TAIL}")
}

fn turns(sk: &Sketch) -> [f64; 2] {
    sk.curves[0].turns.expect("a strip has directions").map(|p| sk.params[p as usize].value)
}

fn judged(e: &mut Elaborated) -> (i64, usize, Vec<&'static str>) {
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    (d.dof, d.over.len(), d.extrema.iter().map(|(_, v)| v.name()).collect())
}

/// The strip pinned at both ends: its directions there, its rise `kL/K` at the middle, and its
/// bending everywhere in proportion to how far it stands off the chord, `κ = −β²y`, `β = 2K/L`.
#[test]
fn a_pinned_strip_is_eulers_elastica() {
    let mut e = solved(&strip(""));
    let k = modulus(60.0, 100.0);
    let (kk, _) = elliptic(k);
    let [ta, tb] = turns(&e.sketch);
    let want = 2.0 * k.asin();
    assert!((ta.abs() - want).abs() < 1e-7 && (ta + tb).abs() < 1e-7, "{ta} {tb} against {want}");
    let mid = e.sketch.curve_point(0, 0.5);
    assert!((mid.0 - 30.0).abs() < 1e-7 && (mid.1.abs() - k * 100.0 / kk).abs() < 1e-7, "{mid:?}");
    let (lag, sh) = e.sketch.curve_shape(0).unwrap();
    let beta = 2.0 * kk / 100.0;
    for i in 0..=20 {
        let at = bend::at(&lag, &sh.ends, sh.bent.as_ref().unwrap(), i as f64 / 20.0, false).unwrap();
        assert!((at.point.kappa + beta * beta * at.z[1]).abs() < 1e-9, "{i}: {:?}", at.z);
    }
    assert_eq!(judged(&mut e), (0, 0, vec!["minimum"]));
}

/// The strip clamped level at both ends: its inflections a quarter of the way in, so it is the
/// same elastica at half the size either side, and rises as far.  A clamp is a statement of the
/// direction at an end, `strip tangent(at: a) floor`.
#[test]
fn a_clamped_strip_is_the_elastica_between_its_inflections() {
    let mut e = solved(&strip("  strip tangent(at: a) floor\n  strip tangent(at: b) floor\n"));
    let k = modulus(60.0, 100.0);
    let (kk, _) = elliptic(k);
    let [ta, tb] = turns(&e.sketch);
    assert!(ta.abs() < 1e-9 && tb.abs() < 1e-9, "{ta} {tb}");
    let mid = e.sketch.curve_point(0, 0.5);
    assert!((mid.0 - 30.0).abs() < 1e-7 && (mid.1.abs() - k * 100.0 / kk).abs() < 1e-7, "{mid:?}");
    assert_eq!(judged(&mut e), (0, 0, vec!["minimum"]));
}

/// Clamped at one end alone, the other turns until it carries no moment.
#[test]
fn an_end_nothing_holds_carries_no_moment() {
    let mut e = solved(&strip("  strip tangent(at: a) floor\n"));
    let (lag, sh) = e.sketch.curve_shape(0).unwrap();
    let b = sh.bent.as_ref().unwrap();
    let m = [0.0, 1.0].map(|u| bend::at(&lag, &sh.ends, b, u, false).unwrap().z[5]);
    assert!(turns(&e.sketch)[0].abs() < 1e-9);
    assert!(m[0].abs() > 1e-2 && m[1].abs() < 1e-8, "{m:?}");
    assert_eq!(judged(&mut e), (0, 0, vec!["minimum"]));
}

/// The small deflection: a strip barely longer than its chord is a half sine, its rise
/// `(2/π)√(L(L − d))` to the first order.
#[test]
fn a_strip_barely_pressed_is_a_half_sine() {
    let e = solved(&strip("").replace("length(100)", "length(60.001)"));
    let rise = e.sketch.curve_point(0, 0.5).1;
    let want = 2.0 / std::f64::consts::PI * (60.0f64 * 0.001).sqrt();
    assert!((rise.abs() - want).abs() < 1e-4 * want, "{rise} against {want}");
    for (x, y) in samples(&e.sketch, 0) {
        let sine = rise * (std::f64::consts::PI * x / 60.0).sin();
        assert!((y - sine).abs() < 2e-3 * want, "{x} {y} {sine}");
    }
}

/// An end dragged re-bends the strip, and the freedoms of the drawing are the end's alone.
#[test]
fn a_dragged_end_bends_the_strip_again() {
    let src = strip("").replace("  fix((60, 0)) b\n", "").replace("  b := point\n", "  b := point hint((60, 0))\n");
    let mut e = solved(&src);
    assert_eq!(judged(&mut e).0, 2);
    let b = e.sketch.curves[0].args[1].i();
    let mut drag = gcs_core::decompose::PlanDrag::new(&e.sketch, b, 60.0, 0.0, None, 0.05);
    for f in 1..=10 {
        let x = 60.0 - 4.0 * f as f64;
        let r = drag.move_to(&mut e.sketch, None, x, 0.0);
        assert!(r.success, "frame {f}: {r:?}");
        let (bx, by) = e.sketch.point_xy(b);
        let k = modulus(bx.hypot(by), 100.0);
        let rise = { let m = e.sketch.curve_point(0, 0.5); (m.0 - bx / 2.0).hypot(m.1 - by / 2.0) };
        assert!((rise - k * 100.0 / elliptic(k).0).abs() < 1e-5, "frame {f}: {rise}");
    }
}

/// The shape's derivatives over its ends, its length and its directions are its differences.
#[test]
fn a_bent_shapes_derivatives_are_its_differences() {
    // one that reads the place and the direction as well, so every second derivative is in it
    let text = "kappa^2 * (1 + 0.1 * t.x * p.y / 10mm) + 0.0001 * p.y * t.x / 1mm^3 + 0.02 * kappa / 1mm";
    let lag = Lagrangian::compile(&[(1.0, text)], false, Units::default()).unwrap();
    assert!(lag.bends());
    let o = [1.0, 2.0, 61.0, -3.0, 90.0, 0.7, -0.5];
    let ends = Ends::bent(&o);
    let b = bend::solve(&lag, &ends, None).unwrap();
    for u in [0.0, 0.13, 0.5, 0.77, 1.0] {
        let at = bend::at(&lag, &ends, &b, u, true).unwrap();
        for c in 0..8 {
            let h = if c == 0 { 1e-5 } else { 1e-5 * o[c - 1].abs().max(1.0) };
            let near = |s: f64| {
                let mut oo = o;
                if c > 0 { oo[c - 1] += s * h; }
                let e = Ends::bent(&oo);
                let bb = bend::solve(&lag, &e, Some((&ends, &b))).unwrap();
                bend::at(&lag, &e, &bb, if c == 0 { u + s * h } else { u }, false).unwrap().z
            };
            if c == 0 && (u == 0.0 || u == 1.0) { continue; }
            let (p, m) = (near(1.0), near(-1.0));
            for r in 0..6 {
                let fd = (p[r] - m[r]) / (2.0 * h);
                let an = at.dz[r * 8 + c];
                assert!((fd - an).abs() < 1e-5 * (1.0 + an.abs()), "u {u} row {r} col {c}: {fd} against {an}");
            }
        }
    }
}

/// The rows a strip's drawing compiles differentiate exactly: its moments, its tangencies, and a
/// free line touching it between its ends.
#[test]
fn a_strips_rows_differentiate_exactly() {
    for more in ["", "  strip tangent(at: a) floor\n",
                 "  l := line(hint((10, 25)), hint((50, 25)))\n  strip tangent l\n"] {
        let e = read(&strip(more)).0;
        crate::common::fd_jacobian(&e.sketch, 1e-5);
    }
}

/// The same strip whatever it is drawn in: a row says as much of one a metre long.
#[test]
fn a_strip_is_the_same_at_any_size() {
    let rise = |s: f64| {
        let src = strip("").replace("(60, 0)", &format!("({}, 0)", 60.0 * s))
            .replace("length(100)", &format!("length({})", 100.0 * s));
        solved(&src).sketch.curve_point(0, 0.5).1.abs() / s
    };
    let one = rise(1.0);
    for s in [1e-2, 1e2] {
        assert!((rise(s) - one).abs() < 1e-7 * one, "{s}: {} against {one}", rise(s));
    }
}

/// What a strip refuses: geometry held against it between its ends, a third name twice, and a
/// curvature nothing named.
#[test]
fn a_strip_is_held_at_its_ends_alone() {
    let codes = |src: &str| -> Vec<String> {
        read(src).1.iter().map(|d| d.split(":").next().unwrap_or("").to_string()).collect()
    };
    let peg = "  m := point\n  fix((30, 10)) m\n  m coincident strip\n";
    assert_eq!(codes(&strip(peg)), ["E040"]);
    assert!(!codes(&strip("").replace("over (p, t, kappa)", "over (p, t, t)")).is_empty());
    assert_eq!(codes(&strip("").replace("over (p, t, kappa)", "over (p, t)"))[0], "E101");
    let rod = "  rod := line(hint((20, 40)), hint((40, 40)))\n  strip touches rod\n";
    assert_eq!(codes(&strip(rod)), ["E040"]);
    // nor is a point under a name the integral did not give it
    assert_eq!(codes(&strip("").replace("kappa^2 over (p, t, kappa)", "p.y over q"))[0], "E101");
}

/// The library's strip: its far end's two freedoms the drawing's only ones, and a minimum.
#[test]
fn the_library_strip_is_a_minimum() {
    let mut e = solved(gcs_core::examples::source("strip").unwrap());
    assert_eq!(judged(&mut e), (2, 0, vec!["minimum"]));
    let (lag, sh) = e.sketch.curve_shape(0).unwrap();
    let end = bend::at(&lag, &sh.ends, sh.bent.as_ref().unwrap(), 1.0, false).unwrap();
    assert!(turns(&e.sketch)[0].abs() < 1e-9 && end.z[5].abs() < 1e-8, "{:?}", end.z);
}

/// A copy carries the strip, its directions and its energy, and bends the same way; written back,
/// the source is as it was.
#[test]
fn a_copied_strip_bends_again() {
    use gcs_core::model::{EntKind, EntRef};
    let src = strip("  strip tangent(at: a) floor\n");
    let e = solved(&src);
    let all: Vec<EntRef> = (0..e.sketch.points.len()).map(EntRef::point)
        .chain((0..e.sketch.lines.len()).map(|i| EntRef::new(EntKind::Line, i)))
        .chain([EntRef::new(EntKind::Curve, 0)]).collect();
    let mut copied = gcs_core::graft::copy(&e.sketch, &all);
    let r = gcs_core::solve::solve(&mut copied, Default::default());
    assert!(r.success, "{}", r.message);
    assert!((0..2).all(|i| (turns(&copied)[i] - turns(&e.sketch)[i]).abs() < 1e-9));
    for (p, q) in samples(&copied, 0).into_iter().zip(samples(&e.sketch, 0)) {
        assert!((p.0 - q.0).hypot(p.1 - q.1) < 1e-9, "{p:?} against {q:?}");
    }
    let hints = gcs_core::edit::commit_seeds(&e, &e.sketch, &e.program).text;
    assert!(hints.contains("integral(kappa^2 over (p, t, kappa))"), "{hints}");
}

/// A strip whose every millimetre costs something as well settles its own length: `H = 0` at its
/// end, and a little shorter or longer it stores more.
#[test]
fn a_strip_that_pays_for_its_length_settles_it() {
    let src = strip("  up := line(hint((0, 0)), hint((0, 20)))\n  fix((0, 0)) up.p1\n  fix((0, 20)) up.p2\n  \
                     strip tangent(at: a) up\n  strip tangent(at: b) up\n")
        .replace("  length(100) strip\n", "")
        .replace("kappa^2 over", "kappa^2 + 0.002 / 1mm^2 over");
    let mut e = solved(&src);
    assert_eq!(judged(&mut e), (0, 0, vec!["minimum"]));
    let (lag, sh) = e.sketch.curve_shape(0).unwrap();
    let energy = |len: f64| -> f64 {
        let ends = Ends { len, ..sh.ends.clone() };
        let b = bend::solve(&lag, &ends, Some((&sh.ends, sh.bent.as_ref().unwrap()))).unwrap();
        // Simpson's rule on `κ² + c`
        let f = |u: f64| bend::at(&lag, &ends, &b, u, false).unwrap().point.kappa.powi(2) + 0.002;
        (0..200).map(|i| {
            let u = i as f64 / 200.0;
            (f(u) + 4.0 * f(u + 0.0025) + f(u + 0.005)) * len / 1200.0
        }).sum()
    };
    let (l, at) = (sh.ends.len, energy(sh.ends.len));
    assert!(l > 61.0 && energy(l * 1.02) > at && energy(l * 0.98) > at, "{l}: {at}");
    assert!(((energy(l * 1.001) - energy(l * 0.999)) / at).abs() < 1e-7);
}

/// With nothing holding its length and nothing it costs, a pinned strip stands still where its
/// posts push it no way — Euler's rectangular elastica, `k = 1/√2`, leaving its chord square — and
/// stores less both shorter and longer, so it is no minimum.
#[test]
fn a_strip_of_no_stated_length_is_the_rectangular_elastica() {
    let mut e = solved(&strip("").replace("  length(100) strip\n", ""));
    let (kk, el) = elliptic(0.5f64.sqrt());
    let len = e.sketch.params[e.sketch.curves[0].length.unwrap() as usize].value;
    assert!((len - 60.0 / (2.0 * el / kk - 1.0)).abs() < 1e-6, "{len}");
    assert!(turns(&e.sketch).iter().all(|t| (t.abs() - std::f64::consts::FRAC_PI_2).abs() < 1e-7));
    assert_eq!(judged(&mut e), (0, 0, vec!["saddle"]));
}

/// A strip of no stated length passes a point the drawing places, which sets how long it is.
#[test]
fn a_placed_point_sets_a_strips_length() {
    let mut e = solved(&strip("  m := point\n  fix((30, 25)) m\n  m coincident strip\n")
        .replace("  length(100) strip\n", ""));
    let len = e.sketch.params[e.sketch.curves[0].length.unwrap() as usize].value;
    let k = modulus(60.0, len);
    let mid = e.sketch.curve_point(0, 0.5);
    assert!((mid.1 - 25.0).abs() < 1e-7 && (k * len / elliptic(k).0 - 25.0).abs() < 1e-6, "{len} {mid:?}");
    assert_eq!(judged(&mut e).0, 0);
}

/// Which way a strip bows its energy does not say: its left of the way from `a` to `b`, or the side
/// a point drawn on it stands.
#[test]
fn a_strip_bows_to_its_left_or_to_a_point_on_it() {
    let rise = |more: &str, ends: &str| {
        solved(&strip(more).replace("curve(a, b)", ends)).sketch.curve_point(0, 0.5).1
    };
    let clamps = "  strip tangent(at: a) floor\n  strip tangent(at: b) floor\n";
    for more in ["", clamps] {
        assert!(rise(more, "curve(a, b)") > 30.0, "{more}");
        assert!(rise(more, "curve(b, a)") < -30.0, "{more}");
    }
    let on = |y: i32| format!("  m := point hint((30, {y}))\n  m coincident strip\n");
    assert!(rise(&on(20), "curve(a, b)") > 30.0 && rise(&on(-20), "curve(a, b)") < -30.0);
}

/// A strip held in a direction by a free line takes the line's: the clamp is a relation like any
/// other, and the line turned turns the strip.
#[test]
fn a_strip_follows_the_line_clamping_it() {
    for deg in [-20.0f64, 10.0, 35.0] {
        let e = solved(&strip(&format!(
            "  arm := line(a, hint((20, 0)))\n  length(20) arm\n  floor angle({deg}deg) arm\n  \
             strip tangent(at: a) arm\n")));
        let off = (turns(&e.sketch)[0] - deg.to_radians()).sin();
        assert!(off.abs() < 1e-8, "{deg}: {:?}", turns(&e.sketch));
    }
}
