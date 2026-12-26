//! **A bound at every point of a curve, or at some** (§9.6, #74): `every q in path: q distance(<=
//! 4mm) g`.  The point is no unknown of the drawing and the bound no row; a drawing that breaks it
//! is moved, along the freedom its rows leave, to where the whole curve keeps it.
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::model::{EntKind, Sketch};
use gcs_core::program::Elaborated;
use gcs_core::report::ranged_texts;
use gcs_core::solve::{solve, SolveOpts, BOUND_BROKEN};

use crate::common::{at, ent, read, refused, text::solved};

/// A spline over a level line of 60, its two inner points free and seeded well off it.
const BOW: &str = "unit mm\nuse std\nin std.front {\n  o := point\n  fix((0, 0)) o\n  c := point\n  \
                   fix((60, 0)) c\n  g := line(o, c)\n  a := point hint((20, 25))\n  b := point \
                   hint((40, -5))\n  path := spline(o, a, b, c)\n  peg := point\n  fix((30, 40)) \
                   peg\n}\n";

/// The spline `path`'s points in the front plane, read here at 2001 places.
fn path(sk: &Sketch) -> Vec<[f64; 3]> {
    let on = (0..sk.splines.len()).map(|i| gcs_core::model::EntRef::new(EntKind::Spline, i)).next();
    let p = gcs_core::path::Path::read(sk, on.unwrap()).unwrap();
    let (a, b) = p.domain();
    (0..=2000).map(|k| p.point(a + (b - a) * f64::from(k) / 2000.0)).collect()
}

fn far(p: &[f64; 3], q: [f64; 3]) -> f64 {
    p.iter().zip(q).map(|(a, b)| (a - b).powi(2)).sum::<f64>().sqrt()
}

/// How near the spline `path` comes to `q`: the nearest of the 2001 places, closed in on by thirds
/// between the two beside it.
fn nearest(sk: &Sketch, q: [f64; 3]) -> f64 {
    let near = |(k, p): (usize, &[f64; 3])| (far(p, q), k);
    let k = path(sk).iter().enumerate().map(near).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap().1;
    let on = gcs_core::model::EntRef::new(EntKind::Spline, 0);
    let p = gcs_core::path::Path::read(sk, on).unwrap();
    let (a, b) = p.domain();
    let on = |k: usize| a + (b - a) * k as f64 / 2000.0;
    let (mut lo, mut hi) = (on(k.saturating_sub(1)), on((k + 1).min(2000)));
    let off = |t: f64| far(&p.point(t), q);
    for _ in 0..60 {
        let third = (hi - lo) / 3.0;
        if off(lo + third) < off(hi - third) { hi -= third } else { lo += third }
    }
    off(0.5 * (lo + hi))
}

/// The band is met everywhere, reached, and takes no freedom: the same drawing without it has as
/// much.
#[test]
fn a_curve_is_kept_within_a_band() {
    let mut e = solved(&format!("{BOW}every q in path: q distance(<= 4mm) g\n"));
    let off = path(&e.sketch).iter().map(|p| p[2].abs()).fold(0.0, f64::max);
    assert!((off - 4.0).abs() < 1e-4, "the path comes {off} from the line");
    let free = |e: &mut Elaborated| diagnose(&mut e.sketch, DiagnoseOptions::default()).dof;
    assert_eq!(free(&mut e), free(&mut solved(BOW)));
    // the point is nobody's: not drawn, not counted
    let q = e.sketch.constraints.iter().find_map(|c| c.ranged).unwrap();
    assert!(q.every && e.sketch.undrawn().contains(&q.point));
}

/// The step taken is the least: nothing that kept the bound already is moved.
#[test]
fn a_band_kept_already_moves_nothing() {
    let free = solved(BOW);
    let banded = solved(&format!("{BOW}every q in path: q distance(<= 80mm) g\n"));
    for n in ["a", "b"] {
        assert_eq!(at(&free, n), at(&banded, n));
    }
}

/// `some`: one place is enough, and the path comes just near enough to the peg.  Any measure that
/// takes a point is taken: from a point, from a line, along a direction.
#[test]
fn some_point_of_a_curve_is_near() {
    let e = solved(&format!("{BOW}some q in path: q distance(<= 2mm) peg\n"));
    let near = nearest(&e.sketch, at(&e, "peg"));
    assert!((near - 2.0).abs() < 1e-6, "the path comes to {near} of the peg");
    let e = solved(&format!("{BOW}every q in path: g.p1 distance(in: (-1mm, 6mm), along: std.z) q\n"));
    let (lo, hi) = path(&e.sketch).iter().map(|p| p[2])
        .fold((f64::MAX, f64::MIN), |(l, h), z| (l.min(z), h.max(z)));
    assert!(lo > -1.0 - 1e-5 && hi < 6.0 + 1e-5, "{lo} to {hi}");
}

/// Two bounds of one curve, and a plain one beside them, hold together.
#[test]
fn bounds_along_a_curve_hold_together() {
    let e = solved(&format!("{BOW}every q in path: q distance(<= 9mm) g\nsome q in path: g.p1 \
                             distance(>= 9mm, along: std.z) q\ng.p1 distance(>= 0mm, along: std.z) \
                             b\n"));
    let top = path(&e.sketch).iter().map(|p| p[2]).fold(f64::MIN, f64::max);
    assert!((top - 9.0).abs() < 1e-4, "{top}");
    assert!(at(&e, "b")[2] > -1e-6);
}

/// Along a circle, an arc and a line, whose sizes solve.
#[test]
fn a_round_and_a_line_are_read_along() {
    let e = solved("unit mm\nuse std\nin std.front {\n  o := point\n  fix((0, 0)) o\n  peg := \
                    point\n  fix((10, 0)) peg\n  k := circle(center: o) hint(r: 12)\n  far := point \
                    hint((40, 5))\n  l := line(o, far)\n}\nevery q in k: q distance(>= 25mm) \
                    peg\nevery q in l: q distance(<= 30mm) o\n");
    let r = e.sketch.radius_value(ent(&e, "k"));
    assert!((r - 35.0).abs() < 1e-4, "{r}");
    let p = at(&e, "far");
    assert!((p[0].hypot(p[2]) - 30.0).abs() < 1e-4, "{p:?}");
}

/// A curve in space, read in space.
#[test]
fn a_curve_in_space_is_kept_near_a_line() {
    let e = solved("unit mm\nuse std\no := point\nfix((0, 0, 0)) o\na := point hint((20, 25, 9))\nb \
                    := point hint((40, -5, 30))\nc := point\nfix((60, 0, 0)) c\npath := spline(o, a, \
                    b, c)\ng := line(o, c)\nevery q in path: q distance(<= 5mm) g\n");
    let off = path(&e.sketch).iter().map(|p| p[1].hypot(p[2])).fold(0.0, f64::max);
    assert!((off - 5.0).abs() < 1e-4, "{off}");
}

/// **`level_stride.sv`**: a traced path kept within a band.  The path is read here at places of its
/// own, and Jansen's rods, which leave the band, are what it started from.
#[test]
fn a_traced_stance_is_kept_level() {
    let e = solved(include_str!("../../examples/generation/level_stride.sv"));
    let sk = &e.sketch;
    let ground = at(&e, "ground")[2];
    // each place read alone, cold: marched from the leg as drawn, wherever its hints lead there
    let toe = ent(&e, "path").i();
    let ys: Vec<f64> = (0..=700).map(|k| {
        let mut cold = gcs_core::locus::Scratch::new();
        sk.curve_reaches(toe, -70.0 + 120.0 * f64::from(k) / 700.0, &mut cold).unwrap().1
    }).collect();
    let (lo, hi) = ys.iter().fold((f64::MAX, f64::MIN), |(l, h), &y| (l.min(y), h.max(y)));
    assert!(lo > ground - 1e-5 && hi < ground + 0.25 + 1e-5, "{lo} to {hi} over {ground}");
    let rod = |n| sk.params[sk.free_vars[n] as usize].value;
    for (n, jansen) in [("leg.h", 65.7), ("leg.i", 49.0), ("leg.g", 36.7)] {
        assert!((rod(n) - jansen).abs() < 1.0, "{n} solved to {}", rod(n));
    }
}

/// A bound no drawing keeps fails, and names itself.
#[test]
fn a_band_that_cannot_be_kept_is_said() {
    let mut e = read(&format!("{BOW}every q in g: q distance(<= 30mm) g.p1\n"));
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(!r.success && r.status == BOUND_BROKEN, "{}", r.message);
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert_eq!(d.bounds_violated.len(), 1);
    let said = ranged_texts(&e.sketch, &e.map).join("\n");
    assert!(said.starts_with("every q in g: q distance(<= 30mm) o is broken: at its nearest to \
                              breaking 60mm at (60mm, 0mm, 0mm)"), "{said}");
}

/// The report says what was read and that it is sampled.
#[test]
fn the_report_says_it_is_sampled() {
    let e = solved(&format!("{BOW}every q in path: q distance(<= 4mm) g\n"));
    let said = ranged_texts(&e.sketch, &e.map);
    assert_eq!(said.len(), 1);
    assert!(said[0].starts_with("every q in path: q distance(<= 4mm) g holds: ")
        && said[0].ends_with("read at 240 places along `path` and closed on between them, so \
                              sampled and not proved"), "{}", said[0]);
}

/// The statement is printed as it was written, travels as JSON, and is lifted back.
#[test]
fn the_statement_goes_round() {
    let (every, some) = ("every q in path: q distance(<= 9mm) g", "some q in path: peg distance(<= 35mm) q");
    for line in [every.to_string(), some.to_string(), format!("{every}\n{some}")] {
        let src = format!("{BOW}{line}\n");
        let (mut prog, errs) = crate::common::parse(&src);
        assert!(errs.is_empty(), "{errs:?}");
        let printed = gcs_core::syntax::render_flat(&mut prog).unwrap().to_string();
        assert!(printed.contains(&line), "{printed}");
        assert!(!printed.contains('#'), "{printed}");
        let e = solved(&src);
        let back = gcs_core::io::from_json(&gcs_core::io::to_json(&e.sketch)).unwrap();
        let ranged = |sk: &Sketch| sk.constraints.iter().filter_map(|c| c.ranged).collect::<Vec<_>>();
        assert_eq!(ranged(&back), ranged(&e.sketch));
        let lifted = gcs_core::program::dumps(&e.sketch);
        assert!(!lifted.contains('#'), "{lifted}");
        let again = solved(&lifted);
        assert_eq!(ranged(&again.sketch).len(), line.lines().count(), "{lifted}");
        let direct = gcs_core::program::elaborate(&gcs_core::program::to_program(&e.sketch));
        assert_eq!(ranged(&direct.sketch).len(), line.lines().count(), "{:?}", direct.diags);
        assert_eq!(again.sketch.points.len(), e.sketch.points.len(), "{lifted}");
    }
}

/// In a component each copy has its own band, and its own point.
#[test]
fn each_copy_of_a_component_has_its_own() {
    let e = crate::common::read_past_promise(
        "unit mm\nuse std\ncomponent Bow(o: point, c: point, band: Length) {\n  a := point \
         hint((20, 25))\n  g := line(o, c)\n  path := spline(o, a, a, c)\n  every q in g: a \
         distance(<= band) q\n}\nin std.front {\n  o := point\n  fix((0, 0)) o\n  c := point\n  \
         fix((9, 0)) c\n  d := point\n  fix((0, 9)) d\n  one := Bow(o, c, band: 12mm)\n  two := \
         Bow(o, d, band: 15mm)\n}\n");
    let sk = crate::common::solved(&e);
    let far_from = |n: &str, ends: [&str; 2]| {
        let p = sk.world_point(ent(&e, n).i());
        ends.map(|q| far(&p, sk.world_point(ent(&e, q).i()))).into_iter().fold(0.0, f64::max)
    };
    assert!((far_from("one.a", ["o", "c"]) - 12.0).abs() < 1e-4);
    assert!((far_from("two.a", ["o", "d"]) - 15.0).abs() < 1e-4);
}

/// What says nothing of a curve's points, or nothing a solve can hold, is refused by name.
#[test]
fn what_is_no_bound_along_a_curve_is_refused() {
    let no = |line: &str, needle: &str, at: &str| {
        refused(&format!("{BOW}{line}\n"), "E040", needle, at);
    };
    no("every q in path: q distance(4mm) peg", "is a bound",
       "q distance(4mm) peg");
    no("every q in peg: q distance(<= 4mm) g", "this is a point", "peg");
    no("in std.top { every q in path: q distance(<= 4mm) std.origin }", "not drawn in `std.top`", "path");
    // a set is no curve, and being in one is not read along one yet
    no("keep := { p | p distance(<= 5mm) g }\nevery q in keep: q distance(<= 9mm) g", "this is a set",
       "keep");
    no("keep := { p | p distance(<= 5mm) g }\nevery q in path: q in keep", "not yet as being in a set",
       "in");
    for (line, needle) in [
        ("every q in path: peg distance(<= 4mm) g", "say what holds of the points of a curve"),
        ("every q in path, r in g: q distance(<= 4mm) r", "one point of one curve at a time"),
        ("every peg in path: peg distance(<= 4mm) g", "`peg` is declared already"),
    ] {
        let (_, errs, _) = gcs_core::library::parse_linked(&format!("{BOW}{line}\n"));
        assert!(errs.iter().any(|e| e.message.contains(needle)), "{line}: {errs:?}");
    }
}
