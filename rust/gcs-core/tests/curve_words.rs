//! `std.curves` (#339 D6, [0.355]): a curve that bends by a law of its length, and a point towed on
//! a bar whose other end runs along a path, each against a closed form or an integration of its own.

use crate::common::{build, solved};
use crate::traced_rates::{curve, errors, fresnel, towed_from};
use gcs_core::model::Sketch;
use gcs_core::program::Elaborated;

/// Where the curve `name` is at `t`.
fn at(e: &Elaborated, sk: &Sketch, name: &str, t: f64) -> [f64; 2] {
    let (x, y) = sk.curve_point(curve(e, name), t);
    [x, y]
}

/// `v` turned by `deg`.
fn turned(deg: f64, v: [f64; 2]) -> [f64; 2] {
    let (s, c) = deg.to_radians().sin_cos();
    [c * v[0] - s * v[1], s * v[0] + c * v[1]]
}

/// **A curve by how it bends**: at every heading a constant curvature is the circular arc of radius
/// `1 / k`, to the left where it is positive and to the right where it is negative; none is the
/// straight; and one linear in the length is the Fresnel spiral.  Both ways from the start, and in a
/// document of inches, whose curvature is one over an inch.  (Held to 1e-8 over 60: the heading is
/// solved, to 1e-10 or so over a tangent that is 0.4 long in inches.)
#[test]
fn a_curve_bends_by_the_law_it_is_given() {
    for unit in ["mm", "in"] {
        for heading in [0.0, 50.0, 90.0, 135.0, 180.0, 260.0, 330.0] {
            let [x, y] = turned(heading, [10.0, 0.0]);
            let e = build(&format!("unit {unit}
use std
use std.curves
component Clothoid(from: point, along: line, A: Length, s: Length) gives (c: group) {{
  c := std.curves.Bending(from, along, k: s / A^2, s: s)
}}
in std.front {{
  o := point
  x := point
  fix((7, -4)) o
  fix(({}, {})) x
  way := line(o, x)
}}
left := trace(std.curves.Bending(o, way, k: 1 / 30{unit}, s: 0).p over s in (-60, 60))
right := trace(std.curves.Bending(o, way, k: -1 / 30{unit}, s: 0).p over s in (-60, 60))
straight := trace(std.curves.Bending(o, way, k: 0, s: 0).p over s in (-60, 60))
spiral := trace(Clothoid(o, way, A: 50, s: 0).c.p over s in (-60, 60))
", 7.0 + x, y - 4.0));
            let sk = solved(&e);
            for i in 0..=8 {
                let s = -60.0 + 15.0 * i as f64;
                let arc = |r: f64| [r * (s / r).sin(), r - r * (s / r).cos()];
                let f = fresnel(50.0, s);
                for (name, want) in [("left", arc(30.0)), ("right", arc(-30.0)),
                                     ("straight", [s, 0.0]), ("spiral", [f.0, f.1])] {
                    let (p, w) = (at(&e, &sk, name, s), turned(heading, want));
                    assert!((p[0] - 7.0 - w[0]).hypot(p[1] + 4.0 - w[1]) < 1e-8,
                            "{name} at {s}, heading {heading} in {unit}: {p:?} against {w:?}");
                }
            }
        }
    }
}

/// **A tow over any path**, its bar set off all round: over a line, an arc and a spline it ends
/// where an integration of its own does.
#[test]
fn a_bar_is_towed_from_wherever_it_starts() {
    for bearing in [0.0, 35.0, 90.0, 145.0, 200.0, 270.0, 325.0] {
        let off = turned(bearing, [30.0, 0.0]);
        let e = build(&format!("unit mm
use std
use std.curves
in std.front {{
  o := point
  e := point
  c := point
  s1 := point
  s2 := point
  y := point
  fix((0mm, 0mm)) o
  fix((80mm, 0mm)) e
  fix((40mm, 0mm)) c
  fix((30mm, 40mm)) s1
  fix((60mm, -40mm)) s2
  fix(({}, {})) y
  way := line(y, o)
  straight := line(o, e)
  bend := arc(center: c, start: o, end: e)
  wavy := spline(o, s1, s2, e)
}}
t_straight := trace(std.curves.Towed(straight, way, a: 30mm, u: 0).p over u in (0, 1))
t_bend := trace(std.curves.Towed(bend, way, a: 30mm, u: 0).p over u in (0, 1))
t_wavy := trace(std.curves.Towed(wavy, way, a: 30mm, u: 0).p over u in (0, 1))
", off[0], off[1]));
        let sk = solved(&e);
        let pi = std::f64::consts::PI;
        let wavy = |t: f64| {
            let s = 1.0 - t;
            let (b, c, d) = (3.0 * t * s * s, 3.0 * t * t * s, t * t * t);
            [30.0 * b + 60.0 * c + 80.0 * d, 40.0 * b - 40.0 * c]
        };
        for (name, want) in [
            ("t_straight", towed_from(off, |u| [80.0 * u, 0.0])),
            ("t_bend", towed_from(off, |u| [40.0 - 40.0 * (pi * u).cos(), -40.0 * (pi * u).sin()])),
            ("t_wavy", towed_from(off, wavy)),
        ] {
            let p = at(&e, &sk, name, 1.0);
            assert!((p[0] - want[0]).hypot(p[1] - want[1]) < 1e-6,
                    "{name} from {bearing}: {p:?} against {want:?}");
        }
    }
}

/// **A drawn curve whose law is handed in runs with its caller**: `cl.c.p over s` runs `cl`'s `s`,
/// which `k: s / A^2` reads, as the same call written in place does.  Its inner `s` run alone would
/// hold `k` at the drawn `0`: a straight line.
#[test]
fn a_drawn_instance_handed_the_running_number_runs_with_its_caller() {
    let e = build("unit mm
use std
use std.curves
component Clothoid(from: point, along: line, A: Length, s: Length) gives (c: group) {
  c := std.curves.Bending(from, along, k: s / A^2, s: s)
}
in std.front {
  o := point
  x := point
  fix((0mm, 0mm)) o
  fix((10mm, 0mm)) x
  way := line(o, x)
  cl := Clothoid(o, way, A: 50mm, s: 0mm)
}
drawn := trace(cl.c.p over s in (0mm, 80mm))
");
    let sk = solved(&e);
    for s in [20.0, 50.0, 80.0] {
        let (p, w) = (at(&e, &sk, "drawn", s), fresnel(50.0, s));
        assert!((p[0] - w.0).hypot(p[1] - w.1) < 1e-9, "at {s}: {p:?} against {w:?}");
    }
}

/// **A curvature is one over a length** (§3.3): a radius given for one is refused where it is
/// called, saying what each is.
#[test]
fn a_radius_is_no_curvature() {
    let errs = errors("unit mm\nuse std\nuse std.curves\nin std.front {\n  o := point\n  x := point
  fix((0, 0)) o\n  fix((9, 0)) x\n  way := line(o, x)\n}
t := trace(std.curves.Bending(o, way, k: 30mm, s: 0).p over s in (0, 60))\n");
    assert!(errs.iter().any(|e| e.contains("`k` is Length^-1, and this is Length")), "{errs:?}");
}
