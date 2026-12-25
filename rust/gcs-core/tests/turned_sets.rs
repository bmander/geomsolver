//! **A face turned about a line off its plane** (#49 item 8): `some t in (a, b): p in sec
//! at(under: ax) t`, `ax` anywhere but square to the face, is the set it says — each point of the
//! face at every roll of the interval (`solid::carried`, `Crossing::Round`).  Built exactly by the
//! kernel, held to its closed form `θ sin β A m` (`A` the face's area, `m` how far its centroid
//! stands from the plane through the line square to its own, `β` the angle between the line and the
//! face's normal), and read by a field held here to the set's own definition, point by point.
use gcs_core::brep::props;
use gcs_core::program::Elaborated;
use gcs_core::rng::Rng;
use gcs_core::solid::region::{general, route, Route};
use std::f64::consts::{PI, TAU};

use crate::common::{ent, text::solved};

/// A 4 by 2 rectangle about (12, 3) in a plane 5 off the vertical `ax`, its normal `NORMAL` in the
/// plane's own upright frame: turned about `ax` by `INTERVAL`.
const OFF: &str = "\
unit mm
use std
use std.shapes
use std.solids (cut)
in std.front {
  a := point
  fix((0, 0)) a
  b := point
  fix((0, 10)) b
  ax := line(a, b)
}
off := plane
fix(origin == (0, 5, 0)) off
fix(dir == (1, 0, 0)) off.u
fix(dir == (0, UP)) off.v
in off {
  k := point
  fix((AT, 3)) k
  r := std.shapes.CenteredRectangle(k, w: 4mm, h: 2mm)
  sec := face(r.loop)
}
";

fn off(up: &str, at: &str, solid: &str) -> String {
    format!("{}{solid}\n", OFF.replace("UP", up).replace("AT", at))
}

fn swept(interval: &str) -> String {
    format!("s := solid({{ p | some t in ({interval}): p in sec at(under: ax) t }})")
}

fn volume(e: &Elaborated, name: &str) -> f64 {
    let i = ent(e, name).i();
    let b = e.sketch.exact_solid(i).unwrap_or_else(|m| panic!("`{name}`: {m}"));
    props::volume(&b.brep)
}

fn close(got: f64, want: f64, tol: f64) {
    assert!((got - want).abs() <= tol * want.abs(), "{got} against {want}");
}

const LEANS: [(&str, [f64; 2]); 2] = [("0, 1", [0.0, 1.0]), ("0.6, 0.8", [0.6, 0.8])];

/// Exact, whole and in part, whichever way it runs and wherever it starts, its plane along the
/// line or leaning to it.
#[test]
fn a_turn_about_a_line_off_the_plane_is_built_exactly() {
    for (up, [_, sin]) in LEANS {
        for (interval, turn) in [("0deg, 360deg", TAU), ("0deg, 90deg", PI / 2.0),
                                 ("-30deg, 200deg", 230f64.to_radians())] {
            let e = solved(&off(up, "12", &swept(interval)));
            let i = ent(&e, "s").i();
            assert!(matches!(route(&e.sketch, i), Ok(Route::Carried(Ok(_)))), "{up} {interval}");
            close(volume(&e, "s"), turn * sin * 8.0 * 12.0, 1e-7);
        }
    }
}

/// The field is the set by its definition: a point is in it where, turned back by some roll of the
/// interval, it is in the face — the circle through the point meets the face's plane in two points,
/// each tried here — and no two of its values differ by more than their points stand apart.
#[test]
fn its_field_is_the_set_and_one_lipschitz() {
    let mut rng = Rng::new(498);
    for (up, [vy, vz]) in LEANS {
        for (interval, a, b) in [("0deg, 360deg", 0.0, TAU), ("20deg, 100deg", 20f64.to_radians(), 100f64.to_radians())] {
            let e = solved(&off(up, "12", &swept(interval)));
            let field = general(&e.sketch, ent(&e, "s").i()).unwrap();
            // p in the set, by how much of a length each test holds or fails by
            let margin = |p: [f64; 3]| -> f64 {
                let v = p[2] / vz;
                let y = 5.0 + v * vy;
                let x2 = p[0] * p[0] + p[1] * p[1] - y * y;
                if x2 < 0.0 { return -1.0 }
                [1.0, -1.0].iter().map(|s| {
                    let x = s * x2.sqrt();
                    let face = (2.0 - (x - 12.0).abs()).min(1.0 - (v - 3.0).abs());
                    let t = (p[1].atan2(p[0]) - y.atan2(x) - a).rem_euclid(TAU);
                    let roll = if b - a >= TAU { 1.0 } else if t <= b - a { t.min(b - a - t) }
                        else { -(t - (b - a)).min(TAU - t) };
                    face.min(roll)
                }).fold(f64::NEG_INFINITY, f64::max)
            };
            let draw = |rng: &mut Rng| [rng.uniform(-18.0, 18.0), rng.uniform(-18.0, 18.0), rng.uniform(-1.0, 6.0)];
            let (mut within, mut last) = (0, draw(&mut rng));
            for k in 0..20000 {
                let p = if k % 2 == 0 { draw(&mut rng) } else {
                    // a neighbour of the last, for the slope between them
                    [last[0] + rng.uniform(-0.05, 0.05), last[1] + rng.uniform(-0.05, 0.05), last[2] + rng.uniform(-0.05, 0.05)]
                };
                let (f, m) = (field.value(p), margin(p));
                if m.abs() > 1e-6 { assert_eq!(f < 0.0, m > 0.0, "{up} {interval} at {p:?}: {f}, {m}") }
                within += usize::from(m > 0.0);
                let apart = (0..3).map(|i| (p[i] - last[i]).powi(2)).sum::<f64>().sqrt();
                let slope = (f - field.value(last)).abs();
                assert!(slope <= apart * (1.0 + 1e-9) + 1e-12, "{up} {interval}: {slope} over {apart} at {p:?}");
                last = p;
            }
            assert!(within > 150, "{within}");
        }
    }
}

/// `std.solids.Revolution` is that set, and says it too; and cut from a disc, the ring takes its
/// volume.
#[test]
fn the_word_is_the_set_and_a_body_takes_it() {
    let word = "s := solid(std.solids.Revolution(sec, about: ax, from: 0deg, to: 90deg))";
    close(volume(&solved(&off("0, 1", "12", word)), "s"), PI / 2.0 * 96.0, 1e-7);
    let cut = format!("{}\nin std.top {{\n  o := point\n  fix((0, 0)) o\n  rim := circle(center: o) hint(r: 20)\n  \
        radius(20mm) rim\n}}\nbody := solid(std.solids.Prism(face(rim), from: 0mm, to: 10mm))\ns cut body",
        swept("0deg, 360deg"));
    close(volume(&solved(&off("0, 1", "12", &cut)), "body"), PI * 4000.0 - TAU * 96.0, 1e-7);
}

/// A face clear of the plane through the line square to its own is built, however near it comes and
/// whichever side it is on, and one that touches it or crosses it is refused; one square to the line
/// sweeps no volume.  Each says so.
#[test]
fn what_meets_itself_or_sweeps_nothing_is_refused() {
    // the rectangle is 4 across: its near side at 0.001, at nothing and at -0.001 out
    for side in ["", "-"] {
        for interval in ["0deg, 90deg", "0deg, 360deg"] {
            let e = solved(&off("0, 1", &format!("{side}2.001"), &swept(interval)));
            let turn = if interval.contains("90") { PI / 2.0 } else { TAU };
            close(volume(&e, "s"), turn * 8.0 * 2.001, 1e-7);
            for at in ["2", "1.999"] {
                let e = solved(&off("0, 1", &format!("{side}{at}"), &swept(interval)));
                let why = e.sketch.exact_solid(ent(&e, "s").i()).err().expect("refused");
                assert!(why.to_string().contains("stands clear"), "{side}{at}: {why}");
            }
        }
    }
    let (p, errors, _) = gcs_core::library::parse_linked(&off("1, 0", "12", &swept("0deg, 90deg")));
    assert!(errors.is_empty(), "{errors:?}");
    let e = gcs_core::program::elaborate(&p);
    assert!(e.errors().any(|d| d.code.as_str() == "E081" && d.message.contains("no volume")));
}
