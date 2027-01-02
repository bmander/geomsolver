//! **What a document is told of half a ball cut a hair beside its poles** (#1977): every measure the
//! language reads of it — `volume`, `mass`, `integral`, `centerofmass`, and the volume and areas a report
//! gives — its closed form, whichever plane the cut is drawn in. The kernel's own sweep is
//! `cad-kernel`'s `pole_measures`.
use std::f64::consts::PI;

use crate::common::{read, solved};

/// A ball of radius 8 cut by a slab whose edge stands `off` millimetres past its middle, drawn in the
/// plane `view`, the far half kept, and `lines` after it.
fn half(off: &str, view: &str, lines: &str) -> String {
    format!("\
unit mm
use std
use std.sets
use std.solids (cut)
use std.measures (volume, mass, centerofmass)
brass := material(E: 100GPa, nu: 0.34, rho: 8000kg / 1m^3)
in {view} {{
  loop := step(u: {off}, v: -20mm) (r := line) -> step(u: 20mm) (b := line) ->
    step(v: 20mm) (l := line) -> step(u: {off}) (f := line) -> close
}}
o := point hint((0,0,0))
fix((0,0,0)) o
half := solid(std.sets.Ball(o, r: 8mm)) of brass
slab := solid(std.solids.Prism(face(loop), from: -20mm, to: 20mm))
slab cut half
{lines}
")
}

/// The offsets the issue lists, in millimetres, and one well clear of the tolerance.
const OFFSETS: [&str; 5] = ["0.000000003mm", "0.00000001mm", "0.00000004mm", "0.00000015mm", "0.000001mm"];

/// **Claimed within a hundred-thousandth either side, each is kept**: the volume, the mass, and the second
/// moment about the middle, `2π r⁵ / 5`; before, true claims were refuted at twice the value.
#[test]
fn a_halved_balls_claims_are_judged_by_its_true_measures() {
    let r: f64 = 8.0;
    let v = 2.0 / 3.0 * PI * r.powi(3);
    let second = 2.0 * PI * r.powi(5) / 5.0;
    let both = |say: &dyn Fn(&str, f64) -> String, x: f64| say("<=", x * 1.00001) + &say(">=", x * 0.99999);
    let lines = both(&|c, x| format!("claim volume({c} {x:.6} * 1mm^3) half\n"), v)
        + &both(&|c, x| format!("claim mass({c} {x:.9}g) half\n"), v * 8e-3)
        + &both(&|c, x| format!("claim integral(distance(p, o)^2 over p in half) {c} {x:.4} * 1mm^5\n"), second);
    for view in ["std.top", "std.front", "std.side"] {
        for off in OFFSETS {
            let e = read(&half(off, view, &lines));
            let said = gcs_core::report::measure_answers(&solved(&e), &e.measures);
            assert_eq!(said.len(), 6, "{view} {off}");
            for a in said {
                assert!(a.text.ends_with("kept"), "{view} {off}: {}", a.text);
            }
        }
    }
}

/// **What a report gives of it** (`solventc --where`), its volume and its area, is as exact.
#[test]
fn a_halved_balls_report_gives_its_volume_and_area() {
    let r: f64 = 8.0;
    for view in ["std.top", "std.side"] {
        for off in OFFSETS {
            let e = read(&half(off, view, ""));
            let given: std::collections::BTreeMap<String, f64> =
                gcs_core::report::positions_where(&solved(&e), &e.map, &|n| n.starts_with("half")).into_iter().collect();
            for (what, want) in [("half.volume", 2.0 / 3.0 * PI * r.powi(3)), ("half.area", 3.0 * PI * r * r)] {
                let got = given[what];
                assert!((got - want).abs() < 1e-5 * want, "{view} {off}: {what} {got}, not {want}");
            }
        }
    }
}

/// **Its centre of mass is three eighths of the radius from the cut**, and `9/16` of what the cut stands
/// past the middle nearer it, to first order: claimed of a point held there it is kept, and of one a hundredth of a millimetre off along the axis it is refuted.
#[test]
fn a_halved_balls_centre_of_mass_is_three_eighths_of_its_radius_out() {
    for (off, x) in [("0.00000001mm", "-2.999999994375"), ("0.00000015mm", "-2.999999915625")] {
        for (x, kept) in [(x, true), ("-3.01", false)] {
            let e = read(&half(off, "std.top", &format!("g := point hint(({x}, 0, 0))\n\
                fix(({x}mm, 0mm, 0mm)) g\nclaim g centerofmass half\n")));
            let said = gcs_core::report::measure_answers(&solved(&e), &e.measures);
            assert_eq!(said.len(), 3, "{off}");
            let all = said.iter().all(|a| a.text.ends_with("kept"));
            let texts: Vec<&str> = said.iter().map(|a| a.text.as_str()).collect();
            assert_eq!(all, kept, "{off}, {x}: {texts:?}");
        }
    }
}
