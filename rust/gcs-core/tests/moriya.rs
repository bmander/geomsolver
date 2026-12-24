//! Moriya (`rust/examples/moriya`): James R. Senft's hot-air fan, from his drawings.  It solves
//! with nothing left free and is followed through a whole turn of its crank; what its numbers say
//! of each other holds; its two pistons are where a slider-crank's closed form puts them, a quarter
//! turn apart; no two of its parts share material as it turns; and its turned parts are the closed
//! forms of the drawings' figures, worked here from those figures and not from the table.
use gcs_core::brep::props;
use gcs_core::clear::interference;
use gcs_core::diagnose::{self, State};
use gcs_core::follow::stand;
use gcs_core::overview::shown_objects;
use gcs_core::program::Elaborated;
use std::f64::consts::PI;
use std::path::PathBuf;

fn project() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../examples/moriya")
}

/// The engine, solved.
fn moriya() -> Elaborated {
    let source = std::fs::read_to_string(project().join("moriya.sv")).unwrap();
    fixtures::read_beside(&source, &project(), &mut |_, text| text)
}

/// The document and its sketch are in inches; a solid built exactly is in millimetres.
const IN: f64 = 25.4;

/// The named solid's volume, built exactly, is `want` cubic inches to a part in a million.
fn close(e: &Elaborated, name: &str, want: f64) {
    let built = e.sketch.exact_solid(fixtures::solid(e, name))
        .unwrap_or_else(|why| panic!("{name}: {why}"));
    let got = props::volume(&built.brep) / (IN * IN * IN);
    assert!((got - want).abs() < 1e-6 * want, "{name}: {got} against {want}");
}

/// A disc's area, by its diameter.
fn disc(d: f64) -> f64 { PI * d * d / 4.0 }

#[test]
fn moriya_solves_with_nothing_left_free_and_its_numbers_close() {
    let mut sk = moriya().sketch;
    let d = diagnose::diagnose(&mut sk, Default::default());
    assert_eq!(d.dof, 0);
    assert_eq!(d.status, State::Well);
    assert!(d.warnings.is_empty(), "{:?}", d.warnings);
    assert_eq!(d.solid_claims.len(), 5);
    for c in &d.solid_claims { assert_eq!(c.holds(), Some(true), "{}", c.text()); }
    assert!(d.claims_violated.is_empty() && d.claims_consuming.is_empty(), "{:?}",
            d.claims_violated);
}

/// Each wrist hangs under its crank pin by its rod: the displacer's crank at `t` round from the
/// top, the power piston's a quarter turn behind it.
#[test]
fn the_pistons_are_a_quarter_turn_apart() {
    let mut e = moriya();
    let at = |e: &Elaborated, name: &str| {
        e.sketch.point_xy(e.map.ent_named(name).unwrap_or_else(|| panic!("no `{name}`")).i())
    };
    let hangs = |rod: f64, turned: f64| {
        let (s, c) = turned.to_radians().sin_cos();
        0.5 * c - (rod * rod - 0.25 * s * s).sqrt()
    };
    for t in [0.0, 60.0, 90.0, 200.0, 305.0] {
        stand(&mut e.sketch, "t", t).expect("reached");
        for (name, want) in [("d_wrist", hangs(1.875, t)), ("p_wrist", hangs(3.25, t - 90.0))] {
            let (x, y) = at(&e, name);
            assert!(x.abs() < 1e-7 && (y - want).abs() < 1e-7, "{name} at {t}: {x}, {y}, {want}");
        }
    }
}

/// No two of the solids `kept` names share material, the engine stood at each of `places`.
fn apart_at(places: impl Iterator<Item = f64>, kept: impl Fn(&str) -> bool) {
    let mut e = moriya();
    let mut shown = shown_objects(&e.sketch);
    shown.retain(|&i| kept(&e.sketch.solids[i].name));
    assert!(shown.len() > 5, "{}", shown.len());
    for t in places {
        stand(&mut e.sketch, "t", t).expect("reached");
        let found = interference(&e.sketch, &shown);
        assert!(found.clear(), "at {t}: {found:?}");
    }
}

/// The running parts clear each other and the stands with the displacer at the top of its stroke,
/// and with the power piston at the top of its own.
#[test]
fn the_running_parts_clear_each_other() {
    let running = ["shaft.", "power_crank.", "d_conrod.", "displacer.", "p_conrod.", "piston.",
                   "front_stand.", "rear_stand."];
    apart_at([0.0, 90.0].into_iter(), |name| running.iter().any(|r| name.starts_with(r)));
}

/// At eight places round the turn, no two parts of the whole engine share material.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, over a minute: eight instants")]
fn nothing_meets_as_it_turns() {
    apart_at((0..8).map(|k| 45.0 * k as f64), |_| true);
}

#[test]
fn the_turned_parts_are_the_drawings_figures() {
    let e = moriya();
    // the four stud holes through a square of side `s`
    let drilled = |s: f64| s * s - 4.0 * disc(3.0 / 16.0);
    let bore = disc(17.0 / 16.0);
    // eight cuts of the 3/32 tool in 1 1/2 of square bar, an eighth of wall inside them, the
    // spigot below, bored through
    let cut = 8.0 * 3.0 / 32.0;
    close(&e, "cold.body", (1.5 - cut) * drilled(1.75) + cut * disc(17.0 / 16.0 + 0.25)
          + 3.0 / 32.0 * disc(37.0 / 32.0) - (1.5 + 3.0 / 32.0) * bore);
    close(&e, "hot.body", 3.0 / 16.0 * drilled(1.5) + (2.0 + 1.0 / 32.0 - 3.0 / 16.0) * disc(1.112)
          - 2.0 * bore);
    close(&e, "displacer.tube.body", 2.875 * (disc(1.0) - disc(29.0 / 32.0)));
    close(&e, "displacer.cap", disc(1.0) / 16.0 + 0.375 * disc(29.0 / 32.0)
          - (0.375 + 1.0 / 32.0) * disc(27.0 / 32.0));
    // the crankshaft: two webs, each a bar 3/8 wide turned to 3/4 radius at its ends; the throw
    // between them; and the shaft either side
    let (a, r): (f64, f64) = (3.0 / 16.0, 0.75);
    let web = 2.0 * (a * (r * r - a * a).sqrt() + r * r * (a / r).asin());
    close(&e, "shaft.body", 2.0 * 5.0 / 16.0 * web
          + (5.0 / 16.0 + 2.0 + 9.0 / 16.0 + 27.0 / 32.0) * disc(0.25));
}
