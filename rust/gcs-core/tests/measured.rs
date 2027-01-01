//! **What a body is made of, stated of the drawing** (#510, §6.25): `mass(m) arm`, `volume(v)
//! web` — `std.measures`'s words, each an equation of integrals, no scenario's, since what a body
//! is made of answers no load — is a row of the drawing (`CKind::Integral`): the interior's kernel
//! reading the structure's measure (`interior::Reads`) rather than its moves, so it solves
//! nothing, over a beam's or a member's lines (`beams::Row::measured`) or a prism's face meshed
//! once and moved with the drawing (`prisms::Row::measured`).  Claimed (`claim mass(<= 1kg)
//! plank`), it is judged on the solved drawing (`measured::read`, `report::measure_answers`).
//! Each is held to its closed form; what cannot be read says why.  The rules are
//! `docs/contract/analysis.md`'s; the rows' finite-difference checks are `jacobians.rs`'s
//! (`a_measure_agrees_with_finite_differences`,
//! `a_measure_agrees_with_finite_differences_as_the_drawing_states_it`).
use gcs_core::constraints::CKind;
use gcs_core::model::Sketch;
use gcs_core::program::{elaborate, Elaborated};

const RHO: f64 = 7850.0;

/// A beam along x in the front from `foot` to `end`, its section's numbers `section`, and after
/// it `lines` of the drawing's own; `extra` declared before it.
fn beam(extra: &str, end: &str, section: &str, lines: &str) -> String {
    format!("\
unit mm
use std
use std.place (horizontal)
use std.measures (mass, volume)
steel := material(E: 200GPa, nu: 0.3, rho: 7850kg / 1m^3, yield: 250MPa)
{extra}
in std.front {{
  foot := point
  end := point
  fix((0mm, 0mm)) foot
  {end}
  span := line(foot, end)
}}
down := axis
fix(dir == (0, 0, -1), origin == (0, 0, 0)) down
arm := beam(span, {section}) of steel
{lines}
")
}

/// The section of a `b`-wide rectangle `h` deep.
fn rectangle(b: &str, h: &str) -> String {
    format!("A: {b} * {h}, Iy: {h} * ({b})^3 / 12, Iz: {b} * ({h})^3 / 12, \
             J: 0.229 * {h} * ({b})^3")
}

/// A plate 160 by 60 in the front, 5 thick, with a hole of radius `r` (an unknown) at its
/// middle, and after it `lines` of the drawing's own.
fn holed(lines: &str) -> String {
    format!("\
unit mm
use std
use std.place (horizontal)
use std.solids
use std.measures (mass, volume)
alloy := material(E: 70GPa, nu: 0.33, rho: 2700kg / 1m^3)
param r: Length hint(18mm)
in std.front {{
  a := point
  b := point
  c := point
  d := point
  o := point
  fix((0mm, 0mm)) a
  fix((160mm, 0mm)) b
  fix((160mm, 60mm)) c
  fix((0mm, 60mm)) d
  fix((80mm, 30mm)) o
  low := line(a, b)
  end := line(b, c)
  top := line(c, d)
  root := line(d, a)
  hole := radius(r) circle(center: o) hint(r: 18)
  plate := face(low, end, top, root, holes: hole)
}}
web := solid(std.solids.Prism(plate, from: -2.5mm, to: 2.5mm)) of alloy
{lines}
")
}

/// `src` elaborated with no error and solved.
/// The radius of `holed`'s hole when the plate's volume is 42 000 mm³: `√((L h − V / t) / π)`.
fn hole_radius() -> f64 {
    ((160.0 * 60.0 - 42000.0 / 5.0) / std::f64::consts::PI).sqrt()
}

fn sized(src: &str) -> (Elaborated, Sketch) {
    let e = crate::common::read(src);
    let sk = crate::common::solved(&e);
    (e, sk)
}

/// What the unknown `name` came to.
fn unknown(sk: &Sketch, name: &str) -> f64 {
    sk.params[sk.free_vars[name] as usize].value
}

/// What the report says of each mass and volume the drawing states, each its sentence.
fn said(e: &Elaborated, sk: &Sketch) -> Vec<String> {
    gcs_core::report::measure_answers(sk, &e.measures).into_iter().map(|a| a.text).collect()
}

/// The errors `src` elaborates with, each its code and its message.
fn errors(src: &str) -> Vec<(String, String)> {
    let (p, errs, _) = gcs_core::library::parse_linked(src);
    assert!(errs.is_empty(), "{errs:?}");
    elaborate(&p).errors().map(|d| (d.code.as_str().to_string(), d.message.clone())).collect()
}

/// **A mass sizes a section**: a beam's depth an unknown its area reads, `mass(m) arm` stated
/// of the drawing — no scenario, no support, no load — is `m / (ρ b L)` to the solver's precision,
/// for each mass asked.  The row is one `Mass`; it leaves no freedom; the report says it is driven
/// and held, and judges a claim of the volume beside it at the depth found.
#[test]
fn a_mass_sizes_a_section() {
    for m in [10.0, 2.5, 40.0] {
        let src = beam("param h: Length hint(40mm)", "fix((1000mm, 0mm)) end",
                       &rectangle("25mm", "h"),
                       &format!("mass({m}kg) arm\nclaim volume(>= 1 * 1cm^3) arm"));
        let (e, mut sk) = sized(&src);
        let rows: Vec<_> = sk.constraints.iter().filter(|c| c.kind == CKind::Integral).collect();
        assert_eq!(rows.len(), 1);
        let want = m / (RHO * 0.025 * 1.0) * 1e3;
        let h = unknown(&sk, "h");
        assert!((h - want).abs() <= 1e-9 * want, "mass {m}: {h} against {want}");
        assert_eq!(crate::common::dof(&mut sk), 0);
        let said = said(&e, &sk);
        assert_eq!(said.len(), 2, "{said:?}");
        assert!(said[0].starts_with(&format!("mass({m}kg) arm: "))
                && said[0].ends_with(&format!("== {m} kg: driven, held")), "{}", said[0]);
        let volume = 25.0 * want * 1000.0;
        assert!(said[1].contains(&format!(": {} mm^3", gcs_core::json::fmt_g(volume, 6)))
                && said[1].ends_with(">= 1000 mm^3: claimed, kept"), "{}", said[1]);
    }
}

/// **A volume places a node**: a beam's length an unknown its line is dimensioned by,
/// `volume(V) arm` stated, is `V / A` — its end's lift a column of the row.
#[test]
fn a_volume_places_a_node() {
    let src = beam("param len: Length hint(800mm)",
                   "end := point hint((800, 0))\n  foot horizontal end\n  foot distance(len) end",
                   &rectangle("25mm", "40mm"), "volume(1200 * 1cm^3) arm");
    let (_, mut sk) = sized(&src.replace("  end := point\n", ""));
    let len = unknown(&sk, "len");
    assert!((len - 1200.0).abs() <= 1e-9 * 1200.0, "{len}");
    assert_eq!(crate::common::dof(&mut sk), 0);
}

/// **A mass and a sag size a section together**: a cantilever's width and depth both unknowns,
/// its tip's deflection driven in its scenario and its mass stated of the drawing — `b h = m / (ρ
/// L)` and `b h³ = 4 P L³ / (E δ)`, so `h = √((4 P L³ / (E δ)) / (b h))` — each to 1e-9.  Two
/// rows, two unknowns, no freedom.
#[test]
fn a_mass_and_a_sag_size_a_section_together() {
    let src = beam("param b: Length hint(20mm)\nparam h: Length hint(40mm)",
                   "fix((1000mm, 0mm)) end", &rectangle("b", "h"),
                   "mass(10kg) arm\nscenario s {\n  fixed foot\n  load end 1kN along: down\n  \
                    deflection(end, along: down) == 4mm\n}");
    let (e, mut sk) = sized(&src);
    let area = 10.0 / (RHO * 1.0);
    let bh3 = 4.0 * 1e3 / (200e9 * 4e-3);
    let h = (bh3 / area).sqrt();
    let (got_b, got_h) = (unknown(&sk, "b") * 1e-3, unknown(&sk, "h") * 1e-3);
    assert!((got_h - h).abs() <= 1e-9 * h, "{got_h} against {h}");
    assert!((got_b - area / h).abs() <= 1e-9 * area / h, "{got_b} against {}", area / h);
    assert_eq!(crate::common::dof(&mut sk), 0);
    assert_eq!(e.scenarios[0].driven.iter().filter(|d| d.is_some()).count(), 1);
    assert!(e.measures[0].driven.is_some());
}

/// **The library's weighed cantilever holds what it drives** (`weighed_cantilever.sv`): its width
/// and depth found together by its sag, driven in its scenario, and its mass, stated of the
/// drawing — each its closed form to 1e-9; no freedom left; both rows held, the deflection the
/// claims' reading of the solved frame reads to rounding, and the claim beside them kept.
#[test]
fn the_librarys_weighed_cantilever_holds_what_it_drives() {
    let (e, mut sk) = sized(gcs_core::examples::source("weighed_cantilever").unwrap());
    let area = 10.0 / (RHO * 1.0);
    let h = (4.0 * 1e3 / (200e9 * 4e-3) / area).sqrt();
    assert!((unknown(&sk, "h") * 1e-3 - h).abs() <= 1e-9 * h, "{}", unknown(&sk, "h"));
    assert!((unknown(&sk, "b") * 1e-3 - area / h).abs() <= 1e-9 * area / h);
    assert_eq!(crate::common::dof(&mut sk), 0);
    let s = &e.scenarios[0];
    assert_eq!(s.driven.iter().flatten().count(), 1);
    let read = gcs_core::beams::read(&sk, &s.scenario);
    let sag = *read.answers[0].as_ref().unwrap().as_ref().unwrap();
    assert!((sag - 4.0).abs() <= 1e-9 * 4.0, "{sag}");
    let answers = gcs_core::report::scenario_answers(&sk, s, &read);
    assert!(answers[0].text.ends_with("held") && answers[1].text.ends_with("kept"));
    let said = said(&e, &sk);
    assert!(said[0].ends_with("== 10 kg: driven, held"), "{said:?}");
}

/// **The library's demonstrations of a mass and a volume stated hold their closed forms**: the
/// lightened web's hole, `√((L h − m / (ρ t)) / π)` within what the mesh leaves of the circle; the
/// budget frame's tube, its side `(m / (ρ (H + R)) + 4w²) / 4w` with no support read; the gusset's
/// leg, `2 V / (t a)` — each leaving no freedom, every row held and every claim beside it kept,
/// the scenarios' and the drawing's alike.
#[test]
#[cfg_attr(not(feature = "solids"), ignore = "it evaluates solids")]
fn the_librarys_measures_hold_their_closed_forms() {
    let pi = std::f64::consts::PI;
    let cases: [(&str, &str, f64, f64); 3] = [
        ("lightened_web", "r", ((160.0 * 60.0 - 0.11 / (2700e-9 * 5.0)) / pi).sqrt(), 1e-5),
        ("mass_budget_frame", "s", (1.5 / (RHO * 1e-9 * 1000.0) + 16.0) / 8.0, 1e-9),
        ("sized_gusset", "", 2.0 * 30000.0 / (5.0 * 100.0), 1e-9),
    ];
    for (key, name, want, tol) in cases {
        let (e, mut sk) = sized(gcs_core::examples::source(key).unwrap());
        let got = match name {
            "" => sk.point_xy(crate::common::at_path(&e, "b").i()).1,
            name => unknown(&sk, name),
        };
        assert!((got - want).abs() <= tol * want, "{key}: {got} against {want}");
        assert_eq!(crate::common::dof(&mut sk), 0, "{key}");
        for a in gcs_core::report::measure_answers(&sk, &e.measures) {
            assert_eq!(a.holds, Some(true), "{key}: {}", a.text);
        }
        for s in &e.scenarios {
            let (_, read) = gcs_core::diagnose::analysis::scenario_read(&sk, &s.scenario);
            for a in gcs_core::report::scenario_answers(&sk, s, &read) {
                assert_eq!(a.holds, Some(true), "{key}: {}", a.text);
            }
        }
    }
}

/// **A volume sizes a hole**: a plate's hole an unknown circle, `volume(V) web` stated over the
/// plate's face meshed once and moved with the drawing, its radius `√((L h − V / t) / π)` within
/// what the mesh's quadratic sides leave of the circle — whether a scenario reads the solid in its
/// plane, in three dimensions, or not at all; the row holds what it states, and claims of the mass
/// beside it are judged, kept and refuted.
#[test]
fn a_volume_sizes_a_hole() {
    let want = hole_radius();
    let claims = "volume(42 * 1cm^3) web\nclaim mass(<= 1kg) web\nclaim mass(>= 1kg) web\n";
    for reading in ["scenario s {\n  plane stress web\n  fixed web.root\n}", "", "scenario s {\n  \
                     fixed web.root\n  claim deflection(b, along: std.x) >= 0mm\n}"] {
        let (e, mut sk) = sized(&holed(&format!("{claims}{reading}")));
        let rows: Vec<_> = sk.constraints.iter().filter(|c| c.kind == CKind::Integral).collect();
        assert_eq!(rows.len(), 1);
        let r = unknown(&sk, "r");
        assert!((r - want).abs() <= 1e-5 * want, "{reading:?}: {r} against {want}");
        assert_eq!(crate::common::dof(&mut sk), 0);
        let said = said(&e, &sk);
        assert!(said[0].contains(": 42000 mm^3") && said[0].ends_with("held"), "{}", said[0]);
        assert!(said[1].ends_with("<= 1 kg: claimed, kept"), "{}", said[1]);
        assert!(said[2].ends_with(">= 1 kg: claimed, refuted"), "{}", said[2]);
    }
}

/// **A volume is written as the report reads it** (#905, [0.231]): a power after a literal of one
/// unit is the unit's, so `volume(42cm^3) web` states the 42 000 mm³ that `42 * 1cm^3` does —
/// where through 0.230 it was the cube of 42 cm, more than the plate holds — and the figure the
/// report prints, `42000 mm^3`, written back states the same again.  A bound written so is the
/// bound meant: kept above the volume and refuted below it, never a million times looser.
#[test]
fn a_volume_is_written_as_the_report_reads_it() {
    let want = hole_radius();
    let claims = "claim volume(<= 42100mm^3) web\nclaim volume(<= 41900mm^3) web\n";
    for stated in ["volume(42cm^3) web", "volume(42000mm^3) web"] {
        let (e, sk) = sized(&holed(&format!("{stated}\n{claims}")));
        let r = unknown(&sk, "r");
        assert!((r - want).abs() <= 1e-5 * want, "{stated}: {r} against {want}");
        let said = said(&e, &sk);
        assert!(said[0].contains(": 42000 mm^3") && said[0].ends_with("held"), "{}", said[0]);
        assert!(said[1].ends_with("<= 42100 mm^3: claimed, kept"), "{}", said[1]);
        assert!(said[2].ends_with("<= 41900 mm^3: claimed, refuted"), "{}", said[2]);
    }
}

/// A stepped shaft turned about its axis, its shoulder rounded, its barrel's radius `R` an
/// unknown: no prism, so its exact boundary is refined and filled (#567).
pub const TURNED: &str = "unit mm
use std
use std.solids
use std.place (horizontal, vertical)
use std.measures (mass, volume)
r := 12mm
rho := 4mm
shoulder := 60mm
L := 160mm
param R: Length hint(20mm)
steel := material(E: 200GPa, nu: 0.3, rho: 7850kg / 1m^3, yield: 250MPa)
in std.front {
  o := point
  a := point hint((20, 0))
  b := point hint((20, 60))
  f := point
  c := point
  g := point
  h := point
  k := point
  fix((0mm, 0mm)) o
  o horizontal a
  o distance(R) a
  a vertical b
  b horizontal f
  fix((r + rho, shoulder)) f
  fix((r + rho, shoulder + rho)) c
  fix((r, shoulder + rho)) g
  fix((r, L)) h
  fix((0mm, L)) k
  base := line(o, a)
  barrel := line(a, b)
  step := line(b, f)
  round := arc(center: c, start: g, end: f) hint(r: rho)
  neck := line(g, h)
  head := line(h, k)
  spine := line(k, o)
  section := face(base, barrel, step, round, neck, head, spine)
}
shaft := solid(std.solids.Revolution(section, about: std.z)) of steel
";

/// **A volume sizes a turned shaft's radius** (#567, M3): a solid of revolution is no prism, its
/// exact boundary refined and filled once where the drawing stands and its boundary's nodes moved
/// by its sheets — its barrel's cylinder, its step's and its base's planes as the radius grows —
/// so `volume(V) shaft` is a row, and the solve finds the barrel's radius at which the shaft holds
/// `V`: `R = √((V − V_neck − V_round) / (π s))`, the neck's `π r² (L − s)` and the round's corner
/// by Pappus, within 1e-4 — the mesh's quadratic approximation of its curved faces — leaving no
/// freedom; and its mass claimed beside it is kept and refuted on its sides.
#[test]
#[cfg_attr(not(feature = "solids"), ignore = "it evaluates solids")]
fn a_volume_sizes_a_turned_shafts_radius() {
    use std::f64::consts::PI;
    // the round's corner: the square of its radius beside the neck less the quarter disc, turned
    let round = 2.0 * PI * 14.0 * 16.0 - 2.0 * PI * (16.0 - 16.0 / (3.0 * PI)) * 4.0 * PI;
    for v in [115000.0, 130000.0] {
        let lines = format!("volume({} * 1cm^3) shaft\nclaim mass(<= 1.1kg) shaft\n\
                             claim mass(>= 1.1kg) shaft\n", v / 1000.0);
        let (e, mut sk) = sized(&format!("{TURNED}{lines}"));
        let rows: Vec<_> = sk.constraints.iter().filter(|c| c.kind == CKind::Integral).collect();
        assert_eq!(rows.len(), 1);
        let want = ((v - PI * 144.0 * 100.0 - round) / (PI * 60.0)).sqrt();
        let got = unknown(&sk, "R");
        assert!((got - want).abs() <= 1e-4 * want, "{v}: {got} against {want}");
        assert_eq!(crate::common::dof(&mut sk), 0);
        let said = said(&e, &sk);
        assert!(said[0].ends_with("held"), "{}", said[0]);
        assert!(said[1].ends_with("<= 1.1 kg: claimed, kept"), "{}", said[1]);
        assert!(said[2].ends_with(">= 1.1 kg: claimed, refuted"), "{}", said[2]);
    }
}

/// **The corpus's cantilevers claim their mass of the drawing** (`analysis/cantilever.sv`, a solid,
/// and `analysis/cantilever_frame.sv`, a frame): each `claim mass(ρ L b h) …` is kept, its value
/// `ρ L b h` to 1e-9, with nothing for its error.
#[test]
fn the_corpus_cantilevers_claim_their_mass() {
    for src in [include_str!("../../examples/analysis/cantilever.sv"),
                include_str!("../../examples/analysis/cantilever_frame.sv")] {
        let (e, sk) = sized(src);
        let answers = gcs_core::report::measure_answers(&sk, &e.measures);
        let [a] = &answers[..] else { panic!("one mass: {answers:?}") };
        let m = &sk.measured[e.measures[0].index];
        let v = a.value.expect(&a.text);
        let want = gcs_core::measured::read(&sk, m).unwrap().rhs;
        assert!(a.holds == Some(true) && (v - want).abs() <= 1e-9 * want, "{}", a.text);
        assert_eq!(a.error, Some(0.0), "{}", a.text);
    }
}

/// **What cannot be measured says why**, where it is written: a mass of a material that states no
/// `rho` (**E040**, while a volume of it drives); a bound that is not claimed; a measure of a
/// point; and a mass in a scenario, which is no scenario's (refused as it is parsed).
#[test]
fn what_cannot_be_measured_says_why() {
    let no_rho = beam("param h: Length hint(40mm)", "fix((1000mm, 0mm)) end",
                      &rectangle("25mm", "h"), "mass(10kg) arm")
        .replace(", rho: 7850kg / 1m^3", "");
    let got = errors(&no_rho);
    assert!(got.iter().any(|(c, m)| c == "E040" && m.contains("`mass(10kg) arm` cannot drive")
                                   && m.contains("states no `rho`")), "{got:?}");
    let (_, sk) = sized(&no_rho.replace("mass(10kg) arm", "volume(1000 * 1cm^3) arm"));
    assert!((unknown(&sk, "h") - 40.0).abs() <= 1e-9 * 40.0);
    let bound = beam("", "fix((1000mm, 0mm)) end", &rectangle("25mm", "40mm"),
                     "mass(<= 10kg) arm");
    let got = errors(&bound);
    assert!(got.iter().any(|(c, m)| c == "E040" && m.contains("chooses no root")), "{got:?}");
    let point = beam("", "fix((1000mm, 0mm)) end", &rectangle("25mm", "40mm"),
                     "claim mass(<= 10kg) foot");
    let got = errors(&point);
    assert!(got.iter().any(|(c, m)| c == "E040" && m.contains("`foot` is a point")), "{got:?}");
    let in_scenario = beam("", "fix((1000mm, 0mm)) end", &rectangle("25mm", "40mm"),
                           "scenario s {\n  fixed foot\n  claim mass(arm) <= 10kg\n}");
    let (_, errs, _) = gcs_core::library::parse_linked(&in_scenario);
    assert!(errs.iter().any(|e| e.message.contains("no scenario's")), "{errs:?}");
}

/// **The row is the source's alone**: the document's JSON and its flat program hold no
/// `Integral`.
#[test]
fn a_measures_row_is_the_sources_alone() {
    let src = beam("param h: Length hint(40mm)", "fix((1000mm, 0mm)) end",
                   &rectangle("25mm", "h"), "mass(10kg) arm");
    let e = crate::common::read(&src);
    assert!(e.sketch.constraints.iter().any(|c| c.kind == CKind::Integral));
    let json = gcs_core::io::dumps(&e.sketch, None);
    assert!(!json.contains("\"Mass\"") && !json.contains("\"Volume\""));
    let lifted = gcs_core::program::to_program(&e.sketch);
    assert!(!lifted.text().contains("mass"), "{}", lifted.text());
}
