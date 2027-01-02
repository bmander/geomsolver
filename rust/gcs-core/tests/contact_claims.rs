//! **Two solids in contact asked to clear each other by nothing** (#1936): `a clear(0mm) b` holds
//! of two that touch and share nothing, is refuted of two that share material, with how deep and
//! where, and is said of neither where it is not proved.  Every kind of contact is a document here,
//! its second solid standing `g` clear of the first, or sunk `−g` into it.
use crate::common::lenient::solved;
use gcs_core::diagnose::{judge_solids, SolidVerdict};
use gcs_core::report::solid_claim_text;

const HEAD: &str = "unit mm\nuse std\nuse std.solids\nuse std.solids (cut)\n";

/// `name`: the polygon `pts` of `plane`, and `solid` the kind made of its face.
fn polygon(name: &str, plane: &str, pts: &[(f64, f64)], solid: &str) -> String {
    let (mut s, mut of) = (format!("in std.{plane} {{\n"), vec![]);
    for (i, (u, v)) in pts.iter().enumerate() {
        s += &format!("{name}{i} := point\nfix(({u:?}, {v:?})) {name}{i}\n");
        of.push(format!("{name}{i}"));
    }
    s + &format!("}}\n{name} := solid(std.solids.{})\n",
        solid.replace("FACE", &format!("face({}, -> close)", of.join(", "))))
}

/// A solid turned about the vertical, its section drawn in the front.
fn turned(name: &str, pts: &[(f64, f64)]) -> String {
    polygon(name, "front", pts, "Revolution(FACE, about: std.z)")
}

/// A plate 20 square, its top at nothing.
fn plate() -> String {
    polygon("a", "top", &[(-10., -10.), (10., -10.), (10., 10.), (-10., 10.)],
        "Prism(FACE, from: -5mm, to: 0mm)")
}

fn disc(name: &str, plane: &str, (u, v): (f64, f64), r: f64, lo: f64, hi: f64) -> String {
    format!("in std.{plane} {{\n{name}o := point\nfix(({u:?}, {v:?})) {name}o\n\
        {name}c := radius({r:?}mm) circle(center: {name}o)\n}}\n\
        {name} := solid(std.solids.Prism(face({name}c), from: {lo:?}mm, to: {hi:?}mm))\n")
}

fn ball(name: &str, z: f64, r: f64) -> String {
    format!("{name}c := point hint((0mm, 0mm, {z:?}mm))\nfix((0mm, 0mm, {z:?}mm)) {name}c\n\
        {name} := solid({{ p | p distance(<= {r:?}mm) {name}c }})\n")
}

/// Every kind of contact, the two standing `g` apart.
fn kinds(g: f64) -> Vec<(&'static str, String)> {
    let along = g * 2f64.sqrt();
    vec![
        ("flat on flat", plate() + &polygon("b", "top",
            &[(-8., -7.), (8., -7.), (8., 7.), (-8., 7.)], &format!("Prism(FACE, from: {g:?}mm, to: 6mm)"))),
        // the issue's: a shaft with a shoulder, and a ring on it
        ("a shoulder", turned("a", &[(0., 0.), (20., 0.), (20., 10.), (12., 10.), (12., 50.), (0., 50.)])
            + &turned("b", &[(12.01, 10. + g), (25., 10. + g), (25., 20.), (12.01, 20.)])),
        ("a shaft in its bore", turned("a", &[(0., 0.), (8. - g, 0.), (8. - g, 30.), (0., 30.)])
            + &turned("b", &[(8., 10.), (20., 10.), (20., 20.), (8., 20.)])),
        ("a cone in its seat", turned("a", &[(0., along), (5., 5. + along), (5., 15.), (0., 15.)])
            + &turned("b", &[(0., -5.), (10., -5.), (10., 4.), (4., 4.), (0., 0.)])),
        ("a cylinder on a plane", plate() + &disc("b", "front", (0., 5. + g), 5., -6., 6.)),
        ("a cylinder along another", disc("a", "top", (0., 0.), 8., 0., 10.)
            + &disc("b", "top", (13. + g, 0.), 5., 0., 10.)),
        ("a cylinder across another", disc("a", "front", (0., 0.), 8., -10., 10.)
            + &disc("b", "side", (0., 16. + g), 8., -10., 10.)),
        ("a ball on a plane", plate() + &ball("b", 5. + g, 5.)),
    ]
}

/// What is said of `claims` of each kind of contact at `g`.
fn said(g: f64, claims: &[String]) -> Vec<(&'static str, Vec<SolidVerdict>)> {
    kinds(g).into_iter().map(|(name, body)| {
        let claims: String = claims.iter().map(|c| format!("claim {c}\n")).collect();
        let e = solved(&format!("{HEAD}{body}{claims}"));
        assert!(e.diags.is_empty(), "{name}: {:#?}", e.diags);
        (name, judge_solids(&e.sketch))
    }).collect()
}

fn either_way() -> [String; 2] {
    ["a clear(0mm) b".into(), "b clear(0mm) a".into()]
}

/// **Two that touch clear each other by nothing**, and to no more than the kernel's rounding.
#[test]
fn two_that_touch_are_clear_by_nothing() {
    for (name, found) in said(0.0, &either_way()) {
        for v in found {
            let text = solid_claim_text(&v);
            assert_eq!(v.holds(), Some(true), "{name}: {text}");
            let i = v.measurement().unwrap().interval().unwrap();
            assert!(i.lower() > -2e-6 && i.upper() < 1e-9, "{name}: {i:?}");
            assert!(v.poses()[0].evaluation().unwrap().finer().is_none(), "{name}: {text}");
        }
    }
}

/// How deep a kind sunk `d` is, the largest ball in both: `d` across two faces a distance `d` past
/// each other, and between two cones about one axis the ball there, touching the one all round and
/// the other at its apex.
fn deep(name: &str, d: f64) -> f64 {
    if name == "a cone in its seat" { d * 8f64.sqrt() / (1.0 + 2f64.sqrt()) } else { d }
}

/// **An overlap of a micrometre, or of a thousandth of one, is refuted**, as deep as it is, at a point
/// where the two do meet.
#[test]
fn a_little_shared_is_refuted_with_how_deep_and_where() {
    for d in [1e-3, 1e-6] {
        for (name, found) in said(-d, &either_way()) {
            for v in found {
                let text = solid_claim_text(&v);
                assert_eq!(v.holds(), Some(false), "{name}, {d}: {text}");
                let (read, deep) = (-v.measured().unwrap(), deep(name, d));
                assert!((read - deep).abs() <= 1e-3 * deep + 1e-9, "{name}: {read} of {deep}: {text}");
                assert!(v.poses()[0].evaluation().unwrap().finer().is_none(), "{text}");
                let n = v.nearest().unwrap();
                assert!(n.deepest && n.at_a == n.at_b, "{name}: {n:?}");
                assert!(text.contains(&n.a) && text.contains(&n.b), "{text}");
            }
        }
    }
}

/// A ball of 8 in a block's top hollowed by that ball about `(0, 0, 20)`, its own middle `d` off it,
/// and what is said of `claims` of the two.
fn seated(d: [f64; 3], r: f64, claims: &str) -> Vec<SolidVerdict> {
    let at = |p: [f64; 3]| format!("({:.12}mm, {:.12}mm, {:.12}mm)", p[0], p[1], p[2]);
    let (o, e) = (at([0.0, 0.0, 20.0]), at([d[0], d[1], 20.0 + d[2]]));
    let e = solved(&format!("{HEAD}use std.sets\n{}o := point hint({o})\nfix({o}) o\n\
        e := point hint({e})\nfix({e}) e\nball := solid(std.sets.Ball(e, r: {r:.12}mm))\n\
        seat := solid({{ q | q in block; q not in std.sets.Ball(o, r: 8mm) }})\n{claims}",
        polygon("block", "top", &[(-20., -20.), (20., -20.), (20., 20.), (-20., 20.)],
            "Prism(FACE, from: 0mm, to: 20mm)")));
    assert!(e.diags.is_empty(), "{d:?}: {:#?}", e.diags);
    judge_solids(&e.sketch)
}

const SEATED: &str = "claim ball clear(0mm) seat\n";

fn refuted_at(v: &SolidVerdict, d: f64) {
    let text = solid_claim_text(v);
    assert_eq!(v.holds(), Some(false), "{d}: {text}");
    let deep = -v.measured().unwrap();
    assert!(deep <= d * 1.001 + 1e-9 && deep >= 0.6 * d, "{deep} of {d}: {text}");
    let n = v.nearest().unwrap();
    assert!(n.deepest && n.at_a == n.at_b, "{n:?}");
}

/// **A ball a millionth of a millimetre into the seat its own size made is refuted with its depth and
/// place** (#1956), the issue's document.  The two spheres' meeting was searched for and the claim
/// said to be neither.
#[test]
fn a_ball_a_hair_into_its_seat_is_refuted() {
    refuted_at(&seated([0.0, 0.0, -1e-6], 8.0, SEATED)[0], 1e-6);
}

/// So is one sunk aslant, past the seat's rim: a side of what they share is too thin to mesh.
#[test]
fn a_ball_sunk_aslant_into_its_seat_is_refuted() {
    refuted_at(&seated([0.5f64.sqrt() * 1e-6, 0.0, -0.5f64.sqrt() * 1e-6], 8.0, SEATED)[0], 1e-6);
}

/// Every way it is sunk, either way round, and grown by as much about one centre; and centred, or
/// raised, it is clear.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 190 s")]
fn a_ball_in_its_seat_is_decided_whichever_way_it_is_sunk() {
    let both = format!("{SEATED}claim seat clear(0mm) ball\n");
    for d in [[0.0; 3], [0.0, 0.0, 1e-6], [0.0, 0.0, 1e-3]] {
        for v in seated(d, 8.0, &both) {
            assert_eq!(v.holds(), Some(true), "{d:?}: {}", solid_claim_text(&v));
        }
    }
    for way in [[0., 0., -1.], [1., 0., 0.], [0.6, 0., -0.8], [0.309, -0.927, 0.206]] {
        for d in [1e-6, 1e-5, 1e-3] {
            for v in seated(way.map(|x: f64| x * d), 8.0, &both) {
                refuted_at(&v, d);
            }
        }
    }
    for v in seated([0.0; 3], 8.0 + 1e-6, &both) {
        refuted_at(&v, 1e-6);
    }
}

/// **How deep an overlap is said to be is how deep it is** (#1967): the largest ball in both, `d`
/// across, found to a thousandth of it, and the interval holds `d` and is no wider than a fiftieth of
/// it, whatever the facets made of it.
fn measured_at(name: &str, v: &SolidVerdict, d: f64) {
    let text = solid_claim_text(v);
    assert_eq!(v.holds(), Some(false), "{name}, {d}: {text}");
    let (deep, i) = (-v.measured().unwrap(), v.measurement().unwrap().interval().unwrap());
    assert!((deep - d).abs() <= d * 1e-3 + 1e-8, "{name}: {deep} of {d}: {text}");
    assert!(-i.lower() >= d * (1.0 - 1e-9) - 1e-8 && -i.upper() <= d * (1.0 + 1e-9) + 1e-8,
        "{name}, {d}: {text}");
    assert!(i.upper() - i.lower() <= d * 0.02 + 3e-6, "{name}, {d}: {text}");
    let n = v.nearest().unwrap();
    assert!(n.deepest && n.at_a == n.at_b, "{name}: {n:?}");
}

/// The issue's ball in the seat its own size made, sunk straight and sideways: the crescent between
/// the two spheres is as thick as it is sunk.
#[test]
fn a_ball_sunk_into_its_seat_is_as_deep_as_it_is_sunk() {
    for (way, d) in [([0., 0., -1.], 0.1), ([0., 0., -1.], 0.01), ([1., 0., 0.], 0.01)] {
        measured_at("a ball", &seated(way.map(|x: f64| x * d), 8.0, SEATED)[0], d);
    }
}

/// And from a tenth to a millionth of a millimetre, where a side of the crescent is a sliver.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about a minute")]
fn a_ball_is_as_deep_as_it_is_sunk_at_every_depth() {
    for d in [0.1, 1e-2, 1e-3, 1e-4, 1e-5, 1e-6] {
        for way in [[0., 0., -1.], [1., 0., 0.]] {
            measured_at("a ball", &seated(way.map(|x: f64| x * d), 8.0, SEATED)[0], d);
        }
    }
}

/// A shaft wider than its bore and one set off in it, a cone in its seat, a block in a slot and, at
/// their axis, `1.17` times as deep as across their sides, two cones: each as deep as it is pressed.
#[test]
fn a_press_is_measured_as_deep_as_it_is() {
    let bore = turned("b", &[(8., 10.), (20., 10.), (20., 20.), (8., 20.)]);
    for d in [0.1, 0.01, 0.001] {
        let k = d * 2f64.sqrt();
        let pairs = [
            ("a shaft too wide", disc("a", "top", (0., 0.), 8. + d, 0., 30.) + &bore, d),
            ("a shaft set off", disc("a", "top", (d, 0.), 8., 0., 30.) + &bore, d),
            ("a cone", turned("a", &[(0., -k), (5., 5. - k), (5., 15.), (0., 15.)])
                + &turned("b", &[(0., -5.), (10., -5.), (10., 4.), (4., 4.), (0., 0.)]),
                deep("a cone in its seat", d)),
            ("a block", polygon("a", "top", &[(-5., -9.), (5. + d, -9.), (5. + d, 9.), (-5., 9.)],
                "Prism(FACE, from: 1mm, to: 12mm)")
                + &polygon("b", "front", &[(-12., -5.), (12., -5.), (12., 8.), (5., 8.), (5., 0.),
                    (-5., 0.), (-5., 8.), (-12., 8.)], "Prism(FACE, from: -7mm, to: 7mm)"), d),
        ];
        for (name, body, deep) in pairs {
            let e = solved(&format!("{HEAD}{body}claim a clear(0mm) b\nclaim b clear(1mm) a\n"));
            assert!(e.diags.is_empty(), "{name}: {:#?}", e.diags);
            for v in judge_solids(&e.sketch) {
                measured_at(name, &v, deep);
            }
        }
    }
}

/// A ring too thick for its groove, and one sunk into it.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about a minute")]
fn a_torus_is_as_deep_in_its_groove_as_it_is_pressed() {
    let ring = |name: &str, r: f64, z: f64| format!("in std.front {{\n{name}o := point\n\
        fix((15, {z:?})) {name}o\n{name}c := radius({r:?}mm) circle(center: {name}o)\n}}\n\
        {name} := solid(std.solids.Revolution(face({name}c), about: std.z))\n");
    let groove = ring("t", 3.0, 0.0) + &turned("c", &[(8., -6.), (22., -6.), (22., 0.), (8., 0.)])
        + "b := solid({ q | q in c; q not in t })\n";
    for d in [0.1, 0.01, 0.001] {
        for (name, a) in [("too thick", ring("a", 3.0 + d, 0.0)), ("sunk", ring("a", 3.0, -d))] {
            let e = solved(&format!("{HEAD}{a}{groove}claim a clear(0mm) b\n"));
            assert!(e.diags.is_empty(), "{name}: {:#?}", e.diags);
            measured_at(name, &judge_solids(&e.sketch)[0], d);
        }
    }
}

/// **A depth the facets alone give is no figure** (#1967): at the poses of a sweep the exact solids
/// are not asked, and what is said is the interval, which holds the depth.
#[test]
fn a_depth_known_only_to_an_interval_is_said_so() {
    let e = solved(&format!("{HEAD}param t: Angle over (0deg, 90deg)\nin std.top {{\n\
        to := point\nfix((40, 0)) to\nte := point\nfix((50, 0)) te\n\
        tp := point hint((50, 0))\ndatum := line(to, te)\narm := line(to, tp)\n}}\n\
        length(10mm) arm\ndatum angle(t) arm\n{}{}\
        claim every t: a clear(0mm) b\n", disc("a", "top", (0., 0.), 8.1, 0., 30.),
        turned("b", &[(8., 10.), (20., 10.), (20., 20.), (8., 20.)])));
    assert!(e.diags.is_empty(), "{:#?}", e.diags);
    let v = &judge_solids(&e.sketch)[0];
    let text = solid_claim_text(v);
    assert_eq!(v.holds(), Some(false), "{text}");
    assert!(text.contains("measured only to the interval [") && !text.contains("measured -"),
        "{text}");
    let i = v.measurement().unwrap().interval().unwrap();
    assert!(i.lower() <= -0.1 && i.upper() >= -0.1, "{text}");
}

/// A gap as small holds.
#[test]
fn a_little_room_is_clear() {
    for g in [1e-3, 1e-6] {
        for (name, found) in said(g, &either_way()) {
            for v in found {
                let text = solid_claim_text(&v);
                assert_eq!(v.holds(), Some(true), "{name}, {g}: {text}");
                assert!(v.measured().unwrap() <= g * 1.5 + 1e-9, "{name}: {text}");
            }
        }
    }
}

/// **Room asked of two that touch is not there**, however little: contact clears nothing but 0.
#[test]
fn contact_is_no_room() {
    for (name, found) in said(0.0, &["a clear(0.001mm) b".into(), "a clear(1mm) b".into()]) {
        assert_ne!(found[0].holds(), Some(true), "{name}: {}", solid_claim_text(&found[0]));
        assert_eq!(found[1].holds(), Some(false), "{name}: {}", solid_claim_text(&found[1]));
    }
}

/// And no proof is looked for of the room two that touch have: the report says why, at once.
#[test]
fn a_contact_is_not_certified() {
    use gcs_core::diagnose::{diagnose, DiagnoseOptions};
    let (_, body) = kinds(0.0).remove(3);
    let mut e = solved(&format!("{HEAD}{body}claim a clear(0mm) b\n"));
    let d = diagnose(&mut e.sketch, DiagnoseOptions { certify: true, ..Default::default() });
    let text = solid_claim_text(&d.solid_claims[0]);
    assert!(text.contains("holds") && text.contains("not certified: no room is left to prove"), "{text}");
}

/// A press as deep as it is claimed holds, one half as deep is refuted, and neither is clear.
#[test]
fn a_press_holds_at_its_depth() {
    let claims = ["b clear(-0.001mm) a".into(), "b clear(-0.0005mm) a".into(), "b clear(0mm) a".into()];
    for (name, found) in said(-1e-3, &claims) {
        let held: Vec<_> = found.iter().map(SolidVerdict::holds).collect();
        assert_eq!(held, [Some(true), Some(false), Some(false)], "{name}");
    }
}

/// Two that a solve puts together touch: a ball set down by its distance, a cylinder by a tangent.
#[test]
fn a_contact_the_solve_makes_is_clear() {
    let src = format!("{HEAD}use std.place (horizontal)\nin std.top {{\na := point\nfix((1, 2)) a\n\
        b := point hint((7, 9))\nc := point hint((20, 3))\na distance(13mm) b\nb distance(11mm) c\n\
        a angle(33deg) b\na horizontal c\nr := radius(8mm) circle(center: a)\n\
        s := radius(5mm) circle(center: b)\nt := radius(6mm) circle(center: c)\n}}\n\
        x := solid(std.solids.Prism(face(r), from: 0mm, to: 9mm))\n\
        y := solid(std.solids.Prism(face(s), from: -3mm, to: 7mm))\n\
        z := solid(std.solids.Prism(face(t), from: 1mm, to: 8mm))\n\
        claim x clear(0mm) y\nclaim z clear(0mm) y\n");
    let src = src.replace("a angle(33deg) b\n", "");
    let e = solved(&src);
    assert!(e.diags.is_empty(), "{:#?}", e.diags);
    for v in judge_solids(&e.sketch) {
        assert_eq!(v.holds(), Some(true), "{}", solid_claim_text(&v));
    }
}

/// A splined shaft in a hub cut by the same profile, the hub half as long, the space wider than the
/// tooth by `−es`, and `claims` of the two.
fn splined(es: &str, claims: &str) -> gcs_core::program::Elaborated {
    let e = solved(&format!("{HEAD}use std.splines (Spline)\nuse std.place (seats)\n{}{}\
        s := Spline(m: 1mm, Z: 20, d: 21mm, L: 24mm, through: 16mm, es: {es})\n\
        s seats(turn: 0deg, up: std.z, east: std.x) std.origin\n\
        s.seat.pocket cut a\ns.way.groove cut b\n{claims}",
        disc("a", "top", (0., 0.), 10.5, -12., 12.), disc("b", "top", (0., 0.), 18., -6., 6.)));
    assert!(e.diags.is_empty(), "{:#?}", e.diags);
    e
}

/// **Two spline flanks that are one surface by construction are decided** (#1936): each part's is the
/// one profile swept as long as the part, which the kernel refused to meet as two surfaces that
/// coincide; by the claim of the two, by the claim of an assembly and by the check of every pair.
#[test]
fn a_spline_and_its_hub_of_one_profile_are_clear() {
    use gcs_core::diagnose::{diagnose, SolidOutcome};
    let mut e = splined("0mm", "claim b clear(0mm) a\nclaim clear [a, b]\n");
    let d = diagnose(&mut e.sketch, Default::default());
    assert_eq!(d.clear_among[0].outcome(), SolidOutcome::Holds, "{:?}", d.clear_among);
    let found = judge_solids(&e.sketch);
    assert_eq!(found[0].holds(), Some(true), "{}", solid_claim_text(&found[0]));
    let named = |n: &str| e.sketch.solids.iter().position(|s| s.name == n).unwrap();
    let found = gcs_core::clear::interference(&e.sketch, &[named("a"), named("b")]);
    assert!(found.overlapping.is_empty() && found.undecided.is_empty(), "{found:?}");
}

/// And a tooth a hundredth wider than its space is refuted, as deep as its flanks stand past the
/// space's: half of that each, across an involute of 30° at the pitch circle.
#[test]
fn a_spline_pressed_into_its_hub_is_not() {
    let found = judge_solids(&splined("0.01mm", "claim b clear(0mm) a\n").sketch);
    let text = solid_claim_text(&found[0]);
    assert_eq!(found[0].holds(), Some(false), "{text}");
    let deep = 0.005 * 0.75f64.sqrt();
    assert!((found[0].measured().unwrap() + deep).abs() < 1e-3 * deep, "{text}");
    assert!(found[0].measurement().unwrap().interval().unwrap().lower() <= -deep, "{text}");
}

/// **A seat cut as one solid, and a ball sunk aslant into it kept with it, cut from it or joined to it by a
/// second statement, is built** (#1978): 1.2e-6 down and across, refused as two cells joined round an edge,
/// for the circle the two balls meet in had no vertex on the seat's seam or its rim.  Each to its closed
/// form: half a right angle off the vertical, the film is `δR²·π(1 + cos 45°)/2` and lies over three
/// quarters of the hollow.
#[test]
fn a_ball_sunk_aslant_is_built_with_its_seat_by_a_second_statement() {
    use crate::common::built;
    use gcs_core::brep::props::{area, volume};
    use std::f64::consts::PI;
    let at = |p: [f64; 3]| format!("({:.12}mm, {:.12}mm, {:.12}mm)", p[0], p[1], p[2]);
    let (hollow, slant) = (2.0 / 3.0 * PI * 512.0, 0.5f64.sqrt());
    for way in [[0.0, -1.0, -1.0], [0.0, 1.0, -1.0], [1.0, 0.0, -1.0]] {
        for deep in [1.2e-6, 4.8e-6] {
            let d = way.map(|x: f64| x * deep * slant);
            let film = deep * 64.0 * PI * (1.0 + slant) / 2.0;
            for (said, want, over) in [
                ("kept := solid(seat)\nball common kept\n", film, 0.75),
                ("kept := solid({ q | q in seat; q in ball })\n", film, 0.75),
                ("kept := solid(seat)\nball cut kept\n", 32000.0 - hollow - film, 0.75),
                ("kept := solid(seat)\nball union kept\n", 32000.0 + hollow - film, 1.25),
            ] {
                let e = solved(&format!("{HEAD}use std.solids (common, union)\nuse std.sets\n{}\
                    o := point hint({o})\nfix({o}) o\ne := point hint({c})\nfix({c}) e\n\
                    ball := solid(std.sets.Ball(e, r: 8mm))\n\
                    seat := solid({{ q | q in block; q not in std.sets.Ball(o, r: 8mm) }})\n{said}",
                    polygon("block", "top", &[(-20., -20.), (20., -20.), (20., 20.), (-20., 20.)],
                        "Prism(FACE, from: 0mm, to: 20mm)"),
                    o = at([0.0, 0.0, 20.0]), c = at([d[0], d[1], 20.0 + d[2]])));
                assert!(e.diags.is_empty(), "{d:?}: {:#?}", e.diags);
                let b = built(&e, "kept").0.solid;
                let v = volume(&b);
                assert!((v - want).abs() < 1e-3 * film + 1e-11 * want, "{d:?} {said}: {v}, not {want}");
                // (the moved ball's own face the larger of what the second statement leaves)
                let half = 2.0 * PI * 64.0;
                let most = b.faces().iter().filter(|f| f.surface.kind() == "sphere")
                    .map(|f| area(&b, f)).fold(0.0, f64::max);
                assert!((most - over * half).abs() < 1e-3, "{d:?} {said}: {most}, not {}", over * half);
            }
        }
    }
}
