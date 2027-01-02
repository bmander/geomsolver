//! **The face family** (#243 L1, #398 B): `sweep(I(…).f over s)`, the solid a face of an
//! instance sweeps as one of its numbers runs.  The station is drawn once, hidden, at the middle
//! of its interval and solved with the drawing; the family solves it again at every other station,
//! each warm from its neighbour, and facets what the stations sweep.  Its walls are exact (L2):
//! each the surface its edge sweeps as the station is solved at the nodes of each piece of the
//! interval, a polynomial in the running number between them (`brep::family`), lowered to a plane,
//! a cylinder, a cone or a torus where its numbers say it is one, and to the surface its first rim
//! sweeps where the whole section moves rigidly (L6).
//!
//! The fixtures are the L0 target programs (`docs/lofts/l0/`), over the station words they were
//! written with (`std.stations.On` and its kin since L3, drafted in L0's `lofts.sv`), and the
//! gates are their closed forms: a reduced section is its prismatoid, a twisted prism A·L at any
//! twist and under any law (Cavalieri), a scaled one a frustum and a pyramid, a bend and a thread
//! Pappus, a wire square to its helix A × the helix's length, a smooth loft π∫r² by a quadrature
//! exact for its rail's degree — each read off the exact B-rep (`props::volume`, its boundary
//! checked by `Brep::check`) to a part in 10⁹.


use gcs_core::model::{EntKind, SolidDef};
use gcs_core::program::{elaborate, Elaborated};
use gcs_core::solid::ApproximationPolicy::Report;
use gcs_core::solve::{solve, SolveOpts};
use std::f64::consts::PI;

use crate::common::parse;

const REDUCER: &str = include_str!("../../../docs/lofts/l0/reducer.sv");
const ELBOW: &str = include_str!("../../../docs/lofts/l0/elbow.sv");
const TWISTED: &str = include_str!("../../../docs/lofts/l0/twisted_duct.sv");
const PYRAMID: &str = include_str!("../../../docs/lofts/l0/pyramid.sv");
const SQUARE_TO_CIRCLE: &str = include_str!("../../../docs/lofts/l0/square_to_circle.sv");
const SPRING: &str = include_str!("../../../docs/lofts/l0/spring.sv");
const BOTTLE: &str = include_str!("../../../docs/lofts/l0/bottle.sv");
const BLADE: &str = include_str!("../../../docs/lofts/l0/blade.sv");

/// `src` linked as `solventc` links an L0 program (the library), elaborated: the diagnostics'
/// words, and what was made.
fn read(src: &str) -> (Elaborated, Vec<String>) {
    let (mut prog, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let linked = gcs_core::modules::link(&mut prog, &mut gcs_core::library::resolve);
    assert!(linked.is_empty(), "{:?}", linked.iter().map(|d| &d.message).collect::<Vec<_>>());
    let e = elaborate(&prog);
    let said = e.errors().map(|d| d.message.clone()).collect();
    (e, said)
}

/// `src` elaborated and solved, or the test fails saying why.
fn family(src: &str) -> Elaborated {
    let (mut e, said) = read(src);
    assert!(said.is_empty(), "{said:?}");
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    e
}

fn index(e: &Elaborated, name: &str) -> usize {
    e.map.ent_named(name).unwrap_or_else(|| panic!("no solid `{name}`")).i()
}

/// The volume of the solid `name` read off its exact B-rep (`props::volume`, in model units), its
/// boundary checked first (`Brep::check`) — or why it is refused.
fn volume(e: &Elaborated, name: &str) -> Result<f64, String> {
    let x = e.sketch.exact_solid(index(e, name))?;
    x.brep.check(1e-9 * x.brep.size()).map_err(|k| k.msg)?;
    Ok(gcs_core::brep::props::volume(&x.brep) / x.mm.powi(3))
}

/// The kinds of the surfaces of the exact solid `name`'s faces, by face.
fn kinds(e: &Elaborated, name: &str) -> std::collections::BTreeMap<String, &'static str> {
    let x = e.sketch.exact_solid(index(e, name)).unwrap();
    x.brep.faces().iter().map(|f| (f.name.joined(), f.surface.kind())).collect()
}

/// `got` within `rel` of `want`, said with both.
fn near(got: f64, want: f64, rel: f64, what: &str) {
    assert!((got - want).abs() <= rel * want.abs(), "{what}: {got} against {want} (±{rel})");
}

/// The names of the faces of the family `name` that survive.
fn faces_of(e: &Elaborated, name: &str) -> std::collections::BTreeSet<String> {
    let s = e.sketch.evaluated_solid(index(e, name), Report).unwrap();
    s.surviving_faces().iter().map(|f| f.to_string()).collect()
}

/// Why the family `name` is refused, its words.
fn refused(e: &Elaborated, name: &str) -> String {
    match gcs_core::solid::validate(&e.sketch, index(e, name)) {
        Ok(()) => panic!("`{name}` was not refused"),
        Err(m) => m,
    }
}

/// **A reducer is its prismatoid**: a hollow square whose size runs linearly from 24 to 12 over
/// 40 mm has an area linear in `s`, so V = 40 · (8 · 18 − 16) = 5120 mm³ — and every wall is flat,
/// so the faceting holds it exactly.
#[test]
fn a_reducer_is_its_prismatoid() {
    let e = family(REDUCER);
    near(volume(&e, "body").unwrap(), 5120.0, 1e-9, "reducer");
}

/// **A bend is Pappus**: an 18 mm hollow square (area 128) carried a quarter turn round a bend of
/// radius 30, its centroid on the arc: V = 128 · 30 · π/2 = 1920π mm³.
#[test]
fn a_bend_is_pappus() {
    let e = family(ELBOW);
    near(volume(&e, "body").unwrap(), 1920.0 * PI, 1e-9, "elbow");
}

/// **A twisted prism is A·L at any twist** (Cavalieri): every section is the 20 mm square, so the
/// duct turned a quarter and the auger turned three and a half turns — which no pairing of two
/// faces can say — are both 20² · 40 = 16000 mm³, their walls twisted sheets (`family::Sheet`).
#[test]
fn a_twisted_prism_is_cavalieri_at_any_twist() {
    let e = family(TWISTED);
    near(volume(&e, "duct").unwrap(), 16000.0, 1e-9, "a quarter turn");
    near(volume(&e, "auger").unwrap(), 16000.0, 1e-9, "three and a half turns");
}

/// **And under any law**: the turn eased in and out, `twist · (3s² − 2s³)` — `std.stations.Twisted`
/// given that fraction for `s` — is an expression no unknown of the drawing could be (one free
/// name, affine), and a station holds `s` at a number, so the law is its body's to say.  The
/// sections are the same squares: 16000 again.
#[test]
fn an_eased_twist_is_cavalieri_too() {
    let law = "std.stations.Twisted(st.n, twist: twist, reach: 10mm, s: 3 * s^2 - 2 * s^3)";
    let eased = TWISTED.replace("std.stations.Twisted(st.n, twist: twist, reach: 10mm, s: s)", law);
    assert_ne!(eased, TWISTED, "the law is written in");
    let e = family(&eased);
    near(volume(&e, "duct").unwrap(), 16000.0, 1e-9, "an eased quarter turn");
}

/// **A scaled prism is a frustum, and one scaled to nothing a pyramid**: the square shrinking from
/// 20 to its centre over 30 mm is 20² · 30 / 3 = 4000 mm³; its end is an apex, where the station
/// loses rank, so it is read as the limit of the stations closing in and never solved (finding
/// 9), and it has no `end` cap.  Stopped halfway, it is the frustum 15/3 · (400 + 100 + 200).
#[test]
fn a_scaled_prism_is_a_frustum_and_a_pyramid_its_limit() {
    let e = family(PYRAMID);
    near(volume(&e, "pyramid").unwrap(), 4000.0, 1e-9, "the pyramid");
    let faces = faces_of(&e, "pyramid");
    assert!(faces.contains("pyramid.start") && !faces.contains("pyramid.end"), "{faces:?}");
    let e = family(&PYRAMID.replace("param s: Scalar over (0, 1)", "param s: Scalar over (0, 0.5)"));
    near(volume(&e, "pyramid").unwrap(), 3500.0, 1e-9, "the frustum");
}

/// **A square lofted to a circle** as one section: a rounded square whose corner radius runs from
/// 0 to 10 while its flats run from 20 to nothing.  At `s = 0` the corners are arcs of radius 0
/// and the station solves; at `s = 1` the flats are points.  area(s) = 400(1 − s)² + 800s(1 − s)
/// + 100πs², so V = 8000 + 1000π mm³.  Its corners' walls start from an edge of no length.
#[test]
fn a_square_lofts_to_a_circle() {
    let e = family(SQUARE_TO_CIRCLE);
    near(volume(&e, "transition").unwrap(), 8000.0 + 1000.0 * PI, 1e-9, "square to circle");
}

/// **A spring and a thread**: a wire of radius 1.5 square to a helix of radius 10, pitch 5, four
/// turns, its centroid on the helix, is A × the helix's length, π · 1.5² · 4√((20π)² + 5²); a 2 mm
/// axial square under a screw of pitch 4, three turns, is Pappus, 4 · 2π · 10 · 3 = 240π.
#[test]
fn a_spring_and_a_thread() {
    let e = family(SPRING);
    let helix = 4.0 * ((20.0 * PI).powi(2) + 25.0).sqrt();
    near(volume(&e, "spring").unwrap(), PI * 1.5 * 1.5 * helix, 1e-9, "the spring");
    near(volume(&e, "thread").unwrap(), 240.0 * PI, 1e-9, "the thread");
}

/// **Two rails hold the width**: the blade's edges reach rails drawn in plan, so its width runs
/// linearly from 20 to 8 over 50 mm and V = 3 · 50 · 14 = 2100 mm³, every wall flat.
#[test]
fn two_rails_hold_a_blade() {
    let e = family(BLADE);
    near(volume(&e, "blade").unwrap(), 2100.0, 1e-9, "the blade");
}

/// **A smooth loft is its quadrature**: the bottle's circles reach the spline through its three
/// rims (L7), so V = π∫ x² dy over the rail — on each of its two spans a polynomial of degree 8 in
/// the rail's parameter, which five Gauss–Legendre points integrate exactly.  The rail is a
/// clamped cubic of five control points, read off the solve.
#[test]
fn a_smooth_loft_is_its_quadrature() {
    let e = family(BOTTLE);
    let sk = &e.sketch;
    let rail = e.map.ent_named("rail").unwrap();
    assert_eq!(rail.kind, EntKind::Spline);
    assert_eq!(sk.splines[rail.i()].ctrl.len(), 5, "a cubic of five control points");
    assert_eq!(gcs_core::curve::domain(sk, rail.i()), (0.0, 2.0), "a span a pair of sections");
    // five-point Gauss–Legendre on (−1, 1)
    let (inner, outer) = ((5.0 - 2.0 * (10.0f64 / 7.0).sqrt()).sqrt() / 3.0,
                          (5.0 + 2.0 * (10.0f64 / 7.0).sqrt()).sqrt() / 3.0);
    let (w1, w2) = ((322.0 + 13.0 * 70f64.sqrt()) / 900.0, (322.0 - 13.0 * 70f64.sqrt()) / 900.0);
    let gauss = [(0.0, 128.0 / 225.0), (-inner, w1), (inner, w1), (-outer, w2), (outer, w2)];
    let want: f64 = (0..2).map(|span| gauss.iter().map(|&(x, w)| {
        let f = gcs_core::curve::eval(sk, rail.i(), span as f64 + 0.5 * (x + 1.0));
        0.5 * w * PI * f.p.0.powi(2) * f.d1.1
    }).sum::<f64>()).sum();
    near(volume(&e, "bottle").unwrap(), want, 1e-9, "the bottle");
}

/// The ends of the pieces the walls of the family `name` are fitted in, each wall's alike.
fn piece_ends(e: &Elaborated, name: &str) -> Vec<f64> {
    use gcs_core::brep::family::Sheet;
    let x = e.sketch.exact_solid(index(e, name)).unwrap();
    let mut out: Vec<Vec<f64>> = x.brep.faces().iter()
        .filter_map(|f| f.surface.defined::<Sheet>())
        .map(|w| w.stations.spans.iter().flatten().copied().collect())
        .collect();
    out.dedup();
    assert_eq!(out.len(), 1, "the walls' pieces are not one family's: {out:?}");
    out.remove(0)
}

/// **A wall's pieces end where the section passes a knot of the spline it runs along** (#1633): the
/// stations are smooth to either side of it and no polynomial runs over it, and a piece left to the
/// check alone lay across it wherever its rounding put it.  The bottle's rim passes the rail's one
/// inner knot at the shoulder, a number its own statements solve for; a section of a sheet at a
/// height passes the sheet's at the height itself.
#[test]
fn a_walls_pieces_end_at_the_knots_its_section_passes() {
    let ends_at = |e: &Elaborated, name: &str, knots: &[f64]| {
        let ends = piece_ends(e, name);
        for k in knots {
            let off = ends.iter().map(|s| (s - k).abs()).fold(f64::INFINITY, f64::min);
            assert!(off < 1e-12, "`{name}`: no piece ends at {k}, the nearest {off:.1e} off: {ends:?}");
        }
        ends.len() / 2
    };
    ends_at(&family(BOTTLE), "bottle", &[60.0 / 90.0]);
    let sheet = "unit mm\nuse std\nuse std.place (aligned)\n\
        rows := [{z: 0mm, a: 5mm}, {z: 7mm, a: 8mm}, {z: 14mm, a: 7mm}, {z: 20mm, a: 6mm},\n\
          {z: 26mm, a: 9mm}, {z: 30mm, a: 7mm}]\n\
        repeat row in rows {\n\
          repeat p in [{x: 0mm, up: 0mm}, {x: 8mm, up: 3mm}, {x: 16mm, up: 4mm}, {x: 24mm, up: 0mm}] {\n\
            pole := fix((p.x, row.a + p.up, row.z)) point }\n\
          line_at := spline(pole)\n\
        }\n\
        skin := spline(line_at) knots [0, 0, 0, 0, 0.3388552646, 0.6698607583, 1, 1, 1, 1]\n\
        param v: Scalar over (0, 1)\n\
        lv := plane\nlv aligned std.top\nlv.origin in(t == v) skin.r0\n\
        in lv {\n  rail := skin at v\n  chord := line(rail.k0, rail.k3)\n\
          within := face(rail, chord)\n}\n\
        body := solid({ p | some v: p in within at v })\n";
    // (three spans of a cubic sheet: a piece longer than a span is the only thing that cuts one)
    let pieces = ends_at(&family(sheet), "body", &[0.3388552646, 0.6698607583]);
    assert!(pieces <= 8, "the sheet's section runs in {pieces} pieces");
}

/// **Walls are named by the section's edges** under its instance (finding 12): the reducer's
/// outer loop's sides as the face names them, its hole's by the loop they came from, all under
/// the section's path `sec`; the caps are `start` and `end`.  A name never depends on position.
#[test]
fn walls_are_named_by_the_sections_edges() {
    let e = family(REDUCER);
    let faces = faces_of(&e, "body");
    let want = ["body.start", "body.end", "body.sec.ab", "body.sec.bc", "body.sec.cd",
                "body.sec.da", "body.sec.inner.loop.ab", "body.sec.inner.loop.bc",
                "body.sec.inner.loop.cd", "body.sec.inner.loop.da"];
    assert_eq!(faces.len(), want.len(), "{faces:?}");
    for w in want {
        assert!(faces.contains(w), "no `{w}` in {faces:?}");
    }
    let e = family(SQUARE_TO_CIRCLE);
    let faces = faces_of(&e, "transition");
    for w in ["transition.k0", "transition.top", "transition.right", "transition.end"] {
        assert!(faces.contains(w), "no `{w}` in {faces:?}");
    }
}

/// **The station is written in place and never drawn**: solved with the drawing (the document is
/// DOF 0 with it), but no stroke, no pane and no callout of it reaches the page.
#[test]
fn the_station_is_never_drawn() {
    let mut e = family(REDUCER);
    let SolidDef::Family { station, .. } = &e.sketch.solids[index(&e, "body")].def else {
        panic!("a face family");
    };
    let station = station.clone();
    assert!(station.iter().any(|s| s.kind == EntKind::Frame), "the station's plane is its");
    let drawn = e.sketch.drawn();
    assert!(!drawn.iter().any(|d| station.contains(d)), "a station's entity is drawn");
    assert!(drawn.iter().any(|d| d.kind == EntKind::Line), "the guide is drawn");
    let dimensioned: Vec<_> = gcs_core::callout::layout(&e.sketch, 1.0).into_iter()
        .filter_map(|k| e.sketch.constraints.iter().find(|c| c.id == k.id))
        .filter(|c| c.entities().iter().any(|x| station.contains(x)))
        .map(|c| c.kind)
        .collect();
    assert!(dimensioned.is_empty(), "a station's dimension is drawn: {dimensioned:?}");
    use gcs_core::diagnose::{diagnose, DiagnoseOptions};
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert_eq!(d.dof, 0, "the drawn station is held");
}

/// **Only an end may lose rank**: the pyramid run past its apex, `s` over (0, 1.5), meets the
/// section shrunk to nothing inside the interval, which is refused where it happens — as the rank
/// lost there where a station stands at it, or as the side whose length `size * (1 - s)` comes to
/// less than nothing at the first station past it, which a magnitude never is (#630: its row
/// squares the sign away, and the square would open out again into an hourglass).
#[test]
fn a_station_that_loses_rank_inside_is_refused_there() {
    let e = family(&PYRAMID.replace("param s: Scalar over (0, 1)", "param s: Scalar over (0, 1.5)"));
    let m = refused(&e, "pyramid");
    let number = |t: &str| t.split(|c: char| !(c.is_ascii_digit() || c == '.')).next()
        .and_then(|n| n.parse::<f64>().ok());
    let there = |w: &str| m.split(w).nth(1).and_then(number);
    assert!(m.contains("not held") || m.contains("a magnitude is never negative"), "{m}");
    assert!(there("the station at ").is_some_and(|s| (s - 1.0).abs() < 1e-3), "{m}");
}

/// **The swept volume may not cross itself**: the elbow's 18 mm section bent on a radius of 8
/// reaches past the bend's axis, which a bend's section may not.
#[test]
fn a_section_reaching_past_its_bend_is_refused() {
    let e = family(&ELBOW.replace("bend_radius := 30mm", "bend_radius := 8mm"));
    let m = refused(&e, "body");
    assert!(m.contains("crosses itself"), "{m}");
}

/// A strip 20 wide and 2 thick beside the line `fold`, its other corners `more` and its width there
/// `wide` at `s`, turned about the line by `angle`; and `rest` of the document.
fn hinged(angle: &str, start: &str, wide: &str, rest: &str) -> String {
    format!("unit mm\nuse std\nuse std.solids\nuse std.solids (cut, union)\nparam s: Scalar over (0, 1)\n\
        in std.front {{\n  a := point\n  a coincident std.front.origin\n  b := point hint((20, 0))\n  \
          a distance(20mm, along: u) b\n  a level(std.front.v) b\n  fold := line(a, b)\n}}\n\
        component Station(fold: line, s: Scalar) \
            gives (sec: face) {{\n  here := std.front at(under: fold) {angle} * s\n  \
          in here {{\n    p := point hint((0, 0))\n    q := point hint((20, 0))\n    \
            r := point hint((20, -2))\n    t := point hint((0, -2))\n    {start}\n    \
            p distance({wide}, along: here.u) q\n    p level(here.v) q\n    q level(here.u) r\n    \
            p level(here.u) t\n    t level(here.v) r\n    p distance(-2mm, along: here.v) t\n    \
            side := line(p, q)\n    tip := line(q, r)\n    low := line(r, t)\n    \
            root := line(t, p)\n    sec := face(side, tip, low, root)\n  }}\n}}\n\
        body := solid({{ p | some s: p in Station(fold, s: s).sec at s }})\n{rest}")
}

/// **A section turned about its own side sweeps no wall there** (a hem closed flat): the caps meet
/// along the line, at any angle to a whole turn, either way; where the strip narrows as it turns, at
/// an even rate or not, the walls beside it meet the caps along what its side leaves. Each is its
/// integral, `θ/2 · ρ² · mean width`.
#[test]
fn a_strip_turned_about_its_own_side_sweeps_no_wall_there() {
    let on = "p coincident here.origin";
    let cases = [
        ("90deg", on, "20mm", 10.0), ("-90deg", on, "20mm", 10.0), ("180deg", on, "20mm", 20.0),
        ("360deg", on, "20mm", 40.0), ("90deg", on, "20mm - 5mm * s", 8.75),
        ("180deg", on, "20mm - 5mm * s", 17.5), ("90deg", on, "20mm - 5mm * s^2", 55.0 / 6.0),
        ("360deg", on, "20mm - 5mm * s^2", 110.0 / 3.0), ("180deg", on, "20mm - 20mm * s", 10.0),
        ("90deg", "p level(here.v) here.origin\n    p distance(-2mm * s, along: here.u) here.origin",
         "20mm - 7mm * s", 8.25),
    ];
    for (angle, start, wide, of_pi) in cases {
        let e = family(&hinged(angle, start, wide, ""));
        let what = format!("{wide} through {angle}");
        // (a quarter turn is `π/4 · 2² = π` a mm of width)
        near(volume(&e, "body").unwrap(), 2.0 * of_pi * PI, 1e-9, &what);
        let v = e.sketch.evaluated_solid(index(&e, "body"), Report).unwrap().volume();
        near(v, 2.0 * of_pi * PI, 2e-2, &what);
        assert!(faces_of(&e, "body").iter().all(|f| !f.contains("side")), "{:?}", faces_of(&e, "body"));
    }
}

/// It cuts, and joins what its caps stand on, as any solid does: a hole through it, and the sheet it
/// goes on into at either end, folded back flat on itself.
#[test]
fn a_strip_turned_about_its_own_side_joins_what_it_bends() {
    let rest = "in std.front {\n  a0 := point hint((0, -2))\n  b0 := point hint((20, -2))\n  \
        a1 := point hint((0, 2))\n  b1 := point hint((20, 2))\n  a level(std.front.u) a0\n  \
        b level(std.front.u) b0\n  a level(std.front.u) a1\n  b level(std.front.u) b1\n  \
        a distance(-2mm, along: v) a0\n  a0 level(v) b0\n  a distance(2mm, along: v) a1\n  \
        a1 level(v) b1\n  low := face(a, b, b0, a0, -> close)\n  high := face(a, b, b1, a1, -> close)\n}\n\
        one := solid(std.solids.Prism(low, from: 0mm, to: 30mm))\n\
        two := solid(std.solids.Prism(high, from: 0mm, to: 30mm))\n\
        hem := solid(body)\none union hem\ntwo union hem\n";
    let e = family(&hinged("180deg", "p coincident here.origin", "20mm", rest));
    near(volume(&e, "hem").unwrap(), 40.0 * PI + 2.0 * 1200.0, 1e-9, "a hem closed flat");
}

/// A section the line runs through still crosses itself.
#[test]
fn a_section_across_its_own_axis_is_refused() {
    let start = "p level(here.u) here.origin\n    p distance(-0.5mm, along: here.v) here.origin";
    let m = refused(&family(&hinged("90deg", start, "20mm", "")), "body");
    assert!(m.contains("crosses itself"), "{m}");
}

/// A strip 2 thick turned a quarter about a line 1 mm off it, `given` the station's own formals and
/// `width` what says how wide it is; `call` is the body, and `at` the ordinate of its near side.
fn strip(given: &str, width: &str, drawn: &str, call: &str, at: &str) -> String {
    format!("unit mm\nuse std\nparam s: Scalar over (0, 1)\nin std.front {{\n  a := point\n  \
        a coincident std.front.origin\n  b := point hint((20, 0))\n  a distance(20mm, along: u) b\n  \
        a level(std.front.v) b\n  fold := line(a, b)\n{drawn}}}\n\
        component Station(fold: line{given}, s: Scalar) gives (sec: face) {{\n  \
          here := std.front at(under: fold) 90deg * s\n  in here {{\n    p := point hint((0, -1))\n    \
            q := point hint((20, -1))\n    r := point hint((20, -3))\n    t := point hint((0, -3))\n    \
            p level(here.u) here.origin\n    here.origin distance({at}, along: here.v) p\n    \
            {width}\n    p level(here.v) q\n    q level(here.u) r\n    p level(here.u) t\n    \
            t level(here.v) r\n    p distance(-2mm, along: here.v) t\n    side := line(p, q)\n    \
            sec := face(p, q, r, t, -> close)\n  }}\n}}\n{call}\n")
}

/// **A station written in place reads nothing else the parameter moves** (#1728): neither a number
/// its call gives, worked out once, nor geometry of the drawing, which stands still for it.  Each is
/// refused where it was built at the interval's start in every station, and the station named, as the
/// refusals say, is its integral: `π/4 · (3² - 1²)` over the mean width 17.5.
#[test]
fn a_station_in_place_reads_nothing_else_that_runs() {
    let wide = "p distance(wide, along: here.u) q";
    let numbered = |call: &str| strip(", wide: Length", wide, "", call, "-1mm");
    let body = |args: &str| format!("body := solid({{ p | some s: p in Station({args}).sec at s }})");
    let named = |args: &str| format!("st := Station({args})\n\
                                      body := solid({{ p | some s: p in st.sec at s }})");
    let taper = "fold, wide: 20mm - 5mm * s, s: s";
    for args in [taper, "fold, 20mm - 5mm * s, s: s", "fold, wide: 20mm - 5mm * s"] {
        let (_, said) = read(&numbered(&body(args)));
        assert!(said.iter().any(|m| m.contains("20mm - 5mm * s`: `s` runs over an interval")
            && m.contains("`st := Station(…, s: s)`")), "{args}: {said:?}");
    }
    let e = family(&numbered(&named(taper)));
    near(volume(&e, "body").unwrap(), 35.0 * PI, 1e-9, "named");
    let e = family(&numbered(&body("fold, wide: 17.5mm, s: s")));
    near(volume(&e, "body").unwrap(), 35.0 * PI, 1e-9, "a number that stands");

    let ruled = |call: &str| strip(", rule: line", "side equal rule", "  \
        m := point hint((0, 5))\n  n := point hint((20, 5))\n  a distance(5mm, along: v) m\n  \
        a level(std.front.u) m\n  m level(std.front.v) n\n  \
        m distance(20mm - 5mm * s, along: u) n\n  rule := line(m, n)\n", call, "-1mm");
    let (_, said) = read(&ruled(&body("fold, rule, s: s")));
    assert!(said.iter().any(|m| m.contains("moves as `s` runs")), "{said:?}");
    let e = family(&ruled(&named("fold, rule, s: s")));
    near(volume(&e, "body").unwrap(), 35.0 * PI, 1e-9, "ruled, named");
}

/// A section the line it turns about runs through the middle of crosses itself, and is said to.
#[test]
fn a_section_its_axis_runs_through_is_said_to_cross_itself() {
    let call = "body := solid({ p | some s: p in Station(fold, wide: 20mm, s: s).sec at s })";
    let wide = "p distance(wide, along: here.u) q";
    let m = refused(&family(&strip(", wide: Length", wide, "", call, "1mm")), "body");
    assert!(m.contains("the line its section turns about runs through the section"), "{m}");
}

/// A curve written in place reads its own number nowhere in its call, where the document has another
/// of the name (#1728).
#[test]
fn a_traced_call_is_not_given_the_number_it_runs() {
    let src = |k: &str| format!("unit mm\nuse std\nu := 30deg\ncomponent Arc(c: point, a: Length, \
        u: Angle) gives (p: point) {{\n  p := point(x: c.x + a * cos(u), y: c.y + a * sin(u))\n}}\n\
        in std.front {{\n  o := point\n  o coincident std.front.origin\n}}\n{k}\n");
    let (_, said) = read(&src("k := trace(Arc(o, a: 10mm + 5mm * sin(u)).p over u in (0deg, 90deg))"));
    assert!(said.iter().any(|m| m.contains("`u` runs over an interval")), "{said:?}");
    let (_, said) = read(&src("w := u\nk := trace(Arc(o, a: 10mm + 5mm * sin(w)).p over u in (0deg, 90deg))"));
    assert!(said.is_empty(), "{said:?}");
}

/// **What a family is written over, refused where it is written** (#398 B): its formal given
/// anything but the parameter, a parameter the component has no formal for, a parameter not
/// declared, an interval run backwards (the declaration's own refusal), and a family inside a
/// component over a parameter of the document, which its body does not see.
#[test]
fn a_family_is_written_over_an_instance_in_place() {
    let bound = REDUCER.replace("wall: 2mm).sec", "wall: 2mm, s: 0.5).sec");
    let (_, said) = read(&bound);
    assert!(said.iter().any(|m| m.contains("so the call gives it nothing else")), "{said:?}");
    let other = REDUCER.replace("param s: Scalar", "param t: Scalar").replace("some s:", "some t:")
        .replace(".profile at s })", ".profile at t })");
    let (_, said) = read(&other);
    assert!(said.iter().any(|m| m.contains("has no formal `t`")), "{said:?}");
    let (_, said) = read(&REDUCER.replace("some s:", "some u:").replace(".profile at s })", ".profile at u })"));
    assert!(said.iter().any(|m| m.contains("`u` names no parameter declared here")),
            "{said:?}");
    let (_, said) = read(&REDUCER.replace("param s: Scalar over (0, 1)",
                                          "param s: Scalar over (1, 0)"));
    assert!(said.iter().any(|m| m.contains("increasing interval")), "{said:?}");
    let written = "body := solid({ p | some s: p in Reducer(guide, std.z, inlet: 24mm, outlet: 12mm, wall: 2mm)\
                   .sec.profile at s })";
    assert!(REDUCER.contains(written));
    let inside = written.replace("std.z", "up");
    let wrapped = REDUCER.replace(written, "part := Part(guide, std.z)")
        .replace("in std.top {", &format!("component Part(guide: line, up: axis) {{\n  \
                                           {inside}\n}}\nin std.top {{"));
    let (_, said) = read(&wrapped);
    assert!(said.iter().any(|m| m.contains("stands where it is declared")), "{said:?}");
}

/// **A station drawn in the document and given the parameter** (#398 B) is the drawing's own
/// face swept as the parameter runs, `sweep(st.sec.profile over s)`: drawn where the parameter
/// stands, its start, and solved again at every other station — the reducer's 5120 mm³, as the
/// station written in place sweeps.
#[test]
fn a_station_drawn_in_the_document_sweeps_as_its_parameter_runs() {
    let written = "body := solid({ p | some s: p in Reducer(guide, std.z, inlet: 24mm, outlet: 12mm, wall: 2mm)\
                   .sec.profile at s })";
    let drawn = REDUCER.replace(written, "st := Reducer(guide, std.z, inlet: 24mm, outlet: 12mm, \
                                          wall: 2mm, s: s)\nbody := solid({ p | some s: p in st.sec.profile at s })");
    let e = family(&drawn);
    near(volume(&e, "body").unwrap(), 5120.0, 1e-9, "the reducer drawn in the document");
    // drawn where the parameter stands: its start, the inlet's 24 mm square
    let s = e.sketch.held["s"].param;
    assert_eq!(e.sketch.params[s as usize].value, 0.0);
}

/// A frustum lofted by a component that owns the number it runs over: its level at `v` a square
/// narrowing from `foot` to `head` as it climbs, on the plane it is given.
const TAPER: &str = "\
unit mm
use std
use std.place (aligned)
use std.shapes

component Taper(foot: Length, head: Length, h: Length) {
  param v: Scalar over (0, 1)
  in std.front {
    p0 := fix((0mm, 0mm)) point
    p1 := fix((0mm, h)) point
    rise := line(p0, p1)
  }
  lv := plane
  lv aligned std.top
  lv.origin in(t == v) rise
  in lv {
    c := fix((0mm, 0mm)) point
    sq := std.shapes.CenteredRectangle(c, w: foot + (head - foot) * v, h: foot + (head - foot) * v)
    f := face(sq.loop)
  }
  body := solid({ p | some v: p in f at v })
}
a := Taper(foot: 20mm, head: 10mm, h: 30mm)
";

/// **A component owns the number its body runs over** (#391 S1): `param v: … over (a, b)` in a
/// component's body is a parameter of each instance (`a.v`), its family's station what that
/// instance drew. Two instances run apart, each its own size, and one beside a document's own `v`
/// is not run by it; what is drawn of an instance moves none of the other's.
#[test]
fn a_component_owns_the_number_its_body_runs_over() {
    let frustum = |a: f64, b: f64, h: f64| h * (a * a + a * b + b * b) / 3.0;
    let e = family(TAPER);
    near(volume(&e, "a.body").unwrap(), frustum(20.0, 10.0, 30.0), 1e-9, "one taper");
    assert!(e.sketch.parameters.contains_key("a.v"), "{:?}", e.sketch.parameters);
    let two = format!("{TAPER}b := Taper(foot: 12mm, head: 6mm, h: 5mm)\n\
                       param v: Scalar over (0, 2)\n");
    let e = family(&two);
    near(volume(&e, "a.body").unwrap(), frustum(20.0, 10.0, 30.0), 1e-9, "the first of two");
    near(volume(&e, "b.body").unwrap(), frustum(12.0, 6.0, 5.0), 1e-9, "the second");
    // the caller's parameter is none of the body's: a body reads what it is given
    let (_, said) = read(&two.replace("  param v: Scalar over (0, 1)\n", ""));
    assert!(said.iter().any(|m| m.contains("`v`")), "{said:?}");
}

/// **A component's family takes a name too** (#744 over #391 S1): `w := { … }` over the number
/// the component owns and `solid(w)` is the family written in place, of each instance.
#[test]
fn a_components_family_takes_a_name() {
    let named = TAPER.replace("  body := solid({ p | some v: p in f at v })\n",
                              "  w := { p | some v: p in f at v }\n  body := solid(w)\n");
    assert_ne!(named, TAPER);
    let e = family(&format!("{named}b := Taper(foot: 12mm, head: 6mm, h: 5mm)\n"));
    let frustum = |a: f64, b: f64, h: f64| h * (a * a + a * b + b * b) / 3.0;
    near(volume(&e, "a.body").unwrap(), frustum(20.0, 10.0, 30.0), 1e-9, "a named family");
    near(volume(&e, "b.body").unwrap(), frustum(12.0, 6.0, 5.0), 1e-9, "another instance's");
}

/// **A stretch of a component's own number is that number's** (`claim every v in (a, b): …`,
/// `trace(p over v in (a, b))`): read inside the component as over the whole of it, whether or not
/// the document declares a `v` too.
#[test]
fn a_stretch_of_a_components_number_is_its_own() {
    let own = TAPER.replace("use std.shapes\n", "use std.shapes\nuse std.solids\n")
        .replace("  body := ", "  path := trace(sq.a over v in (0, 0.5))\n  \
            disc := solid(std.solids.Prism(f, from: 0mm, to: 1mm))\n  \
            post := solid(std.solids.Prism(f, from: 10mm, to: 12mm))\n  \
            claim every v in (0, 0.5): disc clear(0.1mm) post\n  body := ");
    for text in [own.clone(), format!("{own}param v: Scalar over (0, 3)\n")] {
        let e = family(&text);
        let path = &e.sketch.curves[index(&e, "a.path")].over;
        assert!(path.name == "a.v" && (path.from, path.to) == (0.0, 0.5), "{path:?}");
        let claims = &e.sketch.solid_claims;
        assert!(claims.len() == 1 && claims[0].over().is_some_and(|s| s.name() == "a.v"
            && s.is_declared()), "{claims:?}");
    }
}

/// **A sketch a component runs is written back as a program that reads**: `a.v` under a name a
/// document can declare.
#[test]
fn a_components_number_is_lifted_under_a_name() {
    let text = gcs_core::program::dumps(&family(TAPER).sketch);
    assert!(text.contains("param a_v: Scalar over (0, 1)"), "{text}");
    let (_, errors) = gcs_core::syntax::parse(&text);
    assert!(errors.is_empty(), "{errors:?}\n{text}");
}

/// **A placed instance's body stands where the instance does**: a component whose body runs over a
/// number of its own, drawn over points of its own in space, mated off the origin and turned a
/// quarter about `z`.  Its stations are read in the instance's frame (`Part::around_all` brings
/// the frame a point is drawn in), where they stood at the world's origin.
#[test]
fn a_placed_instances_body_stands_where_the_instance_does() {
    let text = "\
unit mm
use std
use std.place (aligned)

component Post() gives (foot: point, rise: line, c: point, body: solid) {
  foot := fix((1mm, 0mm, 0mm)) point
  head := fix((5mm, 0mm, 10mm)) point
  construction rise := line(foot, head)
  param v: Scalar over (0, 1)
  lv := plane
  lv aligned std.top
  lv.origin in(t == v) rise
  in lv {
    repeat q in [(-1mm, -1mm), (1mm, -1mm), (1mm, 1mm), (-1mm, 1mm)] { c := fix(q) point }
    sq := face(c, -> close)
  }
  body := solid({ p | some v: p in sq at v })
}

home := Post()
away := Post()
at := fix((10mm, 20mm, 30mm)) point
away.std.origin coincident at
away.std.x parallel(sense: same) std.y
away.std.z parallel(sense: same) std.z
";
    let e = family(text);
    let centre = |name: &str| {
        let x = e.sketch.exact_solid(index(&e, name)).unwrap();
        let m = gcs_core::brep::props::moments(&x.brep, [0.0; 3], 1.0, [true; 10]);
        [m[1], m[2], m[3]].map(|c| c / m[0] / x.mm)
    };
    for (name, want) in [("home.body", [3.0, 0.0, 5.0]), ("away.body", [10.0, 23.0, 35.0])] {
        near(volume(&e, name).unwrap(), 40.0, 1e-9, name);
        let got = centre(name);
        for k in 0..3 {
            near(got[k] + 100.0, want[k] + 100.0, 1e-9, name);
        }
    }
}

/// A disc of the radius of a circle drawn beside the guide, shrinking to half of it as it runs
/// 30 mm: a station reading the geometry it was given.
const CONE: &str = "\
unit mm
use std
use std.solids (cut)
use std.shapes
use std.stations

component Disc(g: line, up: axis, rim: circle, s: Scalar) gives (f: face) {
  st := std.stations.On(g, up: up, s: s)
  in st.n {
    k := circle(center: st.n.origin)
    radius(rim.r * (1 - s / 2)) k
  }
  f := face(k)
}

in std.top {
  o := point
  fix((0mm, 0mm)) o
  e := point
  fix((0mm, 30mm)) e
  guide := line(o, e)
  c := point
  fix((50mm, 0mm)) c
  ring := circle(center: c)
  radius(10mm) ring
}
param s: Scalar over (0, 1)
cone := solid({ p | some s: p in Disc(guide, std.z, ring).f at s })
";

/// **A station reads the geometry it was given** as a traced body does (finding 1): the disc's
/// radius is the ring's, read where the solve put it (the ring's seed is not 10), shrinking to
/// half — a frustum, π · 30/3 · (10² + 10 · 5 + 5²) = 1750π, its wall a cone.
/// Moving the ring moves every station; reading the station's own geometry is refused.
#[test]
fn a_station_reads_the_geometry_it_was_given() {
    let e = family(CONE);
    near(volume(&e, "cone").unwrap(), 1750.0 * PI, 1e-9, "the frustum");
    let e = family(&CONE.replace("radius(10mm) ring", "radius(8mm) ring"));
    near(volume(&e, "cone").unwrap(), 1750.0 * PI * 0.64, 1e-9, "the ring made smaller");
    let own = CONE.replace("radius(rim.r * (1 - s / 2)) k", "radius(rim.r * (1 - s / 2)) k\n    \
                           q := point\n    q distance(k.r) st.n.origin");
    let (_, said) = read(&own);
    assert!(said.iter().any(|m| m.contains("station's own geometry")), "{said:?}");
}


/// **The fast path is what the numbers say** (#243 L2): a wall lies on a plane, a cylinder, a cone
/// or a torus where its edge's numbers keep to one — never by what wrote them — on the surface its
/// first rim sweeps where the section is carried rigidly (L6), and on the sheet the station sweeps
/// (`family::Sheet`) everywhere else.  The reducer and the pyramid are all planes; the elbow's
/// flat walls are planes and its curved ones cylinders about the bend; the disc shrinking is a
/// cone; the twisted duct, screwed rigidly along its guide, is blends; the square running to a
/// circle keeps sheets.  Each lowered wall was held to its sheet (its points, and its area) before
/// it was kept.
#[test]
fn walls_lie_on_the_surfaces_their_numbers_say() {
    let all = |e: &Elaborated, name: &str, want: &[&str]| {
        let k = kinds(e, name);
        let cap = |n: &str| n.ends_with(".start") || n.ends_with(".end");
        let walls: Vec<&str> = k.iter().filter(|(n, _)| !cap(n)).map(|(_, &kind)| kind).collect();
        assert!(!walls.is_empty() && walls.iter().all(|k| want.contains(k)), "{name}: {k:?}");
        k
    };
    all(&family(REDUCER), "body", &["plane"]);
    all(&family(PYRAMID), "pyramid", &["plane"]);
    let k = all(&family(ELBOW), "body", &["plane", "cylinder"]);
    assert_eq!(k.values().filter(|&&v| v == "cylinder").count(), 4, "{k:?}");
    all(&family(CONE), "cone", &["cone"]);
    all(&family(TWISTED), "duct", &["blend"]);
    let k = kinds(&family(SQUARE_TO_CIRCLE), "transition");
    assert!(k.values().any(|&v| v == "family") && k.values().any(|&v| v == "plane"), "{k:?}");
}

/// **A family is a solid like any other** (#243 L2): the 60 × 20 × 60 slab cut by the twisted
/// duct running through it loses the duct's 20² · 20 there — 72000 − 8000 = 64000 mm³ — the
/// slab's faces cut along curves traced where they meet the duct's twisted walls (blends since
/// L6: the duct is its section screwed).
#[test]
fn a_family_cuts_like_any_solid() {
    // the duct alone: the auger, written last, left off
    let auger = TWISTED.find("// Three and a half turns").expect("the auger");
    let src = TWISTED[..auger].replacen("use std\n", "use std\nuse std.solids (cut)\nuse std.shapes\n", 1) + "in std.top {\n  m := point\n  fix((0mm, 20mm)) m\n}\n\
        r := std.shapes.CenteredRectangle(m, w: 60mm, h: 20mm) in std.top\nslab := face(r.loop)\n\
        block := solid(std.solids.Prism(slab, from: -30mm, to: 30mm))\nduct cut block\n";
    let e = family(&src);
    near(volume(&e, "block").unwrap(), 64000.0, 1e-9, "the slab less the duct");
    let k = kinds(&e, "block");
    assert!(k.iter().any(|(n, &v)| n.starts_with("duct.") && v == "blend"), "{k:?}");
    assert!(!k.contains_key("duct.start") && !k.contains_key("duct.end"), "{k:?}");
}

/// **And it is written as STEP**: each sheet as the net fitted within the file's tolerance, its
/// rails and rims likewise, and the file read back describes the solid (`step_check::verify`).
#[test]
fn a_family_is_written_as_step() {
    for (src, name) in [(TWISTED, "duct"), (ELBOW, "body"), (SPRING, "spring")] {
        let e = family(src);
        let x = e.sketch.exact_solid(index(&e, name)).unwrap();
        let text = gcs_core::brep::step::write(&x.brep, name, 1e-3, gcs_core::brep::step::Fit::Exact).unwrap();
        let solid = gcs_core::brep::step_check::Solid::of(&x.brep);
        gcs_core::brep::step_check::verify(&text, &solid).unwrap_or_else(|m| panic!("{name}: {m}"));
    }
}

/// **The solid the page shows is the exact one**: the evaluated elbow is its B-rep meshed, its
/// volume the B-rep's own, and its walls named by the section's edges.
#[test]
fn the_evaluated_family_is_its_exact_brep() {
    let e = family(ELBOW);
    let s = e.sketch.evaluated_solid(index(&e, "body"), Report).unwrap();
    assert_eq!(s.volume(), volume(&e, "body").unwrap());
    assert!(s.surviving_faces().iter().any(|f| f.starts_with("body.") && !f.ends_with("start")));
}

/// **A family's walls under an affine map** (`Brep::mapped`): a shear wraps the square-to-circle
/// transition's walls (`family::Sheet`) and the twisted duct's screwed sheets (`blend::Blend`)
/// as their images; each body stays a valid boundary of `|det M|` times its volume, mapped back it is
/// itself again, and its STEP file — each wall the image of its fitted net — reads back face for face.
#[test]
fn a_family_mapped_is_its_image() {
    use gcs_core::brep::affine::Affine;
    use gcs_core::brep::geom::Surface;
    for (src, name) in [(SQUARE_TO_CIRCLE, "transition"), (TWISTED, "duct")] {
        let e = family(src);
        let x = e.sketch.exact_solid(index(&e, name)).unwrap();
        let b = &x.brep;
        let whole = gcs_core::brep::props::volume(b);
        let a = Affine::new([[1., 0.4, 0.2], [0., 1., -0.3], [0.1, 0., 1.]], [1., -2., 0.5]).unwrap();
        let m = b.mapped(&a);
        assert!(m.faces().iter().any(|f| matches!(&f.surface, Surface::Affine(w)
            if matches!(w.of, Surface::Defined(..)))), "{name}: a wall wrapped");
        m.check(1e-9 * m.size()).unwrap_or_else(|k| panic!("{name}: {}", k.msg));
        near(gcs_core::brep::props::volume(&m), a.det().abs() * whole, 1e-9, name);
        let back = m.mapped(&a.inverse());
        back.check(1e-9 * back.size()).unwrap_or_else(|k| panic!("{name}: {}", k.msg));
        near(gcs_core::brep::props::volume(&back), whole, 1e-9, name);
        let text = gcs_core::brep::step::write(&m, name, 1e-3, gcs_core::brep::step::Fit::Exact).unwrap();
        gcs_core::brep::step_check::verify(&text, &gcs_core::brep::step_check::Solid::of(&m))
            .unwrap_or_else(|k| panic!("{name}: {k}"));
    }
}

/// A diamond of half width `r` in a station's plane, its corners seeded off `r`; a second one
/// seeds its corners off a place, and off geometry, so every reader of a seed's text is asked.
fn diamond(law: &str, b: &str) -> String {
    format!("unit mm\nuse std\nuse std.stations\nuse std.solids\n\
        component Diamond(n: plane, r: Length) \
            gives (f: face) {{\n  in n {{\n    a := point hint((r, 0mm))\n    \
        b := point {b}\n    c := point hint((-r, 0mm))\n    d := point hint((0mm, -r))\n    \
        a level(v) n\n    n.origin distance(r) a\n    b level(u) n\n    n.origin distance(r) b\n    \
        c level(v) n\n    n.origin distance(r) c\n    d level(u) n\n    n.origin distance(r) d\n  }}\n  \
        f := face(a, b, c, d, -> close)\n}}\n\
        component Station(g: line, up: axis, s: Scalar) gives (sec: group) {{\n  \
        st := std.stations.On(g, up: up, s: s)\n  sec := Diamond(st.n, r: {law})\n}}\n\
        p0 := point\np1 := point\nfix((0mm, 0mm, 0mm)) p0\nfix((0mm, 0mm, 30mm)) p1\n\
        guide := line(p0, p1)\nparam s: Scalar over (0, 1)\n\
        body := solid({{ p | some s: p in Station(guide, std.y, s: s).sec.f at s }})\n")
}

/// The four corners of the one face a drawing's family sweeps, as they stand in its station's
/// plane, in the order the section makes them.
fn corners(e: &Elaborated) -> Vec<(f64, f64)> {
    let SolidDef::Family { face, .. } = &e.sketch.solids[index(e, "body")].def else {
        panic!("no family")
    };
    let mut points: Vec<usize> = e.sketch.children(gcs_core::model::EntRef::face(*face as usize))
        .into_iter()
        .flat_map(|l| e.sketch.children(l))
        .filter(|p| p.kind == EntKind::Point)
        .map(|p| p.i())
        .collect();
    points.sort();
    points.dedup();
    points.into_iter().map(|i| e.sketch.point_xy(i)).collect()
}

/// **A seed may read a number that runs, by any law** (#388): where the station is drawn, the
/// middle of the interval — an affine law, one kept as text, and one that text writes into a
/// place or beside geometry.  `30·∫2r²ds` each time, and each corner seeded where it is solved.
#[test]
fn a_section_seeds_itself_off_a_law_of_the_running_number() {
    let plain = "hint((0mm, r))";
    for (law, b, want) in [
        ("10mm - 5mm * s", plain, 3500.),
        ("10mm - 5mm * s^2", plain, 4300.),
        ("10mm - 5mm * s^2", "hint((a.x - r, r))", 4300.),
        ("10mm - 5mm * s^2", "hint(at: n.origin, toward: a, turn: 90deg * r / r)", 4300.),
    ] {
        let src = diamond(law, b);
        let (e, said) = read(&src);
        assert!(said.is_empty(), "{law}, {b}: {said:?}");
        // the drawn station's corners start where they belong, before anything is solved
        let r = if law.contains('^') { 8.75 } else { 7.5 };
        let stand = corners(&e);
        for (q, at) in stand.iter().zip([(r, 0.), (0., r), (-r, 0.), (0., -r)]) {
            assert!((q.0 - at.0).abs() + (q.1 - at.1).abs() < 1e-9, "{law}, {b}: {stand:?}");
        }
        assert_eq!(stand.len(), 4);
        near(volume(&family(&src), "body").unwrap(), want, 1e-9, law);
    }
}

/// **A family's material is read by its own boundary** (#243's field leaf): the signed distance from
/// the shell it is built as, where every wall is a surface with a closed foot — a pyramid's to its
/// nearest wall or its base, and outside to its apex, an edge or a wall.
#[test]
fn a_lofts_material_is_the_distance_from_its_walls() {
    use gcs_core::solid::MaterialField;
    let e = family(PYRAMID);
    let field = MaterialField::read(&e.sketch, index(&e, "pyramid"), 1e-10).expect("a loft's field");
    // the walls lean in 10 over 30, up the guide from the base in the front plane to the apex
    let long = 10f64.hypot(30.0);
    let wall = |x: f64, y: f64| (30.0 * (x - 10.0) + 10.0 * y) / long;
    for ([x, y, z], want) in [
        ([1.0, 2.0, 0.5], -2.0),
        ([3.0, 12.0, 1.0], wall(3.0, 12.0)),
        ([-1.0, 15.0, 2.0], wall(2.0, 15.0)),
        ([9.0, 12.0, 0.0], wall(9.0, 12.0)),
        ([0.0, 34.0, 0.0], 4.0),
        ([2.0, -3.0, 1.0], 3.0),
        ([13.0, -4.0, 0.0], 5.0),
    ] {
        let at = [x, y, z];
        assert!((field.value(at) - want).abs() < 1e-9, "{at:?}: {} for {want}", field.value(at));
    }
}

/// **A loft is a tool a motion carries** (#243): one whose section does not change is the prism it
/// looks like, and what either occupies over a part of a turn is one solid.
#[test]
fn a_loft_carried_by_a_turn_sweeps_what_its_prism_does() {
    let straight = PYRAMID.replace("size * (1 - s)", "size");
    assert_ne!(straight, PYRAMID);
    let e = family(&format!("{straight}\
        use std.solids\nparam turned: Angle over (0deg, 40deg)\n\
        in std.front {{\n  c := point hint((60mm, 0mm))\n  fix((60mm, 0mm)) c\n  \
        cc := point hint((60mm, 5mm))\n  fix((60mm, 5mm)) cc\n  axle := line(c, cc)\n  \
        m0 := point hint((0mm, 0mm))\n  fix((0mm, 0mm)) m0\n  \
        sq := std.shapes.CenteredRectangle(m0, w: 20mm, h: 20mm)\n}}\n\
        block := solid(std.solids.Prism(face(sq.loop), from: -30mm, to: 0mm))\n\
        swung := solid({{ p | some turned: p in pyramid at(under: axle) turned }})\n\
        same := solid({{ p | some turned: p in block at(under: axle) turned }})\n"));
    let field = |name: &str| gcs_core::solid::MaterialField::read(&e.sketch, index(&e, name), 1e-10)
        .unwrap_or_else(|m| panic!("{name}: {m}"));
    let (swung, same) = (field("swung"), field("same"));
    let (mut within, mut read) = (0, 0);
    for k in 0..12 * 12 * 5 {
        let at = [-19.0 + 7.3 * (k % 12) as f64, -58.0 + 9.7 * (k / 12 % 12) as f64,
                  -11.0 + 5.3 * (k / 144) as f64];
        let (a, b) = (swung.value(at), same.value(at));
        assert_eq!(a < 0.0, b < 0.0, "{at:?}: {a} and {b}");
        within += usize::from(a < 0.0);
        read += 1;
    }
    assert!(within > 40 && within < read / 2, "{within} of {read} within");
}

/// Whether `[x, y, z]` stands within the twisted duct's square, 20 across and up the guide from the
/// origin to `y = 40`, its sides level there and turned `turn` in all.
fn in_twist(turn: f64, [x, y, z]: [f64; 3]) -> bool {
    let (sin, cos) = (turn * y / 40.0).sin_cos();
    (0.0..=40.0).contains(&y) && (z * sin - x * cos).abs() <= 10.0 && (x * sin + z * cos).abs() <= 10.0
}

/// **A loft with twisted walls has its material too** (#243): the distance to the nearest point of
/// its walls, which is no closed form, is proved over them (`cad_kernel::Distances`). A quarter turn
/// and three turns and a half are inside where their turned square is, a point on the axis stands
/// its 10 mm from the walls and one past an end stands off the end; and over a box the field holds
/// every value read in it.
#[test]
fn a_twisted_lofts_material_is_the_distance_from_its_walls() {
    let e = family(TWISTED);
    for (name, turn) in [("duct", PI / 2.0), ("auger", 7.0 * PI)] {
        let field = gcs_core::solid::MaterialField::read(&e.sketch, index(&e, name), 1e-10)
            .unwrap_or_else(|m| panic!("{name}: {m}"));
        let mut within = 0;
        for k in 0..400 {
            let [a, b, c] = [0.8191725134, 0.6710436067, 0.5497004779].map(|g: f64| (0.5 + g * k as f64).fract());
            let at = [32.0 * a - 16.0, 46.0 * c - 3.0, 32.0 * b - 16.0];
            let v = field.value(at);
            assert_eq!(v < 0.0, in_twist(turn, at), "{name} at {at:?}: {v}");
            within += usize::from(v < 0.0);
        }
        assert!(within > 100, "{name}: {within} within");
        // (a wall's middle line lies 10 from the axis at every height, and no nearer point is on it)
        for (at, want) in [([0.0, 20.0, 0.0], -10.0), ([0.0, 3.0, 0.0], -3.0), ([1.0, 44.0, -2.0], 4.0)] {
            assert!((field.value(at) - want).abs() < 1e-6, "{name} at {at:?}: {}", field.value(at));
        }
    }
}

/// **And is a tool a motion carries**: the twisted duct swung 40° about an axis beside it is where
/// some turn of it is, read off its square's own closed form turn by turn.
#[test]
fn a_twisted_loft_carried_by_a_turn_sweeps_where_it_goes() {
    let e = family(&format!("{TWISTED}\
        use std.solids\nparam turned: Angle over (0deg, 40deg)\n\
        in std.front {{\n  sc := point hint((60mm, 0mm))\n  fix((60mm, 0mm)) sc\n  \
        scc := point hint((60mm, 5mm))\n  fix((60mm, 5mm)) scc\n  axle := line(sc, scc)\n}}\n\
        swung := solid({{ p | some turned: p in duct at(under: axle) turned }})\n"));
    let field = gcs_core::solid::MaterialField::read(&e.sketch, index(&e, "swung"), 1e-10)
        .unwrap_or_else(|m| panic!("{m}"));
    // (the axle stands up at `x = 60, y = 0`: `at` turned back about it, a point outside by less than
    // the turns are apart left unjudged)
    let back = |[x, y, z]: [f64; 3], turn: f64| {
        let (sin, cos) = turn.sin_cos();
        let (dx, dy) = (x - 60.0, y);
        [60.0 + dx * cos + dy * sin, dy * cos - dx * sin, z]
    };
    const TURNS: usize = 800;
    let (mut within, mut read) = (0, 0);
    for k in 0..200 {
        let [a, b, c] = [0.8191725134, 0.6710436067, 0.5497004779].map(|g: f64| (0.5 + g * k as f64).fract());
        let at = [80.0 * a - 20.0, 90.0 * b - 45.0, 32.0 * c - 16.0];
        let v = field.value(at);
        if v.abs() < 0.1 {
            continue;
        }
        let some = (0..=TURNS).any(|i| in_twist(PI / 2.0, back(at, (40f64).to_radians() * i as f64 / TURNS as f64)));
        assert_eq!(v < 0.0, some, "{at:?}: {v}");
        within += usize::from(v < 0.0);
        read += 1;
    }
    assert!(within > 40 && read > 150, "{within} of {read} within");
}

/// **Every loft drawn has its material**: each solid of `docs/lofts/l0` — a square run into a circle, a
/// bottle, a spring, a thread, a blade — is read as a field, and which side of it a point stands is what
/// a ray through its exact boundary says.
#[test]
fn every_loft_drawn_is_read_as_a_field() {
    use gcs_core::brep::{Located, Place};
    let mut read = 0;
    let mut files: Vec<_> = std::fs::read_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/../../docs/lofts/l0")).unwrap()
        .map(|f| f.unwrap().path()).filter(|f| f.extension().is_some_and(|x| x == "sv")).collect();
    files.sort();
    for f in files {
        let e = family(&std::fs::read_to_string(&f).unwrap());
        for i in 0..e.sketch.solids.len() {
            let name = format!("{} of {}", e.sketch.solid_name(i), f.display());
            let field = gcs_core::solid::MaterialField::read(&e.sketch, i, 1e-10).unwrap_or_else(|m| panic!("{name}: {m}"));
            let x = e.sketch.exact_solid(i).unwrap_or_else(|m| panic!("{name}: {m}"));
            let at = Located::new(&x.brep, 1e-7);
            let (lo, hi) = x.brep.bounds();
            let mut within = 0;
            for k in 0..120 {
                let g = [0.8191725134, 0.6710436067, 0.5497004779].map(|g: f64| (0.5 + g * k as f64).fract());
                let p: [f64; 3] = std::array::from_fn(|j| lo[j] + (hi[j] - lo[j]) * (1.1 * g[j] - 0.05));
                let v = field.value(p);
                let side = at.solid_place(p);
                assert!(v.abs() < 1e-6 || side == Place::On || (v < 0.0) == (side == Place::In), "{name} at {p:?}: {v}, {side:?}");
                within += usize::from(v < 0.0);
            }
            assert!(within > 0, "{name}: no point within");
            read += 1;
        }
    }
    assert!(read >= 11, "{read} read");
}
