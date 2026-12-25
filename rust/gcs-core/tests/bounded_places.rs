//! **A contact's place bounded** (#109): `p coincident(t in (a, b)) k` over an arc, a spline and a
//! curve as over a line (#645), and one-sided, `t >= 0`.  The bound chooses the root the contact
//! takes, and a contact with none within it is said, never dropped.

use gcs_core::constraints::CKind;
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::program::{to_program, Elaborated};
use gcs_core::solve::{solve, SolveOpts};
use gcs_core::system::System;

use crate::common::{build, refused};

fn at(e: &Elaborated, name: &str) -> [f64; 2] {
    let (x, y) = e.sketch.point_xy(e.map.ent_named(name).unwrap().i());
    [x, y]
}

fn solved(text: &str) -> Elaborated {
    let mut e = build(text);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}\n{text}", r.message);
    e
}

/// The bound broken, and named by the diagnosis.
fn broken(text: &str) {
    let mut e = build(text);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(!r.success, "no root meets the bound\n{text}");
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert_eq!(d.bounds_violated.len(), 1, "{}\n{text}", r.message);
}

/// A quarter arc of radius 10 from (10, 0) round to (0, 10), `q` seeded at `seed`.
fn arc(view: &str, seed: &str, rest: &str) -> String {
    format!("unit mm
use std
in {view} {{
  o := point
  a := point hint((10, 0))
  b := point hint((0, 10))
  q := point hint({seed})
  k := arc(o, a, b)
}}
fix((0mm, 0mm)) o
fix((10mm, 0mm)) a
fix((0mm, 10mm)) b
{rest}")
}

/// A point put on the circle at `u = 6` stands at `v = 8` or `v = -8`: on the arc, whichever its
/// seed is nearer, in every view.
#[test]
fn a_point_over_an_arcs_interval_is_on_the_arc() {
    for view in ["std.top", "std.front", "std.side"] {
        for seed in ["(6, 7)", "(6, -7)", "(1, -9)"] {
            let e = solved(&arc(view, seed, "q coincident(t in (0, 1)) k
o distance(6mm, along: u) q
"));
            let q = at(&e, "q");
            assert!((q[0] - 6.0).abs() < 1e-9 && (q[1] - 8.0).abs() < 1e-9, "{view} {seed}: {q:?}");
        }
    }
    broken(&arc("std.front", "(-6, 7)", "q coincident(t in (0, 1)) k\no distance(-6mm, along: u) q\n"));
    // (6, 8) stands 0.59 of the way round
    broken(&arc("std.front", "(6, 7)", "q coincident(t in (0, 0.5)) k\no distance(6mm, along: u) q\n"));
}

/// The arc's ends are its own, and `t` runs from the start as `coincident(t == …)` reads it.
#[test]
fn an_arcs_interval_holds_its_ends_and_runs_from_its_start() {
    let text = |t: &str| arc("std.front", "(9, 1)", &format!("q coincident({t}) k\nq coincident a\n"));
    solved(&text("t in (0, 1)"));
    solved(&text("t <= 0"));
    broken(&text("t >= 0.5"));
}

/// A set of a bounded place is a set as any other, and a tangency's contact keeps to it.
#[test]
fn a_bounded_place_makes_a_set() {
    let set = "S := { p | p coincident(t in (0, 1)) k }\n";
    let e = solved(&arc("std.front", "(6, -7)", &format!("{set}q in S\no distance(6mm, along: u) q\n")));
    assert!((at(&e, "q")[1] - 8.0).abs() < 1e-9);
    // of the two tangents from (20, 0) the one touching the quarter leans by -tan 30°
    let line = |set: &str| format!("unit mm
use std
in std.front {{
  o := point
  a := point hint((10, 0))
  b := point hint((0, 10))
  k := arc(o, a, b)
  r := point hint((20, 0))
  s := point hint((8, -7))
  l := line(r, s)
}}
fix((0mm, 0mm)) o
fix((10mm, 0mm)) a
fix((0mm, 10mm)) b
fix((20mm, 0mm)) r
r distance(12mm) s
{set}l tangent S
");
    let e = solved(&line(set));
    let (r, s) = (at(&e, "r"), at(&e, "s"));
    let slope = (s[1] - r[1]) / (s[0] - r[0]);
    assert!((slope + 1.0 / 3f64.sqrt()).abs() < 1e-7, "{slope}");
}

/// An S-shaped spline a line crosses three times, near its two ends and at its middle.
fn spline(seed: &str, rest: &str) -> String {
    format!("unit mm
use std
in std.front {{
  c0 := point
  c1 := point hint((10, 60))
  c2 := point hint((30, -60))
  c3 := point hint((40, 0))
  h1 := point hint((-5, 5))
  h2 := point hint((45, -5))
  q := point hint({seed})
}}
fix((0mm, 0mm)) c0
fix((10mm, 60mm)) c1
fix((30mm, -60mm)) c2
fix((40mm, 0mm)) c3
fix((-5mm, 5mm)) h1
fix((45mm, -5mm)) h2
k := spline(c0, c1, c2, c3)
q coincident line(h1, h2)
{rest}")
}

/// The interval chooses which of the crossings the contact takes, whatever the seed is by.
#[test]
fn a_splines_interval_chooses_the_crossing() {
    for seed in ["(1, 4)", "(20, 0)", "(39, -4)"] {
        let x = |bound: &str| at(&solved(&spline(seed, &format!("q coincident({bound}) k\n"))), "q")[0];
        assert!((x("t in (0.3, 0.7)") - 20.0).abs() < 1e-8, "{seed}");
        assert!(x("t in (0, 0.2)") < 10.0, "{seed}");
        assert!(x("t in (0.8, 1)") > 30.0, "{seed}");
        assert!(x("t >= 0.8") > 30.0, "{seed}");
        assert!(x("t <= 0.2") < 10.0, "{seed}");
    }
    broken(&spline("(20, 0)", "q coincident(t in (0.2, 0.3)) k\n"));
}

/// Where a curve crosses itself a point is held on it twice, and each interval is its own
/// contact's.
#[test]
fn a_crossing_of_a_curve_with_itself_is_two_places() {
    let text = |hi: &str| format!("unit mm
use std
in std.front {{
  c0 := point
  c1 := point hint((60, 40))
  c2 := point hint((-20, 40))
  c3 := point hint((40, 0))
  q := point hint((20, 18))
}}
fix((0mm, 0mm)) c0
fix((60mm, 40mm)) c1
fix((-20mm, 40mm)) c2
fix((40mm, 0mm)) c3
k := spline(c0, c1, c2, c3)
q coincident(t in (0, 0.45)) k
q coincident(t in ({hi})) k
");
    let e = solved(&text("0.55, 1"));
    let places: Vec<f64> = e.sketch.constraints.iter().filter(|c| c.kind == CKind::CurvePlace)
        .map(|c| c.reading(&e.sketch).unwrap()).collect();
    assert_eq!(places.len(), 2);
    assert!((places[0] + places[1] - 1.0).abs() < 1e-7 && places[0] < 0.45, "{places:?}");
    assert!((at(&e, "q")[0] - 20.0).abs() < 1e-7);
}

/// A curve's place is in its own parameter, an angle in degrees as a pin of it is.
#[test]
fn a_curves_interval_is_in_its_own_parameter() {
    let text = |t: &str| format!("unit mm
use std
component Wave(c: point, u: Angle) {{
  p := point(x: c.x + u / 9deg * 1mm, y: c.y + 10mm * sin(u))
}}
in std.front {{
  o := point
  h1 := point hint((-1, 5))
  h2 := point hint((30, 5))
  q := point hint((3, 5))
}}
fix((0mm, 0mm)) o
fix((-1mm, 5mm)) h1
fix((30mm, 5mm)) h2
k := trace(Wave(o).p over u in (0deg, 180deg))
q coincident line(h1, h2)
q coincident({t}) k
");
    // sin u = 1/2 at 30° and at 150°
    assert!((at(&solved(&text("t in (0deg, 90deg)")), "q")[0] - 30.0 / 9.0).abs() < 1e-7);
    assert!((at(&solved(&text("t in (90deg, 180deg)")), "q")[0] - 150.0 / 9.0).abs() < 1e-7);
}

/// A ray is a line from one place on, and `t >= 0` is held: it was read as nothing.
#[test]
fn a_ray_is_a_line_from_a_place_on() {
    let ray = |rest: &str| arc("std.front", "(-9, 3)", &format!("l := line(o, a)\n{rest}"));
    let e = solved(&ray("q coincident(t >= 0) l\nq distance(6mm) o\n"));
    assert!((at(&e, "q")[0] - 6.0).abs() < 1e-9);
    broken(&ray("q coincident(t >= 0) l\no distance(-6mm, along: u) q\n"));
}

/// What bounds no place is refused: a circle, which has no ends, and a number `coincident` has no
/// slot for.
#[test]
fn an_interval_of_no_place_is_refused() {
    let on = |rest: &str| arc("std.front", "(6, 7)", rest);
    refused(&on("c := circle(center: o)\nq coincident(t in (0, 1)) c\n"), "E040", "no start or end", "t");
    refused(&on("q coincident(s in (0, 1)) k\n"), "E040", "no contact's `t`", "s");
    refused(&on("q coincident(5) k\n"), "E040", "states no number", "5");
}

/// The statement lifted from the sketch is written whole, and reads back as the same drawing.
#[test]
fn a_bounded_place_is_lifted_as_it_is_written() {
    for rest in ["q coincident(t in (0, 1)) k\n", "q coincident(t >= 0.25) k\n"] {
        let e = solved(&arc("std.front", "(6, 7)", &format!("{rest}o distance(6mm, along: u) q\n")));
        let text = to_program(&e.sketch).text().to_string();
        let back = build(&text);
        let kinds = |e: &Elaborated| {
            let mut k: Vec<_> = e.sketch.constraints.iter().filter(|c| c.kind.operator()
                .is_some_and(|(w, _)| w == "coincident")).map(|c| c.kind.name()).collect();
            k.sort();
            k
        };
        assert_eq!(kinds(&back), kinds(&e), "{text}");
    }
}

/// An arc said to turn clockwise runs from the start written, and so does its interval.
#[test]
fn a_clockwise_arcs_interval_runs_from_the_start_written() {
    let text = |t: &str, v: f64| format!("unit mm
use std
in std.front {{
  o := point
  a := point hint((0, 10))
  b := point hint((10, 0))
  q := point hint((7, 7))
  k := arc(center: o, start: a, end: b, sense: cw)
}}
fix((0mm, 0mm)) o
fix((0mm, 10mm)) a
fix((10mm, 0mm)) b
q coincident({t}) k
o distance({v}mm, along: v) q
");
    // from (0, 10) down to (10, 0): (6, 8) is 0.41 of the way
    solved(&text("t in (0.4, 0.45)", 8.0));
    broken(&text("t in (0.55, 0.6)", 8.0));
    solved(&text("t in (0.55, 0.6)", 6.0));
}

/// A spline through space crossing `std.front`'s plane at its ends and its middle, `q` in the
/// plane `decl` puts it in.
fn space_spline(decl: &str, rest: &str) -> String {
    format!("unit mm
use std
a := point
b := point hint((10, 60, 10))
c := point hint((30, -60, 20))
d := point hint((40, 0, 30))
fix((0, 0, 0)) a
fix((10, 60, 10)) b
fix((30, -60, 20)) c
fix((40, 0, 30)) d
k := spline(a, b, c, d)
{decl}
{rest}")
}

/// A curve traced in space has places as a plane one has, and the interval chooses the crossing
/// whatever the seed is by: of a point in space, and of one drawn in a view.
#[test]
fn an_interval_of_a_curve_in_space_chooses_the_crossing() {
    let place = |e: &Elaborated| {
        let w = e.sketch.world_point(e.map.ent_named("q").unwrap().i());
        assert!(w[1].abs() < 1e-7, "{w:?}");
        w[0]
    };
    for seed in ["1", "20", "39"] {
        let free = format!("P := plane(u: std.x, v: std.z)\nq := point hint(({seed}, 1, 15))\nq coincident P");
        let drawn = format!("in std.front {{\n  q := point hint(({seed}, 15))\n}}");
        for decl in [&free, &drawn] {
            let x = |bound: &str| place(&solved(&space_spline(decl, &format!("q coincident({bound}) k\n"))));
            assert!((x("t in (0.3, 0.7)") - 20.0).abs() < 1e-7, "{decl}");
            assert!(x("t in (0, 0.2)").abs() < 1e-7, "{decl}");
            assert!((x("t in (0.8, 1)") - 40.0).abs() < 1e-7, "{decl}");
            assert!((x("t >= 0.8") - 40.0).abs() < 1e-7, "{decl}");
            assert!(x("t <= 0.2").abs() < 1e-7, "{decl}");
        }
        broken(&space_spline(&free, "q coincident(t in (0.1, 0.2)) k\n"));
    }
}

/// A stretch of a curve in space is a set as any other.
#[test]
fn an_interval_of_a_curve_in_space_makes_a_set() {
    let decl = "P := plane(u: std.x, v: std.z)\nq := point hint((1, 1, 1))\nq coincident P";
    let e = solved(&space_spline(decl, "S := { p | p coincident(t in (0.3, 0.7)) k }\nq in S\n"));
    let w = e.sketch.world_point(e.map.ent_named("q").unwrap().i());
    assert!((w[0] - 20.0).abs() < 1e-7, "{w:?}");
}

/// A traced curve's place is its formal, an angle in degrees; a surface's place is two numbers,
/// and an interval of it is refused by name.
#[test]
fn a_traced_bodys_interval_is_along_a_curve() {
    let text = |over: &str, body: &str, t: &str| format!("unit mm
use std
component Coil(o: point, x: line, y: line, z: line, u: Angle, s: Length) {{
  p := point hint((9mm * cos(u) + s, 9mm * sin(u), u / 36deg * 1mm))
  o distance(9mm * cos(u) + s, along: x) p
  o distance(9mm * sin(u), along: y) p
  o distance(u / 36deg * 1mm, along: z) p
}}
o := point
ex := point hint((1, 0, 0))
ey := point hint((0, 1, 0))
ez := point hint((0, 0, 1))
fix((0, 0, 0)) o
fix((1, 0, 0)) ex
fix((0, 1, 0)) ey
fix((0, 0, 1)) ez
xl := line(o, ex)
yl := line(o, ey)
zl := line(o, ez)
k := trace(Coil(o, xl, yl, zl{body}).p over {over})
q := point hint((9, 1, 1))
P := plane(u: std.x, v: std.z)
q coincident P
q coincident({t}) k
");
    let turn = |t: &str| {
        let e = solved(&text("u in (0deg, 720deg)", ", s: 0mm", t));
        e.sketch.world_point(e.map.ent_named("q").unwrap().i())[2]
    };
    // y = 0 at every half turn, 5 mm apart
    assert!((turn("t in (300deg, 400deg)") - 10.0).abs() < 1e-7);
    assert!((turn("t in (500deg, 600deg)") - 15.0).abs() < 1e-7);
    refused(&text("(u in (0deg, 720deg), s in (0mm, 5mm))", "", "t in (0deg, 90deg)"), "E040",
            "is a surface", "q coincident(t in (0deg, 90deg)) k");
}

/// A cylinder of radius 5 carried round an axis 30 from its own: its envelope is the cylinders of
/// 25 and 35 about that axis, and the point `p` stands at y = 10 on one of them, met at the roll
/// that is its bearing.
fn annulus(seed: &str, rest: &str) -> String {
    format!("unit mm
use std
use std.sets
use std.motion (spins, turns)
o := point hint((0, 0, 0))
z := point hint((0, 0, 10))
fix((0, 0, 0)) o
fix((0, 0, 10)) z
ax := line(o, z)
c1 := point hint((30, 0, -5))
c2 := point hint((30, 0, 5))
fix((30, 0, -5)) c1
fix((30, 0, 5)) c2
cax := line(c1, c2)
cyl := std.sets.Cylinder(cax, r: 5mm)
turn := frame
turn turns(1) ax
flank := envelope(boundary(cyl) over t in (-30deg, 30deg), under: turn)
in std.top {{
  p := point hint(({seed}))
}}
fix(y == 10) p
{rest}
")
}

/// **An interval of an envelope's own roll**: `t` in degrees, a pin of it and a bound of it alike,
/// and past the interval the envelope is read over, which bounds no contact.
#[test]
fn an_interval_of_an_envelopes_roll_chooses_where_it_is_met() {
    let x = |seed: &str, how: &str| {
        let e = solved(&annulus(seed, &format!("p coincident({how}) flank\n")));
        at(&e, "p")[0]
    };
    let inner = (25f64 * 25.0 - 100.0).sqrt();
    let outer = (35f64 * 35.0 - 100.0).sqrt();
    for (seed, near) in [("34, 9", outer), ("20, 9", inner)] {
        assert!((x(seed, "t in (-30deg, 30deg)") - near).abs() < 1e-7, "{seed}");
        for behind in ["t in (90deg, 180deg)", "t >= 90deg"] {
            let got = x(seed, behind);
            assert!(got < 0.0 && [inner, outer].iter().any(|r| (got + r).abs() < 1e-7), "{seed}: {got}");
        }
        broken(&annulus(seed, "p coincident(t in (100deg, 120deg)) flank\n"));
    }
    assert!(x("-30, 9", "t in (-30deg, 30deg)") > 0.0);
    // and pinned: at a roll of 20 degrees, a turn of 20 degrees round
    let free = annulus("34, 9", "p coincident(t == 20deg) flank\n").replace("fix(y == 10) p\n", "");
    let p = at(&solved(&free), "p");
    assert!((p[1].atan2(p[0]).to_degrees() - 20.0).abs() < 1e-7, "{p:?}");
}

/// A prism's side generating is a curve of its view held to from any other, its place bounded as
/// a curve's is.
#[test]
fn an_interval_of_a_prisms_generated_side_bounds_its_roll() {
    let text = |how: &str| format!("unit mm
use std
use std.solids
use std.motion (slides, spins)
in std.front {{
  o := point
  s0 := point hint((20, 0))
  s1 := point hint((20, 10))
  slide := line(s0, s1)
  t0 := point hint((18, -0.84))
  t1 := point hint((18, 0.84))
  t2 := point hint((24, 3.03))
  t3 := point hint((24, -3.03))
  rack_flank := line(t1, t2)
}}
fix((0, 0)) o
fix((20, 0)) s0
fix((20, 10)) s1
fix((18, -0.842856)) t0
fix((18, 0.842856)) t1
fix((24, 3.026666)) t2
fix((24, -3.026666)) t3
tooth := face(t0, t1, rack_flank, t3, -> close)
rack_tooth := solid(std.solids.Prism(tooth, from: -8mm, to: 2mm))
turn := frame
turn spins(1) o
rack := frame
rack slides(2 * pi * 20mm) slide
side := surface(rack_tooth, edge: rack_flank)
flank := envelope(side over t in (-30deg, 30deg), under: rack, seen_from: turn)
p := point hint((20, 3, 2))
fix(z == 1.9, y == 3) p
p coincident{how} flank
");
    let x = |how: &str| at(&solved(&text(how)), "p")[0];
    assert!((x("") - x("(t in (-30deg, -3deg))")).abs() < 1e-9);
    broken(&text("(t in (5deg, 30deg))"));
}

/// A gear flank in mesh with a mismatched pinion's, `Q` a point near where they meet, and `rest`.
pub fn meshed(rest: &str) -> String {
    format!("{}\
generator := line(M, apex)
apex2 := point hint((44, -87, -44))
apex2 coincident(t == 1.25) generator
top2 := point hint((44, -77, -44))
spine2 := line(apex2, top2)
spine2 parallel spine
apex2 distance(10mm) top2
cutter := std.sets.Cone(spine2, half: 15deg)
cutting_turn := frame
cutting_turn turns(-0.5 * 0.995) gear_ax
pinion_flank := envelope(boundary(cutter) over t in (-40deg, 40deg), under: cutting_turn, seen_from: pinion_turn)
contact := meshing(pinion_flank, boundary(flank) over t in (-20deg, 20deg), under: gear_turn, seen_from: pinion_turn)
Q := point hint((1, 47, 1))
{rest}", crate::meshing::MESH)
}

/// **An interval of a meshing's phase**: the contact is walked along its path to where the interval
/// says, and is there the contact a pin of that phase finds.
#[test]
fn an_interval_of_a_meshings_phase_says_where_on_the_path_of_contact() {
    let text = |how: &str| meshed(&format!("Q coincident({how}) contact\n"));
    let q = |how: &str| crate::meshing::at(&solved(&text(how)), "Q");
    for (within, at) in [("t in (-1deg, 1deg)", "t == 0deg"), ("t in (5deg, 9deg)", "t == 7deg"),
                         ("t in (-9deg, -5deg)", "t == -7deg")] {
        let (a, b) = (q(within), q(at));
        assert!((0..3).all(|i| (a[i] - b[i]).abs() < 1e-6), "{within}: {a:?} {b:?}");
    }
}

/// **A start that came to no root is not tried again** (#109): a bound no root beside an envelope
/// meets is refused once each start of the search has been tried, and not once for every place the
/// steering stands the point.  Two in three of the starts here were repeats, to the bit.
#[test]
fn a_bound_no_contact_meets_is_refused_without_trying_a_start_twice() {
    let mut e = build("unit mm
use std
use std.sets
use std.motion (spins, turns)
o := point
z := point hint((0, 0, 10))
fix((0, 0, 0)) o
fix((0, 0, 10)) z
ax := line(o, z)
q := point hint((10, 0, 0))
fix((10, 0, 0)) q
a := point hint((0, 30, 0))
b := point hint((10, 30, 0))
fix((0, 30, 0)) a
fix((10, 30, 0)) b
gear_ax := line(a, b)
cone := std.sets.ConeThrough(ax, q, lean: 20deg)
spin := frame
spin turns(1) ax
gear_turn := frame
gear_turn turns(-0.5) gear_ax
flank := envelope(boundary(cone) over t in (-30deg, 30deg), under: spin, seen_from: gear_turn)
in std.top { p := point hint((9, 3)) }
fix(x == 9) p
p coincident flank
o distance(<= 3mm) p
");
    let mut sys = System::new(&e.sketch);
    let r = sys.solve(&mut e.sketch, SolveOpts::default());
    assert_eq!(r.status, gcs_core::solve::BOUND_BROKEN);
    assert!(sys.searched > 0 && sys.searched <= 100, "{} starts", sys.searched);
}
