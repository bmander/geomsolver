//! **A claim between two solids, proved** (spec §9.8 [0.349], #61): what it is certified to is no less
//! than what was measured is out, whatever the solids are made of; it is said where every part of it
//! is proved, and what is not is named; and no verdict changes for it.

use crate::common::lenient::solved;
use gcs_core::diagnose::{diagnose, Diagnosis, DiagnoseOptions, SolidOutcome};
use gcs_core::report::{certified_solids_text, diagnosis_json, solid_claim_text};

const HEAD: &str = "unit mm\nuse std\nuse std.place (horizontal, vertical)\nuse std.solids (cut, union)\n";

fn certified(src: &str) -> Diagnosis {
    let mut sk = solved(&format!("{HEAD}{src}")).sketch;
    diagnose(&mut sk, DiagnoseOptions { certify: true, ..DiagnoseOptions::default() })
}

/// Every claim of `src` holds and is certified, each to a bound its true distance is within, of
/// `true_`, and under `most`.
fn proved(src: &str, true_: &[f64], most: f64) {
    let d = certified(src);
    assert_eq!(d.solid_claims.len(), true_.len());
    for (v, d) in d.solid_claims.iter().zip(true_) {
        let text = solid_claim_text(v);
        assert_eq!(v.outcome(), SolidOutcome::Holds, "{text}");
        let by = v.certified().expect("asked").unwrap_or_else(|why| panic!("{text}: {why}"));
        assert!(v.measured().unwrap() - by <= *d, "{by} under what is measured of {d}: {text}");
        assert!((0.0..most).contains(&by), "{by}: {text}");
    }
}

/// What keeps the one claim of `src`, which holds, from being certified.
fn why(src: &str) -> String {
    let d = certified(src);
    let v = &d.solid_claims[0];
    assert_eq!(v.outcome(), SolidOutcome::Holds, "{}", solid_claim_text(v));
    v.certified().expect("asked").expect_err("nothing proves it").to_string()
}

/// Circles about points the drawing places by its dimensions, extruded: a rod, a bored sleeve about
/// it and a pin beside them.
const PINS: &str = "in std.top {
o := point
p := point hint((30, 1))
fix((0, 0)) o
p distance(30) o
l := line(o, p)
horizontal l
a := radius(8) circle(center: o)
b := radius(10) circle(center: o)
c := radius(20) circle(center: o)
d := radius(4) circle(center: p)
}
rod := solid(std.solids.Prism(face(a), from: 0mm, to: 30mm))
sleeve := solid(std.solids.Prism(face(c), from: 0mm, to: 20mm))
bore := solid(std.solids.Prism(face(b), from: -1mm, to: 21mm))
bore cut sleeve
pin := solid(std.solids.Prism(face(d), from: 0mm, to: 20mm))
";

#[test]
fn extruded_circles_are_certified() {
    proved(&format!("{PINS}claim rod clear(1mm) sleeve\nclaim pin clear(2mm) rod\n\
        claim pin clear(5.9mm) sleeve\n"), &[2.0, 18.0, 6.0], 0.02);
}

/// A plate whose outline runs tangent from its lines into its corner's arc, bored through where it
/// is flat, and a pin through the bore.
const PLATE: &str = "in std.top {
p0 := point
p1 := point hint((40, 0))
p2 := point hint((40, 22))
p3 := point hint((32, 30))
p4 := point hint((0, 30))
m := point hint((32, 22))
q := point
bottom := line(p0, p1)
side := line(p1, p2)
corner := arc(center: m, start: p2, end: p3)
top := line(p3, p4)
left := line(p4, p0)
s := face(bottom, side, corner, top, left)
fix((0, 0)) p0
horizontal bottom
vertical side
horizontal top
vertical left
p0 distance(40) p1
p0 distance(30) p4
radius(8) corner
side tangent(at: p2) corner
top tangent(at: p3) corner
fix((12, 12)) q
hole := radius(5) circle(center: q)
inner := radius(3) circle(center: q)
}
plate := solid(std.solids.Prism(s, from: 0mm, to: 6mm))
bore := solid(std.solids.Prism(face(hole), from: -1mm, to: 7mm))
bore cut plate
pin := solid(std.solids.Prism(face(inner), from: -10mm, to: 10mm))
claim pin clear(1mm) plate
";

/// At the outline's own corners the sides touch, and the proof goes by the points there.
#[test]
fn a_profile_that_runs_tangent_into_an_arc_is_certified() {
    proved(PLATE, &[2.0], 0.02);
}

/// A tangency with its place left to be found is a double root, which no box of the equations
/// closes about: the claim says what is not proved.
#[test]
fn a_pose_that_is_not_proved_is_named() {
    let why = why(&PLATE.replace("tangent(at: p2)", "tangent").replace("tangent(at: p3)", "tangent"));
    assert!(why.contains("`plate`") && why.contains("depend on one another"), "{why}");
}

/// Turned about an axis, one within another: cylinders, and the flats across their ends.
const TURNED: &str = "in std.front {
o := point
z := point
fix((0, 0)) o
fix((0, 10)) z
spine := line(o, z)
a0 := point
a1 := point hint((8, 2))
a2 := point hint((9, 6))
a3 := point hint((3, 6))
l0 := line(a0, a1)
l1 := line(a1, a2)
l2 := line(a2, a3)
l3 := line(a3, a0)
rim := face(l0, l1, l2, l3)
fix((3, 2)) a0
horizontal l0
horizontal l2
vertical l3
a0 distance(5) a1
a3 distance(4) a0
a3 distance(6) a2
b0 := point
b1 := point hint((13, 0))
b2 := point hint((13, 9))
b3 := point hint((1, 9))
m0 := line(b0, b1)
m1 := line(b1, b2)
m2 := line(b2, b3)
m3 := line(b3, b0)
box := face(m0, m1, m2, m3)
fix((1, 0)) b0
horizontal m0
horizontal m2
vertical m1
vertical m3
b0 distance(12) b1
b1 distance(9) b2
}
ring := solid(std.solids.Revolution(rim, about: spine))
tub := solid(std.solids.Revolution(box, about: spine))
claim ring fits(1mm) tub
claim every q in ring: q in tub
";

#[test]
fn a_turned_solid_within_another_is_certified() {
    proved(TURNED, &[2.0, 2.0], 0.02);
}

/// A round block bored down and across, a pin down the one bore: two cylinders cross in a curve
/// neither is drawn by, and a wedge is cut from the rim, whose flats meet the round and its end in
/// corners of three sheets.
const CROSSED: &str = "in std.top {
o := point
k := point hint((21, 1))
fix((0, 0)) o
kl := line(o, k)
horizontal kl
o distance(16) k
g := point hint((30, 10))
h := point hint((30, -10))
kg := line(k, g)
gh := line(g, h)
hk := line(h, k)
vertical gh
k distance(18) g
k distance(18) h
g distance(20) h
outer := radius(20) circle(center: o)
down := radius(6) circle(center: o)
inner := radius(4) circle(center: o)
}
in std.front {
c := point hint((1, 9))
z := point
fix((0, 0)) z
zc := line(z, c)
vertical zc
z distance(10) c
cross := radius(3) circle(center: c)
}
block := solid(std.solids.Prism(face(outer), from: 0mm, to: 20mm))
bore := solid(std.solids.Prism(face(down), from: -1mm, to: 21mm))
across := solid(std.solids.Prism(face(cross), from: -30mm, to: 30mm))
wedge := solid(std.solids.Prism(face(kg, gh, hk), from: 5mm, to: 30mm))
bore cut block
across cut block
wedge cut block
pin := solid(std.solids.Prism(face(inner), from: -5mm, to: 25mm))
claim pin clear(1mm) block
";

#[test]
fn a_solid_cut_across_itself_is_certified() {
    proved(CROSSED, &[2.0], 0.05);
}

/// **What the solve leaves is in the bound**: two blocks whose faces are flat, one of them moved off
/// where its dimension puts it by less than the solve's tolerance, are certified to no less than that
/// and to little more.
#[test]
fn a_proof_is_no_closer_than_the_pose_is() {
    let block = |n: &str, x: &str| format!("{n}0 := point{x}\n{n}1 := point hint((50, 0))\n\
        {n}2 := point hint((50, 9))\n{n}3 := point hint((40, 9))\n{n}a := line({n}0, {n}1)\n\
        {n}b := line({n}1, {n}2)\n{n}c := line({n}2, {n}3)\n{n}d := line({n}3, {n}0)\n\
        horizontal {n}a\nhorizontal {n}c\nvertical {n}b\nvertical {n}d\n\
        {n}0 distance(10) {n}1\n{n}1 distance(10) {n}2\n");
    let src = format!("{HEAD}in std.top {{\n{}{}fix((0, 0)) a0\nl := line(a0, b0)\nhorizontal l\n\
        a0 distance(40) b0\n}}\na := solid(std.solids.Prism(face(aa, ab, ac, ad), from: 0mm, to: 5mm))\n\
        b := solid(std.solids.Prism(face(ba, bb, bc, bd), from: 0mm, to: 5mm))\n\
        claim a clear(20mm) b\n",
        block("a", "").replace("(50,", "(10,").replace("(40,", "(0,"), block("b", " hint((40, 1))"));
    let mut sk = solved(&src).sketch;
    let xs: Vec<usize> = sk.points.iter().map(|p| p.x as usize)
        .filter(|&x| (sk.params[x].value - 40.0).abs() < 1e-6).collect();
    assert_eq!(xs.len(), 2, "the near face's two corners");
    let mut read = |by: f64| {
        xs.iter().for_each(|&x| sk.params[x].value += by);
        let d = diagnose(&mut sk, DiagnoseOptions { certify: true, ..DiagnoseOptions::default() });
        d.solid_claims[0].certified().unwrap().unwrap_or_else(|why| panic!("{why}"))
    };
    let at = read(0.0);
    assert!(at < 1e-10, "{at:e}");
    let off = read(1e-8);
    assert!((1e-8..1e-6).contains(&off), "{off:e}");
}

/// A gap at the figure asked holds, measured in closed form, and no proof tells it from one a
/// rounding less: the claim keeps its verdict and says so.
#[test]
fn a_gap_with_no_room_over_what_is_asked_is_not_certified() {
    let why = why(&format!("{PINS}claim rod clear(2mm) sleeve\n"));
    assert!(why.contains("left over what is asked"), "{why}");
}

/// What has no proof is named, by the solid and its face.
#[test]
fn what_is_not_proved_is_named() {
    let drafted = PINS.replace("Prism(face(d), from: 0mm, to: 20mm)",
                               "Drafted(face(d), from: 0mm, to: 20mm, draft: 2deg)");
    let why = why(&format!("{drafted}claim pin clear(2mm) rod\n"));
    assert!(why.contains("`pin`") && why.contains("drafted"), "{why}");
}

/// Only a claim that holds at the drawing's own pose is certified, and only where it is asked: the
/// rest of the report is the one there was.
#[test]
fn a_proof_changes_no_verdict() {
    let src = format!("{HEAD}{PINS}claim rod clear(1mm) sleeve\nclaim rod clear(3mm) sleeve\n");
    let mut sk = solved(&src).sketch;
    let plain = diagnose(&mut sk, DiagnoseOptions::default());
    assert!(plain.solid_claims.iter().all(|v| v.certified().is_none()));
    assert!(certified_solids_text(&plain.solid_claims).is_none());
    let with = diagnose(&mut sk, DiagnoseOptions { certify: true, ..DiagnoseOptions::default() });
    assert!(with.solid_claims[0].certified().unwrap().is_ok());
    assert!(with.solid_claims[1].certified().is_none(), "refuted");
    assert!(certified_solids_text(&with.solid_claims).is_some());
    let said = |d: &Diagnosis| d.solid_claims.iter().map(|v| (v.outcome(), v.measured())).collect::<Vec<_>>();
    assert_eq!(said(&plain), said(&with));
    assert!(solid_claim_text(&with.solid_claims[0]).contains("— holds, certified to 0.00"));
    assert!(diagnosis_json(&sk, &with).dump(None).contains("certifiedTo"));
}

/// Solids of sets: a rod, a flange a bore is taken from by `not in`, and a bar along a drawn line.
const SETS: &str = "use std.sets
in std.top {
p := point hint((30, 1))
q := point
fix((0, 0)) q
l := line(q, p)
horizontal l
q distance(30) p
c := point hint((30, 20))
rise := line(p, c)
vertical rise
p distance(20) c
}
rod := solid({ k | k in std.sets.Cylinder(std.z, r: 8mm)
    std.origin distance(in: (0mm, 30mm), along: std.z) k })
flange := solid({ k | k in std.sets.Cylinder(std.z, r: 20mm)
    k not in std.sets.Cylinder(std.z, r: 10mm)
    std.origin distance(in: (0mm, 20mm), along: std.z) k })
bar := solid({ k | k in std.sets.Cylinder(rise, r: 5mm)
    p distance(in: (0mm, 20mm), along: rise) k })
";

/// A set's planes and cylinders are the drawing's own, found by where the faces stand.
#[test]
fn solids_of_sets_are_certified() {
    proved(&format!("{SETS}claim rod clear(1mm) flange\nclaim bar clear(4mm) flange\n\
        claim bar clear(16mm) rod\n"), &[2.0, 5.0, 17.0], 0.02);
}

/// A copy turned about a line, one slid along it, and one of a solid of a set turned: each stands
/// where its source does, carried.
#[test]
fn placed_copies_are_certified() {
    let chord = 60.0 * (30f64).to_radians().sin();
    proved(&format!("{PINS}other := pin at(under: std.z) 60deg\nlifted := pin at(along: std.z) 25mm\n\
        claim other clear(5mm) sleeve\nclaim other clear(15mm) pin\nclaim lifted clear(4mm) pin\n"),
        &[6.0, chord - 8.0, 5.0], 0.02);
    proved(&format!("{SETS}flipped := bar at(under: std.y) 180deg\nclaim flipped clear(4mm) flange\n"),
        &[5.0], 0.02);
}

/// **A copy is no closer than the axis it is placed by**: the axis moved off where the drawing puts
/// it by less than the solve's tolerance, the turned copy is certified to no less than that.
#[test]
fn a_copy_is_no_closer_than_its_axis() {
    let src = format!("{HEAD}{PINS}in std.front {{\nu := point hint((60, 0))\nv := point hint((60, 9))\n\
        w := point\nfix((0, 0)) w\nwu := line(w, u)\nhorizontal wu\nw distance(60) u\nuv := line(u, v)\n\
        vertical uv\nu distance(9) v\n}}\nother := pin at(under: uv) 180deg\n\
        claim other clear(5mm) pin\n");
    let mut sk = solved(&src).sketch;
    let xs: Vec<usize> = sk.points.iter().map(|p| p.x as usize)
        .filter(|&x| (sk.params[x].value - 60.0).abs() < 1e-6).collect();
    assert_eq!(xs.len(), 2, "the axis's two points");
    let mut read = |by: f64| {
        xs.iter().for_each(|&x| sk.params[x].value += by);
        let d = diagnose(&mut sk, DiagnoseOptions { certify: true, ..DiagnoseOptions::default() });
        let v = &d.solid_claims[0];
        (v.measured().unwrap(), v.certified().unwrap().unwrap_or_else(|why| panic!("{why}")))
    };
    let (d, by) = read(0.0);
    assert!(d - by <= 52.0 && by < 0.02, "{d} {by}");
    let (_, off) = read(1e-8);
    assert!(off - by >= 2e-8 * 0.99 && off - by < 1e-5, "{:e}", off - by);
}

/// **A number is proved from the equations that place it, a block at a time**: at the end of a chain
/// of 250 steps, more equations than any one block holds, beside a point left free.
#[test]
fn a_solid_at_the_end_of_a_long_chain_is_certified() {
    let src = "in std.top {
o := point
fix((0, 0)) o
repeat 250 as i { p := point hint((1 + i, 0.1)) }
repeat 249 as i {
  s := line(p[i], p[i + 1])
  horizontal s
  p[i] distance(1) p[i + 1]
}
first := line(o, p[0])
horizontal first
o distance(1) p[0]
loose := point hint((90, 90))
a := radius(8) circle(center: o)
b := radius(4) circle(center: p[249])
c := radius(3) circle(center: loose)
}
rod := solid(std.solids.Prism(face(a), from: 0mm, to: 30mm))
pin := solid(std.solids.Prism(face(b), from: 0mm, to: 20mm))
apart := solid(std.solids.Prism(face(c), from: 0mm, to: 20mm))
claim pin clear(200mm) rod
claim apart clear(100mm) rod
";
    proved(src, &[238.0, 90.0 * 2f64.sqrt() - 11.0], 0.02);
}

/// An arm as wide as its boss, touching it at two corners of the arm's own, and a rib that runs on
/// from the arm level with it on every side.
const ARM: &str = "in std.top {
o := point
fix((0, 0)) o
boss := radius(10) circle(center: o)
b0 := point hint((0, -10))
b1 := point hint((40, -10))
b2 := point hint((40, 10))
b3 := point hint((0, 10))
bs := line(b0, b1)
be := line(b1, b2)
bn := line(b2, b3)
bw := line(b3, b0)
horizontal bs
horizontal bn
vertical be
vertical bw
b0 distance(10) o
vertical line(b0, o)
b0 distance(20) b3
b0 distance(40) b1
arm := face(bs, be, bn, bw)
f0 := point hint((30, -10))
f1 := point hint((70, -10))
f2 := point hint((70, 10))
f3 := point hint((30, 10))
fs := line(f0, f1)
fe := line(f1, f2)
fn := line(f2, f3)
fw := line(f3, f0)
horizontal fs
horizontal fn
vertical fe
vertical fw
f0 distance(40) f1
f1 distance(20) f2
f0 distance(30, along: std.x) o
f0 distance(10, along: std.y) o
rib := face(fs, fe, fn, fw)
q := point hint((20, 25))
fix((20, 25)) q
c := radius(4) circle(center: q)
}
hub := solid(std.solids.Prism(face(boss), from: 0mm, to: 8mm))
bar := solid(std.solids.Prism(arm, from: 0mm, to: 8mm))
more := solid(std.solids.Prism(rib, from: 0mm, to: 8mm))
bar union hub
more union hub
pin := solid(std.solids.Prism(face(c), from: -5mm, to: 20mm))
";

/// **Faces that run on into one another are certified**: level, on one plane, and touching, a flat
/// into a round. The edge between them may run anywhere along the two, and the boundary does not.
#[test]
fn features_level_with_one_another_and_touching_are_certified() {
    proved(&format!("{ARM}claim pin clear(5mm) hub\n"), &[11.0], 0.02);
}

/// The arm's side drawn 0.02 mm in from the boss's edge touches it no more and crosses it at 3.6°: it
/// is certified by where the two cross.
#[test]
fn features_that_cross_at_a_small_angle_are_certified() {
    let inside = ARM.replace("b0 distance(20) b3", "b0 distance(19.98) b3")
        .replace("f1 distance(20) f2", "f1 distance(19.98) f2");
    proved(&format!("{inside}claim pin clear(5mm) hub\n"), &[11.02], 0.02);
}

/// **A flat turned about an axis it reaches is square to it all over**, its middle included: a
/// piston's crown, and the stem that stands on it.
#[test]
fn a_flat_turned_about_an_axis_it_reaches_is_certified() {
    proved("in std.front {
o := point
z := point
fix((0, 0)) o
fix((0, 10)) z
spine := line(o, z)
a0 := point
a1 := point hint((8, 0))
a2 := point hint((8, 6))
a3 := point hint((0, 6))
l0 := line(a0, a1)
l1 := line(a1, a2)
l2 := line(a2, a3)
l3 := line(a3, a0)
fix((0, 0)) a0
horizontal l0
horizontal l2
vertical l1
vertical l3
a0 distance(8) a1
a1 distance(6) a2
crown := face(l0, l1, l2, l3)
}
in std.top {
b0 := point hint((-2, -2))
b1 := point hint((2, -2))
b2 := point hint((2, 2))
b3 := point hint((-2, 2))
c0 := line(b0, b1)
c1 := line(b1, b2)
c2 := line(b2, b3)
c3 := line(b3, b0)
fix((-2, -2)) b0
horizontal c0
horizontal c2
vertical c1
vertical c3
b0 distance(4) b1
b1 distance(4) b2
stem := face(c0, c1, c2, c3)
q := point hint((20, 0))
fix((20, 0)) q
c := radius(3) circle(center: q)
}
piston := solid(std.solids.Revolution(crown, about: spine))
rod := solid(std.solids.Prism(stem, from: -20mm, to: 3mm))
rod union piston
pin := solid(std.solids.Prism(face(c), from: -20mm, to: 20mm))
claim pin clear(5mm) piston
", &[9.0], 0.02);
}

/// **A block standing on another and out over its edge**: at the corner its underside lies in the
/// other's top and faces it, four sheets through one point.
#[test]
fn a_block_standing_out_over_another_is_certified() {
    let bench = "in std.top {\n\
        o := point\nfix((0, 0)) o\n\
        c0 := point hint((10, 10))\nc1 := point hint((30, 10))\nc2 := point hint((30, 50))\n\
        c3 := point hint((10, 50))\ns := line(c0, c1)\ne := line(c1, c2)\nn := line(c2, c3)\n\
        w := line(c3, c0)\nhorizontal s\nhorizontal n\nvertical e\nvertical w\nfix((10, 10)) c0\n\
        c0 distance(20) c1\nc1 distance(40) c2\n\
        d0 := point hint((0, 0))\nd1 := point hint((40, 0))\nd2 := point hint((40, 40))\n\
        d3 := point hint((0, 40))\nt := line(d0, d1)\nf := line(d1, d2)\nm := line(d2, d3)\n\
        x := line(d3, d0)\nhorizontal t\nhorizontal m\nvertical f\nvertical x\nd0 coincident o\n\
        d0 distance(40) d1\nd1 distance(40) d2\n\
        q := point hint((60, 20))\nfix((60, 20)) q\nc := radius(5) circle(center: q)\n}\n\
        base := solid(std.solids.Prism(face(t, f, m, x), from: 0mm, to: 10mm))\n\
        top := solid(std.solids.Prism(face(s, e, n, w), from: 10mm, to: 20mm))\n\
        top union base\n\
        pin := solid(std.solids.Prism(face(c), from: -5mm, to: 30mm))\n\
        claim pin clear(5mm) base\n";
    proved(bench, &[15.0], 0.02);
}

/// **Two operands of one name are each found where they stand**: a rail coped at either end by the
/// `plug` of a post, no name telling which post a face of it is cut by.
#[test]
fn a_rail_coped_by_two_plugs_is_certified() {
    let rail = "use std.sets\ncomponent Post(c: point) gives (plug: solid) {\n\
        a := point\na distance(0mm, along: std.x) c\na distance(0mm, along: std.y) c\n\
        a distance(10mm, along: std.z) c\nconstruction ax := line(c, a)\n\
        plug := solid({ q | q in std.sets.Cylinder(ax, r: 6mm)\n\
        c distance(in: (-20mm, 30mm), along: ax) q })\n}\n\
        in std.top {\no := point\nfix((0, 0)) o\ne := point hint((60, 0))\nfix((60, 0)) e\n\
        q := point hint((30, 20))\nfix((30, 20)) q\nc := radius(5) circle(center: q)\n}\n\
        left := Post(o)\nright := Post(e)\nconstruction run := line(o, e)\n\
        rail := solid({ q | q in std.sets.Cylinder(run, r: 4mm)\n\
        o distance(in: (0mm, 60mm), along: run) q })\n\
        left.plug cut rail\nright.plug cut rail\n\
        pin := solid(std.solids.Prism(face(c), from: -30mm, to: 30mm))\n\
        claim pin clear(5mm) rail\n";
    proved(rail, &[11.0], 0.02);
}

/// A bar about an axis that meets another line, a distance of nothing from it.
const MEETING: &str = "use std.sets
in std.top {
o := point
fix((0, 0)) o
e := point hint((40, 0))
fix((40, 0)) e
q := point hint((20, 30))
fix((20, 30)) q
c := radius(5) circle(center: q)
}
construction base := line(o, e)
a := point hint((20, 1, 10))
b := point hint((20, 1, -10))
construction ax := line(a, b)
o distance(20mm, along: std.x) a
o distance(10mm, along: std.z) a
o distance(20mm, along: std.x) b
o distance(-10mm, along: std.z) b
ax distance(0mm) base
a distance(0mm, along: std.y) b
bar := solid({ q | q in std.sets.Cylinder(ax, r: 4mm)
a distance(in: (0mm, 20mm), along: ax) q })
pin := solid(std.solids.Prism(face(c), from: -20mm, to: 20mm))
";

/// **Two lines no distance apart are read signed**: `|s| = 0` has a crease where it holds, and no
/// box however small told its slope, so that what an axis meeting another rests on was not proved.
#[test]
fn an_axis_that_meets_another_line_is_certified() {
    proved(&format!("{MEETING}claim pin clear(5mm) bar\n"), &[21.0], 0.02);
}

/// **An axis between points of a frame the solve turns** goes with the frame: its place by the
/// frame's axes, all three.
#[test]
fn an_axis_drawn_in_a_frame_is_certified() {
    let gap = (20.0 - 20.0 * 3f64.sqrt() / 2.0).hypot(20.0) - 9.0;
    proved("use std.sets
in std.top {
o := point
fix((0, 0)) o
q := point hint((20, 30))
fix((20, 30)) q
c := radius(5) circle(center: q)
}
in (f := frame) {
a := point
fix((20, 10, 0)) a
b := point
fix((20, -10, 0)) b
ax := line(a, b)
}
fix(origin == (0, 0, 0)) f
f.u angle(30deg) std.x
f.u perpendicular std.z
o distance(>= 0mm, along: std.y) a
f.v parallel(sense: same) std.z
bar := solid({ q | q in std.sets.Cylinder(ax, r: 4mm)
a distance(in: (0mm, 20mm), along: ax) q })
pin := solid(std.solids.Prism(face(c), from: -20mm, to: 20mm))
claim pin clear(5mm) bar\n", &[gap], 0.02);
}

/// **A cone of a set is certified**, what is grown from one too: the points deeper than 2 mm in a
/// cone, whose rim is `2√2` in from the cone's own.
#[test]
fn a_face_on_a_cone_is_certified() {
    proved("use std.sets
in std.top {
o := point
fix((0, 0)) o
q := point hint((40, 0))
fix((40, 0)) q
c := radius(5) circle(center: q)
}
apex := point hint((0, 0, 20))
o distance(0mm, along: std.x) apex
o distance(0mm, along: std.y) apex
o distance(20mm, along: std.z) apex
ax := line(apex, o)
pitch := std.sets.Cone(ax, half: 45deg)
back := { q | q distance(<= 2mm) { r | r not in pitch } }
cap := solid({ q | q not in back
apex distance(in: (5mm, 20mm), along: ax) q })
pin := solid(std.solids.Prism(face(c), from: -20mm, to: 40mm))
claim pin clear(5mm) cap\n", &[15.0 + 2.0 * 2f64.sqrt()], 0.02);
}

/// Tools and what they are kept from, about an axis along which and about which they are carried: a
/// pin and a square bar 30 mm out, a post beyond them, a core about the axis.
const CARRIED: &str = "use std.motion (slides, turns, screws)
turn := axis hint(dir: (0, 0, 1))
turn parallel(sense: same) std.z
in std.top {
o := point
p := point hint((30, 1))
q := point hint((50, 1))
fix((0, 0)) o
o in turn
p distance(30) o
l := line(o, p)
horizontal l
q distance(20) p
m := line(p, q)
horizontal m
d := radius(4) circle(center: p)
e := radius(6) circle(center: q)
f := radius(45) circle(center: o)
g := radius(8) circle(center: o)
h := radius(1.5) circle(center: p)
b0 := point
b1 := point hint((34, 0))
b2 := point hint((34, 5))
b3 := point hint((28, 5))
e0 := line(b0, b1)
e1 := line(b1, b2)
e2 := line(b2, b3)
e3 := line(b3, b0)
fix((28, 0)) b0
horizontal e0
vertical e1
horizontal e2
vertical e3
b0 distance(6) b1
b1 distance(5) b2
s := face(e0, e1, e2, e3)
u := point hint((-3, 4))
w := line(o, u)
u distance(5) o
l angle(130) w
}
pin := solid(std.solids.Prism(face(d), from: -5mm, to: 15mm))
bar := solid(std.solids.Prism(s, from: -5mm, to: 15mm))
post := solid(std.solids.Prism(face(e), from: 0mm, to: 20mm))
core := solid(std.solids.Prism(face(g), from: 2mm, to: 18mm))
key := solid(std.solids.Prism(face(h), from: 2mm, to: 8mm))
plate := solid(std.solids.Prism(face(f), from: 0mm, to: 10mm))
bore := solid(std.solids.Prism(face(h), from: -6mm, to: 16mm))
";

/// **A swept shape's faces are certified as the drawing places the tool and the axis** (#1738): a pin
/// turned about the axis, its side's envelope and its ends, and a slot it cuts through a plate.
#[test]
fn a_tool_turned_about_an_axis_is_certified() {
    let swung = "solid({ p | some t in (-60deg, 60deg): p in pin at(under: turn) t })\n";
    proved(&format!("{CARRIED}swept := {swung}claim swept clear(1mm) post\nclaim swept clear(1mm) core\n"),
           &[10.0, 18.0], 0.02);
    proved(&format!("{CARRIED}slot := {swung}slot cut plate\nclaim key clear(1mm) plate\n"), &[2.5], 0.02);
}

/// A bar's corners leave tracks, cylinders about the axis, and its flat sides are there at the ends
/// of the roll alone; the sweep placed again, by another turn, is as far as it is then.
#[test]
fn the_track_of_a_tools_edge_is_certified() {
    let swung = "solid({ p | some t in (-60deg, 60deg): p in bar at(under: turn) t })\n";
    let corner = 50.0 - 34f64.hypot(5.0) - 6.0;
    // (turned on by 90°, its near corner stands 30° round)
    let far = (50.0 - 34.0 * 30f64.to_radians().cos()).hypot(17.0) - 6.0;
    proved(&format!("{CARRIED}swept := {swung}there := swept at(under: turn) 90deg\n\
                     claim swept clear(1mm) core\nclaim swept clear(1mm) post\nclaim there clear(1mm) post\n"),
           &[20.0, corner, far], 0.02);
    proved(&format!("{CARRIED}slot := {swung}slot cut plate\nclaim key clear(0.1mm) plate\n"), &[0.5], 0.02);
}

/// Slid: a pin along itself, whose side goes nowhere, and a bar aslant, whose corners' tracks are
/// planes.
#[test]
fn a_tool_slid_along_a_line_is_certified() {
    let slid = |tool: &str| format!("ram := frame\nram slides(360mm) way\n\
        swept := solid({{ p | some t in (0deg, 12deg): p in {tool} at(under: ram) t }})\n\
        claim swept clear(1mm) core\n");
    proved(&format!("{CARRIED}way := axis hint(dir: (0, 0, 1))\nway parallel(sense: same) std.z\n{}",
                    slid("pin")), &[18.0], 0.02);
    // the corner (28, 0) goes 12 mm at 130° to x, coming nearest the core at the end
    let (s, c) = 130f64.to_radians().sin_cos();
    let end = (28.0 + 12.0 * c).hypot(12.0 * s) - 8.0;
    proved(&format!("{CARRIED}way := axis hint(dir: (-3, 4, 0))\nway parallel(sense: same) w\n{}",
                    slid("bar")), &[end], 0.02);
}

/// Screwed: its edges' tracks are helical, exact surfaces all the same, and four faces of the one
/// sweep meet at a corner.
#[test]
fn a_tool_screwed_along_an_axis_is_certified() {
    proved(&format!("{CARRIED}chase := frame\nchase screws(20mm) turn\n\
                     short := solid(std.solids.Prism(s, from: 2mm, to: 8mm))\n\
                     swept := solid({{ p | some t in (-3deg, 3deg): p in short at(under: chase) t }})\n\
                     claim swept clear(1mm) core\n"), &[20.0], 0.2);
}

/// A joint driven by a law is not read, and says so; nor is a tool nothing reads, by the tool's name.
#[test]
fn a_sweep_that_is_not_read_says_why() {
    let driven = why(&format!("param v: Angle over (0deg, 40deg)\n{CARRIED}swing := frame\n\
        swing turns(1) turn\nfix(value == 2 * v) swing\n\
        swept := solid({{ p | some v in (0deg, 40deg): p in pin at(under: swing) v }})\n\
        claim swept clear(1mm) core\n"));
    assert!(driven.contains("a face `swept` sweeps: it is swept on a motion that is no one joint's"), "{driven}");
    let drafted = why(&format!("{CARRIED}stub := solid(std.solids.Drafted(face(d), from: 0mm, to: 9mm, draft: 3deg))\n\
        swept := solid({{ p | some t in (0deg, 5deg): p in stub at(under: turn) t }})\n\
        claim swept clear(1mm) core\n"));
    assert!(drafted.contains("`stub`") && drafted.contains("drafted"), "{drafted}");
}

/// **A sweep is no closer than its tool and its axis are**: either moved off where the drawing puts it
/// by less than the solve's tolerance, what a bored pin sweeps is certified to no less than that.
#[test]
fn a_sweep_is_no_closer_than_its_tool_and_its_axis() {
    let src = format!("{HEAD}{CARRIED}bore cut pin\nswept := solid({{ p | some t in (0deg, 5deg): p in pin at(under: turn) t }})\n\
        claim swept clear(1mm) core\n");
    let e = solved(&src);
    let turn = e.map.ent_named("turn").expect("the axis").i();
    let mut sk = e.sketch;
    let tool: Vec<usize> = sk.points.iter().map(|p| p.x as usize)
        .filter(|&x| (sk.params[x].value - 30.0).abs() < 1e-6).collect();
    assert_eq!(tool.len(), 1, "the pin's centre");
    let axis = sk.axes[turn].a[0] as usize;
    let mut read = |p: usize, by: f64| {
        let was = sk.params[p].value;
        sk.params[p].value += by;
        let d = diagnose(&mut sk, DiagnoseOptions { certify: true, ..DiagnoseOptions::default() });
        sk.params[p].value = was;
        d.solid_claims[0].certified().unwrap().unwrap_or_else(|why| panic!("{why}"))
    };
    let by = read(axis, 0.0);
    assert!(by < 0.02, "{by}");
    for (p, least) in [(tool[0], 1e-8), (axis, 1e-8)] {
        let off = read(p, 1e-8) - by;
        assert!(off >= 0.99 * least && off < 1e-5, "{off:e}");
    }
}
