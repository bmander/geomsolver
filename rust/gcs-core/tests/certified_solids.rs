//! **A claim between two solids, proved** (spec §9.8 [0.349], #61): what it is certified to is no less
//! than what was measured is out, whatever the solids are made of; it is said where every part of it
//! is proved, and what is not is named; and no verdict changes for it.

use crate::common::lenient::solved;
use gcs_core::diagnose::{diagnose, Diagnosis, DiagnoseOptions, SolidOutcome};
use gcs_core::report::{certified_solids_text, diagnosis_json, solid_claim_text};

const HEAD: &str = "unit mm\nuse std\nuse std.solids (cut, union)\n";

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
