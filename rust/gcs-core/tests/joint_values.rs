//! **A joint's value, read** (#398 D, [0.332]): `fix(value == -0.5 * a.value) b` turns `b` half as
//! far as `a`, the other way.  A value is the joint's real movement, an angle for a turn and a
//! length for a slide; one is read in any dimension; joints reading one another are a system; and
//! what the drawing does as its roll or its parameter runs is what the static solve does.
use crate::common::{build, parsed::determined, read};
use crate::common::lenient;
use gcs_core::program::Elaborated;

const HEAD: &str = "\
unit mm
use std
use std.motion (spins, slides, turns, screws)
u0 := fix((0, 0, 0)) point
u1 := fix((0, 0, 10)) point
up := line(u0, u1)
v0 := fix((9, 0, 0)) point
v1 := fix((9, 0, 10)) point
side := line(v0, v1)
x := fix((4, 0, 6)) point
a := frame
b := frame
s := frame
";

const EXACT: f64 = 1e-9;

fn at(e: &Elaborated, name: &str) -> [f64; 3] {
    e.sketch.world_point(e.map.ent_named(name).unwrap_or_else(|| panic!("no `{name}`")).i())
}

fn near(got: [f64; 3], want: [f64; 3], what: &str) {
    assert!((0..3).all(|k| (got[k] - want[k]).abs() < EXACT), "{what}: {got:?} against {want:?}");
}

/// `x` turned `deg` about the world's `z` and risen `up`.
fn put(deg: f64, up: f64) -> [f64; 3] {
    let (s, c) = deg.to_radians().sin_cos();
    [4. * c, 4. * s, 6. + up]
}

fn doc(body: &str) -> Elaborated {
    determined(&format!("{HEAD}{body}"))
}

/// What a document is refused with: its codes and words.
fn said(body: &str) -> Vec<String> {
    lenient::read(&format!("{HEAD}{body}")).1
}

/// The issue's own statement, a slide's value a length, a screw's its turn, and each read back in
/// the other's kind.
#[test]
fn a_joint_reads_another_and_a_slide_a_length() {
    let e = doc("a turns up\nfix(value == 40deg) a\n\
        b turns up\nfix(value == -0.5 * a.value) b\n\
        s slides up\nfix(value == 2mm * a.value / 1rad) s\n\
        w := frame\nw screws(9mm) up\nfix(value == 90deg * s.value / 1mm) w\n\
        B := x at b\nS := x at s\nW := x at w\n");
    near(at(&e, "B"), put(-20., 0.), "half as far, the other way");
    let rise = 2. * 40f64.to_radians();
    near(at(&e, "S"), put(0., rise), "the slide's length");
    near(at(&e, "W"), put(90. * rise, 9. * rise / 4.), "the screw's turn, and its travel by it");
}

/// A value is read by any dimension: a distance, a named number, a component's argument and a
/// relation word's, and by a component's own body of its own joint.
#[test]
fn a_value_is_read_in_any_dimension() {
    let e = doc("use std.place (coords)\na turns up\nfix(value == 40deg) a\n\
        s slides up\nfix(value == 3mm) s\n\
        half := a.value / 2\n\
        b turns up\nfix(value == half) b\n\
        in std.top {\n  q := point\n  q coords(du: s.value, dv: 1mm) std.top\n}\n\
        component Held(l: Line, x: Point, turned: Angle) \
            gives (f: plane) {\n  f := frame\n  g := frame\n  f turns l\n  \
          g turns l\n  fix(value == turned) f\n  fix(value == 2 * f.value) g\n  G := x at g\n}\n\
        held := Held(up, x, turned: a.value)\n\
        p := point hint((0, 0, 10))\np in up\np distance(s.value + 1mm) u0\n\
        B := x at b\n");
    near(at(&e, "B"), put(20., 0.), "through a named number");
    near(at(&e, "q"), [3., 1., 0.], "a word's argument");
    near(at(&e, "held.G"), put(80., 0.), "a component's argument, and its own joint");
    assert!((at(&e, "p")[2].abs() - 4.).abs() < EXACT, "{:?}", at(&e, "p"));
}

/// Joints that read each other are a system, whatever order they are written in.
#[test]
fn joints_reading_each_other_are_solved_together() {
    let two = ["fix(value == 30deg - b.value / 2) a\n", "fix(value == a.value / 2) b\n"];
    for order in [[0, 1], [1, 0]] {
        let e = doc(&format!("a turns up\nb turns up\n{}{}A := x at a\nB := x at b\n",
                             two[order[0]], two[order[1]]));
        near(at(&e, "A"), put(24., 0.), "a");
        near(at(&e, "B"), put(12., 0.), "b");
    }
    // and through a slide, a turn and a length each written over the other
    let e = doc("a turns up\nfix(value == 10deg + 5deg * s.value / 1mm) a\n\
        s slides up\nfix(value == 1mm + a.value / 10deg * 1mm) s\nA := x at a\nS := x at s\n");
    near(at(&e, "A"), put(30., 0.), "the turn");
    near(at(&e, "S"), put(0., 4.), "the slide");
    for body in ["fix(value == b.value) a\nfix(value == a.value) b\n",
                 "fix(value == 90deg * sin(b.value)) a\nfix(value == a.value) b\n",
                 "fix(value == a.value + 1deg) a\n"] {
        let got = said(&format!("a turns up\nb turns up\n{body}"));
        assert!(got.len() == 1 && got[0].starts_with("E103"), "{body}: {got:?}");
    }
}

/// **A train as a relation is the train written `ratio:`**, over the shared roll and under a value:
/// the first joint states none, so it is read at the roll asked.
#[test]
fn a_train_as_a_relation_is_the_train_written_with_ratios() {
    let ask = "at(under: b, seen_from: a) 30deg\nq := x at(under: b) -70deg\n";
    for first in ["turns(1)", "turns(2)"] {
        let k = if first == "turns(1)" { 1. } else { 2. };
        let relation = doc(&format!("a {first} up\nb turns side\n\
            fix(value == -0.5 * a.value) b\np := x {ask}"));
        let ratio = doc(&format!("a {first} up\nb turns({}) side\np := x {ask}", -0.5 * k));
        for n in ["p", "q"] {
            near(at(&relation, n), at(&ratio, n), n);
        }
        // standing, both are at rest
        let e = doc(&format!("a {first} up\nb turns up\nfix(value == -0.5 * a.value) b\n\
                              B := x at b\n"));
        near(at(&e, "B"), put(0., 0.), "at rest");
    }
    // a slide following a turn goes its length a turn, as `slides(9mm)` does
    let e = doc("a turns(1) up\ns slides up\nfix(value == 9mm * a.value / 360deg) s\n\
        p := x at(under: s) 120deg\n");
    near(at(&e, "p"), put(0., 3.), "a slide geared to a turn");
}

/// **A drawing's motion sees the value the static solve does**: over a declared parameter the
/// follower stands at every station where its law puts it, read through the joint it reads.
#[test]
fn a_value_read_over_a_parameter_is_followed() {
    let e = doc("param t: Angle over (0deg, 360deg)\na turns up\nfix(value == 2 * t) a\n\
        b turns up\nfix(value == -0.5 * a.value) b\n\
        s slides up\nfix(value == 5mm * (1 - cos(a.value))) s\n\
        p := point hint((0, 0, 10))\np in up\np distance(10mm + s.value) u0\n\
        B := x at b\nS := x at s\n\
        r := x at(under: s) 25deg\n");
    near(at(&e, "r"), put(0., 5. * (1. - 50f64.to_radians().cos())), "an instant of the drive");
    let f = gcs_core::follow::follow(&e.sketch, "t").expect("followed along `t`");
    assert!(f.singular.is_none() && f.reached() == 360., "{:?}", f.singular);
    for t in [0., 40., 135., 300.] {
        let mut sk = e.sketch.clone();
        f.put(&mut sk, t).unwrap();
        let read = |n: &str| sk.world_point(e.map.ent_named(n).unwrap().i());
        let rise = 5. * (1. - (2. * t).to_radians().cos());
        near(read("B"), put(-t, 0.), "b");
        near(read("S"), put(0., rise), "s");
        assert!((read("p")[2].abs() - 10. - rise).abs() < EXACT, "{:?}", read("p"));
    }
}

/// **Nothing changes in silence**: a value that says the movement twice, or not at all, is refused
/// with what to write, and what it says to write elaborates.
#[test]
fn a_value_beside_another_movement_names_its_replacement() {
    for (body, want) in [
        ("a turns(2) up\nfix(value == 40deg) a\n", "fix(value == 2 * 40deg) a"),
        ("a turns(-1) up\nfix(value == 40deg) a\n", "fix(value == -40deg) a"),
        ("s slides(8mm) up\nfix(value == 90deg) s\n", "fix(value == 8mm * 90deg / 360deg) s"),
        ("s slides(8mm) up\nfix(value == 3mm) s\n", "`s slides l`"),
        ("s slides up\nfix(value == 90deg) s\n", "a Length"),
    ] {
        let got = said(body);
        assert!(got.len() == 1 && got[0].starts_with("E040") && got[0].contains(want),
                "{body}: {got:?}");
    }
    let e = doc("a turns up\nfix(value == 2 * 40deg) a\ns slides up\n\
        fix(value == 8mm * 90deg / 360deg) s\nA := x at a\nS := x at s\n");
    near(at(&e, "A"), put(80., 0.), "what `turns(2)` at 40deg was");
    near(at(&e, "S"), put(0., 2.), "what `slides(8mm)` at 90deg was");
}

#[test]
fn a_value_that_cannot_be_read_says_why() {
    for (body, code, want) in [
        ("a turns up\nfix(value == 3mm) a\n", "E103", "Length"),
        ("b turns up\nfix(value == a.value) b\n", "E080", "`a` has no joint"),
        ("s slides up\nfix(value == 7mm) s\np := x at(under: s) 90deg\n", "E040", "`n := x at s`"),
        ("a turns(1) up\nb turns up\nfix(value == 90deg * sin(a.value)) b\n\
          p := x at(under: b) 90deg\n", "E040", "`b`"),
        ("param t: Angle over (0deg, 90deg)\na turns(1) up\nb turns up\n\
          fix(value == t + a.value) b\n", "E103", "states no value and stands at rest"),
        ("a turns up\nb turns up\nfix(value == a.value) b\n", "E080", "states neither"),
        // a pin is a known number, and no dimension
        ("s slides up\nfix(value == 3mm) s\nb screws(s.value) up\n", "E103", "`s.value`"),
        ("a turns up\nfix(value == 5deg) a\ns slides up\nfix(value == a.value) s\n", "E040",
         "a Length"),
    ] {
        let got = said(body);
        assert!(got.len() == 1 && got[0].starts_with(code) && got[0].contains(want),
                "{body}: {got:?}");
    }
}

/// The text prints as it was written, the reading kept.
#[test]
fn a_reading_prints_as_written() {
    let src = format!("{HEAD}a turns up\nfix(value == 40deg) a\nb turns up\n\
                       fix(value == -0.5 * a.value) b\nB := x at b\n");
    let e = read(&src);
    assert!(e.ok(), "{:?}", e.diags);
    let mut held = build(&src);
    let sk = held.sketch.clone();
    let out = gcs_core::edit::reconcile(&mut held, &sk);
    assert!(out.refused.is_none(), "{:?}", out.refused);
    assert!(out.text.contains("fix(value == -0.5 * a.value) b"), "{}", out.text);
}
