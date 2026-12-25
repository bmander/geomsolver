//! A contact parameter two contacts share (issue #70, part 2): `t == s` pins a contact's place
//! along its curve to an unknown (`param s: Angle hint(50)`, issue #77), so that place is the
//! unknown — and every contact pinned to it owns the same one, as every dimension reading an
//! unknown shares it.  The seed is the declaration's.  A tangency and a curvature stated at one
//! place are then one contact, and regular, where two contacts tied through other geometry are a
//! degenerate root.
//!
//! Checked against the involute's closed forms (`curve_contact.rs`): its tangent at roll `u` is
//! square to the string, its centre of curvature is where the string leaves the base circle, and
//! its radius of curvature is the string unwound, `Rb · u`.

use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::program::{elaborate, Elaborated};
use gcs_core::solve::{solve, SolveOpts};
use crate::common::parse;

use crate::common::{build, involute_at};

const INVOLUTE: &str = "\
use std
component Involute(c: circle, phase: Angle, u: Angle) {
  p := point(x: c.center.x + c.r * (cos(u + phase) + u * pi / 180 * sin(u + phase)), y: c.center.y + c.r * (sin(u + phase) - u * pi / 180 * cos(u + phase)))
}
in std.front {
o := point
base := circle(center: o) hint(r: 20)
}
inv := trace(Involute(base, phase: 0).p over u in (10, 90))
in std.front {
radius(20) base
fix((0, 0)) o
}
";

/// How many constraints own the shared unknown `name`.
fn owners(e: &Elaborated, name: &str) -> usize {
    let p = e.sketch.free_vars[name];
    e.sketch.constraints.iter().filter(|c| c.owns(p)).count()
}

fn errors(src: &str) -> Vec<String> {
    let (prog, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    elaborate(&prog).errors().map(|d| d.message.clone()).collect()
}

/// **One place is one unknown.**  A point on the involute and a line tangent to it, pinned to
/// the same name, own one parameter between them: the drawing has one freedom fewer than the
/// same two contacts each owning its own, and the line solves through the point.
#[test]
fn two_contacts_pinned_to_one_name_own_one_unknown() {
    let line = "\
a := point hint((30, 10))
b := point hint((40, 35))
l := line(a, b)
p := point hint((20, 20))
";
    let mut shared = build(&format!(
        "{INVOLUTE}param s: Angle hint(50)\nin std.front {{\n{line}p coincident(t == s) inv\ninv tangent(t == s) l\n}}\n"
    ));
    let mut apart =
        build(&format!("{INVOLUTE}in std.front {{\n{line}p coincident inv hint(t: 50)\ninv tangent l hint(t: 50)\n}}\n"));
    assert_eq!(owners(&shared, "s"), 2);
    assert!(apart.sketch.free_vars.is_empty());
    let r = solve(&mut shared.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    assert!(solve(&mut apart.sketch, SolveOpts::default()).success);
    let dof = |e: &mut Elaborated| diagnose(&mut e.sketch, DiagnoseOptions::default()).dof;
    assert_eq!(dof(&mut apart) - dof(&mut shared), 1, "sharing the place takes one freedom");
    // the point is on the tangent line: the contact point is the tangency's
    let at = |n: &str| shared.sketch.point_xy(shared.map.ent_named(n).unwrap().i());
    let (a, b, p) = (at("a"), at("b"), at("p"));
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let off = ((p.0 - a.0) * dy - (p.1 - a.1) * dx).abs() / dx.hypot(dy);
    assert!(off < 1e-6, "the point is {off} off the tangent");
    let u = shared.sketch.params[shared.sketch.free_vars["s"] as usize].value;
    let c = involute_at(0.0, 0.0, 20.0, u);
    assert!((c.0 - p.0).abs() < 1e-6 && (c.1 - p.1).abs() < 1e-6, "{p:?} against {c:?} at {u}");
}

/// **The osculating circle touches the tangent where the curve does.**  A line tangent to the
/// involute and a circle osculating it, at one shared place, with the circle's radius stated:
/// the place is the roll at which the string unwound is that long (`Rb · u = 5π`, so 45°), the
/// circle's centre is where the string leaves the base, and the line is tangent to the circle —
/// the condition that, stated through two contacts, holds only to third order.
#[test]
fn a_tangency_and_a_curvature_at_one_place() {
    let src = format!(
        "{INVOLUTE}param s: Angle hint(40)\nin std.front {{\na := point hint((0, 10))\n\
         b := point hint((30, 40))\nl := line(a, b)\na distance(40) b\nfix(x == 0) a\n\
         k := point hint((10, 10))\nosc := circle(center: k) hint(r: 12)\n\
         inv tangent(t == s) l\ninv curvature(t == s) osc\n\
         radius(5 * pi) osc\n}}\n"
    );
    let mut e = build(&src);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let u = e.sketch.params[e.sketch.free_vars["s"] as usize].value;
    assert!((u - 45.0).abs() < 1e-6, "touches at {u}");
    let at = |n: &str| e.sketch.point_xy(e.map.ent_named(n).unwrap().i());
    let k = at("k");
    let t = (20.0 * 45f64.to_radians().cos(), 20.0 * 45f64.to_radians().sin());
    assert!((k.0 - t.0).abs() < 1e-6 && (k.1 - t.1).abs() < 1e-6, "centre {k:?} against {t:?}");
    let (a, b) = (at("a"), at("b"));
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let gap = ((k.0 - a.0) * dy - (k.1 - a.1) * dx).abs() / dx.hypot(dy);
    let rho = 5.0 * std::f64::consts::PI;
    assert!((gap - rho).abs() < 1e-6, "the line is {gap} from the centre, the radius {rho}");
}

/// A shared place is a place along **one** curve: a contact on another curve pinned to the
/// same name is refused, naming both.  And it is seeded where it is declared: a `hint(t: …)`
/// beside a pin to it is a second seed, refused.
#[test]
fn a_place_is_shared_along_one_curve_only() {
    let src = format!(
        "{INVOLUTE}inv2 := trace(Involute(base, phase: 90).p over u in (10, 90))\nparam s: Angle hint(50)\n\
         in std.front {{\np := point hint((20, 20))\nq := point hint((-20, 20))\n\
         p coincident(t == s) inv\nq coincident(t == s) inv2\n}}\n"
    );
    let said = errors(&src);
    assert!(said.iter().any(|m| m.contains("cannot share it")), "{said:?}");
    let src = format!(
        "{INVOLUTE}param s: Angle hint(50)\nin std.front {{\np := point hint((20, 20))\n\
         p coincident(t == s) inv hint(t: 50)\n}}\n"
    );
    let said = errors(&src);
    assert!(said.iter().any(|m| m.contains("seeded where it is declared")), "{said:?}");
    // and undeclared, the name is no unknown at all
    let said = errors(&format!("{INVOLUTE}in std.front {{\np := point hint((20, 20))\np coincident(t == s) inv\n}}\n"));
    assert!(said.iter().any(|m| m.contains("`s` is not defined")), "{said:?}");
}

/// A `fix` holds a number, so an unknown is refused there, and a pin to a number the document
/// defines is the pin it always was: the contact is held at that number.
#[test]
fn a_pin_to_a_number_still_pins() {
    let said = errors("use std\nparam s: Length\nin std.front {\np := point\nfix(x == s) p\n}\n");
    assert!(said.iter().any(|m| m.contains("pinned to an unknown")), "{said:?}");
    let mut e = build(&format!(
        "{INVOLUTE}w := 30\nin std.front {{\np := point hint((20, 20))\np coincident(t == w) inv\n}}\n"
    ));
    assert!(e.sketch.free_vars.is_empty());
    assert!(solve(&mut e.sketch, SolveOpts::default()).success);
    let p = e.sketch.point_xy(e.map.ent_named("p").unwrap().i());
    let c = involute_at(0.0, 0.0, 20.0, 30.0);
    assert!((c.0 - p.0).abs() < 1e-9 && (c.1 - p.1).abs() < 1e-9, "{p:?} against {c:?}");
}

/// **One name is one unknown**, a place shared along a curve and a number the dimensions read
/// (#243): `s` where `m` is along the line and what `m`'s own circle is sized by, one column
/// either way round it is written — and read as one kind of number, a place along an involute an
/// angle and no length.
#[test]
fn a_place_is_a_number_the_dimensions_read() {
    let src = |place: &str, size: &str| format!(
        "use std\nparam s: Scalar hint(0.2)\nin std.front {{\na := point\nfix((0mm, 0mm)) a\n\
         b := point\nfix((40mm, 0mm)) b\ng := line(a, b)\nm := point hint((8mm, 0mm))\n{place}\n\
         c := circle(m) hint(r: 4mm)\n{size}\nk := point hint((12mm, 9mm))\nk coincident c\n\
         a distance(20mm, along: u) m\n}}\n");
    let (place, size) = ("m coincident(t == s) g", "radius(24mm - 12mm * s) c");
    let one = |sk: &gcs_core::model::Sketch, how: &str| {
        let p = *sk.free_vars.get("s").unwrap_or_else(|| panic!("{how}: no `s`"));
        assert_eq!(sk.free_number("s"), Some(p), "{how}: a number is read of it");
        assert!(sk.places().contains_key("s"), "{how}: and it is a place");
        assert!(!sk.params[p as usize].fixed, "{how}");
    };
    for text in [src(place, size), src(size, place).replace("c := circle(m) hint(r: 4mm)\n", "")
                 .replace("radius", "c := circle(m) hint(r: 4mm)\nradius")] {
        let mut e = build(&text);
        one(&e.sketch, "elaborated");
        assert!(solve(&mut e.sketch, SolveOpts::default()).success);
        let (p, c) = (e.sketch.free_vars["s"] as usize, e.map.ent_named("c").unwrap());
        assert!((e.sketch.params[p].value - 0.5).abs() < 1e-9);
        let r = e.sketch.params[e.sketch.circles[c.i()].radius as usize].value;
        assert!((r - 18.0).abs() < 1e-9, "{r}");
        let copy = gcs_core::graft::copy(&e.sketch, &e.sketch.primitives());
        one(&copy, "copied");
        let doc = gcs_core::io::dumps(&e.sketch, None);
        one(&gcs_core::io::loads(&doc).unwrap(), "reloaded");
        // a part around the circle comes with what its size moves
        let part = gcs_core::graft::Part::around_all(&e.sketch, &[c]);
        assert!(part.entity_in(e.map.ent_named("g").unwrap()).is_some(), "the line came along");
        // the number outlives the contact, and the place the dimension
        let id = |sk: &gcs_core::model::Sketch, kind| sk.constraints.iter()
            .find(|c| (c.free.is_some()) == kind && (kind || !c.aux_params().is_empty())).unwrap().id;
        for kind in [false, true] {
            let mut sk = e.sketch.clone();
            sk.remove(id(&sk, kind));
            assert!(!sk.params[p].fixed, "one reader is left");
            assert!((sk.params[p].value - 0.5).abs() < 1e-9, "where the solve left it");
            sk.remove(id(&sk, !kind));
            assert!(sk.params[p].fixed, "nothing reads it, so no freedom");
        }
    }
    let src = format!(
        "{INVOLUTE}param s: Length hint(50)\nin std.front {{\np := point hint((20, 20))\np coincident(t == s) inv\n\
         q := point hint((5, 5))\nq distance(s) o\n}}\n"
    );
    let said = errors(&src);
    assert!(said.iter().any(|m| m.contains("is a place along a curve")), "{said:?}");
}

/// A component's number that is nothing but a place on what it is given is the caller's to leave
/// unknown, as one a dimension reads is: no freedom of the definition's own (E108).
#[test]
fn a_formal_that_is_a_place_may_be_left_unknown() {
    let e = build("use std\ncomponent At(g: line, s: Scalar) {\n  m := point\n  m coincident(t == s) g\n}\n\
        in std.front {\n  a := point\n  fix((0mm, 0mm)) a\n  b := point\n  fix((40mm, 0mm)) b\n  \
        g := line(a, b)\n  q := At(g, s: hint(0.5))\n}\n");
    assert!(e.errors().next().is_none());
    assert_eq!(e.sketch.places().len(), 1);
}

/// A copy and a document both keep the sharing: the rebuild walk (`graft`) and the JSON
/// carry the name, so the contacts that owned one unknown own one again.
#[test]
fn a_copy_and_a_document_keep_the_place_shared() {
    let src = "\
use std
in std.front {
a := point hint((0, 0))
b := point hint((10, 20))
c := point hint((30, 20))
d := point hint((40, 0))
spl := spline(a, b, c, d)
p := point hint((15, 20))
q := point hint((15, 25))
l := line(q, p)
}
param s: Scalar hint(0.4)
in std.front {
p coincident(t == s) spl
spl tangent(t == s) l
}
";
    let e = build(src);
    let check = |sk: &gcs_core::model::Sketch, how: &str| {
        let p = *sk.free_vars.get("s").unwrap_or_else(|| panic!("{how}: no shared `s`"));
        let n = sk.constraints.iter().filter(|c| c.owns(p)).count();
        assert_eq!(n, 2, "{how}: {n} contacts own `s`");
        assert!((sk.params[p as usize].value - 0.4).abs() < 1e-12, "{how}: the seed came along");
    };
    check(&e.sketch, "elaborated");
    check(&gcs_core::graft::copy(&e.sketch, &e.sketch.primitives()), "copied");
    let doc = gcs_core::io::dumps(&e.sketch, None);
    assert!(doc.contains("\"shared\""), "{doc}");
    check(&gcs_core::io::loads(&doc).unwrap(), "reloaded");
    // and the one unknown outlives one of its owners, retired only with the last
    let mut sk = e.sketch.clone();
    let ids: Vec<u32> = sk.constraints.iter().filter(|c| !c.aux_params().is_empty())
        .map(|c| c.id).collect();
    let p = sk.free_vars["s"] as usize;
    sk.remove(ids[0]);
    assert!(!sk.params[p].fixed, "still owned by the tangency");
    sk.remove(ids[1]);
    assert!(sk.params[p].fixed, "owned by nothing, so no freedom");
}

/// Two points on the involute, one 30 further along it than the other, and the first held at a
/// distance from the base's centre.
fn tied(second: &str) -> String {
    format!("{INVOLUTE}param s: Angle hint(40)\nin std.front {{\np := point hint((20, 20))\n\
             q := point hint((10, 30))\np coincident(t == s) inv\n\
             q coincident(t == {second}) inv\no distance(25) p\n}}\n")
}

/// The involute's roll at a distance `d` from the centre of its base of radius 20:
/// `d² = Rb²(1 + u²)`.
fn roll_at(d: f64) -> f64 {
    ((d / 20.0).powi(2) - 1.0).sqrt().to_degrees()
}

/// **A place tied to another by a number** (#75): `t == s + 30deg` is worked out from `s`, so the two
/// contacts are one unknown, solved to the closed form, with no equation added.
#[test]
fn a_place_is_a_number_beyond_another() {
    let u = roll_at(25.0);
    for (text, at) in [("s + 30deg", u + 30.0), ("s - 20deg", u - 20.0), ("2 * s - 5deg", 2.0 * u - 5.0),
                       ("90deg - s", 90.0 - u)] {
        let mut e = build(&tied(text));
        let r = solve(&mut e.sketch, SolveOpts::default());
        assert!(r.success, "{text}: {}", r.message);
        for (n, u) in [("p", u), ("q", at)] {
            let (p, c) = (e.sketch.point_xy(e.map.ent_named(n).unwrap().i()),
                          involute_at(0.0, 0.0, 20.0, u));
            assert!((c.0 - p.0).hypot(c.1 - p.1) < 1e-7, "{text}: {n} {p:?} against {c:?}");
        }
        let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
        assert_eq!((d.dof, d.over.len()), (0, 0), "{text}: {d:?}");
        // the two points' coordinates and the one unknown, as with the bare name
        let bare = build(&tied("s"));
        assert_eq!(e.sketch.free_indices().len(), bare.sketch.free_indices().len());
    }
}

/// The tied contact may be the only one, or the one the drawing places: the unknown is found
/// through it.
#[test]
fn a_tied_place_alone_finds_the_unknown() {
    let src = tied("s + 30deg").replace("p coincident(t == s) inv\n", "")
        .replace("o distance(25) p", "o distance(30) q\nfix((1, 1)) p");
    let mut e = build(&src);
    assert!(solve(&mut e.sketch, SolveOpts::default()).success);
    let s = e.sketch.params[e.sketch.free_vars["s"] as usize].value;
    assert!((s - (roll_at(30.0) - 30.0)).abs() < 1e-6, "{s}");
}

/// A tied place past the end of its curve brings the unknown back until it is on it.
#[test]
fn a_tied_place_stays_on_its_curve() {
    // the involute runs to 90, so `s + 30deg` holds `s` to 60, seeded past it
    let src = tied("s + 30deg").replace("o distance(25) p\n", "")
        .replace("hint(40)", "hint(80)");
    let mut e = build(&src);
    let r = solve(&mut e.sketch, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let s = e.sketch.params[e.sketch.free_vars["s"] as usize].value;
    assert!(s <= 60.0 + 1e-6, "{s}");
}

/// A copy and a document keep the tie, and what it reads outlives every contact but the last.
#[test]
fn a_tie_travels_and_retires() {
    let mut e = build("\
use std
in std.front {
a := point
b := point hint((10, 20))
c := point hint((30, 20))
d := point hint((40, 0))
fix((0, 0)) a
fix((10, 20)) b
fix((30, 20)) c
fix((40, 0)) d
spl := spline(a, b, c, d)
p := point hint((15, 15))
q := point hint((25, 15))
}
param s: Scalar hint(0.4)
in std.front {
p coincident(t == s) spl
q coincident(t == 2 * s - 0.1) spl
a distance(20) p
}
");
    assert!(solve(&mut e.sketch, SolveOpts::default()).success);
    let at = |sk: &gcs_core::model::Sketch| sk.params[sk.free_vars["s"] as usize].value;
    let s = at(&e.sketch);
    let check = |sk: &gcs_core::model::Sketch, how: &str| {
        let [t] = sk.ties[..] else { panic!("{how}: {:?}", sk.ties) };
        assert_eq!((t.of, t.m, t.c), (sk.free_vars["s"], 2.0, -0.1), "{how}");
        assert!((at(sk) - s).abs() < 1e-12, "{how}: {} against {s}", at(sk));
        let tied = sk.params[t.param as usize].value;
        assert!((tied - (2.0 * s - 0.1)).abs() < 1e-12, "{how}: {tied}");
        let mut sk = sk.clone();
        assert!(solve(&mut sk, SolveOpts::default()).success, "{how}");
        assert_eq!(diagnose(&mut sk, DiagnoseOptions::default()).dof, 0, "{how}");
    };
    check(&e.sketch, "solved");
    check(&gcs_core::graft::copy(&e.sketch, &e.sketch.primitives()), "copied");
    check(&gcs_core::io::loads(&gcs_core::io::dumps(&e.sketch, None)).unwrap(), "reloaded");
    let lifted = gcs_core::program::to_program(&e.sketch).text().to_string();
    assert!(lifted.contains("t == 2 * s - 0.1"), "{lifted}");
    check(&build(&lifted).sketch, "lifted");
    // the unknown outlives the contact that is it while the tie reads it, and goes with the tie
    let mut sk = e.sketch.clone();
    let ids: Vec<u32> = sk.constraints.iter().filter(|c| !c.aux_params().is_empty())
        .map(|c| c.id).collect();
    let (s, t) = (sk.free_vars["s"] as usize, sk.ties[0].param as usize);
    sk.remove(ids[0]);
    assert!(!sk.params[s].fixed && sk.ties.len() == 1);
    sk.remove(ids[1]);
    assert!(sk.params[s].fixed && sk.params[t].fixed && sk.ties.is_empty());
}

/// Two lines in no other way joined, a point at the one fraction `s` of each: whatever moves one
/// figure moves `s`, and with it the other, so a part dragged is both of them (#75).
#[test]
fn a_part_holds_every_contact_pinned_to_one_name() {
    let src = "\
use std
param s: Scalar hint(0.25)
in std.front {
a := point
b := point
c := point
d := point
fix((0, 0)) a
fix((100, 0)) b
l := line(a, b)
p := point hint((25, 0))
p coincident(t == s) l
fix((0, 50)) c
fix((40, 50)) d
m := line(c, d)
q := point hint((10, 50))
q coincident(t == s) m
}
";
    let mut e = build(src);
    assert!(solve(&mut e.sketch, SolveOpts::default()).success);
    let point = |n: &str| e.map.ent_named(n).unwrap();
    let (p, q) = (point("p"), point("q"));
    let part = gcs_core::graft::Part::around(&e.sketch, p);
    let other = part.point_in(q.i()).expect("the point at the same fraction of the other line");
    let mut sk = part.sketch.clone();
    let s = sk.free_vars["s"] as usize;
    sk.params[s].value = 0.75;
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let (s, at) = (sk.params[s].value, sk.point_xy(other));
    assert!((at.0 - 40.0 * s).abs() < 1e-9, "{at:?} at {s}");
}

/// A name nothing is pinned to any more is a number's to take, and a number's name given up is a
/// place's: one table, one unknown a name, whoever reads it now (#75).
#[test]
fn a_name_given_up_by_a_contact_is_a_dimensions_and_back() {
    use gcs_core::constraints::{Arg, CKind, Constraint};
    use gcs_core::expr::Expr;
    let mut e = build(&tied("s + 30deg"));
    let sk = &mut e.sketch;
    let slot = sk.free_vars["s"];
    let ids: Vec<u32> = sk.constraints.iter().filter(|c| !c.aux_params().is_empty())
        .map(|c| c.id).collect();
    let contact = sk.constraints.iter().find(|c| c.id == ids[0]).unwrap().clone();
    assert_eq!(sk.places().len(), 1);
    // the contact at `s` goes: the place tied to it still reads the unknown
    sk.remove(ids[0]);
    assert!(!sk.params[slot as usize].fixed, "a tied place reads it");
    sk.remove(ids[1]);
    assert!(sk.params[slot as usize].fixed && sk.places().is_empty(), "nothing reads it");
    // a dimension takes the name, and the same slot
    let ends = [contact.args[0].ent(), e.map.ent_named("q").unwrap()];
    let d = Constraint::new(CKind::Distance,
                            vec![Arg::Ent(ends[0]), Arg::Ent(ends[1]), Arg::Expr(Expr::new("s * (1mm / 1deg)", 12.0))]);
    let id = sk.add(d);
    assert_eq!(sk.free_number("s"), Some(slot));
    assert!(!sk.params[slot as usize].fixed);
    sk.params[slot as usize].value = 1234.0;
    sk.remove(id);
    assert!(sk.params[slot as usize].fixed);
    // and a contact with no place written starts where its point stands, not at that number
    let mut back = contact.clone();
    for a in back.args.iter_mut().filter(|a| matches!(a, Arg::Param(_))) {
        *a = Arg::Shared { name: "s".to_string(), seed: None, m: 1.0, c: 0.0 };
    }
    sk.add(back);
    let at = sk.params[slot as usize].value;
    assert!(!sk.params[slot as usize].fixed && at.abs() < 400.0, "{at}");
    assert_eq!(sk.places().len(), 1);
}
