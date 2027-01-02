//! A component's entity formal is a *port alias* (Solvent §8), and an alias is reached the way
//! every other name is: through the prefixes a statement is nested in.  Issue #43 found the
//! three places the old bare-name key fell short, and each is held here — a formal read from a
//! `repeat` in the component's own body, a formal forwarded into a nested instance, and an
//! instance inside a block, whose copies must each bind their own actual.  The third drew the
//! wrong thing without a word: three copies of one constraint on one point, reported redundant.

use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::model::Sketch;

/// `src` elaborated and solved, drawn in the front plane (`common::front`).  The bodies here are
/// the smallest that show how a call binds, some only relating what they are given, so the
/// promise every definition is held to is read past (`common::promise`).
fn drawn(src: &str) -> Sketch {
    let (prog, errs) = crate::common::parse(&crate::common::front(src));
    assert!(errs.is_empty(), "does not parse: {errs:?}");
    let e = gcs_core::program::elaborate(&prog);
    let other = crate::common::other_errors(&e);
    assert!(
        other.is_empty(),
        "does not elaborate: {:?}",
        other.iter().map(|d| (d.code.as_str(), d.message.clone())).collect::<Vec<_>>()
    );
    let mut sk = e.sketch;
    let r = gcs_core::solve::solve(&mut sk, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "does not solve: {}", r.message);
    sk
}

#[test]
fn a_formal_is_visible_inside_a_repeat_in_the_body() {
    let sk = drawn(
        "\
use std
component Fan(hub: point) {
           repeat 3 as i {
             tip := point hint((20 + i, i * 5))
             hub distance(10) tip
           }
         }
         in std.front {
         h := point
         f := Fan(h)
         fix((0, 0)) h
         }
",
    );
    let d = diagnose(&mut sk.clone(), DiagnoseOptions::default());
    assert_eq!(sk.points.len(), 4 + crate::common::STD_POINTS);
    assert_eq!(d.structural_rank, 3, "three spokes, three independent lengths");
    assert!(d.over.is_empty(), "over: {:?}", d.over);
    let (hx, hy) = sk.point_xy(0);
    for i in 1..4 {
        let (x, y) = sk.point_xy(i);
        assert!(((x - hx).hypot(y - hy) - 10.0).abs() < 1e-6, "spoke {i}");
    }
}

#[test]
fn a_formal_is_forwarded_into_a_nested_instance() {
    let sk = drawn(
        "\
use std
component Inner(p: point) {
           z := point hint((10, 0))
           p distance(20) z
         }
         component Outer(q: point) gives (i: group) {
           i := Inner(q)
         }
         in std.front {
         a := point
         o := Outer(a)
         fix((0, 0)) a
         }
",
    );
    assert_eq!(sk.points.len(), 2 + crate::common::STD_POINTS);
    let (zx, zy) = sk.point_xy(1);
    let d = zx.hypot(zy);
    assert!((d - 20.0).abs() < 1e-6, "z is 20 from a, not from nothing: {d}");
}

#[test]
fn each_copy_of_an_instance_in_a_block_binds_its_own_actual() {
    let sk = drawn(
        "\
use std
component Peg(a: point, b: point) {
           a distance(10) b
         }
         in std.front {
         hub := point
         fix((0, 0)) hub
         repeat 3 as i {
           tip := point hint((20 + i, i * 5))
           s := Peg(hub, tip)
         }
         }
",
    );
    let d = diagnose(&mut sk.clone(), DiagnoseOptions::default());
    assert_eq!(d.structural_rank, 3, "three pegs on three tips: {}", gcs_core::diagnose::summary(&d));
    assert!(d.over.is_empty(), "nothing is said twice: {:?}", d.over);
    for i in 1..4 {
        let (x, y) = sk.point_xy(i);
        assert!((x.hypot(y) - 10.0).abs() < 1e-6, "tip {i} is on its own peg");
    }
}

/// A `cycle` of instances is the same rule with the wrap: six spokes, six lengths.
#[test]
fn a_cycle_of_instances_binds_per_copy() {
    let sk = drawn(
        "\
use std
component Spoke(c: point, t: point) {
           c distance(40) t
         }
         in std.front {
         hub := point
         fix((0, 0)) hub
         cycle 6 as i {
           tip := point hint((40 * cos(60 * i), 40 * sin(60 * i)))
           s := Spoke(hub, tip)
         }
         }
",
    );
    let d = diagnose(&mut sk.clone(), DiagnoseOptions::default());
    assert_eq!(d.structural_rank, 6, "{}", gcs_core::diagnose::summary(&d));
    assert!(d.over.is_empty(), "over: {:?}", d.over);
}

/// #45.3 — a repetition inside a component is reached from outside by indexing the dotted
/// name: `l.p[1]` is copy 1 of the `p` the block in `l` declares, and a field of the copy
/// follows the index.  A copy that is not there is still nothing, and through a second
/// instance the same spelling reaches the other one.
#[test]
fn a_copy_inside_an_instance_is_indexed_from_outside() {
    let sk = drawn(
        "component Ladder(o: point, n: Int) gives (p: point, e: line) {\n\
         \x20 repeat n as i {\n\
         \x20   p := point hint((0, i * 10))\n\
         \x20   e := line(p, hint((5, i * 10)))\n\
         \x20 }\n\
         \x20 o coincident p[0]\n\
         }\n\
         o := point\n\
         o2 := point\n\
         l := Ladder(o, n: 3)\n\
         m := Ladder(o2, n: 2)\n\
         fix((0, 0)) o\n\
         fix((50, 0)) o2\n\
         l.p[0] vertical l.p[1]\n\
         l.p[0] distance(10) l.p[1]\n\
         l.p[1] vertical l.p[2]\n\
         l.p[1] distance(10) l.p[2]\n\
         horizontal l.e[2]\n\
         l.e[2].p1 distance(7) l.e[2].p2\n\
         m.p[1] distance(12) o2\n\
         m.p[0] vertical m.p[1]\n",
    );
    // l.p[2] is 20 up from o; l.e[2]'s far end is 7 further along, level with it
    let n = sk.points.len();
    assert!(n >= 6, "{n}");
    let ys: Vec<f64> = (0..n).map(|i| sk.point_xy(i).1).collect();
    assert!(ys.iter().any(|&y| (y - 20.0).abs() < 1e-6), "{ys:?}");
    assert!(ys.iter().any(|&y| (y - 12.0).abs() < 1e-6), "{ys:?}");
    let xs: Vec<f64> = (0..n).map(|i| sk.point_xy(i).0).collect();
    assert!(xs.iter().any(|&x| (x - 7.0).abs() < 1e-6), "{xs:?}");
    // past the copies, and a copy of a copy, are nothing
    let refused = |src: &str| {
        let (prog, _) = crate::common::parse(src);
        let e = gcs_core::program::elaborate(&prog);
        assert!(!e.ok(), "{src}");
    };
    let l = "use std\ncomponent L(n: Int) \
        gives (p: point) { repeat n { p := point } }\nin std.front {\nl := L(n: 2)\n}\n";
    refused(&format!("{l}fix((0, 0)) l.p[2]\n"));
    refused(&format!("{l}fix((0, 0)) l.p[0][0]\n"));
}

// **How a call is written** (issue #48, item 1; §4.1).  Positional binding is a count, and a
// count is what a reader of a long formal list cannot see: an argument written one place off
// lands on the formal beside the one it was meant for and is reported, if at all, as something
// else entirely — `views` is not a number, `n` is Scalar and this is Angle.  So the count is
// allowed only where the eye can check it: the entities, in order, before every label, and
// every number by name.

/// What elaborating `src` says, but the promise every definition is held to: `Arm` only relates
/// what it is given, the smallest body a call of two entities and a number has.
fn diags(src: &str) -> Vec<String> {
    let (prog, errs) = crate::common::parse(src);
    assert!(errs.is_empty(), "does not parse: {errs:?}");
    gcs_core::program::elaborate(&prog)
        .diags
        .iter()
        .filter(|d| !crate::common::promise(d))
        .map(|d| format!("{}: {}", d.code.as_str(), d.message))
        .collect()
}

const ARM: &str = "\
unit mm
use std
component Arm(hub: point, tip: point, len: Length) gives (tip: point) {
hub distance(len) tip
}
in std.front {
o := point
t := point hint((10, 0))
fix((0, 0)) o
}
";

#[test]
fn a_number_is_given_by_label() {
    let d = diags(&format!("{ARM}a := Arm(o, t, 40mm)\n"));
    assert_eq!(d.len(), 1, "{d:?}");
    assert!(d[0].starts_with("E004") && d[0].contains("`len`"), "{d:?}");
    // the entities stay positional; the number carries the formal's name
    assert!(diags(&format!("{ARM}a := Arm(o, t, len: 40mm)\n")).is_empty());
}

/// The mistake itself: an argument after a label binds by a count the label has nothing to do
/// with, so `Arm(hub: o, t)` gave `hub` two actuals and left `tip` unbound — silently, the
/// drawing coming out with a length stated about a point nothing else placed.
#[test]
fn a_positional_argument_after_a_labelled_one_is_refused() {
    let d = diags(&format!("{ARM}a := Arm(hub: o, t, len: 40mm)\n"));
    assert!(d[0].starts_with("E004") && d[0].contains("`hub:`"), "{d:?}");
    // and what the count did instead is the noise the refusal is for: `tip` was never bound
    assert!(d.iter().any(|m| m.contains("no such entity: `tip`")), "{d:?}");
    assert!(diags(&format!("{ARM}a := Arm(hub: o, tip: t, len: 40mm)\n")).is_empty());
}

/// The question is about the text, so it is asked of the text: once per written call, however
/// many instances the walk makes of it.
#[test]
fn one_call_is_read_once_however_many_copies_it_makes() {
    let d = diags(
        "\
use std
component Spoke(hub: point, phase: Angle) {
tip := point hint((20 * cos(phase), 20 * sin(phase)))
hub distance(20) tip
}
in std.front {
o := point
fix((0, 0)) o
cycle 4 as i { s := Spoke(o, i * 90deg) }
}
",
    );
    let said: Vec<&String> = d.iter().filter(|m| m.starts_with("E004")).collect();
    assert_eq!(said.len(), 1, "one line, one mistake: {d:?}");
    assert!(said[0].contains("`phase`"), "{d:?}");
}

/// **A set is no group, and a group no set** (#191): a `group` formal reads members a named set
/// does not have, and a `set` formal applies what it is given as a set — so each refuses the
/// other at the call, not as a missing member far from it.  An instance of a set family is both:
/// a set, and an instance carrying its numbers (`spatial_lang`'s `s.r`).
#[test]
fn a_set_and_a_group_fill_only_their_own_formals() {
    let base = "unit mm\nuse std\nuse std.sets\n\
        component Reads(p: point, dims: group) {\n  p distance(dims.r) dims.at\n}\n\
        component On(p: point, s: set) gives (p: point) {\n  p in boundary(s)\n}\n\
        c := point hint((0, 0, 0))\nfix((0, 0, 0)) c\n\
        p := point hint((3, 4, 1))\n\
        ball := { q | q distance(5) c }\n\
        sphere := std.sets.Sphere(c, r: 5)\n\
        dims := {r: 5mm, at: c}\n";
    crate::common::refused(&format!("{base}Reads(p, ball)\n"), "E103", "wants a group", "ball");
    crate::common::refused(&format!("{base}On(p, dims)\n"), "E103", "wants a set", "dims");
    crate::common::refused(&format!("{base}On(p, 5mm)\n"), "E103", "wants a set", "5mm");
    // a set's surface is no set a formal takes yet (§4.1)
    crate::common::refused(&format!("{base}On(p, boundary(ball))\n"), "E103", "wants a set",
                           "boundary(ball)");
    crate::common::refused(&format!("{base}On(p)\n"), "E103", "missing set argument `s`", "On(p)");
    // and an entity left out is said at the call too, not where the body reads it — nor nowhere,
    // as it was for a set family's instance nothing uses: only a number is left an unknown
    crate::common::refused(&format!("{base}On(s: ball)\n"), "E103", "missing point argument `p`",
                           "On(s: ball)");
    crate::common::refused(&format!("{base}lone := std.sets.Sphere(r: 5)\n"), "E103",
                           "missing point argument `center`", "lone := std.sets.Sphere(r: 5)");
    // each takes its own — the set named, or a family's instance — and an instance of a family
    // a group as well
    for call in ["Reads(p, dims)", "On(p, ball)", "On(p, sphere)"] {
        let src = format!("{base}{call}\n");
        let (prog, errs, linked) = gcs_core::library::parse_linked(&src);
        assert!(errs.is_empty() && linked.is_empty(), "{errs:?} {linked:?}");
        let e = gcs_core::program::elaborate(&prog);
        let other = crate::common::other_errors(&e);
        assert!(other.is_empty(), "{call}: {:?}",
                other.iter().map(|d| &d.message).collect::<Vec<_>>());
        let p = crate::common::ent(&e, "p").i();
        let mut sk = e.sketch;
        assert!(gcs_core::solve::solve(&mut sk, gcs_core::solve::SolveOpts::default()).success);
        let at = sk.world_point(p);
        let r = (at[0] * at[0] + at[1] * at[1] + at[2] * at[2]).sqrt();
        assert!((r - 5.0).abs() < 1e-9, "{call}: {r}");
    }
}
