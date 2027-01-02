//! Seeds that read geometry (§6.4): `hint((k.center.x + k.r, pin.y))` reads the *seeds* of
//! the scalars it names, `hint(at: pin)` and `hint(at: k, bearing: b)` name a place outright, and a
//! seed inside a child slot is settled over a component's parameters like any other.  A seed is
//! where a solve begins and nothing more, so none of this changes what a document says.

use gcs_core::edit;
use gcs_core::program::{elaborate, Elaborated};
use crate::common::{parse, parsed::read};

fn refused(src: &str, needle: &str) {
    let (prog, errs) = parse(src);
    assert!(errs.is_empty(), "does not parse: {errs:?}\n{src}");
    let e = elaborate(&prog);
    assert!(
        e.errors().any(|d| d.message.contains(needle)),
        "expected `{needle}`\n{}",
        e.diags.iter().map(|d| d.message.clone()).collect::<Vec<_>>().join("\n")
    );
}

fn xy(e: &Elaborated, name: &str) -> (f64, f64) {
    // `q[1]` is copy 1 of a block's `q`, which the map calls `#<stmt>.1.q`
    let r = match name.split_once('[') {
        Some((leaf, k)) => {
            let tail = format!(".{}.{leaf}", k.trim_end_matches(']'));
            *e.map
                .names
                .iter()
                .find(|(_, ns)| ns.iter().any(|n| n.ends_with(&tail)))
                .map(|(r, _)| r)
                .unwrap_or_else(|| panic!("no `{name}`"))
        }
        None => e.map.ent_named(name).unwrap_or_else(|| panic!("no `{name}`")),
    };
    e.sketch.point_xy(r.i())
}

#[test]
fn a_seed_reads_the_seed_of_what_it_names() {
    let e = read(
        "\
use std
in std.front {
a := point hint((5, 1))
k := circle(center: a) hint(r: 4)
b := point hint((a.x + 10mm, k.r))
c := point hint(at: a)
d := point hint(at: k, bearing: 90deg)
e := point hint((k.center.x + k.r, 0))
l := line(hint((a.x, 1)), hint((a.x + 1mm, 1)))
}
",
    );
    assert_eq!(xy(&e, "b"), (15.0, 4.0));
    assert_eq!(xy(&e, "c"), (5.0, 1.0));
    let (dx, dy) = xy(&e, "d");
    assert!((dx - 5.0).abs() < 1e-9 && (dy - 5.0).abs() < 1e-9, "{dx} {dy}");
    assert_eq!(xy(&e, "e"), (9.0, 0.0));
    assert_eq!(xy(&e, "l.p2"), (6.0, 1.0));
}

#[test]
fn a_component_seeds_from_its_formals_geometry() {
    let e = read(
        "\
use std
component Off(p: point, d: Length) {
q := point hint((p.x + d, p.y))
s := line(p, hint((p.x + d / 2, p.y + d)))
p level(v) q
p distance(d, along: u) q
p distance(d / 2, along: u) s.p2
p distance(d, along: v) s.p2
}
in std.front {
a := point hint((10, 20))
o := Off(a, d: 6)
}
",
    );
    assert_eq!(xy(&e, "o.q"), (16.0, 20.0));
    assert_eq!(xy(&e, "o.s.p2"), (13.0, 26.0));
}

#[test]
fn a_component_receives_the_files_values_explicitly() {
    let e = read(
        "\
use std
w := 30
component Bar(a: point, w: Length) gives (w: Length) {
h := w / 2
b := point hint((a.x + w, a.y + h))
l := line(a, b)
a distance(w, along: u) b
a distance(h, along: v) b
}
in std.front {
o := point hint((0, 0))
r := Bar(o, w: w)
}
",
    );
    assert_eq!(xy(&e, "r.b"), (30.0, 15.0));
    // the caller may choose a different value
    let e = read(
        "\
use std
w := 30
component Bar(a: point, w: Length) gives (w: Length) {
b := point hint((a.x + w, a.y))
a level(v) b
a distance(w, along: u) b
}
in std.front {
o := point hint((0, 0))
r := Bar(o, w: 7)
}
",
    );
    assert_eq!(xy(&e, "r.b"), (7.0, 0.0));
}

#[test]
fn a_geometric_seed_follows_the_scope_it_was_written_in() {
    // the tangent span: its seeds name the circles it is written over, through the formals
    let e = read(
        "\
unit mm
use std
component Span(k1: circle, k2: circle, side: Scalar) gives (a: point, b: point) {
a := point hint(at: k1, bearing: atan2(k2.center.y - k1.center.y, k2.center.x - k1.center.x) + side * 90deg)
b := point hint(at: k2, bearing: atan2(k2.center.y - k1.center.y, k2.center.x - k1.center.x) + side * 90deg)
s := line(a, b)
a in k1
b in k2
s tangent k1
s tangent k2
}
in std.front {
o := point hint((0, 0))
c := point hint((100, 0))
k1 := circle(center: o) hint(r: 10)
k2 := circle(center: c) hint(r: 20)
up := Span(k1, k2, side: 1)
dn := Span(k1, k2, side: -1)
}
",
    );
    let (ax, ay) = xy(&e, "up.a");
    assert!((ax - 0.0).abs() < 1e-9 && (ay - 10.0).abs() < 1e-9, "{ax} {ay}");
    let (bx, by) = xy(&e, "dn.b");
    assert!((bx - 100.0).abs() < 1e-9 && (by + 20.0).abs() < 1e-9, "{bx} {by}");
    // and inside a block, a copy's own
    let e = read(
        "repeat 2 as i {\n\
           p := point hint((i * 10, 0))\n\
           q := point hint((p.x + 1mm, p.y))\n\
         }\n",
    );
    assert_eq!(xy(&e, "q[1]"), (11.0, 0.0));
}

#[test]
fn a_seed_that_reads_geometry_is_never_written_back() {
    let src = "use std\nin std.front {\na := point hint((5, 1))\nb := point hint((a.x + 10mm, 2))\nc := point hint(at: a)\na distance(3) b\n}\n";
    let e = read(src);
    let mut sk = e.sketch.clone();
    gcs_core::solve::solve(&mut sk, Default::default());
    let out = edit::commit_seeds(&e, &sk, &e.program);
    // `b`'s x is an expression and `c` is a place: neither is spliced; only the moved numbers are
    assert!(out.text.contains("hint((a.x + 10mm, "), "{}", out.text);
    assert!(out.text.contains("c := point hint(at: a)"), "{}", out.text);
}

/// **A seed is written back in the unit it was written in** (#135): `100mm` is a literal, which a
/// solve writes over as it does `100`, whatever the document's unit, in every place a seed may
/// stand — a declaration's clause, a child slot, an unknown's.  One a solve did not move keeps its
/// spelling, a clause that left a coordinate out is written out with the units it had, and
/// arithmetic is the author's still.
#[test]
fn a_seed_is_written_back_in_its_own_unit() {
    let src = "unit in\nuse std\nparam k: Length hint(4mm)\nparam t: Angle hint(0.5rad)\n\
in std.front {\n\
a := point hint((0mm, 0in))\n\
fix((0, 0)) a\n\
p := point hint((100mm, 0mm))\n\
q := point hint((3/16\", 1' 6\"))\n\
r := point hint((1in + 0mm, 5mm))\n\
s := point hint(x: 5mm)\n\
l := line(hint((1cm, 2)), hint(x: 10mm))\n\
c := circle(center: a) hint(r: 50.8mm)\n\
}\n";
    let e = read(src);
    let mut sk = e.sketch.clone();
    let mut put = |name: &str, at: [f64; 2]| {
        let i = e.map.ent_named(name).unwrap().i();
        for (p, v) in sk.point_params(i).into_iter().zip(at) {
            sk.params[p as usize].value = v;
        }
    };
    put("p", [2.0, -1.0]);
    put("q", [3.0 / 16.0, 17.25]);
    put("r", [4.0, 3.0]);
    put("s", [3.0, 4.0]);
    put("l.p1", [2.0, 3.0]);
    put("l.p2", [1.0, 5.0]);
    let r = sk.own_params(e.map.ent_named("c").unwrap())[0];
    sk.params[r as usize].value = 3.0;
    let out = edit::commit_seeds(&e, &sk, &e.program).text;
    for want in ["p := point hint((50.8mm, -25.4mm))",
                 // the x is where it was, and the y in the smaller of its two units
                 "q := point hint((3/16\", 17.25\"))",
                 // an expression is left alone beside a literal that is not
                 "r := point hint((1in + 0mm, 76.2mm))",
                 "s := point hint((76.2mm, 4))",
                 "l := line(hint((5.08cm, 3)), hint((25.4mm, 5)))",
                 "c := circle(center: a) hint(r: 76.2mm)",
                 "param k: Length hint(4mm)", "param t: Angle hint(0.5rad)"] {
        assert!(out.contains(want), "expected `{want}`:\n{out}");
    }
    // what is written reads as where the solve left it, and committing it again says the same
    let again = read(&out);
    for (name, want) in [("p", (2.0, -1.0)), ("q", (3.0 / 16.0, 17.25)), ("l.p1", (2.0, 3.0))] {
        let (x, y) = xy(&again, name);
        assert!((x - want.0).abs() < 1e-12 && (y - want.1).abs() < 1e-12, "{name} {x} {y}");
    }
    assert_eq!(edit::commit_seeds(&again, &again.sketch, &again.program).text, out);
}

/// And the unknowns a solve answers for, a length and an angle, each in its own unit (#135).
#[test]
fn an_unknowns_seed_is_written_back_in_its_own_unit() {
    let src = "unit mm\nuse std\nparam k: Length hint(1in)\nparam t: Angle hint(0.5rad)\n\
in std.front {\n\
a := point\nfix((0, 0)) a\n\
b := point hint((30mm, 1mm))\nfix((50.8, 0)) b\na distance(k) b\n\
c := point hint((1mm, 30mm))\nfix((0, 10)) c\n\
line(a, b) angle(t) line(a, c)\n}\n";
    let e = read(src);
    let mut sk = e.sketch.clone();
    assert!(gcs_core::solve::solve(&mut sk, Default::default()).success);
    let out = edit::commit_seeds(&e, &sk, &e.program).text;
    let seed = |from: &str, unit: &str| -> f64 {
        let at = out.split_once(from).unwrap_or_else(|| panic!("no `{from}`:\n{out}")).1;
        at.split_once(unit).unwrap().0.parse().unwrap_or_else(|_| panic!("not in {unit}:\n{out}"))
    };
    assert!((seed("param k: Length hint(", "in)") - 2.0).abs() < 1e-9, "{out}");
    assert!((seed("param t: Angle hint(", "rad)") - std::f64::consts::FRAC_PI_2).abs() < 1e-9,
            "{out}");
}

/// **A place is a step from a point** (§6.4): `toward:` a point, `by:` of the way (all of it
/// unsaid), `turn:`ed about the start — or `along:` a line's run in place of `toward:`.  A
/// midpoint, a reflection, an extension and a quarter turn are each one clause, read off the
/// seeds of what they name in statement order, as every other place is; the printer spells the
/// clause back as it was read, and a commit never writes one back.
#[test]
fn a_place_is_a_step_from_a_point() {
    let src = "\
use std
in std.front {
a := point hint((10, 0))
b := point hint((30, 0))
l := line(a, b)
mid := point hint(at: a, toward: b, by: 0.5)
back := point hint(at: a, toward: b, by: -1)
up := point hint(at: a, toward: b, turn: 90deg)
on := point hint(at: mid, along: l, by: 2, turn: -90deg)
a distance(20) b
}
";
    let e = read(src);
    for (name, want) in [("mid", (20.0, 0.0)), ("back", (-10.0, 0.0)), ("up", (10.0, 20.0)),
                         ("on", (20.0, -40.0))] {
        let (x, y) = xy(&e, name);
        assert!((x - want.0).abs() < 1e-9 && (y - want.1).abs() < 1e-9, "{name}: {x} {y}");
    }
    let (prog, errs) = parse("\
use std
in std.front {
q := point hint(at: a, toward: b.p2, by: 0.5, turn: 90deg)
r := point hint(at: a, along: l, by: -2)
}
");
    assert!(errs.is_empty(), "{errs:?}");
    let printed: Vec<String> = prog.root().body.iter().map(|st| {
        let mut out = String::new();
        gcs_core::syntax::write_stmt_to(&mut out, &st.kind).unwrap();
        out.split_whitespace().collect::<Vec<_>>().join(" ")
    }).collect();
    assert_eq!(printed, ["q := point hint(at: a, toward: b.p2, by: 0.5, turn: 90deg)",
                         "r := point hint(at: a, along: l, by: -2)"]);
    let mut sk = e.sketch.clone();
    gcs_core::solve::solve(&mut sk, Default::default());
    let out = edit::commit_seeds(&e, &sk, &e.program);
    assert!(out.text.contains("mid := point hint(at: a, toward: b, by: 0.5)"), "{}", out.text);
    let a = "use std\nin std.front {\na := point hint((0, 0))\nl := line(a, a)\n}\n";
    for (clause, want) in [
        ("hint(at: a, by: 0.5)", "need `toward:` or `along:`"),
        ("hint(toward: a)", "`toward:` says where from a place"),
        ("hint(at: a, toward: a, along: l)", "one or the other"),
        ("hint(at: a, toward: a, bearing: 3)", "one or the other"),
    ] {
        let (_, errs) = parse(&format!("{a}q := point {clause}\n"));
        let said: Vec<_> = errs.iter().map(|e| &e.message).collect();
        assert!(said.iter().any(|m| m.contains(want)), "expected `{want}` from {clause}: {said:?}");
    }
    let k = "use std\nin std.front {\na := point hint((0, 0))\nk := circle(center: a) hint(r: 3)\n}\n";
    refused(&format!("{k}q := point hint(at: k, toward: a)\n"), "a step starts at a point");
    refused(&format!("{k}q := point hint(at: a, toward: k)\n"), "toward a point, not a circle");
    refused(&format!("{k}q := point hint(at: a, along: a)\n"), "along a line, not a point");
}

/// **A place in another view is read in space** and projected into the seeded point's view,
/// which is what `project` says of the pair: a page point on the fold line of a view folded
/// square to the page starts at its own image there.  The memberships and the views' poses
/// that reading needs are worked out after the first settle, so the seeds are settled again in
/// statement order — a seed reading a projected one follows it — and the second settle's
/// findings replace the first's rather than doubling them.
#[test]
fn a_place_in_another_view_is_read_in_space() {
    let views = "use std\nside := plane(u: std.z, v: std.y)\nfix(origin == (0, 0, 0)) side\n\
         t := point hint((10, 0)) in std.front\n\
         p := point hint((7, 3)) in std.front\n";
    // the front is u = x, v = z, and `side` u = z, v = y: `p` at (7, 3) in the front is (3, 0)
    // in `side`, and a step from it toward `t` goes halfway
    let e = read(&format!("{views}q := point hint(at: p) in side\n\
         r := point hint(at: p, toward: t, by: 0.5) in side\n\
         s := point hint(at: r, toward: q, by: 2) in side\n\
         u := point hint(at: q) in std.front\n"));
    let wants = [("q", (3.0, 0.0)), ("r", (1.5, 0.0)), ("s", (4.5, 0.0)), ("u", (0.0, 3.0))];
    for (name, want) in wants {
        let (x, y) = xy(&e, name);
        assert!((x - want.0).abs() < 1e-9 && (y - want.1).abs() < 1e-9, "{name}: {x} {y}");
    }
    // the same findings as a document settled once, though these seeds were settled twice
    let findings = |src: String| {
        let (prog, errs) = parse(&src);
        assert!(errs.is_empty(), "{errs:?}");
        elaborate(&prog).errors().map(|d| d.message.clone()).collect::<Vec<_>>()
    };
    let bad = "in std.front {\nw := point hint((nobody.x, 0))\n}\n";
    let once = findings(format!("{views}q := point hint((3, 0)) in side\n{bad}"));
    assert!(!once.is_empty());
    assert_eq!(findings(format!("{views}q := point hint(at: p) in side\n{bad}")), once);
}

/// An arc's radius the source leaves unwritten is its centre to its start — and read once the
/// places are settled, since a centre seeded by one stands where it was placed only then.
#[test]
fn an_unwritten_arc_radius_reads_its_placed_centre() {
    let e = read("\
use std
in std.front {
a := point hint((0, 0))
b := point hint((20, 0))
s := point hint((0, 10))
f := point hint((20, 10))
c := point hint(at: a, toward: b, by: 0.5)
k := arc(center: c, start: s, end: f)
}
");
    let r = e.sketch.params[e.sketch.arcs[0].radius as usize].value;
    assert!((r - 200f64.sqrt()).abs() < 1e-9, "{r}");
}

#[test]
fn what_a_seed_may_read_is_checked() {
    refused("use std\nin std.front {\na := point hint((0, 0))\nb := point hint((a.z, 0))\n}\n", "has no `z`");
    refused("use std\nin std.front {\na := point hint((0, 0))\nb := point hint((nobody.x, 0))\n}\n", "no such entity");
    refused("use std\nin std.front {\na := point hint((0, 0))\nk := circle(center: a) hint(r: 3)\nd := point hint(at: k)\n}\n", "where on the edge");
    refused("use std\nin std.front {\na := point hint((0, 0))\nk := circle(center: a) hint(r: a.x)\nl := line(a, hint((1, 1))) hint(at: a)\n}\n", "only a point");
    // a `param` is not a seed: it feeds constraints, and a seed may not change what a document says
    refused("use std\nin std.front {\na := point hint((0, 0))\n}\nw := a.x + 3\n", "not a number here");
}

#[test]
fn a_geometry_read_is_a_length() {
    read("unit mm\nuse std\nin std.front {\na := point hint((5, 1))\nb := point hint((a.x + 10mm, 0))\n}\n");
    refused("unit mm\nuse std\nin std.front {\na := point hint((5, 1))\nb := point hint((a.x + 10, 0))\n}\n", "cannot be added");
    // and where the document names no unit too, since it is in millimetres ([0.93])
    read("use std\nin std.front {\na := point hint((5, 1))\nb := point hint((a.x + 10mm, 0))\n}\n");
    refused("use std\nin std.front {\na := point hint((5, 1))\nb := point hint((a.x + 10, 0))\n}\n", "cannot be added");
}

/// **A place is two keys of the one seed clause** (issue #47, item 2): `at:` and `bearing:`
/// beside `x`, `y` and `r`, in any order, and the printer spells the clause back as it was
/// read.  A clause naming a place carries no scalar, a bearing needs a place, `at:` names and
/// is not a pair, and the grammar the keys replaced says what it became — each refused where
/// it is written, since the mistake is the key's and not the declaration's.
#[test]
fn a_place_is_two_keys_of_the_seed_clause() {
    let e = read(
        "\
use std
in std.front {
a := point hint((5, 1))
k := circle(center: a) hint(r: 4)
d := point hint(bearing: 90deg, at: k)
}
",
    );
    let (dx, dy) = xy(&e, "d");
    assert!((dx - 5.0).abs() < 1e-9 && (dy - 5.0).abs() < 1e-9, "{dx} {dy}");
    // the printer's one spelling of the clause is the keyed one
    let (prog, errs) = parse("use std\nin std.front {\nd := point hint(at: k, bearing: 90deg)\nc := point hint(at: a.p1)\n}\n");
    assert!(errs.is_empty(), "{errs:?}");
    let printed: Vec<String> = prog
        .root()
        .body
        .iter()
        .map(|st| {
            let mut out = String::new();
            gcs_core::syntax::write_stmt_to(&mut out, &st.kind).unwrap();
            // the printer pads the kind to a column; the clause is what is under test
            out.split_whitespace().collect::<Vec<_>>().join(" ")
        })
        .collect();
    assert_eq!(printed, ["d := point hint(at: k, bearing: 90deg)", "c := point hint(at: a.p1)"]);
    for (src, want) in [
        ("a := point hint((0, 0))\nq := point hint(z: 3, at: a)\n", "carries no scalar"),
        ("r := point hint(bearing: 30)\n", "needs `at:`"),
        ("s := point hint(at: (3, 4))\n", "a point's own is `hint((x, y))`"),
        ("a := point hint((0, 0))\nq := point hint(at: a, at: a)\n", "written twice"),
    ] {
        let (_, errs) = parse(src);
        assert!(
            errs.iter().any(|e| e.message.contains(want)),
            "expected `{want}` from {src:?}, got {:?}",
            errs.iter().map(|e| &e.message).collect::<Vec<_>>()
        );
    }
    // `x:` and `y:` beside `at:` are a place in a plane, so a point is no place for them
    let (prog, _) = crate::common::parse(
        "use std\nin std.front {\na := point hint((0, 0))\nq := point hint(at: a, x: 3)\n}\n");
    let e = elaborate(&prog);
    assert!(e.errors().any(|d| d.message.contains("are a place in a plane")), "{:?}", e.diags);
}

/// **A held number is its own seed**: whatever a `fix` holds needs no `hint(…)` saying it again,
/// so a document with the hints and one without elaborate to the same numbers, bit for bit —
/// the places of a plane held off the origin, the axes it minted standing through it, an axis
/// held along a line whose ends are held, and a point held in that plane.
#[test]
fn a_fix_is_its_own_seed() {
    let with = "use std
P := plane hint(origin: (5, 40, -3))
fix(origin == (5, 40, -3)) P
fix(dir == (1, 0, 0)) P.u
fix(dir == (0, 0, 1)) P.v
in P {
  q := point hint((2, 9))
  fix((2, 9)) q
}
in std.front {
  a := point hint((10, 20))
  b := point hint((30, 25))
  fix((10, 20)) a
  fix((30, 25)) b
  l := line(a, b)
  m := line(a, hint((10, 40)))
}
Q := plane(u: l, v: m)
";
    let without = with.replace(" hint((5, 40, -3))", "")
        .replace(" hint((2, 9))", "")
        .replace(" hint((10, 20))", "")
        .replace(" hint((30, 25))", "");
    assert_ne!(with, without);
    let (a, b) = (read(with), read(&without));
    let values = |e: &Elaborated| e.sketch.params.iter().map(|p| (p.name.clone(), p.value, p.fixed))
        .collect::<Vec<_>>();
    assert_eq!(values(&a), values(&b));
}

/// Which way plane `p`'s axis `key` (`u` or `v`) runs, as seeded.
fn axis_dir(e: &Elaborated, p: &str, key: &str) -> [f64; 3] {
    let pl = &e.sketch.frames[e.map.ent_named(p).unwrap_or_else(|| panic!("no `{p}`")).i()];
    let a = if key == "u" { pl.u } else { pl.v };
    e.sketch.axes[a as usize].d.map(|q| e.sketch.params[q as usize].value)
}

fn along(got: [f64; 3], want: [f64; 3], what: &str) {
    assert!(got.iter().zip(want).all(|(g, w)| (g - w).abs() < 1e-9), "{what}: {got:?}, not {want:?}");
}

/// **A direction seed may name geometry** (§6.4, #252): `hint(dir: up)` is an axis's own way,
/// `hint(dir: g)` a line's from its start to its end where each stands in space (`g` drawn in
/// the front, read in space), `hint(dir: P.n)` a plane's normal, and `turn:` `about:` turns
/// one about another — so a plane standing square to a guide starts square to it.  The place
/// seed for directions: it reads seeds, and a commit never writes one back.
#[test]
fn a_plane_is_seeded_from_an_axis_and_a_line_in_another_view() {
    let guide = "use std\nin std.front {\n  a := point hint((0, 0))\n  b := point hint((0, 10))\n  \
                 g := line(a, b)\n}\n";
    // `g` runs up the front, world z; the plane square to it with its `v` along `std.y`
    let e = read(&format!("{guide}n := plane(u: hint(dir: std.y, turn: -90deg, about: g), \
                           v: hint(dir: std.y))\nm := plane(u: hint(dir: g), v: hint(dir: std.front.n))\n"));
    along(axis_dir(&e, "n", "u"), [1.0, 0.0, 0.0], "n.u, y turned back a quarter about z");
    along(axis_dir(&e, "n", "v"), [0.0, 1.0, 0.0], "n.v, along std.y");
    along(axis_dir(&e, "m", "u"), [0.0, 0.0, 1.0], "m.u, along g in space");
    along(axis_dir(&e, "m", "v"), [0.0, -1.0, 0.0], "m.v, the front's normal");
    // a line drawn in a plane the statements place is read once that plane is placed: `P`
    // starts turned off the side plane and is put on it, so `g` runs along z, not `P`'s seed
    let e = read("use std\nP := plane(u: hint(dir: (0.3, 0, 1)), v: hint(dir: (0, 1, 0.2)))\n\
                  P.origin coincident std.origin\nP.u parallel std.z\nP.v parallel std.y\n\
                  in P {\n  a := point hint((0, 0))\n  b := point hint((10, 0))\n  g := line(a, b)\n}\n\
                  m := plane(u: hint(dir: g))\n");
    let u = axis_dir(&e, "m", "u");
    assert!(u[0].abs() < 1e-9 && u[1].abs() < 1e-9 && (u[2].abs() - 1.0).abs() < 1e-9, "{u:?}");
    // a solve writes nothing back over a direction given as geometry
    let src = format!("{guide}in std.front {{\n  c := point hint((5, 10))\n  h := line(a, c)\n}}\n\
                       n := plane(v: hint(dir: h))\nn.v parallel std.z\n");
    let e = read(&src);
    let mut sk = e.sketch.clone();
    gcs_core::solve::solve(&mut sk, Default::default());
    let out = edit::commit_seeds(&e, &sk, &e.program);
    assert!(out.text.contains("n := plane(v: hint(dir: h))"), "{}", out.text);
    // though `n.v` stands along z, not along `h`
    let solved = axis_dir(&e, "n", "v");
    assert!((solved[2].abs() - 1.0).abs() < 1e-9, "{solved:?}");
    // what a direction may read is checked
    refused(&format!("{guide}n := plane(u: hint(dir: a))\n"), "not a point's");
    refused(&format!("{guide}n := plane(u: hint(dir: nobody))\n"), "nobody");
}

/// The keys of a direction given as geometry are checked where they are written.
#[test]
fn a_direction_seed_is_spelled_one_way() {
    let fails = |src: &str, needle: &str| {
        let (_, errs) = parse(src);
        assert!(errs.iter().any(|e| e.message.contains(needle)), "expected `{needle}`: {errs:?}");
    };
    fails("use std\nn := plane(u: hint(dir: std.y, turn: 90deg))\n", "both or neither");
    fails("use std\nn := plane(u: hint(dir: std.y, about: std.z))\n", "both or neither");
    fails("use std\nn := plane(u: hint(dir: std.y, dir.x: 1))\n", "carries no number");
    fails("use std\nn := plane(u: hint(dir: (1, 0, 0), turn: 90deg, about: std.z))\n", "turn a direction");
    fails("use std\nt := axis hint(dir: std.y)\n", "seeds a plane's axis");
    // and the printer spells it back as written
    let src = "use std\nn := plane(u: hint(dir: std.y, turn: -90deg, about: std.z), v: hint(dir: std.y))\n";
    let (mut prog, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let flat = gcs_core::syntax::render_flat(&mut prog).expect("prints");
    assert!(flat.contains("hint(dir: std.y, turn: -90deg, about: std.z)"), "{flat}");
}

/// The loft station probes (`docs/lofts/l0/stations/`, #243 L0): every station along a line,
/// the bottle's included — its rim drawn in the station's plane and in the front at once — solves
/// over the one library at DOF 0, L0's own `OnLine` seeding its plane from the guide and `up` (#252).
#[test]
fn every_line_station_solves_over_the_one_library() {
    let lofts = include_str!("../../../docs/lofts/l0/stations/lofts.sv");
    let stations = [
        ("bottle", include_str!("../../../docs/lofts/l0/stations/bottle.sv")),
        ("body", include_str!("../../../docs/lofts/l0/stations/reducer.sv")),
        ("blade", include_str!("../../../docs/lofts/l0/stations/blade.sv")),
        ("pyramid", include_str!("../../../docs/lofts/l0/stations/pyramid.sv")),
        ("transition", include_str!("../../../docs/lofts/l0/stations/square_to_circle.sv")),
        ("duct", include_str!("../../../docs/lofts/l0/stations/twisted_duct.sv")),
    ];
    for (name, src) in stations {
        let (mut prog, errs) = parse(src);
        assert!(errs.is_empty(), "{name}: {errs:?}");
        let linked = gcs_core::modules::link(&mut prog, &mut |m| {
            (m == "lofts").then(|| lofts.to_string()).or_else(|| gcs_core::library::resolve(m))
        });
        assert!(linked.is_empty(), "{name}: {linked:?}");
        let mut e = elaborate(&prog);
        assert!(e.ok(), "{name}: {:?}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
        let r = gcs_core::solve::solve(&mut e.sketch, Default::default());
        assert!(r.success, "{name}: {}", r.message);
        let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
        assert_eq!(d.dof, 0, "{name}");
        // the plane square to its guide, its `v` along `up` as the word says, not against it
        let pl = &e.sketch.frames[e.map.ent_named(&format!("{name}.st.n")).expect("st.n").i()];
        let v = e.sketch.axes[pl.v as usize].d.map(|q| e.sketch.params[q as usize].value);
        let up = if name == "bottle" { [0.0, 1.0, 0.0] } else { [0.0, 0.0, 1.0] };
        along(v, up, name);
    }
}

/// **A point nothing seeds, stated at a place on a path, starts there** ([0.334]): along a line, an
/// arc as it is said to turn, a spline, and a path that itself ends at such a point, stated below
/// what reads it. One on a line at no stated place starts where it was made.
#[test]
fn a_point_stated_on_a_path_starts_there() {
    let src = "use std\nin std.front {\n\
               a := point\nfix((10, 0)) a\nb := point\nfix((0, 10)) b\nc := point\nfix((0, 0)) c\n\
               far := point\nlast := line(c, far)\ntwice := point\ntwice in(t == 0.5) last\n\
               l := line(a, b)\non := point\non in(t == 0.25) l\n\
               far in(t == 0.5) l\n\
               k := arc(center: c, start: a, end: b)\nround := point\nround in(t == 0.25) k\n\
               w := arc(center: c, start: b, end: a, sense: cw)\nback := point\n\
               back in(t == 0.25) w\n\
               d := point\nfix((20, 0)) d\ns := spline(c, a, b, d)\nmid := point\n\
               mid in(t == 0.5) s\nany := point\nany in l\n\
               part := point\npart in(t in (0.25, 0.75)) l\n\
               bend := point\nbend in(t in (0.25, 0.75)) k\n}\n";
    let e = read(src);
    let near = |name: &str, x: f64, y: f64| {
        let p = xy(&e, name);
        assert!((p.0 - x).hypot(p.1 - y) < 1e-9, "{name} starts at {p:?}, not ({x}, {y})");
    };
    let turned = |deg: f64| { let t = deg.to_radians(); (10.0 * t.cos(), 10.0 * t.sin()) };
    near("on", 7.5, 2.5);
    near("far", 5.0, 5.0);
    near("twice", 2.5, 2.5);
    near("round", turned(22.5).0, turned(22.5).1);
    near("back", turned(67.5).0, turned(67.5).1);
    // the cubic over the four points at its middle: (0 + 3·10 + 3·0 + 20)/8, (0 + 0 + 3·10 + 0)/8
    near("mid", 6.25, 3.75);
    // on the path at no place said, or between two: where it was made
    for name in ["any", "part"] {
        let p = xy(&e, name);
        assert!((p.0 + p.1 - 10.0).abs() > 1e-6, "`{name}` is at no one place, and starts at {p:?}");
    }
    let p = xy(&e, "bend");
    assert!((p.0.hypot(p.1) - 10.0).abs() > 1e-6, "`bend` is at no one place, and starts at {p:?}");
}

/// **A point nothing seeds, stated by both its coordinates, starts there** ([0.391], #1723): the
/// numbers literals, named or worked out, written above the point or below, and one of them level.
/// By one coordinate alone, between two numbers, or at a number the drawing finds, it is at no one
/// place and starts where it was made; a seed of its own is kept.
#[test]
fn a_point_stated_by_its_coordinates_starts_there() {
    let e = read("unit mm\nuse std\nuse std.place (coords, on_u, on_v)\nw := 6mm\n\
                  param n: Length hint(9mm)\nin std.front {\n\
                  a := point\na coords(du: 3, dv: -4) std.front\n\
                  b coords(du: -w, dv: w / 4 + 1mm) std.front\nb := point\n\
                  c := point\nc on_u(d: 7) std.front\nd := point\nd on_v(d: -8) std.front\n\
                  half := point\nhalf distance(5, along: u) std.front\n\
                  within := point\nwithin distance(5, along: u) std.front\n\
                  within distance(>= 2, along: v) std.front\n\
                  found := point\nfound coords(du: 5, dv: n) std.front\n\
                  mine := point hint((1, 2))\nmine coords(du: 5, dv: 6) std.front\n}\n");
    for (name, at) in [("a", (3.0, -4.0)), ("b", (-6.0, 2.5)), ("c", (7.0, 0.0)), ("d", (0.0, -8.0)),
                       ("mine", (1.0, 2.0))] {
        let p = xy(&e, name);
        assert!((p.0 - at.0).hypot(p.1 - at.1) < 1e-12, "`{name}` starts at {p:?}, not {at:?}");
    }
    for name in ["half", "found"] {
        let p = xy(&e, name);
        assert!((p.0 - 5.0).abs() > 1e-6, "`{name}` is at no one place, and starts at {p:?}");
    }
    let p = xy(&e, "within");
    assert!((p.0 - 5.0).hypot(p.1 - 2.0) > 1e-6, "`within` starts at {p:?}");
}

/// `std.stations.OnArc` says its plane's `u` runs out from the arc's centre, which `parallel` does
/// not: it does because the point `u` is drawn to starts on the arc. Made anywhere, the solve
/// turned `u` in, and a section on it was drawn turned half round.
#[test]
fn a_station_on_an_arc_faces_out_from_its_centre() {
    for (s, deg) in [(0.1, 9.0), (0.5, 45.0), (0.9, 81.0f64)] {
        let mut e = read(&format!("use std\nuse std.stations\nin std.top {{\n\
            c := point\nfix((0, 0)) c\na := point\nfix((30, 0)) a\nb := point\nfix((0, 30)) b\n\
            g := arc(center: c, start: a, end: b)\n}}\n\
            st := std.stations.OnArc(g, up: std.z, s: {s})\n"));
        let r = gcs_core::solve::solve(&mut e.sketch, Default::default());
        assert!(r.success, "{}", r.message);
        let u = e.sketch.basis(e.map.ent_named("st.n").expect("the station's plane").i()).u;
        let out = deg.to_radians();
        assert!((u[0] - out.cos()).abs() + (u[1] - out.sin()).abs() < 1e-9, "at {s}: {u:?}");
    }
}

/// Where the one circle or arc `k` of a document drawn in the front view starts, its radius.
fn starts(body: &str) -> f64 {
    let e = read(&format!("unit mm\nuse std\n{body}\n"));
    e.sketch.radius_value(e.map.ent_named("k").expect("a `k`"))
}

/// **A stated radius is its own seed** (#1925): the drawing has a freedom left, and lands where it
/// does with the number written twice, to the bit, whichever of the two is written first.
#[test]
fn a_stated_radius_starts_there() {
    let lands = |seed: &str, radius_first: bool| {
        let (circle, radius) = (format!("k := circle(center: b){seed}\n"), "radius(25) k\n");
        let (one, two) = if radius_first { (radius, "") } else { ("", radius) };
        let e = read(&format!("unit mm\nuse std\nin std.front {{\na := fix((0, 0)) point\n\
            b := point hint((40, 0))\n{one}{circle}p := point hint((20, 5))\nl := line(a, p)\n\
            {two}l tangent k\np in k\na distance(60) b\n}}\n"));
        assert_eq!(e.sketch.radius_value(e.map.ent_named("k").unwrap()), 25.0);
        let mut sk = e.sketch.clone();
        assert!(gcs_core::solve::solve(&mut sk, Default::default()).success);
        sk.point_xy(e.map.ent_named("p").unwrap().i())
    };
    let twice = lands(" hint(r: 25)", false);
    assert!((twice.0 - 50.7629).abs() < 1e-4 && (twice.1 - 19.9532).abs() < 1e-4, "{twice:?}");
    assert_eq!(lands("", false), twice);
    assert_eq!(lands("", true), twice);
}

/// The number is read as a seed is: over constants, a component's numbers and the seeds of the
/// unknowns it names, in the unit it is written in.  An unknown nothing seeds says nothing.
#[test]
fn a_stated_radius_is_read_over_seeds() {
    let front = |stated: &str| starts(&format!("w := 8mm\nparam m: Length hint(3)\n\
        param n: Length\nin std.front {{\nk := circle(center: hint((0, 0)))\n{stated}\n}}"));
    assert_eq!(front("radius(2 * w + 1mm) k"), 17.0);
    assert!((front("radius(1in) k") - 25.4).abs() < 1e-12);
    assert_eq!(front("radius(2 * m + 1mm) k"), 7.0);
    assert_eq!(front("radius(n) k"), 1.0);
    // a component's number, and a word of the document that states one
    let e = read("unit mm\nuse std\ncomponent Hole(o: point, d: Length) {\n\
        rim := circle(center: o)\nrim across(d) o\n}\n\
        k across(d) o := { radius(d / 2) k }\n\
        in std.front {\no := fix((0, 0)) point\n}\nh := Hole(o, d: 12mm)\n");
    assert_eq!(e.sketch.radius_value(e.map.ent_named("h.rim").unwrap()), 6.0);
}

/// Only an equation says what the radius is: a hint written wins, a bound and a claim seed
/// nothing, and of two that differ (a conflict) the first said starts it.
#[test]
fn only_an_equation_seeds_a_radius() {
    let front = |seed: &str, stated: &str| starts(&format!(
        "in std.front {{\nk := circle(center: hint((0, 0))){seed}\n{stated}\n}}"));
    assert_eq!(front(" hint(r: 10)", "radius(25) k"), 10.0);
    assert_eq!(front("", "claim radius(25) k"), 1.0);
    assert_eq!(front("", "radius(>= 25mm) k"), 1.0);
    assert_eq!(front("", "radius(<= 25mm) k"), 1.0);
    assert_eq!(front("", "radius(25) k\nradius(30) k"), 25.0);
    // but a claim's witness is solved by what its block states of it
    assert_eq!(starts("in std.front {\no := fix((0, 0)) point\nclaim {\n\
        k := circle(center: o)\nradius(25) k\n}\n}"), 25.0);
}

/// **An arc drawn through places starts through them, and one that is not at the radius stated.**
/// Its centre and its start say a radius where each has a place: read at its seeds, the arc then
/// passes through its own start, which a solid over it is built on.  Where one of the two has
/// none, or both are one place, the stated one is all there is.
#[test]
fn an_arc_with_no_places_starts_at_its_stated_radius() {
    let arc = |kids: &str| starts(&format!("in std.front {{\nk := arc({kids})\nradius(25) k\n}}"));
    assert_eq!(arc("center: hint((0, 0)), start: hint((10, 0)), end: hint((0, 10))"), 10.0);
    assert_eq!(arc("center: hint((0, 0)), end: hint((0, 10))"), 25.0);
    assert_eq!(arc("start: hint((10, 0)), end: hint((0, 10))"), 25.0);
    assert_eq!(arc("center: hint((0, 0)), start: hint((0, 0)), end: hint((0, 10))"), 25.0);
}

/// A place read off a stated radius reads it, wherever each is written.
#[test]
fn a_seed_reads_a_stated_radius() {
    let e = read("unit mm\nuse std\nin std.front {\no := point hint((5, 0))\n\
        q := point hint((k.center.x + k.r, 0))\nk := circle(center: o)\nradius(25) k\n}\n");
    assert_eq!(xy(&e, "q"), (30.0, 0.0));
}

/// A `ring`'s copies start at the radius its body states, as their representative does.
#[test]
fn a_rings_circles_start_at_the_radius_stated() {
    let e = read("unit mm\nuse std\nin std.front {\no := fix((0, 0)) point\n\
        ring 5 about o {\nc := point hint((40, 0))\nh := circle(center: c)\nradius(6) h\n}\n}\n");
    assert_eq!(e.sketch.circles.len(), 5);
    for i in 0..5 {
        assert_eq!(e.sketch.radius_value(gcs_core::model::EntRef::circle(i)), 6.0, "copy {i}");
    }
}
