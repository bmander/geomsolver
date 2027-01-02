//! Numbers and statements that used to be accepted and should not have been (issue #43), and
//! two mistakes that used to be reported four ways.

use gcs_core::solve::{solve, SolveOpts};
use crate::common::lenient::read;

/// #43.12 — a point-to-point distance and a radius are magnitudes: their kernels square the
/// sign away, so a negative literal quietly meant the positive and the drawing showed a circle
/// the document did not describe.  The signed dimensions keep their sign.
#[test]
fn a_negative_magnitude_is_refused_and_a_signed_dimension_is_not() {
    let (_, d) = read("use std\nin std.front {\no := point\nc := circle(center: o) hint(r: 20)\nradius(-20) c\nfix((0, 0)) o\n}\n");
    assert!(d.iter().any(|m| m.starts_with("E040") && m.contains("radius is a magnitude")), "{d:?}");
    let (_, d) = read("use std\nin std.front {\na := point hint((0, 0))\nb := point hint((40, 0))\na distance(-40) b\n}\n");
    assert!(d.iter().any(|m| m.starts_with("E040") && m.contains("distance is a magnitude")), "{d:?}");
    // the run is signed from the first point to the second, and −40 is a statement
    let (e, d) = read("use std\nin std.front {\na := point\nb := point hint((-40, 0))\na distance(-40, along: u) b\nfix((0, 0)) a\n}\n");
    assert!(d.is_empty(), "{d:?}");
    let mut sk = e.sketch;
    assert!(solve(&mut sk, SolveOpts::default()).success);
    assert!((sk.point_xy(1).0 + 40.0).abs() < 1e-9);
    // and the app's own write path says the same
    let (e, _) = read("use std\nin std.front {\no := point hint((0, 0))\nc := circle(center: o) hint(r: 20)\nradius(20) c\n}\n");
    let mut sk = e.sketch;
    let id = sk.user_constraints()[0].id;
    assert!(gcs_core::expr::set_dimension(&mut sk, id, "r", "-5").is_err());
    assert!(gcs_core::expr::set_dimension(&mut sk, id, "r", "5").is_ok());
}

/// An arc's length is a magnitude like a radius, refused negative where it is written, and a
/// circle has none to state this way; `angle`'s parentheses hold one number or the pair of lines
/// of the angle it equals — two numbers there are a mistake, said at the first rather than the
/// second being dropped, and a point in the pair is not a line.
#[test]
fn an_arc_length_and_an_angle_pair_refuse_what_they_cannot_mean() {
    const ARC: &str = "\
use std
in std.front {
o := point
s := point hint((10, 0))
e := point hint((0, 10))
a := arc(o, s, e)
fix((0, 0)) o
}
";
    let (_, d) = read(&format!("{ARC}length(-5) a\n"));
    assert!(d.iter().any(|m| m.starts_with("E040") && m.contains("length is a magnitude")), "{d:?}");
    assert!(read(&format!("{ARC}length(5) a\n")).1.is_empty());
    let (_, d) = read("use std\nin std.front {\no := point hint((0, 0))\nc := circle(center: o) hint(r: 5)\nlength(10) c\n}\n");
    assert!(d.iter().any(|m| m.contains("`length` does not apply to a circle")), "{d:?}");
    // a line has one too since #269: the distance between its ends, which `distance` said
    let (_, d) = read("use std\nin std.front {\na := point hint((0, 0))\nb := point hint((5, 0))\nl := line(a, b)\nlength(10) l\n}\n");
    assert!(d.is_empty(), "{d:?}");
    const PAIR: &str = "\
use std
in std.front {
a := point hint((0, 0))
b := point hint((10, 0))
c := point hint((0, 10))
ab := line(a, b)
ac := line(a, c)
}
";
    let (_, d) = read(&format!("{PAIR}ab angle(30, 40) ac\n"));
    assert!(d.iter().any(|m| m.contains("`angle` takes one number, or the two lines")), "{d:?}");
    let (_, d) = read(&format!("{PAIR}ab angle(ab, ac, sense: left) ac\n"));
    assert!(d.iter().any(|m| m == "E040: `sense` is `ccw` or `cw`, not `left`"), "{d:?}");
    let (_, d) = read(&format!("{PAIR}ab angle(a, ac) ac\n"));
    assert!(!d.is_empty(), "a point in the pair is refused");
}

/// #43.13 — a second `param w` is the E001 a second `w := point` is, and the first stands.
#[test]
fn a_param_declared_twice_is_an_error() {
    let (e, d) = read("use std\nw := 60\nw := 80\nin std.front {\na := point\nb := point hint((40, 0))\na distance(w) b\nfix((0, 0)) a\n}\n");
    assert!(d.iter().any(|m| m.starts_with("E001") && m.contains("`w` is declared twice")), "{d:?}");
    assert!(!e.ok());
    // one per body: a component may have its own
    let (e, d) = read("use std\nw := 60\ncomponent C() \
        gives (w: Length) { w := 5\n p := point hint((w, 0))\n fix((w, 0)) p }\nin std.front {\nc := C()\n}\n");
    assert!(d.is_empty() && e.ok(), "{d:?}");
}

/// #45.1 — a body is a set (spec P2): a `param` may read one declared below it, at the top
/// level, inside a block and inside a component alike.
#[test]
fn a_param_may_read_one_declared_below_it() {
    let (e, d) = read("use std\nuse std.place (horizontal, vertical)\nh := w / 2\nw := 60\nin std.front {\na := point\nb := point hint((w, 0))\na horizontal b\na distance(w) b\nc := point hint((0, h))\na vertical c\na distance(h) c\nfix((0, 0)) a\n}\n");
    assert!(d.is_empty() && e.ok(), "{d:?}");
    let mut sk = e.sketch;
    assert!(solve(&mut sk, SolveOpts::default()).success);
    assert!((sk.point_xy(1).0 - 60.0).abs() < 1e-9);
    assert!((sk.point_xy(2).1 - 30.0).abs() < 1e-9);
    // a block's param reads the binder and a param of the enclosing body written after the
    // block; a component's reads its formal and a sibling written below
    let (e, d) = read("use std\nin std.front {\nrepeat 2 as i {\n p := point hint((k, 0))\n k := base + i * 10\n}\n}\nbase := 5\ncomponent C(n: Int) {\n half := whole / 2\n whole := n * 2\n q := point hint((half, whole))\n fix((half, whole)) q\n}\nin std.front {\nc := C(n: 4)\n}\n");
    assert!(d.is_empty() && e.ok(), "{d:?}");
    let sk = e.sketch;
    assert!((sk.point_xy(0).0 - 5.0).abs() < 1e-9 && (sk.point_xy(1).0 - 15.0).abs() < 1e-9);
    assert!((sk.point_xy(2).0 - 4.0).abs() < 1e-9 && (sk.point_xy(2).1 - 8.0).abs() < 1e-9);
}

/// #45.2 — an index is an expression over the numbers in scope, at the top level as inside a
/// block: `p[n - 1]` reads the `param n`, wherever the statement stands.
#[test]
fn a_top_level_index_reads_a_param() {
    let (e, d) = read("p[n - 1] distance(10) p[0]\nn := 4\ncycle n as i {\n p := point hint((40 * cos(i * 90), 40 * sin(i * 90)))\n}\nfix(x == 40, y == 0) p[0]\np[n / 2] distance(k) p[1]\nk := 30\n");
    assert!(d.is_empty() && e.ok(), "{d:?}");
    let mut sk = e.sketch;
    assert!(solve(&mut sk, SolveOpts::default()).success);
    // p[3] is 10 from p[0], and p[2] is 30 from p[1]
    let (x0, y0) = sk.point_xy(0);
    let (x3, y3) = sk.point_xy(3);
    assert!(((x3 - x0).hypot(y3 - y0) - 10.0).abs() < 1e-6);
    let (x1, y1) = sk.point_xy(1);
    let (x2, y2) = sk.point_xy(2);
    assert!(((x2 - x1).hypot(y2 - y1) - 30.0).abs() < 1e-6);
    // an index past the copies is still nothing
    let (e, d) = read("n := 4\ncycle n {\n p := point\n}\nfix((0, 0)) p[n]\n");
    assert!(!e.ok() && d.iter().any(|m| m.contains("no such entity: `p[n]`")), "{d:?}");
}

/// #45.1 — a `param` defined in terms of itself, through however many others, is the cyclic
/// definitional dependency spec §11 names E041; and one that fails is reported once, where it
/// is written, not again at every param that reads it.
#[test]
fn a_cyclic_param_is_e041_and_a_failed_one_is_reported_once() {
    let (e, d) = read("use std\na := b + 1\nb := c * 2\nc := a\nd := d\ne := 60\nin std.front {\np := point\nfix((e, 0)) p\n}\n");
    assert!(!e.ok());
    let cycles: Vec<&String> = d.iter().filter(|m| m.starts_with("E041")).collect();
    assert_eq!(cycles.len(), 4, "{d:?}");
    assert!(cycles.iter().any(|m| m.contains("`a` is defined in terms of itself, through `b`")), "{d:?}");
    assert!(cycles.iter().any(|m| m.contains("`d` is defined in terms of itself") && !m.contains("through")), "{d:?}");
    // `e` is not in the cycle and is worked out
    assert!((e.sketch.point_xy(0).0 - 60.0).abs() < 1e-9);
    // `h` reads a `w` whose definition failed: the one error is at `w`
    let (_, d) = read("use std\nw := nosuch * 2\nh := w / 2\nin std.front {\na := point\nfix((0, 0)) a\n}\n");
    assert_eq!(d.len(), 1, "{d:?}");
    // and what failed is the name nothing declares, said as one (#824)
    assert!(d[0].starts_with("E101") && d[0].contains("`w`: no such entity: `nosuch`"), "{d:?}");
}

/// A document of a component `Spot` whose body is `body`, called with `call`.
fn spot(body: &str, call: &str, after: &str) -> String {
    format!("unit mm\nuse std\nuse std.place (horizontal, vertical)\nrows := [10mm, 20mm]\n\
        component Inner(a: point, z: Length) {{\n  fix((z, z)) a\n}}\n\
        component Spot(w: Length) \
            gives (h: Length, w: Length) {{\n  h := w / 2\n  in std.top {{\n    p := point\n    \
        q := point hint((5mm, 5mm))\n    fix((0mm, 0mm)) p\n    {body}\n  }}\n}}\n\
        s := {call}\n{after}")
}

/// **An argument that is no number is said once, at the call** (#1854): the formal is no unknown
/// of the drawing, so nothing in the body that reads it, or a value worked out from it, says a
/// thing — nor what is read of the instance from outside, above the call or below it.
#[test]
fn an_argument_that_is_no_number_is_said_once_at_the_call() {
    let bad = "Spot(w: rows[0])";
    let only = |src: &str, code: &str, says: &str| {
        let (e, d) = read(src);
        assert!(!e.ok(), "{src}");
        assert_eq!(d.len(), 1, "{d:?}\n{src}");
        assert!(d[0].starts_with(code) && d[0].contains(says), "{d:?}\n{src}");
    };
    for body in [
        "fix((w, 0mm)) q", "fix((h, w)) q", "fix((2 * w + 1mm, h)) q", "p distance(w) q",
        "p distance(h + 1mm) q", "p distance(<= w) q",
        "g := {a: w, b: 2 * h}\n    fix((g.a, g.b)) q",
        "i := Inner(q, z: w)", "i := Inner(q, z: 2 * h)", "r := point hint((w, h))",
        "when w > 5mm {\n      fix((1mm, 0mm)) q\n    }",
        "when w > 5mm {\n      r := point\n    }\n    r distance(3mm) q",
        "fix((if(w > 5mm, 1mm, 2mm), 0mm)) q", "p distance(if(h > 5mm, 1mm, 2mm)) q",
        "claim w > 5mm", "claim distance(p, q) > h", "repeat w / 1mm {\n      r := point\n    }",
    ] {
        only(&spot(body, bad, ""), "E103", "`w`: unexpected `[`");
    }
    // each way an argument is no number, its own words and no more
    for (call, says) in [
        ("Spot(w: 30deg)", "`w` is Length, and this is Angle"),
        ("Spot(w: nosuch)", "`w`: `nosuch` is not a number here"),
        ("Spot(w: std.top)", "`w`: `std.top` is not a number here"),
        ("Spot(w: {a: 1mm})", "`w` takes no group"),
    ] {
        only(&spot("fix((w, h)) q", call, ""), "E103", says);
    }
    // read from outside, and by a call of what a call was given
    let after = "t := s.w * 2\nin std.top {\n  z := point\n  fix((t, s.h)) z\n  o := point\n  \
                 z distance(s.w) o\n}\nclaim s.w > 1mm\nu := Spot(w: s.w)\n";
    only(&spot("fix((w, h)) q", bad, after), "E103", "`w`: unexpected `[`");
    let above = spot("fix((w, h)) q", bad, "").replace("\ns := ", "\nt := s.h + 1mm\n\
        in std.top {\n  z := point\n  fix((t, s.w)) z\n}\ns := ");
    only(&above, "E103", "`w`: unexpected `[`");
    // a default that is none is said at the default
    let default = spot("fix((w, h)) q", "Spot()", "")
        .replace("(w: Length)", "(w: Length = rows[0])");
    only(&default, "E103", "`w`: unexpected `[`");
    // a count, which reads no unknown either
    only("unit mm\nuse std\ncomponent Row(n: Int) \
        gives (p: point) {\n  repeat n {\n    p := point\n  }\n}\n\
          r := Row(n: hint(3))\n", "E103", "`n` is a count, which is never an unknown");
    // a curve over such an instance, or over one holding it, is not made, and a relation naming
    // the curve is quiet
    let leg = |w: &str| format!("unit mm\nuse std\nrows := [10mm]\n\
        component Leg(o: point, th: Angle, w: Length) gives (toe: point) {{\n  toe := point\n  \
        l := line(o, toe)\n  length(w) l\n}}\nin std.front {{\n  o := point\n  \
        leg := Leg(o, th: 30deg, w: {w})\n}}\nk := trace(leg.toe over th in (0deg, 90deg))\n\
        in std.front {{\n  b := circle hint(r: 3mm)\n  k curvature(t == 30deg) b\n}}\n");
    only(&leg("rows[0]"), "E103", "`w`: unexpected `[`");
    let held = leg("10mm").replace("w: Length)", "v: Length)").replace("w: 10mm", "v: 10mm")
        .replace("  length(w) l\n", "  length(v) l\n  i := Tip(toe, w: rows[0])\n")
        .replace("component Leg", "component Tip(a: point, w: Length) {\n  q := point\n  \
                 a distance(w) q\n}\ncomponent Leg");
    only(&held, "E103", "`w`: unexpected `[`");
}

/// **…and nothing else is quieted by it** (#1854): an error of the body's own, another call's and
/// the document's are each said, a formal that is a true unknown is no number to fix, and a
/// formal given its number hides a name of the file that did not work out.
#[test]
fn an_argument_that_is_no_number_hides_no_other_error() {
    let own = "fix((w, 0mm)) q\n    p distance(nosuch) q";
    let after = "u := Spot(w: rows[1])\nin std.top {\n  z := point\n  fix((zilch, 0mm)) z\n}\n";
    let (e, d) = read(&spot(own, "Spot(w: rows[0])", after));
    assert!(!e.ok());
    let said = |code: &str, says: &str| {
        d.iter().filter(|m| m.starts_with(code) && m.contains(says)).count()
    };
    assert_eq!(said("E103", "`w`: unexpected `[`"), 2, "{d:?}");
    // (the one statement, in each of the two instances)
    assert_eq!(said("E101", "`nosuch` is not defined"), 2, "{d:?}");
    assert_eq!(said("E101", "`zilch` is not defined"), 1, "{d:?}");
    assert_eq!(d.len(), 5, "{d:?}");
    let pinned = "`fix` holds a number, and `x` is pinned to an unknown";
    for src in [
        spot("fix((w, 0mm)) q", "Spot()", ""),
        spot("fix((w, 0mm)) q", "Spot(w: v)", "param v: Length\n"),
        spot("fix((w, 0mm)) q", "Spot(w: hint(3mm))", ""),
        "unit mm\nuse std\nparam w: Length\nin std.top {\n  p := point\n  fix((w, 0mm)) p\n}\n"
            .to_string(),
    ] {
        let (e, d) = read(&src);
        assert!(!e.ok());
        assert_eq!(d.len(), 1, "{d:?}\n{src}");
        assert!(d[0].starts_with("E040") && d[0].contains(pinned), "{d:?}\n{src}");
    }
    let hidden = spot("fix((w, h)) q\n    p distance(zork) q", "Spot(w: 3mm)", "w := nosuch * 2\n");
    let (_, d) = read(&hidden);
    assert_eq!(d.len(), 2, "{d:?}");
    assert!(d.iter().any(|m| m.contains("no such entity: `nosuch`")), "{d:?}");
    assert!(d.iter().any(|m| m.contains("`zork` is not defined")), "{d:?}");
}

/// #43.19 — a bad key in a `hint(…)` is the mistake, not the declaration: one error, and the
/// entity is still declared for everything that names it.
#[test]
fn a_bad_hint_key_is_one_error_and_keeps_the_declaration() {
    let (_, d) = read("use std\nuse std.place (horizontal)\nin std.front {\na := point hint((0, 0, 5))\nb := point hint((40, 0))\nab := line(a, b)\nhorizontal ab\na distance(40) b\nfix((0, 0)) a\n}\n");
    assert_eq!(d.len(), 1, "{d:?}");
    assert!(d[0].contains("no `z`"), "{d:?}");
}

/// #45.7 — a contact *seeded* off the end of its curve is only a seed (spec P3): brought onto
/// the curve before the solve and left free, so a document with one answer reaches it from
/// `t: 2`, `t: -1` or `t: 5` exactly as from `t: 0.5`.  Pinned to the end for the retry, as a
/// solve that *walked* off is, it nailed the point to the curve's last control point.
#[test]
fn a_contact_seeded_off_its_curve_still_solves() {
    let doc = |t: &str| {
        format!(
            "\
use std
use std.place (horizontal, vertical)
in std.front {{
a := point
b := point
c := point
d := point
s := spline(a, b, c, d)
fix((0, 0)) a
fix((10, 20)) b
fix((30, 20)) c
fix((40, 0)) d
p := point hint((20, 14))
p in s hint(t: {t})
p vertical b
}}
"
        )
    };
    let mut want = None;
    for t in ["0.5", "1.5", "-1", "2", "5"] {
        let (e, d) = read(&doc(t));
        assert!(d.is_empty(), "{d:?}");
        let mut sk = e.sketch;
        let r = solve(&mut sk, SolveOpts::default());
        assert!(r.success, "t: {t}: {}", r.message);
        let (px, py) = sk.point_xy(4);
        assert!((px - 10.0).abs() < 1e-6, "t: {t}: p at ({px}, {py})");
        let c = (*sk.user_constraints().iter().find(|c| !c.aux_params().is_empty()).unwrap()).clone();
        let u = sk.params[c.aux_params()[0] as usize].value;
        assert!((0.0..=1.0).contains(&u) && !sk.params[c.aux_params()[0] as usize].fixed, "t: {t}: u = {u}");
        // one answer, whatever the seed
        match want {
            None => want = Some(py),
            Some(w) => assert!((py - w).abs() < 1e-6, "t: {t}: {py} vs {w}"),
        }
    }
    // a family's contact likewise, seeded past either end of `over (0, 720)`
    for u in ["900", "-100"] {
        let (e, d) = read(&format!(
            "\
use std
use std.place (horizontal, vertical)
component spiral(o: point, k: Length, u: Angle) gives (p: point) {{
  p := point(x: o.x + k * u / 360deg * cos(u), y: o.y + k * u / 360deg * sin(u))
}}
in std.front {{
o := point
}}
f := trace(spiral(o, k: 10).p over u in (0, 720))
in std.front {{
t := point hint((12, 3))
t in f hint(t: {u})
fix((0, 0)) o
}}
"
        ));
        assert!(d.is_empty(), "{d:?}");
        let mut sk = e.sketch;
        assert!(solve(&mut sk, SolveOpts::default()).success, "u: {u}");
        let c = (*sk.user_constraints().iter().find(|c| !c.aux_params().is_empty()).unwrap()).clone();
        let v = sk.params[c.aux_params()[0] as usize].value;
        assert!((0.0..=720.0).contains(&v), "u: {u} → {v}");
    }
}

/// #43.21 — `distance` between two circles reads two radii and neither centre (the annular gap
/// between concentric circles), so over two circles centred apart it is refused with that
/// reading, instead of conflicting with the radii it silently duplicated.
#[test]
fn distance_between_circles_centred_apart_is_refused() {
    let (_, d) = read(
        "use std\nin std.front {\no1 := point hint((0, 0))\no2 := point hint((70, 0))\nc1 := circle(center: o1) hint(r: 15)\nc2 := circle(center: o2) hint(r: 20)\nc1 distance(10) c2\n}\n",
    );
    assert!(d.iter().any(|m| m.starts_with("E040") && m.contains("concentric")), "{d:?}");
    let (e, d) = read(
        "use std\nin std.front {\no := point\nc1 := circle(center: o) hint(r: 15)\nc2 := circle(center: o) hint(r: 20)\nradius(15) c1\nc1 distance(5) c2\nfix((0, 0)) o\n}\n",
    );
    assert!(d.is_empty(), "{d:?}");
    let mut sk = e.sketch;
    assert!(solve(&mut sk, SolveOpts::default()).success);
    assert!((sk.params[sk.circles[1].radius as usize].value - 20.0).abs() < 1e-9);
}

/// #43.10 — a curve family's `over (a, b)` bounds its parameter as a spline's knots bound
/// theirs: a contact that ends up past the end is put back and held there for the retry.
#[test]
fn a_curve_family_contact_stays_inside_its_domain() {
    let (e, d) = read(
        "\
use std
component quarter(c: circle, u: Angle) gives (p: point) {
           p := point(x: c.center.x + c.r * cos(u), y: c.center.y + c.r * sin(u))
         }
         in std.front {
         o := point
         c := circle(center: o) hint(r: 20)
         }
         f := trace(quarter(c).p over u in (0, 90))
         in std.front {
         fix((0, 0)) o
         fix(r == 20) c
         p := point hint((0, -20))
         p in f
         p distance(20, along: v) o
         }
",
    );
    assert!(d.is_empty(), "{d:?}");
    let mut sk = e.sketch;
    let r = solve(&mut sk, SolveOpts::default());
    // (0, −20) is u = 270°, three quadrants past the end: the drawing cannot satisfy both the
    // contact and the rise, and must not claim to
    assert!(!r.success, "a point off the drawn curve reported solved: {r:?}");
    let c = (*sk.user_constraints().iter().find(|c| !c.aux_params().is_empty()).unwrap()).clone();
    let u = sk.params[c.aux_params()[0] as usize].value;
    assert!((0.0..=90.0).contains(&u), "u = {u} is off the curve");
}

/// The lexer read `b[i] as char`, so the first byte of a multibyte character passed for a
/// Latin-1 letter and opened an identifier that then consumed nothing: `…` or `→` anywhere in a
/// statement hung the parser, while the same character in a comment was fine.  Both are read
/// now — a letter outside ASCII is an identifier character, and a symbol is a punctuation token
/// reported where it is used, like any other stray character.
#[test]
fn a_non_ascii_character_in_a_statement_does_not_hang_the_lexer() {
    for src in ["p := point hint((0, 0)) …\n", "use a…\n", "p := point → q\n", "l := line(a, b) — c\n"] {
        let (_, d) = read(src);
        assert!(!d.is_empty(), "{src:?} should be refused, not accepted");
    }
    // a letter outside ASCII is a letter, in a name as in a comment
    let (e, d) = read("use std\nin std.front {\ndébut := point\nfix((1, 2)) début\n}\n");
    assert!(d.is_empty(), "{d:?}");
    assert_eq!(e.sketch.point_xy(0), (1.0, 2.0));
    let (_, d) = read("use std\n// an em dash — in a comment\nin std.front {\np := point hint((0, 0))\n}\n");
    assert!(d.is_empty(), "{d:?}");
}

/// **A selector says what it means, or it is refused** (issue #48, item 4).
///
/// Three silences, all in the same handful of words: a key naming no slot was dropped and the
/// statement settled without it; a word outside a slot's set fell through `contact_point`'s
/// `s == "start"` and silently meant the *other* end; and `along: z` made `infix_op` return
/// nothing, which the elaborator reported as a complaint about the operands' kinds — an error
/// about something else, which is the whole shape of what this issue is about.
#[test]
fn a_selector_that_says_nothing_is_refused() {
    const PAIR: &str = "\
unit mm
use std
in std.front {
a := point
b := point hint((40, 10))
fix((0, 0)) a
}
";
    // a key the word has no slot for: dropped in silence, and the statement stood
    let (_, d) = read(&format!("{PAIR}a distance(40, sied: x) b\n"));
    assert!(d.iter().any(|m| m == "E040: `distance` takes no `sied`"), "{d:?}");
    // `along` takes a direction word or a reference, so a name that is neither is the word
    // misspelt: said once, with the words
    let (_, d) = read(&format!("{PAIR}a distance(40, along: z) b\n"));
    let want = "E040: `along` is a direction — `u`, `v` or `n`, an axis or a line — not `z`";
    assert_eq!(d, vec![want.to_string()]);
    assert!(read(&format!("{PAIR}a distance(40, along: u) b\n")).1.is_empty());
    // and `x`, a word no longer (#268), is said as what it became: the view's `u`
    let (_, d) = read(&format!("{PAIR}a distance(40, along: x) b\n"));
    let want = "E040: `x` is no longer a direction word: a view's own directions are `u` and `v`, \
                as a plane's are, and which way along one is the number's sign — write \
                `distance(40, along: u)`";
    assert_eq!(d, vec![want.to_string()]);

    // a word outside the slot's own set: `banana` used to mean `end`, because nothing checked
    const ARC: &str = "\
unit mm
use std
in std.front {
c := point
s := point hint((12, 0))
e := point hint((0, 12))
k := arc(c, s, e)
radius(12) k
q := point hint((40, 0))
l := line(s, q)
fix((0, 0)) c
}
";
    let (_, d) = read(&format!("{ARC}k tangent(at: banana) l\n"));
    // (a name there is a point the tangent is at, #251, so the refusal says both it could be)
    let want = "E040: `at` is `start` or `end`, or a point on what is touched, and `banana` names \
                nothing";
    assert!(d.iter().any(|m| m == want), "{d:?}");
    for w in ["start", "end"] {
        assert!(read(&format!("{ARC}k tangent(at: {w}) l\n")).1.is_empty(), "{w}");
    }
    // and the registry publishes the set, so a front end offers what the core accepts
    let reg = gcs_core::report::registry_json();
    let arc = reg.get("types").unwrap().arr().iter()
        .find(|t| t.get("name").unwrap().as_str() == "TangentArcLine")
        .expect("tangent_arc_line in the registry")
        .clone();
    let words = arc.get("words").unwrap().arr()[2].arr().iter()
        .map(|w| w.as_str().to_string())
        .collect::<Vec<_>>();
    assert_eq!(words, ["start", "end"]);
}

/// **A distance from a line is a magnitude, and which side is a word** (issue #48, item 4).
///
/// The sign used to say the side, and no reader could check it: positive is left of the line's
/// own `p1 → p2`, which is nowhere on the drawing.  Now the number is a magnitude — both sides
/// are solutions, and the seed picks between them, which is what every other sketcher does and
/// what P3 already says a seed may do — and `side:` is how a statement pins one.
#[test]
fn a_distance_from_a_line_is_a_magnitude() {
    const AXIS: &str = "\
unit mm
use std
in std.front {
a := point
b := point
ax := line(a, b)
fix((0, 0)) a
fix((40, 0)) b
}
";
    let solved = |src: &str| {
        let (e, d) = read(src);
        assert!(d.is_empty(), "{d:?}");
        let mut sk = e.sketch;
        assert!(solve(&mut sk, SolveOpts::default()).success);
        sk.point_xy(2).1
    };
    // seeded below, it stays below; seeded above, above.  One statement, two solutions, and the
    // seed is what chooses — the drawing says where it was drawn
    assert!((solved(&format!("{AXIS}in std.front {{\np := point hint((10, -3))\np distance(12) ax\n}}\n")) + 12.0).abs() < 1e-6);
    assert!((solved(&format!("{AXIS}in std.front {{\np := point hint((10, 3))\np distance(12) ax\n}}\n")) - 12.0).abs() < 1e-6);
    // pinned, the seed does not get a say
    assert!((solved(&format!("{AXIS}in std.front {{\np := point hint((10, 3))\np distance(12, side: right) ax\n}}\n")) + 12.0).abs() < 1e-6);
    assert!((solved(&format!("{AXIS}in std.front {{\np := point hint((10, -3))\np distance(12, side: left) ax\n}}\n")) - 12.0).abs() < 1e-6);

    // and the minus is refused *by value*, so a component handed one is caught at the call
    let (_, d) = read(&format!("{AXIS}in std.front {{\np := point hint((10, 3))\np distance(-12) ax\n}}\n"));
    let said = "E040: a point_line_distance is a magnitude and cannot be negative, and which \
                way is a word: write `distance(12, side: right)`";
    assert!(d.iter().any(|m| m == said), "{d:?}");
    let (_, d) = read(&format!(
        "{AXIS}component Off(o: point, ax: line, v: Length) {{\n\
           p := point hint((o.x, o.y + 20mm))\n\
           p distance(v) ax\n\
         }}\n\
         f := Off(a, ax, v: -8mm) in std.front\n"
    ));
    assert!(d.iter().any(|m| m.contains("cannot be negative")), "{d:?}");
}

/// A side may be passed to a component, since a helper that places a point either side of an
/// axis has to be told which — as a word, not as the ±1 it would otherwise multiply by, which is
/// the unreadable idiom one level down.
#[test]
fn a_component_takes_a_side() {
    const SRC: &str = "\
unit mm
use std
component Off(o: point, ax: line, d: Length, s: Side) {
p := point hint((o.x, o.y + 20mm))
p distance(d, side: s) ax
p level(u) o
}
in std.front {
a := point
b := point
ax := line(a, b)
fix((0, 0)) a
fix((40, 0)) b
}
";
    let at = |src: &str, i: usize| {
        let (e, d) = read(src);
        assert!(d.is_empty(), "{d:?}");
        let mut sk = e.sketch;
        assert!(solve(&mut sk, SolveOpts::default()).success);
        sk.point_xy(i).1
    };
    let both = format!("{SRC}in std.front {{\nl := Off(a, ax, d: 12, s: left)\nr := Off(a, ax, d: 12, s: right)\n}}\n");
    assert!((at(&both, 2) - 12.0).abs() < 1e-6);
    assert!((at(&both, 3) + 12.0).abs() < 1e-6);
    // a word that is not a side, and a number where a side was wanted
    let (_, d) = read(&format!("{SRC}in std.front {{\nl := Off(a, ax, d: 12, s: sideways)\n}}\n"));
    assert!(d.iter().any(|m| m.contains("`s` is a side: `left` or `right`, not `sideways`")), "{d:?}");
    let (_, d) = read(&format!("{SRC}in std.front {{\nl := Off(a, ax, d: 12, s: 1)\n}}\n"));
    assert!(d.iter().any(|m| m.contains("is a side")), "{d:?}");
}

/// The run, the rise and the angle keep their signs — there the sign is arithmetic, and a
/// component computes it — but each gains the word that says the same thing in the open.
#[test]
fn a_run_and_a_turn_are_signed() {
    const PAIR: &str = "\
unit mm
use std
in std.front {
a := point
b := point hint((40, 10))
fix((0, 0)) a
}
";
    let at = |src: &str| {
        let (e, d) = read(src);
        assert!(d.is_empty(), "{d:?}");
        let mut sk = e.sketch;
        assert!(solve(&mut sk, SolveOpts::default()).success);
        sk.point_xy(1)
    };
    assert!((at(&format!("{PAIR}a distance(-60, along: u) b\n")).0 + 60.0).abs() < 1e-6);
    assert!((at(&format!("{PAIR}a distance(60, along: u) b\n")).0 - 60.0).abs() < 1e-6);
    assert!((at(&format!("{PAIR}a distance(-60, along: v) b\n")).1 + 60.0).abs() < 1e-6);
    // a name of the document's own is a direction whatever it is called
    assert!((at(&format!("{PAIR}left := axis\nfix(dir == (1, 0, 0), origin == (0, 0, 0)) left\n\
                          a distance(60, along: left) b\n")).0 - 60.0).abs() < 1e-6);
    // a word that said the sign again is refused, with the statement to write (#76)
    for (said, write) in [
        ("a distance(60, along: right) b", "`distance(60, along: u)`"),
        ("a distance(-5, along: left) b", "`distance(5, along: u)`"),
        ("a distance(7, along: down) b", "`distance(-7, along: v)`"),
        ("a level(up) b", "`level(v)`"),
        ("line(a, b) angle(30, sense: cw) line(a, std.origin)", "`angle(-30)`"),
        ("line(a, b) angle(30, sense: cw, about: std.y) line(a, std.origin)", "`angle(-30, about: std.y)`"),
    ] {
        let (_, d) = read(&format!("{PAIR}{said}\n"));
        assert!(d.len() == 1 && d[0].starts_with("E040") && d[0].contains(write), "{said}: {d:?}");
    }

    // and an angle, the drawing showing what the statement says
    let lines = "\
unit mm
use std
in std.front {
o := point
p := point
q := point hint((7, 7))
l1 := line(o, p)
l2 := line(o, q)
fix((0, 0)) o
fix((10, 0)) p
}
";
    let (e, d) = read(&format!("{lines}l1 angle(-30) l2\n"));
    assert!(d.is_empty(), "{d:?}");
    let mut sk = e.sketch;
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let (x, y) = sk.point_xy(2);
    assert!(y < 0.0 && (y.atan2(x).to_degrees() + 30.0).abs() < 1e-6, "({x}, {y})");
    assert_eq!(gcs_core::io::dimension_text(&sk.user_constraints()[0]).as_deref(), Some("-30°"));
}

/// The word says which way whether the number is stated or a free variable's: `side: right`
/// over `k`, a name nothing defines, is the right-hand side wherever the point was seeded, as it
/// is over 30 — the free twin reads the word's sign as the stated kernel does.  It used to drop
/// it, and the point stayed on whichever side its seed was.
#[test]
fn a_free_dimension_keeps_its_word() {
    // `k` is 30, stated by a rise whose sign is arithmetic
    const AXIS: &str = "\
unit mm
use std
use std.place (horizontal, vertical)
in std.front {
a := point
b := point
q := point
ax := line(a, b)
fix((0, 0)) a
fix((40, 0)) b
fix((0, 30)) q
}
param k: Length
in std.front {
a distance(k, along: v) q
}
";
    let at = |src: &str, name: &str| {
        let (e, d) = read(src);
        // `k` is a declared unknown: nothing to say
        assert!(d.is_empty(), "{d:?}");
        let i = e.map.ent_named(name).unwrap().i();
        let mut sk = e.sketch;
        assert!(solve(&mut sk, SolveOpts::default()).success);
        sk.point_xy(i)
    };
    // each read with the number stated and with it free, seeded either side: one answer
    // a point from a line, a line from a line, and a run
    let cases = [
        "p := point hint((10, {y}))\np distance({d}, side: {w}) ax\n",
        "l := line(hint((0, {y})), hint((40, {y})))\nl distance({d}, side: {w}) ax\n\
         horizontal l\nl.p1 vertical a\n",
        "p := point hint(({y}, 5))\na distance({d}, along: {w}) p\n",
    ];
    for (k, case) in cases.iter().enumerate() {
        let words = if k == 2 { &["u"][..] } else { &["right", "left"] };
        for w in words {
            let place = |d: &str, y: i32| {
                let src = case.replace("{y}", &y.to_string()).replace("{d}", d).replace("{w}", w);
                let moved = if k == 1 { "l.p1" } else { "p" };
                let (x, yy) = at(&format!("{AXIS}in std.front {{\n{src}\n}}\n"), moved);
                if k == 2 { x } else { yy }
            };
            let stated = place("30", 3);
            assert!((stated.abs() - 30.0).abs() < 1e-6, "{case} {w}: {stated}");
            for y in [3, -3] {
                assert!((place("30", y) - stated).abs() < 1e-6, "{case} {w}, stated, seeded at {y}");
                assert!((place("k", y) - stated).abs() < 1e-6, "{case} {w}, free, seeded at {y}");
            }
        }
    }
    // and an angle's sense: `t` is 30 degrees, by a line grounded there
    let lines = "\
unit mm
use std
in std.front {
o := point
p := point
q := point hint((7, 7))
r := point
l1 := line(o, p)
l2 := line(o, q)
l3 := line(o, r)
fix((0, 0)) o
fix((10, 0)) p
fix((8.660254037844387, 5)) r
}
param t: Angle
in std.front {
l1 angle(t) l3
}
";
    let (x, y) = at(&format!("{lines}l1 angle(-t) l2\n"), "q");
    assert!(y < 0.0 && (y.atan2(x).to_degrees() + 30.0).abs() < 1e-6, "({x}, {y})");
}

/// Across planes a word means space: a word with no meaning there is E062 and a selector that
/// names a direction in a plane is E040 — while the same words inside one plane are what they
/// always were.
#[test]
fn a_word_across_views_with_no_meaning_in_space_is_refused() {
    let views = "use std\nuse std.place (horizontal, vertical)\n\
                 in std.front {\na := point hint((5, 5))\nla := line(hint((0, 0)), hint((20, 5)))\n}\n\
                 in std.side {\nb := point hint((10, 5))\nlb := line(hint((0, 0)), hint((20, 9)))\n}\n";
    for (stmt, code, needle) in [
        ("a horizontal b", "E062", "no meaning in space"),
        ("a vertical b", "E062", "no meaning in space"),
        ("a distance(4, along: v) b", "E062", "no meaning in space"),
        ("la angle(-30) lb", "E040", "unsigned"),
        ("la distance(3, side: right) lb", "E040", "no sides"),
    ] {
        let (_, d) = read(&format!("{views}{stmt}\n"));
        assert!(d.iter().any(|m| m.starts_with(code) && m.contains(needle)), "{stmt}: {d:?}");
    }
    // within one view the page's words stand, and across views the ones space has are accepted,
    // the midpoint and the mirror in a line among them
    for stmt in ["a horizontal la.p1", "a distance(4, along: v) la.p1", "a distance(8) b", "la angle(40) lb",
                 "a symmetry(lb) la.p1", "a midpoint lb"] {
        let (_, d) = read(&format!("{views}{stmt}\n"));
        assert!(d.is_empty(), "{stmt}: {d:?}");
    }
}

/// **The origin of another view, where this view's was meant** (#1056): `std.origin` is drawn in
/// the front view, so a point of the top one held to it is a point too many in a definition (E109)
/// and `along: right` between them has no meaning in space (E062), and each says which origin is
/// the view's at hand — in the document, a definition's body and an instance standing in a frame.
/// One that reads the right origin elaborates, and a refusal over no origin says nothing of one.
#[test]
fn a_refusal_over_another_views_origin_names_this_views() {
    let meant = "; `std.origin` is drawn in `std.front`, and `sw` in `std.top`, whose origin is \
                 `std.top.origin`";
    let body = |row: &str| format!("use std\ncomponent C() {{\n  in std.top {{\n    sw := point \
        hint((1, 1))\n    {row}\n  }}\n}}\n");
    let (coincident, across) = ("sw coincident std.origin", "std.origin distance(0, along: u) sw\n\
        std.top.origin distance(0, along: v) sw");
    for (src, code, said) in [
        (body(coincident) + "c := C()\n", "E109", meant.to_string()),
        (body(across) + "c := C()\n", "E062", meant.replace("`sw`", "`c.sw`")),
        (body(coincident) + "tilted := plane(u: std.y, v: std.z)\nc := C() in tilted\n", "E109", meant.to_string()),
    ] {
        let (_, d) = read(&src);
        assert!(d.iter().any(|m| m.starts_with(code) && m.ends_with(&said)), "{src}{d:#?}");
        let (_, d) = read(&src.replace("std.origin", "std.top.origin"));
        assert!(d.iter().all(|m| m.starts_with('W')), "{src}{d:?}");
    }
    let (_, d) = read("use std\nin std.front {\n  a := point\n}\nin std.top {\n  b := point\n}\n\
        a distance(0, along: u) b\n");
    assert!(d.iter().any(|m| m.starts_with("E062") && !m.contains("origin")), "{d:?}");
}

/// Three of §16.1's codes, each said where its mistake is written: a component reached again
/// while it is still being expanded (E003), `next` with no `cycle` to name a sibling in (E020),
/// and a block's binder over a name already in scope (E002).
#[test]
fn a_cycle_a_stray_next_and_a_shadowing_binder_have_their_codes() {
    use crate::common::refused;
    refused("use std\ncomponent A(p: point) {\n  b := B(p)\n}\ncomponent B(p: point) {\n  a := A(p)\n}\n\
             in std.front {\n  o := point\n  x := A(o)\n}\n",
            "E003", "`A` instantiates itself through `B`", "a := A(p)");
    refused("use std\nin std.front {\n  repeat 3 {\n    p := point\n    p distance(5) next.p\n  }\n}\n",
            "E020", "`next` names the next copy round a `cycle`", "next.p");
    refused("use std\ni := 4\nin std.front {\n  repeat 3 as i {\n    p := point\n  }\n}\n",
            "E002", "`i` is already a name here", "i");
}

/// #115 — a block's count is a whole number: `repeat 2.5` was rounded to three copies, and
/// `repeat 0.4` silently to none.  A computed count keeps its arithmetic's last bit (0.1 · 30).
#[test]
fn a_count_that_is_not_whole_is_refused() {
    let doc = |n: &str, count: &str| read(&format!("use std\nn := {n}\nin std.front {{\nrepeat {count} {{\n a := point\n}}\n}}\n"));
    let (none, d) = doc("10", "0");
    assert!(d.is_empty(), "{d:?}");
    let std_points = none.sketch.points.len();
    for count in ["2.5", "2.4", "0.4", "n / 4"] {
        let (e, d) = doc("10", count);
        assert!(d.iter().any(|m| m.starts_with("E103") && m.contains("which is not a count")), "{count}: {d:?}");
        assert_eq!(e.sketch.points.len(), std_points, "{count}: no copy is made");
    }
    let (e, d) = doc("0.1 * 30", "n");
    assert!(d.is_empty(), "{d:?}");
    assert_eq!(e.sketch.points.len(), std_points + 3);
}

/// #248 — **a fraction past an end**: a line's `t` runs on along the line's extension, as
/// `coincident` on a line always has (an external division, `t == 1.5`, is a place), while an
/// arc's turn from `start` to `end` is all there is of it, so `t == 1.5` on an arc is a point it
/// does not reach, refused where it is written; and a circle has no start, so no fraction at all.
#[test]
fn a_fraction_past_an_end_runs_on_a_line_and_is_refused_on_an_arc() {
    use crate::common::refused;
    let arc = "use std\nin std.front {\n  c := point\n  fix((0, 0)) c\n  e := point\n  fix((10, 0)) e\n  \
               q := point\n  fix((0, 10)) q\n  k := arc(center: c, start: e, end: q)\n";
    let (e, d) = read(&format!("{arc}  a := point\n  fix((20, 0)) a\n  g := line(c, a)\n  \
                                x := point\n  x in(t == 1.5) g\n  \
                                y := point\n  y in(t == -0.25) g\n}}\n"));
    assert!(d.is_empty(), "{d:?}");
    let mut sk = e.sketch;
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let at = |n: &str| sk.point_xy(e.map.ent_named(n).unwrap().i());
    assert!((at("x").0 - 30.0).abs() < 1e-9 && (at("y").0 + 5.0).abs() < 1e-9);
    refused(&format!("{arc}  n := point\n  n in(t == 1.5) k\n}}\n"),
            "E040", "`t == 1.5` is off k: a fraction of an arc's turn runs from 0", "n in(t == 1.5) k");
    refused(&format!("{arc}  n := point\n  n in(t == -0.5) k\n}}\n"),
            "E040", "`t == -0.5` is off k", "n in(t == -0.5) k");
    refused("use std\nin std.front {\n  c := point\n  r := circle(center: c) hint(r: 5)\n  \
             w := point\n  w in(t == 0.5) r\n}\n",
            "E040", "a circle has no start or end, so no fraction of its turn", "t");
    refused("use std\nin std.front {\n  c := point\n  r := circle(center: c) hint(r: 5)\n  \
             w := point\n  r in(t == 0.5) w\n}\n",
            "E040", "a circle is in no point: say the point is in it, `w in r`", "in(t == 0.5)");
}

/// **`distance` relates two things; `length` measures one** (#269): the prefix `distance` on a
/// line was its length, and is refused naming the word that is now, as a statement and as a
/// chain's link; the infix stays.
#[test]
fn a_lines_length_is_length_not_distance() {
    const AB: &str = "use std\nin std.front {\na := point\nb := point hint((40, 0))\nab := line(a, b)\n\
                      fix((0, 0)) a\n";
    let needle = "`distance` relates two things and `length` measures one: the length of a line \
                  is written `length(…)` before it";
    crate::common::refused(&format!("{AB}distance(40) ab\n}}\n"), "E040", needle, "distance");
    let (_, d) = read(&format!("{AB}length(40) ab\n}}\n"));
    assert!(d.is_empty(), "{d:?}");
    let (_, d) = read(&format!("{AB}a distance(40) b\n}}\n"));
    assert!(d.is_empty(), "{d:?}");
    // a chain's link: the word before the line it opens
    let (_, d) = read("use std\nin std.front {\ndistance(10) (l1 := line) -> length(20) (l2 := line)\n}\n");
    assert!(d.iter().any(|m| m.starts_with("E040") && m.contains(needle)), "{d:?}");
    // and no definition takes the retired spelling for itself
    let (_, d) = read("distance(d) l := length(d) l\n");
    assert!(d.iter().any(|m| m.starts_with("E071")), "{d:?}");
}
