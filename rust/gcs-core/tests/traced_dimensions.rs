//! **A traced body's numbers are checked for dimension** (Solvent §3.3), as they are where the
//! same body is drawn: a curve is evaluated through tapes, which carry none, so the check is made
//! on each expression before it is one.

use gcs_core::program::elaborate;

/// What is said of `body` traced as `t: Length` runs, over a point, an angle and a plain number.
fn said(body: &str) -> Vec<String> {
    let src = format!("use std\ncomponent Bars(o: point, t: Length, th: Angle, n: Scalar) gives (c: point) {{\n  \
        c := point hint((5, 1))\n  l := line(o, c)\n{body}}}\nin std.front {{\n  o := point\n  \
        fix((0, 0)) o\n}}\nk := trace(Bars(o, th: 20deg, n: 2).c over t in (1mm, 4mm))\n");
    errors(&src)
}

fn errors(src: &str) -> Vec<String> {
    let (prog, errs, linked) = gcs_core::library::parse_linked(src);
    assert!(errs.is_empty() && linked.is_empty(), "does not parse: {errs:?} {linked:?}\n{src}");
    elaborate(&prog).errors().map(|d| format!("{} {}", d.code.as_str(), d.message)).collect()
}

/// A slot takes a number of its own dimension, or a bare one.
#[test]
fn a_slot_of_a_traced_body_takes_its_own_dimension() {
    let across = "  o distance(t, along: u) c\n";
    for ok in ["o distance(3, along: v) c", "o distance(3mm, along: v) c", "length(t + 2mm) l",
               "length(sqrt(t^2 + 9mm^2)) l", "o distance(t / n, along: v) c",
               "length(t * n^2) l", "o distance(t * sin(th), along: v) c",
               "o distance((th / 1rad) * 3mm, along: v) c"] {
        assert_eq!(said(&format!("{across}  {ok}\n")), Vec::<String>::new(), "{ok}");
    }
    for (bad, why) in [
        ("o distance(3deg, along: v) c", "is Length, and this is Angle"),
        ("length(t * t) l", "is Length, and this is Length^2"),
        ("length(th * 3) l", "is Length, and this is Angle"),
        ("length(t + 2) l", "cannot be added"),
        ("length(t + th) l", "cannot be added"),
        ("o distance(3mm * sin(t), along: v) c", "`sin` takes an angle"),
        ("o distance(3mm * n^t, along: v) c", "a power is a plain number"),
    ] {
        let out = said(&format!("{across}  {bad}\n"));
        assert!(out.iter().any(|m| m.starts_with("E103") && m.contains(why)), "{bad}: {out:?}");
    }
}

/// An angle's slot takes an angle: `angle(45in)` was 1143 degrees in a millimetre document.
#[test]
fn an_angle_in_a_traced_body_is_no_length() {
    let body = |a: &str| format!("  length(t) l\n  r := point hint((9, 0))\n  \
        o distance(9mm, along: u) r\n  o distance(0mm, along: v) r\n  m := line(o, r)\n  \
        m angle({a}) l\n");
    for ok in ["45", "45deg", "th", "th + 5deg", "atan2(3mm, t)"] {
        assert_eq!(said(&body(ok)), Vec::<String>::new(), "{ok}");
    }
    for bad in ["45in", "t", "3mm"] {
        let out = said(&body(bad));
        assert!(out.iter().any(|m| m.contains("is Angle, and this is Length")), "{bad}: {out:?}");
    }
}

/// A computed point's coordinates are lengths, and what a formula is of agrees.
#[test]
fn a_computed_point_is_of_lengths() {
    let of = |x: &str, y: &str| errors(&format!("use std\ncomponent Inv(c: circle, u: Angle) gives (q: point) {{\n  \
        q := point(x: {x}, y: {y})\n}}\nin std.front {{\n  c := circle\n  fix((0, 0)) c.center\n  \
        radius(5) c\n}}\nk := trace(Inv(c).q over u in (0deg, 90deg))\n"));
    let y = "c.center.y + c.r * (sin(u) - (u / 1rad) * cos(u))";
    assert_eq!(of("c.center.x + c.r * (cos(u) + (u / 1rad) * sin(u))", y), Vec::<String>::new());
    for bad in ["c.center.x + c.r * (cos(u) + u * sin(u))", "c.center.x + cos(u)", "u"] {
        let out = of(bad, y);
        assert!(out.iter().any(|m| m.starts_with("E103")), "{bad}: {out:?}");
    }
}

/// A body traced in space is read by its own lowering, and checked alike.
#[test]
fn a_body_traced_in_space_is_checked_too() {
    let of = |d: &str| errors(&format!("use std\ncomponent Rise(o: point, x: line, y: line, \
        z: line, u: Angle, v: Length) gives (q: point) {{\n  q := point hint((3, 1, 1))\n  \
        o distance(3mm * cos(u), along: x) q\n  o distance(3mm * sin(u), along: y) q\n  \
        o distance({d}, along: z) q\n}}\n\
        o := point hint((0, 0, 0))\nfix((0, 0, 0)) o\na := point hint((9, 0, 0))\n\
        fix((9, 0, 0)) a\nb := point hint((0, 9, 0))\nfix((0, 9, 0)) b\n\
        c := point hint((0, 0, 9))\nfix((0, 0, 9)) c\n\
        x := line(o, a)\ny := line(o, b)\nz := line(o, c)\n\
        s := trace(Rise(o, x, y, z).q over (u in (0deg, 90deg), v in (1mm, 4mm)))\n"));
    assert_eq!(of("v"), Vec::<String>::new());
    assert!(of("u").iter().any(|m| m.contains("is Length, and this is Angle")), "{:?}", of("u"));
}
