//! **Copying and pasting a traced curve** (`edit::copy`, `edit::paste`): the definitions it is
//! written over come with it, and what lands is the figure that was copied.

use crate::common::{ent, read};
use gcs_core::edit::{copy, Clip, Edit};
use gcs_core::model::{EntKind, EntRef, Sketch};
use gcs_core::program::Elaborated;

const PARAB: &str = "component Parab(o: point, w: Length, u: Length) gives (q: point) {\n  \
    q := point(x: o.x + u, y: o.y + u^2 / w)\n}\n";

/// A parabola two inches long over a point `a`, in `unit`, `defs` before it.
fn parabola(unit: &str, defs: &str) -> String {
    format!("{unit}use std\n{defs}in std.front {{\n  a := point\n  fix((1in, 0in)) a\n}}\n\
             k := trace(Parab(a, w: 1in).q over u in (0in, 2in))\n")
}

fn clip(e: &Elaborated, names: &[&str]) -> Clip {
    let picked: Vec<EntRef> = names.iter().map(|n| ent(e, n)).collect();
    copy(e, &e.sketch, &picked)
}

fn paste(e: &Elaborated, clip: &Clip, dx: f64, dy: f64) -> Edit {
    gcs_core::edit::paste(e, e.sketch.units, clip, dx, dy)
}

fn took(e: Edit) -> Edit {
    assert!(e.refused.is_none(), "{:?}", e.refused);
    e
}

/// The curves of a drawing as the lengths they span from their starts, in millimetres.
fn spans(sk: &Sketch) -> Vec<(f64, f64)> {
    let mm = sk.units.mm_per();
    (0..sk.curves.len()).map(|i| {
        let (a, b) = sk.curve_domain(i);
        let (p, q) = (sk.curve_point(i, a), sk.curve_point(i, b));
        ((q.0 - p.0) * mm, (q.1 - p.1) * mm)
    }).collect()
}

fn near(got: &[(f64, f64)], want: &[(f64, f64)]) {
    assert_eq!(got.len(), want.len(), "{got:?}");
    for (g, w) in got.iter().zip(want) {
        assert!((g.0 - w.0).abs() < 1e-3 && (g.1 - w.1).abs() < 1e-3, "{got:?}, not {want:?}");
    }
}

const TWO_BY_FOUR: (f64, f64) = (50.8, 101.6);

/// In the document it was copied in, a pasted curve is a statement of the document's, calling the
/// component that is there.
#[test]
fn a_pasted_curve_is_written() {
    let e = read(&parabola("", PARAB));
    let done = took(paste(&e, &clip(&e, &["k"]), 5.0, -5.0));
    assert_eq!(done.text.matches("component").count(), 1, "{}", done.text);
    assert_eq!(done.text.matches("trace(").count(), 2, "{}", done.text);
    let after = read(&done.text);
    near(&spans(&after.sketch), &[TWO_BY_FOUR; 2]);
    // the curve's own point came with it, and stands where it was moved to
    let made: Vec<EntRef> = done.names.iter().map(|n| ent(&after, n)).collect();
    let k = made.iter().find(|r| r.kind == EntKind::Curve).expect("the curve's name");
    let from = after.sketch.curve_point(k.i(), after.sketch.curve_domain(k.i()).0);
    assert!((from.0 - 30.4).abs() < 1e-6 && (from.1 + 5.0).abs() < 1e-6, "{from:?}");
}

/// A document that has not the component is given it, whatever its unit.
#[test]
fn the_component_comes_with_its_curve() {
    for (from, to) in [("", ""), ("unit in\n", ""), ("", "unit in\n"), ("unit in\n", "unit cm\n"),
                       ("unit in\n", "unit in\n")] {
        let e = read(&parabola(from, PARAB));
        let there = read(&format!("{to}use std\n// a note\nin std.front {{\n  p := point hint((1, 1))\n}}\n"));
        let done = took(paste(&there, &clip(&e, &["k"]), 0.0, 0.0));
        assert!(done.text.contains(PARAB.trim_end()) && done.text.contains("// a note"),
                "{}", done.text);
        near(&spans(&read(&done.text).sketch), &[TWO_BY_FOUR]);
        // and again: the component is there now
        let twice = took(paste(&read(&done.text), &clip(&e, &["k"]), 0.0, 0.0));
        assert_eq!(twice.text.matches("component").count(), 1, "{}", twice.text);
        near(&spans(&read(&twice.text).sketch), &[TWO_BY_FOUR; 2]);
    }
}

/// What the component reads comes too, and only that: a number, a component it calls, a relation
/// word and the modules they name.
#[test]
fn what_a_component_reads_comes_with_it() {
    let defs = "use std.place (offset)\nunused := 5mm\nrise := 3mm\ntwo := 2 * rise\n\
        component Never(o: point) {\n  z := point hint((3, 0))\n  z offset(dx: 1mm, dy: 0mm) o\n}\n\
        a spaced(d) b := {\n  a distance(d, along: u) b\n}\n\
        component Foot(o: point, t: Length) \
            gives (p: point) {\n  p := point hint((3, 0))\n  o spaced(t) p\n  \
        o distance(two, along: v) p\n}\n\
        component Leg(o: point, t: Length) gives (tip: point) {\n  foot := Foot(o, t: t)\n  \
        tip := point hint((4, 4))\n  tip offset(dx: 1mm, dy: 2 * t) foot.p\n}\n";
    let e = read(&format!("use std\n{defs}in std.front {{\n  o := point\n  fix((0, 0)) o\n}}\n\
                           k := trace(Leg(o).tip over t in (-10mm, 10mm))\n"));
    let c = clip(&e, &["k"]);
    assert_eq!(c.left, 0);
    for (word, there) in [("Never", false), ("unused", false), ("Foot", true), ("rise := 3mm", true),
                          ("two := 2 * rise", true), ("spaced(d)", true),
                          ("use std.place (offset)", true)] {
        assert_eq!(c.source.contains(word), there, "`{word}` in\n{}", c.source);
    }
    let done = took(paste(&read("unit in\nuse std\n"), &c, 0.0, 0.0));
    near(&spans(&read(&done.text).sketch), &[(20.0, 40.0)]);
}

/// A name the document uses for something else stays the document's: the definition that comes
/// takes another, wherever it is read.
#[test]
fn a_name_taken_there_is_another() {
    let e = read(&parabola("", &format!("deep := 2\n{}", PARAB.replace("u^2 / w", "deep * u^2 / w"))));
    let there = read("use std\ndeep := 7mm\ncomponent Parab(o: point) {\n  \
        c := radius(deep) circle(center: o)\n}\nin std.front {\n  o := point\n  fix((0, 0)) o\n}\n\
        b := Parab(o)\n");
    let done = took(paste(&there, &clip(&e, &["k"]), 0.0, 0.0));
    assert!(done.text.contains("deep2 := 2") && done.text.contains("deep2 * u^2 / w"), "{}", done.text);
    assert!(done.text.contains("component Parab2(") && done.text.contains("trace(Parab2("),
            "{}", done.text);
    assert!(done.text.contains("deep := 7mm") && done.text.contains("b := Parab(o)"), "{}", done.text);
    near(&spans(&read(&done.text).sketch), &[(50.8, 203.2)]);
    // the same words over another number are another component
    let there = read(&parabola("", &format!("deep := 4\n{}", PARAB.replace("u^2 / w", "deep * u^2 / w"))));
    let done = took(paste(&there, &clip(&e, &["k"]), 0.0, 0.0));
    near(&spans(&read(&done.text).sketch), &[(50.8, 406.4), (50.8, 203.2)]);
}

/// A number written with no unit was one of the document's it was written in, and is a length only
/// where it stands for one.
#[test]
fn a_bare_length_keeps_its_unit() {
    let e = read("unit in\nuse std\ncomponent Arm(o: point, t: Length) gives (q: point) {\n  \
        p := point hint((2, 1))\n  o distance(t, along: u) p\n  \
        o distance(2 * 1.5, along: v) p\n  q := point hint((2, 5))\n  \
        p distance(0.5, along: v) q\n  p distance(t / 2, along: u) q\n}\n\
        in std.front {\n  o := point\n  fix((0, 0)) o\n}\n\
        k := trace(Arm(o).q over t in (-1, 1))\n");
    let c = clip(&e, &["k"]);
    let done = took(paste(&read("use std\n"), &c, 0.0, 0.0));
    assert!(done.text.contains("distance(0.5in, along: v)"), "{}", done.text);
    assert!(done.text.contains("(2 * 1.5) * 1in,") && done.text.contains("(t / 2,"), "{}", done.text);
    near(&spans(&read(&done.text).sketch), &[(76.2, 0.0)]);
    // a linkage's lengths are all of them wrong or all of them right, and its angles, counts and
    // ratios are no lengths
    let e = read("unit in\nuse std\nbase := 5\ncomponent Bars(o: point, th: Angle) \
        gives (d: point) {\n  \
        a := point hint((1, 1.7))\n  b := point hint((5, 3))\n  c := point hint((5, 0))\n  \
        o distance(base, along: u) c\n  o distance(0, along: v) c\n  \
        crank := line(o, a)\n  length(2) crank\n  rail := line(o, c)\n  rail angle(th) crank\n  \
        a distance(4) b\n  c distance(6 / 2) b\n  \
        d := point hint((6, 4))\n  e := line(b, d)\n  length(1) e\n  rail angle(45) e\n}\nin std.front {\n  o := point\n  \
        fix((0, 0)) o\n}\nk := trace(Bars(o).d over th in (20, 60))\n");
    let done = took(paste(&read("use std\n"), &clip(&e, &["k"]), 0.0, 0.0));
    assert!(done.text.contains("base := 5in") && done.text.contains("angle(45)"), "{}", done.text);
    near(&spans(&read(&done.text).sketch), &spans(&e.sketch));
}

/// A curve of a drawn instance is the curve it drew: a number the instance left to the drawing is
/// the number it stands at.
#[test]
fn a_drawn_instances_curve_stands_alone() {
    let e = read("use std\ncomponent Arm(o: point, t: Length, h: Length) gives (q: point) {\n  \
        p := point hint((3, 4))\n  o distance(t, along: u) p\n  o distance(h, along: v) p\n  \
        q := point hint((3, 9))\n  p distance(5mm + t, along: v) q\n  p distance(h, along: u) q\n\
        }\nin std.front {\n  o := point\n  fix((0, 0)) o\n  \
        d := Arm(o, t: 1mm, h: hint(4mm))\n}\nk := trace(d.q over t in (0mm, 10mm))\n");
    let c = clip(&e, &["k"]);
    assert_eq!(c.left, 0);
    let was = spans(&e.sketch);
    near(&was, &[(10.0, 10.0)]);
    let done = took(paste(&read("unit in\nuse std\n"), &c, 0.0, 0.0));
    near(&spans(&read(&done.text).sketch), &was);
}

/// A library component is called where it is, by the `use` it needs.
#[test]
fn a_modules_component_is_used() {
    let (mut p, errs) = gcs_core::syntax::parse("use std\nuse part\nin std.front {\n  a := point\n  \
        fix((0, 0)) a\n}\nk := trace(part.Parab(a, w: 1in).q over u in (0in, 2in))\n");
    assert!(errs.is_empty(), "{errs:?}");
    gcs_core::modules::link(&mut p, &mut |n: &str| {
        (n == "part").then(|| PARAB.to_string()).or_else(|| gcs_core::library::resolve(n))
    });
    let e = gcs_core::program::elaborate(&p);
    assert!(e.ok(), "{:?}", e.diags);
    let c = clip(&e, &["k"]);
    assert_eq!(c.source, "use part\n");
    let done = took(paste(&e, &c, 0.0, 0.0));
    assert_eq!(done.text.matches("trace(part.Parab(").count(), 2, "{}", done.text);
    // and a document that cannot reach the module is not left calling it
    assert!(paste(&read("use std\n"), &c, 0.0, 0.0).refused.is_some());
}

/// A curve no call can say apart from its drawing is left where it is, and said to be.
#[test]
fn what_cannot_be_said_apart_is_left() {
    let e = read("use std\nin std.front {\n  a := point\n  b := point hint((10, 0))\n  \
                  fix((0, 0)) a\n  fix((10, 0)) b\n  rope := curve(a, b)\n  length(12) rope\n}\n\
                  rope minimizes integral(p.y over p)\n");
    let c = clip(&e, &["rope", "a"]);
    assert_eq!((c.left, c.sketch.curves.len(), c.sketch.points.is_empty()), (1, 0, false));
    assert_eq!(c.source, "");
}
