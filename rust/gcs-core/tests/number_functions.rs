//! **Functions of numbers** (#825): `component inv(a: Angle) := tan(a) * 1rad - a`.  A call means
//! what writing the expression out where it stands would mean, so most of these hold a document
//! to the one written out by hand.

use crate::common::{ent, other_errors, read, refused, solved};
use gcs_core::modules::link;
use gcs_core::program::{elaborate, Elaborated};
use gcs_core::syntax::parse;

/// A document of `defs` and, in the front plane, the point `o` and `body`.
fn drawing(defs: &str, body: &str) -> String {
    format!("use std\nuse std.place (horizontal, offset)\n{defs}in std.front {{\n{ORIGIN}{body}}}\n")
}

const ORIGIN: &str = "o := point\n";

/// The number a document names, in its units.
fn value(e: &Elaborated, name: &str) -> f64 {
    e.values.get(name).unwrap_or_else(|| panic!("no value `{name}`")).value
}

fn inv(deg: f64) -> f64 {
    let a = deg.to_radians();
    (a.tan() - a).to_degrees()
}

fn near(got: f64, want: f64) {
    assert!((got - want).abs() < 1e-9, "{got}, and {want} is wanted");
}

/// `src` with the module `part` beside the library's.
fn with_part(src: &str, part: &str) -> Elaborated {
    let (mut p, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let linked = link(&mut p, &mut |n: &str| {
        (n == "part").then(|| part.to_string()).or_else(|| gcs_core::library::resolve(n))
    });
    assert!(linked.is_empty(), "{linked:?}");
    elaborate(&p)
}

/// Every error, as said.
fn errors(e: &Elaborated) -> Vec<String> {
    e.errors().map(|d| format!("{} {}", d.code.as_str(), d.message)).collect()
}

fn fine(e: Elaborated) -> Elaborated {
    assert!(other_errors(&e).is_empty(), "{:?}", errors(&e));
    e
}

const INV: &str = "component inv(a: Angle) := tan(a) * 1rad - a\n";

/// The issue's own: a barrel's flanks, at three radii, reading the file's numbers and one
/// function in another.
#[test]
fn a_formula_is_written_once() {
    let e = read(&format!("{INV}\
        ring_base := 28mm\nring_alpha := 20deg\nspace_half := 3deg\n\
        component flank_angle(r: Length) := space_half + inv(ring_alpha) - inv(acos(ring_base / r))\n\
        th_in := flank_angle(30mm)\nth_mid := flank_angle(r: 31mm)\n"));
    for (name, r) in [("th_in", 30.0f64), ("th_mid", 31.0)] {
        near(value(&e, name), 3.0 + inv(20.0) - inv((28.0 / r).acos().to_degrees()));
    }
}

/// A call stands wherever a number is written.
#[test]
fn a_call_stands_in_any_expression() {
    let e = read(&drawing(&format!("{INV}\
        component twice(x: Length) := x + x\n\
        component plus(x: Length, y: Length = 1mm) := x + y\n\
        k := inv(20deg) * 2 + 1deg\n\
        nested := plus(twice(plus(1mm + 1mm)), y: twice(2mm))\n\
        product := 3 * plus(1mm, 1mm)\n\
        dims := {{w: twice(4mm), h: 2 * twice(1mm)}}\n\
        param held: Length := twice(5mm)\n\
        chosen := if(twice(1mm) > 1mm, twice(3mm), 0mm)\n\
        claim twice(2mm) < 5mm\n"), "\
        fix((0, 0)) o\np := point hint((twice(2mm), 1))\nq := point hint((5, twice(3mm)))\n\
        l := line(o, p)\nhorizontal l\nm := line(o, q)\n\
        length(twice(6mm)) l\nlength(plus(twice(3mm), twice(0.5mm))) m\n\
        l angle(inv(60deg)) m\n\
        c := circle(center: o) hint(r: twice(3mm))\nradius(twice(4mm)) c\n"));
    near(value(&e, "k"), inv(20.0) * 2.0 + 1.0);
    near(value(&e, "nested"), 10.0);
    near(value(&e, "product"), 6.0);
    near(value(&e, "dims.w"), 8.0);
    near(value(&e, "dims.h"), 4.0);
    near(value(&e, "held"), 10.0);
    near(value(&e, "chosen"), 6.0);
    assert_eq!(e.value_claims[0].text.trim(), "twice(2mm) < 5mm");
    assert!(e.value_claims[0].holds);
    // the seeds the calls gave
    assert_eq!(e.sketch.point_xy(ent(&e, "p").i()), (4.0, 1.0));
    let sk = solved(&e);
    let at = |n: &str| sk.point_xy(ent(&e, n).i());
    near(at("p").0.hypot(at("p").1), 12.0);
    near(at("q").0.hypot(at("q").1), 7.0);
    near(at("q").1.atan2(at("q").0).to_degrees(), inv(60.0));
}

/// An argument written as a call whole, which the parser reads as an instance's until it is
/// resolved, of a component given numbers.
#[test]
fn a_call_is_an_argument() {
    let e = read(&drawing("\
        component Bar(o: point, w: Length, h: Length) gives (p: point, w: Length) {\n\
          p := point hint((3, 1))\n  p offset(dx: w, dy: h) o\n}\n\
        component twice(x: Length) := x + x\n", "\
        fix((0, 0)) o\nb := Bar(o, w: twice(twice(5mm)), h: twice(3mm))\n"));
    let (x, y) = solved(&e).point_xy(ent(&e, "b.p").i());
    near(x, 20.0);
    near(y, 6.0);
}

/// No instance: neither in the part count nor among what the drawing holds.
#[test]
fn a_call_is_no_instance() {
    let e = read(&format!("{INV}x := inv(20deg)\ny := inv(x) + inv(30deg)\n"));
    assert!(gcs_core::overview::outline::outline(&e).is_empty());
    assert_eq!(e.sketch.params.len(), 0);
}

/// The body may read an unknown of the drawing, and the solve answers for it as it would for the
/// expression.
#[test]
fn a_body_reads_an_unknown() {
    let doc = |w: &str, f: &str| drawing(&format!("{f}param c: Length hint(4mm)\n"), &format!("\
        fix((0, 0)) o\np := point hint((5, 0))\nl := line(o, p)\n\
        horizontal l\nlength({w}) l\no distance(11mm) p\n"));
    let called = read(&doc("wide(3mm)", "component wide(m: Length) := 2 * c + m\n"));
    let by_hand = read(&doc("2 * c + 3mm", ""));
    let c = |e: &Elaborated| {
        let sk = solved(e);
        sk.params[sk.free_vars["c"] as usize].value
    };
    near(c(&called), 4.0);
    near(c(&called), c(&by_hand));
}

/// A name of the body's is its file's wherever it is called: in a definition whose formal hides
/// it, in a block whose index does, in another file, and in a function that is given one so named.
#[test]
fn a_name_is_its_own_files() {
    let part = "use std.place (offset)\nw := 7mm\ncomponent wide(k: Scalar) := k * w\n\
                component both(w: Length) := wide(2) + w\n\
                component Inside(o: point, w: Length) {\n  p := point hint((3, 0))\n  \
                p offset(dx: w + wide(1), dy: 0mm) o\n}\n";
    let e = fine(with_part(&drawing("use part\nuse part (wide)\nw := 100mm\n\
        component far(w: Length) := twice(w) + w\n\
        component twice(k: Length) := 2 * w + 0 * k\n\
        component Bar(o: point, w: Length) \
            gives (p: point, w: Length) {\n  k := twice(w)\n  p := point hint((3, 0))\n  \
          p offset(dx: w + twice(w) + part.wide(1), dy: 0mm) o\n}\n\
        a := part.wide(2)\nb := wide(3)\nc := part.both(1mm)\nd := far(1mm)\n", "\
        fix((0, 0)) o\n\
        bar := Bar(o, w: 1mm)\ninside := part.Inside(o, w: 1mm)\n\
        repeat 2 as i {\n  q := point hint((3, 0))\n  q offset(dx: twice(1mm) + i * 1mm, dy: 0mm) o\n}\n"), part));
    for (name, want) in [("a", 14.0), ("b", 21.0), ("c", 15.0), ("d", 201.0), ("bar.k", 200.0)] {
        near(value(&e, name), want);
    }
    let sk = solved(&e);
    near(sk.point_xy(ent(&e, "bar.p").i()).0, 208.0);
    near(sk.point_xy(ent(&e, "inside.p").i()).0, 8.0);
    let far: Vec<i64> =
        (0..sk.points.len()).map(|i| sk.world_point(i)[0].abs().round() as i64).collect();
    assert!(far.contains(&200) && far.contains(&201), "{far:?}");
}

/// A body reads an instance's number, which nothing at the call spells.
#[test]
fn a_body_reads_an_instances_number() {
    let e = read(&drawing("component Part(o: point, r: Length) \
        gives (top: Length, r: Length) {\n  top := 2 * r\n  \
        c := radius(r) circle(center: o)\n}\n\
        component above(x: Length) := part.top + part.r + x\nz := above(1mm)\n", "\
        fix((0, 0)) o\npart := Part(o, r: 5mm)\n"));
    near(value(&e, "z"), 16.0);
}

/// In a relation word's body and a set's.
#[test]
fn a_call_stands_in_a_word_and_a_set() {
    let e = read(&(drawing("w := 3mm\ncomponent wide(x: Length) := x + w\n\
        a spaced(w) b := {\n  a distance(wide(w)) b\n}\n", "\
        fix((0, 0)) o\np := point hint((4, 0))\no spaced(5mm) p\n\
        r := point hint((1, 1))\nr in boundary(ball)\n") + "\
        ball := { q | q distance(<= wide(2mm)) o }\n"));
    let sk = solved(&e);
    for (n, far) in [("p", 8.0), ("r", 5.0)] {
        let (x, y) = sk.point_xy(ent(&e, n).i());
        near(x.hypot(y), far);
    }
}

/// A curve a component traces, its running number given to a function.
#[test]
fn a_trace_reads_a_function() {
    let doc = |y: &str, f: &str| drawing(&format!("{f}\
        component At(o: point, t: Length) \
            gives (p: point) {{\n  p := point hint((3, 0))\n  o distance(t, along: u) p\n  \
        o distance({y}, along: v) p\n}}\n"), "fix((0, 0)) o\n")
        + "k := trace(At(o).p over t in (-10mm, 10mm))\n";
    let called = read(&doc("bowl(t)", "component bowl(x: Length) := x * x / 20mm\n"));
    let by_hand = read(&doc("t * t / 20mm", ""));
    let at = |e: &Elaborated, t: f64| e.sketch.curve_point(0, t);
    for t in [-10.0, -3.0, 0.0, 7.5] {
        assert_eq!(at(&called, t), at(&by_hand, t));
    }
}

#[test]
fn an_argument_is_of_its_type() {
    let e = read("component twice(x: Length) := x + x\ncomponent half(a: Angle) := a / 2\n\
        x := twice(3)\ny := half(30)\nz := x + 1mm\n");
    near(value(&e, "z"), 7.0);
    near(value(&e, "y"), 15.0);
    refused(&format!("{INV}x := inv(3mm)\n"), "E103", "`a` of `inv` is Angle, and this is Length",
            "inv(3mm)");
}

#[test]
fn what_a_function_may_not_be() {
    refused("component f(x: Length) := f(x) + 1mm\ny := f(1mm)\n", "E041", "in terms of itself", "f");
    refused("component f(x: Length) := g(x)\ncomponent g(x: Length) := f(x)\n", "E041",
            "in terms of itself", "f");
    refused("component f(p: point) := 2mm\n", "E040", "`p` is no number", "p: point");
    refused("component f(x: Length) := x + nope\n", "E101", "`nope` is neither given to `f`", "nope");
    refused("component f() := 2mm\n", "E103", "is given no number", "f");
    refused("component sin(x: Angle) := x\n", "E071", "a built-in function", "sin");
}

#[test]
fn what_a_call_may_not_be() {
    let refuses = |call: &str, code: &str, needle: &str, at: &str| {
        refused(&(drawing(&format!("{INV}component Bar(o: point) gives (c: circle) {{\n  \
            c := radius(3mm) circle(center: o)\n}}\n"), "") + call + "\n"), code, needle, at);
    };
    refuses("x := inv()", "E103", "is given no `a`", "inv()");
    refuses("x := 1deg + inv(1deg, 2deg)", "E103", "takes 1 number(s), and is given 2",
            "inv(1deg, 2deg)");
    refuses("x := inv(b: 2deg)", "E103", "takes no `b`", "inv(b: 2deg)");
    refuses("inv(2deg)", "E103", "there is no instance", "inv(2deg)");
    refuses("b := Bar(inv(2deg))", "E103", "", "inv(2deg)");
    refuses("x := inv(2deg) in std.front", "E103", "there is no instance",
            "x := inv(2deg) in std.front");
}

/// A fault is said once, where it is, and in the names the source writes.
#[test]
fn a_fault_is_said_once() {
    let said_of = |src: &str| {
        let (p, errs) = crate::common::parse(src);
        assert!(errs.is_empty(), "{errs:?}");
        errors(&elaborate(&p))
    };
    let one = said_of("component f(x: Length) := x + nope\ny := f(1mm)\nz := 2 * f(2mm)\n");
    assert_eq!(one.len(), 1, "{one:?}");
    // an unknown, read in a definition, where the expression could not read it either
    let two = said_of(&drawing("param c: Length hint(3mm)\n\
        component f(x: Length) := x + c\n\
        component Bar(o: point, c: Scalar) gives (p: point) {\n  p := point hint((3, 0))\n  \
        o distance(f(1mm), along: u) p\n}\n", "fix((0, 0)) o\nb := Bar(o, c: 1)\n"));
    assert!(two.iter().any(|m| m.contains("`c` is an unknown of the drawing")), "{two:?}");
    assert!(two.iter().all(|m| !m.contains('#')), "{two:?}");
}

/// The source stands: what an edit reads and a drawing shows is the call as written.
#[test]
fn the_source_keeps_its_call() {
    let src = drawing(INV, "fix((0, 0)) o\np := point hint((9, 1))\nl := line(o, p)\n\
        horizontal l\nlength(10mm * inv(60deg) / 1rad) l\n");
    let e = read(&src);
    assert_eq!(e.program.text(), src);
    let sk = solved(&e);
    let shown = gcs_core::report::callouts_json(&sk, 1.0).dump(None);
    assert!(shown.contains("10mm * inv(60deg) / 1rad"), "{shown}");
    // a block's copies share no one text, and each shows its own in names the source writes
    let e = read(&drawing(INV, "repeat 2 as i {\n  p := point hint((3, i))\n  \
        o distance(inv(60deg + i * 1deg) * 1mm / 1deg) p\n}\n"));
    let shown = gcs_core::report::callouts_json(&solved(&e), 1.0).dump(None);
    assert!(!shown.contains('#'), "{shown}");
}

/// The standard library's.
#[test]
fn the_gears_functions() {
    let e = read("use std.gears\nuse std.gears (inv)\na := inv(20deg)\n\
        b := std.gears.involute_angle(base: 28mm, r: 30mm)\n\
        c := std.gears.transverse(20deg, beta: 15deg)\n");
    near(value(&e, "a"), inv(20.0));
    near(value(&e, "b"), inv((28.0f64 / 30.0).acos().to_degrees()));
    let t = (20f64.to_radians().tan() / 15f64.to_radians().cos()).atan().to_degrees();
    near(value(&e, "c"), t);
}

/// A compiled object holds the functions its document defines, and the numbers they gave.
#[test]
fn a_compiled_object_keeps_its_functions() {
    let src = drawing(&format!("{INV}w := 30mm\nk := inv(20deg)\n"),
                      "fix((0, 0)) o\np := point hint((9, 1))\n");
    let e = read(&src);
    let bytes = gcs_core::object::compile(&e, None).expect("a document compiles");
    let (back, _) = gcs_core::object::instantiate(&e.program, &bytes).expect("and is read back");
    assert_eq!(errors(&back), Vec::<String>::new());
    near(value(&back, "k"), inv(20.0));
    let again = elaborate(&back.program);
    assert_eq!(errors(&again), Vec::<String>::new());
    near(value(&again, "k"), inv(20.0));
}

/// What the page writes: a number typed over a call is the dimension's, what is selected and
/// reads a call is packaged with it, and the menu's word is the call.
#[test]
fn an_edit_reads_a_call() {
    let src = drawing(INV, "p := point hint((9, 1))\nl := line(o, p)\nhorizontal l\n\
        length(10mm * inv(60deg) / 1rad) l\n");
    let e = read(&src);
    let picked = ["l", "p"].map(|n| ent(&e, n));
    let id = e.sketch.constraints.iter()
        .find(|c| c.args.iter().any(|a| matches!(a, gcs_core::constraints::Arg::Expr(_))))
        .expect("the length").id;
    let ed = gcs_core::edit::set_dimension(&e, &e.program, id, "d", "2 * inv(50deg) * 1mm / 1deg");
    assert!(ed.refused.is_none(), "{:?}", ed.refused);
    let next = read(&ed.text);
    assert!(ed.text.contains("length(2 * inv(50deg) * 1mm / 1deg) l"), "{}", ed.text);
    near(length(&next, "l"), 2.0 * inv(50.0));
    let made = gcs_core::edit::make_component(&e, &e.program, &e.sketch, &picked, &[id], Some("Bar"));
    assert!(made.refused.is_none(), "{:?}", made.refused);
    near(length(&read(&made.text), "bar0.l"), 10.0 * inv(60.0).to_radians());
}

fn length(e: &Elaborated, l: &str) -> f64 {
    let sk = solved(e);
    let l = &sk.lines[ent(e, l).i()];
    let ((ax, ay), (bx, by)) = (sk.point_xy(l.p1 as usize), sk.point_xy(l.p2 as usize));
    (ax - bx).hypot(ay - by)
}
