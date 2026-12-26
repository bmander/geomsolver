//! **What a definition's body says does not turn on what its caller calls things** (#1580): a
//! library's component, a relation word's body and the rows of a solid's faces read the names
//! their own files give, so a document may call its own geometry anything.
use std::collections::BTreeSet;

use gcs_core::constraints::ALONG_WORDS;
use gcs_core::library;
use gcs_core::model::EntRef;
use gcs_core::program::Elaborated;

use crate::common::linked::{build, solved};

/// Every point of `e` whose name does not start with one of `added`, by name, where it stands.
fn stands(e: &Elaborated, added: &BTreeSet<String>) -> Vec<(String, [f64; 3])> {
    (0..e.sketch.points.len())
        .filter_map(|i| Some((e.map.name_of(EntRef::point(i))?.clone(), e.sketch.world_point(i))))
        .filter(|(n, _)| !added.contains(n.split('.').next().unwrap_or_default()))
        .collect()
}

/// `src` with `with` after it, held to what it is with `beside` after it instead: every point of
/// `src` in the one place.
#[track_caller]
fn the_same(
    src: &str,
    (with, names): (&str, &BTreeSet<String>),
    (beside, others): (&str, &BTreeSet<String>),
) {
    let e = build(&format!("{src}{with}"));
    assert!(e.ok(), "{:#?}", e.diags.iter().map(|d| &d.message).collect::<Vec<_>>());
    let (a, b) = (stands(&solved(&format!("{src}{with}")), names),
                  stands(&solved(&format!("{src}{beside}")), others));
    assert!(!a.is_empty() && a.len() == b.len(), "{} {}", a.len(), b.len());
    for ((n, p), (m, q)) in a.iter().zip(&b) {
        assert_eq!(n, m);
        assert!((0..3).all(|k| (p[k] - q[k]).abs() < 1e-7), "`{n}`: {p:?} {q:?}");
    }
}

fn set(names: &[&str]) -> BTreeSet<String> {
    names.iter().map(|n| n.to_string()).collect()
}

/// A component stating each direction word against `std.front`'s origin or its own point, a
/// relation word doing so, a bearing, and a turned and a rounded solid, whose faces' sets are
/// stated along `n`.
const BODIES: &str = "\
unit mm
use std
use std.bearings
use std.solids
use std.rounds (round)
use std.place (coords, right_of, above)
component Words() {
  in std.front {
    o := fix((1, 2)) point
    a := point hint((4, 5))
    o distance(3, along: right) a
    a level(up) o
    b := point hint((-4, 5))
    o distance(3, along: left) b
    o distance(2, along: up) b
    c := point hint((4, -5))
    o distance(3, along: down) c
    c level(right) o
    e := point hint((4, 7))
    o distance(4, along: u) e
    o distance(5, along: v) e
    f := point hint((4, 7))
    f level(u) o
    f distance(6, along: v) std.front
  }
  g := point hint((1, 1, 1))
  g distance(5, along: n) std.front
  g distance(2, along: u) std.front
  g level(v) std.front
}
words := Words()
bearing := std.bearings.Bearing(std.bearings.b6901)
in std.front {
  p := point hint((30, 40))
  p coords(du: 30, dv: 40) std.front
  q := point hint((35, 40))
  q right_of(d: 5) p
  r := point hint((35, 48))
  r above(d: 8) q
  t := fix((30, 60)) point
  axle := line(p, t)
  sec := (pq := line(p, q)) -> (qr := line(q, r)) -> (rp := line(r, p)) -> close
}
turned := solid(std.solids.Revolution(sec, about: axle))
plate := solid(std.solids.Prism(sec, from: -4mm, to: 0mm))
plate.near round(r: 0.5mm) plate.rp
touch := point hint((33, 1, 44))
touch in boundary(plate.far)
";

/// A line, an axis or a point the document calls by a direction word is nothing to a body that
/// says the word.
#[test]
fn a_callers_direction_is_not_a_bodys_word() {
    for w in ALONG_WORDS {
        let axis = |n: &str| format!("{n} := axis hint(dir: (0.3, 0.5, 0.8))\n");
        let line = |n: &str| format!("in std.front {{ {n} := line(p, r) }}\n");
        for (declared, beside) in [(axis(w), axis("edge")), (line(w), line("edge"))] {
            the_same(BODIES, (&declared, &set(&[w])), (&beside, &set(&["edge"])));
        }
    }
}

/// `deg` in `360deg` is the unit whatever the document calls `deg` — in a library set's default,
/// and in a number the document gives a set.
#[test]
fn a_callers_number_is_not_a_units_name() {
    for (unit, given) in [("deg", "from: 10deg, to: 200deg"), ("mm", "from: 10deg, to: 200deg"),
                          ("deg", "to: 360deg")] {
        let src = format!("\
unit mm
use std
use std.solids
in std.front {{
  p := fix((30, 40)) point
  q := fix((35, 40)) point
  r := fix((35, 48)) point
  t := fix((0, 60)) point
  axle := line(std.origin, t)
  sec := line(p, q) -> line(q, r) -> line(r, p) -> close
}}
turned := solid(std.solids.Revolution(sec, about: axle, {given}))
grown := solid(std.solids.Prism(sec, from: -4mm, to: 2mm))
");
        let beside = ("edge := 3\n", &set(&["edge"]));
        the_same(&src, (&format!("{unit} := 3\n"), &set(&[unit])), beside);
    }
}

/// **The law**: every name a library file writes, declared by the document as each kind of thing
/// it can declare, leaves the bodies of `BODIES` as they are beside names nothing writes.
#[test]
fn no_name_of_a_library_body_is_its_callers() {
    // (the direction words it says it declares nothing by)
    let own: BTreeSet<String> = words_of(BODIES).into_iter()
        .filter(|w| !ALONG_WORDS.contains(&w.as_str())).collect();
    let names: BTreeSet<String> = library::MODULES.iter()
        .filter(|(m, _)| m.starts_with("std")).flat_map(|(_, text)| words_of(text))
        .filter(|w| !own.contains(w)).collect();
    assert!(names.len() > 500, "{}", names.len());
    assert!(ALONG_WORDS.iter().chain(&["deg", "wall"]).all(|w| names.contains(*w)));
    let kinds: [fn(&str) -> String; 7] = [
        |n| format!("{n} := axis hint(dir: (0.3, 0.5, 0.8))\n"),
        |n| format!("in std.front {{ {n} := line(hint((1, 2)), hint((3, 5))) }}\n"),
        |n| format!("in std.front {{ {n} := point hint((1, 2)) }}\n"),
        |n| format!("{n} := 3.7mm\n"),
        |n| format!("component {n}(qq: Point) {{\nqz := line(qq, qq)\n}}\n"),
        |n| format!("qa {n} qb := qa coincident qb\n"),
        |n| format!("{n} := {{ qp | qp distance(<= 3mm) std.origin }}\n"),
    ];
    for declared in kinds {
        // a name the language keeps for itself is not the document's to give
        let given: Vec<&String> = names.iter().filter(|n| {
            let (p, errors, linked) =
                library::parse_linked(&format!("unit mm\nuse std\n{}", declared(n)));
            errors.is_empty() && linked.is_empty() && gcs_core::program::elaborate(&p).ok()
        }).collect();
        assert!(given.len() > 400, "{} of {}: {}", given.len(), names.len(), declared("n"));
        let beside: Vec<String> = (0..given.len()).map(|k| format!("zzq{k}")).collect();
        let text = |ns: &mut dyn Iterator<Item = &String>| -> String {
            ns.map(|n| declared(n)).collect()
        };
        the_same(BODIES,
            (&text(&mut given.iter().copied()), &given.iter().map(|n| n.to_string()).collect()),
            (&text(&mut beside.iter()), &beside.iter().cloned().collect()));
    }
}

/// The other way about: a direction a use gives a relation word is the use's word, and not the
/// line the word's body calls by it.
#[test]
fn a_direction_given_a_word_is_not_its_bodys_line() {
    let src = |name: &str| format!("\
unit mm
use std
a stepped(d, dir) b := {{
  {name} := line(a, b)
  a distance(d, along: dir) b
}}
in std.front {{
  p := fix((0, 0)) point
  q := point hint((4, 5))
  p stepped(d: 3, dir: right) q
  p distance(8, along: v) q
}}
");
    for name in ["right", "edge"] {
        let e = solved(&src(name));
        let q = e.sketch.world_point(crate::common::ent(&e, "q").i());
        assert!((q[0] - 3.0).abs() < 1e-9 && (q[2] - 8.0).abs() < 1e-9, "{name}: {q:?}");
    }
}

/// A label that takes no direction names what is called by one, in a body as in a document.
#[test]
fn a_point_called_by_a_direction_is_named_where_a_point_is_read() {
    let src = |name: &str| format!("\
unit mm
use std
in std.front {{
  o := fix((0, 0)) point
  {name} := fix((3, 4)) point
  e := point hint((-1, 7))
  l := line({name}, e)
  c := circle(center: o)
  {name} coincident c
  l tangent(at: {name}) c
  {name} distance(5) e
}}
");
    for name in ["up", "edge"] {
        let e = solved(&src(name));
        let p = e.sketch.world_point(crate::common::ent(&e, "e").i());
        assert!((p[0] + 1.0).abs() < 1e-9 && (p[2] - 7.0).abs() < 1e-9, "{name}: {p:?}");
    }
}

/// Every word of a source, its comments left out, and a number's unit with its digits.
fn words_of(text: &str) -> BTreeSet<String> {
    text.lines().map(|l| l.split("//").next().unwrap_or_default())
        .flat_map(|l| l.split(|c: char| !(c.is_ascii_alphanumeric() || c == '_')))
        .map(|w| w.trim_start_matches(|c: char| c.is_ascii_digit())).filter(|w| !w.is_empty())
        .map(str::to_string).collect()
}

/// Components, a set and relation words handed a direction, each stating a distance along it or a
/// level: `LL` a leaning line of the drawing's and `AA` an axis in space, by the names it gives.
const HANDED: &str = "\
unit mm
use std
use std.sets
use std.solids
component Off(a: point, l: line, d: Length) {
  b := point hint((a.x + 6mm, a.y + 8mm))
  line(a, b) parallel l
  a distance(d, along: l) b
  c := point hint((a.x + 9mm, a.y - 6mm))
  a level(l) c
  a distance(5mm) c
}
component Deeper(a: point, l: line) {
  within := Off(a, l, d: 4mm)
}
component Rise(a: point, ax: axis) {
  b := point hint((2mm, 3mm, 9mm))
  a distance(9mm, along: ax) b
  a distance(2mm, along: std.x) b
  a distance(3mm, along: std.y) b
  slid := a at(along: ax) 5mm
}
component Slid(a: point, up: axis) {
  b := a at(along: up) 7mm
}
p leant(dir) q := {
  p distance(6mm, along: dir) q
  p distance(7mm) q
}
p flush(dir) q := p level(dir) q
p along_it(l) q := p leant(dir: l) q
in std.front {
  o := fix((0, 0)) point
  t := fix((30, 40)) point
  LL := line(o, t)
  off := Off(o, LL, d: 10mm)
  deep := Deeper(t, LL)
  repeat 2 as i {
    many := Off(o, LL, d: 3mm + i * 1mm)
  }
  q := point hint((2, 6))
  o leant(dir: LL) q
  r := point hint((2, 6))
  o along_it(l: LL) r
  s := point hint((8, -6))
  o flush(dir: LL) s
  o distance(10) s
  e := fix((60, 0)) point
  f := fix((60, 10)) point
  g := fix((50, 10)) point
  sec := line(e, f) -> line(f, g) -> line(g, e) -> close
}
turned := solid(std.solids.Revolution(sec, about: LL))
tip := fix((0, 3, 4)) point
AA := axis hint(dir: (0, 0.6, 0.8))
AA coincident std.origin
AA coincident tip
foot := fix((0, 0, 0)) point
rise := Rise(foot, AA)
slid := Slid(foot, AA)
low := point hint((1, 2, -3))
low in boundary(std.sets.HalfSpace(std.origin, AA, d: 0mm))
std.origin distance(1mm, along: std.x) low
std.origin distance(2mm, along: std.y) low
";

/// **A line or an axis handed over is itself, whatever the document calls it**: one named by a
/// direction word, given to a component, a set or a relation word, is not read there as the word.
#[test]
fn a_direction_handed_over_is_what_it_names() {
    let named = |l: &str, a: &str| HANDED.replace("LL", l).replace("AA", a);
    let none = set(&[]);
    let plain = named("edge", "spindle");
    let e = solved(&plain);
    let at = |n: &str| (0..e.sketch.points.len())
        .find(|&i| e.map.name_of(EntRef::point(i)).is_some_and(|m| m == n))
        .map(|i| e.sketch.world_point(i)).unwrap_or_else(|| panic!("`{n}`"));
    // (`std.front` is seen from -y, its page's up the world's z)
    let b = at("off.b");
    assert!((b[0] - 6.0).abs() < 1e-9 && (b[2] - 8.0).abs() < 1e-9, "{b:?}");
    // and slid along the axis, through (0, 3, 4), by the name its formal has
    let s = at("slid.b");
    assert!((s[1] - 4.2).abs() < 1e-9 && (s[2] - 5.6).abs() < 1e-9, "{s:?}");
    for w in ALONG_WORDS {
        for src in [named(w, "spindle"), named("edge", w)] {
            let built = build(&src);
            assert!(built.ok(), "`{w}`: {:?}", built.diags);
            let (a, b) = (stands(&solved(&src), &none), stands(&e, &none));
            assert_eq!(a.len(), b.len());
            for ((n, p), (m, q)) in a.iter().zip(&b) {
                assert_eq!(n, m);
                assert!((0..3).all(|k| (p[k] - q[k]).abs() < 1e-7), "`{w}`: `{n}`: {p:?} {q:?}");
            }
        }
    }
}

/// **An argument is what the drawing calls it at the call, of any kind**: a point, a number, a set,
/// a face, a solid, a plane and a curve too, handed through one component and through two.
#[test]
fn an_argument_of_any_kind_is_what_it_names() {
    let sec = "  e := fix((60, 0)) point\n  f := fix((60, 10)) point\n  g := fix((50, 10)) point\n";
    let on_far = "  b in boundary(s.far)\n  b distance(3mm, along: v) std.front\n  \
                  b distance(56mm, along: u) std.front\n";
    let away = "  a distance(1mm, along: std.x) b\n  a distance(2mm, along: std.y) b\n";
    let stock = "std.solids.Prism(face(e, f, g, -> close), from: 0mm, to: 4mm)";
    // each kind: what a component does with one, `x`, how the drawing makes one, `N`, and where the
    // component's point `b` stands
    let cases: [(&str, String, String, [f64; 3]); 8] = [
        ("point", "  b := point hint((31mm, 41mm)) in std.top\n  \
                   x distance(3mm, along: right) b\n  x distance(4mm, along: up) b\n".into(),
         "in std.top {\n  N := fix((30, 40)) point\n}\n".into(), [33.0, 44.0, 0.0]),
        ("Length", "  b := point hint((4mm, 4mm, 1mm))\n  \
                    a distance(x, along: std.z) b\n".to_string() + away,
         "N := 8mm\n".into(), [1.0, 2.0, 8.0]),
        ("set", "  b := point hint((1mm, 2mm, 6mm))\n  b in boundary(x)\n".to_string() + away,
         "N := std.sets.HalfSpace(foot, std.z, d: 5mm)\n".into(), [1.0, 2.0, 5.0]),
        ("face", "  s := solid(std.solids.Prism(x, from: 0mm, to: 4mm))\n  \
                  b := point hint((55mm, 4mm, 8mm))\n".to_string() + on_far,
         format!("in std.front {{\n{sec}  N := face(e, f, g, -> close)\n}}\n"), [56.0, 0.0, 3.0]),
        ("solid", "  b := point hint((55mm, 4mm, 8mm))\n".to_string() + &on_far.replace("s.", "x."),
         format!("in std.front {{\n{sec}  N := solid({stock})\n}}\n"), [56.0, 0.0, 3.0]),
        ("plane", "  b := fix((4mm, 3mm)) point in x\n".into(),
         "N := plane(u: std.y, v: std.z)\n".into(), [0.0, 4.0, 3.0]),
        ("curve", "  b := point hint((9mm, 1mm, 0mm))\n  b coincident x\n  \
                   a level(std.y) b\n".into(),
         "in std.top {\n  m := fix((0, 0)) point\n  N := circle(center: m)\n  \
          radius(9) N\n}\n".into(),
         [9.0, 0.0, 0.0]),
        ("line", "  b := point hint((6mm, 8mm, 1mm))\n  a distance(10mm, along: x) b\n  \
                  a distance(6mm, along: std.x) b\n  a level(std.z) b\n".into(),
         "in std.top {\n  m := fix((0, 0)) point\n  \
          t := fix((30, 40)) point\n  N := line(m, t)\n}\n".into(),
         [6.0, 8.0, 0.0]),
    ];
    for (ty, body, made, want) in &cases {
        for (deep, w) in [false, true].into_iter()
            .flat_map(|d| ALONG_WORDS.iter().chain(&["edge"]).map(move |w| (d, *w))) {
            let label = if *ty == "Length" { "x: " } else { "" };
            let given = |by: &str| format!("{label}{by}");
            let (call, at) = if deep { ("Outer", "r.within.b") } else { ("Inner", "r.b") };
            let src = format!("unit mm\nuse std\nuse std.sets\nuse std.solids\n\
                component Inner(a: point, x: {ty}) {{\n{body}}}\n\
                component Outer(a: point, x: {ty}) {{\n  within := Inner(a, {})\n}}\n\
                foot := fix((0, 0, 0)) point\n{}r := {call}(foot, {})\n",
                given("x"), made.replace("N", w), given(w));
            let e = build(&src);
            assert!(e.ok(), "a {ty} `{w}`: {:?}\n{src}", e.diags);
            let e = solved(&src);
            let (_, p) = stands(&e, &set(&[])).into_iter().find(|(n, _)| n == at).unwrap();
            assert!((0..3).all(|k| (p[k] - want[k]).abs() < 1e-7), "a {ty} `{w}`: {p:?}\n{src}");
        }
    }
}
