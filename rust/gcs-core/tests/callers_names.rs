//! **What a definition's body says does not turn on what its caller calls things** (#1580): a
//! library's component, a relation word's body and the rows of a solid's faces read the names
//! their own files give, so a document may call its own geometry anything.
use std::collections::BTreeSet;

use gcs_core::constraints::ALONG_WORDS;
use gcs_core::library;
use gcs_core::model::EntRef;
use gcs_core::program::Elaborated;

use crate::common::linked::{build, solved};
use crate::common::refused;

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
fn the_same(src: &str, (with, names): (&str, &BTreeSet<String>), (beside, others): (&str, &BTreeSet<String>)) {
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
        for (declared, beside) in [
            (format!("{w} := axis hint(dir: (0.3, 0.5, 0.8))\n"), "edge := axis hint(dir: (0.3, 0.5, 0.8))\n"),
            (format!("in std.front {{ {w} := line(p, r) }}\n"), "in std.front { edge := line(p, r) }\n"),
        ] {
            the_same(BODIES, (&declared, &set(&[w])), (beside, &set(&["edge"])));
        }
    }
}

/// The body's own is what makes the word two readings, and its caller's file is not named for it.
#[test]
fn a_bodys_own_direction_is_refused_beside_its_word() {
    for w in ["right", "left", "up", "down", "u", "v"] {
        let body = |stated: &str| format!("\
unit mm
use std
component C() {{
  in std.front {{
    a := fix((0, 0)) point
    b := fix((5, 9)) point
    {w} := line(a, b)
    c := point hint((3, 3))
    {stated}
    a distance(4) c
  }}
}}
k := C()
");
        for stated in [format!("a distance(3, along: {w}) c"), format!("a level({w}) c")] {
            refused(&body(&stated), "E040", "also the name of a direction", &at(&stated));
        }
    }
}

/// What of `stated` is pointed at: the key of `along:`, the whole of a `level`.
fn at(stated: &str) -> String {
    match stated.contains("along") {
        true => "along".to_string(),
        false => stated.to_string(),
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
        the_same(&src, (&format!("{unit} := 3\n"), &set(&[unit])), ("edge := 3\n", &set(&["edge"])));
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
        let text = |ns: &mut dyn Iterator<Item = &String>| ns.map(|n| declared(n)).collect::<String>();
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
