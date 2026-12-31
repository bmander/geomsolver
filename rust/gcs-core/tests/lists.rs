//! **Lists, and a block over one** (§12.10): `holes := [(a, b), (c, d)]` is a group whose
//! members are its items by place, and `repeat h in holes { … }` (or the list written in place,
//! `repeat h in [(a, b), …]`) makes a copy per item, `h` that copy's item — a number, or a group
//! of numbers read by member (`h.x`).  A pattern that sits on no grid is said as the places it
//! is, not as an index's arithmetic.
//!
//! The copies are a `repeat`'s in every other respect (`#<id>.<k>.`, `hole[2]` from outside), so
//! what is worth testing is the binding: that `h` is the item and nothing else, wherever the
//! list is reached from, and that what is not a list is refused where it is written.

use gcs_core::modules::link;
use gcs_core::program::{elaborate, Elaborated};
use gcs_core::syntax::{highlight, parse, render_flat, StmtKind, Tint};
use crate::common::linked::{build, solved};

/// Every error an elaboration reports, as `code: message`.
fn errors(src: &str) -> Vec<String> {
    let (prog, errs) = parse(src);
    assert!(errs.is_empty(), "does not parse: {errs:?}");
    elaborate(&prog).errors().map(|d| format!("{}: {}", d.code.as_str(), d.message)).collect()
}

fn refused(src: &str, code: &str, needle: &str) {
    let errs = errors(src);
    assert!(
        errs.iter().any(|m| m.starts_with(code) && m.contains(needle)),
        "expected {code} `{needle}`\n{src}\n{errs:?}"
    );
}

/// Where the point `name` landed, in its plane.
fn at(e: &Elaborated, name: &str) -> (f64, f64) {
    let p = e.map.ent_named(name).unwrap_or_else(|| panic!("no `{name}`"));
    let [x, y] = e.sketch.point_params(p.i());
    (e.sketch.params[x as usize].value, e.sketch.params[y as usize].value)
}

/// The points named `….{leaf}` of the copies, in copy order.
fn copies(e: &Elaborated, leaf: &str) -> Vec<(f64, f64)> {
    let mut names: Vec<String> = e.map.names.values().flatten()
        .filter(|n| n.starts_with('#') && n.ends_with(&format!(".{leaf}")))
        .cloned().collect();
    names.sort();
    names.iter().map(|n| at(e, n)).collect()
}

fn near(got: &[(f64, f64)], want: &[(f64, f64)]) {
    assert_eq!(got.len(), want.len(), "{got:?}");
    for (g, w) in got.iter().zip(want) {
        assert!((g.0 - w.0).abs() < 1e-9 && (g.1 - w.1).abs() < 1e-9, "{got:?} against {want:?}");
    }
}

/// The case the construct is for: an Uno's four mounting holes, which sit on no grid.  Each copy
/// reads its own item, one of them through a name the list reads, and its index besides.
#[test]
fn a_copy_per_item_reads_its_own() {
    let e = solved("\
unit mm
use std
use std.place (coords)
top_y := 48.26mm
holes := [(-13.97mm, 0mm), (-12.7mm, top_y), (38.1mm, 5.08mm), (38.1mm, 33.02mm)]
in std.top {
  repeat h in holes as i {
    c := point
    c coords(du: h.x, dv: h.y) std.top
    hole := circle(center: c) hint(r: 1)
    radius(1.6mm + i * 0.1mm) hole
  }
}
");
    near(&copies(&e, "c"), &[(-13.97, 0.0), (-12.7, 48.26), (38.1, 5.08), (38.1, 33.02)]);
    let mut radii: Vec<f64> =
        e.sketch.circles.iter().map(|c| e.sketch.params[c.radius as usize].value).collect();
    radii.sort_by(f64::total_cmp);
    let want = [1.6, 1.7, 1.8, 1.9];
    assert!(radii.iter().zip(want).all(|(r, w)| (r - w).abs() < 1e-9), "{radii:?}");
}

/// A list written in place, of numbers: `h` is the number.  The copies are reached by index
/// from outside, as a `repeat`'s are.
#[test]
fn a_list_written_in_place_and_its_copies_by_index() {
    let e = solved("\
unit mm
use std
use std.place (coords)
in std.top {
  repeat d in [2mm, 3mm, 2mm + 3mm] {
    q := point
    q coords(du: d, dv: 1mm) std.top
  }
  o := point hint((5, 8))
  fix(x == 5) o
  q[2] distance(10mm) o
}
");
    near(&copies(&e, "q"), &[(2.0, 1.0), (3.0, 1.0), (5.0, 1.0)]);
    near(&[at(&e, "o")], &[(5.0, 11.0)]);
}

/// A list is a group, so it is a member of one, imported from a module and read inside a
/// definition's body as a group's numbers are; an item that is a group of numbers is handed on
/// as one, and a `cycle` over a list closes as any `cycle` does.
#[test]
fn a_list_is_reached_as_a_group_is() {
    const BOARD: &str = "\
unit mm
board_dims := {
  t: 1.6mm,
  holes: [(1mm, 2mm), (3mm, 4mm), {x: 5mm, y: 6mm}],
}
pins := [1mm, 2mm, 3mm]
";
    let src = "\
unit mm
use std
use std.place (coords)
use lib.board (board_dims, pins)
component Pins(at: Length) {
  in std.top {
    repeat x in pins as i {
      p := point
      p coords(du: x + at, dv: i * 1mm) std.top
    }
  }
}
component Hole(spot: group) {
  in std.top {
    c := point
    c coords(du: spot.x, dv: spot.y) std.top
  }
}
local := [{x: 1mm, y: 1mm, d: 2mm}, {x: 2mm, y: 3mm, d: board_dims.t}]
in std.top {
  repeat h in board_dims.holes {
    hole := Hole(h)
  }
  cycle g in local {
    m := point
    m coords(du: g.x, dv: g.y + g.d) std.top
    l := line(m, next.m)
  }
}
pp := Pins(at: 10mm)
";
    let (mut prog, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let linked = link(&mut prog, &mut |name| match name {
        "lib.board" => Some(BOARD.to_string()),
        _ => gcs_core::library::resolve(name),
    });
    assert!(linked.is_empty(), "{linked:?}");
    let mut e = elaborate(&prog);
    assert!(e.ok(), "{:?}", e.diags);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    near(&copies(&e, "hole.c"), &[(1.0, 2.0), (3.0, 4.0), (5.0, 6.0)]);
    near(&copies(&e, "m"), &[(1.0, 3.0), (2.0, 4.6)]);
    let mut pins: Vec<(f64, f64)> = e.map.names.values().flatten()
        .filter(|n| n.starts_with("pp.") && n.ends_with(".p"))
        .map(|n| at(&e, n)).collect();
    pins.sort_by(|a, b| a.0.total_cmp(&b.0));
    near(&pins, &[(11.0, 0.0), (12.0, 1.0), (13.0, 2.0)]);
}

/// **An empty list makes no copies** (#1851): the count is the list's, and none is one, however
/// the list is reached — named, written in place, a group's member, a name for one, handed to a
/// formal, a constant a definition's body reads, or imported — with an index or without.  Beside
/// each, the same block over a list of items makes its copies, so that none is what was read.
#[test]
fn an_empty_list_makes_no_copies() {
    const PARTS: &str = "\
unit in
none := []
kept := {none: [], one: [1mm]}
";
    let src = "\
unit mm
use std
use lib.parts (none, kept)
pins := []
also := pins
f := {pins: [], w: 3mm, one: [2mm]}
only := {pins: []}
g := {pins: pins}
component Pins(of: group) {
  in std.top { repeat x in of.pins as i { formal := fix((x, i * 1mm)) point } }
}
component Bare(pins: group) {
  in std.top { repeat x in pins { bare := fix((x, 0mm)) point } }
}
component Own() {
  in std.top {
    repeat x in pins { own := fix((x, 0mm)) point }
    repeat x in only.pins { own := fix((x, 0mm)) point }
    repeat x in f.one { drawn := fix((x, 0mm)) point }
  }
}
in std.top {
  repeat x in pins { p := fix((x, 0mm)) point }
  repeat x in pins as i { p := fix((x, i * 1mm)) point }
  repeat x in [] { p := fix((x, 0mm)) point }
  repeat x in also { p := fix((x, 0mm)) point }
  repeat x in f.pins { p := fix((x, 0mm)) point }
  repeat x in only.pins as i { p := fix((x, i * 1mm)) point }
  repeat x in g.pins { p := fix((x, 0mm)) point }
  repeat x in none { p := fix((x, 0mm)) point }
  repeat x in kept.none { p := fix((x, 0mm)) point }
  repeat x in lib.parts.none { p := fix((x, 0mm)) point }
  repeat x in kept.one { q := fix((x, 0mm)) point }
  repeat x in f.one { q := fix((x, 0mm)) point }
}
a := Pins(f)
b := Pins(only)
c := Pins({pins: []})
d := Pins({pins: [4mm]})
e := Bare(pins)
h := Bare(pins: [])
o := Own()
";
    let (mut prog, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let linked = link(&mut prog, &mut |name| match name {
        "lib.parts" => Some(PARTS.to_string()),
        _ => gcs_core::library::resolve(name),
    });
    assert!(linked.is_empty(), "{linked:?}");
    let e = elaborate(&prog);
    assert!(e.ok(), "{:?}", e.diags);
    let named = |leaf: &str| e.map.names.values().flatten()
        .filter(|n| n.ends_with(&format!(".{leaf}"))).cloned().collect::<Vec<_>>();
    for none in ["p", "bare", "own"] {
        assert!(named(none).is_empty(), "{:?}", named(none));
    }
    let mut q = copies(&e, "q");
    q.sort_by(|a, b| a.0.total_cmp(&b.0));
    near(&q, &[(1.0, 0.0), (2.0, 0.0)]);
    for (one, x) in [("formal", 4.0), ("drawn", 2.0)] {
        let names = named(one);
        assert_eq!(names.len(), 1, "{names:?}");
        near(&[at(&e, &names[0])], &[(x, 0.0)]);
    }
}

/// An item may hold an empty list, wherever it stands among the others: the case the empty list
/// came up in, a pattern shared by many walls, some with none (#1851).
#[test]
fn a_list_of_lists_some_empty() {
    let walls = |list: &str| solved(&format!("\
unit mm
use std
in std.top {{
  {list}
  repeat w in walls as i {{ repeat x in w.pins {{ p := fix((x, i * 1mm)) point }} }}
}}
"));
    let none_first = walls("walls := [{pins: []}, {pins: [1mm, 2mm]}, {pins: []}]");
    near(&copies(&none_first, "p"), &[(1.0, 1.0), (2.0, 1.0)]);
    near(&copies(&walls("walls := [{pins: [3mm]}, {y: 1mm, pins: []}]"), "p"), &[(3.0, 0.0)]);
    near(&copies(&walls("walls := [{pins: []}]"), "p"), &[]);
    // and so the walls written in place
    let e = solved("\
unit mm
use std
in std.top {
  repeat w in [{pins: []}, {pins: [5mm]}] { repeat x in w.pins { p := fix((x, 0mm)) point } }
}
");
    near(&copies(&e, "p"), &[(5.0, 0.0)]);
}

/// A formal handed an empty list runs over none, though the file has a list of the formal's name:
/// the nearer name is the one read, with items or without, and handed on as readily.
#[test]
fn an_empty_list_hides_one_further_out() {
    let e = solved("\
unit mm
use std
pins := [1mm, 2mm]
f := {pins: [3mm]}
none := []
component Bare(pins: group) {
  in std.top { repeat x in pins { p := fix((x, 0mm)) point } }
}
component On(pins: group) { inner := Bare(pins) }
component Member(f: group) { inner := Bare(f.pins) }
component Whole(f: group) { inner := Member(f) }
a := Bare(none)
b := Bare(pins: [])
c := On(none)
d := Member({pins: []})
e := Whole({pins: none})
");
    let made: Vec<_> = e.map.names.values().flatten().filter(|n| n.ends_with(".p")).collect();
    assert!(made.is_empty(), "{made:?}");
}

/// A `cycle` over an empty list is a `cycle 0`: `next` closes the copies there are, and there are
/// none, so there is nothing to close and nothing to refuse.
#[test]
fn a_cycle_over_an_empty_list_makes_none() {
    let made = |blocks: &str| {
        let e = solved(&format!("\
unit mm
use std
pins := []
in std.top {{
  o := fix((1mm, 2mm)) point
  {blocks}
}}
"));
        (e.sketch.points.len(), e.sketch.lines.len())
    };
    let alone = made("");
    for block in [
        "cycle x in pins { p := point\n l := line(p, next.p) }",
        "cycle x in [] { length(x) line -> angle(90deg) }",
        "cycle x in pins as i { length(x) line -> angle(90deg) }",
        "cycle 0 { length(1mm) line -> angle(90deg) }",
    ] {
        assert_eq!(made(block), alone, "{block}");
    }
}

/// What an empty list is not: an empty group, which is refused as any group is, a misspelt name,
/// which is said to be missing, or a number.
#[test]
fn an_empty_list_is_a_list_and_nothing_else() {
    let doc = |body: &str| format!("unit mm\nuse std\npins := []\n{body}\n");
    refused(&doc("g := {}\nrepeat h in g { p := point }"), "E103", "a face nor a list");
    refused(&doc("g := {pins: {}}\nrepeat h in g.pins { p := point }"), "E103", "nor a list");
    refused(&doc("in std.top { a := point }\nrepeat h in a { p := point }"), "E103", "nor a list");
    refused(&doc("repeat h in pinz { p := point }"), "E101", "`pinz`");
    refused(&doc("w := pins + 1mm"), "E103", "`pins` is a list with no items");
    refused(&doc("w := pins.x"), "E103", "`pins` is a list with no items, and has no `x`");
    refused(&doc("repeat h in pins { h := point }"), "E001", "`h` is declared twice");
    // and nothing it is known by is published as a value
    let (prog, _) = parse(&doc("w := 2mm"));
    let e = elaborate(&prog);
    assert_eq!(e.values.keys().collect::<Vec<_>>(), ["w"]);
}

/// Nothing said of a name offers what no source can write (#1851): a group read as a number is
/// told the first member that can be read, past an empty list and past a list's items, and none
/// where it has none; the members a list has are listed without what an empty one is known by.
#[test]
fn an_empty_list_is_never_named_by_its_mark() {
    let said = |body: &str| {
        let errs = errors(&format!("unit mm\n{body}\n"));
        assert!(!errs.is_empty() && errs.iter().all(|m| !m.contains('#')), "{body}\n{errs:?}");
        errs
    };
    let none = "is a group, and a group is not a number";
    for (body, want) in [
        ("g := {pins: []}\nw := g + 1mm", format!("`w`: `g` {none}")),
        ("g := {a: [], b: {c: []}}\nw := g + 1mm", format!("`w`: `g` {none}")),
        ("g := {a: {b: []}}\nw := g.a + 1mm", format!("`w`: `g.a` {none}")),
        ("g := {pins: [], r: 2mm}\nw := g + 1mm",
         format!("`w`: `g` {none}: read one of its members, as `g.r`")),
        ("g := {pins: [1mm], r: 2mm}\nw := g + 1mm",
         format!("`w`: `g` {none}: read one of its members, as `g.r`")),
        ("pins := [1mm]\nw := pins + 1mm", format!("`w`: `pins` {none}")),
        ("g := {pins: [], r: 2mm}\nw := g.q + 1mm", "`w`: `g` has `r`, not `q`".to_string()),
        ("component W(f: group) { w := f + 1mm }\na := W({pins: [], r: 2mm})",
         format!("`w`: `f` {none}: read one of its members, as `f.r`")),
        // a formal's items over an empty list of the file's by its name
        ("pins := []\ncomponent W(pins: group) { w := pins + 1mm }\na := W(pins: [5mm])",
         format!("`w`: `pins` {none}")),
        ("pins := []\ncomponent W(pins: group) { w := pins.x + 1mm }\na := W(pins: [5mm])",
         "`w`: `pins` has `0`, not `x`".to_string()),
    ] {
        assert_eq!(said(body), [format!("E103: {want}")], "{body}");
    }
    // and nor does a spelling near one in scope
    assert!(said("pins := []\nw := pinz + 1mm")[0].ends_with("nearest in scope: `pins`"));
}

/// What names a copy an empty list did not make is told so at the name, as over `repeat 0`.
#[test]
fn a_copy_of_an_empty_block_names_nothing() {
    let doc = |head: &str, body: &str| format!("\
unit mm
use std
pins := []
in std.top {{
  o := point
  repeat {head} {{
    p := point
    c := radius(1mm) circle(center: p)
    m := solid(std.solids.Prism(c, from: 0mm, to: 1mm))
  }}
  {body}
}}
");
    for (body, name) in [
        ("o distance(3mm) p[0]", "p[0]"),
        ("s := spline(p)", "`p`"),
        ("f := face(p, -> close)", "`p`"),
        ("b := solid(m)", "`m`"),
    ] {
        let said = |head: &str| build(&doc(head, body)).errors()
            .map(|d| format!("{}: {}", d.code.as_str(), d.message)).collect::<Vec<_>>();
        let none = said("x in pins");
        assert!(none.iter().any(|m| m.starts_with("E101") && m.contains(name)), "{body}: {none:?}");
        assert_eq!(none, said("0"), "{body}");
    }
}

/// A list is printed as it is written, its vectors in their brackets.
#[test]
fn a_list_prints_as_written() {
    let (mut prog, errs) = parse("holes := [(1mm, 2mm), (3mm, 4mm)]\nd := {r: [2mm, 3mm]}\n");
    assert!(errs.is_empty(), "{errs:?}");
    assert!(prog.stmts().all(|s| matches!(s.kind, StmtKind::Group(_))));
    let out = render_flat(&mut prog).expect("prints").to_string();
    assert!(out.contains("holes := [(1mm, 2mm), (3mm, 4mm)]"), "{out}");
    assert!(out.contains("d := {r: [2mm, 3mm]}"), "{out}");
    // and one with no items, told from a group with no members
    let (mut prog, errs) = parse("none := []\nd := {r: [], g: {}}\n");
    assert!(errs.is_empty(), "{errs:?}");
    let out = render_flat(&mut prog).expect("prints").to_string();
    assert!(out.contains("none := []") && out.contains("d := {r: [], g: {}}"), "{out}");
}

/// The item's name is coloured as a declaration, as an edge's is, over a list written in place.
#[test]
fn the_item_is_coloured_as_a_declaration() {
    let src = "repeat h in [(1mm, 2mm), w] as i { }\n";
    let runs = highlight(src);
    let tint_at = |at: usize| runs.iter().find(|(_, s)| s.lo as usize == at).map(|(t, _)| *t);
    assert_eq!(tint_at(0), Some(Tint::Word));
    assert_eq!(tint_at(7), Some(Tint::Def), "{runs:?}");
    assert_eq!(tint_at(src.find(" i ").unwrap() + 1), Some(Tint::Def), "the index too: {runs:?}");
}

/// What is not a list, and an item that is no value, are said where they are written.
#[test]
fn what_is_not_a_list_is_refused() {
    let doc = |body: &str| format!("unit mm\ndims := {{a: 1mm, b: 2mm}}\nw := 3mm\n{body}\n");
    refused(&doc("repeat h in [1mm, nope] { p := point }"), "E103", "`nope`");
    refused(&doc("repeat h in dims { p := point }"), "E103", "a face nor a list");
    refused(&doc("repeat h in [1mm] { h := point }"), "E001", "`h` is declared twice");
    refused(&doc("repeat w in [1mm] { p := point }"), "E002", "may not shadow");
    let (_, errs) = parse("repeat h in [1mm, a: 2mm] { p := point }\n");
    assert!(errs.iter().any(|e| e.message.contains("in order and unnamed")), "{errs:?}");
}

/// The plate the issue drew (#882): a box whose four edges between its ends and two of its sides
/// are rounded.
const PLATE: &str = "\
unit mm
use std
use std.solids (union, cut)
use std.rounds (round)

in std.top {
  loop := step(u: 50mm, v: 0mm) (ab := line) -> step(v: 25mm) (bc := line) ->
          step(u: 0mm) (cd := line) -> step(v: 0mm) (da := line) -> close
}
box := solid(std.solids.Prism(loop, from: 0mm, to: 10mm))
";

/// A list written in place may name what is drawn (#882): each copy's name an alias to its item,
/// as a walk over a solid's faces binds its name.  The four rounds named are the four rounds the
/// same plate makes over the sets of those faces, to the volume.
#[test]
fn a_list_of_faces_runs_a_copy_per_face() {
    use crate::common::gestures::{build, volume};
    let listed = build(&format!("{PLATE}\
repeat e in [box.near, box.far] {{
  repeat f in [box.bc, box.da] {{
    e round(r: 2mm) f
  }}
}}
"));
    let filtered = build(&format!("{PLATE}\
ends := {{ e | e in box.faces; e == box.near or e == box.far }}
sides := {{ f | f in box.faces; f == box.bc or f == box.da }}
repeat e in ends {{ repeat f in sides {{ e round(r: 2mm) f }} }}
"));
    // the box less a quarter square's corner, outside its quarter disc, along four 25mm edges
    let want = 50.0 * 25.0 * 10.0 - 4.0 * 25.0 * (4.0 - std::f64::consts::PI);
    let (a, b) = (volume(&listed, "box"), volume(&filtered, "box"));
    assert!((a - want).abs() <= 1e-6 * want, "{a} against {want}");
    assert!((a - b).abs() <= 1e-9 * want, "{a} against {b}");
    // and so the same list defined and walked by its name
    let defined = build(&format!("{PLATE}\
ends := [box.near, box.far]
sides := [box.bc, box.da]
repeat e in ends {{ repeat f in sides {{ e round(r: 2mm) f }} }}
"));
    assert!((volume(&defined, "box") - a).abs() <= 1e-9 * want, "{}", volume(&defined, "box"));
    // one face named alone is a list too
    let one = build(&format!("{PLATE}repeat e in [box.near] {{ e round(r: 2mm) box.bc }}\n"));
    let want = 50.0 * 25.0 * 10.0 - 25.0 * (4.0 - std::f64::consts::PI);
    assert!((volume(&one, "box") - want).abs() <= 1e-6 * want, "{}", volume(&one, "box"));
}

/// A list of names is a list of points as readily: each copy's name is the point it names.
#[test]
fn a_list_of_points_runs_a_copy_per_point() {
    let e = solved("\
unit mm
use std
in std.top {
  a := point
  b := point
  fix((2, 3)) a
  fix((7, 1)) b
  repeat p in [a, b] {
    q := point
    q coincident p
  }
}
");
    near(&copies(&e, "q"), &[(2.0, 3.0), (7.0, 1.0)]);
}

/// A list's items are all values or all names, and either way round the one that is not the
/// first's kind is said where it is written.
#[test]
fn a_list_of_values_and_names_is_refused() {
    let doc = |body: &str| format!("unit mm\nuse std\nin std.top {{ a := point }}\n{body}\n");
    refused(&doc("repeat h in [a, 2mm] { p := point }"), "E103", "`2mm` is a value");
    refused(&doc("repeat h in [2mm, a] { p := point }"), "E103", "all names of what is drawn");
}

/// A name that names nothing is said at the item, whether or not a copy reads it.
#[test]
fn a_list_naming_nothing_is_said_at_the_item() {
    let doc = |body: &str| format!("unit mm\na := point\n{body}\n");
    refused(&doc("repeat h in [nope] { p := point }"), "E101", "`nope`");
    refused(&doc("repeat h in [a, nope] { p := point\n p coincident h }"), "E101", "`nope`");
}

/// A list of names may be defined and walked by its name, as a list of values is — a member of a
/// group too; a `cycle` closes over it.
#[test]
fn a_defined_list_of_names_is_walked_by_its_name() {
    let e = solved("\
unit mm
use std
in std.top {
  a := point
  b := point
  c := point
  fix((2, 3)) a
  fix((7, 1)) b
  fix((4, 6)) c
  corners := [a, b, c]
  parts := {ends: [c, a]}
  repeat p in corners {
    q := point
    q coincident p
  }
  cycle p in parts.ends {
    r := point
    r coincident p
  }
}
");
    near(&copies(&e, "q"), &[(2.0, 3.0), (7.0, 1.0), (4.0, 6.0)]);
    near(&copies(&e, "r"), &[(4.0, 6.0), (2.0, 3.0)]);
}

/// A list's item is a whole place ([0.238]): `fix(q) p`, two numbers in a plane and three in
/// space, before the point it declares as after it — the item's own numbers by place.
#[test]
fn a_whole_item_is_a_place() {
    let e = solved("unit mm
use std
in std.top {
  repeat q in [(1mm, 2mm), (3mm, 4mm)] { a := fix(q) point }
  b := point
  at0 := (5mm, 6mm)
  fix(at0) b
}
repeat q in [(1mm, 2mm, 3mm), (4mm, 5mm, 6mm)] { s := fix(q) point }
");
    near(&copies(&e, "a"), &[(1.0, 2.0), (3.0, 4.0)]);
    assert_eq!(at(&e, "b"), (5.0, 6.0));
    let s = |k: usize| {
        let n = e.map.names.values().flatten()
            .find(|n| n.starts_with('#') && n.ends_with(&format!(".{k}.s"))).unwrap();
        e.sketch.world_point(e.map.ent_named(n).unwrap().i())
    };
    assert_eq!([s(0), s(1)], [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]);
}
