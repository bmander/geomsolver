//! **A name bound in an inner scope hides the whole of an outer one's** (#1865): a group's, a
//! list's or an instance's numbers are never made up from what the file around it holds under the
//! same name.
//!
//! The law is that what a document says does not turn on what the outer scope happens to call its
//! own: each document here is written with `OUTER` for the outer thing's name, and read twice,
//! named as the inner one is and named as nothing else is.  Both make the same points, or are
//! refused in the same words, and those are what the inner scope alone gives.

use gcs_core::program::{elaborate, Elaborated};
use crate::common::linked::{build, linked_with, solved, solving};

/// Where the points whose last name is `leaf` landed, in the order of their names.
fn points(e: &Elaborated, leaf: &str) -> Vec<(f64, f64)> {
    let mut names: Vec<&String> = e.map.names.values().flatten()
        .filter(|n| n.rsplit('.').next() == Some(leaf)).collect();
    names.sort();
    names.dedup();
    names.iter().map(|n| e.sketch.point_xy(e.map.ent_named(n).unwrap().i())).collect()
}

fn near(got: &[(f64, f64)], want: &[(f64, f64)], src: &str) {
    let same = got.len() == want.len() && got.iter().zip(want)
        .all(|(g, w)| (g.0 - w.0).abs() < 1e-9 && (g.1 - w.1).abs() < 1e-9);
    assert!(same, "{got:?} against {want:?}\n{src}");
}

/// `body` with its outer thing named `name`, and named as nothing else in it is.
fn both(body: &str, name: &str) -> [String; 2] {
    assert!(body.contains("OUTER"), "{body}");
    [name, "elsewhere"].map(|n| format!("unit mm\nuse std\n{}", body.replace("OUTER", n)))
}

/// `body`'s points `p` are `want`, whatever its outer thing is called.
fn makes(name: &str, body: &str, want: &[(f64, f64)]) {
    for src in both(body, name) {
        near(&points(&solved(&src), "p"), want, &src);
    }
}

/// `body` is refused with `said` and nothing more, whatever its outer thing is called.
fn refused(name: &str, body: &str, said: &[&str]) {
    for src in both(body, name) {
        let errors: Vec<String> = build(&src).errors()
            .map(|d| format!("{}: {}", d.code.as_str(), d.message)).collect();
        assert!(errors.len() == said.len()
            && errors.iter().zip(said).all(|(e, s)| e.contains(s)), "{errors:?}\n{src}");
    }
}

const ROW: &str = "component Row(pins: group) {
  in std.top { repeat x in pins { p := fix((x, 0mm)) point } }
}\n";

/// The issue's first document: a list of one handed to a formal the file has a longer list by the
/// name of, straight, through a component between and as a member of a group.
#[test]
fn a_formals_list_is_the_one_handed_in() {
    let file = format!("OUTER := [1mm, 2mm, 3mm]\none := [5mm]\n{ROW}");
    makes("pins", &format!("{file}r := Row(one)\n"), &[(5.0, 0.0)]);
    makes("pins", &format!("{file}component On(pins: group) {{ i := Row(pins) }}\nr := On(one)\n"),
          &[(5.0, 0.0)]);
    makes("f", &format!("OUTER := {{pins: [7mm, 8mm, 9mm]}}\none := [5mm]\n{ROW}\
        component Of(f: group) {{ i := Row(f.pins) }}\nr := Of({{pins: one}})\n"), &[(5.0, 0.0)]);
}

/// A body's own list, and a list's item, over the file's.
#[test]
fn a_bodys_list_and_a_blocks_item_are_its_own() {
    makes("pins", "OUTER := [1mm, 2mm, 3mm]
component Row(z: Length) {
  pins := [5mm]
  in std.top { repeat x in pins { p := fix((x, z)) point } }
}
r := Row(z: 4mm)\n", &[(5.0, 4.0)]);
    let item = |read: &str| format!("OUTER := {{x: 1mm, y: 2mm}}
hs := [{{x: 5mm}}, {{x: 6mm}}]
component Row(hs: group) {{ in std.top {{ repeat h in hs {{ p := fix((h.x, {read})) point }} }} }}
r := Row(hs)\n");
    makes("h", &item("0mm"), &[(5.0, 0.0), (6.0, 0.0)]);
    // (said of each copy, at one place)
    for src in both(&item("h.y"), "h") {
        let e = build(&src);
        assert!(!e.ok() && e.errors().all(|d| d.message.contains("`h` has `x`, not `y`")),
                "{:?}\n{src}", e.diags);
    }
    // a whole vector is the item's two numbers, and not a third of the file's
    makes("q", "OUTER := (1mm, 2mm, 3mm)
component At(q: group) gives (p: point, q: group) { in std.top { p := fix(q) point } }
r := At({x: 5mm, y: 6mm})\n", &[(5.0, 6.0)]);
}

/// The issue's second document: a member the group handed in lacks is lacking, wherever it is
/// read — a coordinate, a definition, a dimension, from outside the instance, a group within the
/// group, a `when`'s own group — and by whatever the formal is typed.
#[test]
fn a_member_the_inner_group_lacks_is_not_the_outers() {
    let file = "OUTER := {w: 1mm, h: 2mm}\nmine := {w: 5mm}\n";
    let lacks = ["`dims` has `w`, not `h`"];
    let row = |body: &str| {
        format!("{file}component Row(dims: group) {{\n{body}\n}}\nr := Row(mine)\n")
    };
    makes("dims", &row("in std.top { p := fix((dims.w, 0mm)) point }"), &[(5.0, 0.0)]);
    refused("dims", &row("in std.top { p := fix((dims.w, dims.h)) point }"), &lacks);
    refused("dims", &row("k := dims.h + 1mm"), &lacks);
    refused("dims", &row("in std.top {\na := fix((0mm, 0mm)) point\nb := fix((1mm, 0mm)) point\n\
        a distance(dims.h) b\n}"), &["no numeric member `dims.h` in the group argument"]);
    refused("s", "OUTER := {r: 1mm, q: 2mm}
component Row(g: group) gives (k: Length) {
  s := g
  k := s.q + 1mm
}
r := Row({r: 5mm})\nin std.top { p := fix((r.k, 0mm)) point }\n",
        &["`s.q` is not a number here", "`k`: `s.q` is not a number here"]);
    refused("f", "OUTER := {pins: {a: 1mm, b: 2mm}}
component Row(f: group) { in std.top { p := fix((f.pins.a, f.pins.b)) point } }
r := Row({pins: {a: 5mm}})\n", &["`f.pins` has `a`, not `b`"]);
    refused("dims", "OUTER := {w: 1mm, h: 2mm}
component Row(n: Int) {
  when n > 1 {
    dims := {w: 5mm}
    p := fix((dims.w, dims.h)) point in std.top
  }
}
r := Row(n: 2)\n", &lacks);
    // typed, the formal is what its interface declares, handed on too
    refused("s", "OUTER := {w: 1mm, h: 2mm}
interface Wide { w: Length }
component In(t: group) { in std.top { p := fix((t.w, t.h)) point } }
component Row(s: Wide) { i := In(s) }
r := Row({w: 5mm, h: 6mm})\n", &["`t` has `w`, not `h`"]);
    // and an outer member that is an unknown, or did not work out, is no more its own
    refused("dims", "param th: Length hint(2mm)
OUTER := {h: th}
component Row(dims: group) { in std.top {
  a := fix((dims.w, 0mm)) point
  b := fix((0mm, 0mm)) point
  a distance(dims.h) b
} }
r := Row({w: 5mm})\n", &["no numeric member `dims.h` in the group argument"]);
    refused("dims", "OUTER := {w: 1mm, h: nope * 2}
component Row(dims: group) { in std.top { p := fix((dims.w, dims.h)) point } }
r := Row({w: 5mm})\n", &["no such entity: `nope`", "`dims` has `w`, not `h`"]);
}

/// A name with no numbers of its own hides them too: a group of what is drawn, a point given a
/// formal, and a thing the body draws.
#[test]
fn a_name_that_carries_no_number_hides_the_outers() {
    let o = "in std.top { o := fix((0mm, 0mm)) point }\n";
    let row = |ty: &str, given: &str| format!("OUTER := {{w: 1mm}}\n{o}\
        component Row(dims: {ty}) {{ in std.top {{ p := fix((dims.w, 0mm)) point }} }}\n\
        r := Row({given})\n");
    for (ty, given) in [("group", "{at: o}"), ("point", "o")] {
        for src in both(&row(ty, given), "dims") {
            assert!(!build(&src).ok(), "{src}");
        }
    }
    let [same, other] = both(&row("group", "{at: o}"), "dims").map(|src| {
        build(&src).errors().map(|d| d.message.clone()).collect::<Vec<_>>()
    });
    assert_eq!(same, other);
    for src in both("OUTER := {w: 1mm}
component Row(z: Length) { in std.top {
  c := fix((z, 0mm)) point
  p := fix((c.w, z)) point
} }
r := Row(z: 1mm)\n", "c") {
        assert!(!build(&src).ok(), "{src}");
    }
    // a list of points handed in is walked, and not the file's of numbers
    makes("ends", "OUTER := [1mm, 2mm, 3mm]
component Row(ends: group) { in std.top { repeat e in ends {
  p := point
  p coincident e
} } }
in std.top {
  a := fix((4mm, 4mm)) point
  b := fix((5mm, 5mm)) point
}
both := [a, b]
r := Row(both)\n", &[(4.0, 4.0), (5.0, 5.0)]);
}

/// A line the body draws has no number by its name alone, so the file's of that name is still read
/// (`engine/head.sv`, whose gasket face stands `gasket` off the block).
#[test]
fn a_thing_drawn_leaves_a_number_of_its_name() {
    let e = solved("unit mm\nuse std\ngasket := 2mm
component Head(z: Length) { in std.top {
  a := fix((0mm, gasket)) point
  b := fix((z, gasket)) point
  gasket := line(a, b)
} }
h := Head(z: 5mm)\n");
    near(&points(&e, "b"), &[(5.0, 2.0)], "");
    // and in a word's body
    let e = solved("unit mm\nuse std\ngasket := 2mm
a off b := {
  gasket := point
  gasket coincident b
  a distance(gasket) gasket
}
in std.top {
  o := fix((0mm, 0mm)) point
  b := point hint((4, 0))
}
b off o\n");
    let p = points(&e, "b")[0];
    assert!((p.0.hypot(p.1) - 2.0).abs() < 1e-9, "{p:?}");
}

/// An instance's numbers under a name the file, or the caller, has a group by; an instance and a
/// set handed on as a group.
#[test]
fn an_instances_numbers_are_its_own() {
    let part = "component In(w: Length) \
        gives (w: Length) { in std.top { q := fix((w, 9mm)) point } }\n";
    let row = |y: &str| format!("OUTER := {{w: 1mm, h: 2mm}}\n{part}component Row(z: Length) {{
  s := In(w: 5mm)
  in std.top {{ p := fix((s.w, {y})) point }}
}}\nr := Row(z: 1mm)\n");
    makes("s", &row("z"), &[(5.0, 1.0)]);
    refused("s", &row("s.h"), &["`h`, which `In` does not give: it gives `w`"]);
    let given = |y: &str| format!("OUTER := {{w: 1mm, h: 2mm}}\n{part}\
        component Row(s: group) {{ in std.top {{ p := fix((s.w, {y})) point }} }}\n\
        i := In(w: 5mm)\nr := Row(i)\n");
    makes("s", &given("0mm"), &[(5.0, 0.0)]);
    refused("s", &given("s.h"), &["`h`, which `In` does not give: it gives `w`"]);
    let set = |y: &str| format!("use std.sets (Ball)\nOUTER := {{r: 1mm, h: 2mm}}\n\
        component Row(s: set) {{ in std.top {{ p := fix((s.r, {y})) point }} }}\n\
        o := point\nball := Ball(o, r: 5mm)\nr := Row(ball)\n");
    makes("s", &set("0mm"), &[(5.0, 0.0)]);
    refused("s", &set("s.h"), &["`s` has `r`, not `h`"]);
}

/// A number over a group of its name, and a group over a number: neither is the other, read,
/// walked or handed on.
#[test]
fn a_number_hides_a_group_and_a_group_a_number() {
    let formal = |body: &str| format!("OUTER := [1mm, 2mm]\n\
        component In(g: group) {{\n\
        in std.top {{ repeat x in g {{ p := fix((x, 0mm)) point }} }} }}\n\
        component Row(pins: Length) {{\n{body}\n}}\nr := Row(pins: 3mm)\n");
    makes("pins", &formal("in std.top { p := fix((pins, 0mm)) point }"), &[(3.0, 0.0)]);
    refused("pins", &formal("in std.top { repeat x in pins { p := fix((x, 0mm)) point } }"),
            &["no such entity: `pins`"]);
    refused("pins", &formal("i := In(pins)"), &["no such entity: `pins`"]);
    refused("pins", &formal("q := pins\ni := In(q)"), &["no such entity: `q`"]);
    // in a block of the document, its own number over the document's list
    refused("pins", "OUTER := [1mm, 2mm]
component In(g: group) { in std.top { repeat x in g { p := fix((x, 0mm)) point } } }
repeat 1 {
  pins := 3mm
  i := In(pins)
}\n", &["`g` wants a group or layout instance, not `pins`, a number"]);
    makes("pins", "OUTER := [1mm, 2mm]
when 1 > 0 {
  pins := 3mm
  q := pins
  p := fix((q, 0mm)) point in std.top
}\n", &[(3.0, 0.0)]);
    // the reverse: a formal's group, and a body's, over the file's number
    refused("pins", "OUTER := 3mm
component Row(pins: group) { in std.top { p := fix((pins, 0mm)) point } }
r := Row({a: 1mm})\n", &["`pins`"]);
    makes("pins", "OUTER := 3mm
component Row(z: Length) {
  pins := {a: 1mm}
  in std.top { p := fix((pins.a, z)) point }
}
r := Row(z: 4mm)\n", &[(1.0, 4.0)]);
}

/// A number read from outside the instance is what the body itself comes to.
#[test]
fn a_number_read_from_outside_is_the_bodys() {
    let doc = |k: &str| format!("OUTER := {{w: 1mm, h: 2mm}}
component Row(z: Length) gives (k: Length) {{
  dims := {{w: 5mm}}
  k := dims.w + z
  {k}
}}
r := Row(z: 1mm)\nin std.top {{ p := fix((r.k, 0mm)) point }}\n");
    makes("dims", &doc(""), &[(6.0, 0.0)]);
    let src = &both(&doc("j := dims.h"), "dims")[0];
    let e = build(src);
    assert!(e.errors().any(|d| d.message.contains("`dims` has `w`, not `h`")), "{:?}", e.diags);
}

/// A relation word's operand hides its file's group, said at the word's definition; and a number of
/// the document a use writes into the body is still read there, whatever the word calls its own.
#[test]
fn a_words_operand_hides_its_files_group() {
    refused("s", "OUTER := {w: 1mm, h: 2mm}
interface Wide { w: Length, at: point }
a sits(d) s: Wide := { s.at distance(s.h + d) a }
", &["`s.h` is not an operand or a parameter of `sits`"]);
    let e = solved("unit mm\nuse std\nlift := 2mm
component Leg(th: Length) gives (th: Length) { in std.top { q := fix((1mm, 9mm)) point } }
a apart(leg) b := { a distance(leg + lift) b }
a off(d) b := {
  leg := point
  leg coincident b
  a apart(d) leg
}
leg := Leg(th: hint(3mm))
in std.top {
  o := fix((0mm, 0mm)) point
  b := point hint((4, 0))
  c := fix((7mm, 0mm)) point
}
b off(d: leg.th) o
b coincident c\n");
    let p = points(&e, "b")[0];
    assert!((p.0 - 7.0).abs() < 1e-9 && p.1.abs() < 1e-9, "{p:?}");
}

/// Across files: what a definition's file imports, bare or by its path, and a file's own group over
/// the path of a module it uses.
#[test]
fn a_modules_numbers_are_hidden_as_the_files_are() {
    let found = |name: &str| Some(match name {
        "dims" => "unit mm\npins := [1mm, 2mm, 3mm]\ndims := {w: 1mm, h: 2mm}\nlen := 4mm\n".into(),
        "lib" => format!("unit mm\nuse std\nuse dims (pins)\n{ROW}"),
        _ => return None,
    });
    let read = |src: &str| {
        let (prog, diags) = linked_with(src, &found);
        assert!(diags.is_empty(), "{diags:?}\n{src}");
        elaborate(&prog)
    };
    let makes = |src: &str| near(&points(&solving(read(src)), "p"), &[(5.0, 0.0)], src);
    let head = "unit mm\nuse std\none := [5mm]\n";
    makes(&format!("{head}use lib\npins := [7mm, 8mm]\nr := lib.Row(one)\n"));
    makes(&format!("{head}use dims (pins)\n{ROW}r := Row(one)\n"));
    makes(&format!("{head}use dims\ncomponent Over(dims: group) {{ i := Row(dims.pins) }}\n{ROW}\
                    r := Over({{pins: one}})\n"));
    // the file's own `dims`, whose list is shorter than the module's
    let own = "use dims\ndims := {pins: [5mm]}\n";
    let drawn = "in std.top { repeat x in dims.pins { p := fix((x, 0mm)) point } }\n";
    makes(&format!("{head}{own}{drawn}"));
    makes(&format!("{head}{own}component Own(z: Length) {{ in std.top {{ repeat x in dims.pins {{
        p := fix((x, z)) point }} }} }}\nr := Own(z: 0mm)\n"));
    let e = read(&format!("{head}{own}in std.top {{ p := fix((dims.len, 0mm)) point }}\n"));
    assert!(e.errors().any(|d| d.message.contains("`dims.len`")), "{:?}", e.diags);
}

/// A function of numbers reads its file's group though the caller's formal has its name (#825).
#[test]
fn a_function_reads_its_own_files_group() {
    let e = solved("unit mm\nuse std\ndims := {w: 1mm, h: 2mm}
component up(a: Length) := a + dims.h
component Row(dims: group) { in std.top { p := fix((dims.w, up(1mm))) point } }
r := Row({w: 5mm})\n");
    near(&points(&e, "p"), &[(5.0, 3.0)], "");
}
