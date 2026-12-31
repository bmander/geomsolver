//! **What a private instance is given** (#1392): `private` says who may name a member, never
//! whether what it was handed can be read.  Every kind of argument written in place is read by a
//! private instance as by a public one, a member of a group naming private geometry hands it on as
//! an argument does, and a name from outside the component is E101 whatever path it takes.
use gcs_core::program::{elaborate, public_path, Code, Elaborated};
use crate::common::linked::{build, linked_with, solved, solving};

/// What the tests hand arguments to: a point where a record says (`At`, `Typed` its interface's),
/// one per item of a list (`Row`), one on a point a group holds (`Tip`, `TipTyped`), a point with
/// a private one beside it (`Pair`), and parts handing on what they were given.
const PARTS: &str = "\
unit mm
use std
interface Place { x: Length, y: Length }
interface Held { o: point }
component At(q: group) {
  in std.top { p := point hint((q.x, q.y)) }
  fix((q.x, q.y)) p
}
component Typed(q: Place) {
  in std.top { p := point hint((q.x, q.y)) }
  fix((q.x, q.y)) p
}
component Nested(q: group) { private n := At(q.a) }
component Row(q: group) {
  repeat h in q {
    in std.top { p := point hint((h.x, h.y)) }
    fix((h.x, h.y)) p
  }
}
component Tip(q: group) {
  in std.top { p := point hint((1mm, 2mm)) }
  p coincident q.o
}
component TipTyped(q: Held) {
  in std.top { p := point hint((1mm, 2mm)) }
  p coincident q.o
}
component Tips(q: group) {
  repeat h in q {
    in std.top { p := point hint((1mm, 2mm)) }
    p coincident h
  }
}
component On(q: point) {
  in std.top { p := point hint((1mm, 2mm)) }
  p coincident q
}
component Pair() {
  in std.top {
    seen := point hint((3mm, 2mm))
    private kept := point hint((1mm, 2mm))
  }
  fix((3mm, 2mm)) seen
  fix((1mm, 2mm)) kept
}
component PassRow(q: group) { private r := Row(q) }
component PassTip(q: group) { private r := Tip(q) }
component PassTyped(q: Held) { private r := TipTyped(q) }
component Rewrap(q: group) { private r := Tip({o: q.o}) }
";

/// A private point of `Tile` at (3, 2), for its parts to be handed.
const HELD: &str = "\
  in std.top { private o := point hint((3mm, 2mm)) }
  fix((3mm, 2mm)) o
";

/// The document of one `Tile`, its body `body`, and `after` it what the document says of it.
fn tile(body: &str, after: &str) -> String {
    format!("{PARTS}component Tile() {{\n{body}\n}}\nt := Tile()\n{after}\n")
}

/// Where point `name` landed, in its plane: a block's copy by its public path (`t.r.p[1]`).
fn at(e: &Elaborated, name: &str) -> (f64, f64) {
    let named = |&i: &usize| public_path(e.sketch.point_label(i)) == name;
    let p = (0..e.sketch.points.len()).find(named).unwrap_or_else(|| panic!("no `{name}`"));
    e.sketch.point_xy(p)
}

fn lands(src: &str, points: &[(&str, (f64, f64))]) {
    let e = solved(src);
    for (name, want) in points {
        let got = at(&e, name);
        assert!((got.0 - want.0).hypot(got.1 - want.1) < 1e-9, "{name}: {got:?}\n{src}");
    }
}

fn errors(src: &str) -> Vec<(Code, String)> {
    build(src).errors().map(|d| (d.code, d.message.clone())).collect()
}

/// `src` is refused E101 as `name` names private member `member`, and no message shows a key the
/// source cannot write.
fn refused(src: &str, name: &str, member: &str) {
    let errs = errors(src);
    let want = format!("`{name}` names private member `{member}`");
    assert!(errs.iter().any(|(c, m)| *c == Code::E101 && *m == want), "{want}: {errs:?}\n{src}");
    spelled(&errs);
}

fn spelled(errs: &[(Code, String)]) {
    assert!(errs.iter().all(|(_, m)| !m.contains('#')), "{errs:?}");
}

#[test]
fn an_argument_written_in_place_is_read_by_a_private_instance() {
    let row = [("t.r.p[0]", (0.0, 0.0)), ("t.r.p[1]", (3.0, 1.0))];
    lands(&tile("  private r := Row(q: [(0mm, 0mm), (3mm, 1mm)])", ""), &row);
    lands(&tile("  private r := Row(q: [{x: 0mm, y: 0mm}, {x: 3mm, y: 1mm}])", ""), &row);
    lands(&tile("  private r := At({x: 3mm, y: 1mm})", ""), &[("t.r.p", (3.0, 1.0))]);
    lands(&tile("  private r := Typed({x: 3mm, y: 1mm})", ""), &[("t.r.p", (3.0, 1.0))]);
    lands(&tile("  private r := Nested({a: {x: 3mm, y: 1mm}})", ""), &[("t.r.n.p", (3.0, 1.0))]);
    // handed on through a second private instance
    let passed = [("t.r.r.p[0]", (0.0, 0.0)), ("t.r.r.p[1]", (3.0, 1.0))];
    lands(&tile("  private r := PassRow(q: [(0mm, 0mm), (3mm, 1mm)])", ""), &passed);
    // and a file's group as a member of one
    lands(&tile("  private r := Nested({a: c})", "c := {x: 3mm, y: 1mm}"),
          &[("t.r.n.p", (3.0, 1.0))]);
}

#[test]
fn and_in_a_block_as_in_a_body() {
    lands(&tile("  repeat 2 as i { private r := At({x: i * 1mm, y: 1mm}) }", ""),
          &[("t.r[0].p", (0.0, 1.0)), ("t.r[1].p", (1.0, 1.0))]);
    lands(&tile("  n := 1\n  when n == 1 { private r := At({x: 3mm, y: 1mm}) }", ""),
          &[("t.r.p", (3.0, 1.0))]);
    solved(&tile("  in std.top { c := point hint((0mm, 0mm)) }\n  fix((0mm, 0mm)) c\n  \
                  ring 3 about c { private r := At({x: 3mm, y: 1mm}) }", ""));
}

/// A module's component, private where it is called and holding a private call of its own.
#[test]
fn and_by_a_modules_component() {
    let module = PARTS.to_string();
    let src = "unit mm\nuse std\nuse lib.parts\ncomponent Tile() {\n  \
               private r := lib.parts.PassRow(q: [(0mm, 0mm), (3mm, 1mm)])\n}\nt := Tile()\n";
    let (prog, diags) = linked_with(src, &|n| (n == "lib.parts").then(|| module.clone()));
    assert!(diags.is_empty(), "{diags:?}");
    let e = solving(elaborate(&prog));
    assert_eq!(at(&e, "t.r.r.p[1]"), (3.0, 1.0));
}

/// A relation word a private instance's body uses reads its operands, what the instance was given
/// and a list's item among them.
#[test]
fn and_by_the_words_its_body_uses() {
    let level = "use std.place (horizontal)\ncomponent Level(q: group) {\n  repeat h in q {\n    \
                 in std.top { p := point hint((1mm, 1mm)) }\n    fix(x == 1mm) p\n    \
                 p horizontal h\n  }\n}\n";
    let src = tile(&format!("{HELD}  private r := Level(q: [o])"), "")
        .replace("use std\n", &format!("use std\n{level}"));
    lands(&src, &[("t.r.p[0]", (1.0, 2.0))]);
}

/// Private geometry a component names as a member of the group it hands on is read there as one
/// handed on its own is, the group written in place or named first, its formal typed or not, and
/// the instance taking it private or not.
#[test]
fn a_group_hands_on_the_private_geometry_it_names() {
    let on = |call: &str, name: &str| {
        lands(&tile(&format!("{HELD}{call}"), ""), &[(name, (3.0, 2.0))]);
    };
    for hidden in ["", "private "] {
        on(&format!("  {hidden}r := Tip({{o: o}})"), "t.r.p");
        on(&format!("  g := {{o: o}}\n  {hidden}r := Tip(g)"), "t.r.p");
        on(&format!("  {hidden}r := TipTyped({{o: o}})"), "t.r.p");
        on(&format!("  g := {{o: o}}\n  {hidden}r := TipTyped(g)"), "t.r.p");
        on(&format!("  {hidden}r := Tips(q: [o])"), "t.r.p[0]");
        on(&format!("  {hidden}r := PassTip({{o: o}})"), "t.r.r.p");
        on(&format!("  {hidden}r := PassTyped({{o: o}})"), "t.r.r.p");
        on(&format!("  {hidden}r := Rewrap({{o: o}})"), "t.r.r.p");
        on(&format!("  {hidden}r := On(o)"), "t.r.p");
    }
    // and a public member of a private instance
    lands(&tile("  private i := Pair()\n  private r := Tip({o: i.seen})", ""),
          &[("t.r.p", (3.0, 2.0))]);
}

/// What the walk names for itself is no reader's: a symmetric family's second instance, a name for
/// its first (#415), a frame's own datums (#542), and the faces a block walks (#882).
#[test]
fn what_the_walk_names_is_not_judged() {
    let lens = "component Lens(a: point, b: point, r: Length) symmetric(a, b) := \
                { p | p distance(<= r) a; p distance(<= r) b }\n";
    let two = "  in std.top {\n    private a := point hint((0mm, 0mm))\n    \
               private b := point hint((6mm, 0mm))\n  }\n  fix((0mm, 0mm)) a\n  fix((6mm, 0mm)) b\n  \
               private x := Lens(a, b, r: 5mm)\n  private y := Lens(b, a, r: 5mm)\n";
    let src = |after: &str| {
        tile(two, after).replace("component Tile", &format!("{lens}component Tile"))
    };
    solved(&src(""));
    solved(&src("").replace("private y := Lens(b, a, r: 5mm)\n",
        "private y := Lens(b, a, r: 5mm)\n  private sx := solid(x)\n  private sy := solid(y)\n"));
    let take = "component Take(q: set) { s := solid(q) }\ncomponent Tile";
    refused(&src("k := Take(t.y)").replace("component Tile", take), "t.y", "t.y");

    // a private frame stood in is held by nothing here: the same is said of it public
    let front = "component Front() {\n  in std.front { p := point hint((1mm, 1mm)) }\n  \
                 fix((1mm, 1mm)) p\n}\ncomponent Tile";
    let framed = |hidden: &str| {
        let body = format!("  {hidden}f := frame\n  in f {{ i := Front() }}");
        errors(&tile(&body, "").replace("component Tile", front))
    };
    let public = framed("");
    assert!(public.iter().all(|(c, _)| *c != Code::E101), "{public:?}");
    assert_eq!(framed("private "), public);

    let plate = |walk: &str| format!("unit mm\nuse std\nuse std.solids\nuse std.rounds (round)\n\
        component Plate() {{\n  in std.top {{\n    \
        loop := step(u: 50mm, v: 0mm) (ab := line) -> step(v: 25mm) (bc := line) ->\n      \
        step(u: 0mm) (cd := line) -> step(v: 0mm) (da := line) -> close\n  }}\n  \
        private box := solid(std.solids.Prism(loop, from: 0mm, to: 10mm))\n  {walk}\n}}\n\
        t := Plate()\n");
    for walk in ["repeat e in [box.near, box.far] { e round(r: 2mm) box.bc }",
                 "ends := [box.near, box.far]\n  repeat e in ends { e round(r: 2mm) box.bc }",
                 "near := { e | e in box.faces; e == box.near }\n  \
                  repeat e in near { e round(r: 2mm) box.bc }"] {
        solved(&plate(walk));
    }
}

#[test]
fn a_private_member_is_not_named_from_outside() {
    let point = "in std.top { z := point }\n";
    let on = |body: &str, name: &str, member: &str| {
        refused(&tile(body, &format!("{point}z coincident {name}")), name, member);
    };
    let given = "  private r := At({x: 1mm, y: 2mm})";
    on(given, "t.r.p", "t.r");
    // what it was given, by the path through it: a group's member, the geometry private or not
    on(&format!("{HELD}  private r := Tip({{o: o}})"), "t.r.q.o", "t.r");
    on(&format!("{HELD}  private r := Tip({{o: o}})").replace("private o", "o"), "t.r.q.o", "t.r");
    on(&format!("{HELD}  private r := On(o)"), "t.r.q", "t.r");
    // a public instance's argument is its public interface, as its other members are
    lands(&tile(&format!("{HELD}  r := Tip({{o: o}})"), "k := Tip({o: t.r.q.o})"),
          &[("k.p", (3.0, 2.0))]);
    // through a group, named or written in place, untyped or typed
    refused(&tile(given, "g := {o: t.r.p}\nk := Tip(g)"), "t.r.p", "t.r");
    refused(&tile(given, "k := Tip({o: t.r.p})"), "t.r.p", "t.r");
    refused(&tile(given, "k := TipTyped({o: t.r.p})"), "t.r.p", "t.r");
    refused(&tile(given, "k := Tips(q: [t.r.p])"), "t.r.p", "t.r");
    // the group it was given, handed on whole
    refused(&tile(given, "k := At(t.r.q)"), "t.r.q", "t.r");
    refused(&tile("  private r := Nested({a: {x: 1mm, y: 2mm}})", "k := At(t.r.q.a)"),
            "t.r.q.a", "t.r");
    // a member private to an instance is so to the component that wrote the instance
    refused(&tile("  i := Pair()\n  private r := Tip({o: i.kept})", ""), "i.kept", "t.i.kept");
}

/// An instance handed on gives its public members and no private one, itself or as a member of a
/// group.
#[test]
fn a_layout_handed_on_keeps_its_private_members() {
    let read = |path: &str, call: &str| {
        let src = tile("  private r := Pair()", &format!("j := Pair()\nk := Read({call})"));
        src.replace("component Tile", &format!("component Read(q: group) {{\n  in std.top {{ z := \
            point hint((3mm, 2mm)) }}\n  z coincident {path}\n}}\ncomponent Tile"))
    };
    refused(&read("q.r.seen", "t"), "q.r.seen", "t.r");
    refused(&read("q.a.r.seen", "{a: t}"), "q.a.r.seen", "t.r");
    refused(&read("q.a.kept", "{a: j}"), "q.a.kept", "j.kept");
    lands(&read("q.a.seen", "{a: j}"), &[("k.z", (3.0, 2.0))]);
}

/// What is wrong with a group written in place is said of it by names the source writes, its call
/// private, or of no name.
#[test]
fn a_fault_in_an_argument_is_said_as_it_is_written() {
    let said = |src: &str, code: Code, want: &str| {
        let errs = errors(src);
        assert!(errs.iter().any(|(c, m)| *c == code && m == want), "{want}: {errs:?}");
        spelled(&errs);
        assert!(errs.iter().all(|(c, _)| *c != Code::E101), "{errs:?}");
    };
    let nothing = |at: &str| format!("group member `{at}` names no value or geometry");
    said(&tile("  private r := Tip({o: nope})", ""), Code::E103, &nothing("t.r.q.o"));
    said(&tile("  private r := TipTyped({o: nope})", ""), Code::E103, &nothing("t.r.q.o"));
    said(&tile("  private r := Nested({a: {x: nope, y: 1mm}})", ""), Code::E103,
         &nothing("t.r.q.a.x"));
    said(&tile("  Tip({o: nope})", ""), Code::E103, &nothing("q.o"));
    said(&tile("  repeat 2 { Tip({o: nope}) }", ""), Code::E103, &nothing("q.o"));
    said(&tile(&format!("{HELD}  At(o)"), ""), Code::E103, "`q` wants a group or layout instance");
    said(&tile(&format!("{HELD}  private r := At(o)"), ""), Code::E103,
         "`t.r.q` wants a group or layout instance");
}

/// A component of a private chain and a public one, whose own block over the private one is set
/// aside until the chain is found and keeps a private point in each copy (#1877).
const CHAINS: &str = "\
unit mm
use std
component Inner() {
  in std.top {
    private c := step(u: 4mm, v: 0mm) (c1 := line) -> step(v: 3mm) (c2 := line)
    seen := step(u: 4mm, v: 0mm) (s1 := line) -> step(v: 3mm) (s2 := line)
    std.top.origin coincident c1.p1
    std.top.origin coincident s1.p1
  }
  repeat e in c {
    private q := point in std.top hint((1mm, 1mm))
    shown := point in std.top hint((2mm, 1mm))
    q coincident e.p2
    shown coincident q
  }
}
component Deep() {
  i := Inner()
  repeat e in i.seen {
    private d := step(du: 1mm, from: std.top) (d1 := line) ->
      step(dv: 1mm, from: std.top) (d2 := line)
    d1.p1 coincident e.p2
    repeat f in d {
      n := point in std.top
      n coincident f.p2
    }
  }
}
";

/// **A name kept private while blocks wait is private to those expanded after it** (#1877): the
/// table a block over a chain is looked up in is shared by every block waiting, and a name a
/// block's copy adds to it is read by the later ones as it is by the document's own statements.
#[test]
fn a_block_set_aside_reads_the_private_names_made_before_it() {
    let over = |chain: &str| format!("repeat e in {chain} {{\n  m := point in std.top\n  \
                                      m coincident e.p2\n}}\n");
    let doc = |body: &str| format!("{CHAINS}{body}\n");
    // its own component's blocks run over it, in a repeat's copies as well, and a public chain is
    // run over from outside
    lands(&doc("i := Inner()"), &[("i.shown[0]", (4.0, 0.0)), ("i.shown[1]", (4.0, 3.0))]);
    lands(&doc("repeat 3 as k { i := Inner() }"),
          &[("i[0].shown[1]", (4.0, 3.0)), ("i[2].shown[0]", (4.0, 0.0))]);
    lands(&doc(&format!("i := Inner()\n{}", over("i.seen"))), &[("m[1]", (4.0, 3.0))]);
    // a private chain made in a copy, and a block of the same copy over it
    lands(&doc("t := Deep()"), &[("t.n[0][0]", (5.0, 0.0)), ("t.n[1][1]", (5.0, 4.0))]);

    // from outside: the chain, the block standing before or after what makes it, and what a
    // block's copy keeps
    refused(&doc(&format!("i := Inner()\n{}", over("i.c"))), "i.c", "i.c");
    refused(&doc(&format!("{}i := Inner()", over("i.c"))), "i.c", "i.c");
    refused(&doc("i := Inner()\nz := point in std.top\nz coincident i.q[1]"), "i.q[1]", "i.q[1]");
    refused(&doc(&format!("t := Deep()\n{}", over("t.d[0]"))), "t.d[0]", "t.d[0]");
    // of one copy of a repeat
    refused(&doc(&format!("repeat 3 as k {{ i := Inner() }}\n{}", over("i[1].c"))),
            "i[1].c", "i[1].c");
    // of an instance made only as a block set aside is expanded, by a block of the same copy
    let holds = |chain: &str| doc(&format!("component Holds() {{\n  i := Inner()\n  \
        repeat e in i.seen {{\n    k := Inner()\n    {}  }}\n}}\nt := Holds()", over(chain)));
    solved(&holds("k.seen"));
    refused(&holds("k.c"), "k.c", "t.k[0].c");
    // one statement, said once for its two copies (#1876); and the later copy's chain is as private
    let named = |errs: Vec<(Code, String)>| errs.iter().filter(|(c, _)| *c == Code::E101).count();
    assert_eq!(named(errors(&holds("k.c"))), 1);
    refused(&format!("{}{}", holds("k.seen"), over("t.k[1].c")), "t.k[1].c", "t.k[1].c");
}
