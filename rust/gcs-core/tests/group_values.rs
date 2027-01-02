//! **A group is a value** (#594): it may be given another name (`small := sizes`), written in
//! braces where a `group` formal takes it (`Bar({length: 2cm, origin: o})`), and handed on from
//! a body that reads it (a file's group passed to a part the body draws), as a number may.
use gcs_core::modules::link;
use gcs_core::program::{elaborate, Elaborated};
use gcs_core::solve::{solve, SolveOpts};
use gcs_core::syntax::parse;
use crate::common::linked::{build, solved};

/// A part drawing its tip `d.length` along `u` from `d.origin`: what each test hands a group to.
const BAR: &str = "\
unit mm
use std
use std.place (horizontal)
component Bar(d: group) {
tip := point hint((d.origin.x + d.length, d.origin.y))
d.origin distance(d.length) tip
d.origin horizontal tip
}
";

/// A module with a number, a group, a name for that group, and parts reading them.
const DIMS: &str = "\
unit mm
use std
use std.place (horizontal)
gap := 3mm
handle := {length: 40mm}
grip := handle
bolts := {n: 4, r: 40mm}
pattern := bolts
component Flange() {
end := {bolts: bolts}
}
component Bar(d: group, origin: point) {
tip := point hint((origin.x + d.length, origin.y))
origin distance(d.length) tip
origin horizontal tip
}
component Pair(origin: point) {
a := Bar(handle, origin)
b := Bar(grip, origin)
c := Bar({length: handle.length / 2}, origin)
}
";

fn read(src: &str) -> Elaborated {
    let (mut prog, errs) = parse(src);
    assert!(errs.is_empty(), "does not parse: {errs:?}\n{src}");
    let linked = link(&mut prog, &mut |name| match name {
        "lib.dims" => Some(DIMS.to_string()),
        _ => gcs_core::library::resolve(name),
    });
    assert!(linked.is_empty(), "{linked:?}");
    elaborate(&prog)
}

fn solved_linked(src: &str) -> Elaborated {
    let mut e = read(src);
    assert!(e.ok(), "{:?}", e.diags);
    assert!(solve(&mut e.sketch, SolveOpts::default()).success);
    e
}

/// Where the point `name` landed, in its plane.
fn at(e: &Elaborated, name: &str) -> (f64, f64) {
    let p = e.map.ent_named(name).unwrap_or_else(|| panic!("no `{name}`"));
    e.sketch.point_xy(p.i())
}

fn near(p: (f64, f64), q: (f64, f64)) -> bool {
    (p.0 - q.0).abs() < 1e-8 && (p.1 - q.1).abs() < 1e-8
}

/// The errors said, as one text.
fn said(e: &Elaborated) -> String {
    e.diags.iter().map(|d| format!("{d:?}\n")).collect()
}

#[test]
fn a_group_may_be_given_another_name() {
    // its members, numbers and geometry, read through either name; a name for a name, even one
    // defined below it
    let e = solved(&format!("{BAR}\
in std.front {{
o := point
fix((7mm, 3mm)) o
sizes := {{length: 2cm, origin: o}}
small := sizes
tiny := smaller
smaller := small
a := Bar(small)
b := Bar(tiny)
q := point
o distance(small.length / 2) q
o horizontal q
}}
"));
    assert!(near(at(&e, "a.tip"), (27.0, 3.0)), "{:?}", at(&e, "a.tip"));
    assert!(near(at(&e, "b.tip"), (27.0, 3.0)), "{:?}", at(&e, "b.tip"));
    let q = at(&e, "q");
    assert!(((q.0 - 7.0).abs() - 10.0).abs() < 1e-8 && (q.1 - 3.0).abs() < 1e-8, "{q:?}");
    // a name adds nothing to solve: the points drawn are the two parts' tips, `o` and `q`
    assert_eq!(e.sketch.points.len(), 4 + crate::common::STD_POINTS);

    // and a module's group, named by its path, or by a name the module gives it
    let e = solved_linked("\
unit mm
use std
use std.place (horizontal)
use lib.dims
in std.front {
o := point
fix((0mm, 0mm)) o
hd := lib.dims.handle
a := lib.dims.Bar(hd, o)
b := lib.dims.Bar(lib.dims.grip, o)
}
");
    assert!(near(at(&e, "a.tip"), (40.0, 0.0)), "{:?}", at(&e, "a.tip"));
    assert!(near(at(&e, "b.tip"), (40.0, 0.0)), "{:?}", at(&e, "b.tip"));
}

#[test]
fn a_group_may_be_written_where_it_is_taken() {
    // at the root, and in a body over its own formals — what was named only to be passed once
    let e = solved(&format!("{BAR}\
component Offset(d: group, o: Length) {{
part := Bar({{length: d.length + 2 * o, origin: d.origin}})
}}
in std.front {{
o := point
fix((7mm, 3mm)) o
a := Bar({{length: 2cm, origin: o}})
b := Offset({{length: 10mm, origin: o}}, o: 5mm)
}}
"));
    assert!(near(at(&e, "a.tip"), (27.0, 3.0)), "{:?}", at(&e, "a.tip"));
    assert!(near(at(&e, "b.part.tip"), (27.0, 3.0)), "{:?}", at(&e, "b.part.tip"));
    assert_eq!(e.sketch.points.len(), 3 + crate::common::STD_POINTS);

    // a group in place in it, read as one named is
    let e = solved(&format!("{BAR}\
component Nested(d: group) {{
part := Bar(d.bar)
}}
in std.front {{
o := point
fix((7mm, 3mm)) o
n := Nested({{bar: {{length: 2cm, origin: o}}}})
}}
"));
    assert!(near(at(&e, "n.part.tip"), (27.0, 3.0)), "{:?}", at(&e, "n.part.tip"));

    // an interface judges it at the argument, naming the formal
    let typed = "\
unit mm
use std
use std.place (horizontal)
interface Size { length: Length }
interface Layout {
  origin: point
  size: Size
}
component Bar(d: Layout) {
tip := point hint((d.origin.x + d.size.length, d.origin.y))
d.origin distance(d.size.length) tip
d.origin horizontal tip
}
in std.front {
o := point
fix((7mm, 3mm)) o
";
    let e = solved(&format!("{typed}a := Bar({{origin: o, size: {{length: 2cm}}}})\n}}\n"));
    assert!(near(at(&e, "a.tip"), (27.0, 3.0)), "{:?}", at(&e, "a.tip"));
    let e = build(&format!("{typed}a := Bar({{origin: o, size: {{length: 2deg}}}})\n}}\n"));
    assert!(said(&e).contains("`d.size.length` is Length, and this is Angle"), "{}", said(&e));
    let e = build(&format!("{typed}a := Bar({{origin: o}})\n}}\n"));
    assert!(said(&e).contains("`d` has no `size`, which `Layout` asks for"), "{}", said(&e));
    assert!(!said(&e).contains('#'), "a key no source writes is said: {}", said(&e));

    // braces are no argument for a formal that takes no group
    let e = build("use std\ncomponent P(a: point) { }\nin std.front {\np := P({x: 1})\n}\n");
    assert!(said(&e).contains("`a` takes no group"), "{}", said(&e));
}

#[test]
fn a_body_hands_on_the_groups_of_its_file() {
    // a file's group read by a body is a group argument there too, by its name or a name for it
    let e = solved(&format!("{BAR}\
sizes := {{length: 2cm}}
component Pair(o: point) {{
mine := sizes
a := Bar({{length: sizes.length, origin: o}})
b := Bar({{length: mine.length / 2, origin: o}})
c := Hand(sizes, o)
}}
component Hand(s: group, o: point) {{
part := Bar({{length: s.length, origin: o}})
}}
in std.front {{
o := point
fix((7mm, 3mm)) o
p := Pair(o)
}}
"));
    assert!(near(at(&e, "p.a.tip"), (27.0, 3.0)), "{:?}", at(&e, "p.a.tip"));
    assert!(near(at(&e, "p.b.tip"), (17.0, 3.0)), "{:?}", at(&e, "p.b.tip"));
    assert!(near(at(&e, "p.c.part.tip"), (27.0, 3.0)), "{:?}", at(&e, "p.c.part.tip"));

    // a module's body hands on the module's groups, and a body the groups of a module its
    // file uses, by their paths
    let e = solved_linked("\
unit mm
use std
use std.place (horizontal)
use lib.dims
component Mine(o: point) {
a := lib.dims.Bar(lib.dims.handle, o)
}
in std.front {
o := point
fix((0mm, 0mm)) o
p := lib.dims.Pair(o)
m := Mine(o)
}
");
    for (name, x) in [("p.a.tip", 40.0), ("p.b.tip", 40.0), ("p.c.tip", 20.0), ("m.a.tip", 40.0)] {
        assert!(near(at(&e, name), (x, 0.0)), "{name}: {:?}", at(&e, name));
    }

    // a formal hides the file's group of its name, as it hides a constant
    let e = solved(&format!("{BAR}\
sizes := {{length: 2cm}}
component Hand(sizes: group, o: point) {{
part := Bar({{length: sizes.length, origin: o}})
}}
in std.front {{
o := point
fix((7mm, 3mm)) o
h := Hand({{length: 1cm}}, o)
}}
"));
    assert!(near(at(&e, "h.part.tip"), (17.0, 3.0)), "{:?}", at(&e, "h.part.tip"));

    // but a group naming the file's geometry is its drawing, which a body is handed or not
    let e = build(&format!("{BAR}\
in std.front {{
o := point
}}
geo := {{length: 2cm, origin: o}}
component Pair() {{
a := Bar(geo)
}}
p := Pair()
"));
    assert!(said(&e).contains("`geo` names geometry of the file"), "{}", said(&e));
}

#[test]
fn a_group_read_as_a_number_is_said_to_be_one() {
    let e = read("unit mm\nuse lib.dims\nx := lib.dims.handle * 2\n");
    assert!(said(&e).contains("`lib.dims.handle` is a group, and a group is not a number"),
            "{}", said(&e));
    let e = build("unit mm\nsizes := {length: 2cm}\nx := sizes + 1mm\n");
    assert!(said(&e).contains("`sizes` is a group, and a group is not a number: read one of its \
                               members, as `sizes.length`"), "{}", said(&e));
}

/// **A group's member may name a member of the group of an instance its body writes** (#904,
/// A1): `HypoidPair` handed its caller the margins its balance read as `margins := {pinion_mean:
/// balance.margins.pinion_mean, …}`, one level into `balance`, so the caller read
/// `pair.margins.pinion_mean` and never `pair.balance.…` (W204).  The inner group's own aliases
/// are made as the instance is expanded, after the outer group's, and the outer member is read
/// through them once they are in.
#[test]
fn a_group_member_may_name_a_member_of_an_instances_group() {
    let e = solved("\
unit mm
use std
use std.place (horizontal)
component Inner() {
  in std.front {
    c := point
    fix((7mm, 3mm)) c
  }
  m := {k: c}
}
component Outer() {
  i := Inner()
  m := {k: i.m.k}
}
o := Outer()
in std.front {
  q := point
  o.m.k distance(10mm) q
  o.m.k horizontal q
}
");
    let q = at(&e, "q");
    assert!(((q.0 - 7.0).abs() - 10.0).abs() < 1e-8 && (q.1 - 3.0).abs() < 1e-8, "{q:?}");
}

/// A part whose port hands on `bolts`, a table its file, its body or its caller has, and a part
/// drawing the circle a port's table gives.  `{}` is what stands in the port.
fn port(head: &str, bolts: &str, rest: &str) -> String {
    format!("\
unit mm
use std
{head}
component Ring(port: group) {{
  in std.front {{
    c := fix((0mm, 0mm)) point
    k := circle(center: c)
    radius(port.bolts.r) k
  }}
}}
component Part(given: group, q: Length = 1mm) {{
  in std.front {{ at := fix((7mm, 3mm)) point }}
  mine := {{n: 4, r: q * 2}}
  end := {{at: at, bolts: {bolts}}}
}}
in std.front {{ o := fix((0mm, 0mm)) point }}
{rest}
")
}

/// The circle `k` at the root, of radius `r`.
fn circle(r: &str) -> String {
    format!("in std.front {{\nk := circle(center: o)\nradius({r}) k\n}}\n")
}

/// The radius of the circle `name`.
fn radius(e: &Elaborated, name: &str) -> f64 {
    let k = e.map.ent_named(name).unwrap_or_else(|| panic!("no `{name}`: {}", said(e)));
    e.sketch.radius_value(k)
}

#[track_caller]
fn draws(src: &str, name: &str, r: f64) {
    let e = solved_linked(src);
    assert!((radius(&e, name) - r).abs() < 1e-8, "{name}: {}\n{src}", radius(&e, name));
}

/// **A group's member that names a group is that group** (#1984): a port hands on a table that
/// exists, and its numbers are read through it from outside the part, whoever wrote the table.
#[test]
fn a_port_hands_on_a_group_that_exists() {
    let table = "bolts := {n: 4, r: 40mm}";
    let (none, given) = ("part := Part({r: 1mm})\n", "part := Part(bolts)\n");
    let of_body = "part := Part({r: 1mm}, q: 20mm)\n";
    let read = circle("part.end.bolts.r");
    for (head, bolts, call) in [
        // written there, the file's, the body's (over a number the call gives), and the caller's
        // by name and in place
        ("", "{n: 4, r: 40mm}", none),
        (table, "bolts", none),
        ("", "mine", of_body),
        (table, "given", given),
        ("", "given", "part := Part({n: 4, r: 40mm})\n"),
        // imported, by its path, bare, and as a name the module gives it
        ("use lib.dims", "lib.dims.bolts", none),
        ("use lib.dims (bolts)", "bolts", none),
        ("use lib.dims", "lib.dims.pattern", none),
    ] {
        draws(&port(head, bolts, &format!("{call}{read}")), "k", 40.0);
        // a count as well as a length
        if bolts != "lib.dims.pattern" {
            let n = circle("part.end.bolts.n * 1mm");
            draws(&port(head, bolts, &format!("{call}{n}")), "k", 4.0);
        }
        // and the port handed whole to another part
        draws(&port(head, bolts, &format!("{call}r := Ring(part.end)\n")), "r.k", 40.0);
    }
    // a module's own part, handing on its module's table
    draws(&port("use lib.dims", "mine", &format!("part := lib.dims.Flange()\n{read}")), "k", 40.0);
}

#[test]
fn a_group_is_read_through_however_many_names() {
    let table = "bolts := {n: 4, r: 40mm}\ndeep := {a: {b: bolts}}";
    let part = "part := Part(bolts)\n";
    for (bolts, read) in [
        ("{x: {y: bolts}}", "part.end.bolts.x.y.r"),
        ("deep", "part.end.bolts.a.b.r"),
        ("deep.a", "part.end.bolts.b.r"),
    ] {
        draws(&port(table, bolts, &format!("{part}{}", circle(read))), "k", 40.0);
    }
    // a group of the caller's with the part's as a member, read there and handed on
    let e = "e := {bolts: part.end.bolts}\n";
    draws(&port(table, "bolts", &format!("{part}{e}{}", circle("e.bolts.r"))), "k", 40.0);
    draws(&port(table, "bolts", &format!("{part}{e}r := Ring(e)\n")), "r.k", 40.0);
    // through a part drawing the part, and one handing on what it is handed
    let outer = "component Outer() {\n  part := Part(bolts)\n  \
                 end := {bolts: part.end.bolts}\n}\n\
                 component Hold(p: group) {\n  e := {bolts: p.end.bolts}\n  \
                 r := Ring(e)\n}\n";
    for bolts in ["bolts", "given"] {
        let src = |rest: &str| port(table, bolts, &format!("{outer}{rest}"));
        draws(&src(&format!("x := Outer()\n{}", circle("x.end.bolts.r"))), "k", 40.0);
        draws(&src(&format!("x := Outer()\n{}", circle("x.part.end.bolts.r"))), "k", 40.0);
        draws(&src("x := Outer()\nr := Ring(x.end)\n"), "r.k", 40.0);
        draws(&src(&format!("{part}h := Hold(part)\n")), "h.r.k", 40.0);
        draws(&src(&format!("{part}h := Hold(part)\n{}", circle("h.e.bolts.r"))), "k", 40.0);
    }
    // a number of a part handed such a group, read from outside both
    let inner = "component In(port: group) {\n  w := port.bolts.r / 2\n}\n\
                 component Out() {\n  in std.front { c := point hint((1mm, 1mm))\n  \
                 fix((0mm, 0mm)) c }\n  end := {at: c, bolts: bolts}\n  i := In(end)\n}\n";
    draws(&port(table, "bolts", &format!("{inner}x := Out()\n{}", circle("x.i.w"))), "k", 20.0);
}

#[test]
fn a_group_named_in_a_group_lacks_what_it_lacks() {
    let table = "bolts := {n: 4, r: 40mm}";
    for bolts in ["{n: 4, r: 40mm}", "bolts", "mine", "given"] {
        let e = read(&port(table, bolts,
                           &format!("part := Part(bolts)\n{}", circle("part.end.bolts.rr"))));
        let said = said(&e);
        assert!(said.contains("E101") && said.contains("`part.end.bolts.rr` is not defined"),
                "{bolts}: {said}");
    }
    // a formal typed by an interface has what that declares
    let typed = port(&format!("interface Count {{ n: Int }}\n{table}"), "given",
                     &format!("part := Part(bolts)\n{}", circle("part.end.bolts.r")));
    let e = read(&typed.replace("given: group", "given: Count"));
    assert!(said(&e).contains("`part.end.bolts.r` is not defined"), "{}", said(&e));
    // and a number given to a part as what the part hands on is made of itself
    let e = read(&port("", "given", "part := Part({r: part.end.bolts.r})\n"));
    assert!(said(&e).contains("E041"), "{}", said(&e));
}


/// A group made of itself is said to be, and not read without end from outside its body.
#[test]
fn a_group_made_of_itself_is_read_to_an_end() {
    let e = read("unit mm\nuse std\ncomponent In(g: group) {\n  w := g.x.r\n}\n\
                  component Out() {\n  g := {x: g}\n  i := In(g)\n}\n\
                  o := Out()\nz := o.i.w\n");
    assert!(said(&e).contains("E041"), "{}", said(&e));
}
