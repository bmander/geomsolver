//! Components are closed over their arguments; groups bundle numbers and geometry aliases.
use gcs_core::{library, program, solve, syntax, diagnose};
use crate::common::linked::{build, solved};
#[test]
fn groups_pass_units_and_geometry_without_copying_it() {
    let mut e = solved("\
unit mm
use std
use std.place (horizontal)
component Bar(d: group) gives (tip: point) {
tip := point hint((d.origin.x + d.length, d.origin.y))
d.origin distance(d.length) tip
d.origin horizontal tip
}
in std.front {
part := Bar(design)
design := {length: width, origin: o}
width := 2cm
o := point
fix((7mm, 3mm)) o
}
");
    assert_eq!(e.sketch.points.len(), 2 + crate::common::STD_POINTS);
    let tip = e.sketch.point_xy(e.map.ent_named("part.tip").unwrap().i());
    assert!((tip.0 - 27.0).abs() < 1e-8 && (tip.1 - 3.0).abs() < 1e-8, "{tip:?}");
    assert_eq!(diagnose::diagnose(&mut e.sketch, Default::default()).dof, 0);
}
#[test]
fn nested_groups_forward_through_components_and_repetitions() {
    let src = "\
unit mm
use std
component Inner(d: group) {
tip := point hint(at: d.frame.axes, (d.sizes.width, 0mm))
ax := line(d.frame.u.p1, d.frame.u.p2)
tip in ax
d.frame.u.p1 distance(d.sizes.width) tip
}
component Outer(d: group) { repeat 2 { Inner(d) } }
in std.front {
o := point
fix((0, 0)) o
t := point
fix((40, 0)) t
frame := std.Turned(o, t)
Outer(design)
}
design := {frame: frame, sizes: sizes}
sizes := {width: 12mm}
";
    let e = solved(src);
    // the two tips, beside what the frame and the standard datums make
    let without = solved(&src.replace("Outer(design)\n", ""));
    assert_eq!(e.sketch.points.len(), without.sketch.points.len() + 2);
    let tips: Vec<_> = (0..e.sketch.points.len())
        .filter(|&i| e.map.name_of(gcs_core::model::EntRef::point(i)).is_some_and(|n| n.ends_with(".tip")))
        .collect();
    for i in tips {
        let (x, y) = e.sketch.point_xy(i);
        assert!((x - 12.0).abs() < 1e-9 && y.abs() < 1e-9, "{x} {y}");
    }
}
#[test]
fn layout_instances_can_be_passed_forward_without_an_extra_solve() {
    let mut e = solved("\
use std
component Layout() gives (a: point, b: point) { a := point
fix((0, 0)) a
b := point hint((20, 0))
a level(v) b
a distance(20, along: u) b }
component Part(layout: group) gives (bar: line) { bar := line(layout.a, layout.b) }
in std.front {
part := Part(layout)
layout := Layout()
}
");
    assert_eq!(e.sketch.points.len(), 2 + crate::common::STD_POINTS);
    assert_eq!(e.sketch.lines.len(), 1);
    assert_eq!(diagnose::diagnose(&mut e.sketch, Default::default()).dof, 0);
}
#[test]
fn components_cannot_capture_global_unknowns_or_geometry() {
    for src in [
        "use std\nparam length: Scalar hint(20)\ncomponent Bad() { a := point\nb := point\na distance(length) b }\nin std.front {\nb := Bad()\n}\n",
        "use std\nin std.front {\na := point\n}\ncomponent Bad() { fix((0, 0)) a }\nin std.front {\nb := Bad()\n}\n",
        "use std\ncomponent Inner() { fix((0, 0)) a }\ncomponent Outer() { a := point\ni := Inner() }\nin std.front {\no := Outer()\n}\n",
        "use std\nparam length: Scalar hint(20)\ncomponent Bad() { width := length / 2\na := point }\nin std.front {\nb := Bad()\n}\n",
    ] { assert!(!build(src).ok(), "captured ambient value: {src}"); }
}

/// **A definition reads the constants of its file** (#461 PC1): the document's own values and
/// groups' numbers, worked out while elaborating, are part of what a component or a word is, as
/// a number written in its body is — read with no argument to hand them in.
#[test]
fn a_definition_reads_the_constants_of_its_file() {
    let e = solved("\
unit mm
use std
use std.place (horizontal)
w := 7mm
half := w / 2
dims := {r: 3mm}
a apart b := a distance(half) b
component Arm(o: point) gives (tip: point) {
  tip := point hint((5, 0))
  o distance(w + dims.r) tip
  o horizontal tip
  mid := point hint((2, 0))
  o apart mid
  o horizontal mid
}
in std.front {
  o := point
  fix((0, 0)) o
}
arm := Arm(o) in std.front
");
    let x = |n: &str| e.sketch.point_xy(e.map.ent_named(n).unwrap().i()).0.abs();
    assert!((x("arm.tip") - 10.0).abs() < 1e-9, "{}", x("arm.tip"));
    assert!((x("arm.mid") - 3.5).abs() < 1e-9, "{}", x("arm.mid"));
}

/// A curve's body is a definition like any other (#46): computed, stated by constraints, traced
/// off a drawn instance or written in place, in a plane or in space, and through a component it
/// calls, it reads the constants of its file.
#[test]
fn a_traced_body_reads_the_constants_of_its_file() {
    let head = "\
unit mm
use std
use std.place (horizontal)
arm := 30mm
dims := {lift: arm / 6}
component Computed(o: point, u: Angle) gives (p: point) {
  p := point(x: o.x + arm * cos(u), y: o.y + arm * sin(u) + dims.lift)
}
component Rod(o: point, u: Angle) gives (tip: point) {
  tip := point hint((arm * cos(u), arm * sin(u)))
  datum := line(o, tip)
  length(arm) datum
  e := point hint((10, 0))
  h := line(o, e)
  horizontal h
  length(10mm) h
  h angle(u) datum
}
component Placed(o: point, u: Angle) gives (p: point) {
  p := point hint((arm * cos(u), arm * sin(u)))
  rod := Rod(o, u: u)
  p coincident rod.tip
}
component InSpace(o: point, x: line, y: line, z: line, u: Angle) gives (p: point) {
  p := point hint((arm * cos(u), arm * sin(u), dims.lift))
  o distance(arm * cos(u), along: x) p
  o distance(arm * sin(u), along: y) p
  o distance(dims.lift, along: z) p
}
in std.front {
  o := point
  fix((0, 0)) o
}
";
    let at = |tail: &str| {
        let e = solved(&format!("{head}{tail}"));
        let c = e.map.ent_named("path").unwrap();
        e.sketch.curve_point(c.i(), 60.0)
    };
    let (x, y) = (15.0, 15.0 * 3.0f64.sqrt());
    for (tail, lift) in [
        ("path := trace(Computed(o, u: 0deg).p over u in (0deg, 90deg))\n", 5.0),
        ("path := trace(Placed(o, u: 0deg).p over u in (0deg, 90deg))\n", 0.0),
        ("leg := Placed(o) in std.front\npath := trace(leg.p over u in (0deg, 90deg))\n", 0.0),
    ] {
        let p = at(tail);
        assert!((p.0 - x).abs() < 1e-9 && (p.1 - y - lift).abs() < 1e-9, "{tail}{p:?}");
    }
    let e = solved(&format!("{head}\
c := point
fix((0, 0, 0)) c
xe := point
fix((10, 0, 0)) xe
ye := point
fix((0, 10, 0)) ye
ze := point
fix((0, 0, 10)) ze
xl := line(c, xe)
yl := line(c, ye)
zl := line(c, ze)
path := trace(InSpace(c, xl, yl, zl).p over u in (0deg, 90deg))
"));
    let i = e.map.ent_named("path").unwrap();
    assert_eq!(i.kind, gcs_core::model::EntKind::Traced);
    for q in gcs_core::overview::traced_polyline(&e.sketch, i.i(), 1.0) {
        assert!((q[0].hypot(q[1]) - 30.0).abs() < 1e-6 && (q[2] - 5.0).abs() < 1e-6, "{q:?}");
    }
}

/// And no more than the constants: a number of the file that is an unknown is a traced body's
/// only through a formal, refused as a drawn definition's is.
#[test]
fn a_traced_body_reads_no_unknown_of_its_file() {
    let e = build("\
unit mm
use std
param arm: Length hint(30mm)
component Fam(o: point, u: Angle) gives (p: point) {
  p := point(x: o.x + arm * cos(u), y: o.y + arm * sin(u))
}
in std.front {
  o := point
  fix((0, 0)) o
}
path := trace(Fam(o, u: 0deg).p over u in (0deg, 90deg))
");
    assert!(e.errors().any(|d| d.code.as_str() == "E103"
        && d.message.contains("`arm` is not something this curve can read")), "{:?}", e.diags);
}

/// A formal or a number of the body by the name of a constant hides it: what the call hands in,
/// and what the body says, is what it reads.
#[test]
fn a_formal_hides_a_constant() {
    let e = solved("\
unit mm
use std
use std.place (horizontal)
w := 7mm
component Arm(o: point, w: Length) gives (tip: point) {
  tip := point hint((5, 0))
  o distance(w) tip
  o horizontal tip
}
component Own(o: point) {
  w := 2mm
  tip := point hint((5, 0))
  o distance(w) tip
  o horizontal tip
}
in std.front {
  o := point
  fix((0, 0)) o
}
arm := Arm(o, w: 4mm) in std.front
own := Own(o) in std.front
");
    let x = |n: &str| e.sketch.point_xy(e.map.ent_named(n).unwrap().i()).0.abs();
    assert!((x("arm.tip") - 4.0).abs() < 1e-9 && (x("own.tip") - 2.0).abs() < 1e-9);
}

/// **Only constants** (#461 PC2): a number that is or reads an unknown of the drawing is no
/// constant, and a definition reading one is told so (E103); nor are the numbers of the root's
/// instances (`ball.r`), nor what the file's `preview` states, which a document using the file
/// would not have.
#[test]
fn a_definition_reads_no_unknown_no_instance_number_and_no_preview_value() {
    let refused = |src: &str, needle: &str| {
        let e = build(src);
        assert!(e.errors().any(|d| d.code.as_str() == "E103" && d.message.contains(needle)),
            "{src}\n{:?}", e.diags);
    };
    refused("\
unit mm
use std
param k: Length hint(3mm)
twice := 2 * k
component C(o: point) {
  p := point
  o distance(twice) p
}
in std.front {
  o := point
}
c := C(o) in std.front
", "`twice` is an unknown of the drawing, and a definition reads only constants");
    refused("\
unit mm
use std
component Ball(c: point, r: Length) gives (r: Length) {
  k := circle(center: c)
  radius(r) k
}
component C(o: point) {
  p := point
  o distance(ball.r) p
}
in std.front {
  o := point
}
ball := Ball(o, r: 5mm) in std.front
c := C(o) in std.front
", "outside this component");
    refused("\
unit mm
use std
component C(o: point) {
  p := point
  o distance(shown) p
}
preview {
  shown := 4mm
  in std.front {
    o := point
  }
  c := C(o) in std.front
}
", "outside this component");
}
#[test]
fn groups_reject_missing_duplicate_and_wrong_kind_members() {
    for src in [
        "use std\ncomponent Bad(d: group) { a := point }\nin std.front {\nb := Bad()\n}\n",
        "use std\ncomponent Bad(d: group) { a := point }\nin std.front {\np := point\nb := Bad(p)\n}\n",
        "use std\ncomponent Bad(d: group) { a := point\nb := point\na distance(d.missing) b }\ndims := {width: 20}\nin std.front {\nb := Bad(dims)\n}\n",
        "dims := {width: 20, width: 30}",
        "dims := group(width: 20)",
        "unit mm\nuse std\ncomponent Bad(d: group) { a := point\nb := point\na distance(d.width) b }\ndims := {width: 20deg}\nin std.front {\nb := Bad(dims)\n}\n",
    ] { assert!(!build(src).ok(), "accepted invalid group: {src}"); }
}
/// A group's braces hold a list of members, not a body of statements: like an argument list,
/// it may run across lines (a trailing comma too), and it may stand inside a body's braces.
#[test]
fn a_group_may_be_written_across_lines() {
    let e = solved("\
unit mm
use std
use std.place (horizontal)
component Bar(d: group) gives (tip: point) {
tip := point hint((d.origin.x + d.length, d.origin.y))
d.origin distance(d.length) tip
d.origin horizontal tip
}
component Host(o: point) {
  design := {
    length: 2cm,
    origin: o,
  }
part := Bar(design)
}
in std.front {
o := point
fix((7mm, 3mm)) o
h := Host(o)
}
");
    let tip = e.sketch.point_xy(e.map.ent_named("h.part.tip").unwrap().i());
    assert!((tip.0 - 27.0).abs() < 1e-8 && (tip.1 - 3.0).abs() < 1e-8, "{tip:?}");
}
#[test]
fn groups_round_trip_in_source() {
    let src = "dims := {width: 20mm, origin: o}\n";
    let (p, errors) = crate::common::parse(src);
    assert!(errors.is_empty());
    let mut text = String::new();
    syntax::write_stmt_to(&mut text, &p.root().body[0].kind).unwrap();
    assert_eq!(text.trim(), src.trim());
}

#[test]
fn layout_groups_resolve_nested_and_indexed_members_forward() {
    let e = solved(r#"use std

component Layout() gives (p: point) {
  repeat 2 as i {
    p := point
    fix((i * 20, 0)) p
  }
}
component Part(d: group) gives (bar: line) {
  local := {layout: d.layout}
  bar := line(local.layout.p[0], local.layout.p[1])
}
in std.front {
part := Part(design)
design := {layout: sketch}
sketch := Layout()
}
"#);
    assert_eq!(e.sketch.points.len(), 2 + crate::common::STD_POINTS);
    assert_eq!(e.sketch.lines.len(), 1);
}

#[test]
fn groups_do_not_create_new_unknowns_or_hide_invalid_definitions() {
    for src in [
        "bad := {member: missing}",
        "bad := {self: bad}",
        "a := {next: b}\nb := {next: a}",
        "use std\ndims := {width: 20}\nin std.front {\ndims := point\n}\n",
        "dims := {width: 20}\ndims := 3",
        "use std\ncomponent Empty() {}\ndims := {width: 20}\nin std.front {\ndims := Empty()\n}\n",
        "use std\ncomponent Bad(d: group) { d := {width: 30} }\ndims := {width: 20}\nin std.front {\nb := Bad(dims)\n}\n",
        "use std\ncomponent Bad(d: group) \
            gives (p: point) { p := point }\ndims := {width: 20}\nin std.front {\nb := Bad(dims, d: dims)\n}\n",
        "use std\ndims := {width: 20}\nin std.front {\na := point\nb := point\na distance(dims.missing) b\n}\n",
    ] { assert!(!build(src).ok(), "accepted invalid group: {src}"); }
}

#[test]
fn nested_calls_receive_only_the_arguments_written_at_the_call() {
    assert!(!build(r#"
component Inner() { border := line(p, next.p) }
cycle 3 {
  p := point
  part := Inner()
}
"#).ok());
    let e = solved(r#"
component Inner(a: point, b: point) { border := line(a, b) }
cycle 3 as i {
  p := point
  fix(x == i * 20, y == 0) p
  part := Inner(p, next.p)
}
"#);
    assert_eq!(e.sketch.points.len(), 3);
    assert_eq!(e.sketch.lines.len(), 3);
}

#[test]
fn groups_keep_free_formals_local_and_preserve_dimension_types() {
    let e = build(r#"
unit mm
use std
component Part(width: Length) gives (a: point) {
  dims := {width: width}
  a := point
  b := point
  fix((0, 0)) a
  a level(v) b
  a distance(dims.width, along: u) b
}
in std.front {
one := Part()
two := Part()
}
"#);
    assert!(e.ok(), "{:?}", e.diags);
    assert_eq!(e.sketch.free_vars.keys().map(String::as_str).collect::<Vec<_>>(), vec!["one.width", "two.width"]);
    for src in [
        "unit mm\nuse std\ndims := {width: 20mm}\ncomponent Bad(d: group) { a := point\nb := point\na distance(d.width + 1deg) b }\nin std.front {\nb := Bad(dims)\n}\n",
        "unit mm\nuse std\ndims := {width: -8mm}\nin std.front {\na := point\nb := point\nax := line(a,b)\n}\ncomponent Bad(ax: line,d: group) \
            gives (p: point) { p := point\np distance(d.width) ax }\nin std.front {\nb := Bad(ax,dims)\n}\n",
        "use std\ncomponent Bad(u: Angle) \
            gives (p: point) { p := point(x: std.origin.x + cos(u), y: sin(u)) }\nc := trace(Bad().p over u in (0,90))",
    ] { assert!(!build(src).ok(), "accepted invalid component: {src}"); }
}

#[test]
fn numeric_groups_preserve_derived_dimensions() {
    let e = solved(r#"
unit mm
use std
use std.place (horizontal)
dims := {area: 400mm * 1mm, root: sqrt(16mm)}
component Part(d: group) gives (a: point) {
  length := sqrt(d.area) + d.root * d.root
  a := point
  fix((0, 0)) a
  b := point hint((length, 0))
  a distance(length, along: u) b
  a horizontal b
}
in std.front {
p := Part(dims)
}
"#);
    let (x, _) = e.sketch.point_xy(e.map.ent_named("p.b").unwrap().i());
    assert!((x - 36.0).abs() < 1e-8, "{x}");
}

#[test]
fn standard_centered_rectangle_has_dimensioned_sides_and_its_diagonal_named() {
    let mut e = build("unit mm\nuse std\nuse std.shapes\nin std.front {\nc := point\nfix((7mm, -3mm)) c\nr := std.shapes.CenteredRectangle(c, w: 20mm, h: 12mm)\n}\n");
    assert!(e.ok(), "{:?}", e.diags);
    for i in 0..e.sketch.points.len() {
        for (axis, param) in e.sketch.point_params(i).into_iter().enumerate() {
            if !e.sketch.params[param as usize].fixed {
                e.sketch.params[param as usize].value += 0.2 * ((i * 5 + axis) as f64).sin();
            }
        }
    }
    assert!(solve::solve(&mut e.sketch, Default::default()).success);
    assert_eq!(diagnose::diagnose(&mut e.sketch, Default::default()).dof, 0);
    for (name, expected) in [("r.a", (-3.0, -9.0)), ("r.c", (17.0, 3.0))] {
        let actual = e.sketch.point_xy(e.map.ent_named(name).unwrap().i());
        assert!((actual.0 - expected.0).abs() < 1e-7 && (actual.1 - expected.1).abs() < 1e-7, "{actual:?}");
    }
    assert!(e.map.entity_path(&e.sketch, "r.loop").is_some());
    assert!(e.map.entity_path(&e.sketch, "r.diagonal").is_some());
    assert!(e.sketch.roles_of(e.map.ent_named("r.diagonal").unwrap()).construction);
    assert!(!e.sketch.roles_of(e.map.ent_named("c").unwrap()).construction);
}

/// A group's member may be a group written in place: its members are reached through the
/// outer group (`d.cyl.bore`), and it is a group of its own, handed on as `dims.cyl`.  Three
/// levels deep, across lines, and with geometry beside the numbers.
#[test]
fn a_group_member_may_be_a_group_written_in_place() {
    let e = solved("\
unit mm
use std
use std.place (horizontal)
component Bar(d: group) gives (tip: point) {
tip := point hint((d.at.x + d.size.length, d.at.y))
d.at distance(d.size.length) tip
d.at horizontal tip
}
component Pin(s: group) {
q := point hint((s.length, 9mm))
fix(x == 0mm) q
s.at distance(s.length) q
}
in std.front {
o := point
fix((7mm, 3mm)) o
design := {
  bar: {
    at: o,
    size: {length: 2cm, half: 1cm},
  },
pin: {length: design.bar.size.half, at: o},
}
part := Bar(design.bar)
pin := Pin(design.pin)
}
");
    let tip = e.sketch.point_xy(e.map.ent_named("part.tip").unwrap().i());
    assert!((tip.0 - 27.0).abs() < 1e-8 && (tip.1 - 3.0).abs() < 1e-8, "{tip:?}");
    let q = e.sketch.point_xy(e.map.ent_named("pin.q").unwrap().i());
    assert!((q.0 - 0.0).abs() < 1e-8 && ((q.0 - 7.0).hypot(q.1 - 3.0) - 10.0).abs() < 1e-8, "{q:?}");
    // the members alias and add nothing: the two points drawn, beside `o`
    assert_eq!(e.sketch.points.len(), 3 + crate::common::STD_POINTS);
}

/// Written in place or defined by name and referred to, a nested group is the same group.
#[test]
fn a_group_in_place_reads_as_one_referred_to() {
    let tail = "\
use std
use std.place (horizontal)
component Bar(d: group) gives (tip: point) {
tip := point hint((d.at.x + d.size.length, d.at.y))
d.at distance(d.size.length) tip
d.at horizontal tip
}
in std.front {
o := point
fix((7, 3)) o
part := Bar(design.bar)
}
";
    let place = solved(&format!("design := {{bar: {{at: o, size: {{length: 20mm}}}}}}\n{tail}"));
    let named = solved(&format!(
        "size := {{length: 20mm}}\nbar := {{at: o, size: size}}\ndesign := {{bar: bar}}\n{tail}"));
    let at = |e: &program::Elaborated| e.sketch.point_xy(e.map.ent_named("part.tip").unwrap().i());
    assert_eq!(at(&place), at(&named));
}

#[test]
fn a_group_in_place_round_trips_in_source() {
    let src = "dims := {bore: 16mm, cyl: {ax: datum, wall: {t: 2mm}}}\n";
    let (p, errors) = crate::common::parse(src);
    assert!(errors.is_empty(), "{errors:?}");
    let mut text = String::new();
    syntax::write_stmt_to(&mut text, &p.root().body[0].kind).unwrap();
    assert_eq!(text.trim(), src.trim());
}

#[test]
fn a_group_in_place_is_refused_where_a_group_would_be() {
    for src in [
        // every member named, at every level
        "dims := {cyl: {16mm}}",
        // one name per member, at every level
        "dims := {cyl: {bore: 16, bore: 20}}",
        "dims := {cyl: {bore: 16}, cyl: {bore: 20}}",
        // a member that is not there
        "use std\ndims := {cyl: {bore: 16}}\nin std.front {\na := point\nb := point\na distance(dims.cyl.wall) b\n}\n",
        // braces in a call: a group is given by name
        "use std\ncomponent Bar(d: group) { a := point }\nin std.front {\nb := Bar(d: {w: 20})\n}\n",
    ] { assert!(!build_or_parse_fails(src), "accepted invalid group: {src}"); }
}

/// Whether `src` parses and elaborates cleanly.
fn build_or_parse_fails(src: &str) -> bool {
    let (p, errors, linked) = library::parse_linked(src);
    errors.is_empty() && linked.is_empty() && program::elaborate(&p).ok()
}

/// A closed component passing on a name it cannot see is told so at the argument, which names
/// the formal it was for — not where the callee reads the formal, where nothing is wrong (#253).
#[test]
fn a_name_a_component_cannot_see_is_said_at_the_argument() {
    let src = "\
unit mm
use std
component Inner(view: plane) gives (m: point) {
  in view {
    m := point
  }
}
component Outer() gives (i: group) {
  i := Inner(top)
}
top := plane(u: std.x, v: std.y)
o := Outer()
";
    let e = build(src);
    let at = src.find("(top)").unwrap() + 1;
    assert_eq!(e.diags.len(), 1, "{:?}", e.diags);
    let d = &e.diags[0];
    let (lo, hi) = (d.span.lo as usize, d.span.hi as usize);
    assert_eq!((d.code, lo, hi), (program::Code::E101, at, at + "top".len()), "{d:?}");
    for word in ["`Outer`", "`top`", "`Inner`", "`view`", "closed"] {
        assert!(d.message.contains(word), "{word}: {}", d.message);
    }
    // a name that is nowhere is said at the argument too, and a body reading its formal in a
    // declaration is not told again
    for (src, arg) in [
        ("unit mm\nuse std\ncomponent Inner(q: point) \
            gives (m: point, q: point) {\n  m := point\n  l := line(q, m)\n}\n\
          in std.front {\no := Inner(zork)\n}\n", "zork"),
        ("unit mm\nuse std\ncomponent Inner(view: plane) \
            gives (m: point) {\n  in view {\n    m := point\n  }\n}\n\
          o := Inner(zork)\n", "zork"),
    ] {
        let e = build(src);
        let at = src.find(&format!("({arg})")).unwrap() + 1;
        let spans: Vec<_> =
            e.diags.iter().map(|d| (d.span.lo as usize, d.span.hi as usize)).collect();
        assert_eq!(spans, vec![(at, at + arg.len())], "{src}: {:?}", e.diags);
    }
}

/// A group's (or a set's) argument that is none is said once, at the argument, and nothing in the
/// callee is: its body, which reads every number of the group, is not walked, and what reads the
/// instance says nothing more (#317).
#[test]
fn a_group_argument_that_is_no_group_is_said_at_the_argument_alone() {
    let part = "unit mm\nuse std\nuse std.solids (cut)\n\
component Rot(dims: group) gives (w: Length, p: point, q: point, body: solid) {
  w := dims.r * 2
  in std.front {
    c := circle(center: std.origin) hint(r: 5)
    radius(dims.r) c
    repeat dims.n as i { p := point hint((i * 1mm, 0)) }
    q := point hint((dims.r, 0))
    std.origin distance(dims.r, along: u) q
    when dims.r > 3mm { z := point }
    body := solid(std.solids.Prism(face(c), from: 0, to: dims.r))
  }
}
component Outer(d: group) gives (inner: group) {
  inner := Rot(dims: d)
}
pt := point hint((1, 1))
good := Rot(dims: {r: 4mm, n: 3})
";
    // what reads the instance: its members, its numbers, a seed over them, its solid, and a group
    // of it another call is given
    let readers = "\
v := a.w + 2mm
b := Rot(dims: a.k)
in std.front {
  l := line(std.origin, a.q)
  length(a.w) l
  length(v) l
  m := point hint((a.w, 1mm))
  m distance(2mm) a.p[1]
  sub := solid(a.body)
}
a.body cut good.body
";
    let once = |call: &str, more: &str, code: program::Code, at: &str, says: &str| {
        let src = format!("{part}a := {call}\n{more}");
        let e = build(&src);
        assert_eq!(e.diags.len(), 1, "{call}: {:#?}", e.diags);
        let d = &e.diags[0];
        let from = part.len() + "a := ".len();
        let lo = from + call.find(at).unwrap();
        // the argument, its label with it where the whole of it is what is wrong
        assert_eq!((d.code, d.span.hi as usize), (code, lo + at.len()), "{d:?}");
        assert!(d.message.contains(says), "{call}: {}", d.message);
        assert!(!d.message.contains('#'), "an internal name: {}", d.message);
    };
    use program::Code::{E101, E103};
    once("Rot(dims: nosuch)", readers, E101, "nosuch", "no such entity: `nosuch`");
    once("Rot(dims: pt)", readers, E103, "pt", "wants a group");
    once("Rot(dims: 5mm)", readers, E103, "5mm", "wants a group");
    once("Outer(d: nosuch)", "", E101, "nosuch", "no such entity: `nosuch`");
    once("Rot(dims: {r: nosuch, n: 3})", readers, E103, "nosuch", "`a.dims.r` names no value");
    // what else a body holds is said: only the call its argument leaves nothing to is unmade
    let src = "unit mm\nuse std\ncomponent In(g: group) \
        gives (p: point) {\n  p := point\n}\ncomponent Out() {\n  \
               a := In(nosuch)\n  l := line(gone, a.p)\n}\no := Out()\n";
    let e = build(src);
    let mut said: Vec<_> = e.diags.iter().map(|d| d.span.lo as usize).collect();
    said.sort();
    assert_eq!(said, [src.find("nosuch").unwrap(), src.find("gone").unwrap()], "{:?}", e.diags);
    // and a set
    let src = "unit mm\nuse std\ncomponent In(S: set) {\n  q := point\n  q in S\n}\nb := In(nosuch)\n";
    let e = build(src);
    let said: Vec<_> = e.diags.iter().map(|d| (d.code, d.span.lo as usize)).collect();
    assert_eq!(said, vec![(E101, src.find("nosuch").unwrap())], "{:?}", e.diags);
}
