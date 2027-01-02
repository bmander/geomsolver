//! **Faces and solids as the document writes them** (Solvent §6.8, §6.9).
//!
//! `tests/solid.rs` holds the kernel against arithmetic; this holds the *language* against the
//! kernel — that what a person writes reaches it, that the body rule is order-free, and that
//! every way of writing it wrong is refused where it is written.

use gcs_core::program::{elaborate, Code, Elaborated};
use gcs_core::style::Presented;
use crate::common::{parse, parsed::read};

/// A document refused, with the code and the words it is refused in — a message is part of the
/// contract here, since what these check is that a mistake is reported *where it was made*.
fn refused(src: &str, code: Code, needle: &str) {
    let (prog, errs) = parse(src);
    // a parse error is E100 by the same rule `report` sorts one under, so both halves of the
    // front end answer in the same vocabulary
    let mut saw: Vec<String> = errs.iter().map(|e| format!("E100: {}", e.message)).collect();
    let mut hit =
        code == Code::E100 && errs.iter().any(|d| d.message.contains(needle));
    if !hit && errs.is_empty() {
        let e = elaborate(&prog);
        saw.extend(e.diags.iter().map(|d| format!("{}: {}", d.code.as_str(), d.message)));
        hit = e.diags.iter().any(|d| d.code == code && d.message.contains(needle));
    }
    assert!(hit, "expected {} `{needle}`\n{src}\n{saw:#?}", code.as_str());
}

/// A 60 × 40 rectangle on the page, fully dimensioned and grounded, as `sec`.
const RECT: &str = "\
unit mm
use std
use std.place (horizontal, vertical)
use std.solids (cut, union, common)
in std.front {
a := point
b := point hint((60, 0))
c := point hint((60, 40))
d := point hint((0, 40))
(ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) -> (da := line(d, a)) -> close
horizontal ab
vertical bc
a distance(60) b
a distance(40) d
fix((0, 0)) a
}
sec := face(ab, bc, cd, da)
";

/// A circle of radius 5 at the middle of that rectangle, as `hole_f`.
const HOLE: &str = "\
in std.front {
o := point hint((30, 20))
a distance(30, along: u) o
a distance(20, along: v) o
hole := circle(center: o) hint(r: 5)
radius(5) hole
}
hole_f := face(hole)
";

#[test]
fn solid_operands_follow_surface_children_before_surfaces_are_built() {
    for statements in [
        "body := solid(side.solid)\nside.solid cut body\nside.solid union body\n",
        "side.solid union body\nside.solid cut body\nbody := solid(side.solid)\n",
    ] {
        let e = read(&format!("{statements}{RECT}\nax := line(a,d)\n\
            stock := solid(std.solids.Revolution(sec, about: ax))\nside := surface(stock, bc)\n"));
        let stock = e.map.ent_named("stock").unwrap().idx;
        let body = e.map.ent_named("body").unwrap().i();
        let gcs_core::model::SolidDef::Body {stock:s,on,through,..} = &e.sketch.solids[body].def
            else { panic!("expected body") };
        assert_eq!(*s,stock);
        assert_eq!(on,&vec![stock]);
        assert_eq!(through,&vec![stock]);
    }
}

/// A reported volume is the exact solid's, a sum of its faces' fluxes: the number a box's
/// arithmetic gives, to rounding.
fn assert_volume(got: f64, want: f64) {
    assert!((got - want).abs() <= 1e-12 * want.abs(), "{got} != {want}");
}

fn volume(e: &gcs_core::program::Elaborated, name: &str) -> f64 {
    let key = format!("{name}.volume");
    gcs_core::report::positions(&e.sketch, &e.map)
        .into_iter()
        .find(|(n, _)| *n == key)
        .unwrap_or_else(|| panic!("no `{key}` in the report"))
        .1
}

#[test]
fn a_part_written_once_reports_itself() {
    let e = read(&format!("{RECT}block := solid(std.solids.Prism(sec, from: -30mm, to: 0))\n"));
    assert!((volume(&e, "block") - 72000.0).abs() < 1e-6);
    // and the report carries where its faces are, which is the only picture of an object no
    // view of the sheet shows whole (issue #48, item 3)
    let p = gcs_core::report::positions(&e.sketch, &e.map);
    let has = |n: &str| p.iter().any(|(k, _)| k == n);
    assert!(has("block.near.area") && has("block.ab.area"), "its faces, by the names it wrote");
    assert!(has("block.bounds.z1"), "and the box it stands in");
}

/// A reported area is the exact solid's too, its faces' areas summed: a cylinder's is 2πrh + 2πr²
/// to rounding, where its facets' would fall short by their sag.
#[test]
fn a_reported_area_is_the_exact_solids() {
    let e = read(&format!("{RECT}{HOLE}pin := solid(std.solids.Prism(hole_f, from: -30mm, to: 0))\n"));
    let area = gcs_core::report::positions(&e.sketch, &e.map).into_iter()
        .find(|(n, _)| n == "pin.area").expect("no `pin.area` in the report").1;
    let pi = std::f64::consts::PI;
    assert_volume(volume(&e, "pin"), 750.0 * pi);
    assert_volume(area, 2.0 * pi * 5.0 * 30.0 + 2.0 * pi * 25.0);
    // and each face's by its name, where its facets' were 1 in 100 000 short
    let p = gcs_core::report::positions(&e.sketch, &e.map);
    let faces: Vec<f64> = p.iter()
        .filter(|(n, _)| n.starts_with("pin.") && n.ends_with(".area") && n != "pin.area")
        .map(|(_, v)| *v).collect();
    assert_eq!(faces.len(), 3, "{p:?}");
    for f in &faces {
        let want = if *f > 200.0 { 2.0 * pi * 5.0 * 30.0 } else { pi * 25.0 };
        assert!((f / want - 1.0).abs() < 1e-12, "{f} of {want}");
    }
    assert!((faces.iter().sum::<f64>() / area - 1.0).abs() < 1e-12);
}

#[test]
fn an_extent_is_an_expression_and_never_an_unknown() {
    let e = read(&format!("t := 30mm\n{RECT}block := solid(std.solids.Prism(sec, from: -t, to: 0))\n"));
    assert!((volume(&e, "block") - 72000.0).abs() < 1e-6);
    // P3's other half: nothing about the solid is a parameter, so no solve can move it
    let before = e.sketch.params.len();
    let plain = read(RECT);
    assert_eq!(before, plain.sketch.params.len(), "a solid allocates no unknown");
}

#[test]
fn inline_sections_have_the_same_geometry_and_reports_as_named_sections() {
    for (boundary, sweep) in [
        ("ab, bc, cd, da", "from: -30mm, to: 0"),
        ("a, bc, cd, -> close", "from: face, to: back"),
        ("hole", "from: -30mm, to: 0"),
    ] {
        let base = format!("{RECT}{HOLE}face := -30mm\nback := 0mm\n");
        let named = read(&format!("{base}section := face({boundary})\n\
                                   block := solid(std.solids.Prism(section, {sweep}))\n"));
        let src = format!("{base}block := solid(std.solids.Prism(face({boundary}), {sweep}))\n");
        let inline = read(&src);
        let report = |e: &Elaborated| gcs_core::report::positions(&e.sketch, &e.map)
            .into_iter().filter(|(n, _)| n.starts_with("block.")).collect::<Vec<_>>();
        assert_eq!(report(&inline), report(&named));
        assert_eq!(inline.sketch.params.len(), named.sketch.params.len());
        assert_eq!(inline.sketch.lines.len(), named.sketch.lines.len());
        let section = gcs_core::model::EntRef::face(inline.sketch.faces.len() - 1);
        assert!(inline.map.name_of(section).is_none(), "an inline section publishes no name");

        let (mut p, _) = parse(&src);
        let printed = gcs_core::syntax::render_flat(&mut p).unwrap().to_string();
        assert!(printed.contains(&format!("face({boundary})")), "{printed}");
        assert_eq!(report(&read(&printed)), report(&inline));
    }
}

#[test]
fn inline_sections_preserve_depth_validation_when_printed() {
    // ordinates that are one, as an expression: swept nowhere, whether written or printed
    let src = format!("{RECT}block := solid(std.solids.Prism(face(ab, bc, cd, da), \
                       from: 2mm - 2mm, to: 0))\n");
    let (mut p, errors) = parse(&src);
    assert!(errors.is_empty(), "{errors:?}");
    let printed = gcs_core::syntax::render_flat(&mut p).unwrap().to_string();
    for text in [&src, &printed] {
        refused(text, Code::E080, "swept nowhere");
    }
}

#[test]
fn inline_sections_resolve_component_formals_and_repeated_instances() {
    let src = format!("{RECT}\n\
        component Slab(a: Point, b: Point, c: Point, d: Point, t: Length) \
            gives (a: point, b: point) {{\n\
          block := solid(std.solids.Prism(face(a, b, c, d, -> close), from: -t, to: 0))\n\
        }}\n\
        first := Slab(a, b, c, d, t: 2mm)\n\
        second := Slab(a, b, c, d, t: 3mm)\n\
        repeat 2 as i {{\ncopy := Slab(a, b, c, d, t: (i + 1) * 1mm)\n}}\n");
    let e = read(&src);
    assert!((volume(&e, "first.block") - 4800.0).abs() < 1e-6);
    assert!((volume(&e, "second.block") - 7200.0).abs() < 1e-6);
    assert_eq!(e.sketch.faces.len(), 5);
    assert_eq!(e.sketch.solids.len(), 4);
    assert_eq!(e.sketch.lines.len(), 20);
}

#[test]
fn inline_sections_inherit_the_boundary_plane_and_coexist_with_forward_faces() {
    let src = "unit mm\nuse std\nuse std.solids (cut, union, common)\n\
        back := plane hint(origin: (0, 0, 12))\nfix(origin == (0, 0, 12)) back\nfix(dir == (1, 0, 0)) back.u\nfix(dir == (0, 1, 0)) back.v\n\
        in back {\na := point hint((0, 0))\nb := point hint((60, 0))\n\
        c := point hint((60, 40))\nd := point hint((0, 40))\n}\n\
        slab := solid(std.solids.Prism(face(a, b, c, d, -> close), from: 0mm, to: 2mm))\n\
        named := solid(std.solids.Prism(sec, from: 0mm, to: 2mm))\nsec := face(a, b, c, d, -> close)\n";
    let e = read(src);
    let back = e.map.ent_named("back").unwrap().i() as u32;
    assert!(e.sketch.faces.iter().all(|f| f.plane == Some(back)));
    let p = gcs_core::report::positions(&e.sketch, &e.map);
    assert!(p.iter().any(|(n, v)| n == "slab.bounds.z0" && (*v - 12.0).abs() < 1e-9));
    assert_eq!(volume(&e, "slab"), volume(&e, "named"));
    refused(&src.replace("d := point hint((0, 40))\n}", "}\nd := point hint((0, 40))"),
        Code::E080, "one plane");
}

#[test]
fn invalid_inline_sections_report_the_loop_and_leave_no_geometry() {
    for (boundary, solid, needle) in [
        ("a, b, -> close", "std.solids.Prism(F, from: -2mm, to: 0)", "three corners"),
        ("a, bc, d, -> close", "std.solids.Prism(F, from: -2mm, to: 0)", "meets neither"),
        ("a, b, c, d, -> close", "F", "made of solids"),
        ("a, b, c, d, -> close", "F, sec", "made of solids"),
    ] {
        let bad = solid.replace('F', &format!("face({boundary})"));
        let src = format!("{RECT}bad := solid({bad})\n\
                           good := solid(std.solids.Prism(sec, from: -2mm, to: 0))\n");
        refused(&src, Code::E080, needle);
        let (p, _) = parse(&src);
        let e = elaborate(&p);
        assert_eq!(e.sketch.faces.len(), 1, "{bad}");
        assert_eq!(e.sketch.lines.len(), 4, "{bad}");
        assert!((volume(&e, "good") - 4800.0).abs() < 1e-6);
        if needle == "three corners" {
            let d = e.diags.iter().find(|d| d.message.contains(needle)).unwrap();
            // the face written in place in the word's call is a statement of its own (#737)
            assert_eq!(d.span.slice(&src), "face(a, b, -> close)");
        }
    }
    // a face written in place in a word's call is a statement of its own (#737): a sound loop
    // stands as a face, and the solid swept nowhere from it is refused
    refused(&format!("{RECT}bad := solid(std.solids.Prism(face(a, b, c, d, -> close), from: 0mm, \
                      to: 0mm))\n"), Code::E080, "swept nowhere");
    refused(&format!("{RECT}bad := solid(std.solids.Prism(face(missing), from: -2mm, to: 0))\n"), Code::E101, "missing");
    refused("bad := face(face(a, b, c, -> close))\n", Code::E100, "a solid's section");
    refused("bad := solid(std.solids.Prism(face(a, -> close, b), from: -2mm, to: 0))\n", Code::E100, "last thing");
}

#[test]
fn the_body_rule_does_not_care_what_order_it_was_written_in() {
    // P2 at the language: `bore cut body` says what `body` *is*, wherever it stands
    let after = format!(
        "{RECT}{HOLE}stock := solid(std.solids.Prism(sec, from: -30mm, to: 0))\nbore := solid(std.solids.Prism(hole_f, from: -30mm, to: 0))\n\
         body := solid(stock)\nbore cut body\n"
    );
    let before = format!(
        "{RECT}{HOLE}stock := solid(std.solids.Prism(sec, from: -30mm, to: 0))\nbore := solid(std.solids.Prism(hole_f, from: -30mm, to: 0))\n\
         bore cut body\nbody := solid(stock)\n"
    );
    let (x, y) = (volume(&read(&after), "body"), volume(&read(&before), "body"));
    assert!((x - y).abs() < 1e-9, "one body, whichever order: {x} vs {y}");
    assert!(x < 72000.0 && x > 69000.0, "and the bore came out of it: {x}");
}

#[test]
fn a_swept_solid_takes_features_as_the_body_over_its_own_sweep() {
    // `bore cut stock` makes `stock` the body over its own sweep: the same object
    // `body := solid(stock)` names, with no second name for it
    let parts = format!("{RECT}{HOLE}stock := solid(std.solids.Prism(sec, from: -30mm, to: 0))\nbore := solid(std.solids.Prism(hole_f, from: -30mm, to: 0))\n");
    let body = volume(&read(&format!("{parts}body := solid(stock)\nbore cut body\n")), "body");
    let e = read(&format!("{parts}bore cut stock\n"));
    assert_volume(volume(&e, "stock"), body);
    assert_volume(volume(&read(&format!("{RECT}{HOLE}bore cut stock\nstock := solid(std.solids.Prism(sec, from: -30mm, to: 0))\n\
         bore := solid(std.solids.Prism(hole_f, from: -30mm, to: 0))\n")), "stock"), body);
    // a face is called what it was before anything stood on it, and a feature's through it
    let p = gcs_core::report::positions(&e.sketch, &e.map);
    let has = |n: &str| p.iter().any(|(k, _)| k == n);
    assert!(has("stock.near.area") && has("stock.ab.area") && has("stock.bore.hole.area"), "{p:?}");
    assert!(!has("stock.stock.near.area"), "the sweep adds no step to its own faces' names");
    // and the name means the whole object wherever it is read: a cutter through it, a body
    // over it
    let through = read(&format!("{parts}pin := solid(std.solids.Through(hole_f))\npin cut stock\n"));
    assert_volume(volume(&through, "stock"), body);
    let over = read(&format!("{parts}bore cut stock\nwhole := solid(stock)\n"));
    assert_volume(volume(&over, "whole"), body);
    refused(&format!("{parts}stock cut stock\n"), Code::E080, "`stock cut stock` joins a solid to itself");
}

#[test]
fn a_body_keeps_what_it_has_in_common_with_each_solid() {
    // `common` is the body rule's third side: the block in common with the bore is the bore's
    // own polygon (what `cut` takes out of it), and it is a set like the other two
    let stock = format!("{RECT}{HOLE}stock := solid(std.solids.Prism(sec, from: -30mm, to: 0))\nbore := solid(std.solids.Prism(hole_f, from: -30mm, to: 0))\n");
    let within = volume(&read(&format!("{stock}body := solid(stock)\nbore common body\n")), "body");
    let before = volume(&read(&format!("{stock}bore common body\nbody := solid(stock)\n")), "body");
    let cut = volume(&read(&format!("{stock}body := solid(stock)\nbore cut body\n")), "body");
    assert!((within - before).abs() < 1e-9, "one body, whichever order: {within} vs {before}");
    assert!((within + cut - 72000.0).abs() < 1e-6, "within plus cut is the stock: {within} + {cut}");
    assert!(within > 2300.0 && within < 2400.0, "the bore's own polygon: {within}");
    // difference and intersection commute, so a body kept in common and cut is the same either way
    let both = format!(
        "{RECT}{HOLE}in std.front {{\nq := point hint((30, 20))\na distance(30, along: u) q\na distance(20, along: v) q\n\
         wide := circle(center: q) hint(r: 15)\nradius(15) wide\n}}\nwide_f := face(wide)\n\
         stock := solid(std.solids.Prism(sec, from: -30mm, to: 0))\nbore := solid(std.solids.Prism(hole_f, from: -30mm, to: 0))\ndisc := solid(std.solids.Prism(wide_f, from: -30mm, to: 0))\n\
         body := solid(stock)\ndisc common body\nbore cut body\n"
    );
    let disc = volume(&read(&both), "body");
    let annulus = volume(&read(&format!("{RECT}{HOLE}in std.front {{\nq := point hint((30, 20))\na distance(30, along: u) q\n\
         a distance(20, along: v) q\nwide := circle(center: q) hint(r: 15)\nradius(15) wide\n}}\nwide_f := face(wide)\n\
         bore := solid(std.solids.Prism(hole_f, from: -30mm, to: 0))\ndisc := solid(std.solids.Prism(wide_f, from: -30mm, to: 0))\nbody := solid(disc)\nbore cut body\n")), "body");
    assert!((disc - annulus).abs() < 1e-6, "in common then cut is the annulus: {disc} vs {annulus}");
    refused(
        &format!("{RECT}s := solid(std.solids.Prism(sec, from: -3mm, to: 0))\nx := solid(s)\ny := solid(x)\nx common y\ny common x\n"),
        Code::E041,
        "made of itself",
    );
    refused(&format!("{RECT}s := solid(std.solids.Prism(sec, from: -3mm, to: 0))\nx := solid(s)\nx common x\n"), Code::E080, "`x common x` joins a solid to itself");
    // through 0.84 the word was `bound`, which is also what a dimension's bound is (#270): the
    // old spelling is refused where it is written, naming the new
    refused(&format!("{stock}body := solid(stock)\nbore bound body\n"), Code::E100, "now `common`: write `X common B`");
}

/// Six pegs round a circle, one solid a copy of a `ring`: `peg[0]` … `peg[5]`.
const PEGS: &str = "\
unit mm
use std
use std.place (horizontal)
use std.solids (cut, union, common)
in std.front {
construction datum := line(std.origin, hint((50, 0)))
horizontal datum
length(50mm) datum
ring 6 about std.origin {
c := point hint((30, 0))
std.origin distance(30mm) c
hole := circle(center: c) hint(r: 4)
radius(4mm) hole
construction radial := line(std.origin, c)
peg := solid(std.solids.Prism(face(hole), from: 0mm, to: 10mm))
}
radial[0] angle(0deg) datum
plate := circle(center: std.origin) hint(r: 40)
radius(40mm) plate
disc := solid(std.solids.Prism(face(plate), from: 0mm, to: 5mm))
}
";

#[test]
fn an_empty_body_is_what_is_in_union_with_it() {
    // issue #313: a pattern of solids joined into one body, every copy alike — `solid()` is the
    // body with nothing in it yet, and its first `union` takes the stock's place
    let one = volume(&read(&format!("{PEGS}one := solid(peg[0])\n")), "one");
    // a solid swept in a ring is one solid a copy, each reached by its index
    assert_volume_near(volume(&read(&format!("{PEGS}three := solid(peg[3])\n")), "three"), one);
    let empty = format!("{PEGS}pegs := solid()\nrepeat 6 as i {{\npeg[i] union pegs\n}}\n");
    let e = read(&empty);
    assert_volume_near(volume(&e, "pegs"), 6.0 * one);
    // the same body as the first copy written as its stock
    let first = format!("{PEGS}pegs := solid(peg[0])\nrepeat 5 as i {{\npeg[i + 1] union pegs\n}}\n");
    assert_volume_near(volume(&read(&first), "pegs"), volume(&e, "pegs"));
    // the unions are a set: written before the body, they make the same one
    let before = format!("{PEGS}repeat 6 as i {{\npeg[i] union pegs\n}}\npegs := solid()\n");
    assert_volume_near(volume(&read(&before), "pegs"), volume(&e, "pegs"));
    // its faces are reached through the copies, each by its index ([0.157])
    let p = gcs_core::report::positions(&e.sketch, &e.map);
    for k in 0..6 {
        assert!(p.iter().any(|(n, _)| *n == format!("pegs.peg[{k}].near.area")), "{p:?}");
    }
    // and it is cut as any body is: the disc takes the bottom half of every peg
    let cut = read(&format!("{empty}disc cut pegs\n"));
    assert_volume_near(volume(&cut, "pegs"), 3.0 * one);
    // a body nothing is in `union` with is nothing, said at its declaration, and once
    refused(&format!("{PEGS}pegs := solid()\n"), Code::E080, "`pegs` is an empty body");
    refused(&format!("{PEGS}pegs := solid()\ndisc cut pegs\n"), Code::E080, "nothing is in `union` with it");
    let (prog, _) = parse(&format!("{PEGS}pegs := solid()\ndisc cut pegs\n"));
    let diags = elaborate(&prog).diags;
    assert!(!diags.iter().any(|d| d.code == Code::E041), "an empty body is not made of itself: {diags:?}");
    refused(&format!("{PEGS}a := solid()\nb := solid()\na union b\nb union a\n"), Code::E041, "made of itself");
    refused(&format!("{PEGS}a := solid()\na union a\n"), Code::E080, "`a union a` joins a solid to itself");
}

fn assert_volume_near(got: f64, want: f64) {
    assert!((got - want).abs() <= 1e-9 * want.abs(), "{got} != {want}");
}

#[test]
fn a_boss_is_united_with_its_body() {
    // `union` is the body rule's own word (§6.9); `on` is a constraint and relates no solids
    let src = format!(
        "{RECT}in std.front {{\ne := point hint((20, 10))\nf := point hint((40, 10))\n\
         g := point hint((40, 30))\nh := point hint((20, 30))\n\
         (ef := line(e, f)) -> (fg := line(f, g)) -> (gh := line(g, h)) -> (he := line(h, e)) -> close\n\
         a distance(20, along: u) e\na distance(10, along: v) e\n\
         a distance(40, along: u) g\na distance(30, along: v) g\n\
         horizontal ef\nvertical fg\nhorizontal gh\nvertical he\n}}\n\
         boss_f := face(ef, fg, gh, he)\n\
         block := solid(std.solids.Prism(sec, from: -30mm, to: 0))\nboss := solid(std.solids.Prism(boss_f, from: 0mm, to: 10mm))\n\
         body := solid(block)\nboss union body\n"
    );
    let e = read(&src);
    let want = 60.0 * 40.0 * 30.0 + 20.0 * 20.0 * 10.0;
    assert!((volume(&e, "body") - want).abs() < 1e-6, "a boss adds: {}", volume(&e, "body"));
    refused(&src.replace("boss union body", "boss coincident body"), Code::E040, "does not relate a solid to a solid");
}

#[test]
fn a_revolution_turns_about_a_line_in_its_own_plane() {
    let src = "\
unit mm
use std
use std.solids (cut, union, common)
use std.place (horizontal, vertical)
in std.front {
p0 := point hint((10, 0))
p1 := point hint((14, 0))
p2 := point hint((14, 6))
p3 := point hint((10, 6))
(e0 := line(p0, p1)) -> (e1 := line(p1, p2)) -> (e2 := line(p2, p3)) -> (e3 := line(p3, p0)) -> close
q0 := point
q1 := point hint((0, 10))
ax := line(q0, q1)
fix((0, 0)) q0
vertical ax
horizontal e0
vertical e1
p0 distance(10, along: u) q0
p0 horizontal q0
p0 distance(4) p1
p1 distance(6) p2
horizontal e2
vertical e3
}
sec := face(e0, e1, e2, e3)
ring := solid(std.solids.Revolution(sec, about: ax))
";
    let e = read(src);
    let want = std::f64::consts::TAU * 12.0 * 24.0;
    let got = volume(&e, "ring");
    assert!((got - want).abs() < 2e-3 * want, "Pappus from the source: want ≈ {want}, got {got}");
    for sweep in ["", ", from: -90deg, to: 0deg"] {
        let named = src.replace("about: ax)", &format!("about: ax{sweep})"));
        let inline = named.replace("sec := face(e0, e1, e2, e3)\n", "")
            .replace("Revolution(sec,", "Revolution(face(e0, e1, e2, e3),");
        assert!(inline.contains("Revolution(face(e0"));
        assert_eq!(volume(&read(&inline), "ring"), volume(&read(&named), "ring"));
        let (mut p, _) = parse(&inline);
        let printed = gcs_core::syntax::render_flat(&mut p).unwrap().to_string();
        assert_eq!(volume(&read(&printed), "ring"), volume(&read(&inline), "ring"));
    }
}

/// **A face closes itself** (§6.8, issue #49 item 1): the same region, written with the corners
/// it turns at instead of the construction lines between them.
#[test]
fn a_face_written_with_its_corners_is_the_face_written_with_its_edges() {
    // `a` is a corner the loop goes straight to and straight on from; `bc` and `cd` are edges
    // the drawing already has, and `-> close` seals the run back to `a`.  Two straight runs are
    // minted — `a`→`b` and `d`→`a` — which is `ab` and `da` by another name.
    let long = read(&format!("{RECT}block := solid(std.solids.Prism(sec, from: -30mm, to: 0))\n"));
    let short = read(&format!(
        "{RECT}brief := face(a, bc, cd, -> close)\nblock := solid(std.solids.Prism(brief, from: -30mm, to: 0))\n"
    ));
    assert!((volume(&short, "block") - volume(&long, "block")).abs() < 1e-9);
    assert!((volume(&short, "block") - 72000.0).abs() < 1e-6);
    // the two runs are lines of the sketch like any other, and are the only new ones
    assert_eq!(short.sketch.lines.len(), long.sketch.lines.len() + 2);
    // **and nothing draws them.**  A closing run carries no design: it exists so that a region
    // has a boundary, which is what the thirty-two hand-written `class gone` lines were saying.
    let hidden = short
        .sketch
        .lines
        .iter()
        .filter(|l| !gcs_core::style::resolve(short.sketch.sheet(), &l.class).shown())
        .count();
    assert_eq!(hidden, 2, "a minted run is not on the sheet");
    // a face of the solid is named for each, so the report can still spell every face
    let p = gcs_core::report::positions(&short.sketch, &short.map);
    let has = |n: &str| p.iter().any(|(k, _)| k == n);
    assert!(has("block.close0.area") && has("block.close1.area"), "and each run names a face");
    assert!(has("block.bc.area"), "beside the edges the source wrote");
    // and the marker survives a print: the source is the document, so what is written must be
    // what comes back
    let (mut prog, _) = crate::common::parse("brief := face(a, bc, cd, -> close)\n");
    let text = gcs_core::syntax::render_flat(&mut prog).unwrap().to_string();
    assert_eq!(text.split_whitespace().collect::<Vec<_>>().join(" "),
        "brief := face(a, bc, cd, -> close)");
}

/// A loop of nothing but corners: the rectangle again, with no line drawn at all.
#[test]
fn a_face_may_be_written_as_its_corners_alone() {
    let e = read(&format!("{RECT}quad := face(a, b, c, d, -> close)\nslab := solid(std.solids.Prism(quad, from: -2mm, to: 0))\n"));
    assert!((volume(&e, "slab") - 4800.0).abs() < 1e-6, "{}", volume(&e, "slab"));
}

#[test]
fn closing_lines_do_not_take_an_existing_edges_name() {
    let e = read(&format!(
        "{RECT}close0 := line(b, c)\nbrief := face(a, close0, cd, -> close)\n\
         block := solid(std.solids.Prism(brief, from: -2mm, to: 0))\n"
    ));
    let positions = gcs_core::report::positions(&e.sketch, &e.map);
    for (name, want) in [("close0", 80.0), ("close1", 120.0), ("close2", 80.0)] {
        let key = format!("block.{name}.area");
        let got = positions.iter().find(|(n, _)| *n == key).unwrap().1;
        assert!((got - want).abs() < 1e-9, "{key}: expected {want}, got {got}");
    }
}

/// `-> close` on a loop that already meets says something true, and mints nothing.
#[test]
fn a_loop_that_already_meets_may_still_say_it_closes() {
    let plain = read(&format!("{RECT}block := solid(std.solids.Prism(sec, from: -30mm, to: 0))\n"));
    let said = read(&format!(
        "{RECT}same := face(ab, bc, cd, da, -> close)\nblock := solid(std.solids.Prism(same, from: -30mm, to: 0))\n"
    ));
    assert_eq!(said.sketch.lines.len(), plain.sketch.lines.len(), "nothing to mint");
    assert!((volume(&said, "block") - volume(&plain, "block")).abs() < 1e-9);
    let circle = read(&format!("{RECT}{HOLE}same := face(hole, -> close)\n"));
    assert_eq!(circle.sketch.lines.len(), plain.sketch.lines.len());
    assert_eq!(circle.sketch.faces.last().unwrap().edges.len(), 1);
}

#[test]
fn a_mixed_faces_seed_writeback_changes_only_the_points() {
    use gcs_core::edit::{self, Kind};

    let src = format!("{RECT}brief := face(a, bc, cd, -> close)\nblock := solid(std.solids.Prism(brief, from: -2mm, to: 0))\n");
    let mut e = read(&src);
    let mut sk = std::mem::take(&mut e.sketch);
    let unchanged = edit::commit_seeds(&e, &sk, &e.program);
    assert_eq!(unchanged.kind, Kind::None);
    assert_eq!(unchanged.text, src);

    let b = e.map.ent_named("b").unwrap();
    let [x, _] = sk.point_params(b.i());
    sk.params[x as usize].value = 65.0;
    let want = src.replace("b := point hint((60, 0))", "b := point hint((65, 0))");
    let moved = edit::commit_seeds(&e, &sk, &e.program);
    assert_eq!(moved.kind, Kind::Numeric);
    assert_eq!(moved.text, want);
    let synced = edit::reconcile(&mut e, &sk);
    assert!(synced.refused.is_none(), "{:?}", synced.refused);
    assert_eq!(synced.text, want);
    let back = read(&synced.text);
    assert_eq!(back.sketch.lines.len(), sk.lines.len());
    assert_eq!(back.sketch.point_xy(b.i()), (65.0, 0.0));
}

#[test]
fn closing_lines_stay_implicit_across_reconciliation_and_reload() {
    use gcs_core::edit::{self, Kind};

    for src in [
        format!("{RECT}quad := face(a, b, c, d, -> close)\n"),
        format!("{RECT}slab := solid(std.solids.Prism(face(a, b, c, d, -> close), from: -2mm, to: 0))\n"),
        format!(
            "unit mm\nuse std\nuse std.place (horizontal, vertical)\nuse std.solids (cut, union, common)\ncomponent Patch(f: plane) gives (a: point, b: point) {{\n{}\
             slab := solid(std.solids.Prism(face(a, bc, cd, -> close), from: -2mm, to: 0))\n}}\npart := Patch(std.front)\n",
            RECT.trim_start_matches("unit mm\nuse std\nuse std.place (horizontal, vertical)\n\
                                     use std.solids (cut, union, common)\n").replace("in std.front", "in f")
                .replace("vertical bc\n", "vertical bc\nhorizontal cd\nvertical da\n"),
        ),
        "\
use std
use std.solids (cut, union, common)
component Patch() gives (a: point, b: point) {
a := point
b := point
c := point
fix((0, 0)) a
fix((60, 0)) b
fix((0, 40)) c
tri := face(a, b, c, -> close)
}
in std.front {
part := Patch()
}
".to_string(),
    ] {
        let initial = read(&src).sketch.lines.len();
        let mut text = src.clone();
        for _ in 0..3 {
            let mut e = read(&text);
            let mut sk = std::mem::take(&mut e.sketch);
            assert_eq!(sk.lines.len(), initial);
            let unchanged = edit::reconcile(&mut e, &sk);
            assert_eq!(unchanged.kind, Kind::None, "{src}\n{}", unchanged.text);
            assert_eq!(unchanged.text, src);
            text = unchanged.text;

            // Accounting for generated lines must still let a newly drawn line get a
            // declaration, and must not copy the children's class onto the face.
            sk.line(0, 1);
            let added = edit::reconcile(&mut e, &sk);
            assert!(added.refused.is_none(), "{:?}", added.refused);
            assert_eq!(added.names.len(), 1);
            assert_eq!(read(&added.text).sketch.lines.len(), initial + 1);
            assert!(!added.text.contains("class closure"), "{}", added.text);
            assert_eq!(edit::reconcile(&mut e, &sk).kind, Kind::None);
        }
    }
}

#[test]
fn a_face_must_leave_each_edge_where_the_next_item_starts() {
    for walk in ["a, ab, a, c, -> close", "ab, a, c, a", "c, a, ab, a, -> close"] {
        let src = format!("{RECT}bad := face({walk})\n");
        refused(&src, Code::E080, "along the walk");
        let (p, _) = parse(&src);
        let e = elaborate(&p);
        assert_eq!(e.sketch.lines.len(), 4, "a refused face leaves no closing lines");
        assert_eq!(e.sketch.faces.len(), 1, "only the original rectangle remains");
    }
    // A failure after minting some lines must also leave nothing for reconciliation to
    // interpret as newly drawn geometry.
    let (p, _) = parse(&format!("{RECT}bad := face(a, c, d)\n"));
    let e = elaborate(&p);
    assert!(!e.ok());
    assert_eq!(e.sketch.lines.len(), 4);
}

#[test]
fn an_arc_and_its_chord_share_both_ends_and_still_form_a_loop() {
    let src = "\
unit mm
use std
use std.solids (cut, union, common)
in std.front {
o := point hint((0, 0))
a := point hint((-5, 0))
b := point hint((5, 0))
rim := arc(center: o, start: a, end: b) hint(r: 5)
chord := line(a, b)
}
";
    let mut volumes = Vec::new();
    for walk in ["rim, chord", "chord, rim", "a, rim, b, -> close", "b, rim, a, -> close"] {
        let e = read(&format!("{src}half := face({walk})\nslab := solid(std.solids.Prism(half, from: -2mm, to: 0))\n"));
        let v = volume(&e, "slab");
        assert!((v - 25.0 * std::f64::consts::PI).abs() < 0.2, "{walk}: {v}");
        volumes.push(v);
    }
    assert!(volumes.iter().all(|v| (v - volumes[0]).abs() < 1e-9));
}

#[test]
fn what_is_written_wrong_is_refused_where_it_is_written() {
    // a loop that does not close
    refused(
        &format!("{RECT}z := point hint((90, 90))\nzz := line(z, a)\nbad := face(ab, zz, cd, da)\n"),
        Code::E080,
        "share no point",
    );
    // a circle standing in a loop rather than being one
    refused(&format!("{RECT}{HOLE}bad := face(ab, hole)\n"), Code::E080, "a whole loop");
    // a face of something that is neither an edge nor a corner
    refused(&format!("{RECT}bad := face(sec)\n"), Code::E080, "bounded by lines");
    // -- and the shorthand does not swallow a mistake (issue #49, item 1) --------------------
    // a loop whose last item does not come back to its first says so, or says `-> close`
    refused(&format!("{RECT}bad := face(a, ab, bc)\n"), Code::E080, "`-> close`");
    // an edge between two gaps has two readings and no statement choosing one
    refused(&format!("{RECT}bad := face(a, bc, d, -> close)\n"), Code::E080, "meets neither");
    // a straight loop between two corners is a line drawn twice
    refused(&format!("{RECT}bad := face(a, b, -> close)\n"), Code::E080, "three corners");
    // and one item is a loop only when it is a circle
    refused(&format!("{RECT}bad := face(ab)\n"), Code::E080, "not a loop by itself");
    // `-> close` seals a loop, and only a face is one
    refused(&format!("{RECT}bad := line(a, -> close)\n"), Code::E100, "not a loop");
    refused(&format!("{RECT}bad := face(a, -> close, ab)\n"), Code::E100, "last thing in the list");
    // a swept solid over something that is not a face
    refused(&format!("{RECT}bad := solid(std.solids.Prism(ab, from: -3mm, to: 0))\n"), Code::E040,
            "`section` of `std.solids.Prism` is a face");
    // a body made of what is not a solid
    refused(&format!("{RECT}bad := solid(sec)\n"), Code::E080, "made of solids");
    // a prism swept nowhere
    refused(
        &format!("{RECT}bad := solid(std.solids.Prism(sec, from: 0mm, to: 0mm))\n"),
        Code::E080,
        "swept nowhere",
    );
    // a turn is an interval of the roll: one from the greater to the lesser is refused (#747)
    refused(
        &format!("{RECT}in std.front {{\nq0 := point\nq1 := point hint(y: 10)\nax := line(q0, q1)\n}}\n\
                  bad := solid(std.solids.Revolution(sec, about: ax, to: -90deg))\n"),
        Code::E040,
        "`from:` the lesser roll `to:` the greater",
    );
    // a revolution about something that is not a line
    refused(&format!("{RECT}bad := solid(std.solids.Revolution(sec, about: a))\n"), Code::E081, "turns about a line");
    // a body made of itself
    refused(
        &format!("{RECT}s := solid(std.solids.Prism(sec, from: -3mm, to: 0))\nx := solid(s)\ny := solid(x)\nx cut y\ny cut x\n"),
        Code::E041,
        "made of itself",
    );
    // two sweeps cutting each other are each made of the other
    refused(
        &format!("{RECT}{HOLE}s := solid(std.solids.Prism(sec, from: -3mm, to: 0))\nh := solid(std.solids.Prism(hole_f, from: -3mm, to: 0))\nh cut s\ns cut h\n"),
        Code::E041,
        "made of itself",
    );
    // a mixture of the two sweeps
    refused(
        &format!("{RECT}in std.front {{\nq0 := point\nq1 := point hint(y: 10)\nax := line(q0, q1)\n}}\n\
                  bad := solid(sec, depth: 3mm, about: ax)\n"),
        Code::E100,
        "not both",
    );
}

#[test]
fn a_plane_may_be_stood_off_another() {
    // a plane over axes parallel to another's is parallel to it, and a distance between the two
    // stands one off the other along its normal
    let mut e = read("\
unit mm
use std
use std.solids (cut, union, common)
front := plane(u: std.x, v: std.z)
back := plane hint(origin: (0, -12, 0))
back.u parallel std.x
back.v parallel std.z
front distance(12mm) back
");
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let b = |n: &str| e.sketch.basis(e.map.ent_named(n).unwrap().i());
    let near = |x: [f64; 3], y: [f64; 3]| (0..3).all(|k| (x[k] - y[k]).abs() < 1e-12);
    assert!(near(b("front").u, b("back").u) && near(b("front").v, b("back").v), "parallel");
    assert!((b("back").along_normal() - 12.0).abs() < 1e-9, "twelve along its own normal: {}",
        b("back").along_normal());
    assert_eq!(b("front").o, [0.0; 3], "and the plane it stands off stands where it did");
}

// Issue #49.3: naming the traversal must not change the drawing it traverses.
fn named_rect() -> String {
    RECT.replace("(ab := line(a, b))", "profile := (ab := line(a, b))")
        .replace("sec := face(ab, bc, cd, da)\n", "")
}

#[test]
fn named_chains_sweep_the_same_geometry_and_keep_edge_names() {
    let old = read(&format!("{RECT}block := solid(std.solids.Prism(sec, from: -8mm, to: 0))\n"));
    let src = format!("{}block := solid(std.solids.Prism(profile, from: -8mm, to: 0))\n", named_rect());
    let new = read(&src);
    assert_volume(volume(&new, "block"), 19200.0);
    assert_eq!(new.sketch.params.len(), old.sketch.params.len());
    assert_eq!(new.sketch.constraints.len(), old.sketch.constraints.len());
    assert_eq!(new.sketch.lines.len(), old.sketch.lines.len());
    assert_eq!(new.sketch.faces.len(), old.sketch.faces.len());
    assert_eq!(new.map.ent_named("ab"), old.map.ent_named("ab"));
    let report = |e: &Elaborated| gcs_core::report::positions(&e.sketch, &e.map)
        .into_iter().filter(|(n, _)| n.starts_with("block.")).collect::<Vec<_>>();
    assert_eq!(report(&new), report(&old));
    let written = gcs_core::edit::commit_seeds(&new, &new.sketch, &new.program);
    assert!(written.text.contains("profile := (ab := line(a, b))"), "{}", written.text);
    assert_eq!(volume(&read(&written.text), "block"), volume(&new, "block"));
    let no_change = gcs_core::edit::remove(&new, &new.program, &new.sketch,
        &[new.map.ent_named("profile").unwrap()], &[]);
    assert!(no_change.refused.is_some(), "deleting a group must not strand its edge readers");
}

#[test]
fn named_chains_support_anonymous_links_and_constraint_words() {
    let e = read("\
use std
use std.solids (cut, union, common)
in std.front {
profile := length(10) line -> equal line -> equal line -> close
}
block := solid(std.solids.Prism(profile, from: -8, to: 0))
");
    assert_eq!(e.sketch.points.len(), 3 + crate::common::STD_POINTS);
    assert_eq!(e.sketch.lines.len(), 3);
    assert_eq!(e.sketch.faces.len(), 1);
    assert_eq!(e.sketch.user_constraints().len(), 3);
    assert!(e.map.ent_named("profile").is_some());
    // with no `->` there is no traversal: the definition names the line, which deletes whole
    let single = read("use std\nuse std.solids (cut, union, common)\nin std.front {\ntrail := line\n}\n");
    assert_eq!(single.sketch.lines.len(), 1);
    assert_eq!(single.sketch.faces.len(), 0);
    assert!(single.map.ent_named("trail") == Some(gcs_core::model::EntRef::line(0)));
    let edit = gcs_core::edit::remove(&single, &single.program, &single.sketch,
        &[gcs_core::model::EntRef::line(0)], &[]);
    assert!(edit.refused.is_none());
    assert_eq!(edit.text.trim(), "use std\nuse std.solids (cut, union, common)\nin std.front {\n}");
}

#[test]
fn anonymous_chain_sides_have_stable_names_without_hiding_named_sides() {
    let src = "\
use std
use std.solids (cut, union, common)
in std.front {
a := point hint((0, 0))
b := point hint((10, 0))
c := point hint((0, 10))
profile := line(a, b) -> (edge0 := line(b, c)) -> line(c, a) -> close
}
part := solid(std.solids.Prism(profile, from: -8, to: 0))
";
    let old = read(src);
    let moved = read(&format!("// Moving source text must not rename surfaces.\n{src}"));
    let report = |e: &Elaborated| gcs_core::report::positions(&e.sketch, &e.map)
        .into_iter().filter(|(n, _)| n.starts_with("part.")).collect::<Vec<_>>();
    let values = report(&old);
    assert_eq!(values, report(&moved));
    for side in ["edge0", "edge1", "edge2"] {
        assert!(values.iter().any(|(n, _)| n == &format!("part.{side}.area")));
    }
    assert!(values.iter().all(|(n, _)| !n.contains('#')));
    let named_area = values.iter().find(|(n, _)| n == "part.edge0.area").unwrap().1;
    assert!((named_area - 200.0_f64.sqrt() * 8.0).abs() < 1e-8);
}

#[test]
fn named_chains_are_component_members_and_resolve_forward_and_through_formals() {
    let src = "\
unit mm
use std
use std.solids (cut, union, common)
component Shape() gives (profile: path) {
a := point hint((0, 0))
b := point hint((10, 0))
c := point hint((10, 20))
d := point hint((0, 20))
fix((0, 0)) a
fix((10, 0)) b
fix((10, 20)) c
fix((0, 20)) d
profile := (ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) -> (da := line(d, a)) -> close
}
component Slab(section: face, t: Length) {
body := solid(std.solids.Prism(section, from: -t, to: 0))
}
first := solid(std.solids.Prism(s.profile, from: -2mm, to: 0))
in std.front {
x := Slab(s.profile, t: 3mm)
repeat 2 as i {
copy := Shape()
prism := solid(std.solids.Prism(copy.profile, from: -((i + 1) * 1mm), to: 0))
}
selected := solid(std.solids.Prism(copy[1].profile, from: -4mm, to: 0))
s := Shape()
}
";
    let e = read(src);
    assert_eq!(e.sketch.faces.len(), 3);
    assert_eq!(e.sketch.solids.len(), 5);
    assert_eq!(volume(&e, "first"), 400.0);
    assert_volume(volume(&e, "x.body"), 600.0);
    assert_eq!(volume(&e, "selected"), 800.0);
    assert!(e.map.ent_named("s.ab").is_some());
}

#[test]
fn named_open_chains_can_be_closed_explicitly_but_cannot_be_swept_directly() {
    let src = named_rect().replace(" -> (da := line(d, a)) -> close", "");
    let e = read(&src);
    assert_eq!(e.sketch.lines.len(), 3);
    assert_eq!(e.sketch.faces.len(), 0);
    refused(&format!("{src}bad := solid(std.solids.Prism(profile, from: -8mm, to: 0))\n"), Code::E080, "open chain");
    refused(&format!("{src}bad := face(profile)\n"), Code::E080, "share no point");
    let e = read(&format!("{src}block := solid(std.solids.Prism(face(profile, -> close), from: -8mm, to: 0))\n"));
    assert_eq!(e.sketch.lines.len(), 4);
    assert_volume(volume(&e, "block"), 19200.0);
    let e = read(&format!("{src}sec := face(profile, a)\nblock := solid(std.solids.Prism(sec, from: -8mm, to: 0))\n"));
    assert_volume(volume(&e, "block"), 19200.0);
}

#[test]
fn named_chains_inherit_planes_and_revolve_with_arcs() {
    let src = "unit mm\nuse std\nuse std.solids (cut, union, common)\n\
        back := plane hint(origin: (0, 0, 12))\nfix(origin == (0, 0, 12)) back\nfix(dir == (1, 0, 0)) back.u\nfix(dir == (0, 1, 0)) back.v\n\
        in back {\na := point hint((0, -5))\nb := point hint((0, 5))\n\
          c := point hint((0, 0))\n\
          profile := (rim := arc(center: c, start: a, end: b) hint(r: 5)) -> (ax := line(b, a)) -> close\n\
          ball := solid(std.solids.Revolution(profile, about: ax))\n}\n";
    let e = read(src);
    let back = e.map.ent_named("back").unwrap().i() as u32;
    assert_eq!(e.sketch.faces[0].plane, Some(back));
    // Reports integrate the faceted surface; the analytic sphere is an independent check.
    let want = 4.0 / 3.0 * std::f64::consts::PI * 125.0;
    assert!((volume(&e, "ball") / want - 1.0).abs() < 0.002,
        "sphere volume: {} versus {want}", volume(&e, "ball"));
    let old = src.replace("profile := ", "")
        .replace("ball := solid(std.solids.Revolution(profile,",
                 "sec := face(rim, ax)\nball := solid(std.solids.Revolution(sec,");
    assert!(old.contains("Revolution(sec,"));
    assert_eq!(volume(&e, "ball"), volume(&read(&old), "ball"));
    assert!(gcs_core::program::solid_diagnostics(&e.sketch, &e.map, &e.program).is_empty());
}

#[test]
fn named_chains_validate_names_links_and_plane_membership() {
    refused("profile := line equal line\n", Code::E100, "every pair");
    refused("component A() { profile := line -> }\na := A()\n",
        Code::E100, "must finish");
    refused("use std\nuse std.solids (cut, union, common)\nin std.front {\nprofile := line\nprofile := point\n}\n", Code::E001, "declared twice");
    refused("use std\nuse std.solids (cut, union, common)\nin std.front {\nprofile := point\nprofile := line\n}\n", Code::E001, "declared twice");
    refused("\
use std
use std.solids (cut, union, common)
in std.front {
p := point
q := point
c := circle
profile := (a := line(p, q)) -> c -> (b := line(q, p)) -> close
}
",
        Code::E080, "lines and arcs");
    refused("\
use std
use std.solids (cut, union, common)
in std.front {
p := point
q := point
profile := (a := line(p, q)) -> profile.nope -> (b := line(q, p)) -> close
}
",
        Code::E080, "lines and arcs");
    refused(&format!("{}bad := solid(std.solids.Prism(profile.typo, from: -8mm, to: 0))\n", named_rect()),
        Code::E080, "not a member");
    let src = named_rect();
    let src = format!("{}v := plane(u: std.x, v: std.y)\nin v {{\nd := point hint((0, 40))\n}}\n", src)
        .replace("d := point hint((0, 40))\nprofile", "profile");
    // a corner drawn in another plane: the links drawn in `std.front` claim it there
    refused(&src, Code::E060, "already in `std.front`");
}

#[test]
fn named_chain_source_is_retained_and_its_binding_is_highlighted() {
    let src = "use std\nuse std.solids (cut, union, common)\nin std.front {\nprofile := line -> line -> line -> close\n}\n";
    let (mut p, errors) = parse(src);
    assert!(errors.is_empty(), "{errors:?}");
    assert_eq!(gcs_core::syntax::render_flat(&mut p).unwrap_err().construct, "named chains");
    assert_eq!(p.text(), src);
    let colors = gcs_core::syntax::highlight(src);
    assert!(colors.iter().any(|(t, span)| *t == gcs_core::syntax::Tint::Def
        && &src[span.lo as usize..span.hi as usize] == "profile"));
}

#[test]
fn named_chain_syntax_errors_point_to_the_offending_joint() {
    for (src, message, joint) in [
        ("trail := line equal line\nunrelated := point\n", "every pair", "equal"),
        ("component A() { trail := line -> }\nunrelated := point\n", "must finish", "->"),
    ] {
        let (_, errors) = parse(src);
        let error = errors.iter().find(|e| e.message.contains(message)).unwrap();
        assert_eq!(&src[error.span.lo as usize..error.span.hi as usize], joint);
    }
}

#[test]
fn a_refused_named_loop_does_not_misnumber_later_sections() {
    let src = format!("broken := line -> line -> close\n{}\n\
        block := solid(std.solids.Prism(profile, from: -8mm, to: 0))\n", named_rect());
    let (p, errors) = parse(&src);
    assert!(errors.is_empty(), "{errors:?}");
    let e = elaborate(&p);
    assert!(!e.ok());
    assert_eq!(e.sketch.faces.len(), 1);
    assert_eq!(e.sketch.solids.len(), 1);
    assert_volume(volume(&e, "block"), 19200.0);
}

#[test]
fn through_extent_spans_additions_but_only_cut_subtracts() {
    let src = format!("{RECT}{HOLE}\n\
        stock := solid(std.solids.Prism(sec, from: -10mm, to: 0))\n\
        boss := solid(std.solids.Prism(sec, from: 0mm, to: 5mm))\n\
        body := solid(stock)\nboss union body\n\
        bore := solid(std.solids.Through(hole_f))\n");
    // uncut, nothing bounds it: refused, and the body is the stock and the boss
    refused(&src, Code::E080, "only the bodies it is cut from bound");
    let uncut = read(&src.replace("bore := solid(std.solids.Through(hole_f))\n", ""));
    assert_volume(volume(&uncut, "body"), 36000.0);
    let cut = read(&format!("{src}bore cut body\n"));
    let explicit = read(&format!("{}bore cut body\n", src.replace("std.solids.Through(hole_f)",
        "std.solids.Prism(hole_f, from: -11mm, to: 6mm)")));
    assert!(explicit.sketch.solids.iter().all(|s| !matches!(s.def,
        gcs_core::model::SolidDef::Through { .. })));
    assert!((volume(&cut, "body") - volume(&explicit, "body")).abs() < 1e-6);
    let i = cut.map.ent_named("bore").unwrap().i();
    let csg = gcs_core::solid::resolve(&cut.sketch, i, gcs_core::solid::REPORT_UNIT);
    assert_eq!(csg.prims.len(), 1, "extent sources are not cutter geometry");
    let b = csg.bbox();
    assert!(b.lo[1] < -5.0 && b.hi[1] > 10.0);
    assert!(b.lo[0] >= 25.0 - 1e-6 && b.hi[0] <= 35.0 + 1e-6);
    let mut sk = cut.sketch.clone();
    let boss = cut.map.ent_named("boss").unwrap().i();
    let body = cut.map.ent_named("body").unwrap().i();
    let before = sk.evaluated_solid(body, gcs_core::solid::ApproximationPolicy::Report).unwrap();
    if let gcs_core::model::SolidDef::Prism { to, .. } = &mut sk.solids[boss].def {
        to.value = 20.0;
    }
    let after = sk.evaluated_solid(body, gcs_core::solid::ApproximationPolicy::Report).unwrap();
    assert!(after.volume() > before.volume(), "target edits invalidate the evaluated body");
    let b = gcs_core::solid::resolve(&sk, i, gcs_core::solid::REPORT_UNIT).bbox();
    assert!(b.lo[1] < -20.0, "the cutter follows target changes");
}

#[test]
fn through_extent_is_order_independent_and_ignores_other_cutters() {
    let declarations = [
        "stock := solid(std.solids.Prism(sec, from: -10mm, to: 0))",
        "body := solid(stock)",
        "bore := solid(std.solids.Through(hole_f))",
        "bore cut body",
        "huge := solid(std.solids.Prism(hole_f, from: -1000mm, to: 1000mm))",
        "huge cut body",
    ];
    let mut expected: Option<f64> = None;
    for reverse in [false, true] {
        let mut lines = declarations.to_vec();
        if reverse { lines.reverse(); }
        let src = format!("{RECT}{HOLE}{}\n", lines.join("\n"));
        let e = read(&src);
        let i = e.map.ent_named("bore").unwrap().i();
        let b = gcs_core::solid::resolve(&e.sketch, i, gcs_core::solid::REPORT_UNIT).bbox();
        assert!(b.lo[1] > -1.0 && b.hi[1] < 11.0, "cuts cannot inflate extent");
        let v = volume(&e, "body");
        if let Some(want) = expected { assert!((v - want).abs() < 1e-6); }
        expected = Some(v);
    }
}

#[test]
fn through_targets_resolve_inside_components_and_round_trip() {
    let src = format!("{RECT}{HOLE}\n\
        component Drill(section: face, target: solid) {{\n\
          tool := solid(std.solids.Through(section))\ntool cut target\n}}\n\
        d := Drill(hole_f, body)\nbody := solid(stock)\nstock := solid(std.solids.Prism(sec, from: -10mm, to: 0))\n");
    let e = read(&src);
    assert!(volume(&e, "body") < 24000.0);
    let flat = format!("{RECT}{HOLE}stock := solid(std.solids.Prism(sec, from: -10mm, to: 0))\nbody := solid(stock)\ntool := solid(std.solids.Through(hole_f))\ntool cut body\n");
    let (mut p, _) = parse(&flat);
    let printed = gcs_core::syntax::render_flat(&mut p).unwrap().to_string();
    assert!(printed.contains("std.solids.Through(hole_f)") && printed.contains("tool cut body"),
            "{printed}");
    assert!((volume(&read(&printed), "body") - volume(&e, "body")).abs() < 1e-6);
    let body = e.map.ent_named("body").unwrap();
    let copied = gcs_core::graft::copy(&e.sketch, &[body]);
    assert_eq!(copied.solids.len(), e.sketch.solids.len());
    let deleted = gcs_core::graft::without(&e.sketch, &[e.map.ent_named("hole").unwrap()], &[]);
    assert_eq!(deleted.solids.iter().map(|s| s.name.as_str()).collect::<Vec<_>>(), ["stock"],
        "losing a cutter must remove dependent bodies, not silently fill their holes");
    let i = copied.solids.iter().position(|s| s.name == "body").unwrap();
    assert!((copied.evaluated_solid(i, gcs_core::solid::ApproximationPolicy::Report).unwrap().volume() - volume(&e, "body")).abs() < 1e-6);
}

#[test]
fn through_extent_refuses_mixed_labels_bad_targets_and_real_cycles() {
    // the retired label among others is refused as a mixture
    for label in ["depth: 3mm", "from: 0mm, to: 3mm", "about: ab", "sweep: 90deg", "sense: cw"] {
        refused(&format!("{RECT}s := solid(sec, through: target, {label})\n"), Code::E100,
                "cannot be combined");
    }
    // a prism through everything is cut from a solid, one that is there, and not itself
    let through = format!("{RECT}s := solid(std.solids.Through(sec))\n");
    refused(&format!("{through}s cut a\n"), Code::E080, "relates solids");
    refused(&format!("{through}s cut missing\n"), Code::E101, "no such entity");
    refused(&format!("{through}s cut s\n"), Code::E080, "joins a solid to itself");
    refused(&format!("{through}body := solid(s)\ns cut body\n"), Code::E041, "made of itself");
    // joined to a body it bounds nothing
    refused(&format!("{RECT}stock := solid(std.solids.Prism(sec, from: -10mm, to: 0))\n\
                      s := solid(std.solids.Through(sec))\nbody := solid(stock)\ns union body\n"),
            Code::E080, "only the bodies it is cut from bound");
    refused(&format!("{RECT}a1 := solid(std.solids.Through(sec))\n\
                      b1 := solid(std.solids.Through(sec))\na1 cut b1\nb1 cut a1\n"),
            Code::E041, "made of itself");
    refused(&format!("{RECT}stock := solid(std.solids.Prism(sec, from: -10mm, to: 0))\nbody := solid(stock)\nstock through body\n"), Code::E100, "now `cut`");
}

#[test]
fn through_extent_uses_the_cutters_normal_and_target_world_placement() {
    let src = format!("unit mm\nuse std\nuse std.place (horizontal, vertical)\nuse std.solids (cut, union, common)\n\
        front := plane(u: std.x, v: std.y)\nfix(origin == (0, 0, 0)) front\n\
        side := plane hint(origin: (0, -80, 0))\nfix(origin == (0, -80, 0)) side\nfix(dir == (1, 0, 0)) side.u\nfix(dir == (0, 0, 1)) side.v\n\
        {}\n\
        in side {{\nhc := point hint((30, -5))\nh := circle(center: hc) hint(r: 2)\nhf := face(h)\n}}\n\
        stock := solid(std.solids.Prism(sec, from: -10mm, to: 0))\nbody := solid(stock)\n\
        tool := solid(std.solids.Through(hf))\ntool cut body\n",
        RECT.replace("unit mm\nuse std\nuse std.place (horizontal, vertical)\n\
                      use std.solids (cut, union, common)\n", "").replace("in std.front", "in front"));
    let mut e = read(&src);
    assert!(src.contains("std.solids.Through(hf)"));
    let explicit = read(&src.replace("std.solids.Through(hf)",
                                     "std.solids.Prism(hf, from: -121mm, to: -79mm)"));
    let want = volume(&explicit, "body");
    assert!(want < 24000.0 && want > 23000.0, "cut body volume: {want}");
    assert!((volume(&e, "body") - want).abs() < 1e-6);
    let tool = e.map.ent_named("tool").unwrap().i();
    let body = e.map.ent_named("body").unwrap().i();
    // (the extent it works at: it is itself no solid to evaluate, #1966)
    let extent = |sk: &gcs_core::model::Sketch| gcs_core::solid::resolve(sk, tool, gcs_core::solid::REPORT_UNIT).bbox();
    let a = extent(&e.sketch);
    assert!(a.lo[1] < 0.0 && a.hi[1] > 40.0);
    assert!(e.sketch.evaluated_solid(tool, gcs_core::solid::ApproximationPolicy::Report).is_err());
    // A different placement of the target along the cutter normal changes its extent.
    let mut o = e.sketch.basis(0).o;
    o[1] = 100.0;
    e.sketch.set_plane_origin(0, o);
    let b = extent(&e.sketch);
    assert!(b.lo[1] > 99.0 && b.hi[1] > 140.0);
    assert!((volume(&e, "body") - want).abs() < 1e-6);
    // Rotate both frames so the world box is no longer aligned with the extrusion axis.
    let rotate = |v: [f64; 3]| {
        let k = std::f64::consts::FRAC_1_SQRT_2;
        [k * (v[0] - v[1]), k * (v[0] + v[1]), v[2]]
    };
    crate::common::move_space(&mut e.sketch, rotate, [0.0; 3]);
    assert!((volume(&e, "body") - want).abs() < 1e-6);
    let copied = gcs_core::graft::copy(&e.sketch, &[gcs_core::model::EntRef::solid(body)]);
    let copied_body = copied.solids.iter().position(|s| s.name == "body")
        .expect("copying a placed body must retain its planes and geometry");
    assert!((copied.evaluated_solid(copied_body, gcs_core::solid::ApproximationPolicy::Report)
        .unwrap().volume() - want).abs() < 1e-6);
    let mesh = e.sketch.solid_mesh(body, 0.0);
    assert!(!mesh.positions.is_empty());
    let mut edges = std::collections::BTreeMap::new();
    for t in mesh.positions.chunks_exact(9) {
        let v: Vec<Vec<i64>> = t.chunks_exact(3).map(|p| p.iter().map(|x| (x * 1e6).round() as i64).collect()).collect();
        for j in 0..3 { *edges.entry((v[j].clone(), v[(j + 1) % 3].clone())).or_insert(0) += 1; }
    }
    for ((a, b), count) in &edges {
        assert_eq!(edges.get(&(b.clone(), a.clone())), Some(count), "mesh edges pair");
    }
}

const ANNULUS: &str = "unit mm\nuse std\nuse std.solids (cut, union, common)\nin std.front {\ncenter := point hint((0, 0))\nouter := circle(center: center) hint(r: 10)\ninner := circle(center: center) hint(r: 5)\n}\nsection := face(outer, holes: inner)\n";

#[test]
fn section_holes_sweep_and_cut_with_source_face_names() {
    use gcs_core::solid::{ApproximationPolicy::Report, WorldPoint};
    let e = read(&format!("{ANNULUS}sleeve := solid(std.solids.Prism(section, from: -3mm, to: 0))\nstock := solid(std.solids.Prism(face(outer), from: -6mm, to: 0))\nbody := solid(stock)\nsleeve cut body\n"));
    let ring = e.sketch.evaluated_solid(e.map.ent_named("sleeve").unwrap().i(), Report).unwrap();
    assert!((ring.volume() - 225.0 * std::f64::consts::PI).abs() < 0.6);
    assert!(!ring.contains_world(WorldPoint([0.0, 1.0, 0.0])));
    assert!(ring.contains_world(WorldPoint([7.0, 1.0, 0.0])));
    for name in ["sleeve.outer", "sleeve.inner", "sleeve.near", "sleeve.far"] {
        assert!(ring.surviving_faces().contains(name), "{name}");
    }
    assert_eq!(ring.round_features().len(), 2);
    assert_eq!(super::solid::unpaired(ring.mesh()), 0);
    let body = e.sketch.evaluated_solid(e.map.ent_named("body").unwrap().i(), Report).unwrap();
    assert!(body.contains_world(WorldPoint([0.0, 1.0, 0.0])), "the groove leaves the core standing");
    assert!(!body.contains_world(WorldPoint([7.0, 1.0, 0.0])));
}

#[test]
fn section_holes_round_trip_copy_delete_and_invalidate() {
    use gcs_core::{model::EntRef, solid::ApproximationPolicy::Report};
    let src = format!("{ANNULUS}sleeve := solid(std.solids.Prism(face(outer, holes: inner), from: 1mm, to: 4mm))\n");
    let (mut p, _) = parse(&src);
    let printed = gcs_core::syntax::render_flat(&mut p).unwrap().to_string();
    assert!(printed.contains("holes: inner"));
    let mut e = read(&printed);
    let i = e.map.ent_named("sleeve").unwrap().i();
    let before = e.sketch.evaluated_solid(i, Report).unwrap();
    let hole = e.map.ent_named("inner").unwrap();
    let radius = e.sketch.circles[hole.i()].radius as usize;
    e.sketch.params[radius].value = 6.0;
    let after = e.sketch.evaluated_solid(i, Report).unwrap();
    assert!(after.volume() < before.volume());
    assert!(!std::rc::Rc::ptr_eq(&before, &after));
    let copy = gcs_core::graft::copy(&e.sketch, &[EntRef::solid(i)]);
    assert!((copy.evaluated_solid(0, Report).unwrap().volume() - after.volume()).abs() < 1e-8);
    let deleted = gcs_core::graft::without(&e.sketch, &[hole], &[]);
    assert!(deleted.faces.is_empty() && deleted.solids.is_empty());
}

#[test]
fn section_holes_work_in_through_cutters_and_their_targets() {
    let e = read(&format!("{ANNULUS}stock := solid(std.solids.Prism(section, from: -8mm, to: 0))\nbody := solid(stock)\ntool := solid(std.solids.Through(face(outer, holes: inner)))\ntool cut body\n"));
    assert!(volume(&e, "body").abs() < 1e-8);
    // its working extent goes past the stock, and it is itself no solid (#1966)
    let tool = e.map.ent_named("tool").unwrap().i();
    let b = gcs_core::solid::resolve(&e.sketch, tool, gcs_core::solid::REPORT_UNIT).bbox();
    assert!(b.hi[1] - b.lo[1] > 8.0, "{b:?}");
    assert!(e.sketch.evaluated_solid(tool, gcs_core::solid::ApproximationPolicy::Report).is_err());
}

#[test]
fn section_holes_accept_multiple_component_loops_and_revolutions() {
    // A section of area 2400 - 100 - 100 = 2200, with both holes at x=30.
    // Revolving about the left edge gives 2*pi*30*2200 by Pappus's theorem.
    let src = format!("{RECT}\ncomponent Hole(y: Length) gives (profile: path) {{\n\
        p := point hint((25, y))\nq := point hint((35, y))\n\
        r := point hint((35, y + 10mm))\ns := point hint((25, y + 10mm))\n\
        fix((25, y)) p\nfix((35, y)) q\nfix((35, y + 10mm)) r\nfix((25, y + 10mm)) s\n\
        profile := (a := line(p,q)) -> (b := line(q,r)) -> (c := line(r,s)) -> (d := line(s,p)) -> close\n}}\n\
        in std.front {{\nh0 := Hole(y: 5mm)\nh1 := Hole(y: 25mm)\n}}\n\
        section := face(ab, bc, cd, da, holes: h0.profile, h1.profile)\n\
        slab := solid(std.solids.Prism(section, from: -3mm, to: 0))\nturned := solid(std.solids.Revolution(section, about: da))\n\
        quarter := solid(std.solids.Revolution(section, about: da, to: 90deg))\n");
    let e = read(&src);
    let slab = e.sketch.evaluated_solid(e.map.ent_named("slab").unwrap().i(),
        gcs_core::solid::ApproximationPolicy::Report).unwrap();
    assert!((slab.volume() - 6600.0).abs() < 1e-7);
    let expected = 2.0 * std::f64::consts::PI * 30.0 * 2200.0;
    for (name, fraction) in [("turned", 1.0), ("quarter", 0.25)] {
        let i = e.map.ent_named(name).unwrap().i();
        let solid = e.sketch.evaluated_solid(i,
            gcs_core::solid::ApproximationPolicy::View { unit: 0.1 }).unwrap();
        assert!((solid.volume() / (expected * fraction) - 1.0).abs() < 0.005);
        assert!(solid.surviving_faces().contains(&format!("{name}.h0.profile.a")));
    }
}

/// A 10 × 10 square of loose lines at (25, 15) inside `RECT`, as the face `h`.
const SQUARE_HOLE: &str = "\
in std.front {
p := point hint((25, 15))
q := point hint((35, 15))
r := point hint((35, 25))
s := point hint((25, 25))
pq := line(p, q)
qr := line(q, r)
rs := line(r, s)
sp := line(s, p)
}
h := face(pq, qr, rs, sp)
";

#[test]
fn a_face_is_a_hole_as_it_stands() {
    // a hole of loose lines is written as a face: the plate is 2400 − 100 over a depth of 3
    let e = read(&format!("{RECT}{SQUARE_HOLE}plate := face(ab, bc, cd, da, holes: h)
\
        slab := solid(std.solids.Prism(plate, from: -3mm, to: 0))\n"));
    let slab = e.sketch.evaluated_solid(e.map.ent_named("slab").unwrap().i(),
        gcs_core::solid::ApproximationPolicy::Report).unwrap();
    assert!((slab.volume() - 6900.0).abs() < 1e-7, "{}", slab.volume());
    assert!(slab.surviving_faces().contains("slab.h.pq"), "{:?}", slab.surviving_faces());
}

/// A face used as a hole may be written below the face it is cut from (P2, #61; refused through
/// 0.277): what is refused is two faces each the other's hole, which no order builds.
#[test]
fn a_hole_face_is_one_loop_on_the_face_plane_in_any_order() {
    let plate = "plate := face(ab, bc, cd, da, holes: h)\n";
    for text in [format!("{RECT}{plate}{SQUARE_HOLE}"), format!("{RECT}{SQUARE_HOLE}{plate}")] {
        let e = read(&text);
        let plate = &e.sketch.faces[e.map.ent_named("plate").unwrap().i()];
        assert_eq!(plate.holes.len(), 1, "{text}");
        assert_eq!(plate.holes[0].edges.len(), 4, "{text}");
    }
    refused(&format!("{RECT}plate := face(ab, bc, cd, da, holes: other)\n\
        other := face(ab, bc, cd, da, holes: plate)\n"),
        Code::E080, "declare the hole's face before the face it is cut from");
    refused(&format!("{RECT}{HOLE}{SQUARE_HOLE}\
        holed := face(pq, qr, rs, sp, holes: hole)\nplate := face(ab, bc, cd, da, holes: holed)\n"),
        Code::E080, "has holes of its own");
}

#[test]
fn section_holes_refuse_invalid_boundaries() {
    use gcs_core::solid::ApproximationPolicy::Report;
    for (x, r, extra, message) in [
        (11, 2, "", "strictly inside"),
        (9, 2, "", "strictly inside"),
        (8, 2, "", "strictly inside"),
        // a hole of no radius is an edge of no length (#962)
        (0, 0, "", "`inner` has no length"),
        (0, 6, ", second", "disjoint"),
        (4, 3, ", second", "disjoint"),
        (7, 2, ", second", "disjoint"),
    ] {
        let src = format!("unit mm\nuse std\nuse std.solids (cut, union, common)\nin std.front {{\no := point hint((0, 0))\nh := point hint(({x}, 0))\nouter := circle(center: o) hint(r: 10)\ninner := circle(center: h) hint(r: {r})\nsecond := circle(center: o) hint(r: 5)\n}}\nsleeve := solid(std.solids.Prism(face(outer, holes: inner{extra}), from: -3mm, to: 0))\n");
        let e = read(&src);
        let err = e.sketch.evaluated_solid(0, Report).err().expect("invalid section must be refused");
        assert!(err.contains(message), "{src}\n{err}");
    }
    refused(&format!("{ANNULUS}bad := line(center, center)\nbadface := face(outer, holes: bad)\n"), Code::E080, "a named closed loop or a face");
    refused("unit mm\nuse std\nuse std.solids (cut, union, common)\nother := plane\nin std.front {\no := point\nouter := circle(center: o) hint(r: 10)\n}\nin other { h := point\ninner := circle(center: h) hint(r: 2) }\nbad := face(outer, holes: inner)\n", Code::E080, "one plane");
}

#[test]
fn section_holes_check_source_arc_and_line_tangencies_on_a_placed_plane() {
    use gcs_core::solid::ApproximationPolicy::Report;
    for (x, valid) in [(1, false), (2, true), (4, false)] {
        let src = format!("unit mm\nuse std\nuse std.solids (cut, union, common)\n\
            back := plane hint(origin: (0, 0, 12))\nfix(origin == (0, 0, 12)) back\nfix(dir == (1, 0, 0)) back.u\nfix(dir == (0, 1, 0)) back.v\n\
            in back {{\nc := point hint((0, 0))\n\
            a := point hint((0, -5))\nb := point hint((0, 5))\n\
            outline := (rim := arc(center: c, start: a, end: b) hint(r: 5)) -> (side := line(b,a)) -> close\n\
            h := point hint(({x}, 0))\ninner := circle(center: h) hint(r: 1)\n\
            sleeve := solid(std.solids.Prism(face(outline, holes: inner), from: -2mm, to: 0))\n}}\n");
        let e = read(&src);
        let result = e.sketch.evaluated_solid(0, Report);
        assert_eq!(result.is_ok(), valid, "x={x}: {:?}", result.as_ref().err());
        if let Ok(solid) = result {
            assert!((solid.volume() - 23.0 * std::f64::consts::PI).abs() < 0.1);
            assert_eq!(super::solid::unpaired(solid.mesh()), 0);
        }
    }
}

#[test]
fn section_holes_keep_component_paths_in_named_and_inline_sections() {
    let e = read("\
unit mm
use std
use std.solids (cut, union, common)
component Bore(x: Length) gives (bore: circle) {
c := point hint((x, 0))
bore := circle(center: c) hint(r: 1)
fix((x, 0)) c
radius(1) bore
}
component Part() {
o := point
outer := circle(center: o) hint(r: 10)
fix((0, 0)) o
radius(10) outer
left := Bore(x: -3mm)
right := Bore(x: 3mm)
section := face(outer, holes: left.bore, right.bore)
named := solid(std.solids.Prism(section, from: -2mm, to: 0))
inline := solid(std.solids.Prism(face(outer, holes: left.bore, right.bore), from: -2mm, to: 0))
}
in std.front {
p := Part()
}
");
    for name in ["p.named", "p.inline"] {
        let solid = e.sketch.evaluated_solid(e.map.ent_named(name).unwrap().i(),
            gcs_core::solid::ApproximationPolicy::Report).unwrap();
        for side in ["outer", "left.bore", "right.bore"] {
            assert!(solid.surviving_faces().contains(&format!("{name}.{side}")), "{:?}", solid.surviving_faces());
        }
        assert!((solid.volume() - 196.0 * std::f64::consts::PI).abs() < 0.6);
    }
}

#[test]
fn section_holes_keep_repeat_paths_stable_when_statements_are_inserted() {
    let source = "\
unit mm
use std
use std.solids (cut, union, common)
in std.front {
center := point
outer := circle(center: center) hint(r: 10)
repeat 2 as i {
c := point hint(((i * 6 - 3) * 1mm, 0))
bore := circle(center: c) hint(r: 1)
}
}
sleeve := solid(std.solids.Prism(face(outer, holes: bore[0], bore[1]), from: -2mm, to: 0))
";
    for src in [source.to_string(), format!("unrelated := point\n{source}")] {
        let e = read(&src);
        let solid = e.sketch.evaluated_solid(e.map.ent_named("sleeve").unwrap().i(),
            gcs_core::solid::ApproximationPolicy::Report).unwrap();
        for name in ["sleeve.outer", "sleeve.bore[0]", "sleeve.bore[1]"] {
            assert!(solid.surviving_faces().contains(name), "{:?}", solid.surviving_faces());
        }
    }
}

#[test]
fn section_holes_preserve_explicit_closure_winding_and_failed_face_cleanup() {
    let (p, errors) = parse(&format!("{RECT}{HOLE}\n\
        bad := face(a,b,c,d, holes: ab, -> close)\n\
        good := face(d,c,b,a, holes: hole, -> close)\nslab := solid(std.solids.Prism(good, from: -2mm, to: 0))\n"));
    assert!(errors.is_empty());
    let e = elaborate(&p);
    assert!(e.diags.iter().any(|d| d.code == Code::E080));
    assert_eq!(e.sketch.faces.len(), 3, "a failed face leaves no intermediate boundaries");
    assert_eq!(e.sketch.lines.len(), 8, "only the good face retains its four closing edges");
    let expected = (2400.0 - 25.0 * std::f64::consts::PI) * 2.0;
    assert!((volume(&e, "slab") - expected).abs() < 0.1);
    let src = format!("{RECT}{HOLE}\nslab := solid(std.solids.Prism(face(a,b,c,d, holes: hole, -> close), from: -2mm, to: 0))\n");
    let (mut p, _) = parse(&src);
    let printed = gcs_core::syntax::render_flat(&mut p).unwrap().to_string();
    assert!((volume(&read(&printed), "slab") - volume(&e, "slab")).abs() < 1e-8);
}

#[test]
fn vtwin_intake_passages_connect_without_opening_into_the_exhaust() {
    use gcs_core::{clear, constraints::SolidWord, solid::{ApproximationPolicy, WorldPoint}};
    let (p, errors, linked) = gcs_core::library::parse_linked(gcs_core::examples::VTWIN_PLATE);
    assert!(errors.is_empty() && linked.is_empty(), "{errors:?} {linked:?}");
    let mut e = elaborate(&p);
    assert!(e.ok(), "{:?}", e.diags);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let solid = |name: &str| e.sketch.evaluated_solid(
        e.map.ent_named(&format!("plate.{name}")).unwrap().i(),
        ApproximationPolicy::View { unit: 0.02 }).unwrap();
    let intake = ["air.plenum", "air.feedL.body", "air.feedR.body", "inlet.passage_s", "portLi", "portRi"];
    let exhaust = ["portLe", "portRe", "ventL.body", "ventR.body"];
    for a in intake {
        for b in exhaust {
            let verdict = clear::judge_evaluated(SolidWord::Clear, &solid(a), &solid(b), 3.9);
            assert_eq!(verdict.holds(), Some(true), "{a} versus {b}: {verdict:?}");
        }
    }

    // Each radial feed overlaps its port and the plenum by a finite area.
    // The inlet also reaches inside the arc, rather than merely touching its outside.
    let point = |name: &str| e.sketch.point_xy(e.map.ent_named(&format!("plate.{name}")).unwrap().i());
    let plenum = solid("air.plenum");
    let outer = point("air.co1");
    let rman = outer.0.hypot(outer.1) - 2.0;
    for (bank, feed, port, side) in [("l", "air.feedL.body", "portLi", -1.0), ("r", "air.feedR.body", "portRi", 1.0)] {
        let p = point(&format!("{bank}.ip.p"));
        let radius = p.0.hypot(p.1);
        let (c, s) = (p.0 / radius, p.1 / radius);
        let shared = WorldPoint([c * (rman + 0.5) - s * side * 0.5, 0.0,
            s * (rman + 0.5) + c * side * 0.5]);
        assert!(plenum.contains_world(shared) && solid(feed).contains_world(shared), "{feed} meets plenum");
        let shared = WorldPoint([p.0 - c * 0.5, 0.0, p.1 - s * 0.5]);
        assert!(solid(feed).contains_world(shared) && solid(port).contains_world(shared), "{feed} meets port");
    }
    let shared = WorldPoint([0.0, 0.0, rman + 1.0]);
    assert!(plenum.contains_world(shared) && solid("inlet.passage_s").contains_world(shared));
}

#[test]
fn throttle_revolution_matches_the_extruded_design_in_both_placements() {
    use gcs_core::solid::{ApproximationPolicy, WorldPoint};
    for (phi, height, page_x, page_y, offset) in [(0, 0, 0, 0, 0), (35, 72, 100, -80, 7)] {
        let src = format!("unit mm\nuse std\nuse std.solids (cut, union, common)\nuse hardware\nuse components.dims\nuse components.parts\nuse components.throttle\n\
            torgb := 2 * components.dims.rbar - 2 * (1 - hardware.oring_squeeze) * components.dims.tor\n\
            torw := hardware.oring_groove_w * components.dims.tor\n\
            front := plane hint(origin: ({page_x}, {back}, {page_y}))\n\
            fix(origin == ({page_x}, {back}, {page_y})) front\n\
            fix(dir == (1, 0, 0)) front.u\n\
            fix(dir == (0, 0, 1)) front.v\n\
            in front {{\nO := point\nfix((0, 0)) O\nc := components.parts.At(O, dx: 0mm, dy: {height}mm)\naxes := components.parts.Axes(O)\n\
            core := circle(center: c.p) hint(r: torgb / 2)\nradius(torgb / 2) core\n}}\n\
            thr := components.throttle.Throttle(c.p, axes.ax, phi: {phi}deg)\n\
            old_barrel := solid(std.solids.Prism(face(thr.barrel), from: -(components.dims.bossz / 2 + components.dims.tback), to: components.dims.bossz / 2))\n\
            old_hub := solid(std.solids.Prism(face(thr.hub), from: components.dims.bossz / 2, to: components.dims.bossz / 2 + components.dims.levw))\n\
            groove_section := face(thr.barrel, holes: core)\n\
            groove0 := solid(std.solids.Prism(groove_section, from: components.dims.torz - torw / 2, to: components.dims.torz + torw / 2))\n\
            groove1 := solid(std.solids.Prism(groove_section, from: -components.dims.torz - torw / 2, to: -components.dims.torz + torw / 2))\n\
            groove2 := solid(std.solids.Prism(groove_section, from: -(components.dims.bossz / 2 + components.dims.tretain) - torw / 2, to: -(components.dims.bossz / 2 + components.dims.tretain) + torw / 2))\n\
            reference := solid(old_barrel)\nold_hub union reference\nthr.arm union reference\nthr.knob_s union reference\n\
            thr.cross cut reference\ngroove0 cut reference\ngroove1 cut reference\ngroove2 cut reference\n",
            back = -offset);
        // (the two modules, giving what the old design is drawn from as well)
        let given = |name: &str| {
            let text = gcs_core::library::resolve(name)?.to_string();
            let shown = text
                .replace("component Axes(o: point) {", "component Axes(o: point) gives (ax: line) {")
                .replace("component Throttle(c: point, ref: line, phi: Angle) {", "component Throttle(c: point, \
                    ref: line, phi: Angle) gives (body: solid, arm: solid, knob_s: solid, cross: solid, \
                    barrel: circle, hub: circle) {");
            assert_eq!(shown != text, name.ends_with(".parts") || name.ends_with(".throttle"), "{name}");
            Some(shown)
        };
        let (p, linked) = crate::common::linked::linked_with(&src, &given);
        assert!(linked.is_empty(), "{linked:?}");
        let mut e = elaborate(&p);
        assert!(e.ok(), "{:?}", e.diags);
        assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
        let policy = ApproximationPolicy::View { unit: 0.02 };
        let new = e.sketch.evaluated_solid(e.map.ent_named("thr.body").unwrap().i(), policy).unwrap();
        let old = e.sketch.evaluated_solid(e.map.ent_named("reference").unwrap().i(), policy).unwrap();
        assert!((new.volume() / old.volume() - 1.0).abs() < 0.002,
            "phi={phi}: revolved {} versus extruded {}", new.volume(), old.volume());
        let mesh = e.sketch.evaluated_solid(e.map.ent_named("thr.body").unwrap().i(), ApproximationPolicy::Mesh).unwrap();
        assert_eq!(super::solid::unpaired(new.mesh()), 0, "phi={phi}: view mesh closes");
        assert_eq!(super::solid::unpaired(mesh.mesh()), 0, "phi={phi}: export mesh closes");
        let (a, b) = (new.world_bounds(), old.world_bounds());
        for k in 0..3 {
            assert!((a.lo[k] - b.lo[k]).abs() < 0.03 && (a.hi[k] - b.hi[k]).abs() < 0.03,
                "phi={phi}: {a:?} versus {b:?}");
        }
        let fi = e.map.ent_named("front").unwrap().i();
        let basis = e.sketch.basis(fi);
        let uv = e.sketch.point_xy(e.map.ent_named("c.p").unwrap().i());
        let normal = basis.normal();
        for x in [-4.5, -3.0, 0.0, 3.0, 4.5] {
            for y in [-4.5, -3.0, 0.0, 3.0, 4.5, 12.0, 22.0] {
                for z in [-13.5, -11.5, -8.0, -5.5, 0.0, 5.5, 8.0, 12.0] {
                    let p = basis.lift(uv.0 + x, uv.1 + y);
                    let p = WorldPoint(std::array::from_fn(|k| p[k] + z * normal[k]));
                    assert_eq!(new.contains_world(p), old.contains_world(p), "phi={phi}, {p:?}");
                }
            }
        }
        assert_eq!(e.sketch.solids.iter().filter(|s| s.name.starts_with("thr.")).count(), 5);
    }
}

/// A parabola `y := x²` about `o`, as a formula curve, with `a` and `b` held on it at `x = ∓1`.
const PARABOLA: &str = "\
unit mm
use std
use std.solids (cut, union, common)
component Par(o: point, u: Length) gives (p: point) {
  p := point(x: o.x + u, y: o.y + u * u / 1mm)
}
in std.front {
o := point
fix((0mm, 0mm)) o
}
k := trace(Par(o).p over u in (-2mm, 2mm))
in std.front {
a := point hint(y: 1mm)
b := point hint(y: 1mm)
c := point
fix((0mm, 3mm)) c
a in k hint(t: -1)
b in k hint(t: 1)
fix(x == -1mm) a
fix(x == 1mm) b
}
";

#[test]
fn a_face_runs_along_the_stretch_of_a_curve_between_two_points_held_on_it() {
    // the parabola from a to b and the chord back: 2 − 2/3 across, 3 deep
    let e = read(&format!("{PARABOLA}s := solid(std.solids.Prism(face(k from a to b, -> close), from: -3mm, to: 0))\n"));
    let v = volume(&e, "s");
    assert!((v - 4.0).abs() < 2e-3, "{v}");
    // the exact kernel reads the stretch as a B-spline fitted within `FIT_MM` of the curve
    let mut sk = e.sketch.clone();
    gcs_core::solve::solve(&mut sk, gcs_core::solve::SolveOpts::default());
    let root = (0..sk.solids.len()).find(|&i| sk.solids[i].name == "s").unwrap();
    let recipe = gcs_core::solid::cad::recipe(&sk, root).unwrap();
    let b = gcs_core::brep::recipe::build(&recipe).unwrap();
    b.check(1e-9).unwrap();
    let exact = gcs_core::brep::props::volume(&b);
    assert!((exact - 4.0).abs() <= 3.0 * 2.0 * 3.0 * gcs_core::solid::cad::FIT_MM, "{exact}");
    // either way round, and printed as written
    let back = read(&format!("{PARABOLA}s := solid(std.solids.Prism(face(k from b to a, -> close), from: -3mm, to: 0))\n"));
    assert!((volume(&back, "s") - 4.0).abs() < 2e-3);
    let (prog, _) = parse("f := face(k from a to b, -> close)\n");
    let mut text = String::new();
    gcs_core::syntax::write_stmt_to(&mut text, &prog.stmts().next().unwrap().kind).unwrap();
    assert!(text.contains("f := face(k from a to b, -> close)"), "{text}");
}

/// A hyperbola as its foci make it — every point `2a` farther from `far` than from `near`, `q`
/// going round the circle of radius `2a` about `far` and `p` the point of the ray through it as
/// far from `q` as from `near` — the foci as far from the centre as the corner of the box of the
/// asymptotes, its branch from 6 below the waist to 6 above turned about the axis between.
const HYPERBOLOID: &str = "\
unit mm
use std
use std.place (horizontal, vertical)
use std.solids
component Hyperbola(near: point, far: point, a: Length, u: Angle) gives (p: point) {
  q := point
  p := point
  foci := line(far, near)
  ray := line(far, q)
  far distance(2 * a) q
  foci angle(u) ray
  p in ray
  line(p, q) equal line(p, near)
}
in std.front {
  o := point
  fix((0, 0)) o
  corner := point
  fix((4, 6)) corner
  near := point hint((7.2, 0))
  far := point hint((-7.2, 0))
  horizontal (span := line(far, near))
  o midpoint span
  line(o, near) equal line(o, corner)
  low := point hint((5.66, -6))
  high := point hint((5.66, 6))
  low in k hint(t: -25)
  high in k hint(t: 25)
  fix(y == -6mm) low
  fix(y == 6mm) high
  foot := point hint((0, -6))
  head := point hint((0, 6))
  horizontal (top := line(high, head))
  construction spindle := line(head, foot)
  vertical spindle
  horizontal (bottom := line(foot, low))
  fix(x == 0mm) foot
}
k := trace(Hyperbola(near, far, a: 4mm).p over u in (-30deg, 30deg))
s := solid(std.solids.Revolution(face(k from low to high, top, spindle, bottom), about: std.z))
";

/// A stretch of a traced curve in a profile is held as near as the kernel holds a surface it fits
/// (`cad::HELD_MM`), not only within `FIT_MM`: the hyperboloid of one sheet of waist 4 and 6 to
/// each end is `256π`, its side `8π(2√22 + (18/√13) asinh(√13/3))` and its ends `64π`, read here
/// to 1e-8 where the fit within `FIT_MM` alone read the volume 1e-6 off (brep-bench's
/// `geometry/hyperboloid`, graded to 1e-6).
#[test]
fn a_stretch_turned_is_held_as_near_as_a_fitted_surface() {
    use std::f64::consts::PI;
    let e = read(HYPERBOLOID);
    let mut sk = e.sketch.clone();
    gcs_core::solve::solve(&mut sk, gcs_core::solve::SolveOpts::default());
    let root = (0..sk.solids.len()).find(|&i| sk.solids[i].name == "s").unwrap();
    let recipe = gcs_core::solid::cad::recipe(&sk, root).unwrap();
    let b = gcs_core::brep::recipe::build(&recipe).unwrap();
    b.check(1e-9).unwrap();
    let volume = 256.0 * PI;
    let k = 13f64.sqrt() / 3.0;
    let area = 8.0 * PI * (2.0 * 22f64.sqrt() + 18.0 / 13f64.sqrt() * k.asinh()) + 64.0 * PI;
    let v = gcs_core::brep::props::volume(&b);
    let a = b.faces().iter().map(|f| gcs_core::brep::props::area(&b, f)).sum::<f64>();
    assert!((v - volume).abs() <= 1e-8 * volume, "{v} against {volume}");
    assert!((a - area).abs() <= 1e-8 * area, "{a} against {area}");
}

#[test]
fn a_curve_in_a_face_is_a_stretch_between_points_held_on_it() {
    refused(&format!("{PARABOLA}f := face(k, -> close)\n"), Code::E080, "name the stretch");
    refused(&format!("{PARABOLA}f := face(k from a to c, -> close)\n"), Code::E080, "`c` is not held on `k`");
    refused(&format!("{PARABOLA}f := face(k from a to a, -> close)\n"), Code::E080, "to itself");
    refused(&format!("{PARABOLA}l := line(a, c)\nf := face(l from a to c, -> close)\n"), Code::E080, "runs along a curve");
    refused(&format!("{PARABOLA}f := face(k from a to b, k from b to a)\n"), Code::E080, "twice");
    // and a face refused after minting one stretch leaves no stretch behind
    let (prog, _) = parse(&format!("{PARABOLA}f := face(k from a to b, k from b to a)\n"));
    assert_eq!(elaborate(&prog).sketch.curves.len(), 1);
}

/// **An arc and its centre are a pie slice** (#952, [0.219]): `face(rim, o, -> close)` — the arc
/// meets neither neighbour, but both are the one corner, so its two readings are one loop walked
/// either way, a run minted from each of its ends to the centre.  Listed either way round it is
/// the quarter disc; an arc between two *different* corners keeps its refusal.
#[test]
fn a_pie_slice_is_an_arc_and_its_centre() {
    let src = "\
unit mm
use std
use std.solids (cut, union, common)
in std.front {
o := point
fix((0, 0)) o
sa := point
fix((50, 0)) sa
sb := point hint((0, 50))
fix(x == 0mm) sb
rim := arc(center: o, start: sa, end: sb) hint(r: 50)
}
";
    for walk in ["rim, o, -> close", "o, rim, -> close"] {
        let mut e = read(&format!("{src}sector := face({walk})\n\
            wedge := solid(std.solids.Prism(sector, from: -2mm, to: 0))\n"));
        assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success, "{walk}");
        let v = volume(&e, "wedge");
        let want = 2.0 * std::f64::consts::PI * 50.0 * 50.0 / 4.0;
        assert!((v - want).abs() <= 1e-3 * want, "{walk}: {v} against {want}");
    }
    refused(&format!("{src}q := point hint((60, 60))\nbad := face(o, rim, q, -> close)\n"),
            Code::E080, "meets neither");
}

/// **A face lists what is declared** (#952): an edge written in place in a face's brackets is
/// refused saying so, and naming the chain that draws a loop in place — not a bare "expected `,`".
#[test]
fn a_face_declares_no_edge_of_its_own() {
    refused(&format!("{RECT}bad := face(line(a, b), bc, cd, da)\n"), Code::E100,
            "a loop drawn in place is a chain");
}

/// **A solid refused before a body that is rounded leaves the round over the body** (#952): the
/// sets a round's region reads were gathered before the solids were built, naming each by where it
/// was to be made, and a solid refused before them shifted every later one — so the round's region
/// named itself, and read itself until the stack ran out.  Now the refusal is said once and the
/// rest elaborates.
#[test]
fn a_refused_solid_shifts_no_set_onto_another() {
    let src = "\
unit mm
use std
use std.solids
use std.rounds (round)
in std.top {
  a := point
  b := point
  c := point
  fix((0, 0)) a
  fix((100, 0)) b
  fix((0, 20)) c
  long := face(a, b, c, -> close)
}
bar := solid(std.solids.Prism(long, from: 0mm, to: 10mm))
rib := solid(std.solids.Prism(nothing, from: 0mm, to: 10mm))
plate := solid(bar)
plate.bar.near round(r: 2mm) plate.bar.close0
";
    let (p, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let e = elaborate(&p);
    let said: Vec<String> = e.errors().map(|d| format!("{}: {}", d.code.as_str(), d.message))
        .collect();
    assert!(said.iter().all(|m| m.starts_with("E101") && m.contains("nothing")), "{said:?}");
    // the round's regions read the plate, never themselves
    for (i, s) in e.sketch.solids.iter().enumerate() {
        if let gcs_core::model::SolidDef::Region { terms, .. } = &s.def {
            assert!(terms.iter().flat_map(|t| t.shape.entities())
                .all(|x| x.kind != gcs_core::model::EntKind::Solid || x.i() != i),
                "{} reads itself", e.sketch.solid_name(i));
        }
    }
}
