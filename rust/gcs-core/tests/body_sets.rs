//! **A body word takes a set** (#1923, [0.412]): `x` of `x cut B`, `x union B` and `x common B` is
//! any set of points, as `std.solids` defines them — a solid, a set the document names, one
//! written in place.  A set with no end cuts a body or is kept in common with it, ended by the
//! body, and is refused in union with one by name.  A face it makes is called by the set.
use gcs_core::brep::{export, props, sweep::Say};
use gcs_core::model::SolidDef;
use gcs_core::program::Elaborated;
use gcs_core::solid::faces::{face_paths, FacePath};
use std::f64::consts::PI;

use crate::common::{ent, lenient, parsed::prog_of, text::solved};

/// A disc of radius 5 and thickness 5, and a circle of radius 2 to bore it by.
const PLATE: &str = "unit mm\nuse std\nuse std.solids (cut, union, common, Prism, Through)\n\
    in std.top {\n  o := fix((0, 0)) point\n  k := circle(center: o) hint(r: 5)\n\
    bore := circle(center: o) hint(r: 2)\n}\nradius(5) k\nradius(2) bore\n\
    plate := solid(Prism(face(k), from: 0mm, to: 5mm))\n";
const ROD: &str = "rod := { p | p distance(<= 2mm) std.z }\n";

fn drawn(rest: &str) -> Elaborated {
    solved(&format!("{PLATE}{rest}"))
}

fn volume(e: &Elaborated, name: &str) -> f64 {
    let x = e.sketch.exact_solid(ent(e, name).i()).unwrap_or_else(|m| panic!("`{name}`: {m}"));
    props::volume(&x.brep)
}

/// Its STEP file as this kernel writes it, under one name.
fn step(e: &Elaborated, name: &str) -> String {
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    let x = export::exact(&e.sketch, ent(e, name).i(), None, None, &say).unwrap_or_else(|m| panic!("{m:?}"));
    export::step(&x, "part", None, &say).unwrap()
}

/// What a STEP file states, whichever edge each loop is counted from: its entities without their
/// numbers, sorted.
fn stated(step: &str) -> Vec<&str> {
    let mut lines: Vec<&str> = step.lines().map(|l| l.split_once(" = ").map_or(l, |(_, e)| e)).collect();
    lines.sort_unstable();
    lines
}

/// The names of its faces as a reader is told them, sorted.
fn faces(e: &Elaborated, name: &str) -> Vec<String> {
    let i = ent(e, name).i();
    let mut v: Vec<String> = face_paths(&e.sketch, i).iter().map(FacePath::text)
        .map(|f| gcs_core::vocab::face_said(&format!("{name}.{f}"))).collect();
    v.sort();
    v
}

/// What is wrong with the document, where it is read or once it is solved.
fn refused(rest: &str) -> Vec<String> {
    let text = format!("{PLATE}{rest}");
    let (mut e, mut said) = lenient::read(&text);
    if e.ok() {
        gcs_core::solve::solve(&mut e.sketch, Default::default());
        said.extend(gcs_core::program::solid_errors(&e.sketch, &e.map, &prog_of(&text)).iter()
            .map(|d| format!("{}:{}: {}", d.code.as_str(), &text[d.span.lo as usize..d.span.hi as usize], d.message)));
    }
    assert!(!said.is_empty(), "accepted: {rest}");
    said
}

/// A set the document names is what a body is cut by, and the solid is the one a set over both
/// builds (`{ p | p in plate; p not in rod }`): the same volume, the same surfaces, edges and
/// corners, and the set itself is no part.
#[test]
fn a_named_set_cuts_a_body() {
    let whole = drawn(&format!("{ROD}part := solid({{ p | p in plate; p not in rod }})\n"));
    let want = step(&whole, "part");
    assert!((volume(&whole, "part") - PI * (25.0 - 4.0) * 5.0).abs() < 1e-9);
    for rest in ["rod cut plate\n", "plate and { q | q not in rod }\n"] {
        let e = drawn(&format!("{ROD}{rest}"));
        assert_eq!(volume(&e, "plate").to_bits(), volume(&whole, "part").to_bits(), "{rest}");
        assert_eq!(stated(&step(&e, "plate")), stated(&want), "{rest}");
        assert_eq!(faces(&e, "plate"), ["plate.far", "plate.k", "plate.near", "plate.rod.rod"]);
        // `plate` is the one part, and `rod` no name of a solid's
        assert_eq!(gcs_core::model::objects(&e.sketch).len(), 1, "{rest}");
        assert!(e.map.ent_named("rod").is_none());
    }
    let first = solved(&format!("{}{ROD}", PLATE.replace("in std.top", "rod cut plate\nin std.top")));
    assert_eq!(step(&first, "plate"), step(&drawn(&format!("{ROD}rod cut plate\n")), "plate"));
}

/// The set is one solid however many bodies it is cut from, ended by each; and a solid said of a
/// set with no end is cut the same.
#[test]
fn a_set_with_no_end_is_ended_by_the_bodies_it_cuts() {
    let e = drawn(&format!("{ROD}far := solid(Prism(face(k), from: 60mm, to: 70mm))\n\
        rod cut plate\nrod cut far\n"));
    assert!((volume(&e, "plate") - PI * 21.0 * 5.0).abs() < 1e-9);
    assert!((volume(&e, "far") - PI * 21.0 * 10.0).abs() < 1e-9);
    assert_eq!(e.sketch.solids.len(), 5, "two bodies, the stock of each, and the rod");
    let solid = drawn(&format!("{ROD}r := solid(rod)\nr cut plate\n"));
    let set = drawn(&format!("{ROD}rod cut plate\n"));
    assert_eq!(stated(&step(&solid, "plate")), stated(&step(&set, "plate")));
    // half a plate, by a half-space
    let e = drawn("low := { p | p distance(<= 2mm, along: n) std.top }\nlow cut plate\n");
    assert!((volume(&e, "plate") - PI * 25.0 * 3.0).abs() < 1e-9);
}

/// `common` keeps what is in the set, and `union` joins a set that has an end.
#[test]
fn a_named_set_is_kept_in_common_or_joined() {
    let ball = "ball := { p | p distance(<= 6mm) std.origin }\n";
    let e = drawn(&format!("{ball}ball common plate\n"));
    let (r, h) = (6f64, 11f64.sqrt());
    // the disc up to where the ball is narrower, and the ball's slice from there to 5
    let slice = PI * ((36.0 * 5.0 - 125.0 / 3.0) - (36.0 * h - h * h * h / 3.0));
    assert!((volume(&e, "plate") - (PI * 25.0 * h + slice)).abs() < 1e-9, "{}", volume(&e, "plate"));
    let kept = volume(&e, "plate");
    let e = drawn(&format!("{ball}ball union plate\n"));
    let both = PI * 125.0 + 4.0 / 3.0 * PI * r * r * r - kept;
    assert!((volume(&e, "plate") - both).abs() < 1e-9, "{}", volume(&e, "plate"));
}

/// What a set kept in common is outside of is cut from the body, each solid a term of its own, and
/// the rest of the set is what is kept.
#[test]
fn a_set_outside_solids_cuts_each_of_them() {
    let e = drawn("post := solid(Prism(face(bore), from: 1mm, to: 9mm))\n\
        S := { p | p not in post; p distance(>= 1mm) std.z; p distance(<= 4mm) std.z }\n\
        S common plate\n");
    // the ring between 1 and 4 below the post, and between 2 and 4 round it
    assert!((volume(&e, "plate") - PI * (15.0 + 12.0 * 4.0)).abs() < 1e-9, "{}", volume(&e, "plate"));
    let SolidDef::Body { through, bound, .. } = &e.sketch.solids[ent(&e, "plate").i()].def
    else { panic!("a body") };
    assert_eq!((through.len(), bound.len()), (1, 1));
}

/// A union with a set that has no end is refused by its name, at the union, whatever else the set
/// cuts.
#[test]
fn a_union_with_no_end_is_refused_by_name() {
    for rest in ["rod union plate\n",
                 "b := solid(Prism(face(k), from: 6mm, to: 9mm))\nrod cut b\nrod union plate\n"] {
        let said = refused(&format!("{ROD}{rest}"));
        assert!(said[0].starts_with("E080:rod union plate: `rod` has no end"), "{said:?}");
    }
    // outside a solid, or several, is all of space but what they fill
    let said = refused("post := solid(Prism(face(bore), from: 1mm, to: 9mm))\n\
        away := { p | p not in post }\naway union plate\n");
    assert!(said.iter().any(|m| m.contains("`away` has no end")), "{said:?}");
}

/// Set in a component, a repeat and a word a file defines: each use's own, ended by its body.
#[test]
fn a_set_cuts_where_it_is_written() {
    let e = drawn("component Drilled(body: solid) {\n  \
        rod := { p | p distance(<= 2mm) std.z }\n  rod cut body\n}\nDrilled(plate)\n");
    assert!((volume(&e, "plate") - PI * 21.0 * 5.0).abs() < 1e-9);
    let e = drawn("repeat 2 as i {\n  \
        r := { p | p distance(<= 1mm * (i + 1)) std.z; \
                   p distance(<= 3mm * i + 2mm, along: n) std.top }\n  r cut plate\n}\n");
    assert!((volume(&e, "plate") - (PI * 125.0 - PI * 20.0)).abs() < 1e-9, "{}", volume(&e, "plate"));
    let mut said = faces(&e, "plate");
    said.retain(|f| f.starts_with("plate.r["));
    assert!(!said.is_empty(), "{:?}", faces(&e, "plate"));
}

/// A set is written in place on either side of a word, a call or a literal: the solid is the one
/// its name builds, no part, and a face of it is the body's, its set having no name.
#[test]
fn a_set_written_in_place_cuts_a_body() {
    let named = drawn("c := face(bore)\nhole := Through(c)\nhole cut plate\n");
    let solid = drawn("hole := solid(Through(face(bore)))\nhole cut plate\n");
    assert_eq!(faces(&named, "plate"), faces(&solid, "plate"));
    assert!(faces(&named, "plate").contains(&"plate.hole.bore".to_string()));
    assert_eq!(step(&named, "plate"), step(&solid, "plate"));
    for rest in ["Through(face(bore)) cut plate\n", "plate and { p | p not in Through(face(bore)) }\n"] {
        let e = drawn(rest);
        assert_eq!(step(&e, "plate"), step(&solid, "plate"), "{rest}");
        let tool = |f: &String| f == "a face of `plate`";
        let (of_it, own): (Vec<_>, Vec<_>) = faces(&e, "plate").into_iter().partition(tool);
        assert_eq!((of_it.len(), own), (3, ["plate.far", "plate.k", "plate.near"].map(String::from).to_vec()));
        assert_eq!(gcs_core::model::objects(&e.sketch).len(), 1, "{rest}");
    }
    let rod = drawn(&format!("{ROD}rod cut plate\n"));
    for rest in ["{ p | p distance(<= 2mm) std.z } cut plate\n",
                 "plate and { p | p not in { q | q distance(<= 2mm) std.z } }\n"] {
        assert_eq!(step(&drawn(rest), "plate"), step(&rod, "plate"), "{rest}");
    }
    // the set over both, kept in common, is the set case 2 writes, to the byte
    let whole = drawn(&format!("{ROD}part := solid({{ p | p in plate; p not in rod }})\n"));
    let kept = drawn("plate and { p | p distance(>= 2mm) std.z }\n");
    assert_eq!(step(&kept, "plate"), step(&whole, "part"));
}

/// Each of two sets written in place is its own, and one a file's word is given is a set too.
#[test]
fn a_word_of_a_file_takes_a_set_written_in_place() {
    let e = drawn("Prism(face(bore), from: 0mm, to: 2mm) cut plate\n\
        Prism(face(bore), from: 4mm, to: 9mm) union plate\n");
    assert!((volume(&e, "plate") - (PI * 125.0 - PI * 8.0 + PI * 16.0)).abs() < 1e-9);
    let e = solved(&format!("{}Through(face(bore)) bored plate\n",
        PLATE.replacen("in std.top", "h bored B := B and { p | p not in h }\nin std.top", 1)));
    assert!((volume(&e, "plate") - PI * 21.0 * 5.0).abs() < 1e-9);
}

/// The printer writes a set in place back where it stood, and what it writes is read the same.
#[test]
fn a_set_written_in_place_is_printed_as_written() {
    for line in ["Through(face(bore)) cut plate", "{ p | p distance(<= 2mm) std.z } cut plate",
                 "plate and { p | p not in Through(face(bore)) }",
                 "plate and { p | p distance(>= 2mm) std.z }",
                 "plate or { p | p distance(<= 6mm) std.origin }"] {
        let mut prog = prog_of(&format!("{PLATE}{line}\n"));
        let text = gcs_core::syntax::render_flat(&mut prog).unwrap().to_string();
        assert!(text.lines().any(|l| l == line), "`{line}`:\n{text}");
        assert!(!text.contains('#'), "{text}");
    }
}

/// A union with a set of no end is refused, a set of no name called what it is.
#[test]
fn a_nameless_union_with_no_end_is_refused() {
    let said = refused("{ p | p distance(<= 2mm) std.z } union plate\n");
    assert!(said[0].contains("the set written here has no end"), "{said:?}");
    let said = refused("Through(face(bore)) union plate\n");
    assert!(said[0].contains("the set written here is a prism through everything"), "{said:?}");
    assert!(said.iter().all(|m| !m.contains('#')), "{said:?}");
    // in an instance as at the root, and two of them told apart
    let text = format!("{PLATE}component Bored(b: solid, c: circle) {{\n  \
        Through(face(c)) cut b\n  Prism(face(c), from: 1mm, to: 2mm) union b\n}}\nBored(plate, bore)\n");
    let e = solved(&text);
    let said: Vec<String> = gcs_core::program::solid_diagnostics(&e.sketch, &e.map, &prog_of(&text))
        .into_iter().map(|d| d.message).collect();
    assert!(said.iter().all(|m| !m.contains('#')), "{said:?}");
    assert!(said.iter().any(|m| m.contains(
        "the set written here lies wholly in what another set written in place cuts from `plate`")), "{said:?}");
}

/// A closed curve given to a `face` formal is, to a solid, the face it bounds, whether the set is
/// the solid's, a tool of a body, or a term of another set: each word of `std.solids` builds of a
/// circle what it builds of its face.
#[test]
fn a_closed_curve_is_the_face_it_bounds() {
    for call in ["Through(SEC)", "Prism(SEC, from: 1mm, to: 9mm)",
                 "std.solids.Between(SEC, along: std.z, from: 1mm, to: 9mm)",
                 "std.solids.Drafted(SEC, from: 1mm, to: 9mm, draft: 3deg)",
                 "std.solids.Countersink(SEC, angle: 90deg)"] {
        let given = |sec: &str| {
            let call = call.replace("SEC", sec);
            [format!("{call} cut plate\n"), format!("hole := solid({call})\nhole cut plate\n")]
                .map(|rest| step(&drawn(&rest), "plate"))
        };
        assert_eq!(given("bore"), given("face(bore)"), "{call}");
    }
    // its section drawn beside the plate, turned about a line
    let ring = |sec: &str| step(&drawn(&format!("in std.front {{\n  m := fix((3.5, 2)) point\n  \
        c := circle(center: m) hint(r: 0.5)\n  e0 := fix((0, 0)) point\n  e1 := fix((0, 1)) point\n  \
        ax := line(e0, e1)\n}}\nradius(0.5) c\nstd.solids.Revolution({sec}, about: ax) cut plate\n")),
        "plate");
    assert_eq!(ring("c"), ring("face(c)"));
    // named, its face is called by the set and the curve
    let hole = drawn("hole := Through(bore)\nhole cut plate\n");
    let solid = drawn("hole := solid(Through(face(bore)))\nhole cut plate\n");
    assert_eq!(step(&hole, "plate"), step(&solid, "plate"));
    assert_eq!(faces(&hole, "plate"), faces(&solid, "plate"));
    // in a set's body, and handed on by a family of the document's
    let mine = "component Mine(c: face) := { p | p in Prism(c, from: 1mm, to: 3mm) }\nf := face(bore)\n";
    for (of, rest) in [("part", "part := solid({ p | p in plate; p not in Mine(SEC) })\n"),
                       ("plate", "Mine(SEC) cut plate\n")] {
        let given = |sec| step(&drawn(&format!("{mine}{}", rest.replace("SEC", sec))), of);
        assert_eq!(given("bore"), given("f"), "{rest}");
    }
}

/// Anything else a family reads of the curve is the curve's, as it was: its centre, and a drawn
/// point on it or on the surface it sweeps.
#[test]
fn a_curve_given_as_a_face_keeps_its_own_members() {
    let e = drawn("component Ball(f: face, r: Length) \
        gives (r: Length) := { p | p distance(<= r) f.center }\n\
        ball := solid(Ball(bore, r: 1mm))\nq := point hint((1, 0, 3))\nq in boundary(Through(bore))\n\
        component On(f: face) := { p | p in f }\nt := point in std.top hint((1, 0))\nt in On(bore)\n");
    assert!((volume(&e, "ball") - 4.0 / 3.0 * PI).abs() < 1e-9);
    for name in ["q", "t"] {
        let p = e.sketch.lifted(ent(&e, name).i());
        assert!((p[0].hypot(p[1]) - 2.0).abs() < 1e-9, "{name}: {p:?}");
    }
}

/// A curve with two ends bounds no face.
#[test]
fn an_open_curve_is_no_section() {
    let said = refused("l := line(o, k.center) in std.top\nThrough(l) cut plate\n");
    assert!(said.iter().any(|m| m.contains("a swept solid is written over a face, and this is a line")),
            "{said:?}");
}

/// A drawn point is in no swept face, by a curve given for it as by the face itself: read over the
/// curve, it would be on the rim.
#[test]
fn a_drawn_point_is_in_no_sweep_of_a_curve() {
    for section in ["bore", "disc"] {
        for st in ["claim ins in hole", "ins in hole", "ins not in hole"] {
            let said = refused(&format!("disc := face(bore)\nhole := Through({section})\nins := point in std.top hint((1, 0))\n{st}\n"));
            assert!(said.iter().any(|m| m.contains("`ins` is a drawn point")), "{section} {st}: {said:?}");
        }
    }
}

/// What a set is outside of ends nothing: in `union` with a body, or a solid alone, one with no
/// other end is refused; within a ball it has one.
#[test]
fn a_set_outside_a_solid_has_no_end_by_it() {
    let bodies = "construction tool := solid(Prism(face(bore), from: 0mm, to: 5mm))\n";
    for st in ["{ p | p not in tool; p distance(<= 5mm) std.z } union plate",
               "s := solid({ p | p not in tool; p distance(<= 5mm) std.z })"] {
        let said = refused(&format!("{bodies}{st}\n"));
        assert!(said.iter().any(|m| m.starts_with("E080") && m.contains("has no end")), "{st}: {said:?}");
    }
    drawn(&format!("{bodies}s := solid({{ p | p not in tool; p distance(<= 9mm) std.origin }})\n"));
}
