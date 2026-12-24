//! **Every pair of an assembly's solids, with no claim written** (#539): what shares material is
//! found, how deep and where, and what only touches is not — held to closed forms, on parts whose
//! faceting could not tell.
use crate::common::lenient::solved;
use gcs_core::clear::{interference, Interference};
use gcs_core::model::Sketch;
use gcs_core::overview::shown_objects;
use std::f64::consts::PI;

const HEAD: &str = "unit mm\nuse std\nuse std.solids (cut)\n";

fn check(sk: &Sketch) -> Interference {
    interference(sk, &shown_objects(sk))
}

/// The names of each pair that shares material, deepest first.
fn overlaps(sk: &Sketch, found: &Interference) -> Vec<[String; 2]> {
    found.overlapping.iter().map(|m| [m.a, m.b].map(|i| sk.solids[i].name.clone())).collect()
}

/// A block `name`, ten square in the front and five deep, its corner at `(x, 0)`.
fn block(name: &str, x: f64) -> String {
    format!("in std.front {{\n{name}a := point\n{name}b := point hint(({}, 0))\n\
        {name}c := point hint(({}, 10))\n{name}d := point hint(({x}, 10))\nfix(({x}, 0)) {name}a\n\
        fix(({}, 0)) {name}b\nfix(({}, 10)) {name}c\nfix(({x}, 10)) {name}d\n}}\n\
        {name} := solid(std.solids.Prism(face({name}a, {name}b, {name}c, {name}d, -> close), \
        from: -5mm, to: 0))\n", x + 10., x + 10., x + 10., x + 10.)
}

/// A shaft of radius `r`, 30 long, through a collar bored at 8, both about one centre.
fn shaft(r: f64) -> String {
    format!("{HEAD}in std.front {{\no := point\nfix((0, 0)) o\nrim := radius(20mm) circle(center: o)\n\
        eye := radius(8mm) circle(center: o)\njournal := radius({r}mm) circle(center: o)\n}}\n\
        collar := solid(std.solids.Prism(face(rim, holes: eye), from: -10mm, to: 0))\n\
        shaft := solid(std.solids.Prism(face(journal), from: -20mm, to: 10mm))\n")
}

#[test]
fn a_pair_that_shares_material_is_found_and_one_that_touches_is_not() {
    // a stands two into b, b touches c face to face, and d stands clear of them all
    let src = format!("{HEAD}{}{}{}{}", block("a", 0.), block("b", 8.), block("c", 18.), block("d", 60.));
    let sk = solved(&src).sketch;
    let found = check(&sk);
    assert_eq!((found.solids.len(), found.pairs(), found.near), (4, 6, 2));
    assert_eq!(overlaps(&sk, &found), [["a", "b"]]);
    assert!(found.undecided.is_empty() && found.unbuilt.is_empty(), "{found:?}");
    // the largest ball in what they share is as wide as the overlap
    let m = &found.overlapping[0];
    assert!((m.depth - 2.).abs() <= 1e-3 + m.within, "{m:?}");
    let at = m.nearest.as_ref().expect("where").at_a;
    assert!(at[0] > 8. && at[0] < 10., "{at:?}");
}

#[test]
fn a_shaft_as_wide_as_its_bore_touches_it_and_one_a_hair_wider_does_not() {
    let sk = solved(&shaft(8.)).sketch;
    let found = check(&sk);
    assert_eq!(found.near, 1);
    assert!(found.clear(), "{found:?}");

    // pressed in, five micrometres on the radius: far under what the facets can tell
    let r = 8.005;
    let sk = solved(&shaft(r)).sketch;
    let found = check(&sk);
    assert_eq!(overlaps(&sk, &found), [["collar", "shaft"]]);
    let m = &found.overlapping[0];
    let want = PI * (r * r - 64.) * 10.;
    let volume = m.volume.expect("read off the exact solids");
    assert!((volume - want).abs() < 1e-6 * want, "{volume} against {want}");
    // the film's two rims are as thin as it is
    assert!((m.depth - 0.005).abs() < 1e-5, "{m:?}");
}

#[test]
fn what_is_found_is_said_deepest_first_with_where_each_solid_is_written() {
    let src = format!("{HEAD}{}{}{}", block("a", 0.), block("b", 9.), block("c", 16.));
    let sk = solved(&src).sketch;
    let found = check(&sk);
    assert_eq!(overlaps(&sk, &found), [["b", "c"], ["a", "b"]]);
    let lines = gcs_core::report::interference_text(&sk, &found, &|i| (i == 0).then(|| "x.sv:9:1".into()));
    assert_eq!(lines[0], "interference: 3 solids, 3 pairs (2 near): 2 sharing material");
    assert!(lines[1].starts_with("  `b` and `c` overlap 3mm deep"), "{lines:?}");
    assert!(lines[2].starts_with("  `a` (x.sv:9:1) and `b` overlap 1mm deep"), "{lines:?}");
    assert!(lines[2].contains("deepest at (9.5, "), "{lines:?}");
    let json = gcs_core::report::interference_json(&sk, &found);
    assert_eq!(json.get("overlapping").expect("the pairs").arr().len(), 2);
}
