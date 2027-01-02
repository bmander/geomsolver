//! The curves drawn from a point on a set, on a drawing's sheets (#106): which view draws one, what
//! styles it, and what a rule naming a set no sheet draws is told.

use crate::common::read_solved;
use gcs_core::drawing::{self, Error, Model};
use gcs_core::model::Sketch;
use gcs_core::program::Elaborated;
use std::collections::BTreeMap;

/// A ball in each of two instances, a region used by its boundary, a set written where it is used,
/// one that is a surface, and one no point is on.
const MODEL: &str = "unit mm\nuse std\nuse std.place (horizontal)\n\
    component Rig(o: point) gives (ball: set) {\n  ball := { p | p distance(10mm) o }\n  \
      q := point in std.front hint((8, 0))\n  h := line(o, q)\n  horizontal h\n  q in ball\n}\n\
    o := point in std.front\nfix((0, 0)) o\ne := point in std.front\nfix((60, 0)) e\n\
    u := Rig(o)\nv := Rig(e)\n\
    k := { p | p distance(<= 25mm) o }\na := point in std.front hint((0, 25))\na in boundary(k)\n\
    c := point in std.front hint((3, 4))\nc in { p | p distance(5mm) o }\n\
    S := { p | p distance(30mm) o }\nw := point hint((10, 20, 15))\nw in S\n\
    bare := { p | p distance(7mm) o }\n\
    top := point in std.top hint((0, 12))\nring := { p | p distance(12mm) o }\ntop in ring\n";

fn sheet((e, sk): &(Elaborated, Sketch), body: &str) -> Result<String, Error> {
    let doc = drawing::parse(&format!(
        "model m from \"m.sv\"\nsheet s {{ size (200mm, 200mm)\n{body}\n}}")).unwrap();
    let models = BTreeMap::from([("m".to_string(), Model { sketch: sk, names: &e.map })]);
    drawing::render(&doc, &models, None)
}

/// Each curve of the sheet drawn of a path: the path, and the line it is written on.
fn curves(svg: &str) -> Vec<(String, &str)> {
    svg.lines().filter_map(|l| {
        let path = l.split_once("data-path=\"")?.1.split('"').next()?;
        Some((path.to_string(), l))
    }).collect()
}

fn paths(svg: &str) -> Vec<String> {
    curves(svg).into_iter().map(|(p, _)| p).collect()
}

fn places(line: &str) -> Vec<(f64, f64)> {
    line.split_once("points=\"").unwrap().1.split('"').next().unwrap().split_whitespace().map(|p| {
        let (x, y) = p.split_once(',').unwrap();
        (x.parse().unwrap(), y.parse().unwrap())
    }).collect()
}

const PX: f64 = 96.0 / 25.4;

#[test]
fn a_sketch_draws_the_sets_of_what_it_names_in_its_plane() {
    let m = read_solved(MODEL);
    let of = |body: &str| paths(&sheet(&m, body).unwrap());
    let written = "{ p | p distance(5mm) o }";
    assert_eq!(of("sketch v(m) at (100mm, 100mm)"), ["u.ball", "v.ball", "boundary(k)", written]);
    // a scope's own; a set by itself, by its name or its boundary's; one with no name by its point
    assert_eq!(of("sketch v(m.u) at (100mm, 100mm)"), ["u.ball"]);
    assert_eq!(of("sketch v(m.v.ball) at (100mm, 100mm)"), ["v.ball"]);
    assert_eq!(of("sketch v(m.k) at (100mm, 100mm)"), ["boundary(k)"]);
    assert_eq!(of("sketch v(m.c) at (100mm, 100mm)"), [written]);
    // the plane it is drawn in, and no other
    assert_eq!(of("sketch v(m) from m.std.top at (100mm, 100mm)"), ["ring"]);
}

#[test]
fn a_sets_curve_is_drawn_where_it_is() {
    let m = read_solved(MODEL);
    let svg = sheet(&m, "scale 2\nsketch v(m.v) at (50mm, 120mm)").unwrap();
    let [(_, line)] = &curves(&svg)[..] else { panic!("{svg}") };
    // on the circle of 10 about (60, 0), twice its size, y down
    for (x, y) in places(line) {
        let (dx, dy) = (x / PX - (50.0 + 120.0), y / PX - 120.0);
        assert!((dx.hypot(dy) - 20.0).abs() < 1e-3, "({x}, {y})");
    }
    // and the view's box is round it
    let svg = sheet(&m, "sketch v(m.k) at topleft (10mm, 20mm) scale fit (80mm, 80mm)").unwrap();
    let pts = places(curves(&svg)[0].1);
    let (x0, x1) = pts.iter().fold((f64::MAX, f64::MIN), |a, p| (a.0.min(p.0), a.1.max(p.0)));
    assert!((x0 / PX - 10.0).abs() < 0.1 && (x1 / PX - 90.0).abs() < 0.1, "{x0} {x1}");
}

#[test]
fn a_set_is_styled_by_its_name_and_as_what_is_visible() {
    let m = read_solved(MODEL);
    let of = |rules: &str| {
        let svg = sheet(&m, &format!("sketch v(m) at (100mm, 100mm)\n{rules}")).unwrap();
        curves(&svg).into_iter().map(|(p, l)| (p, l.to_string())).collect::<BTreeMap<_, _>>()
    };
    let plain = of("");
    assert!(plain["u.ball"].contains("stroke=\"#000000\" stroke-width=\"1.8\"/>"));
    let inked = of("style .visible { color: #112233 }\nstyle m.k { color: #ff0000; dash: 4 3 }");
    assert!(inked["u.ball"].contains("#112233"));
    assert!(inked["boundary(k)"].contains("#ff0000") && inked["boundary(k)"].contains("\"4 3\""));
    // one hidden by its name, one by the scope it is in
    let left = of("style m.k { display: none }\nstyle m.u { display: none }");
    assert_eq!(left.keys().map(String::as_str).collect::<Vec<_>>(),
               ["v.ball", "{ p | p distance(5mm) o }"]);
}

#[test]
fn a_style_of_a_set_no_sheet_draws_is_refused_saying_why() {
    let m = read_solved(MODEL);
    let why = |rule: &str| {
        sheet(&m, &format!("sketch v(m) at (100mm, 100mm)\n{rule}")).unwrap_err().message
    };
    let surface = why("style m.S { color: #ff0000 }");
    assert!(surface.contains("`m.S` is drawn as a surface, which is on no sheet"), "{surface}");
    let bare = why("style m.bare { color: #ff0000 }");
    assert!(bare.contains("`m.bare` is a set no point is put on"), "{bare}");
    let wrong = why("style m.nothing { color: #ff0000 }");
    assert!(wrong.contains("style selects no geometry"), "{wrong}");
}
