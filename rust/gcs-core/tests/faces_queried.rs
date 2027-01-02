//! **Sets of faces** (#993, [0.316]): `top := { a | a in part.faces; a perpendicular std.z }`, the
//! faces of a solid of which every condition holds, read wherever a path naming faces is.  The same
//! body stands under each test twice over, drawn and given by a file: a 40 × 30 × 20 block drilled
//! through along z by a hole of radius 6 about (20, 15), whose faces have names in the one and none
//! in the other, and what is chosen by what is true of it comes out the same.
use std::f64::consts::PI;

use gcs_core::brep::props;
use gcs_core::program::{elaborate, solid_diagnostics, Diag, Elaborated};
use gcs_core::solid::MaterialField;

use crate::common::close;
use crate::common::linked::{linked_with, solving};
use crate::common::rounds::{exported, kinds};

const DRILLED: &str = include_str!("../../cad-kernel/tests/step_file/drilled_ap214.step");

pub(crate) const USES: &str = "unit mm\nuse std\nuse std.place (horizontal, vertical)\nuse std.solids\nuse std.sets\n\
    use std.solids (cut)\n\
    use std.rounds (round)\n";
pub(crate) const GIVEN: &str = "use bracket\npart := solid(bracket)\n";
pub(crate) const DRAWN: &str = "in std.top {\n  sw := point\n  se := point hint((40, 0))\n\
      ne := point hint((40, 30))\n  nw := point hint((0, 30))\n\
      horizontal (south := line(sw, se)) -> vertical (east := line(se, ne)) ->\n\
      horizontal (north := line(ne, nw)) -> vertical (west := line(nw, sw)) -> close\n\
      fix((0, 0)) sw\n  sw distance(40) se\n  se distance(30) ne\n\
      o := point hint((20, 15))\n  fix((20, 15)) o\n\
      hole := circle(center: o) hint(r: 6)\n  radius(6) hole\n}\n\
    part := solid(std.solids.Prism(face(south, east, north, west), from: 0mm, to: 20mm))\n\
    drill := solid(std.solids.Through(face(hole)))\ndrill cut part\n";
/// A point of the hole's wall, and one of the top.
const AT: &str = "p := point\nfix((26mm, 15mm, 10mm)) p\nt := point\nfix((1mm, 1mm, 20mm)) t\n";

pub(crate) fn read(body: &str, more: &str) -> (gcs_core::syntax::Program, Elaborated, Vec<Diag>) {
    let (prog, mut diags) = linked_with(&format!("{USES}{body}{AT}{more}"),
                                        &|name| (name == "bracket").then(|| DRILLED.to_string()));
    let e = elaborate(&prog);
    diags.extend(e.diags.iter().cloned());
    (prog, e, diags)
}

/// Solid `name` of each body with `more` after it, nothing said.
fn both(more: &str, name: &str) -> [gcs_core::brep::topo::Brep; 2] {
    [DRAWN, GIVEN].map(|body| {
        let (_, e, diags) = read(body, more);
        let e = solving(e);
        let solved = solid_diagnostics(&e.sketch, &e.map, &e.program);
        assert!(diags.is_empty() && solved.is_empty(), "{more}: {diags:?} {solved:?}");
        exported(&e, name)
    })
}

/// What is said of `more` over each body, its codes and words.
fn said(more: &str) -> [Vec<(String, String)>; 2] {
    [DRAWN, GIVEN].map(|body| {
        let (_, mut e, mut diags) = read(body, more);
        if e.ok() {
            e = solving(e);
            diags.extend(solid_diagnostics(&e.sketch, &e.map, &e.program));
        }
        diags.into_iter().map(|d| (d.code.as_str().to_string(), d.message)).collect()
    })
}

/// One thing said of `more`, over both bodies: `code`, with `words` in it.
pub(crate) fn one(more: &str, code: &str, words: &[&str]) {
    for d in said(more) {
        assert!(d.len() == 1 && d[0].0 == code && words.iter().all(|w| d[0].1.contains(w)),
                "{more}: expected one {code} saying {words:?}: {d:?}");
    }
}

pub(crate) fn whole() -> f64 { (40.0 * 30.0 - PI * 36.0) * 20.0 }

/// What rounding a rim of the hole to 1 takes: a unit square's corner past its quarter disc,
/// carried round at its centroid.
fn rim() -> f64 {
    let (area, moment) = (1.0 - PI / 4.0, 0.5 - (PI / 4.0 - 1.0 / 3.0));
    2.0 * PI * (6.0 * area + moment)
}

/// The block's volume with both of the hole's rims rounded to 1.
pub(crate) fn rounded_rims() -> f64 { whole() - 2.0 * rim() }

/// The set of every face, and `part.faces` itself, are the solid's faces: rounded all over.
#[test]
fn every_face_of_a_solid() {
    let all = both("round(r: 1mm) part\n", "part").map(|b| props::volume(&b));
    for more in ["round(r: 1mm) part.faces\n", "all := { a | a in part.faces }\nround(r: 1mm) all\n",
                 "round(r: 1mm) { a | a in part.faces }\n"] {
        for (b, v) in both(more, "part").iter().zip(all) {
            assert_eq!(kinds(b)["sphere"], 8, "{more}");
            close(props::volume(b), v);
        }
    }
}

/// **A round's operand**, on either side of the word, in place, over a set and by a block: the
/// hole's wall chosen by a point of it, its two rims rounded and nothing else.
#[test]
fn a_set_is_a_rounds_operand() {
    let wall = "wall := { a | a in part.faces; p in a }\n";
    for more in [
        format!("{wall}wall round(r: 1mm) part\n"),
        format!("{wall}part round(r: 1mm) wall\n"),
        "part round(r: 1mm) { a | a in part.faces; p in a }\n".to_string(),
        format!("{wall}repeat f in wall {{ f round(r: 1mm) part }}\n"),
        format!("{wall}repeat f in wall.faces {{ f round(r: 1mm) part.faces }}\n"),
        format!("{wall}flat := {{ a | a in part.faces; a not in wall; a perpendicular std.z }}\n\
                 wall round(r: 1mm) flat\n"),
        format!("{wall}rest := {{ a | a in part.faces; a not in wall }}\n\
                 rest round(r: 1mm) {{ a | a in part.faces; a in wall or p in a }}\n"),
    ] {
        for b in both(&more, "part") {
            let k = kinds(&b);
            assert_eq!((k["torus"], k["cylinder"], k["plane"]), (2, 1, 6), "{more}: {k:?}");
            close(props::volume(&b), whole() - 2.0 * rim());
        }
    }
}

/// **A set's body, and `.side`**: a set of one face is that face — the hole filled by what is off
/// its wall's side and within the flats' — and of faces on several surfaces, their sides one by one
/// in a block, where `.side` of the set is refused by name.
#[test]
fn a_set_in_a_solids_set() {
    let sets = "wall := { a | a in part.faces; p in a }\n\
        top := { a | a in part.faces; t in a }\n\
        flat := { a | a in part.faces; a perpendicular std.z }\n\
        bottom := { a | a in flat.faces; a not in top }\n";
    for sides in ["q in top.side; q in bottom.side", "repeat f in flat { q in f.side }"] {
        let more = format!("{sets}plug := solid({{ q | q not in wall.side; {sides} }})\n");
        for b in both(&more, "plug") {
            close(props::volume(&b), PI * 36.0 * 20.0);
        }
    }
    one(&format!("{sets}bad := solid({{ q | q not in wall.side; q in flat.side }})\n"),
        "E040", &["`flat` has no one side", "more than one surface"]);
    one(&format!("{sets}bad := solid({{ q | q in part; q in boundary(flat.side) }})\n"),
        "E040", &["`flat` has no one side"]);
    one(&format!("{sets}bad := solid({{ q | q in part; q distance(<= 1mm, side: inside) flat }})\n"),
        "E040", &["`flat` has no one side"]);
}

/// **A distance from a set, and a point in it**: to the nearest of its faces, whichever surface
/// it is on.
#[test]
fn a_distance_from_a_set_is_to_the_nearest_face() {
    let flat = "flat := { a | a in part.faces; a perpendicular std.z }\n";
    for body in [DRAWN, GIVEN] {
        let (_, e, diags) = read(body, &format!("{flat}near := solid({{ q | q distance(<= 2mm) flat }})\n"));
        assert!(diags.is_empty(), "{diags:?}");
        let e = solving(e);
        let i = e.sketch.solids.iter().position(|s| s.name == "near").unwrap();
        let field = MaterialField::read(&e.sketch, i, 1e-10).unwrap();
        for (at, inside) in [([5.0, 5.0, 21.0], true), ([5.0, 5.0, -1.0], true),
                             ([5.0, 5.0, 10.0], false), ([20.0, 15.0, 20.0], false),
                             ([5.0, 5.0, 23.0], false)] {
            let d = field.side(at);
            assert_eq!(d < 0.0, inside, "{at:?}: {d}");
        }
    }
}

/// **A set of faces another made**: a component's own, read from outside; the faces of a round by
/// the name its statement was given; and a component given a set where it asks for faces.
#[test]
fn sets_across_components_and_rounds() {
    let flat = "flat := { a | a in B.faces; a perpendicular std.z }";
    let rims = both("flat := { a | a in part.faces; a perpendicular std.z }\n\
        flat round(r: 1mm) part\n", "part").map(|b| props::volume(&b));
    for more in [
        format!("component Eased(r: Length, B: solid) {{\n  {flat}\n  flat round(r: r) B\n}}\n\
                 one := Eased(r: 1mm, B: part)\n"),
        "component Eased(r: Length, X: face, B: solid) {\n  X round(r: r) B\n}\n\
         top := { a | a in part.faces; a perpendicular std.z }\nEased(r: 1mm, X: top, B: part)\n"
            .to_string(),
        format!("component Flat(B: solid) gives (flat: face) {{\n  {flat}\n}}\nof := Flat(B: part)\n\
                 of.flat round(r: 1mm) part\n"),
    ] {
        for (b, v) in both(&more, "part").iter().zip(rims) {
            close(props::volume(b), v);
        }
    }
    // as many faces as the path past the solid names
    let rolls = |over: &str, body: &str| {
        let (_, e, diags) = read(body, &format!("wall := {{ a | a in part.faces; p in a }}\n\
            rim := wall round(r: 1mm) part\nrolls := {{ a | a in part.rim.faces }}\n\
            repeat a in {over} {{ m := point\n fix((0mm, 0mm, 0mm)) m }}\n"));
        assert!(diags.is_empty(), "{diags:?}");
        (0..e.sketch.points.len()).filter_map(|i| e.map.name_of(gcs_core::model::EntRef::point(i)))
            .filter(|n| n.as_str() == "m" || n.ends_with(".m")).count()
    };
    for body in [DRAWN, GIVEN] {
        let made = rolls("part.rim", body);
        assert!(made > 0);
        assert_eq!(rolls("rolls", body), made);
        assert_eq!(rolls("part.rim.faces", body), made);
    }
}

/// **A scenario holds and loads a set**, as it does a path.
#[test]
fn a_scenario_holds_a_set() {
    let (_, e, diags) = read(DRAWN, "steel := material(E: 210GPa, nu: 0.3)\n\
        body := solid(part) of steel\nends := { a | a in body.faces; a perpendicular std.x }\n\
        scenario pull {\n  fixed ends\n}\n");
    assert!(diags.is_empty(), "{diags:?}");
    let sc = &e.scenarios[0].scenario;
    let text = format!("{sc:?}");
    assert!(text.contains("Set { name: \"ends\"") && text.contains("east") && text.contains("west"),
            "{text}");
}

/// **An empty set is said once, at the set**, with the face nearest being in it and what that face
/// is not; where it asked a point, how far off the point is (W122); and what is made over it says
/// no more.
#[test]
fn an_empty_set_is_said_once_with_the_nearest_miss() {
    one("none := { a | a in part.faces; a perpendicular std.z; a parallel std.z; not a == a }\n\
         none round(r: 1mm) part\n", "W116",
        &["`none` holds none of the faces of `part`", "the nearest to it is", "do not hold"]);
    one("none := { a | a in part.faces; a perpendicular std.z; a parallel std.z }\n\
         repeat f in none { f round(r: 1mm) part }\n", "W116", &["does not hold"]);
    one("off := point\nfix((20mm, 15mm, 10mm)) off\nnone := { a | a in part.faces; off in a }\n\
         none round(r: 1mm) part\n", "W122", &["6mm away"]);
    for d in said("none := { a | a in part.faces; a perpendicular std.z; a parallel std.z }\n\
                   bad := solid({ q | q in part; q in none.side })\n") {
        assert!(d.iter().any(|(c, m)| c == "E080" && m.contains("`none` holds no face")), "{d:?}");
    }
}

/// **A cycle is refused by name**: sets of one another, whether by `.faces` or in a condition, and
/// a set of the faces of a solid made over it — which, as a path did, overflowed the stack.
#[test]
fn a_cycle_is_refused_by_name() {
    for more in ["one := { a | a in two.faces }\ntwo := { a | a in one.faces }\n",
                 "one := { a | a in part.faces; a in two }\ntwo := { a | a in part.faces; a not in one }\n"] {
        for d in said(more) {
            assert!(d.len() == 2 && d.iter().all(|(c, m)| c == "E003" && m.contains("in terms of itself")),
                    "{more}: {d:?}");
        }
    }
    let over = |of: &str| format!("top := {{ a | a in thin.faces; a perpendicular std.z }}\n\
        thin := solid({{ q | q in part; q distance(>= 1mm) {of} }})\n");
    for of in ["top", "thin.faces", "thin.near", "thin"] {
        for d in said(&over(of)) {
            assert!(d.iter().any(|(c, m)| c == "E041" && m.contains("`thin` is made over faces it makes")),
                    "{of}: {d:?}");
        }
    }
    let two = "wide := solid({ q | q in part; q distance(>= 1mm) thin.faces })\n\
        thin := solid({ q | q in part; q distance(>= 1mm) wide.faces })\n";
    for d in said(two) {
        assert!(!d.is_empty() && d.iter().all(|(c, m)| c == "E003" && m.contains("is made with it")),
                "{d:?}");
    }
}

/// What is no set of faces, and a condition that cannot be decided: refused where it is written,
/// once, and nothing said of what reads it.
#[test]
fn what_a_set_of_faces_is_not() {
    one("none := { a | a in p.faces }\nround(r: 1mm) none\n", "E103", &["`p.faces` is no solid's faces"]);
    one("none := { a | a in nought.faces }\nround(r: 1mm) none\n", "E101", &["`nought`"]);
    one("none := { a | a in part.faces; a parallel nought }\nmore := { a | a in none.faces }\n\
         other := { a | a in part.faces; a not in none }\nmore round(r: 1mm) other\n",
        "E101", &["`nought` is not a number"]);
    one("wall := { a | a in part.faces; p in a }\nq := point hint((1mm, 1mm, 1mm))\nq in wall.near\n",
        "E101", &["`wall` is a set of faces, and has no `near`"]);
    // no `when` asks of one, before it is made or after
    one("when part.near in rest { }\nrest := { a | a in part.faces; a perpendicular std.z }\n",
        "E100", &["`chosen := { a | a in X.faces; part.near in rest }`"]);
}

/// **Decided where the drawing solves**: the flats of a block held square to an axis seeded leaning
/// well off `std.z`, on which none of them lies, and settled along it.
#[test]
fn a_set_is_decided_where_the_drawing_solves() {
    let up = |seed: &str| format!("ax := axis hint(dir: ({seed}))\nax parallel std.z\n\
        flat := {{ a | a in part.faces; a perpendicular ax }}\nflat round(r: 1mm) part\n");
    let [upright, leaning] = ["0, 0, 1", "0.3, 0, 1"].map(|s| both(&up(s), "part").map(|b| props::volume(&b)));
    for (u, l) in upright.into_iter().zip(leaning) {
        assert!(u < whole() - 1.0, "the flats' edges are rounded: {u}");
        close(l, u);
    }
}

/// A set is printed as it is written, in place too, and read back.
#[test]
fn a_set_prints_back() {
    let lines = ["wall := { a | a in part.faces; p in a or not a parallel std.z }",
                 "round(r: 1mm) { a | a in part.faces; a not in wall }",
                 "every_one := { a | a in part.faces }"];
    let (mut prog, _) = gcs_core::syntax::parse(&format!("{USES}{GIVEN}{AT}{}\n", lines.join("\n")));
    let printed = gcs_core::syntax::render_flat(&mut prog).unwrap().to_string();
    for l in lines {
        assert!(printed.contains(l), "{l}: {printed}");
    }
    let (_, errs) = gcs_core::syntax::parse(&printed);
    assert!(errs.is_empty(), "{errs:?}");
}

/// **A round in a block over faces makes its edges and says so of none** (#962's W120): each copy's
/// own face is one of the block's, and the edges are the block's faces' with the round's other
/// operand — said, before, of a path naming two faces to meet nothing where the wall it named first
/// had both its rims rounded.
#[test]
fn a_round_in_a_block_over_faces_is_not_said_to_make_nothing() {
    for more in ["repeat f in part.drill { f round(r: 1mm) part }\n",
                 "sides := { a | a in part.faces; a perpendicular std.x }\n\
                  repeat f in sides { f round(r: 1mm) part }\n"] {
        let (_, e, diags) = read(DRAWN, more);
        let e = solving(e);
        let solved = solid_diagnostics(&e.sketch, &e.map, &e.program);
        assert!(diags.is_empty() && solved.is_empty(), "{diags:?} {solved:?}");
        assert!(props::volume(&exported(&e, "part")) < whole() - 1.0);
    }
    // and one over faces that meet in no edge still is
    one("sides := { a | a in part.faces; a perpendicular std.x }\n\
         repeat f in sides { f round(r: 1mm) sides }\n", "W120", &["`sides`", "meet nowhere"]);
}

/// **A set in a block is one for each copy**, and empty in some of them is an answer: one the
/// document writes that no copy puts a face in is said once, as any empty set is, and a word's own
/// (the third faces `std.rounds` looks for at a corner) never.
#[test]
fn a_set_in_a_block_is_said_empty_where_every_copy_leaves_it_so() {
    let over = |cond: &str| format!("repeat a in part {{\n  s := {{ b | b in part.faces; {cond} }}\n  \
        repeat b in s {{\n    m := point\n    fix((0mm, 0mm, 0mm)) m\n  }}\n}}\n");
    let (_, _, d) = read(DRAWN, &over("a perpendicular std.z; b == a"));
    assert!(d.is_empty(), "{d:?}");
    one(&over("b != a; b == a"), "W116", &["`s` holds none of the faces of `part`"]);
    let (_, _, d) = read(DRAWN, "part.near round(r: 1mm) part.south\n");
    assert!(d.is_empty(), "{d:?}");
}
