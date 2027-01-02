//! **A cutter of members with flush faces** (#1979): a face a sweep's tool cuts in a body by a side two of
//! its members share is a face of both, by either's name and in every order they are written in — and a round
//! or a chamfer of it, which reads an edge the cut makes, is laid on the body the sweep has cut, or says why
//! it takes nothing (W120).  The body is a gear's blank with one tooth space, cut by a rack's tooth rolling
//! past it: on `main` the first member written had the names, or neither had, and a round by any was silent.
use gcs_core::brep::{props, topo::Brep};
use gcs_core::program::{solid_diagnostics, Elaborated};

use crate::common::{close, linked::build, rounds, text::solved};
use std::collections::{BTreeMap, BTreeSet};

/// A disc of radius 9.8 from 0 to 5 up, one tooth space cut in it by `both`, the cutter of `members`; then
/// `more`.  The prisms of one trapezoid: `long` from −20 to 20, `deep` from −25 to 15, `whole` from −30 to
/// 30, `low` from −20 to 2, `high` from 1 to 15 and `plug` from 10 to 30.
fn cut(members: &str, more: &str) -> (Elaborated, Vec<String>) {
    let prisms: String = [("long", -20, 20), ("deep", -25, 15), ("whole", -30, 30), ("low", -20, 2), ("high", 1, 15), ("plug", 10, 30)]
        .iter().filter(|(n, ..)| members.contains(n))
        .map(|(n, a, b)| format!("construction {n} := solid(std.solids.Prism(face(tip, right, back, left), from: {a}mm, to: {b}mm))\n"))
        .collect();
    let e = solved(&format!("unit mm\nuse std\nuse std.solids\nuse std.solids (cut)\nuse std.rounds (round, chamfer)\n\
        use std.place (right_of, above)\nuse std.motion (spins, slides)\nin std.top {{\n  o := point\n  o coincident std.top.origin\n  \
        s0 := point\n  s1 := point\n  s0 right_of(d: 9mm) o\n  s1 above(d: 10mm) s0\n  construction pitch := line(s0, s1)\n  \
        t0 := point\n  t1 := point\n  t2 := point\n  t3 := point\n  fix((8, -0.42)) t0\n  fix((8, 0.42)) t1\n  \
        fix((11, 1.51)) t2\n  fix((11, -1.51)) t3\n  tip := line(t0, t1)\n  right := line(t1, t2)\n  back := line(t2, t3)\n  \
        left := line(t3, t0)\n  rim := circle(center: o) hint(r: 9.8)\n  radius(9.8mm) rim\n}}\n\
        construction rod := solid(std.solids.Prism(face(rim), from: 0mm, to: 5mm))\n{prisms}\
        construction both := solid({{ p | {members} }})\n\
        turn := frame\nturn spins(1) o\nfeed := frame\nfeed slides(2 * pi * 9mm) pitch\n\
        construction space := solid({{ p | some t: p in both at(under: feed, seen_from: turn) t }})\n\
        body := solid({{ q | q in rod }})\nspace cut body\n{more}\n"));
    let said = e.diags.iter().cloned().chain(solid_diagnostics(&e.sketch, &e.map, &e.program))
        .map(|d| format!("{} {}", d.code.as_str(), d.message)).collect();
    (e, said)
}

/// `cut`, nothing said of it: its B-rep, its STEP and STL written and read back.
fn built(members: &str, more: &str) -> Brep {
    let (e, said) = cut(members, more);
    assert!(said.is_empty(), "{members}; {more}: {said:?}");
    rounds::exported(&e, "body")
}

/// The area of the faces of `b` by each name they answer to, as the operand names it from `body`.
fn areas(b: &Brep) -> BTreeMap<String, f64> {
    let mut by = BTreeMap::new();
    for f in b.faces() {
        for n in std::iter::once(&f.name).chain(f.name.others()) {
            *by.entry(n.joined()).or_insert(0.0) += props::area(b, f);
        }
    }
    by
}

/// The space's area by each of its names, which are `members`' sides and tip and no others'.
fn spaces(b: &Brep, members: &[&str]) -> BTreeMap<String, f64> {
    let by: BTreeMap<String, f64> = areas(b).into_iter().filter(|(n, _)| n.starts_with("space.")).collect();
    let want: BTreeSet<String> = members.iter()
        .flat_map(|m| ["left", "right", "tip"].map(|s| format!("space.{m}.{s}"))).collect();
    assert_eq!(by.keys().cloned().collect::<BTreeSet<_>>(), want);
    by
}

/// **Two members and three, kept in common and joined, in every order**: each names the whole of what the
/// side it shares cuts, as one alone does.
#[test]
fn a_face_two_members_cut_is_named_by_both() {
    let alone = built("p in long", "");
    let (own, volume) = (spaces(&alone, &["long"]), props::volume(&alone));
    for (of, names) in [("p in long; p in deep", &["long", "deep"][..]), ("p in deep; p in long", &["long", "deep"]),
                        ("p in long or p in deep", &["long", "deep"]), ("p in deep or p in long", &["long", "deep"]),
                        ("p in whole; p in deep; p in long", &["long", "deep", "whole"]),
                        ("p in deep or p in whole or p in long", &["long", "deep", "whole"]),
                        // one already cut, past where it cuts the blank
                        ("p in deep; p in long; p not in plug", &["long", "deep"])] {
        let b = built(of, "");
        close(props::volume(&b), volume);
        for (n, a) in spaces(&b, names) {
            let side = n.rsplit('.').next().unwrap();
            close(a, own[&format!("space.long.{side}")]);
        }
    }
}

/// **Members flush over a part of a face**: `low` cuts from 0 to 2 up the blank and `high` from 1 to 5, each
/// naming that much of a side, and the part between both.
#[test]
fn a_face_cut_in_part_by_each_is_named_by_what_cuts_it() {
    let alone = built("p in long", "");
    let (own, volume) = (spaces(&alone, &["long"]), props::volume(&alone));
    for (of, names) in [("p in low or p in high", [("low", 2.0), ("high", 4.0)]), ("p in high or p in low", [("low", 2.0), ("high", 4.0)]),
                        ("p in low or p in long", [("low", 2.0), ("long", 5.0)])] {
        let b = built(of, "");
        close(props::volume(&b), volume);
        let by = spaces(&b, &names.map(|n| n.0));
        for (m, up) in names { for side in ["left", "right", "tip"] {
            close(by[&format!("space.{m}.{side}")], own[&format!("space.long.{side}")] * up / 5.0);
        } }
    }
}

/// **A round and a chamfer are the same by either name and in either order**, and take something: the body
/// less them, built exactly, its rims along the space's floor gone from both names' faces alike.
#[test]
fn a_chamfer_by_either_name_is_the_same_in_either_order() {
    let plain = built("p in long", "");
    let want = built("p in long", "body.space.long.tip chamfer(d: 0.1mm) body.rod.far");
    // the run is 1.9 along the floor and its fans, the section `d²/2`
    let taken = props::volume(&plain) - props::volume(&want);
    assert!(taken > 0.0, "{taken}");
    for (of, by) in [("p in long; p in deep", "deep"), ("p in deep; p in long", "long"), ("p in deep or p in long", "deep")] {
        let b = built(of, &format!("body.space.{by}.tip chamfer(d: 0.1mm) body.rod.far"));
        close(props::volume(&b), props::volume(&want));
        let (by, own) = (spaces(&b, &["long", "deep"]), spaces(&want, &["long"]));
        for side in ["left", "right", "tip"] { for m in ["long", "deep"] {
            close(by[&format!("space.{m}.{side}")], own[&format!("space.long.{side}")]);
        } }
    }
}

/// **So is a round**: a ball of 0.1 along the space's floor, which the flanks beside it bend no tighter than.
#[test]
fn a_round_by_either_name_is_the_same_in_either_order() {
    let want = built("p in long", "body.space.long.tip round(r: 0.1mm) body.rod.far");
    for (of, by) in [("p in long; p in deep", "deep"), ("p in deep; p in long", "long")] {
        let b = built(of, &format!("body.space.{by}.tip round(r: 0.1mm) body.rod.far"));
        close(props::volume(&b), props::volume(&want));
        assert_eq!(b.faces().len(), want.faces().len());
    }
}

/// **A set and a distance reach the face by either name.**
#[test]
fn a_set_and_a_distance_take_either_name() {
    let of = |members: &str, set: &str| props::volume(&built(members,
        &format!("picked := {{ a | {set} }}\nbody.rod.far chamfer(d: 0.1mm) picked")));
    let want = of("p in long", "a in body.faces; a == body.space.long.tip");
    for set in ["a in body.faces; a == body.space.long.tip", "a in body.faces; a == body.space.deep.tip"] {
        close(of("p in deep; p in long", set), want);
    }
    // (a region over a cut's face is its field's, read off a mesh of it)
    let near = |members: &str, m: &str| {
        let (e, said) = cut(members, &format!("skin := solid({{ p | p in rod; p distance(<= 0.3mm) body.space.{m}.tip }})"));
        assert!(said.is_empty(), "{members}: {said:?}");
        let lines = gcs_core::report::positions_where(&e.sketch, &e.map, &|n: &str| n.starts_with("skin"));
        lines.iter().find(|(n, _)| n == "skin.volume").map(|(_, v)| *v)
            .unwrap_or_else(|| panic!("{members}; {m}: {lines:?}"))
    };
    let want = near("p in long", "long");
    for (members, m) in [("p in long; p in deep", "long"), ("p in long; p in deep", "deep"),
                         ("p in deep; p in long", "long"), ("p in deep; p in long", "deep")] {
        let got = near(members, m);
        assert!((got - want).abs() < 3e-3 * want, "{members}; {m}: {got} against {want}");
    }
}

/// **A round that takes nothing says so, whatever the reason** (W120), over a swept cut as over any body's
/// faces: two faces that meet nowhere, one the body has none of, and ones a cut makes without names.
#[test]
fn a_round_that_takes_nothing_of_a_cut_says_why() {
    for of in ["p in long; p in deep", "p in deep; p in long"] {
        for (word, why) in [("body.space.deep.left round(r: 0.3mm) body.space.long.right", "they meet nowhere"),
                            ("body.space.long.back chamfer(d: 0.3mm) body.rod.far", "none of `body.space.long.back`'s faces is left"),
                            ("body.space.deep.back round(r: 0.3mm) body.rod.far", "none of `body.space.deep.back`'s faces is left")] {
            let (_, said) = cut(of, word);
            assert!(said.len() == 1 && said[0].starts_with("W120") && said[0].contains(why), "{of}; {word}: {said:?}");
        }
    }
}

/// **A turned cutter's faces too**: the bevel pinion's space is cut by its crown's tooth, cones and planes
/// with its tip's edges rounded, and that tooth kept in common with itself names each face by both.
#[test]
fn a_turned_cutters_faces_are_named_by_both_members() {
    let text = fixtures::gear::one_space(&fixtures::gear::at([24, 48], 2., 0., 0., 35.));
    let crown = "  construction crown := solid(region)\n";
    assert!(text.contains(crown), "the pinion's crown is its tooth's region");
    let text = text.replace(crown, "  construction one := solid(region)\n  construction two := solid(region)\n  \
        construction crown := solid({ p | p in one; p in two })\n");
    let e = fixtures::gear::read(&text);
    let b = rounds::exported(&e, "pair.pinion.body");
    let (mut one, mut two) = (BTreeMap::new(), BTreeMap::new());
    for (n, a) in areas(&b) {
        if let Some((_, f)) = n.split_once(".one.") { one.insert(f.to_string(), a); }
        if let Some((_, f)) = n.split_once(".two.") { two.insert(f.to_string(), a); }
    }
    assert!(one.len() >= 3, "{:?}", areas(&b));
    assert_eq!(one, two);
}

/// A block milled along a line by a cutter slid on it, its cut one surface under no names; then `more`.
fn milled(more: &str) -> String {
    format!("unit mm\nuse std\nuse std.solids\nuse std.solids (cut)\nuse std.rounds (round)\nuse std.motion (slides)\n\
        in std.top {{\n  a := point\n  b := point\n  c := point\n  d := point\n  fix((-20, -10)) a\n  fix((20, -10)) b\n  \
        fix((20, 10)) c\n  fix((-20, 10)) d\n  s := line(a, b)\n  e := line(b, c)\n  n := line(c, d)\n  w := line(d, a)\n}}\n\
        in std.front {{\n  m0 := point\n  m1 := point\n  m2 := point\n  m3 := point\n  fix((0, 4)) m0\n  fix((3, 4)) m1\n  \
        fix((4, 20)) m2\n  fix((0, 20)) m3\n  tip := line(m0, m1)\n  wall := line(m1, m2)\n  back := line(m2, m3)\n  \
        axle := line(m3, m0)\n}}\n\
        construction block := solid(std.solids.Prism(face(s, e, n, w), from: 0mm, to: 8mm))\n\
        construction mill := solid(std.solids.Revolution(face(tip, wall, back, axle), about: axle))\n\
        along := frame\nalong slides(6mm) s\n\
        construction space := solid({{ p | some t in (0deg, 360deg): p in mill at(under: along) t }})\n\
        body := solid({{ q | q in block }})\nspace cut body\n\
        {more}\n")
}

/// **A cut whose faces go by no name** (a cutter slid along a line, its cut one surface): a round over one
/// of them is not made, and that is said.
#[test]
fn a_round_of_a_cut_without_names_says_it_is_not_made() {
    let e = solved(&milled("body.space.wall round(r: 0.3mm) body.block.far"));
    let said: Vec<String> = solid_diagnostics(&e.sketch, &e.map, &e.program).into_iter()
        .map(|d| format!("{} {}", d.code.as_str(), d.message)).collect();
    assert!(said.len() == 1 && said[0].starts_with("W120") && said[0].contains("carry no name of their own"), "{said:?}");
}

/// **Nor is a condition on one answered as if it were read** (#1974), in a set or a claim: each is refused
/// once, and says why.
#[test]
fn a_condition_on_a_cut_without_names_says_so() {
    let set = |cond: &str| format!("picked := {{ a | a in body.faces; a == body.space.wall; {cond} }}\nbody.block.far round(r: 0.1mm) picked");
    let claim = |cond: &str| format!("walls := {{ g | g in body.faces; g == body.space.wall }}\nclaim every g in walls.faces: {cond}");
    for more in [set("area(a) >= 1mm^2"), set("a meets body.block.far"), set("a perpendicular std.z"),
                 claim("area(g) >= 1mm^2"), claim("g meets body.block.far")] {
        let e = build(&milled(&more));
        let said: Vec<_> = e.diags.iter().map(|d| (d.code.as_str(), &d.message)).collect();
        assert!(said.len() == 1 && said[0].0 == "E103" && said[0].1.contains("carry no name of their own"), "{more}: {said:?}");
    }
}
