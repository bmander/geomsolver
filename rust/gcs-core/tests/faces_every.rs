//! **A condition asked of every face of a set** (#993, [0.303]): `every b in S.faces: COND` among a set of
//! faces' conditions.  Asked of `faces_queried`'s block, drawn and given by a file: 40 × 30 × 20,
//! drilled through along z by a hole of radius 6, so two sides of 800, two of 600, two flats of
//! 1200 − 36π and the hole's wall of 240π.
use gcs_core::brep::props;

use crate::common::close;
use crate::common::linked::{solved, solving};
use crate::common::rounds::exported;
use crate::faces_measured::chosen;
use crate::faces_queried::{one, read, rounded_rims, DRAWN, GIVEN};

const SETS: &str = "flats := { a | a in part.faces; a perpendicular std.z }\n\
                    bores := { a | a in part.faces; radius(a) > 0mm }\n";

/// Which faces each condition leaves: the largest and the smallest, what a face meets, what is in
/// another set or on a point, joined and denied, one inside another, and over the faces of a path
/// and of another solid.
#[test]
fn a_face_is_chosen_against_every_other() {
    let ball = "ball := solid(std.sets.Ball(p, r: 5mm))\n";
    for body in [DRAWN, GIVEN] {
        for (cond, n) in [
            ("every b in part.faces: area(b) <= area(a)", 2),
            ("every b in part.faces: area(b) >= area(a)", 2),
            ("area(a) > 0mm^2; every b in flats.faces: area(b) > area(a)", 5),
            ("a parallel std.z; every b in part.faces: b in flats or area(b) <= area(a)", 2),
            ("area(a) > 0mm^2; not every b in part.faces: area(b) <= area(a)", 5),
            ("(every b in part.faces: area(b) <= area(a)) or p in a", 3),
            ("p in a and every b in flats.faces: b meets a", 1),
            // every face it meets lies along z; every one square to it
            ("area(a) > 0mm^2; every b in part.faces: b == a or not (b meets a) or b parallel std.z", 2),
            ("p in a; every b in part.faces: b == a or not (b meets a) or b perpendicular std.z", 1),
            ("every b in part.faces: b == a or not (t in b)", 1),
            ("area(a) > 0mm^2; every b in bores.faces: radius(b) == 6mm and b != a", 6),
            ("every b in part.faces: every c in part.faces: area(c) <= area(b) or area(a) <= area(b)", 2),
            ("every b in ball.faces: area(b) < area(a)", 7),
            ("area(a) > 0mm^2; every b in ball.faces: area(b) > area(a) or radius(b) == r", 7),
        ] {
            let more = format!("r := 5mm\n{SETS}{ball}");
            assert_eq!(chosen(body, &more, "part", cond), (n, vec![]), "{cond}");
        }
    }
    assert_eq!(chosen(DRAWN, "", "part", "every b in part.near.faces: area(b) <= area(a)"), (2, vec![]));
    // and a round made over what is chosen
    let more = format!("{SETS}deep := {{ a | a in bores.faces; every b in bores.faces: area(b) <= area(a) }}\n\
                        deep round(r: 1mm) part\n");
    for body in [DRAWN, GIVEN] {
        let (_, e, diags) = read(body, &more);
        assert!(diags.is_empty(), "{diags:?}");
        let v = props::volume(&exported(&solving(e), "part"));
        close(v, rounded_rims());
    }
}

/// Over no face a condition holds of any, and is read all the same; a set with nothing in it names
/// the face that broke the condition.
#[test]
fn over_no_face_and_in_none() {
    let none = "none := { a | a in part.faces; radius(a) == 1mm }\n";
    for body in [DRAWN, GIVEN] {
        let (n, said) = chosen(body, none, "part", "area(a) > 0mm^2; every b in none.faces: area(b) > area(a)");
        assert!(n == 7 && said.len() == 1 && said[0].contains("`none` holds none"), "{said:?}");
        let (_, said) = chosen(body, none, "part", "every b in none.faces: radius(b) > nought");
        assert!(said.iter().any(|s| s.starts_with("E101")), "{said:?}");
        let (n, said) = chosen(body, "", "part", "every b in part.faces: area(b) < area(a)");
        assert!(n == 0 && said.len() == 1 && said[0].starts_with("W116")
                && said[0].contains("of which `every b in part.faces: area(b) < area(a)` (`b` being"),
                "{said:?}");
    }
}

/// **Decided where the drawing solves**: the hole seeded at a third of its radius, whose wall is
/// the smallest face there and not where the drawing is.
#[test]
fn every_face_is_read_where_the_drawing_solves() {
    let seeded = DRAWN.replace("hint(r: 6)", "hint(r: 2)");
    let least = "every b in part.faces: area(b) >= area(a)";
    assert_eq!(chosen(&seeded, "", "part", least), (2, vec![]));
    assert_eq!(chosen(&seeded, "", "part", &format!("{least}; p in a")).0, 0);
}

/// **A set over a set is a pass, not a build each**: the smallest of a plate's 144 holes, each held
/// against every other.  A radius read off the body afresh at every asking made the pairs 150 times
/// the plate, so the limit is the plate's own time, its holes only listed.
#[test]
fn every_hole_against_every_other_costs_little_past_the_plate() {
    let plate = "unit mm\nuse std\nuse std.solids\nuse std.solids (cut)\nuse std.place (coords)\n\
        in std.top {\na := point\nb := point hint((1440, 0))\nc := point hint((1440, 10))\n\
        d := point hint((0, 10))\nfix((0, 0)) a\nfix((1440, 0)) b\nfix((1440, 10)) c\n\
        fix((0, 10)) d\nac := line(a, b)\nbc := line(b, c)\ncd := line(c, d)\nda := line(d, a)\n}\n\
        plate := solid(std.solids.Prism(face(ac, bc, cd, da), from: 0mm, to: 5mm))\n\
        repeat 144 as i {\no := point hint((5 + 10 * i, 5)) in std.top\n\
        o coords(du: 5 + 10 * i, dv: 5mm) std.top\n\
        k := circle(center: o) hint(r: 2) in std.top\nradius(2) k\n\
        hole := solid(std.solids.Through(face(k)))\nhole cut plate\n}\n\
        bores := { a | a in plate.faces; radius(a) > 0mm }\nrepeat f in bores { m := point }\n";
    let timed = |src: &str| {
        let clock = std::time::Instant::now();
        let e = solved(src);
        (e.sketch.points.len(), clock.elapsed().as_secs_f64())
    };
    let (points, listed) = timed(plate);
    let (more, held) = timed(&format!("{plate}least := {{ a | a in bores.faces; every b in bores.faces: \
        radius(a) <= radius(b) }}\nrepeat f in least {{ n := point }}\n"));
    assert_eq!(more - points, 144, "every hole is as small as every other");
    assert!(held < 3.0 * listed + 2.0, "{held:.2} s against {listed:.2} s with the holes listed");
}

/// **Said where it turns** (E080): a drawing moved off where its sets were decided, the hole
/// from 6 to 2, whose wall is then the smallest face, names the face that breaks the condition.
#[test]
fn an_every_that_turns_is_said_with_the_face_that_turned_it() {
    let (_, e, diags) = read(DRAWN, "least := { a | a in part.faces; every b in part.faces: \
        area(b) >= area(a) }\nleast round(r: 1mm) part.near\n");
    assert!(diags.is_empty(), "{diags:?}");
    let mut e = solving(e);
    let r = (0..e.sketch.params.len()).find(|&i| (e.sketch.params[i].value - 6.0).abs() < 1e-9).unwrap();
    e.sketch.params[r].value = 2.0;
    let said = gcs_core::program::solid_diagnostics(&e.sketch, &e.map, &e.program);
    assert!(said.iter().any(|d| d.code.as_str() == "E080" && [
        "`every b in part.faces: area(b) >= area(a)`, asked of `part.drill.hole`, \
         does not hold where the drawing is seeded, but does where it solves (`b` being `part.east`)",
        "2 faces more", "the set `least`", "left out of it",
    ].iter().all(|w| d.message.contains(w))), "{said:?}");
}

/// **A set of points asked how its point lies is said where it is written** (E040), used or not:
/// nothing used it, so nothing was said.  A face's own points in two faces, `std.rounds`' crease,
/// are asked no such thing.
#[test]
fn a_set_of_points_asked_how_a_face_lies() {
    for used in ["", "round(r: 1mm) low\n", "s := solid({ q | q in part; q in low })\n"] {
        for (cond, word) in [("a perpendicular std.z", "perpendicular"), ("std.z parallel a", "parallel")] {
            let (_, _, d) = read(DRAWN, &format!("{SETS}low := {{ a | a in flats; {cond} }}\n{used}"));
            let said: Vec<_> = d.iter().filter(|d| d.code.as_str() == "E040").collect();
            assert!(said.len() == 1 && [&format!("`{word}` asks how a face lies")[..],
                                        "`{ a | a in flats.faces; … }`"]
                    .iter().all(|w| said[0].message.contains(w)), "{cond} {used}: {d:?}");
        }
    }
    let (_, _, d) = read(DRAWN, &format!("{SETS}crease := {{ q | q in part.near; q in part.drill }}\n"));
    assert!(d.is_empty(), "{d:?}");
}

/// What an `every` is not, each refused once.
#[test]
fn what_every_is_not() {
    let set = |cond: &str| format!("r := 6mm\nl := line(p, t)\n\
        c := {{ a | a in part.faces; {cond} }}\nround(r: 1mm) c\n");
    for (cond, code, words) in [
        ("every q in part: p in q", "E103", "`part` alone is points: the faces are `part.faces`"),
        ("every b in part.drill: area(b) <= area(a)", "E103", "the faces are `part.drill.faces`"),
        ("every b in l: area(b) < area(a)", "E103", "`l` is no such set"),
        ("every b in nought.faces: b != a", "E101", "nought"),
        ("every b in a.side: b != a", "E103", "a path past the face `a`"),
        ("every a in part.faces: area(a) > 1mm^2", "E103", "`a` is already the name of a face"),
        ("every r in part.faces: r != a", "E103", "`r` is a number here"),
        ("every b in part.faces area(b) > 1mm^2", "E103", "expected `:`"),
        ("every b in part.faces: area(b)", "E103", "expected a comparison"),
        ("every b: area(b) > 1mm^2", "E103", "expected `in`"),
        ("every b in part.faces: length(l) > 1mm", "E107", "`length(l)`"),
        ("every b in part.faces: radius(b.side) > 1mm", "E103", "a path past the face `b`"),
        ("every b in c.faces: area(b) <= area(a)", "E003", "`c` is defined in terms of itself"),
    ] {
        one(&set(cond), code, &[words]);
    }
    one(&format!("{SETS}c := {{ a | a in flats.faces; every b in flats: area(b) <= area(a) }}\n\
                  round(r: 1mm) c\n"),
        "E103", &["`flats` alone is points: the faces are `flats.faces`"]);
    let (_, _, d) = read(DRAWN, "when every b in part.faces: area(b) > 1mm^2 { m := point }\n");
    assert!(d.len() == 1 && d[0].code.as_str() == "E100", "{d:?}");
    // a word only where it stands before a name: a number may still be called so
    assert_eq!(chosen(DRAWN, "every := 6mm\n", "part", "radius(a) == every"), (1, vec![]));
}
