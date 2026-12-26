//! **A claim over a set of faces** (#993, [0.320]), `claim every b in S.faces: COND`, asked of
//! `faces_queried`'s block, drawn and given by a file: 40 × 30 × 20, drilled through along z by a
//! hole of radius 6.
use gcs_core::program::{judge_faces, Code, FacesJudged};
use gcs_core::report::{face_claim_text, face_claims_json};

use crate::common::linked::solving;
use crate::faces_queried::{one, read, DRAWN, GIVEN};

const SETS: &str = "bores := { a | a in part.faces; radius(a) > 0mm }\n\
                    flats := { a | a in part.faces; a perpendicular std.z }\n";

/// Each claim of `body` with `more`, judged where it solves, as it is said.
fn judged(body: &str, more: &str) -> Vec<(FacesJudged, String)> {
    let (_, e, d) = read(body, &format!("{SETS}{more}"));
    assert!(d.is_empty(), "{more}: {d:?}");
    let e = solving(e);
    e.face_claims.iter().map(|c| judge_faces(&e.sketch, &e.map, c)).map(|j| {
        let said = face_claim_text(e.sketch.units, &j);
        (j, said)
    }).collect()
}

/// Held and refuted, of a set and of a solid's faces, the face that breaks it named with what it
/// measures.
#[test]
fn a_claim_is_judged_of_every_face_of_a_set() {
    for body in [DRAWN, GIVEN] {
        for (cond, holds, said) in [
            ("every b in bores.faces: radius(b) >= 6mm", true, "holds of one face"),
            ("every b in bores.faces: radius(b) >= 6.5mm", false, "of one face: radius(b) = 6 mm"),
            ("every b in flats.faces: area(b) > 1000mm^2 and b perpendicular std.z", true,
             "holds of 2 faces"),
            // a plane has no radius, so the comparison does not hold of it
            ("every b in part.faces: radius(b) >= 3mm", false,
             "(and 5 faces more), of 7 faces: it has no radius(b)"),
            ("every b in part.faces: radius(b) >= 3mm or not (b in bores)", true, "holds of 7 faces"),
            ("every b in part.faces: b in flats or every c in flats.faces: area(b) < area(c)", true,
             "holds of 7 faces"),
        ] {
            let all = judged(body, &format!("claim {cond}\n"));
            let [(j, text)] = &all[..] else { panic!("{cond}: {} claims", all.len()) };
            assert_eq!(j.holds, Ok(holds), "{text}");
            assert!(text.starts_with(&format!("claim {cond} — ")) && text.ends_with(said), "{text}");
        }
    }
    let said = &judged(DRAWN, "claim every b in bores.faces: radius(b) >= 6.5mm\n")[0].1;
    assert!(said.contains("refuted by `part.drill.hole`"), "{said}");
}

/// Written before the sets and the solid it is of; of no face; where the drawing solves, and not
/// where it is seeded; and as JSON.
#[test]
fn a_claim_is_judged_where_the_drawing_solves() {
    let j = judged(DRAWN, "claim every b in late.faces: b == part.near\n\
        late := { a | a in flats.faces; a == part.near }\n");
    assert_eq!((&j[0].0.holds, j[0].0.of), (&Ok(true), 1));
    // the empty set is warned of where it is written, and the claim holds of it, said
    let (_, e, _) = read(DRAWN, &format!("{SETS}none := {{ a | a in flats.faces; radius(a) > 0mm }}\n\
        claim every b in none.faces: area(b) > 1mm^2\n"));
    let e = solving(e);
    let j = judge_faces(&e.sketch, &e.map, &e.face_claims[0]);
    assert_eq!((&j.holds, j.of), (&Ok(true), 0));
    assert!(face_claim_text(e.sketch.units, &j).ends_with("holds: there is no face to ask it of"));
    let (_, mut e, _) = read(DRAWN, &format!("{SETS}claim every b in bores.faces: radius(b) >= 5mm\n"));
    let r = (0..e.sketch.params.len()).find(|&i| (e.sketch.params[i].value - 6.0).abs() < 1e-9);
    e.sketch.params[r.unwrap()].value = 2.0;
    let j = judge_faces(&e.sketch, &e.map, &e.face_claims[0]);
    assert_eq!((&j.holds, &j.broken[..]), (&Ok(false), &["part.drill.hole".to_string()][..]));
    let json = face_claims_json(e.sketch.units, &[j]).dump(None);
    for w in ["\"holds\":false", "\"broken\":[\"part.drill.hole\"]", "\"value\":2"] {
        assert!(json.replace(": ", ":").contains(w), "{w} in {json}");
    }
}

/// A host's judge steps the claims about solids and then those over faces, a claim a step, counting
/// them together; one over faces is undecided where the pose is not the drawing's.
#[test]
fn a_page_judges_the_claims_over_faces_after_those_about_solids() {
    use gcs_core::program::{stated_json, ClaimsJudge};
    let (_, e, d) = read(DRAWN, &format!("{SETS}claim every b in bores.faces: radius(b) >= 6.5mm\n\
        claim every q in part: q in part\nclaim every b in flats.faces: area(b) > 1mm^2\n"));
    assert!(d.is_empty(), "{d:?}");
    let mut e = solving(e);
    let faces = &e.face_claims;
    let stated = stated_json(&e.sketch, faces);
    let of = |o: &gcs_core::json::Json, k: &str| o.get(k).unwrap().as_str().to_string();
    let texts: Vec<String> = stated.arr().iter().map(|c| of(c, "text")).collect();
    assert_eq!(texts[1..], ["claim every b in bores.faces: radius(b) >= 6.5mm",
                            "claim every b in flats.faces: area(b) > 1mm^2"]);
    let mut judge = ClaimsJudge::new(e.sketch.clone(), e.map.clone(), faces.clone());
    assert!(!judge.step());
    assert_eq!(judge.progress().doing(), format!("judging {} (2 of 3)", texts[1]));
    assert!(!judge.step() && judge.step());
    assert_eq!((judge.progress().fraction(), judge.progress().doing()),
               (1.0, "judged 3 claims".to_string()));
    let said = judge.verdicts_json();
    let kinds: Vec<String> = said.arr().iter().map(|v| of(v, "verdict")).collect();
    assert_eq!(kinds[1..], ["refuted", "holds"]);
    assert!(of(&said.arr()[1], "line").contains("refuted by `part.drill.hole`"));
    for (v, c) in said.arr().iter().zip(stated.arr()) {
        assert_eq!(v.get("stmt").unwrap().as_i64(), c.get("stmt").unwrap().as_i64());
    }
    // moved off its constraints
    let r = (0..e.sketch.params.len()).find(|&i| (e.sketch.params[i].value - 6.0).abs() < 1e-9);
    e.sketch.params[r.unwrap()].value = 2.0;
    let mut judge = ClaimsJudge::new(e.sketch.clone(), e.map.clone(), e.face_claims.clone());
    while !judge.step() {}
    let said = judge.verdicts_json();
    assert_eq!(of(&said.arr()[1], "verdict"), "undecided");
    assert!(of(&said.arr()[1], "line").contains("does not satisfy the drawing's constraints"));
}

/// What it is not, each refused once; and the containment `every` beside it, as it was.
#[test]
fn what_a_claim_over_faces_is_not() {
    for (claim, code, words) in [
        ("claim every b in bores: radius(b) >= 3mm", "E001", "each of a set's faces, `claim every b in \
                                                              S.faces:"),
        ("claim every b in nought.faces: area(b) > 1mm^2", "E101", "nought"),
        ("claim every b in l.faces: area(b) > 1mm^2", "E103", "is no such set"),
        ("claim every b in bores.faces: area(b)", "E103", "expected a comparison"),
        ("claim every b in bores.faces: length(l) > 1mm", "E107", "`length(l)`"),
        ("claim every b in bores.faces: radius(b) > 1rad", "E103", "Length"),
    ] {
        let src = format!("l := line(p, t)\n{SETS}{claim}\n");
        if code == "E001" {
            let (_, errs) = gcs_core::syntax::parse(&format!("use std.solids\n{src}"));
            assert!(errs.iter().any(|e| e.message.contains("claim every b in S.faces")), "{errs:?}");
            continue;
        }
        one(&src, code, &[words]);
    }
}

/// A path that names no face would hold of none, so it is said, in a claim and in a set, and no
/// verdict given.
#[test]
fn a_path_that_names_no_face_is_said() {
    for more in ["claim every b in part.dril.faces: radius(b) >= 3mm",
                 "odd := { a | a in part.faces; every b in part.dril.faces: b == a }"] {
        one(&format!("{more}\n"), "W116",
            &["`part.dril` names no face of `part`", "they are named by"]);
        let (_, e, _) = read(DRAWN, &format!("{more}\n"));
        assert!(e.face_claims.is_empty(), "{more}");
    }
}

/// `in` of such a path says so too, whichever way it is asked, and so does a set of points on it,
/// used or not.
#[test]
fn in_a_path_that_names_no_face_is_said() {
    for more in ["claim every b in part.faces: not (b in part.dril)",
                 "odd := { a | a in part.faces; not (a in part.dril.faces) }",
                 "odd := { a | a in part.edges }", "odd := { a | a in part.dril.side }"] {
        let word = if more.contains("edges") { "`part.edges`" } else { "`part.dril`" };
        one(&format!("{more}\n"), "W116", &[word, "names no face of `part`"]);
    }
    // a distance to one side of a face takes the face: its `.side` is no path of its own there
    one("odd := { a | a distance(<= 2mm, side: outside) part.drill.hole.side }\n", "W116",
        &["`part.drill.hole.side` names no face of `part`"]);
    // a face there is, whole or a part of a path, says nothing
    for more in ["on := { a | a in part.drill.hole }", "on := { a | a in part.drill.hole.side }",
                 "on := { a | a distance(<= 2mm) part.drill.hole.side }",
                 "on := { a | a distance(<= 2mm, side: outside) part.drill.hole }",
                 "on := { a | a in boundary(part.drill.hole.side) }",
                 "on := { a | a in part }"] {
        let (_, _, d) = read(DRAWN, &format!("{more}\n"));
        assert!(d.is_empty(), "{more}: {d:?}");
    }
}

/// A condition's names take an index as a reference does, an expression of the binders in scope;
/// a set's faces have no numbers.
#[test]
fn a_condition_names_a_copy_by_its_index() {
    let copies = "repeat 3 as i {\n  c := point in std.top\n  fix((8 + 12 * i, 5)) c\n\
        \x20 k := circle(center: c) in std.top\n  radius(1mm + 1mm * i / 2) k\n\
        \x20 pin := solid(std.solids.Through(face(k)))\n  pin cut part\n}\n";
    let more = "claim every b in part.pin[2].faces: radius(b) == 2mm\n\
        claim every b in part.faces: b in part.pin[1] or not (radius(b) == 1.5mm)\n\
        second := { a | a in part.faces; a in part.pin[ 0 + 1 ].k }\n\
        claim every b in second.faces: radius(b) == 1.5mm\n\
        claim every b in part.faces: b == part.pin[0].k or radius(b) > 1mm or radius(b) < 1mm or \
        b parallel std.x or b parallel std.y or b perpendicular std.z\n";
    let (_, e, d) = read(DRAWN, &format!("{copies}{more}"));
    assert!(d.is_empty(), "{d:?}");
    let e = solving(e);
    for (c, of) in e.face_claims.iter().zip([1, 10, 1, 10]) {
        let j = judge_faces(&e.sketch, &e.map, c);
        assert_eq!((&j.holds, j.of), (&Ok(true), of), "{j:?}");
    }
    let (_, _, d) = read(DRAWN, "tops := { a | a in part.faces; a perpendicular std.z }\n\
        claim every b in part.faces: b in tops[1]\n");
    assert!(d.len() == 1 && d[0].code == Code::E101 && d[0].message.contains("`tops[1]`"), "{d:?}");
    let (_, _, d) = read(DRAWN, "odd := { a | a in part.faces; every b[1] in part.faces: b == a }\n");
    assert!(d.len() == 1 && d[0].code == Code::E103 && d[0].message.contains("one new name"), "{d:?}");
}
