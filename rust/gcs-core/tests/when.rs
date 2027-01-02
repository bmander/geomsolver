//! **`when COND { … }`** (#210, #145 F10): a block made once or not at all, by a comparison of
//! numbers decided at flattening.  It repeats nothing, so it has no index and no prefix: what it
//! declares is named as if written beside it (`q`, `t.tip`, never `#7.0.q`).  The condition reads
//! the numbers in scope, compares only numbers of one dimension (E103), and may not read an
//! unknown of the drawing (E040), since the block is made or not before there is a solve.
//!
//! **Identity** (#267): two names that are not numbers compare by what they stand for (`p != q`).
//! `when` is the one conditional of statements (a number is chosen by `if(c, a, b)`, `choice.rs`);
//! what is asked of faces is a set of them's (#993), a block running over the faces it wants.

use std::collections::BTreeMap;

use crate::common::lenient::read;
use gcs_core::edit::{self, Kind};
use gcs_core::expr::{self, Aff, Fault};
use gcs_core::program::Elaborated;
use gcs_core::solve::{solve, SolveOpts};
use gcs_core::units::{Dim, Units};

fn point(e: &Elaborated, name: &str) -> Option<usize> {
    e.map.ent_named(name).map(|r| r.i())
}

/// A drawing with one point made where the relief is more than nothing and another where it is
/// not.
fn switched(relief: &str) -> String {
    format!(
        "unit mm\nuse std\nrelief := {relief}\nin std.front {{\n\
         a := point\n\
         fix((0, 0)) a\n\
         when relief > 0mm {{\n\
           q := point hint((8, 3))\n\
           a distance(10mm) q\n\
         }}\n\
         when not relief > 0mm {{\n\
           r := point hint((3, 8))\n\
         }}\n\
         }}\n"
    )
}

/// **Both branches.**  Where the condition holds the body is made once, under the names it
/// wrote; where it does not, nothing of it is made, and nothing is said.
#[test]
fn a_when_is_made_once_or_not_at_all() {
    let (e, d) = read(&switched("0.2mm"));
    assert!(d.is_empty(), "{d:?}");
    let a = point(&e, "a").unwrap();
    let q = point(&e, "q").expect("`q` is made where the relief is more than zero");
    assert!(point(&e, "r").is_none(), "`r` is made only where it is not");
    assert_eq!(e.map.name_of(e.map.ent_named("q").unwrap()).map(String::as_str), Some("q"));
    let mut sk = e.sketch;
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let ((ax, ay), (qx, qy)) = (sk.point_xy(a), sk.point_xy(q));
    assert!(((qx - ax).hypot(qy - ay) - 10.0).abs() < 1e-9);

    let (e, d) = read(&switched("0mm"));
    assert!(d.is_empty(), "{d:?}");
    assert!(point(&e, "q").is_none(), "no relief, no `q`");
    assert!(point(&e, "r").is_some(), "and `r` in its place");
    // nothing the false block holds is a statement of the drawing
    assert!(e.sketch.user_constraints().is_empty(), "{:?}", e.sketch.user_constraints());
}

/// **The names inside are the root's**: a statement outside the block reads what it made by
/// its own name, and a component's block makes `t.tip` — no copy index anywhere.
#[test]
fn the_names_inside_a_when_are_the_enclosing_scopes() {
    let outside = "in std.front {\nb := point hint((0, 12))\nq distance(5mm) b\n}\n";
    let src = format!("{}{outside}", switched("1mm"));
    let (e, d) = read(&src);
    assert!(d.is_empty(), "{d:?}");
    let mut sk = e.sketch;
    assert!(solve(&mut sk, SolveOpts::default()).success);

    let doc = "unit mm\nuse std\n\
        component Tab(p: point, d: Length) gives (tip: point) {\n\
          when d > 0mm {\n\
            tip := point hint((5, 5))\n\
            p distance(d) tip\n\
            p level(u) tip\n\
          }\n\
          when d == 0mm {\n\
            tip := point\n\
            tip coincident p\n\
          }\n\
        }\n\
        in std.front {\n\
          a := point\n\
          fix((0, 0)) a\n\
          b := point hint((0, 9))\n\
          t := Tab(a, d: 4mm)\n\
          u := Tab(a, d: 0mm)\n\
          t.tip distance(3mm) b\n\
        }\n";
    let (e, d) = read(doc);
    assert!(d.is_empty(), "{d:?}");
    let tip = e.map.ent_named("t.tip").expect("the block in `t` makes `t.tip`");
    assert_eq!(e.map.name_of(tip).map(String::as_str), Some("t.tip"));
    assert!(e.map.ent_named("u.tip").is_some(), "`u`'s depth is zero, and its tip is the other block's");
    let names: Vec<&String> = (0..e.sketch.points.len())
        .filter_map(|i| e.map.name_of(gcs_core::model::EntRef::point(i)))
        .collect();
    assert!(names.iter().all(|n| !n.contains('#')), "a `when` makes no copy: {names:?}");
}

/// A solve writes a point's pose back into a `when` at the root, as into any root statement:
/// the block is made once, so the statement has one pose to record.
#[test]
fn a_solve_writes_back_inside_a_when() {
    let (mut e, d) = read(&switched("0.2mm"));
    assert!(d.is_empty(), "{d:?}");
    let q = point(&e, "q").unwrap();
    let [x, y] = e.sketch.point_params(q);
    e.sketch.params[x as usize].value = 6.0;
    e.sketch.params[y as usize].value = 8.0;
    let edit = edit::commit_seeds(&e, &e.sketch, &e.program);
    assert_eq!(edit.kind, Kind::Numeric);
    assert!(edit.text.contains("q := point hint((6, 8))"), "{}", edit.text);
}

/// **Refused, each with its code**: a condition across dimensions (E103), one reading an unknown
/// of the drawing — a declared one, or a formal no call binds — (E040), one reading a name
/// nothing declares (E101), and a number that is no comparison.  None makes its block.  (One over a
/// measurement of the solved drawing is decided there: `tests/counted.rs`.)
#[test]
fn a_condition_is_decided_before_the_solve_or_refused() {
    let refused = |src: &str, code: &str, words: &str| {
        let (e, d) = read(src);
        assert!(
            d.iter().any(|m| m.starts_with(code) && m.contains(words)),
            "expected {code} saying {words:?}: {d:?}"
        );
        assert!(point(&e, "q").is_none(), "a refused block makes nothing");
    };
    let block = |cond: &str| {
        format!(
            "unit mm\nuse std\nrelief := 0.2mm\nparam s: Length hint(3mm)\nin std.front {{\n\
             a := point\nfix((0, 0)) a\nl := line(a, hint((5, 0)))\n\
             a distance(s) l.p2\n\
             when {cond} {{\nq := point hint((8, 3))\n}}\n}}\n"
        )
    };
    refused(&block("relief > 1deg"), "E103", "cannot be compared");
    refused(&block("relief > 0mm and 1 > 1deg"), "E103", "cannot be compared");
    refused(&block("s > 0mm"), "E040", "`s` is an unknown of the drawing");
    refused(&block("nothing > 0mm"), "E101", "`nothing` is not a number here");
    refused(&block("length(l) > 0"), "E103", "cannot be compared");
    refused(&block("relief"), "E103", "expected a comparison");
    // a component's formal left unbound is the instance's unknown
    let doc = "unit mm\nuse std\n\
        component Tab(p: point, d: Length) gives (tip: point) {\n\
          when d > 0mm {\n\
            tip := point hint((5, 5))\n\
          }\n\
          p distance(d) p2\n\
          p2 := point hint((1, 1))\n\
        }\n\
        in std.front {\n\
          a := point\n\
          fix((0, 0)) a\n\
          t := Tab(a)\n\
        }\n";
    let (e, d) = read(doc);
    assert!(d.iter().any(|m| m.starts_with("E040") && m.contains("`d` reads `t.d`")), "{d:?}");
    assert!(e.map.ent_named("t.tip").is_none());
}

/// What the header may not say: an index, a joint left open for a next copy there is none of,
/// or nothing at all.  Nor does a block over faces keep copies by an `if` of its own.
#[test]
fn a_when_has_no_index_and_no_next_copy() {
    let syntax = |src: &str, words: &str| {
        let (_, d) = read(src);
        assert!(
            d.iter().any(|m| m.starts_with("syntax") && m.contains(words)),
            "expected a syntax error saying {words:?}: {d:?}"
        );
    };
    let head = "unit mm\nuse std\nw := 2mm\n";
    syntax(&format!("{head}when w > 0mm as i {{\n}}\n"), "no index");
    syntax(&format!("{head}when {{\n}}\n"), "decided by comparing numbers");
    // a filter on a face repeat is a `when` in its body (#267)
    syntax(&format!("{head}repeat b in w if b != w {{\n}}\n"), "which faces a block runs over is a set's to say");
    syntax(
        &format!("{head}in std.front {{\nwhen w > 0mm {{\n(s := line) -> perpendicular\n}}\n}}\n"),
        "a `when` has none",
    );
}

/// **The comparisons** (`expr`): six, between numbers of one dimension — two operands, as under
/// `+`, so a length is compared with `0mm` and not with `0` — joined by `and`, `or` and `not`,
/// `or` loosest; a parenthesis may hold a number or a condition.  Exact, no tolerance.
#[test]
fn conditions_compare_numbers_of_one_dimension() {
    let mm = Units::with_length("mm").unwrap();
    let env: BTreeMap<String, Aff> = [
        ("a", Aff::of_dim(2.0, Dim::LENGTH)),
        ("b", Aff::of_dim(3.0, Dim::LENGTH)),
        ("t", Aff::of_dim(30.0, Dim::ANGLE)),
        ("n", Aff::num(4.0)),
    ]
    .into_iter()
    .map(|(k, v)| (k.to_string(), v))
    .collect();
    let decide = |text: &str| {
        let c = expr::parse_condition_in(text, mm).unwrap_or_else(|e| panic!("{text}: {e}"));
        expr::decide(&c, &env)
    };
    for (text, want) in [
        ("a < b", true),
        ("a <= 2mm", true),
        ("a > b", false),
        ("b >= 3mm", true),
        ("a == 2mm", true),
        ("a != 2mm", false),
        ("t > 0deg and t < 45deg", true),
        ("t > 45deg or n == 4", true),
        ("not a < b", false),
        ("not not a < b", true),
        ("a > b or a < b and n > 5", false),
        ("(a > b or a < b) and not n > 5", true),
        ("(a + b) / 2 > 2mm", true),
        ("2 * n - 1 == 7", true),
        ("0.1mm + 0.2mm == 0.3mm", false),
    ] {
        assert_eq!(decide(text), Ok(want), "{text}");
    }
    let err = decide("a < 1deg").unwrap_err();
    assert_eq!(err.fault, Fault::Dimension, "{err:?}");
    assert!(err.message.contains("Length cannot be compared with Angle"), "{err:?}");
    let bare = decide("a > 0").map_err(|e| e.fault);
    assert_eq!(bare, Err(Fault::Dimension), "a bare 0 is no length");
    for bad in ["a", "a < b < 3mm", "a = b", "a < b and", "(a < b", "a ! b"] {
        assert!(expr::parse_condition_in(bad, mm).is_err(), "{bad} is no condition");
    }
    // a comparison is no number: an ordinary expression stops at one
    assert!(expr::parse_in("a < b", mm).is_err());
}

/// A block 40 × 24 × 12, drawn on the front plane and standing 12 deep: six faces, `near`,
/// `far` and one per side of the outline.
const BLOCK: &str = "unit mm\nuse std\nuse std.solids\nin std.front {\n\
    b0 := point\nb1 := point\nb2 := point\nb3 := point\n\
    fix((0, 0)) b0\nfix((40, 0)) b1\nfix((40, 24)) b2\nfix((0, 24)) b3\n\
    (south := line(b0, b1)) -> (east := line(b1, b2)) -> (north := line(b2, b3)) -> \
    (west := line(b3, b0)) -> close\n\
    outline := face(south, east, north, west)\n}\n\
    block := solid(std.solids.Prism(outline, from: -12mm, to: 0))\n";

/// How many points the elaboration named ending `.{last}`.
fn made(e: &Elaborated, last: &str) -> usize {
    (0..e.sketch.points.len())
        .filter_map(|i| e.map.name_of(gcs_core::model::EntRef::point(i)))
        .filter(|n| n.ends_with(&format!(".{last}")))
        .count()
}

/// **Faces by identity** (#267): over a solid's faces, `b != a` keeps every ordered pair of two
/// faces (6 × 5), `c in X` the faces among `X`'s, and either joins numbers and identities under
/// `and`, `or` and `not` alike — decided where the copies are made, once the faces are named.
#[test]
fn a_set_of_faces_keeps_faces_by_what_they_stand_for() {
    let count = |body: &str, last: &str| {
        let (e, d) = read(&format!("{BLOCK}k := 2\n{body}"));
        assert!(d.is_empty(), "{body}: {d:?}");
        made(&e, last)
    };
    let pairs = "repeat a in block {\ns := { b | b in block.faces; b != a }\n\
                 repeat b in s {\nm := point\n}\n}\n";
    assert_eq!(count(pairs, "m"), 30);
    let same = "repeat a in block {\ns := { b | b in block.faces; b == a }\n\
                repeat b in s {\nm := point\n}\n}\n";
    assert_eq!(count(same, "m"), 6);
    let among = "s := { c | c in block.faces; c in block.near or c in block.far }\nrepeat c in s {\nn := point\n}\n";
    assert_eq!(count(among, "n"), 2);
    let mixed = "s := { c | c in block.faces; c not in block.near and k > 1 }\nrepeat c in s {\nn := point\n}\n";
    assert_eq!(count(mixed, "n"), 5);
    let off = "s := { c | c in block.faces; c != block.near and k > 2 }\nrepeat c in s {\nn := point\n}\n";
    let (e, d) = read(&format!("{BLOCK}k := 2\n{off}"));
    assert!(d.len() == 1 && d[0].starts_with("W116"), "{d:?}");
    assert_eq!(made(&e, "n"), 0);
}

/// **A path past a face is no face** (#993): `a.side`, a step no face has, on either side of `in`,
/// is E103 naming the face, where it was among none — `in` never held and `not in` always did, and
/// neither said so.  The faces a path does name are still asked of.
#[test]
fn a_path_past_a_face_is_refused() {
    let q = "q := point\nfix((1mm, 1mm, 0mm)) q\n";
    let block = |cond: &str| {
        format!("{BLOCK}{q}s := {{ a | a in block.faces; {cond} }}\nrepeat a in s {{\nn := point\n}}\n")
    };
    for (cond, path, face) in [
        ("q in a.side", "a.side", "a"),
        ("q not in a.side", "a.side", "a"),
        ("q in a.nonsense", "a.nonsense", "a"),
        ("a in a.side", "a.side", "a"),
        ("a not in a.side", "a.side", "a"),
        ("a in block.near.side", "block.near.side", "block.near"),
        ("a.side in block", "a.side", "a"),
        ("a in a.body", "a.body", "a"),
    ] {
        let (e, d) = read(&block(cond));
        let want = format!("`{path}` names no face: it is a path past the face `{face}`, and `in` \
                            asks of the face itself, `{face}`");
        assert!(d.iter().any(|d| d.contains("E103") && d.contains(&want)),
                "{cond}: {d:?}");
        assert_eq!(made(&e, "n"), 0, "{cond}");
    }
    // and by its identity, or how it lies (`a.side == a` never held, in silence)
    for (cond, path, word) in [("a.side == a", "a.side", "=="), ("a != a.side", "a.side", "!="),
                               ("a.side meets a", "a.side", "meets"),
                               ("a.side parallel std.z", "a.side", "parallel")] {
        let (e, d) = read(&block(cond));
        let want = format!("`{path}` names no face: it is a path past the face `a`, and `{word}`");
        assert!(d.iter().any(|d| d.contains("E103") && d.contains(&want)), "{cond}: {d:?}");
        assert_eq!(made(&e, "n"), 0, "{cond}");
    }
    // a point is asked of one face, never of a solid, where it was among none of its faces
    for cond in ["q in block", "q not in block"] {
        let (e, d) = read(&block(cond));
        assert!(d.iter().any(|d| d.contains("E103") && d.contains("a point is asked of one face")),
                "{cond}: {d:?}");
        assert_eq!(made(&e, "n"), 0, "{cond}");
    }
    for (cond, n) in [("a in block.near", 1), ("a in block", 6), ("q in a", 1)] {
        let (e, d) = read(&block(cond));
        assert!(d.is_empty(), "{cond}: {d:?}");
        assert_eq!(made(&e, "n"), n, "{cond}");
    }
}

/// **What a `when` asked of faces is a set's to ask** (#993): `meets`, how a face lies, a face among
/// others, a point on one and two faces' identity are E100 in a `when`, at its condition, once,
/// naming the set to write — which chooses what the `when` did — and make nothing.
#[test]
fn a_when_that_asks_of_faces_is_retired() {
    let q = "q := point\nfix((1mm, 1mm, 0mm)) q\n";
    let points = |body: &str| {
        let (e, d) = read(&format!("{BLOCK}{q}{body}"));
        (made(&e, "n"), d)
    };
    for (cond, n) in [("a meets block.near", 4), ("a parallel std.z", 4), ("a perpendicular std.y", 2),
                      ("a in block.near", 1), ("a not in block.near", 5), ("q in a", 1),
                      ("a != block.near", 5), ("a == block.near and 1 > 0", 1)] {
        let (none, d) = points(&format!("repeat a in block {{\nwhen {cond} {{\nn := point\n}}\n}}\n"));
        let set = format!("`chosen := {{ a | a in X.faces; {cond} }}`");
        assert!(d.len() == 1 && d[0].starts_with("E100") && d[0].contains(&set), "{cond}: {d:?}");
        assert_eq!(none, 0, "{cond}");
        let (some, d) = points(&format!(
            "chosen := {{ a | a in block.faces; {cond} }}\nrepeat a in chosen {{\nn := point\n}}\n"));
        assert!(d.is_empty(), "{cond}: {d:?}");
        assert_eq!(some, n, "{cond}");
    }
    // outside a block over faces too, and beside a comparison of numbers
    for cond in ["block.near == block.far", "block.near meets block.far", "block.near in block",
                 "1mm > 0mm and q in block.near"] {
        let (none, d) = points(&format!("when {cond} {{\nn := point\n}}\n"));
        assert!(d.len() == 1 && d[0].starts_with("E100"), "{cond}: {d:?}");
        assert_eq!(none, 0, "{cond}");
    }
}

/// **Points by identity**: a component's formals stand for what its call gave them, so a `when`
/// over them asks of the arguments — `Pair(a, b)` draws its link, `Pair(a, a)` does not — and
/// what it makes keeps the instance's name (`s.link`).
#[test]
fn a_when_compares_formals_by_what_they_were_given() {
    let doc = "unit mm\nuse std\n\
        component Pair(p: point, q: point) {\n\
          when p != q {\n\
            link := line(p, q)\n\
          }\n\
          when p == q {\n\
            lone := point hint((1, 1))\n\
            fix((1, 1)) lone\n\
          }\n\
        }\n\
        in std.front {\n\
          a := point\n\
          fix((0, 0)) a\n\
          b := point hint((5, 0))\n\
          s := Pair(a, b)\n\
          t := Pair(a, a)\n\
        }\n";
    let (e, d) = read(doc);
    assert!(d.is_empty(), "{d:?}");
    assert!(e.map.ent_named("s.link").is_some(), "two points, a link between them");
    assert!(e.map.ent_named("t.link").is_none(), "one point twice: no link");
    assert!(e.map.ent_named("t.lone").is_some() && e.map.ent_named("s.lone").is_none());
}

/// **Identity refused**: a number against something drawn (E103), something drawn compared as a
/// number (E103), and a name that stands for nothing (E101).  None makes its block.
#[test]
fn an_identity_is_between_two_drawn_things() {
    let refused = |cond: &str, code: &str, words: &str| {
        let src = format!("unit mm\nuse std\nw := 2mm\nin std.front {{\n\
                           a := point\nfix((0, 0)) a\nb := point hint((3, 0))\n\
                           when {cond} {{\nq := point hint((8, 3))\n}}\n}}\n");
        let (e, d) = read(&src);
        assert!(
            d.iter().any(|m| m.starts_with(code) && m.contains(words)),
            "{cond}: expected {code} saying {words:?}: {d:?}"
        );
        assert!(point(&e, "q").is_none(), "a refused block makes nothing");
    };
    refused("w != a", "E103", "`w` is a number and `a` is drawn");
    refused("a > 0mm", "E103", "`a` is drawn, not a number");
    refused("a != nothing", "E101", "`nothing` is not a number here");
    // and the comparison holds as the two stand
    let (e, d) = read("unit mm\nuse std\nin std.front {\na := point\nfix((0, 0)) a\n\
                       b := point hint((3, 0))\nwhen a != b {\nq := point hint((8, 3))\n}\n}\n");
    assert!(d.is_empty(), "{d:?}");
    assert!(point(&e, "q").is_some());
}

/// The condition reads `in` as membership, a name on each side.
#[test]
fn in_is_a_name_among_another() {
    let mm = Units::with_length("mm").unwrap();
    let c = expr::parse_condition_in("c in B and c != a", mm).unwrap();
    let want = expr::Cond::And(
        Box::new(expr::Cond::In("c".into(), "B".into())),
        Box::new(expr::Cond::Cmp(expr::Cmp::Ne, expr::Ast::Var("c".into()), expr::Ast::Var("a".into()))),
    );
    assert_eq!(c, want);
    assert!(expr::parse_condition_in("c in 3", mm).is_err(), "a name, not a number");
    // and `decide`, which knows only numbers, refuses it
    assert!(expr::decide(&c, &BTreeMap::new()).is_err());
}

/// **A condition runs onto the next line** (#952, [0.219]): where a line ends in `and`, `or` or
/// `not`, where the next opens with `and` or `or`, and inside a parenthesis — read as the one line
/// it is, so the block is made as it is written on one.
#[test]
fn a_condition_runs_onto_the_next_line() {
    let made = |cond: &str| {
        let src = format!("unit mm\nuse std\nw := 3mm\nh := 5mm\nin std.front {{\n\
            a := point\nfix((0, 0)) a\nwhen {cond} {{\n  q := point hint((8, 3))\n}}\n}}\n");
        let (e, errs) = read(&src);
        assert!(errs.is_empty() && e.ok(), "{cond}: {errs:?} {:?}", e.diags);
        point(&e, "q").is_some()
    };
    assert!(made("w > 0mm and h > 0mm"));
    assert!(made("w > 0mm\n    and h > 0mm"));
    assert!(made("w > 0mm and\n    h > 0mm"));
    assert!(made("(w > 0mm\n    and h > 0mm)"));
    assert!(!made("w > 0mm\n    and h < 0mm"));
    assert!(made("w < 0mm\n    or h > 0mm"));
    assert!(made("w > 0mm and not\n    h < 0mm"));
    // `and`, `or` and `not` join conditions, and are no name: refused where one is defined, on
    // its own line, the line before it standing
    for w in ["and", "or", "not"] {
        let (_, errs) = read(&format!("unit mm\nuse std\nw := 3mm\n{w} := 2mm\nh := w\n"));
        assert!(matches!(errs.as_slice(), [m] if m.contains("joins conditions")), "{w}: {errs:?}");
    }
}
