//! **A relation word a file defines or imports, in a chain** (Solvent §6.6, §9.9; issue #1926): it
//! stands where a word of the language's of as many operands does, before a link or at a joint,
//! with its parameters, and what is wrong with a use is said at the chain.
use gcs_core::constraints::Fixity;
use gcs_core::modules::link;
use gcs_core::program::{elaborate, Elaborated, Severity};
use gcs_core::syntax::{highlight, parse, Chained, StmtKind, Tint};

use crate::common::{bits, dof, read, refused, said, solved};

const WORDS: &str = "\
unit mm
use std
hz l := l.p1 level(v) l.p2
vt l := l.p1 level(u) l.p2
a sq b := a perpendicular b
a along(d) b := {
  a parallel b
  length(d) b
}
";

fn front(body: &str) -> String {
    format!("{WORDS}in std.front {{\n  a := fix((0, 0)) point\n{body}\n}}\n")
}

/// Every word the document's chains state, how it stands and its operands: not the threads.
fn relations(src: &str) -> Vec<String> {
    let (mut p, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    link(&mut p, &mut |n: &str| gcs_core::library::resolve(n));
    p.root().body.iter().filter_map(|st| match &st.kind {
        StmtKind::Relation(r) => r.form.written().filter(|w| w.word.text != "->"),
        _ => None,
    }).map(|w| {
        let ops: Vec<String> = w.ops.iter().map(|r| r.root.text.clone()).collect();
        match w.fixity {
            Fixity::Infix => format!("{} {} {}", ops[0], w.word.text, ops[1]),
            _ => format!("{} {}", w.word.text, ops.join(" ")),
        }
    }).collect()
}

/// The same drawing solved from the same start: the coordinates to the bit, and the freedoms.
fn same(a: &str, b: &str) {
    let (a, b) = (read(a), read(b));
    let (mut x, mut y) = (solved(&a), solved(&b));
    assert_eq!(bits(&x), bits(&y));
    assert_eq!(dof(&mut x), dof(&mut y));
}

/// The issue's first document: a word of one operand before each of a chain's links, and the
/// language's `horizontal` in its place, solve alike.
#[test]
fn a_defined_word_stands_before_a_link() {
    let chain = |w: &str| format!(
        "unit mm\nuse std\nuse std.place (horizontal)\nhz l := l.p1 level(v) l.p2\nin std.front {{\n  a := fix((0, 0)) point\n  \
         {w} (l := line(a, hint((9, 1)))) -> (k := line) -> (n := line) -> close\n}}\n\
         length(10) l\n"
    );
    same(&chain("hz"), &chain("horizontal"));
    let e = read(&chain("hz"));
    assert!(said(&e).contains(&"hz l".to_string()), "{:?}", said(&e));
}

/// At every place a link may take a word: the first link's and a later one's, a link bare or in
/// parentheses, named or not, a definition's value, two words before one link, and one of the
/// language's beside one of the file's.
#[test]
fn every_place_before_a_link() {
    let one = |body: &str| relations(&front(body))[1..].to_vec();
    for link in ["(l := line(a, hint((9, 1))))", "line(a, hint((9, 1)))", "(line(a, hint((9, 1))))"] {
        let r = one(&format!("  hz {link} -> (k := line)"));
        assert_eq!(r.len(), 1, "{r:?}");
        assert!(r[0].starts_with("hz "), "{link}: {r:?}");
    }
    assert_eq!(one("  l := hz line(a, hint((9, 1)))"), ["hz l"]);
    assert_eq!(one("  (l := line(a)) -> hz (k := line) -> vt (n := line)"), ["hz k", "vt n"]);
    assert_eq!(one("  c := hz (l := line(a)) -> vt (k := line) -> close"), ["hz l", "vt k"]);
    assert_eq!(one("  hz length(9) (l := line(a))"), ["hz l", "length l"]);
    assert_eq!(one("  length(9) hz (l := line(a))"), ["length l", "hz l"]);
    assert_eq!(one("  hz vt (l := line(a))"), ["hz l", "vt l"]);
    assert_eq!(one("  hz (l := line(a))"), ["hz l"]);
}

/// The issue's third document: a word of two operands at a joint, threaded or not, among the
/// language's own and after them, before `close`, and with a word that opens the next link.
#[test]
fn a_defined_word_stands_at_a_joint() {
    let one = |body: &str| relations(&front(&format!("  l := line(a, hint((9, 1)))\n{body}")))[1..].to_vec();
    assert_eq!(one("  l -> sq (k := line)"), ["l sq k"]);
    assert_eq!(one("  l sq (k := line)"), ["l sq k"]);
    assert_eq!(one("  l -> along(d: 4) (k := line)"), ["l along k"]);
    assert_eq!(one("  l -> along(4) (k := line)"), ["l along k"]);
    assert_eq!(one("  l -> sq equal (k := line)"), ["l sq k", "l equal k"]);
    assert_eq!(one("  l -> equal sq (k := line)"), ["l equal k", "l sq k"]);
    assert_eq!(one("  l -> sq hz (k := line)"), ["l sq k", "hz k"]);
    assert_eq!(one("  l sq hz (k := line)"), ["l sq k", "hz k"]);
    assert_eq!(one("  l -> sq vertical (k := line)"), ["l sq k", "vertical k"]);
    assert_eq!(one("  l -> (k := line) -> sq close"), ["k sq l"]);
    // over names alone, and more of the chain after them
    let two = "  k := line(hint((9, 1)), hint((9, 9)))\n  n := line(hint((9, 1)), hint((9, 9)))\n";
    assert_eq!(one(&format!("{two}  l sq k sq n")), ["l sq k", "k sq n"]);
    assert_eq!(one(&format!("{two}  l equal k sq n")), ["l equal k", "k sq n"]);
    assert_eq!(one(&format!("{two}  l sq k")), ["l sq k"]);
    assert_eq!(one(&format!("{two}  l.p2 coincident k.p1\n  l -> sq k"))[1..], ["l sq k"]);
    // a line ending in the word goes on, as one ending in the language's does
    assert_eq!(one("  l -> sq\n    (k := line)"), ["l sq k"]);
    assert_eq!(one(&format!("{two}  l sq\n    k")), ["l sq k"]);
    let core = front("  (l := line(a, hint((9, 1)))) -> perpendicular (k := line(p2: hint((9, 9))))");
    same(&core, &core.replace("-> perpendicular", "-> sq"));
}

/// The issue's fourth document, and the word whose place only its module says: after `->` and
/// before an element an imported word of one operand reads as one of two does.
#[test]
fn an_imported_word_stands_either_way() {
    let src = |body: &str| format!(
        "unit mm\nuse std\nuse std.place (horizontal, vertical, turned)\nin std.front {{\n  a := fix((0, 0)) point\n  \
         {body}\n}}\nlength(10) l\n"
    );
    let e = read(&src("horizontal (l := line(a, hint((9, 1)))) -> turned(theta: 90deg) (k := line(p2: hint((9, 9))))"));
    assert!(said(&e).contains(&"l turned(theta: 90deg) k".to_string()), "{:?}", said(&e));
    solved(&e);

    let words = "hz l := l.p1 level(v) l.p2\na sq b := a perpendicular b\n\
                 dir l := l.p1 level(u) l.p2\na dir b := a parallel b\n";
    let of = |chain: &str| -> (Vec<String>, Elaborated) {
        let text = format!("use std\nuse std.place (horizontal, vertical)\nuse lib (hz, sq, dir)\nin std.front {{\n  \
                            (l := line(hint((0, 0)), hint((9, 1)))) -> {chain}\n}}\n");
        let (mut p, errs) = parse(&text);
        assert!(errs.is_empty(), "{errs:?}");
        link(&mut p, &mut |n: &str| match n {
            "lib" => Some(words.to_string()),
            n => gcs_core::library::resolve(n),
        });
        let said = p.root().body.iter().filter_map(|st| match &st.kind {
            StmtKind::Relation(r) => r.form.written(),
            _ => None,
        }).map(|w| format!("{} {}", w.word.text, w.ops.len())).collect();
        (said, elaborate(&p))
    };
    assert_eq!(of("hz (k := line)").0, ["hz 1"]);
    assert_eq!(of("sq (k := line)").0, ["sq 2"]);
    assert_eq!(of("sq hz (k := line)").0, ["sq 2", "hz 1"]);
    assert_eq!(of("sq equal hz (k := line)").0, ["sq 2", "equal 2", "hz 1"]);
    assert_eq!(of("hz length(3) (k := line)").0, ["hz 1", "length 1"]);
    // defined both ways, it opens the link, as `vertical` does
    assert_eq!(of("dir (k := line)").0, ["dir 1"]);
    for chain in ["hz (k := line)", "sq (k := line)", "sq hz (k := line)", "dir (k := line)"] {
        let e = of(chain).1;
        assert!(e.diags.iter().all(|d| d.severity() != Severity::Error), "{chain}: {:?}", e.diags);
    }
    // the link's own words have begun, so the next is one of them
    let e = of("hz sq (k := line)").1;
    let m: Vec<&str> = e.diags.iter().map(|d| d.message.as_str()).collect();
    assert!(m.iter().any(|m| m.contains("`sq` stands between two operands")), "{m:?}");
}

/// Inside a block, a component and another word's body, and at a body's open joint.
#[test]
fn in_a_body() {
    let e = read(&front(
        "  (l := line(a, hint((9, 0)))) -> (m := line(p2: hint((9, 9))))\n  \
         repeat 3 as i {\n    line(hint((i * 10, 20)), hint((i * 10 + 9, 20))) -> sq\n  }",
    ));
    let s = said(&e);
    assert_eq!(s.iter().filter(|s| s.contains(" sq ")).count(), 2, "{s:?}");
    let e = read(&format!(
        "{WORDS}component Hook(a: point) {{\n  hz (l := line(a, hint((9, 1)))) -> sq (k := line(p2: hint((9, 9))))\n  \
         length(9) l\n  length(4) k\n}}\nin std.front {{\n  a := fix((0, 0)) point\n  h := Hook(a)\n}}\n"
    ));
    let mut sk = solved(&e);
    assert_eq!(dof(&mut sk), 0);
}

/// What is wrong with a use is said once, at the word in the chain: a word nothing defines, one
/// that wants a module's import, one of the other count of operands, a parameter it has not, and
/// an operand its body cannot take.
#[test]
fn a_mistake_is_said_at_the_chain() {
    let at = |body: &str, code: &str, needle: &str, word: &str| refused(&front(body), code, needle, word);
    at("  nohow (l := line(a, hint((9, 1)))) -> (k := line)", "E102", "no relation word `nohow`", "nohow");
    at("  (l := line(a, hint((9, 1)))) -> nohow (k := line)", "E102", "no relation word `nohow`", "nohow");
    at("  (l := line(a, hint((9, 1)))) -> turned(theta: 90deg) (k := line)", "E102",
       "use std.place (turned)", "turned(theta: 90deg)");
    at("  sq (l := line(a, hint((9, 1)))) -> (k := line)", "E102", "`sq` stands between two operands", "sq");
    at("  (l := line(a, hint((9, 1)))) -> (k := line) -> hz close", "E102",
       "`hz` stands before its one operand", "hz");
    at("  (l := line(a, hint((9, 1)))) -> along(e: 3) (k := line)", "E040", "no parameter `e`", "e");
    at("  hz (c := circle(a)) equal (d := circle(a))", "E040", "not `p1`", "hz");
}

/// A component called with an element in place is still a call, whatever it is imported as, and an
/// element named with a word of the file's is still the link.
#[test]
fn a_call_and_a_name_are_what_they_were() {
    let (p, errs) = parse("use lib (Plate)\nin std.front {\n  Plate(face([]))\n  p := Plate(face([]))\n}\n");
    assert!(errs.is_empty(), "{errs:?}");
    let calls = p.root().body.iter().filter(|s| matches!(s.kind, StmtKind::Instance(_))).count();
    assert_eq!(calls, 2);
    let r = relations(&front("  l := line(a, hint((9, 1)))\n  sq := line(l.p2, hint((9, 9)))\n  l -> sq\n  l equal sq"));
    assert_eq!(r[1..], ["l equal sq"]);
    // an element named with a word of the language's, a word of the file's before it
    let r = relations(&front("  level := line(a, hint((9, 1)))\n  hz level\n  k := line(level.p2, hint((9, 9)))\n  level sq k"));
    assert_eq!(r[1..], ["hz level", "level sq k"]);
}

/// Each word is a statement of its own, taken out of the text as the language's is.
#[test]
fn a_word_is_taken_out_of_its_chain() {
    let src = front("  hz (l := line(a, hint((9, 1)))) -> sq (k := line(p2: hint((9, 9))))");
    let e = read(&src);
    let row = |word: &str| e.sketch.user_constraints().into_iter()
        .find(|c| e.map.word_of(c.id).is_some_and(|w| w.word == word)).unwrap().id;
    for (word, left) in [
        ("hz", "  (l := line(a, hint((9, 1)))) -> sq (k"),
        ("sq", "  hz (l := line(a, hint((9, 1)))) -> (k"),
    ] {
        let r = gcs_core::edit::remove(&e, &e.program, &e.sketch, &[], &[row(word)]);
        assert!(r.refused.is_none(), "{:?}", r.refused);
        assert!(r.text.contains(left), "{word}: {}", r.text);
        read(&r.text);
    }
    let (p, _) = parse(&src);
    let how: Vec<Chained> = p.root().body.iter().filter(|s| matches!(s.kind, StmtKind::Relation(_)))
        .map(|s| s.chained).collect();
    assert_eq!(how[1..], [Chained::Prefix, Chained::Joint]);
}

/// Coloured as the parser reads it.
#[test]
fn the_words_are_coloured() {
    let src = front("  hz (l := line(a)) -> sq (k := line) -> sq hz line -> sq close");
    let runs = highlight(&src);
    let from = src.find("  hz (l").unwrap() as u32;
    let words: Vec<&str> = runs.iter()
        .filter(|(t, s)| *t == Tint::Relation && s.lo > from)
        .map(|(_, s)| &src[s.lo as usize..s.hi as usize]).collect();
    assert_eq!(words, ["hz", "sq", "sq", "hz", "sq"]);
}

/// **Two words before one link are two, whichever way each may stand**: `hz ten (l := line)` where
/// `ten` relates two things as well.
#[test]
fn two_words_stand_before_one_link() {
    let src = |body: &str| format!(
        "use std\nhz l := l.p1 level(v) l.p2\na hz b := a level(v) b\nten l := length(10) l\n\
         a ten b := a equal b\nin std.front {{\n{body}\n}}\n"
    );
    for one in ["  l := hz ten line", "  hz ten (l := line)", "  hz ten (l := line) -> (k := line)"] {
        assert_eq!(said(&read(&src(one)))[..2], ["hz l", "ten l"], "{one}");
    }
}
