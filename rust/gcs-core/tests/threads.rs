//! A corner between elements declared apart (#35): `l1 -> l2`, both named, is the corner a chain
//! makes of `(l1 := line) -> (l2 := line)`, the two sharing one point by aliasing.  Two
//! spellings, one drawing, so each is held to the chain's.

use gcs_core::constraints::CKind;
use gcs_core::edit;
use gcs_core::model::{EntRef, Sketch};
use gcs_core::program::{elaborate, Elaborated};
use crate::common::{front, kinds, parse, parsed::prog_of, solved, STD_POINTS};

fn read(src: &str) -> Elaborated {
    let e = elaborate(&prog_of(&front(src)));
    assert!(e.ok(), "{src}\n{:?}", e.errors().map(|d| &d.message).collect::<Vec<_>>());
    e
}

/// What a path names: `l2.p1` where the slot holds another element's point too.
fn ent(e: &Elaborated, path: &str) -> EntRef {
    e.map.entity_path(&e.sketch, path).unwrap_or_else(|| panic!("no `{path}`"))
}

fn refused(src: &str) -> String {
    let (prog, errs) = parse(&front(src));
    assert!(errs.is_empty(), "{errs:?}");
    let e = elaborate(&prog);
    assert!(!e.ok(), "{src}");
    let said: Vec<String> = e.errors().map(|d| d.message.clone()).collect();
    said.join("\n")
}

fn dof(sk: &Sketch) -> i64 {
    let mut sk = solved_of(sk);
    gcs_core::diagnose::diagnose(&mut sk, Default::default()).dof as i64
}

fn solved_of(sk: &Sketch) -> Sketch {
    let mut sk = sk.clone();
    assert!(gcs_core::solve::solve(&mut sk, Default::default()).success);
    sk
}

/// Three points, one shared, wherever the declarations stand: the chain's drawing.
#[test]
fn two_named_lines_meet_as_a_chain_declares_them() {
    let chain = read("(l1 := line) -> (l2 := line)\n");
    for src in ["l1 := line\nl2 := line\nl1 -> l2\n", "l1 -> l2\nl1 := line\nl2 := line\n",
                "l2 := line\nl1 := line\nl1 -> l2\n"] {
        let e = read(src);
        assert_eq!(e.sketch.points.len(), 3 + STD_POINTS, "{src}");
        assert_eq!(e.sketch.params.len(), chain.sketch.params.len(), "{src}");
        assert!(kinds(&e).is_empty(), "a corner is no row: {src}");
        assert_eq!(ent(&e, "l1.p2"), ent(&e, "l2.p1"), "both names are the one point: {src}");
        assert_eq!(dof(&e.sketch), dof(&chain.sketch), "{src}");
    }
}

/// A chain of names, closed: each corner threads as it stands, and `close` seals the loop.
#[test]
fn a_loop_of_named_lines_closes() {
    let e = read("a := line\nb := line\nc := line\na -> b -> c -> close\n");
    assert_eq!(e.sketch.points.len(), 3 + STD_POINTS);
    for (x, y) in [("a.p2", "b.p1"), ("b.p2", "c.p1"), ("c.p2", "a.p1")] {
        assert_eq!(ent(&e, x), ent(&e, y), "{x} {y}");
    }
    // declared and named links mixed, the anonymous corner between them the chain's too
    let e = read("b := line\n(a := line) -> b -> (c := line)\n");
    assert_eq!(e.sketch.points.len(), 4 + STD_POINTS);
    assert_eq!(ent(&e, "b.p2"), ent(&e, "c.p1"));
}

/// The point one side names is the corner, and a point both name is one already; the names each
/// declaration was read by go on naming it.
#[test]
fn a_named_end_is_the_corner() {
    let e = read("b := point hint((10, 0))\nl1 := line(hint((0, 0)), b)\nl2 := line\nl1 -> l2\n\
                  fix((3, 4)) l2.p1\n");
    assert_eq!(ent(&e, "l2.p1"), ent(&e, "b"));
    let sk = solved(&e);
    assert_eq!(sk.point_xy(ent(&e, "b").i()), (3.0, 4.0), "`fix … l2.p1` holds the shared point");
    let e = read("b := point\nl1 := line(hint((0, 0)), b)\nl2 := line(b, hint((9, 9)))\n\
                  l1 -> l2\n");
    assert_eq!(e.sketch.points.len(), 3 + STD_POINTS);
}

/// A point is itself by either of its names: `l1.p2` where `l1` names it `b`, and where nobody does.
#[test]
fn a_point_is_one_by_either_name() {
    for src in ["a := point\nb := point\nl1 := line(a, b)\nl2 := line(l1.p2, hint((9, 9)))\n\
                 l1 -> l2\n",
                "l1 := line\nl2 := line(l1.p2)\nl1 -> l2\n"] {
        let e = read(src);
        assert_eq!(e.sketch.points.len(), 3 + STD_POINTS, "{src}");
        assert_eq!(ent(&e, "l1.p2"), ent(&e, "l2.p1"), "{src}");
    }
}

/// An arc a chain of names comes into at its end is left at its start, as one the chain declares
/// is (#528), whether the corner before it is threaded here or by the parser, on either side, and
/// round a loop.
#[test]
fn a_named_arc_is_walked_from_its_end() {
    let pts = "a := point hint((0, 0))\nb := point hint((10, 0))\nd := point hint((20, 10))\n\
               k := arc(center: hint((10, 10)), start: d, end: b)\n";
    for chain in ["l1 := line(a, b)\nl2 := line\nl1 -> k -> l2\n",
                  "l1 := line(a, b)\nl2 := line\nl1 -> k -> tangent l2\n",
                  "l1 := line\nl2 := line(d, hint((30, 10)))\nl1 -> k -> l2\n",
                  "l1 := line(a, b)\nl2 := line\nl1 -> k -> l2 -> close\n",
                  "(l1 := line(a, b)) -> k -> (l2 := line)\n",
                  "(l1 := line) -> k -> (l2 := line(d, hint((30, 10))))\n"] {
        let e = read(&format!("{pts}{chain}"));
        assert_eq!(ent(&e, "l1.p2"), ent(&e, "b"), "{chain}");
        assert_eq!(ent(&e, "l2.p1"), ent(&e, "d"), "{chain}");
        if chain.contains("close") {
            assert_eq!(ent(&e, "l2.p2"), ent(&e, "a"), "{chain}");
        }
        if chain.contains("tangent") {
            let c = e.sketch.user_constraints().into_iter().next().expect("the tangency");
            assert_eq!(c.contact_point(&e.sketch), Some(ent(&e, "d").i()), "{chain}");
        }
    }
    // and one that comes in by its end and is to leave there names two points
    let said = refused(&format!("{pts}l1 := line(a, b)\nl2 := line(b, hint((9, 9)))\n\
                                 l1 -> k -> l2\n"));
    assert!(said.contains("the joint names two points"), "{said}");
}

/// `-> tangent` between names is the regular form at the corner, whatever the two turn out to
/// be: what the chain declaring them says, and never the bare pair.
#[test]
fn a_worded_corner_is_the_at_form() {
    let arc = "k := arc(center: hint((0, 10)), start: hint((0, 0)), end: hint((10, 10)))\n";
    let line = "l := line(hint((-20, 0)), hint((0, 0)))\n";
    for (src, kind) in [
        (format!("{line}{arc}l -> tangent k\n"), CKind::RunsOn),
        (format!("{arc}{line}k -> tangent l\n"), CKind::RunsOn),
        (format!("{line}m := line(hint((0, 0)), hint((9, 1)))\nl -> tangent m\n"),
         CKind::Parallel),
        (format!("{line}m := line(hint((0, 0)), hint((9, 1)))\nl -> equal m\n"),
         CKind::EqualLength),
        // two arcs run on into one another (0.273)
        (format!("{arc}m := arc(center: hint((5, 10)), end: hint((0, 10)))\nk -> tangent m\n"),
         CKind::TangentArcsAt),
    ] {
        let e = read(&src);
        assert_eq!(kinds(&e), vec![kind], "{src}");
        let shared = |e: &Elaborated, a: &str, b: &str| -> EntRef {
            assert_eq!(ent(e, a), ent(e, b), "{src}");
            ent(e, a)
        };
        match src.contains("k -> tangent l") {
            true => shared(&e, "k.end", "l.p1"),
            false if src.contains("-> tangent m") && src.contains("arc(") => shared(&e, "k.end", "m.start"),
            false if src.contains("arc(") => shared(&e, "l.p2", "k.start"),
            false => shared(&e, "l.p2", "m.p1"),
        };
        solved(&e);
    }
}

/// **Two arcs tangent at the corner they meet at** (#952).  Said of them, `a tangent(at: end) b`
/// or `(at: p)` at the point they share, it holds with one arc inside the other as it does with
/// them side by side, each a regular root of one row, and the drawing's seed says which.  Said at
/// a chain's joint, in a chain, between names, or half and half, it is the root of the two the walk
/// runs on through (0.273), from either seed.  Full rank and nothing said twice, either way.
#[test]
fn two_arcs_are_tangent_at_their_corner() {
    let points = |seed: f64| format!(
        "c1 := point hint(({}, 1))\nc2 := point\nfix((10, 0)) c2\nm := point\nfix((0, 0)) m\n\
         s := point hint(({}, 1))\ne := point hint((20, 0.5))\n", 4.5 * seed, 8. * seed);
    let (a, b) = ("arc(center: c1, start: s, end: m)", "arc(center: c2, start: m, end: e, sense: cw)");
    let rest = "radius(4mm) a\nfix(y == 0mm) e\n";
    let mut said = Vec::new();
    for (seed, at) in [(-1., -4.), (1., 4.)] {
        for joint in [
            format!("(a := {a}) -> tangent (b := {b})\n"),
            format!("a := {a}\nb := {b}\na -> tangent b\n"),
            format!("b := {b}\n(a := {a}) -> tangent b\n"),
            format!("a := {a}\na -> tangent (b := {b})\n"),
            format!("a := {a}\nb := {b}\na tangent(at: end) b\n"),
            format!("a := {a}\nb := {b}\na tangent(at: m) b\n"),
        ] {
            // `b` turns the other way, so the walk runs on where it stands beside `a`
            let (kind, at) = match joint.contains("->") {
                true => (CKind::TangentArcsAt, -4.),
                false => (CKind::TangentCirclesAt, at),
            };
            let src = format!("{}{joint}{rest}", points(seed));
            let e = read(&src);
            let touch = e.sketch.user_constraints().into_iter()
                .find(|c| c.kind == kind).unwrap_or_else(|| panic!("{src}"));
            assert_eq!(touch.contact_point(&e.sketch), Some(ent(&e, "m").i()), "at the corner: {src}");
            let mut sk = solved_of(&e.sketch);
            let c = &sk.points[ent(&e, "c1").i()];
            let c = (sk.params[c.x as usize].value, sk.params[c.y as usize].value);
            assert!((c.0 - at).abs() < 1e-9 && c.1.abs() < 1e-9, "{c:?}: {src}");
            let d = gcs_core::diagnose::diagnose(&mut sk, Default::default());
            // the arc's free end alone, and every row counted
            assert_eq!((d.dof, d.numeric_rank, d.shaky), (1, Some(d.structural_rank), 0), "{src}");
            assert_eq!(d.n_redundant, 0, "{src}");
            said.push((seed as i64, sk.params.len()));
        }
    }
    said.dedup();
    assert_eq!(said.len(), 2, "one drawing, however it is written: {said:?}");
}

/// What cannot meet is refused with the cause: two points named, a kind with no ends, an element
/// with itself, two arcs said tangent at an end neither has, and elements of two bodies.
#[test]
fn the_refusals() {
    let said = refused("a := point\nb := point\nl1 := line(hint((0, 0)), a)\n\
                        l2 := line(b, hint((1, 1)))\nl1 -> l2\n");
    assert!(said.contains("the joint names two points: `l1` leaves at `a` and `l2` arrives at `b`"),
        "{said}");
    let said = refused("l := line\nk := circle\nl -> k\n");
    assert!(said.contains("no ends to thread"), "{said}");
    let said = refused("l := line\nl -> l\n");
    assert!(said.contains("meets itself"), "{said}");
    let said = refused("j := arc\nk := arc\nj tangent(at: p1) k\n");
    assert!(said.contains("`tangent` does not relate an arc to an arc"), "{said}");
    let said = refused("component C \
        gives (l: line) { l := line\n fix((1, 1)) l.p1 }\nm := line\nx := C()\n\
                        m -> x.l\n");
    assert!(said.contains("not declared in one body"), "{said}");
    let said = refused("l := line\nl -> nothing\n");
    assert!(said.contains("`nothing`"), "{said}");
}

/// The corner is a statement of its own line, deleted alone, and one under a chain's text is not:
/// no splice takes a link's corner out of it.
#[test]
fn a_corner_is_a_statement() {
    let src = front("l1 := line\nl2 := line\nl1 -> l2\n");
    let prog = prog_of(&src);
    let e = elaborate(&prog);
    let d = edit::remove(&e, &prog, &e.sketch, &[ent(&e, "l2")], &[]);
    let left = elaborate(&prog_of(&d.text));
    assert!(left.ok() && !d.text.contains("->"), "{}", d.text);
    assert_eq!(left.sketch.lines.len(), 1);
}
