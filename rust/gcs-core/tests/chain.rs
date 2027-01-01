//! Chains: the prefix and joint sugar (spec §6.6).
//!
//! A chain is a parser addition rather than a change of shape — `horizontal line bottom(b1, b2)
//! tangent arc a(center: c) hint(r: 5) …` desugars into the declarations and relations it is sugar
//! for, each with its own id and a span into the chain's own text.  What is worth testing is
//! therefore the desugaring itself: that a contour written as a chain states *exactly* what the
//! longhand states (held against the shipped `rect_fillets` case), that threading fills the
//! boundary points one side named and refuses what neither did, that every joint is the regular
//! At-form and never the bare pair, and that the edits a chain makes awkward — removing one word
//! of somebody else's line — splice rather than break.

use gcs_core::constraints::CKind;
use gcs_core::diagnose::{diagnose, DiagnoseOptions, State};
use gcs_core::edit;
use gcs_core::examples;
use gcs_core::model::EntRef;
use gcs_core::program::{elaborate, Elaborated};
use gcs_core::syntax::{highlight, Chained, Tint};
use crate::common::{parse, STD_POINTS};

/// The shipped fillet case as it was written *longhand* — the independent witness the chain
/// spelling is held against.
///
/// `rect_fillets.sv` is the chain now, so comparing the case against a chain written here would
/// compare a thing with itself.  What has to be true is that the two *spellings* are one
/// drawing, and that needs both of them: this is the one the language always had.
const RECT_FILLETS_LONGHAND: &str = "\
use std
use std.place (horizontal, vertical)
w := 100
h := 60
r := 10

in std.front {
b1 := point hint((r, 0))
b2 := point hint((w - r, 0))
r1 := point hint((w, r))
r2 := point hint((w, h - r))
t1 := point hint((w - r, h))
t2 := point hint((r, h))
l1 := point hint((0, h - r))
l2 := point hint((0, r))

c_br := point hint((w - r, r))
c_tr := point hint((w - r, h - r))
c_tl := point hint((r, h - r))
c_bl := point

bottom := line(b1, b2)
a_br := arc(center: c_br, start: b2, end: r1) hint(r: r)
right := line(r1, r2)
a_tr := arc(center: c_tr, start: r2, end: t1) hint(r: r)
top := line(t1, t2)
a_tl := arc(center: c_tl, start: t2, end: l1) hint(r: r)
left := line(l1, l2)
a_bl := arc(center: c_bl, start: l2, end: b1) hint(r: r)

horizontal bottom
horizontal top
vertical left
vertical right

bottom -> tangent a_br
a_br -> tangent right
right -> tangent a_tr
a_tr -> tangent top
top -> tangent a_tl
a_tl -> tangent left
left -> tangent a_bl
a_bl -> tangent bottom

a_br equal a_tr
a_tr equal a_tl
a_tl equal a_bl
radius(r) a_bl

l1 distance(w) r2
t1 distance(h) b2

fix((r, r)) c_bl
}
";

/// Five points and a centre, the cast every small chain below is drawn from.
const PTS: &str = "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
p3 := point hint((20, 10))
p4 := point hint((20, 30))
c := point hint((10, 10))
}
";

/// One line, one arc, one line, tangent at both joints — the smallest chain with a threaded
/// element in the middle, and what three of the edit tests below are written against.
const TANGENT_RUN: &str =
    "use std\nin std.front {\n(a := line(p1, p2)) -> tangent (k := arc(center: c) hint(r: 10)) -> tangent (b := line(p3, p4))\n}\n";

/// `src` elaborated, drawn in the front plane (`common::front`).
fn read(src: &str) -> Elaborated {
    read_as(&crate::common::front(src))
}

/// `src` elaborated as written.
fn read_as(src: &str) -> Elaborated {
    let (prog, errs) = parse(src);
    assert!(errs.is_empty(), "does not parse: {errs:?}");
    let e = elaborate(&prog);
    assert!(
        e.ok(),
        "does not elaborate: {:?}",
        e.errors().map(|d| d.message.clone()).collect::<Vec<_>>()
    );
    e
}

/// `src` read with a callout's `at (t, r)`, which a model is refused (`common::presented`).
fn placed(src: &str) -> Elaborated {
    let e = elaborate(&crate::common::presented(&crate::common::front(src)));
    assert!(e.ok(), "{:?}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
    e
}

/// Every error the parser had, for the documents that are supposed to have one.
fn errors(src: &str) -> Vec<String> {
    let (_, errs) = parse(src);
    errs.into_iter().map(|e| e.message).collect()
}

/// A document the parser must refuse, and the words its complaint must carry.  One parse, and
/// the failure prints the document that produced it.
fn refuses(src: &str, needle: &str) {
    let msgs = errors(src);
    assert!(msgs.iter().any(|m| m.contains(needle)), "expected `{needle}`\n{src}\n{msgs:?}");
}

/// The same for a complaint **elaboration** carries.  Which of the two a mistake lands in is not
/// arbitrary: what a word *means* is the kinds of its operands, and a name does not carry its
/// kind until elaboration — so `a equal q` is refused there, and a chain that declared its
/// elements is refused there too, because every statement now goes through one settling.
fn refuses_later(src: &str, needle: &str) {
    let (prog, errs) = parse(src);
    assert!(errs.is_empty(), "it parses: {errs:?}");
    let e = elaborate(&prog);
    let msgs: Vec<String> = e.errors().map(|d| d.message.clone()).collect();
    assert!(msgs.iter().any(|m| m.contains(needle)), "expected `{needle}`\n{src}\n{msgs:?}");
}

/// What a sketch's constraints say, as `io::describe` writes them — which leaves out the hidden
/// unknowns, since a `Param` seed is not something a constraint states.  Statement order is the
/// one thing a chain legitimately changes, so equivalence is a sorted comparison.
fn said(sk: &gcs_core::model::Sketch) -> Vec<String> {
    let mut v: Vec<String> =
        sk.user_constraints().iter().map(|c| gcs_core::io::describe(c)).collect();
    v.sort();
    v
}

/// **The gate.**  The shipped case — a chain — says exactly what the longhand says: same
/// entities at the same indices, the same constraints with the same arguments, and the same
/// drawing once solved.
#[test]
fn the_chain_states_the_longhand() {
    let chained = examples::case("rect_fillets").expect("the shipped case");
    let long = read(RECT_FILLETS_LONGHAND).sketch;
    let mut sk = chained;
    assert_eq!(
        (sk.points.len(), sk.lines.len(), sk.arcs.len()),
        (long.points.len(), long.lines.len(), long.arcs.len()),
        "the chain draws something else"
    );
    assert!(
        examples::source("rect_fillets").expect("its source").contains("-> tangent\n"),
        "the shipped case is supposed to be the chain spelling"
    );
    assert_eq!(said(&sk), said(&long), "the chain states something else");
    let _ = gcs_core::solve::solve(&mut sk, gcs_core::solve::SolveOpts::default());
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!((d.dof, d.status), (0, State::Well), "not the well-constrained contour");
}

/// A joint's point is named by one side and fills the other: the arc between two lines borrows
/// the line ends the chain threads to it.
#[test]
fn threading_fills_the_ends_nobody_wrote() {
    let e = read(&format!("{PTS}{TANGENT_RUN}"));
    let kids = e.sketch.children(EntRef::arc(0));
    assert_eq!(kids[1], EntRef::point(1), "the arc starts where `a` ends");
    assert_eq!(kids[2], EntRef::point(2), "and ends where `b` starts");
    // and both joints are the regular At-form, stated at the ends just threaded
    let ats: Vec<_> = e
        .sketch
        .user_constraints()
        .iter()
        .filter(|c| c.kind == CKind::RunsOn)
        .map(|c| c.contact_point(&e.sketch).unwrap() as u32)
        .collect();
    assert_eq!(ats, [e.sketch.arcs[0].start, e.sketch.arcs[0].end], "one tangency per joint");
}

/// `close` threads the last exit to the first entry, which is what makes a contour a loop.
#[test]
fn close_threads_back_to_the_first_link() {
    let e = read(
        "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
(a := line(p1, p2)) -> (b := line(p2)) -> close
}
",
    );
    let kids = e.sketch.children(EntRef::line(1));
    assert_eq!(kids[0], EntRef::point(1), "b starts where a ends");
    assert_eq!(kids[1], EntRef::point(0), "and closes onto a's start");
}

/// Both sides may name the joint, in agreement; two different names are refused, and a joint
/// neither side names is refused, since an unnamed point has no seed and no statement.
#[test]
fn a_joint_is_named_by_exactly_one_side_or_by_both_in_agreement() {
    let agree = "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
p3 := point hint((5, 10))
(a := line(p1, p2)) -> (b := line(p2, p3))
}
";
    assert!(errors(agree).is_empty(), "{:?}", errors(agree));
    let disagree = "p1 := point hint((0, 0))\np2 := point hint((10, 0))\np3 := point hint((5, 10))\n\
                    p4 := point hint((9, 9))\n(a := line(p1, p2)) -> (b := line(p3, p4))\n";
    refuses(disagree, "names two points");
    // a joint *nobody* names, between two declarations, is minted: the earlier-built side's
    // boundary is an anonymous child with a name, and the other side's slot takes that name
    let nobody = read(
        "\
use std
in std.front {
p1 := point hint((0, 0))
p3 := point hint((20, 10))
c := point hint((5, 5))
(a := line(p1)) -> (k := arc(center: c, end: p3) hint(r: 5))
}
",
    );
    assert_eq!(
        nobody.sketch.children(EntRef::arc(0))[1],
        nobody.sketch.children(EntRef::line(0))[1],
        "the arc starts at the line's minted end"
    );
    // with a name-link on one side it is that link's declaration which names the point (#35)
    let named_side = read("p1 := point hint((0, 0))\np2 := point hint((10, 0))\n\
                           c := point hint((5, 5))\n\
                           k := arc(center: c, start: p1, end: p2) hint(r: 5)\n\
                           (t := line(hint((-9, 9)))) -> tangent k\n");
    assert_eq!(named_side.sketch.arcs[0].start, named_side.sketch.lines[0].p2);
}

/// An open chain's first entry and last exit are not joints, and nothing need name them: an
/// end no marker reaches is an implicit child, minted exactly as `l := line`'s own points are.
#[test]
fn an_open_end_is_an_implicit_child() {
    let e = read(
        "\
use std
in std.front {
p3 := point hint((20, 10))
p4 := point hint((20, 30))
c := point hint((10, 10))
(k := arc(center: c) hint(r: 5)) -> (b := line(p3, p4))
}
",
    );
    let kids = e.sketch.children(EntRef::arc(0));
    assert_eq!(kids[2], EntRef::point(0), "the arc ends where `b` starts");
    assert_eq!(kids[1], EntRef::point(3 + STD_POINTS), "the arc's start is its own, minted as `k.start`");
}

/// **`(l1 := line) -> (l2 := line)` works**: two lines with implicit points, joined at one shared
/// implicit point — three points in all, the middle one both `l1.p2` and `l2.p1`.  And the
/// writeback round-trips: the poses land in `hint(…)` clauses, the shared point is named by
/// its dotted path, and the reparsed text is the same drawing.
#[test]
fn a_corner_of_implicit_points() {
    let e = read("use std\nin std.front {\n(l1 := line) -> (l2 := line)\n}\n");
    let (a, b) = (e.sketch.children(EntRef::line(0)), e.sketch.children(EntRef::line(1)));
    assert_eq!(e.sketch.points.len(), 3 + STD_POINTS, "three points, one shared");
    assert_eq!(a[1], b[0], "l2 starts where l1 ends");
    assert_ne!(a[0], b[1], "and the open ends are their own");

    let out = edit::commit_seeds(&e, &e.sketch, &e.program);
    assert!(out.text.contains("l1.p2"), "the shared point is named by its path:\n{}", out.text);
    let again = read(&out.text);
    assert_eq!(again.sketch.points.len(), 3 + STD_POINTS, "{}", out.text);
    let (a2, b2) = (again.sketch.children(EntRef::line(0)), again.sketch.children(EntRef::line(1)));
    assert_eq!(a2[1], b2[0], "still one corner:\n{}", out.text);
    // and the poses survived: the reparsed sketch starts where the solved one stood
    for i in 0..3 {
        let p = &e.sketch.points[i];
        let q = &again.sketch.points[i];
        let (px, py) = (e.sketch.params[p.x as usize].value, e.sketch.params[p.y as usize].value);
        let (qx, qy) =
            (again.sketch.params[q.x as usize].value, again.sketch.params[q.y as usize].value);
        assert!((px - qx).abs() < 1e-9 && (py - qy).abs() < 1e-9, "point {i} moved:\n{}", out.text);
    }
}

/// The joint vocabulary maps to the regular forms and refuses the rest: two straight runs
/// meeting tangent are collinear (parallel over the shared point), `perpendicular` joins lines
/// only, two arcs touch at the point they share (#952), and a circle has no ends at all.
#[test]
fn the_vocabulary_is_the_regular_forms_or_a_refusal() {
    let e = read(
        "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
p3 := point hint((20, 0))
(a := line(p1, p2)) -> tangent (b := line(p2, p3))
}
",
    );
    assert!(e.sketch.user_constraints().iter().any(|c| c.kind == CKind::Parallel));

    let perp = "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
c := point hint((5, 5))
(k := arc(center: c, start: p1, end: p2) hint(r: 5)) perpendicular (b := line(p2, p1))
}
";
    refuses_later(perp, "does not relate");

    let arcs = "p1 := point hint((0, 0))\np2 := point hint((10, 0))\np3 := point hint((20, 0))\n\
                c := point hint((5, 5))\nd := point hint((15, 5))\n\
                (k := arc(center: c, start: p1, end: p2) hint(r: 5)) -> tangent \
                (m := arc(center: d, start: p2, end: p3) hint(r: 5))\n";
    // two arcs run on into one another there (0.273)
    let e = read(arcs);
    let at: Vec<_> = e.sketch.user_constraints().into_iter()
        .filter(|c| c.kind == CKind::TangentArcsAt).map(|c| c.contact_point(&e.sketch)).collect();
    assert_eq!(at, vec![Some(1)], "the two arcs' tangency is at `p2`");

    let circle = "p1 := point hint((0, 0))\np2 := point hint((10, 0))\nc := point hint((5, 5))\n\
                  (q := circle(center: c) hint(r: 5)) -> (b := line(p1, p2))\n";
    refuses(circle, "no ends");

    let lone = "p1 := point hint((0, 0))\np2 := point hint((10, 0))\n(a := line(p1, p2)) -> tangent close\n";
    refuses(lone, "at least two");
}

/// **An operator between two links is the same operator it is between two names.**  A joint is
/// not a grammar of its own: `equal` is `EqualLength` between lines and `EqualRadius` between
/// arcs, settled by the kinds either way, and the chain contributes only the corner.
#[test]
fn a_binary_constraint_is_an_infix_word() {
    let e = read(
        "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
p3 := point hint((10, 10))
(a := line(p1, p2)) equal (b := line(p2, p3))
}
",
    );
    assert!(e.sketch.user_constraints().iter().any(|c| c.kind == CKind::EqualLength));

    let e = read(
        "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
p3 := point hint((20, 0))
c := point hint((5, 5))
d := point hint((15, 5))
(k := arc(center: c, start: p1, end: p2) hint(r: 5)) -> equal (m := arc(center: d, end: p3) hint(r: 5))
}
",
    );
    assert!(e.sketch.user_constraints().iter().any(|c| c.kind == CKind::EqualRadius));
    // and the joint still threads: m starts where k ends, whatever the joint says about them
    assert_eq!(e.sketch.children(EntRef::arc(1))[1], EntRef::point(1));

    // a word whose operands it does not relate is refused, not guessed at
    let unfit = "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
c := point hint((5, 5))
(a := line(p1, p2)) -> perpendicular (k := arc(center: c, end: p1) hint(r: 5))
}
";
    refuses_later(unfit, "does not relate");
}

/// A prefix on a lone declaration is the smallest chain there is: two statements from one line.
#[test]
fn a_prefix_stands_alone() {
    let e = read("use std\nuse std.place (horizontal)\nin std.front {\np1 := point hint((0, 0))\np2 := point hint((10, 3))\na := horizontal line(p1, p2)\n}\n");
    assert!(e.sketch.user_constraints().iter().any(|c| c.kind == CKind::Level));
}

/// A prefix word carries its own parentheses, and the lookahead reads through them: `distance(1)
/// line l1` is a link prefixed with its length, at the head of a chain and after a marker alike
/// — never a `distance` joint between the links.
#[test]
fn a_parenthesized_prefix_opens_a_link() {
    let e = read("l1 := length(1) line\n");
    let c = e
        .sketch
        .user_constraints()
        .into_iter()
        .find(|c| c.kind == CKind::Distance)
        .expect("the length");
    assert_eq!(e.sketch.points.len(), 2 + STD_POINTS, "both ends minted");
    assert_eq!(gcs_core::io::describe(c), format!("P{} distance(1) P{}", STD_POINTS, STD_POINTS + 1));

    let e = read("use std\nin std.front {\nlength(1) (l1 := line) -> length(2) (l2 := line)\n}\n");
    assert_eq!(
        e.sketch.user_constraints().iter().filter(|c| c.kind == CKind::Distance).count(),
        2,
        "each length binds to its own link"
    );
    assert_eq!(e.sketch.points.len(), 3 + STD_POINTS, "and the corner is still shared");

    // the colouring takes the same step: `length` before an element is the link's prefix,
    // tinted as the relation it states
    let src = "use std\nin std.front {\nlength(1) (l1 := line) -> length(2) (l2 := line)\n}\n";
    let runs = highlight(src);
    let tints: Vec<Tint> = runs
        .iter()
        .filter(|(_, s)| src[s.lo as usize..].starts_with("length"))
        .map(|(t, _)| *t)
        .collect();
    assert_eq!(tints, vec![Tint::Relation, Tint::Relation]);
}

/// The same text parses to the same statements with the same ids, which is what `retext` and a
/// numeric splice rest on.
#[test]
fn reparsing_a_chain_mints_the_same_ids() {
    let src = examples::source("rect_fillets").expect("its source");
    let a = parse(src).0;
    let b = parse(src).0;
    let sig = |p: &gcs_core::syntax::Program| {
        p.stmts()
            .map(|s| (s.id, s.span, std::mem::discriminant(&s.kind)))
            .collect::<Vec<_>>()
    };
    assert_eq!(sig(&a), sig(&b));
    assert!(sig(&a).len() > 30, "the chain expanded into its statements");
}

/// Removing a chain-borne relation is a word splice, not a line deletion: a threaded joint
/// steps down to the bare corner `->` — the weld stays, the claim goes — and a prefix word goes
/// where it stands.  The text still parses, and says one thing less.
#[test]
fn removing_a_chain_relation_splices_a_word() {
    let src = format!("{}{}", PTS.replace("use std\n", "use std\nuse std.place (vertical)\n"),
                      TANGENT_RUN.replace("tangent (b := line", "tangent vertical (b := line"));
    let e = read(&src);
    let tangency = e
        .sketch
        .user_constraints()
        .iter()
        .find(|c| c.kind == CKind::RunsOn)
        .expect("a joint")
        .id;
    let out = edit::remove(&e, &e.program, &e.sketch, &[], &[tangency]);
    assert!(out.refused.is_none(), "{:?}", out.refused);
    assert!(out.text.contains("(a := line(p1, p2)) -> (k := arc"), "{}", out.text);
    let again = read(&out.text);
    assert_eq!(
        again.sketch.user_constraints().iter().filter(|c| c.kind == CKind::RunsOn).count(),
        1,
        "one joint stepped down to a plain corner"
    );

    let level = e
        .sketch
        .user_constraints()
        .iter()
        .find(|c| c.kind == CKind::Level)
        .expect("the prefix")
        .id;
    let out = edit::remove(&e, &e.program, &e.sketch, &[], &[level]);
    assert!(out.text.contains("tangent (b := line(p3, p4))"), "{}", out.text);
    assert!(!read(&out.text).sketch.user_constraints().iter().any(|c| c.kind == CKind::Level));
}

/// Deleting a link would leave a chain no splice can repair, so it is refused with its reason —
/// the same bargain a component member strikes.
#[test]
fn removing_a_link_is_refused() {
    let e = read(&format!("{PTS}{TANGENT_RUN}"));
    let out = edit::remove(&e, &e.program, &e.sketch, &[EntRef::arc(0)], &[]);
    assert!(out.refused.is_some(), "deleting a link went through");
    // and deleting a point a link is threaded through is the same refusal, found transitively
    let out = edit::remove(&e, &e.program, &e.sketch, &[EntRef::point(1)], &[]);
    assert!(out.refused.is_some(), "deleting a threaded point went through");
}

/// A seed written as a literal inside a chain link writes back like any other: six characters of
/// one line, with the chain around them untouched.
#[test]
fn a_chain_seed_writes_back() {
    let e = read(&format!("{PTS}{TANGENT_RUN}"));
    let mut sk = e.sketch.clone();
    let r = sk.own_params(EntRef::arc(0))[0] as usize;
    sk.params[r].value = 12.5;
    let out = edit::commit_seeds(&e, &sk, &e.program);
    assert!(out.text.contains("(k := arc(center: c) hint(r: 12.5)) -> tangent"), "{}", out.text);
}

/// The chain's words are coloured by the parser's own scan, like every other word: joints read
/// as relations, `to` and `close` as structure, and a prefixed element still names itself.
#[test]
fn the_chain_is_coloured() {
    let src = "use std\nuse std.place (vertical)\nin std.front {\n(a := line(p1, p2)) -> tangent vertical (k := arc(center: c) hint(r: 10)) -> close\n}\n";
    let tint = |what: &str| {
        highlight(src)
            .into_iter()
            .find(|(_, s)| src[s.lo as usize..].starts_with(what))
            .map(|(t, _)| t)
    };
    assert_eq!(tint("tangent"), Some(Tint::Relation));
    assert_eq!(tint("vertical"), Some(Tint::Relation));
    assert_eq!(tint("arc"), Some(Tint::Word));
    assert_eq!(tint("k :="), Some(Tint::Def));
    assert_eq!(tint("->"), Some(Tint::Word));
    assert_eq!(tint("close"), Some(Tint::Word));
}

/// **The colouring is the parser's own reading, not a second one.**  A prefix word opens a
/// *link* only when an element keyword follows it; before a bare name it is the prefix operator
/// (`horizontal a`), which declares nothing.  Both questions go through `opens_link`; asked
/// twice, the two copies drifted on exactly this.
#[test]
fn a_prefix_word_is_only_a_prefix_where_the_parser_reads_one() {
    let longhand = "use std\nuse std.place (horizontal)\nin std.front {\na := line(p1, p2)\nhorizontal a\n}\n";
    let e = read(&format!(
        "p1 := point hint((0, 0))\np2 := point hint((10, 3))\n{longhand}"
    ));
    assert!(e.sketch.user_constraints().iter().any(|c| c.kind == CKind::Level));
    // the statement is a relation, so its name colours as one and nothing reads as a chain
    let runs = highlight(longhand);
    let at = |what: &str| {
        runs.iter()
            .find(|(_, s)| longhand[s.lo as usize..].starts_with(what))
            .map(|(t, _)| *t)
    };
    assert_eq!(at("horizontal"), Some(Tint::Relation));

    // and a prefix word before a *name* is the prefix operator it is — `horizontal foo` is a
    // statement about `foo`, refused at elaboration where `foo` turns out to be nothing
    let neither = "use std.place (horizontal)\nhorizontal foo\n";
    assert!(errors(neither).is_empty(), "`horizontal foo` parses: {:?}", errors(neither));
    refuses_later(neither, "`foo`");
    let runs = highlight(neither);
    assert!(
        runs.iter().all(|(_, s)| !neither[s.lo as usize..].starts_with("foo")),
        "`foo` coloured as an element the parser never read"
    );
}

/// A chain of one — a plain declaration — is exactly what it always was: whole-line statements
/// carrying no chain provenance, deletable as lines.
#[test]
fn a_plain_declaration_is_untouched_by_the_sugar() {
    let (prog, errs) = parse("use std\nin std.front {\np1 := point hint((0, 0))\np2 := point hint((10, 0))\na := line(p1, p2)\n}\n");
    assert!(errs.is_empty());
    let marks: Vec<Chained> = prog.root().body.iter().map(|s| s.chained).collect();
    assert_eq!(marks, vec![Chained::No; 3]);
}

/// What the parser recorded about a chain's words is what `edit` splices on, so the provenance
/// is asserted where it is written rather than only through its consequences.
#[test]
fn a_chain_records_how_each_statement_is_spelled() {
    let (prog, errs) = parse(
        "use std\nuse std.place (horizontal)\nin std.front {\nhorizontal (a := line(p1, p2)) -> tangent (k := arc(center: c) hint(r: 5)) -> tangent close\n}\n",
    );
    assert!(errs.is_empty(), "{errs:?}");
    let marks: Vec<Chained> = prog.root().body.iter().map(|s| s.chained).collect();
    assert_eq!(
        marks,
        vec![Chained::Prefix, Chained::Link, Chained::Joint, Chained::Link, Chained::Close]
    );
}

/* -- relation chains: operands that name rather than declare ---------------------------- */

/// **`equal` is polymorphic, and a chain over names states it.**  Between arcs it is a radius,
/// between lines a length, and which one is settled by what the names turn out to be.
#[test]
fn equal_chains_over_names() {
    let e = read(&format!(
        "{PTS}in std.front {{\nd := point hint((30, 10))\n\
         k := arc(center: c, start: p1, end: p2) hint(r: 10)\n\
         m := arc(center: d, start: p2, end: p3) hint(r: 10)\n\
         q := arc(center: d, start: p3, end: p4) hint(r: 10)\n}}\n\
         k equal m equal q\n"
    ));
    let kinds: Vec<CKind> = e.sketch.user_constraints().iter().map(|c| c.kind).collect();
    assert_eq!(
        kinds.iter().filter(|&&k| k == CKind::EqualRadius).count(),
        2,
        "three arcs chained is two statements, not three: {kinds:?}"
    );

    // the same word between lines is the other equality
    let e = read(
        "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
p3 := point hint((10, 9))
a := line(p1, p2)
b := line(p2, p3)
a equal b
}
",
    );
    assert!(e.sketch.user_constraints().iter().any(|c| c.kind == CKind::EqualLength));
}

/// A relation chain does **not** thread.  Arcs have ends, so a chain that welded them would
/// quietly say the two are adjacent as well as the same size — which is not what was written.
#[test]
fn a_relation_chain_threads_nothing() {
    let e = read(&format!(
        "{PTS}in std.front {{\nd := point hint((30, 10))\n\
         k := arc(center: c, start: p1, end: p2) hint(r: 10)\n\
         m := arc(center: d, start: p3, end: p4) hint(r: 10)\n}}\n\
         k equal m\n"
    ));
    // each arc kept the ends it was given: nothing was threaded onto anything
    assert_eq!(e.sketch.children(EntRef::arc(0))[1], EntRef::point(0));
    assert_eq!(e.sketch.children(EntRef::arc(0))[2], EntRef::point(1));
    assert_eq!(e.sketch.children(EntRef::arc(1))[1], EntRef::point(2));
    assert_eq!(e.sketch.children(EntRef::arc(1))[2], EntRef::point(3));
    assert_eq!(e.sketch.user_constraints().iter().filter(|c| c.kind == CKind::Coincident).count(), 0);
}

/// Every binary constraint is an infix word over names too, not just `equal` — the same
/// registry rule the declaring form follows.
#[test]
fn any_binary_word_chains_over_names() {
    let e = read(
        "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
p3 := point hint((0, 9))
p4 := point hint((9, 9))
a := line(p1, p2)
b := line(p3, p4)
a parallel b
}
",
    );
    assert!(e.sketch.user_constraints().iter().any(|c| c.kind == CKind::Parallel));
}

/// **A chain may mix declarations and names**, because the threading of each joint is stated
/// at that joint rather than derived from the shape of the whole line: `(b := line(p2, p3)) equal a`
/// declares one element and relates it to one declared above, and welds nothing.
#[test]
fn a_chain_may_mix_declarations_and_names() {
    let e = read(
        "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
p3 := point hint((10, 9))
a := line(p1, p2)
(b := line(p2, p3)) equal a
}
",
    );
    assert!(e.sketch.user_constraints().iter().any(|c| c.kind == CKind::EqualLength));
    // b kept the ends it was given: the wordless weld would need a `->`
    assert_eq!(e.sketch.children(EntRef::line(1))[0], EntRef::point(1));
    assert_eq!(e.sketch.children(EntRef::line(1))[1], EntRef::point(2));
}

/// **Threading is a statement, not an inference.**  The retired corner word says where the
/// marker is; a marker between two names threads what their declarations say (#35,
/// `tests/threads.rs`); and a loop is a thread, so `close` without one is refused.
#[test]
fn threading_is_written_never_inferred() {
    let base = "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
c := point hint((5, 5))
a := line(p1, p2)
k := arc(center: c, start: p1, end: p2) hint(r: 5)
}
";
    refuses(&format!("{base}a to k\n"), "`to` is retired");
    // `a` ends where the arc does, so the corner is there already and the marker adds nothing
    let (without, with) = (read(base), read(&format!("{base}a -> k\n")));
    assert_eq!(with.sketch.topology_key(), without.sketch.topology_key());
    refuses(
        "p1 := point hint((0, 0))\np2 := point hint((10, 0))\np3 := point hint((5, 9))\n\
         (a := line(p1, p2)) -> (b := line(p2, p3)) equal close\n",
        "a loop is a thread",
    );
    // and the tangency between two names states itself, at the end the drawing already shares
    let e = read(&format!("{base}k tangent a\n"));
    assert!(e.sketch.user_constraints().iter().any(|c| c.kind == CKind::TangentArcLine));
}

/// `equal` between kinds no constraint relates is an error, reported where the kinds become
/// known — which is elaboration, for a chain that declared its elements and for one that only
/// named them alike.
#[test]
fn equal_across_kinds_is_refused_either_way() {
    // declared or named, it is settled in one place now: what a word means is the kinds of its
    // operands, and asking that question twice is what let the two answers drift
    let declared = "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
c := point hint((5, 5))
(a := line(p1, p2)) equal (k := arc(center: c, start: p2, end: p1) hint(r: 5))
}
";
    refuses_later(declared, "does not relate");

    // named: only elaboration knows, so the diagnosis carries it
    let named = "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
c := point hint((5, 5))
a := line(p1, p2)
q := circle(center: c) hint(r: 5)
a equal q
}
";
    let (prog, errs) = parse(named);
    assert!(errs.is_empty(), "it parses: {errs:?}");
    let e = elaborate(&prog);
    assert!(
        e.errors().any(|d| d.message.contains("does not relate")),
        "{:?}",
        e.errors().map(|d| d.message.clone()).collect::<Vec<_>>()
    );
}

/// A name declared *after* the chain that reads it still resolves — which is the whole reason
/// `equal` over names cannot be settled as it parses.
#[test]
fn equal_reads_a_name_declared_further_down() {
    let e = read(
        "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
p3 := point hint((10, 9))
a equal b
a := line(p1, p2)
b := line(p2, p3)
}
",
    );
    assert!(e.sketch.user_constraints().iter().any(|c| c.kind == CKind::EqualLength));
}

/* -- the joint marker: threading stated per joint (spec §6.6) ------------------------------- */

/// **A joint may state several relations**: `-> equal angle(30deg)` is `equal` and `angle`
/// both, between the two links, at the corner the marker threads.  Without a
/// marker the words state their relations and weld nothing.
#[test]
fn a_joint_states_several_relations() {
    let e = read("use std\nin std.front {\n(A := line) -> equal angle(30deg) (B := line)\n}\n");
    let kinds: Vec<CKind> = e.sketch.user_constraints().iter().map(|c| c.kind).collect();
    assert!(kinds.contains(&CKind::EqualLength) && kinds.contains(&CKind::Angle), "{kinds:?}");
    assert_eq!(
        e.sketch.children(EntRef::line(0))[1],
        e.sketch.children(EntRef::line(1))[0],
        "and the corner still welds"
    );

    // between two names, no marker: the relations, and no weld
    let e = read(
        "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
p3 := point hint((10, 8))
p4 := point hint((0, 9))
A := line(p1, p2)
B := line(p3, p4)
A equal angle(30deg) B
}
",
    );
    assert_eq!(e.sketch.points.len(), 4 + STD_POINTS, "no weld between names");
    assert_eq!(e.sketch.user_constraints().len(), 2);

    // and the words are coloured as the relations they are
    let src = "use std\nin std.front {\n(A := line) -> equal angle(30deg) (B := line)\n}\n";
    let tint = |what: &str| {
        highlight(src)
            .into_iter()
            .find(|(_, s)| src[s.lo as usize..].starts_with(what))
            .map(|(t, _)| t)
    };
    assert_eq!(tint("equal"), Some(Tint::Relation));
    assert_eq!(tint("angle"), Some(Tint::Relation));
}

/// **A joint's `->` stands once, before its words** ([0.338], #76).  One after them, alone or as
/// well, is refused once, at that marker, with what to write — around a word, a word with
/// arguments, several, a round, and before `close`; and across a line's end, which the words
/// themselves may still end.
#[test]
fn a_joints_marker_stands_once_before_its_words() {
    let read_errs = |body: &str| {
        let src = format!("use std\nin std.front {{\n{body}\n}}\n");
        let (_, errs) = parse(&src);
        errs.iter().map(|e| (e.span.slice(&src).to_string(), e.message.clone())).collect::<Vec<_>>()
    };
    for (old, new, said) in [
        ("line equal -> line", "line -> equal line", "`-> equal`"),
        ("line -> equal -> line", "line -> equal line", "`-> equal`"),
        ("line -> equal ->\nline", "line -> equal\nline", "`-> equal`"),
        ("line angle(30deg) -> line", "line -> angle(30deg) line", "`-> angle(…)`"),
        ("line -> equal angle(30deg) -> line", "line -> equal angle(30deg) line",
         "`-> equal angle(…)`"),
        ("line -> round(r: 2mm) -> line", "line -> round(r: 2mm) line", "`-> round(…)`"),
        ("line -> (k := round(r: 2mm)) ->\nline", "line -> (k := round(r: 2mm))\nline",
         "`-> round(…)`"),
        ("line -> line -> line -> perpendicular -> close",
         "line -> line -> line -> perpendicular close", "`-> perpendicular`"),
        ("line -> line -> line -> round(r: 2mm) -> close",
         "line -> line -> line -> round(r: 2mm) close", "`-> round(…)`"),
    ] {
        let errs = read_errs(old);
        assert_eq!(errs.len(), 1, "{old}: {errs:?}");
        assert!(errs[0].0 == "->" && errs[0].1.contains(said), "{old}: {errs:?}");
        assert_eq!(read_errs(new), [], "{new}");
    }
}

/// The retired 0.8 list errors saying what to write, the way `to` does.
#[test]
fn the_retired_list_says_what_to_write() {
    let (_, errs) = parse("line A -> (equal, angle(30deg)) line B\n");
    assert!(errs.iter().any(|e| e.message.contains("bare words")), "{errs:?}");
}

/// A marker at the start of the next line is a statement of its own, not the far side of the
/// joint before it: the words and their marker are read on one line.
#[test]
fn a_marker_on_the_next_line_does_not_thread() {
    let (_, errs) = parse("line A equal\n-> line B\n");
    assert!(!errs.is_empty(), "the joint before the break must not pick the marker up");
}

/// A comment standing between two of a joint's words belongs to neither: a word's splice
/// takes only the word and the blanks after it.
#[test]
fn a_comment_between_words_survives_the_splice() {
    let e = read("use std\nin std.front {\n(A := line) -> equal /* keep */ angle(30deg) (B := line)\n}\n");
    let eq = e
        .sketch
        .user_constraints()
        .iter()
        .find(|c| c.kind == CKind::EqualLength)
        .expect("the equality")
        .id;
    let out = edit::remove(&e, &e.program, &e.sketch, &[], &[eq]);
    assert!(out.refused.is_none(), "{:?}", out.refused);
    assert!(out.text.contains("/* keep */"), "{}", out.text);
    read(&out.text);
}

/// A refused word still holds the joint's text: it made no constraint, so no doom can count it,
/// and deleting the sibling's constraint must not compose the whole-joint splice and take the
/// refused word — and its diagnostic — along.
#[test]
fn a_refused_word_holds_its_joint() {
    let src = "c1 := point hint((0, 0))\nc2 := point hint((30, 0))\n\
               (a := arc(center: c1)) -> parallel equal (b := arc(center: c2))\n";
    let (prog, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let e = elaborate(&prog);
    assert!(e.errors().any(|d| d.message.contains("`parallel` does not relate")),
        "two arcs have no direction to be parallel in, which is the point");
    let eq = e
        .sketch
        .user_constraints()
        .iter()
        .find(|c| c.kind == CKind::EqualRadius)
        .expect("the equality")
        .id;
    let out = edit::remove(&e, &prog, &e.sketch, &[], &[eq]);
    assert!(out.refused.is_none(), "{:?}", out.refused);
    assert!(out.text.contains("parallel"), "the refused word stays: {}", out.text);
}

/// What no set of splices can unpick is refused whole: an entity standing as a name link
/// between two doomed joints would be left dangling on a line of its own.
#[test]
fn a_doom_no_splice_can_write_is_refused() {
    let e = read(
        "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
p3 := point hint((10, 8))
p4 := point hint((0, 9))
p5 := point hint((4, 4))
p6 := point hint((9, 9))
A := line(p1, p2)
B := line(p3, p4)
C := line(p5, p6)
A equal B equal C
}
",
    );
    let out = edit::remove(&e, &e.program, &e.sketch, &[EntRef::line(1)], &[]);
    assert!(out.refused.is_some(), "a dangling middle link must refuse: {}", out.text);
}

/// A placement (§13.1) qualifies the line's one relation, wherever it fell among the links;
/// a line stating several relations refuses it rather than guessing which.
#[test]
fn a_placement_names_the_lines_one_relation() {
    let e = placed(&format!(
        "{PTS}B := line(p3, p4)\n(a := line(p1, p2)) angle(30deg) B at (2, 5)\n"));
    let d = e
        .sketch
        .user_constraints()
        .iter()
        .find(|c| c.kind == CKind::Angle)
        .expect("the angle")
        .id;
    assert_eq!(e.sketch.placements.get(&d).copied(), Some((2.0, 5.0)));

    let (_, errs) = parse("A equal angle(30deg) B at (0.5, 10)\n");
    assert!(errs.iter().any(|e| e.message.contains("placement")),
            "several relations leave a placement nothing to name: {errs:?}");
}

/// An unthreaded joint's break takes the trailing clauses with it: a placement qualifies the
/// dimension being deleted, and left standing behind the taken name-link it would dangle.
#[test]
fn a_break_takes_the_trailing_placement_with_it() {
    let e = placed(
        "p1 := point hint((0, 0))\np2 := point hint((10, 0))\np3 := point hint((10, 8))\n\
         p4 := point hint((0, 9))\nB := line(p3, p4)\n\
         (a := line(p1, p2)) angle(30deg) B at (0.5, 10)\n",
    );
    let ang = e
        .sketch
        .user_constraints()
        .iter()
        .find(|c| c.kind == CKind::Angle)
        .expect("the angle")
        .id;
    let out = edit::remove(&e, &e.program, &e.sketch, &[], &[ang]);
    assert!(out.refused.is_none(), "{:?}", out.refused);
    assert!(!out.text.contains("at (0.5"), "the placement goes with its dimension: {}", out.text);
    read(&out.text);
}

/// A doomed word splices out where it stands — the corner and the joint's other statements
/// are left standing.
#[test]
fn removing_one_of_a_joints_words_leaves_the_rest() {
    let e = read("use std\nin std.front {\n(A := line) -> equal angle(30deg) (B := line)\n}\n");
    let angle = e
        .sketch
        .user_constraints()
        .iter()
        .find(|c| c.kind == CKind::Angle)
        .expect("the angle")
        .id;
    let out = edit::remove(&e, &e.program, &e.sketch, &[], &[angle]);
    assert!(out.refused.is_none(), "{:?}", out.refused);
    assert!(!out.text.contains("angle"), "{}", out.text);
    let again = read(&out.text);
    assert!(again.sketch.user_constraints().iter().any(|c| c.kind == CKind::EqualLength));
    assert_eq!(
        again.sketch.children(EntRef::line(0))[1],
        again.sketch.children(EntRef::line(1))[0],
        "the corner survives the word:\n{}",
        out.text
    );

    // and the other word goes the same way, leaving the corner alone
    let e = read("use std\nin std.front {\n(A := line) -> equal angle(30deg) (B := line)\n}\n");
    let eq = e
        .sketch
        .user_constraints()
        .iter()
        .find(|c| c.kind == CKind::EqualLength)
        .expect("the equality")
        .id;
    let out = edit::remove(&e, &e.program, &e.sketch, &[], &[eq]);
    assert!(out.refused.is_none(), "{:?}", out.refused);
    let again = read(&out.text);
    assert!(
        again.sketch.user_constraints().iter().any(|c| c.kind == CKind::Angle),
        "{}",
        out.text
    );
}

/// The whole joint doomed at once falls back to what its only word's doom would be: threaded,
/// the corner stays; unthreaded between two names — an entity deletion dooms every relation
/// naming it — the break is the whole of the line, and the line goes rather than dangling.
#[test]
fn a_joint_doomed_whole_falls_back_to_one_splice() {
    let e = read("use std\nin std.front {\n(A := line) -> equal angle(30deg) (B := line)\n}\n");
    let ids: Vec<u32> = e.sketch.user_constraints().iter().map(|c| c.id).collect();
    let out = edit::remove(&e, &e.program, &e.sketch, &[], &ids);
    assert!(out.refused.is_none(), "{:?}", out.refused);
    let again = read(&out.text);
    assert!(again.sketch.user_constraints().is_empty(), "{}", out.text);
    assert_eq!(
        again.sketch.children(EntRef::line(0))[1],
        again.sketch.children(EntRef::line(1))[0],
        "the corner stands: {}",
        out.text
    );

    let e = read(
        "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
p3 := point hint((10, 8))
p4 := point hint((0, 9))
A := line(p1, p2)
B := line(p3, p4)
A equal angle(30deg) B
}
",
    );
    let out = edit::remove(&e, &e.program, &e.sketch, &[EntRef::line(0)], &[]);
    assert!(out.refused.is_none(), "{:?}", out.refused);
    let again = read(&out.text);
    assert!(again.sketch.user_constraints().is_empty(), "{}", out.text);
    assert_eq!(again.sketch.lines.len(), 1, "the line that held only them goes: {}", out.text);
}

/// **Declared, related, not joined.**  Two lines declared on one line with a right angle
/// between them and no corner: without the marker the word states only the relation, and each
/// line keeps the ends it was given.
#[test]
fn declared_related_not_joined() {
    let e = read(&format!("{PTS}(l1 := line(p1, p2)) perpendicular (l2 := line(p3, p4))\n"));
    assert!(e.sketch.user_constraints().iter().any(|c| c.kind == CKind::Perpendicular));
    assert_eq!(e.sketch.children(EntRef::line(0)), vec![EntRef::point(0), EntRef::point(1)]);
    assert_eq!(e.sketch.children(EntRef::line(1)), vec![EntRef::point(2), EntRef::point(3)]);
}

/// **A corner between a fresh element and an existing one.**  The declared side names the
/// shared point — by the existing element's own child — and the tangency is still the regular
/// At-form, at the end the direction of travel picks, never the bare pair.
#[test]
fn a_corner_onto_existing_geometry() {
    let base = format!(
        "{PTS}k := arc(center: c, start: p1, end: p2) hint(r: 10)\n"
    );
    // a fresh line runs into the arc: tangent at the line's exit, which is the arc's start
    let e = read(&format!("{base}(t := line(p3, k.start)) -> tangent k\n"));
    let c = e
        .sketch
        .user_constraints()
        .into_iter()
        .find(|c| c.kind == CKind::RunsOn)
        .expect("the at-form");
    assert!(format!("{:?}", c.args).contains("p2"), "tangent at the line's exit: {:?}", c.args);

    // and out of the arc the other way: the declared line names where they meet, its entry,
    // so the tangency is stated at that end of it — whatever the name turns out to be
    let e = read(&format!("{base}k -> tangent (t := line(k.end, p3))\n"));
    let c = e
        .sketch
        .user_constraints()
        .into_iter()
        .find(|c| c.kind == CKind::RunsOn)
        .expect("the at-form");
    assert!(format!("{:?}", c.args).contains("p1"), "tangent at the line's entry: {:?}", c.args);
    assert_eq!(c.contact_point(&e.sketch), Some(e.sketch.arcs[0].end as usize));

    // the same corner onto a circle, which has no end to name: the line's end is the contact
    let e = read(&format!(
        "{PTS}q := circle(center: c) hint(r: 10)\nq -> tangent (t := line(p1, p3))\n"
    ));
    assert!(
        e.sketch.user_constraints().iter().any(|c| c.kind == CKind::TangentLineCircleAt),
        "a line leaving a circle tangent is stated at the line's end"
    );

    // a corner whose declared side does not say where they meet is where the named one says
    // it is, in its own declaration (#35)
    let e = read(&format!("{base}(t := line(p3)) -> tangent k\n"));
    assert_eq!(e.sketch.lines.last().unwrap().p2, e.sketch.arcs[0].start);
    let c = e.sketch.user_constraints().into_iter()
        .find(|c| c.kind == CKind::RunsOn)
        .expect("the at-form");
    assert_eq!(c.contact_point(&e.sketch), Some(e.sketch.arcs[0].start as usize));
}

/// **Every threadable pair mints its corner**, whichever side builds first: `thread` names the
/// earlier-built side's boundary (kind order, then statement order) and fills the later side's
/// slot, so the name exists by the time it resolves — an arc before a line takes the fill
/// itself, since lines build first.
#[test]
fn every_threadable_pair_mints_its_corner() {
    // arc -> line: the shared point is the line's minted `l1.p1`, written into the arc's `end`
    let e = read("use std\nin std.front {\nc := point hint((5, 5))\n(k := arc(center: c) hint(r: 5)) -> (l1 := line)\n}\n");
    assert_eq!(
        e.sketch.children(EntRef::arc(0))[2],
        e.sketch.children(EntRef::line(0))[0],
        "the arc ends where the line begins"
    );

    // arc -> arc: same kind, so statement order decides — the second takes the first's `end`
    let e = read(
        "\
use std
in std.front {
c := point hint((5, 5))
d := point hint((15, 5))
(k := arc(center: c) hint(r: 5)) -> (m := arc(center: d) hint(r: 5))
}
",
    );
    assert_eq!(
        e.sketch.children(EntRef::arc(0))[2],
        e.sketch.children(EntRef::arc(1))[1],
        "m starts where k ends"
    );

    // and a loop of nothing but implicit points closes onto the first link's minted entry
    let e = read("use std\nin std.front {\n(a := line) -> (b := line) -> (d := line) -> close\n}\n");
    assert_eq!(e.sketch.points.len(), 3 + STD_POINTS, "a closed triangle of three minted corners");
    assert_eq!(
        e.sketch.children(EntRef::line(2))[1],
        e.sketch.children(EntRef::line(0))[0],
        "the last exit is the first entry"
    );
}

/// Removing an unthreaded joint's relation splices a statement break where the word stood —
/// the two links were never welded, so the line simply comes apart into its statements.
#[test]
fn removing_an_unthreaded_relation_splices_a_break() {
    let e = read(&format!("{PTS}(l1 := line(p1, p2)) perpendicular (l2 := line(p3, p4))\n"));
    let perp = e
        .sketch
        .user_constraints()
        .iter()
        .find(|c| c.kind == CKind::Perpendicular)
        .expect("the relation")
        .id;
    let out = edit::remove(&e, &e.program, &e.sketch, &[], &[perp]);
    assert!(out.refused.is_none(), "{:?}", out.refused);
    let again = read(&out.text);
    assert!(!again.sketch.user_constraints().iter().any(|c| c.kind == CKind::Perpendicular));
    assert_eq!(again.sketch.lines.len(), 2, "both lines survive the break:\n{}", out.text);

    // a relation chain's terminal name goes with its joint, so nothing is left dangling
    let e = read(
        "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
p3 := point hint((10, 9))
p4 := point hint((0, 9))
a := line(p1, p2)
b := line(p2, p3)
d := line(p3, p4)
a equal b equal d
}
",
    );
    let last = e
        .sketch
        .user_constraints()
        .iter()
        .filter(|c| c.kind == CKind::EqualLength)
        .last()
        .expect("the second equality")
        .id;
    let out = edit::remove(&e, &e.program, &e.sketch, &[], &[last]);
    assert!(out.refused.is_none(), "{:?}", out.refused);
    let again = read(&out.text);
    assert_eq!(
        again.sketch.user_constraints().iter().filter(|c| c.kind == CKind::EqualLength).count(),
        1,
        "{}",
        out.text
    );
}

/// In a chain that closes, an unthreaded relation has no splice: a break would re-aim the
/// `close` at another link, so the deletion is refused rather than half-done.
#[test]
fn removing_an_unthreaded_relation_from_a_closed_chain_is_refused() {
    let e = read(
        "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((10, 0))
p3 := point hint((5, 9))
(a := line(p1, p2)) -> (b := line(p2, p3)) equal (d := line(p3, p1)) -> close
}
",
    );
    let eq = e
        .sketch
        .user_constraints()
        .iter()
        .find(|c| c.kind == CKind::EqualLength)
        .expect("the relation")
        .id;
    let out = edit::remove(&e, &e.program, &e.sketch, &[], &[eq]);
    assert!(out.refused.is_some(), "a break inside a closed chain went through");
}

/// **A contour of implicit points seeds as a simple polygon and solves as the figure.**  The
/// constraints of this rectangle are equally satisfied by a collapsed triangle — a zero-length
/// line is "perpendicular" to everything — and seeds that pile a chain's minted corners up (or
/// order them in a self-crossing quad) put the solve in that basin.  `program::scatter` walks
/// the bearing per minted point in creation order, which for a chain is traversal order, and
/// this is the gate that the walk keeps the drawing out of the collapse.
#[test]
fn an_implicit_rectangle_does_not_collapse() {
    let e = read(
        "\
use std
in std.front {
length(1) (l1 := line) -> perpendicular length(2) (l2 := line) -> perpendicular (l3 := line) -> perpendicular (l4 := line) -> close
}
",
    );
    let mut sk = e.sketch.clone();
    let r = gcs_core::solve::solve(&mut sk, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let at = |i: usize| {
        let p = &sk.points[i];
        (sk.params[p.x as usize].value, sk.params[p.y as usize].value)
    };
    let len = |a: (f64, f64), b: (f64, f64)| ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2)).sqrt();
    let corner = |n: &str| at(e.map.ent_named(n).unwrap().i());
    let (a, b, c, d) = (corner("l1.p1"), corner("l1.p2"), corner("l2.p2"), corner("l3.p2"));
    for (p, q, want) in [(a, b, 1.0), (b, c, 2.0), (c, d, 1.0), (d, a, 2.0)] {
        assert!((len(p, q) - want).abs() < 1e-6, "a side is {} not {want}", len(p, q));
    }
}

/* -- the operator form (spec §9.1) ---------------------------------------------------------- */

/// **Every statement is a prefix or an infix operator, and `name(args…)` is retired.**
///
/// `radius(25) c` and `p1 distance(80) p2` — the word, whatever is not one of its two operands
/// in the parentheses, and nothing else.  This is the shape the library already had: every
/// user-facing constraint has one or two entity slots, always first in spec order, with
/// `Symmetric` the single exception the parentheses absorb.
#[test]
fn a_statement_is_a_prefix_or_an_infix_operator() {
    let e = read(
        "\
use std
use std.place (horizontal)
in std.front {
p1 := point hint((0, 0))
p2 := point hint((60, 0))
p3 := point hint((60, 40))
c := point hint((20, 20))
k := circle(center: c) hint(r: 5)
l := line(p1, p2)
m := line(p2, p3)
radius(25) k
p1 distance(80) p2
horizontal l
l perpendicular m
p1 symmetry(m) p3
p1 distance(20, along: v) p3
}
",
    );
    let kinds: Vec<CKind> = e.sketch.user_constraints().iter().map(|c| c.kind).collect();
    for want in [
        CKind::Radius,
        CKind::Distance,
        CKind::Level,
        CKind::Perpendicular,
        CKind::Symmetric,
        CKind::Ordinate,
    ] {
        assert!(kinds.contains(&want), "{want:?} not among {kinds:?}");
    }
    // `symmetry`'s third entity went into the parentheses and came out in the third spec slot
    let sym = e.sketch.user_constraints().into_iter().find(|c| c.kind == CKind::Symmetric).unwrap();
    assert_eq!(gcs_core::io::describe(sym), "P0 symmetry(L1) P2");
}

/// **The fixity does the work** for `horizontal` and `vertical`: of a line prefixed it is a level of
/// its ends, and of a pair of points infixed of the two, each said as it was written.
#[test]
fn one_word_two_definitions_by_fixity() {
    let e = read(
        "\
use std
use std.place (horizontal)
in std.front {
p1 := point hint((0, 0))
p2 := point hint((60, 3))
l := line(p1, p2)
horizontal l
p1 horizontal p2
}
",
    );
    assert!(e.sketch.user_constraints().iter().all(|c| c.kind == CKind::Level));
    assert_eq!(crate::common::said(&e), ["horizontal l", "p1 horizontal p2"]);
}

/// `distance` before a line is sugar for the distance between its own ends, and states exactly
/// what naming them would.
#[test]
fn a_prefix_distance_is_the_distance_between_the_ends() {
    let a = read("use std\nin std.front {\np1 := point hint((0, 0))\np2 := point hint((6, 0))\nl := line(p1, p2)\nlength(6) l\n}\n");
    let b = read(
        "\
use std
in std.front {
p1 := point hint((0, 0))
p2 := point hint((6, 0))
l := line(p1, p2)
l.p1 distance(6) l.p2
}
",
    );
    assert_eq!(
        gcs_core::io::describe(a.sketch.user_constraints()[0]),
        gcs_core::io::describe(b.sketch.user_constraints()[0]),
    );
}

/// **`coincident` is many constraints and one word**, told apart by the operands' kinds — including
/// a name that comes from a component, which is the case deferred settling exists for.
#[test]
fn coincident_resolves_across_every_kind_it_reaches() {
    let src = "\
use std
component Holder() {
  hub := point
  fix((0, 0)) hub
  o := point hint((0, 0))
  fix((0, 0)) o
  k := circle(center: o) hint(r: 20)
  radius(20) k
}
in std.front {
g := Holder()
p := point hint((20, 0))
p coincident g.k
q := point hint((5, 0))
r := point hint((30, 0))
l := line(q, r)
s := point hint((10, 1))
s coincident l
}
";
    let e = read(src);
    let kinds: Vec<CKind> = e.sketch.user_constraints().iter().map(|c| c.kind).collect();
    assert!(kinds.contains(&CKind::PointOnCircle), "a name from a component: {kinds:?}");
    assert!(kinds.contains(&CKind::PointOnLine));
}

/// Round-trip: parse → print → parse gives the same statements.
#[test]
fn the_operator_form_round_trips() {
    for key in ["rect_fillets", "truss", "pythagoras", "altitudes"] {
        let src = examples::source(key).expect("its source");
        let a = read(src);
        let mut p = gcs_core::program::to_program(&a.sketch);
        let text = gcs_core::syntax::render_flat(&mut p).unwrap().to_string();
        let b = read_as(&text);
        assert_eq!(
            gcs_core::io::dumps(&a.sketch, Some(1)),
            gcs_core::io::dumps(&b.sketch, Some(1)),
            "{key} did not come back the same:\n{text}"
        );
        // a pin is `==` in a relation's parentheses; outside a `fix` none of these has one
        let calls = text.lines().filter(|l| !l.starts_with("fix(")).any(|l| l.contains("=="));
        assert!(!calls, "no statement is written as a call: {text}");
    }
}

/// **No document, fixture or example writes a constraint as a call.**  The acceptance criterion,
/// as a test: a `name(` at the head of a statement is the retired form.
#[test]
fn no_document_writes_a_call() {
    for (_, key, _) in gcs_core::examples::CASES {
        let Some(src) = examples::source(key) else { continue };
        for (n, line) in src.lines().enumerate() {
            let code = line.split("//").next().unwrap_or("").trim();
            // the retired *names*, and every word that is infix-only opening a call — a
            // prefix operator's own parentheses (`radius(r) a_bl`) look like one and are not
            for w in [
                "point_on_", "equal_length", "equal_radius", "tangent_", "horizontal_points",
                "vertical_points", "horizontal_distance", "vertical_distance",
                "parallel_distance", "point_line_distance", "annular_distance", "symmetric(",
                "angle(", "parallel(", "perpendicular(", "coincident(", "midpoint(",
                "symmetry(", "equal(", "on(", "curvature(", "tangent(", "ground(",
                "horizontal(", "vertical(",
            ] {
                assert!(!code.starts_with(w), "{key}:{}: a call — {line}", n + 1);
            }
        }
    }
}

/// **A prefix word carrying its own number opens a chain, exactly as a bare one does.**
///
/// `base := radius(25) circle(center: o)` is the prefix form of a dimension (spec §9.1), and the
/// only thing between it and `l := horizontal line(a, b)` is the parentheses.  The chain lookahead
/// read the token at `i + 1`, found `(` rather than the element keyword, and opened no link — so
/// the statement fell to `relation()`, whose `refr()` swallowed the keyword `circle` as an
/// operand and reported "no such entity: 'circle'".  The *same* form parsed perfectly well as a
/// later link, where `link` reads the arguments itself, which is the tell: one grammar was being
/// asked two questions.  Both spellings state the same two things here, in both positions.
#[test]
fn a_parenthesised_prefix_opens_a_chain() {
    let leading = read("use std\nin std.front {\no := point hint((0, 0))\nbase := radius(25) circle(center: o)\n}\n");
    let kinds = |e: &Elaborated| -> Vec<CKind> {
        e.sketch.user_constraints().iter().map(|c| c.kind).collect()
    };
    assert_eq!(kinds(&leading), vec![CKind::Radius], "the leading link states its radius");
    assert_eq!(leading.sketch.circles.len(), 1, "and declares the circle it stands before");

    // the same word, one link along: what already worked, and what the leading link now matches
    let later = read(&format!(
        "{PTS}{}",
        TANGENT_RUN.replace("tangent (k := arc", "tangent radius(10) (k := arc")
    ));
    assert!(kinds(&later).contains(&CKind::Radius), "and so does the same word mid-chain");
}

/// **A slot is named where it is written, and the name is kept** (spec §4.3, §9.1).
///
/// `t == 0.4` and `hint(t: 0.4)` are the same number read the same way — a pin is one a solve may
/// not revise and a seed is where it begins — so an operator carries one `OpArg::Slot` for both,
/// holding the key the writer used and the ordinary `syntax::Arg` the elaborator wants.  Three
/// things went wrong when that key and that text were thrown away, and they are the three checked
/// here: a pin written as an *expression* kept only the parsed value, and `value_text` returns
/// none for an expression, so `t == t0` inside a component pinned the contact at 0 with no
/// diagnostic anywhere; a key naming no slot at all was accepted and quietly filled whichever
/// `Param` slot the settled kind had; and the printer guessed the name `t`, which is right on a
/// spline and wrong on a curve, so it disagreed with `operator_text` about the same statement.
///
/// The printed name is therefore stated over a **curve**, whose slot is `u`: on a spline the
/// guess and the truth are the same string, so a spline can witness nothing here.
#[test]
fn a_slot_keeps_the_name_and_the_number_it_was_written_with() {
    // a pin written over a component's parameters, settled by `flatten` and *pinned* — the spline
    // its body draws placed by no row, which the promise refuses (#562) and this reads past
    let e = crate::common::read_past_promise(&format!(
        "use std\ncomponent C(f: plane, t0: Scalar) {{\n{}  a coincident(t == t0) s\n}}\nc := C(std.front, t0: 0.25)\n",
        SPLINE.trim_start_matches("use std\n").replace("in std.front", "in f").replace('\n', "\n  ").trim_end_matches(' ')
    ));
    let cs = e.sketch.user_constraints();
    let c = cs.iter().find(|c| c.kind == CKind::PointOnSpline).expect("the contact");
    let gcs_core::constraints::Arg::Param(i) = c.args[2] else { panic!("a Param slot: {c:?}") };
    let p = &e.sketch.params[i as usize];
    assert!((p.value - 0.25).abs() < 1e-12, "the pin is what was written, not 0: {}", p.value);
    assert!(p.fixed, "and it is still a pin");

    // a key the kind has no slot for is a typo, not something to fill the first slot with —
    // reported on the key, which is what it is about, and in the word the writer typed
    refuses_later(&format!("{SPLINE}a coincident s hint(bogus: 0.4)\n"), "`coincident` has no slot `bogus`");
    // and a slot is given once: the second went nowhere (issue #112)
    for twice in ["a coincident(t == 0.4) s hint(t: 0.3)", "a coincident(t == 0.4, t == 0.5) s"] {
        refuses_later(&format!("{SPLINE}{twice}\n"), "`t` is given twice");
    }

    // and the printer writes the name that was written, off the key and never off the kind: the
    // retired hard-code printed `hint(t: …)` for a statement that said `u`, when a curve's slot
    // was still called that (issue #47, item 6 made every contact's `t`)
    for stated in ["p coincident flank hint(t: 20)", "p coincident(t == 20) flank"] {
        let src = format!("{CURVE}{stated}\n");
        let (prog, errs) = parse(&src);
        assert!(errs.is_empty(), "{stated} parses: {errs:?}");
        let mut text = String::new();
        gcs_core::syntax::write_stmt_to(&mut text, &prog.root().body.last().unwrap().kind).unwrap();
        assert!(text.contains(stated), "{stated} did not print back:\n{text}");
    }
}

/// A spline and a point beside it, for the statements above that need an owned slot called `t`.
const SPLINE: &str = "\
use std
in std.front {
s0 := point hint((0, 0))
s1 := point hint((20, 10))
s2 := point hint((40, 10))
s3 := point hint((60, 0))
s := spline(s0, s1, s2, s3)
a := point hint((30, 8))
}
";

/// The same, for a curve family written in the document — whose slot is called `u`.
const CURVE: &str = "\
use std
component Involute(c: circle, phase: Angle, u: Angle) {
  p := point(x: c.center.x + c.r * (cos(u + phase) + u / 1rad * sin(u + phase)), y: c.center.y + c.r * (sin(u + phase) - u / 1rad * cos(u + phase)))
}
in std.front {
o := point hint((0, 0))
base := circle(center: o) hint(r: 20)
}
flank := trace(Involute(base, phase: 0).p over u in (0, 60))
in std.front {
p := point hint((40, 40))
}
";

/// **One table says which regular tangency a contact means** (#5): `constraints::tangency_at`,
/// asked by the chain's joints and — through the registry's `tangencyAt` — by the app's Tangent
/// button.  An arc's own end is read first, then a line's (against a circle or an arc's rim, so
/// a line end held on an arc's rim is no double root either); two lines are collinear; two
/// round things touch at an arc's end (#952).  The `at:` word always names an end of the operand written
/// first, and every entry settles, through `infix_op`, to the kind whose words take it.
#[test]
fn one_table_names_the_regular_tangency() {
    use gcs_core::constraints::{tangency_at, TangentAt, Touch};
    use gcs_core::json::Json;
    use gcs_core::model::EntKind::{self, Arc, Circle, Line, Spline};
    let side = |k: EntKind, end: Option<&str>| Touch {
        kind: Some(k),
        end: end.map(|w| {
            let e = k.ends().unwrap();
            [e.entry, e.exit].into_iter().find(|&e| k.end_name(e) == Some(w)).unwrap()
        }),
    };
    let form = |a: Touch, b: Touch| {
        tangency_at(a, b).map(|t| (t.kind(a.kind.unwrap(), b.kind.unwrap()).unwrap(), t.swap, t.at))
    };
    // a line into an arc's start: the arc's end names it, the arc written first
    assert_eq!(
        form(side(Line, Some("p2")), side(Arc, Some("start"))),
        Some((CKind::TangentArcLine, true, Some("start")))
    );
    assert_eq!(
        form(side(Arc, Some("end")), side(Line, Some("p1"))),
        Some((CKind::TangentArcLine, false, Some("end")))
    );
    // a line's end on a rim: the line's end names it
    for round in [Circle, Arc] {
        assert_eq!(
            form(side(Line, Some("p1")), side(round, None)),
            Some((CKind::TangentLineCircleAt, false, Some("p1")))
        );
        assert_eq!(
            form(side(round, None), side(Line, Some("p2"))),
            Some((CKind::TangentLineCircleAt, true, Some("p2")))
        );
    }
    assert_eq!(
        tangency_at(side(Line, Some("p2")), side(Line, Some("p1"))),
        Some(TangentAt { word: "parallel", swap: false, at: None })
    );
    // two round things at an arc's end, the first's where both have one there
    assert_eq!(
        form(side(Arc, Some("end")), side(Arc, Some("start"))),
        Some((CKind::TangentCirclesAt, false, Some("end")))
    );
    assert_eq!(
        form(side(Circle, None), side(Arc, Some("start"))),
        Some((CKind::TangentCirclesAt, true, Some("start")))
    );
    // no regular form: a rim against a rim, a spline (its contact owns a parameter, a form of its
    // own)
    assert_eq!(tangency_at(side(Arc, None), side(Circle, None)), None);
    assert_eq!(tangency_at(side(Line, None), side(Circle, None)), None);
    assert_eq!(tangency_at(side(Line, Some("p1")), side(Spline, None)), None);
    // a side not known yet takes the form its declared neighbour names
    let unknown = Touch { kind: None, end: None };
    assert_eq!(
        tangency_at(side(Arc, Some("end")), unknown),
        Some(TangentAt { word: "tangent", swap: false, at: Some("end") })
    );
    assert_eq!(
        tangency_at(unknown, side(Line, Some("p1"))),
        Some(TangentAt { word: "tangent", swap: true, at: Some("p1") })
    );

    // and the registry publishes exactly these entries, by word, for a front end to ask
    let reg = gcs_core::report::registry_json();
    let entries = reg.get("tangencyAt").expect("published").arr();
    // a word of an entry, `None` where it is null
    fn word<'a>(t: &'a Json, k: &str) -> Option<&'a str> {
        t.get(k).filter(|j| matches!(j, Json::Str(_))).map(Json::as_str)
    }
    let find = |a: &str, ae: Option<&str>, b: &str, be: Option<&str>| {
        entries
            .iter()
            .find(|t| {
                word(t, "a") == Some(a)
                    && word(t, "aEnd") == ae
                    && word(t, "b") == Some(b)
                    && word(t, "bEnd") == be
            })
            .map(|t| (word(t, "type").unwrap(), word(t, "at")))
    };
    assert_eq!(
        find("arc", Some("start"), "line", Some("p1")),
        Some(("TangentArcLine", Some("start")))
    );
    assert_eq!(
        find("line", Some("p2"), "circle", None),
        Some(("TangentLineCircleAt", Some("p2")))
    );
    assert_eq!(
        find("arc", None, "line", Some("p1")),
        Some(("TangentLineCircleAt", Some("p1")))
    );
    assert_eq!(
        find("arc", Some("end"), "arc", Some("start")),
        Some(("TangentCirclesAt", Some("end")))
    );
    assert_eq!(find("arc", None, "circle", None), None);
    // every entry's selector is one its kind's `at` slot takes, a word of it or — where the slot is
    // a point — the end it names of the side written first
    for t in entries {
        let kind = CKind::from_name(word(t, "type").unwrap()).unwrap();
        if let Some(w) = word(t, "at") {
            let slot = kind.spec().iter().position(|(n, _)| *n == "at").unwrap();
            let first = if t.get("swap").unwrap().as_bool() { "b" } else { "a" };
            let ends = EntKind::parse(word(t, first).unwrap()).unwrap().fields();
            let takes = match kind.words(slot) {
                Some(words) => words.contains(&w),
                None => kind.spec()[slot].1 == gcs_core::constraints::SpecKind::Point
                    && ends.iter().any(|(n, _)| *n == w),
            };
            assert!(takes, "{kind:?} at: {w}");
        }
    }
}

/// **A link in parentheses may name nothing** (#952, [0.219]): `(line(a, b))` is the bare link, as
/// `(ab := line(a, b))` is the named one — between plain corners and between corner rounds alike —
/// where it was read as a number, "unknown function `line`".
#[test]
fn a_link_in_parentheses_may_name_nothing() {
    let corners = "use std\nin std.front {\n\
        c0 := point\nc1 := point\nc2 := point\nc3 := point\n\
        fix((0, 0)) c0\nfix((10, 0)) c1\nfix((10, 10)) c2\nfix((0, 10)) c3\n";
    for (chain, bare) in [
        ("pk := (line(c0, c1)) -> (line(c1, c2)) -> (line(c2, c3)) -> (line(c3, c0)) -> close",
         "pk := line(c0, c1) -> line(c1, c2) -> line(c2, c3) -> line(c3, c0) -> close"),
        ("pk := (line(c0, c1)) -> round(r: 4mm) (line(c1, c2)) -> round(r: 4mm) \
          (line(c2, c3)) -> (line(c3, c0)) -> close",
         "pk := line(c0, c1) -> round(r: 4mm) line(c1, c2) -> round(r: 4mm) line(c2, c3) -> \
          line(c3, c0) -> close"),
    ] {
        let a = read_as(&format!("unit mm\n{corners}{chain}\n}}\n"));
        let b = read_as(&format!("unit mm\n{corners}{bare}\n}}\n"));
        assert_eq!(said(&a.sketch), said(&b.sketch), "{chain}");
        assert_eq!((a.sketch.lines.len(), a.sketch.arcs.len(), a.sketch.faces.len()),
                   (b.sketch.lines.len(), b.sketch.arcs.len(), b.sketch.faces.len()), "{chain}");
    }
}
