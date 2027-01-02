//! **Sets in the notation of sets** (#783, [0.205]): `p in S`, `p not in S`, `boundary(S)`, `or`
//! in a set's body, `some t …: p in X at(…) t`, a distance from what is not in a set and `x at f`,
//! each lowered by the parser to the form it has always read (`syntax::notation`) and marked as
//! written so (`Written::lowered`); what needs the operand's kind read once it is known; the
//! spellings it retires refused naming their replacements; and the notation printed back as it
//! was read.
use gcs_core::library::parse_linked;
use gcs_core::program::elaborate;
use gcs_core::syntax::{parse, write_stmt_to, Lowered, OpArg, Seg, StmtKind, Written};

use crate::common::{refused, text::solved};

/// Two points `c` (the origin) and `e` (30 along `u`) in the front plane, and the line between.
const HEAD: &str = "unit mm\nuse std\nuse std.sets\nuse std.solids (union)\nuse std.motion (turns)\n\
    in std.front {\n  c := point\n  fix((0, 0)) c\n  e := point\n  fix((30, 0)) e\n\
    ax := line(c, e)\n}\n";

/// The relations a text's statements are written as — those in sets' bodies too — in order.
fn written(src: &str) -> Vec<Written> {
    let (prog, errs) = parse(src);
    assert!(errs.is_empty(), "{:?}", errs.iter().map(|e| &e.message).collect::<Vec<_>>());
    fn walk(stmts: &[gcs_core::syntax::Stmt], out: &mut Vec<Written>) {
        for st in stmts {
            match &st.kind {
                StmtKind::Relation(r) => out.extend(r.form.written().cloned()),
                StmtKind::Set(s) => walk(&s.lit.body, out),
                _ => {}
            }
        }
    }
    let mut out = Vec::new();
    walk(&prog.root().body, &mut out);
    out
}

/// The one relation `statement` is, written after `HEAD`.
fn one(statement: &str) -> Written {
    let all = written(&format!("{HEAD}{statement}\n"));
    all.into_iter().last().unwrap_or_else(|| panic!("no relation in `{statement}`"))
}

/// What the parser says of `src`, every message.
fn syntax(src: &str) -> Vec<String> {
    parse(src).1.into_iter().map(|e| e.message).collect()
}

/// `src` is refused by the parser with a message holding `needle`.
fn retired(statement: &str, needle: &str) {
    let said = syntax(&format!("{HEAD}{statement}\n"));
    assert!(said.iter().any(|m| m.contains(needle)), "`{statement}`: {said:?}");
}

#[test]
fn membership_is_lowered_to_the_side_words_and_marked() {
    let w = one("q := point\nq in { p | p distance(<= 5mm) c }");
    assert_eq!((w.word.text.as_str(), w.lowered), ("inside", Lowered::Set));
    let w = one("q := point\nq not in std.sets.Ball(c, r: 5mm)");
    assert_eq!((w.word.text.as_str(), w.lowered), ("outside", Lowered::Set));
    // the boundary: the set's surface, a point on it
    let w = one("ball := std.sets.Ball(c, r: 5mm)\nq := point\nq in boundary(ball)");
    assert_eq!(w.word.text, "coincident");
    assert!(matches!(w.ops[1].path.last(), Some(Seg::Field(f)) if f.text == "surface"), "{:?}", w.ops[1]);
}

#[test]
fn a_face_is_the_face_and_its_side_its_materials() {
    let body = "component Side(a: face) := { p | p in a.side }\n\
        component Patch(a: face) gives (a: point) := { q | q in a }\n";
    let (prog, errs) = parse(&format!("{HEAD}{body}"));
    assert!(errs.is_empty(), "{errs:?}");
    let all: Vec<Written> = prog.components.iter().filter_map(|c| c.set.as_ref())
        .flat_map(|lit| lit.body.iter())
        .filter_map(|st| match &st.kind { StmtKind::Relation(r) => r.form.written().cloned(), _ => None })
        .collect();
    assert_eq!(all.len(), 2, "{all:?}");
    let side = &all[0];
    assert_eq!((side.word.text.as_str(), side.lowered), ("inside", Lowered::Side));
    assert_eq!(side.ops[1].root.text, "a");
    assert!(side.ops[1].path.is_empty(), "`.side` is taken off: {:?}", side.ops[1]);
    assert_eq!(all[1].word.text, "coincident");
}

#[test]
fn a_quantifier_is_the_sweep_it_says() {
    // over an interval written in place, under a motion
    let w = one("f := frame\nf turns(1) ax\nb := { p | p distance(<= 2mm) e }\n\
        s := { p | some t in (0deg, 90deg): p in b at(under: f) t }");
    assert_eq!(w.word.text, "inside");
    let over = w.args.iter().find_map(|a| match a {
        OpArg::Over { key, ends } => Some((key.text.clone(), ends.as_ref().map(|e| (e[0].0.clone(), e[1].0.clone())))),
        _ => None,
    });
    assert_eq!(over, Some(("t".into(), Some(("0deg".into(), "90deg".into())))));
    assert!(w.args.iter().any(|a| matches!(a, OpArg::Named(n, _) if n.text == "under")));
    // the whole roll: no interval, no declared parameter, so no `over`
    let w = one("f := frame\nf turns(1) ax\nb := { p | p distance(<= 2mm) e }\n\
        s := { p | some t: p in b at(under: f) t }");
    assert!(!w.args.iter().any(|a| matches!(a, OpArg::Over { .. })), "{:?}", w.args);
    // a declared parameter's interval
    let w = one("param t: Angle over (0deg, 30deg)\nf := frame\nf turns(1) ax\n\
        b := { p | p distance(<= 2mm) e }\ns := { p | some t: p in b at(under: f) t }");
    assert!(w.args.iter().any(|a| matches!(a, OpArg::Over { key, ends: None } if key.text == "t")));
    // the prism through a face, and what is not in it
    let face = "in std.front {\n  k := circle(center: c) hint(r: 3)\n  radius(3) k\n  sec := face(k)\n}\n";
    let w = one(&format!("{face}s := {{ p | some h: p in sec at(along: n) h }}"));
    assert_eq!((w.word.text.as_str(), w.args.is_empty()), ("inside", true));
    let w = one(&format!("{face}s := {{ p | not some h: p in sec at(along: n) h }}"));
    assert_eq!(w.word.text, "outside");
}

#[test]
fn a_quantifier_hides_nothing_in_scope() {
    let set = "b := { p | p distance(<= 2mm) e }\nf := frame\nf turns(1) ax\n";
    let swept = |v: &str| format!("solid({{ p | some {v} in (0deg, 90deg): p in b at(under: f) {v} }})");
    let refused = |src: String, name: &str| {
        let said = syntax(&format!("{HEAD}{set}{src}\n"));
        assert_eq!(said.len(), 1, "`{src}`: {said:?}");
        assert!(said[0].contains(&format!("`{name}` is declared already")), "`{src}`: {said:?}");
    };
    let read = |src: String| {
        let said = syntax(&format!("{HEAD}{set}{src}\n"));
        assert!(said.is_empty(), "`{src}`: {said:?}");
    };
    // a number, wherever in the file it stands; what is swept; the set's own point
    refused(format!("t := 5mm\ns := {}", swept("t")), "t");
    refused(format!("s := {}\nin std.front {{\n  t := point\n}}", swept("t")), "t");
    refused(format!("s := {}", swept("b")), "b");
    refused(format!("s := {}", swept("p")), "p");
    // a name of the component's body, and a formal of it or of a word
    refused(format!("component K() {{\n  t := 5mm\n  s := {}\n}}", swept("t")), "t");
    refused(format!("component K(t: Length) {{\n  s := {}\n}}", swept("t")), "t");
    refused("x k(t) B := B and { p | some t: p in x at(under: f) t }".into(), "t");
    // what a block's copies are counted by
    refused(format!("repeat 3 as t {{\n  s := {}\n}}", swept("t")), "t");
    // a point quantified over takes a name of its own too, `param` or not
    refused("s := { p | some c in b: p distance(<= 1mm) c }".into(), "c");
    refused("param t: Angle over (0deg, 30deg)\ns := { p | some t in b: p distance(<= 1mm) t }".into(), "t");
    // a fresh name, twice over; a declared parameter; and in a definition's body a constant of the
    // file hidden, as a formal hides it
    read(format!("s := {}\nr := {}", swept("t"), swept("t")));
    read(format!("param t: Angle over (0deg, 30deg)\ns := {}", swept("t")));
    read(format!("t := 5mm\ncomponent K() {{\n  s := {}\n}}", swept("t")));
    read(format!("component K(t: Length) {{\n  o := point\n}}\ns := {}", swept("t")));
    read(format!("s := {}\nk := K(t: 5mm)\nm := k.t", swept("t")));
}

/// A body swept among a set's other statements is refused naming the solid that says it, which
/// builds; and a face's side swept is never read as the face's patch.
#[test]
fn a_body_swept_in_a_larger_set_is_named_as_its_own_solid() {
    let head = format!("{HEAD}o := point\nfix((0, 0, 0)) o\nz := point\nfix((0, 0, 3)) z\n\
        up := line(o, z)\nf := frame\nf turns(1) up\nball := solid(std.sets.Ball(e, r: 2mm))\n\
        in std.front {{\n  k := circle(center: e) hint(r: 3)\n  radius(3) k\n  sec := face(k)\n}}\n");
    for (x, said) in [("ball", "ball"), ("sec.side", "sec")] {
        refused(&format!("{head}s := solid({{ p |\n  \
            some t in (0deg, 90deg): p in {x} at(under: f) t\n  p in std.sets.Ball(o, r: 30mm)\n}})\n"),
            "E040", &format!("what `{said}` occupies over an interval of a roll is a solid of its own"),
            &format!("{x} at(under: f) t"));
    }
    let e = solved(&format!("{head}w := solid({{ p | some t in (0deg, 90deg): p in ball at(under: f) t }})\n\
        s := solid({{ p | p in w; p in std.sets.Ball(o, r: 30mm) }})\n"));
    assert!(e.ok(), "{:?}", e.diags);
}

#[test]
fn a_distance_from_what_is_not_in_a_set_is_its_inside_side() {
    let w = one("heel := std.sets.Ball(c, r: 10mm)\nk := point\nk distance(3mm) { q | q not in heel }");
    assert_eq!((w.word.text.as_str(), w.sel("side").as_deref(), w.lowered.any()), ("distance", Some("inside"), true));
    assert_eq!(w.ops[1].root.text, "heel");
}

#[test]
fn the_retired_spellings_are_refused_naming_their_replacements() {
    retired("ball := std.sets.Ball(c, r: 5mm)\nq := point\nq inside ball", "`p in S`");
    retired("ball := std.sets.Ball(c, r: 5mm)\nq := point\nq outside ball", "`p not in S`");
    retired("ball := std.sets.Ball(c, r: 5mm)\nq := point\nq coincident ball.surface", "`boundary(S)`");
    retired("b := { p | p distance(<= 2mm) e }\nf := frame\ns := solid({ p | p coincident(over t) b })",
            "`some s: p in F at s`");
    retired("f := frame\nq := c in f", "`n := x at f`");
    retired("s := { p | some t in [0deg, 90deg]: p in std.sets.Ball(c, r: 1mm) at t }", "`(a, b)`");
    retired("s := { p | every t in (0deg, 90deg): p in std.sets.Ball(c, r: 1mm) }", "in a claim");
    retired("s := { p | p distance(<= 1mm) c or p distance(<= 1mm) e }", "membership");
    // the retired word and the parentheses it never took are one refusal, not two
    let said = syntax(&format!("{HEAD}ball := std.sets.Ball(c, r: 5mm)\nq := point\nq inside(5mm) ball\n"));
    assert_eq!(said.len(), 1, "{said:?}");
    assert!(said[0].contains("`p in S`") && said[0].contains("`p distance(<= d) S`"), "{said:?}");
    // one solid within another is what holds of every point of it (#783 P3), and the claim word
    // it was is refused naming that
    assert!(syntax(&format!("{HEAD}a := solid(std.sets.Ball(c, r: 2mm))\n\
        b := solid(std.sets.Ball(c, r: 3mm))\nclaim every q in a: q in b\n")).is_empty());
    retired("a := solid(std.sets.Ball(c, r: 2mm))\nb := solid(std.sets.Ball(c, r: 3mm))\n\
        claim a inside b", "`claim every q in a: q in b`");
}

/// The primer writes no set in a retired spelling (#1056): it is what an author writes from, and
/// `{ p | p outside { … } }`, a union before `or`, is refused.  What it shows instead is read.
#[test]
fn the_primer_writes_its_sets_in_the_words_that_parse() {
    let primer = include_str!("../../../docs/solvent-primer.md");
    let words: Vec<&str> = primer.split_whitespace().collect();
    let old: Vec<String> = words.windows(3)
        .filter(|w| w[0].trim_start_matches('`') == "|" && matches!(w[2], "inside" | "outside"))
        .map(|w| w.join(" "))
        .collect();
    assert!(old.is_empty(), "{old:?}");
    let two = "a := solid(std.sets.Ball(c, r: 2mm))\nb := solid(std.sets.Ball(c, r: 3mm))\n";
    assert!(syntax(&format!("{HEAD}{two}body := solid({{ p | p in a or p in b }})\n")).is_empty());
    retired(&format!("{two}body := solid({{ p | p outside {{ q | q not in a; q not in b }} }})"),
            "`p not in S`");
}

#[test]
fn what_the_operand_is_decides_the_rest() {
    let src = |s: &str| format!("{HEAD}{s}\n");
    // a set with no inside: `in` is on it, and nothing is outside it
    let e = solved(&src("ball := std.sets.Sphere(c, r: 10mm)\nk := point hint((5, 1, 0))\nk in ball"));
    let k = crate::common::at(&e, "k");
    assert!(((k[0] * k[0] + k[1] * k[1] + k[2] * k[2]).sqrt() - 10.0).abs() < 1e-6, "{k:?}");
    refused(&src("ball := std.sets.Sphere(c, r: 10mm)\nk := point hint((5, 1, 0))\nk not in ball"),
            "E040", "no inside", "not in");
    // the ordinary distance: outside a region, and refused from a set with no inside
    let e = solved(&src("ball := std.sets.Ball(c, r: 10mm)\nk := point hint((15, 1, 0))\nk distance(3mm) ball"));
    let k = crate::common::at(&e, "k");
    assert!(((k[0] * k[0] + k[1] * k[1] + k[2] * k[2]).sqrt() - 13.0).abs() < 1e-6, "{k:?}");
    refused(&src("ball := std.sets.Sphere(c, r: 10mm)\nk := point hint((15, 1, 0))\nk distance(3mm) ball"),
            "E040", "root either side", "distance(3mm)");
    // the retired spellings the flattener and the elaborator see
    refused(&src("ball := std.sets.Ball(c, r: 10mm)\nk := point hint((5, 1, 0))\nk coincident ball"),
            "E040", "`coincident` against a set is retired", "coincident");
    refused(&src("ball := std.sets.Ball(c, r: 10mm)\nk := point hint((15, 1, 0))\nk distance(3mm, side: outside) ball"),
            "E040", "`side: outside` is retired", "side");
    refused(&src("k := point hint((5, 1, 0))\nk coincident std.top"), "E040", "`k in std.top`", "coincident");
}

#[test]
fn a_union_of_solids_is_the_body_term() {
    let (prog, errs, _) = parse_linked(&format!("{HEAD}a := solid(std.sets.Ball(c, r: 10mm))\n\
        b := solid(std.sets.Ball(e, r: 10mm))\nboth := solid({{ p | p in a or p in b }})\n\
        body := solid(a)\nb union body\n"));
    assert!(errs.is_empty(), "{errs:?}");
    let e = elaborate(&prog);
    assert!(e.ok(), "{:?}", e.errors().map(|d| &d.message).collect::<Vec<_>>());
    let i = |n: &str| crate::common::ent(&e, n).i();
    let volume = |n: &str| gcs_core::brep::props::volume(&e.sketch.exact_solid(i(n)).unwrap().brep);
    assert_eq!(volume("both").to_bits(), volume("body").to_bits());
}

#[test]
fn the_notation_prints_as_it_was_read() {
    for statement in [
        "q in ball",
        "q not in ball",
        "q in boundary(ball)",
        "q distance(3mm) { r | r not in ball }",
    ] {
        let src = format!("{HEAD}ball := std.sets.Ball(c, r: 5mm)\nq := point\n{statement}\n");
        let (prog, errs) = parse(&src);
        assert!(errs.is_empty(), "{errs:?}");
        let st = prog.root().body.last().unwrap();
        let mut out = String::new();
        write_stmt_to(&mut out, &st.kind).unwrap();
        // what is printed reads back as what was read
        let again = format!("{HEAD}ball := std.sets.Ball(c, r: 5mm)\nq := point\n{}\n", out.trim());
        let (back, errs) = parse(&again);
        assert!(errs.is_empty(), "`{out}`: {errs:?}");
        let mut twice = String::new();
        write_stmt_to(&mut twice, &back.root().body.last().unwrap().kind).unwrap();
        assert_eq!(out, twice, "`{statement}`");
        assert_eq!(out.trim(), statement);
    }
    // a face's material side swept is still its side
    let head = format!("{HEAD}f := frame\nf turns(1) ax\nb := solid({{ p | p distance(<= 2mm) e }})\n");
    let swept = "s := { p | some t in (0deg, 90deg): p in b.far.side at(under: f) t }";
    let (prog, errs) = parse(&format!("{head}{swept}\n"));
    assert!(errs.is_empty(), "{errs:?}");
    let mut out = String::new();
    let StmtKind::Set(s) = &prog.root().body.last().unwrap().kind else { panic!("a set") };
    write_stmt_to(&mut out, &s.lit.body[0].kind).unwrap();
    assert_eq!(out.trim(), "some t in (0deg, 90deg): p in b.far.side at(under: f) t");
}
