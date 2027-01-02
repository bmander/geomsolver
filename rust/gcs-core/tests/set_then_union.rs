//! **A body's own set is made first, and what is in `union` with it added to that** (#1929):
//! `boss union body`, `body := solid({ q | q in a; q in b })`, is `(a ∩ b) ∪ boss`, whichever member
//! is written first and wherever the statement stands.  What cuts the body or is kept in common with
//! it by a statement acts on both, as on any body (§6.9).  Every number here is a sum of boxes.
use gcs_core::model::{objects, SolidDef};
use gcs_core::program::{elaborate, Elaborated};
use gcs_core::solid::{carrier::carrier, ApproximationPolicy::Report};
use gcs_core::syntax::BodyWord;

use crate::common::{ent, read, text::solved};
use crate::through_rounds::built;

/// `a` a plate 20 square from 0 to 5, `b` a bar 16 wide right across it, `c` a post 4 square through
/// both, `boss` a plate of `a`'s outline from 4 to 9, and `low` what lies below 4.5.
const DRAWN: &str = "unit mm\nuse std\nuse std.solids (cut, union, common)\nuse std.sets\n\
    use std.rounds (round)\nin std.top {\n\
    p := step(u: -10mm, v: -10mm) (pa := line) -> step(u: 10mm) (pb := line) ->\n\
    step(v: 10mm) (pc := line) -> step(u: -10mm) (pd := line) -> close\n\
    s := step(u: -8mm, v: -20mm) (sa := line) -> step(u: 8mm) (sb := line) ->\n\
    step(v: 20mm) (sc := line) -> step(u: -8mm) (sd := line) -> close\n\
    t := step(u: -2mm, v: -2mm) (ta := line) -> step(u: 2mm) (tb := line) ->\n\
    step(v: 2mm) (tc := line) -> step(u: -2mm) (td := line) -> close\n}\n\
    construction a := solid(std.solids.Prism(face(p), from: 0mm, to: 5mm))\n\
    construction b := solid(std.solids.Prism(face(s), from: -30mm, to: 30mm))\n\
    construction c := solid(std.solids.Prism(face(t), from: -30mm, to: 30mm))\n\
    low := std.sets.HalfSpace(std.origin, std.z, d: 4.5mm)\n";
const BOSS: &str = "boss := solid(std.solids.Prism(face(p), from: 4mm, to: 9mm))\n";
const SLOT: &str = "construction slot := solid(std.solids.Through(face(s)))\n";

/// The boss, and what it shares with `a` within `b`.
const ADDED: f64 = 2000.0;
const SHARED: f64 = 320.0;

/// Every order of `of`.
fn orders<'a>(of: &[&'a str]) -> Vec<Vec<&'a str>> {
    if of.len() < 2 {
        return vec![of.to_vec()];
    }
    (0..of.len()).flat_map(|k| {
        let mut rest = of.to_vec();
        let first = rest.remove(k);
        orders(&rest).into_iter().map(move |o| std::iter::once(first).chain(o).collect())
    }).collect()
}

fn set(terms: &[&str]) -> String { format!("body := solid({{ q | {} }})\n", terms.join("; ")) }

/// `body` of `text`, by its exact boundary and by its evaluation, `want`.
fn holds(text: &str, want: f64) -> Elaborated {
    let e = solved(text);
    let v = built(&e, "body");
    assert!((v - want).abs() < 1e-6 * want, "{v} against {want}\n{text}");
    let v = e.sketch.evaluated_solid(ent(&e, "body").i(), Report).unwrap().volume();
    assert!((v - want).abs() < 1e-6 * want, "{v} evaluated against {want}\n{text}");
    e
}

/// `body` the set of `terms` in every order, `said` its statements, each way round beside it.
fn every_way(before: &str, terms: &[&str], said: &[&str], want: f64) {
    for terms in orders(terms) {
        for said in orders(said) {
            for k in [0, said.len()] {
                holds(&format!("{DRAWN}{BOSS}{before}{}{}{}", said[..k].concat(), set(&terms), said[k..].concat()), want);
            }
        }
    }
}

const PUT: &str = "boss union body\n";

/// The issue's document, in both orders of its members.
#[test]
fn a_union_is_added_to_the_body_its_set_makes() {
    every_way("", &["q in a", "q in b"], &[PUT], 1600.0 + ADDED - SHARED);
}

/// Kept within `a`, a member of an `or` with no end of its own is ended by it (#1935), and the boss is
/// added to what the set so makes; kept in common with `a` by a statement, the boss is within it too.
#[test]
fn a_union_is_added_to_a_set_whose_or_has_a_member_with_no_end() {
    let block = "construction block := solid(std.solids.Prism(face(p), from: -2mm, to: 3mm))\n";
    let before = format!("{SLOT}{block}");
    for or in ["q in slot or q in block", "q in block or q in slot"] {
        every_way(&before, &[or, "q in a"], &[PUT], 1840.0 + ADDED - SHARED);
        every_way(&before, &[or], &[PUT, "a common body\n"], 1840.0 + 400.0 - SHARED);
    }
}

/// A member kept out, one of several (`or`), one with no end, a set of no solid, and three of them.
#[test]
fn whatever_its_members_say() {
    every_way("", &["q in a", "q not in b"], &[PUT], 400.0 + ADDED - 80.0);
    every_way("", &["q in a", "q in low"], &[PUT], 1800.0 + ADDED - 200.0);
    every_way(SLOT, &["q in a", "q in slot"], &[PUT], 1600.0 + ADDED - SHARED);
    every_way(SLOT, &["q in a", "q not in slot"], &[PUT], 400.0 + ADDED - 80.0);
    // the post is put back where the boss stands: 16 by 4 are left out of it below
    every_way("", &["q in a", "q in b", "q not in c"], &[PUT], 1600.0 - 64.0 + ADDED - SHARED);
    // `a or c` within `b`: the post's 55 mm past the plate, of which the boss holds 4
    every_way("", &["q in a or q in c", "q in b"], &[PUT], 1600.0 + 16.0 * 55.0 + ADDED - SHARED - 16.0 * 4.0);
    every_way("", &["q in c or q in a", "q in b"], &[PUT], 1600.0 + 16.0 * 55.0 + ADDED - SHARED - 16.0 * 4.0);
}

/// What a statement cuts from the body, or keeps in common with it, acts on what its set makes and on
/// what is put on it, in any order of them; a tool through everything goes through both.
#[test]
fn a_cut_and_a_common_act_on_both() {
    let (made, post) = (1600.0 + ADDED - SHARED, 16.0 * 9.0);
    every_way("", &["q in a", "q in b"], &[PUT, "c cut body\n"], made - post);
    every_way("", &["q in a", "q in b"], &[PUT, "c common body\n"], post);
    let hole = "construction hole := solid(std.solids.Through(face(t)))\n";
    every_way(hole, &["q in a", "q in b"], &[PUT, "hole cut body\n"], made - post);
    every_way(&format!("{hole}{SLOT}"), &["q in a", "q in slot"], &[PUT, "hole cut body\n"], made - post);
}

/// A member a statement says again is the statement's as well, so it acts on the boss too.
#[test]
fn a_member_said_again_by_a_statement_acts_as_it_says() {
    every_way("", &["q in a", "q in b"], &[PUT, "b common body\n"], 16.0 * 20.0 * 9.0);
    every_way("", &["q in a", "q in b"], &[PUT, "a common body\n"], 1600.0 + 400.0 - SHARED);
    every_way("", &["q in a", "q not in c"], &[PUT, "c cut body\n"], 3600.0 - 16.0 * 9.0);
    every_way("", &["q in a", "q in b"], &[PUT, "a union body\n"], 3600.0);
    every_way("", &["q in a or q in c", "q in b"], &[PUT, "a union body\n"], 3600.0 + 16.0 * 51.0);
}

/// A set that holds such a body, with a boss of its own; and a body of it, written `solid(made)`.
#[test]
fn a_set_over_such_a_body_reads_it_made() {
    let top = "top := solid(std.solids.Prism(face(p), from: 8mm, to: 12mm))\n";
    let made = |t: &[&str]| format!("{top}made := solid({{ q | {} }})\nboss union made\n", t.join("; "));
    for t in orders(&["q in a", "q in b"]) {
        // made and kept within `b` is 16 by 20 by 9, and the top holds the last of it
        every_way(&made(&t), &["q in made", "q in b"], &["top union body\n"], 2880.0 + 1600.0 - 320.0);
        holds(&format!("{DRAWN}{BOSS}{}body := solid(made)\ntop union body\n", made(&t)), 3280.0 + 1600.0 - 400.0);
        holds(&format!("{DRAWN}{BOSS}{}body := solid({{ q | q in made }})\ntop union body\n", made(&t)), 3280.0 + 1600.0 - 400.0);
    }
}

/// **The body rule is as it was where the members are statements'**: unions first, then cuts and
/// commons, whatever order they stand in.
#[test]
fn a_body_of_statements_keeps_the_body_rule() {
    for body in ["body := solid(a)\n", "body := solid({ q | q in a })\n", "body := solid()\na union body\n"] {
        for said in orders(&[PUT, "b common body\n", "c cut body\n"]) {
            holds(&format!("{DRAWN}{BOSS}{body}{}", said.concat()), (320.0 - 16.0) * 9.0);
        }
    }
    for said in orders(&[PUT, "b common a\n"]) {
        let e = solved(&format!("{DRAWN}{BOSS}{}", said.concat().replace("body", "a")));
        assert!((built(&e, "a") - 2880.0).abs() < 1e-6);
    }
    // a union of solids alone has no order to hold, and stays one body
    let e = holds(&format!("{DRAWN}{BOSS}{}{PUT}", set(&["q in a or q in c"])), 3600.0 + 16.0 * 51.0);
    assert!(matches!(&e.sketch.solids[ent(&e, "body").i()].def, SolidDef::Body { on, .. } if on.len() == 2));
}

/// Rounds of its edges, one the set makes and one the boss makes with it, and one round over another's
/// face: each face by the name it had, and each as on the same body made in two.
#[test]
fn a_round_is_over_the_set_and_what_is_put_on_it() {
    let quarter = (1.0 - std::f64::consts::PI / 4.0) * 20.0;
    let (edge, step) = ("body.a.far round(r: 1mm) body.b.sa\n", "body.boss.far round(r: 1mm) body.b.sc\n");
    let made = 1600.0 + ADDED - SHARED;
    let near = |text: &str, want: f64| {
        let v = built(&solved(text), "body");
        assert!((v - want).abs() < 1e-5 * want, "{v} against {want}\n{text}");
    };
    for terms in orders(&["q in a", "q in b"]) {
        let of = |said: &str| format!("{DRAWN}{BOSS}{}{PUT}{said}", set(&terms));
        near(&of(edge), made - quarter);
        near(&of(step), made + quarter);
        near(&of(&format!("{edge}{step}")), made);
        near(&format!("{DRAWN}{BOSS}{}{edge}", set(&terms)), 1600.0 - quarter);
        // one named, and the edge it makes rounded
        let (over, under) = ("rim := body.a.far round(r: 1mm) body.b.sa\nbody.rim round(r: 0.5mm) body.a.pb\n",
            "rim := body.made.a.far round(r: 1mm) body.made.b.sa\nbody.rim round(r: 0.5mm) body.made.a.pb\n");
        let two = format!("{DRAWN}{BOSS}{}body := solid(made)\n{PUT}{under}", set(&terms).replace("body", "made"));
        let want = built(&solved(&two), "body");
        assert!(want < made - quarter && want > made - 2.0 * quarter, "{want}");
        near(&of(over), want);
    }
}

/// Every face keeps the name it has on a body of statements, none names the set itself, and
/// the plane one of a member's and one of the boss's lies in is found by it.
#[test]
fn its_faces_are_named_as_they_were() {
    for terms in orders(&["q in a", "q in b"]) {
        let text = format!("{DRAWN}{BOSS}{}{PUT}", set(&terms));
        let e = solved(&text);
        let i = ent(&e, "body").i();
        let solid = e.sketch.exact_solid(i).unwrap();
        let mut names: Vec<String> = solid.brep.faces().iter().map(|f| f.name.joined()).collect();
        names.sort();
        names.dedup();
        let want = ["a.far", "a.pb", "a.pd", "b.sa", "b.sc", "boss.far", "boss.near", "boss.pa", "boss.pb", "boss.pc", "boss.pd"];
        assert_eq!(names, want, "{text}");
        assert_eq!(objects(&e.sketch).iter().filter(|&&o| e.sketch.solids[o].name == "body").count(), 1);
        assert_eq!(e.sketch.solid_called("body"), Ok(i));
        for (face, z) in [("body.boss.near", 9.0), ("body.a.far", 0.0)] {
            let c = carrier(&e.sketch, i, face, None).unwrap_or_else(|m| panic!("{m}\n{text}"));
            assert!(c.flat && (c.middle[2] - z).abs() < 1e-9, "{face}: {:?}\n{text}", c.middle);
        }
    }
}

/// A tool through everything that a member of the set ends is no material of the body: added to it, it
/// is refused as it is where a statement says it, in every order.
#[test]
fn a_member_with_no_end_is_not_added_to_the_body_that_ends_it() {
    for member in ["q in slot", "q not in slot"] {
        for terms in orders(&["q in a", member]) {
            for said in orders(&[PUT, "slot union body\n"]) {
                let text = format!("{DRAWN}{BOSS}{SLOT}{}{}", set(&terms), said.concat());
                let (p, errs, linked) = gcs_core::library::parse_linked(&text);
                assert!(errs.is_empty() && linked.is_empty(), "{errs:?} {linked:?}");
                let said: Vec<String> = elaborate(&p).errors().map(|d| format!("{} {}", d.code.as_str(), d.message)).collect();
                assert!(said.iter().any(|s| s.starts_with("E041 `slot` has no end")), "{said:?}\n{text}");
            }
        }
    }
}

/// A preview of a Boolean is what the statement written makes, on a set and on a body of statements.
#[test]
fn a_preview_is_what_the_statement_makes() {
    let mut bodies: Vec<String> = orders(&["q in a", "q in b"]).iter().map(|t| set(t)).collect();
    bodies.extend(["body := solid(a)\nb common body\n".into(), format!("{}c cut body\n", set(&["q in a", "q in b"]))]);
    for body in bodies {
        let text = format!("{DRAWN}{BOSS}{body}");
        let e = read(&text);
        let [body, boss] = ["body", "boss"].map(|n| ent(&e, n).i());
        for word in [BodyWord::Union, BodyWord::Cut, BodyWord::Common] {
            let seen = e.sketch.preview_body(body, word, &[boss]).unwrap().volume();
            let written = read(&format!("{text}boss {} body\n", word.as_str()));
            let made = written.sketch.evaluated_solid(ent(&written, "body").i(), Report).unwrap().volume();
            assert!((seen - made).abs() < 1e-9 * made, "{word:?}: {seen} previewed, {made} written\n{text}");
        }
    }
}

/// An instance's body of a set is its binding's, built once and placed (#566), with a boss its
/// definition puts on it; one put on it outside is its own.
#[test]
fn an_instances_body_of_a_set_is_its_bindings() {
    let square = |n: &str, w: f64, d: f64| format!("  {n} := step(u: {}mm, v: {}mm) ({n}a := line) -> \
        step(u: {w}mm) ({n}b := line) ->\n  step(v: {d}mm) ({n}c := line) -> step(u: {}mm) ({n}d := line) -> close\n",
        -w, -d, -w);
    let part = |terms: &[&str], put: &str| format!("unit mm\nuse std\nuse std.solids (cut, union)\n\
        component Part() gives (body: solid) {{\nin std.front {{\n{}{}}}\n\
        construction a := solid(std.solids.Prism(face(p), from: 0mm, to: 5mm))\n\
        construction b := solid(std.solids.Prism(face(s), from: -30mm, to: 30mm))\n\
        construction boss := solid(std.solids.Prism(face(p), from: 4mm, to: 9mm))\n\
        body := solid({{ q | {} }})\n{put}}}\nin (f := frame) {{ one := Part() }}\n\
        fix(dir == (0, 1, 0)) f.u\nfix(dir == (0, 0, 1)) f.v\nfix(origin == (10, 20, 30)) f\n\
        in (g := frame) {{ two := Part() }}\nfix(dir == (0, 0, 1)) g.u\nfix(dir == (1, 0, 0)) g.v\n\
        fix(origin == (-40, 5, 12)) g\n", square("p", 10.0, 10.0), square("s", 8.0, 20.0), terms.join("; "));
    for terms in orders(&["q in a", "q in b"]) {
        let text = part(&terms, PUT);
        let e = solved(&text);
        let [one, two] = ["one.body", "two.body"].map(|n| ent(&e, n).i());
        assert_eq!(e.sketch.bound(two).map(|b| b.rep), Some(one), "{text}");
        for i in [one, two] {
            let v = e.sketch.evaluated_solid(i, Report).unwrap().volume();
            assert!((v - 3280.0).abs() < 1e-6, "{v}\n{text}");
        }
        // (clear of both)
        let lump = format!("in std.top {{\n{}}}\nlump := solid(std.solids.Prism(face(w), from: -200mm, to: -195mm))\n\
            lump union one.body\n", square("w", 10.0, 10.0));
        let e = solved(&format!("{}{lump}", part(&terms, "")));
        for (n, want) in [("one.body", 3600.0), ("two.body", 1600.0)] {
            let v = built(&e, n);
            assert!((v - want).abs() < 1e-6 * want, "{n}: {v} against {want}");
        }
    }
}
