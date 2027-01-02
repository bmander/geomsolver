//! **Long chains of sets** (#1951, `Walk::expand_sets`): a set defined over another, over another,
//! goes round to nothing however long the chain is, and builds.  What bounds one is said as a
//! limit, once and at the document's own line: `MAX_SETS` deep, `MAX_FLAT` statements where each set
//! is used more than once by the next, `MAX_DEPTH` calls of a family within itself.  None runs out
//! of stack, and the time of each is about as its length (#1971).

use crate::common::parse;
use gcs_core::brep::props;
use gcs_core::flatten::MAX_SETS;
use gcs_core::modules::link;
use gcs_core::program::{elaborate, Elaborated};

const HEAD: &str = "unit mm\nuse std\nuse std.sets\n";
const BALL: &str = "std.sets.Ball(std.origin, r: 9mm)";

/// `n` sets, `a0` a ball and each of the rest what `link` says, `$` the one before; then `used`,
/// `$` the last.
fn chain(n: usize, link: &str, used: &str) -> String {
    let mut lines = vec![format!("a0 := {{ q | q in {BALL} }}")];
    lines.extend((1..n).map(|i| format!("a{i} := {}", link.replace('$', &format!("a{}", i - 1)))));
    lines.push(used.replace('$', &format!("a{}", n - 1)));
    format!("{HEAD}{}\n", lines.join("\n"))
}

/// What `read` finds in `src`, elaborated on a stack of a megabyte, as the wasm module's is.
fn small<T: Send + 'static>(src: String, read: impl FnOnce(Elaborated) -> T + Send + 'static) -> T {
    std::thread::Builder::new().stack_size(1 << 20).spawn(move || {
        let (prog, errs) = parse(&src);
        assert!(errs.is_empty(), "{errs:?}");
        read(elaborate(&prog))
    }).unwrap().join().unwrap()
}

fn errors(src: String) -> Vec<String> {
    small(src, |e| e.errors().map(|d| format!("{} {}", d.code.as_str(), d.message)).collect())
}

/// `src` is refused once, in words holding `says`.
fn refused_once(src: String, says: &str) {
    let said = errors(src);
    assert!(matches!(&said[..], [one] if one.contains(says)), "{says}: {said:?}");
}

/// The issue's document, its chain a little longer than was read and much longer: the ball.
#[test]
fn a_solid_over_a_long_chain_is_what_it_ends_at() {
    for n in [30, 32, 100, 1000] {
        let v = small(chain(n, "{ q | q in $ }", "b := solid({ q | q in $ })"), |e| {
            let b = crate::common::ent(&e, "b").i();
            props::volume(&e.sketch.exact_solid(b).unwrap().brep)
        });
        let want = 4.0 / 3.0 * std::f64::consts::PI * 729.0;
        assert!((v - want).abs() < 1e-9 * want, "{n}: {v}");
    }
}

/// A mistake in the set at the bottom of a long chain is said there and nowhere above it, one chain or
/// two, and the solid over the last of them says nothing of its own (#1951 with #1952).
#[test]
fn a_mistake_under_a_long_chain_is_said_once() {
    for n in [2, 40, 300] {
        for used in ["b := solid({ q | q in $ })", "b := solid({ q | q in $ })\nc := solid({ q | q not in $; q in a0 })"] {
            let src = chain(n, "{ q | q in $ }", used)
                .replace(&format!("a0 := {{ q | q in {BALL} }}"), "a0 := { q | distance(q, std.origin) <= 30deg }");
            refused_once(src, "E103 `30deg`: `distance(q, std.origin)` is Length, and this is Angle");
        }
    }
}

/// However each set names the one before: through a side, a union, a boundary, a block, an
/// instance, a family handed it, with more said beside it — and whatever reads the last.
#[test]
fn a_chain_builds_however_it_is_linked() {
    let links = [
        "{ q | q not in $ }",
        "{ q | q in $ or q in std.sets.Ball(std.origin, r: 3mm) }",
        "{ q | q in $; q distance(<= 20mm) std.origin }",
        "{ q | repeat 1 { q in $ } }",
        "Out($)",
        "{ q | q in Out($) }",
    ];
    let defs = "component Out(s: set) := { q | q in s }\n";
    for link in links {
        for used in ["b := solid({ q | q in $ })", "p := point hint((1, 1, 1))\np in $"] {
            // (a drawn point is in no union: which of its sets is a choice of root)
            if link.contains(" or ") && used.starts_with('p') {
                continue;
            }
            // (an odd chain of sides turned round is the ball)
            let src = format!("{}{defs}", chain(101, link, used));
            assert_eq!(errors(src), [""; 0], "{link} {used}");
        }
    }
    let on = chain(100, "{ q | q in boundary($) }", "p := point hint((1, 1, 1))\np in $");
    assert_eq!(errors(on), [""; 0]);
    let mut made = vec![format!("{HEAD}component W(s: set) \
        gives (a: set) {{ a := {{ q | q in s }} }}")];
    made.push("b := solid({ q | q in w99.a })".to_string());
    made.extend((1..100).rev().map(|i| match i {
        1 => "w1 := W(s: a0)".to_string(),
        _ => format!("w{i} := W(s: w{}.a)", i - 1),
    }));
    made.push(format!("a0 := {{ q | q in {BALL} }}\n"));
    assert_eq!(errors(made.join("\n")), [""; 0]);
}

/// One longer than is read says so, and nothing after it: not that a set goes round, nor that the
/// solid is no region.
#[test]
fn a_chain_past_the_limit_is_said_as_one() {
    let says = format!("E103 the sets this reads are more than {MAX_SETS} deep");
    for (link, n) in [("{ q | q in $ }", MAX_SETS + 1), ("{ q | q not in $ }", 10 * MAX_SETS),
                      ("{ q | q in $ or q in $ }", 3)] {
        let src = chain(n, link, "b := solid({ q | q in $ })\n\
                                  p := point hint((1, 1)) in std.front");
        if n > MAX_SETS { refused_once(src, &says) } else { assert_eq!(errors(src), [""; 0]) }
    }
    let drawn = "p := point hint((1, 1, 1))\np in $";
    refused_once(chain(MAX_SETS + 1, "{ q | q in $ }", drawn), &says);
}

/// A distance follows the sides of sets to the set that is none, in no more stack for a longer
/// chain; and a body's sets are put in order so, written last first.
#[test]
fn a_long_chain_is_followed_in_a_loop() {
    let near = format!("b := solid({{ q | q in {BALL}; q distance(<= 1mm) $ }})");
    assert_eq!(errors(chain(5000, "{ q | q not in $ }", &near)), [""; 0]);
    let mut lines: Vec<String> =
        (1..5000).rev().map(|i| format!("a{i} := Out(a{})", i - 1)).collect();
    lines.insert(0, format!("{HEAD}component Out(s: set) := {{ q | q in s }}"));
    lines.push(format!("a0 := {{ q | q in {BALL} }}\n"));
    assert_eq!(errors(lines.join("\n")), [""; 0]);
}

/// Each set used twice by the next is used as many times over at every one: what that comes to is
/// counted before any of it is expanded, and said at the first set past it.
#[test]
fn a_wide_graph_is_counted_first() {
    for link in ["{ q | q in $; q in $ }", "{ q | q in $ or q in $ }",
                 "{ q | q in { r | r in $; r in $ } }"] {
        for used in ["", "b := solid($)", "p := point hint((1, 1, 1))\np in $"] {
            refused_once(chain(40, link, used), "E103 `a18` comes to more than 200000 statements");
        }
        assert_eq!(errors(chain(6, link, "b := solid($)")), [""; 0], "{link}");
    }
    // and a set many others use once each is no such graph
    let mut lines = vec![format!("{HEAD}a0 := {{ q | q in {BALL} }}")];
    lines.extend((1..300).map(|i| {
        format!("a{i} := {{ q | q in a0; q distance(<= {i}mm) std.origin }}")
    }));
    let all: Vec<String> = (1..300).map(|i| format!("q in a{i}")).collect();
    lines.push(format!("b := solid({{ q | {} }})\n", all.join("; ")));
    assert_eq!(errors(lines.join("\n")), [""; 0]);
}

/// The volume of the solid `b` of `src`.
fn volume(src: String) -> f64 {
    small(src, |e| {
        let b = crate::common::ent(&e, "b").i();
        props::volume(&e.sketch.exact_solid(b).unwrap().brep)
    })
}

fn ball(r: f64) -> f64 {
    4.0 / 3.0 * std::f64::consts::PI * r.powi(3)
}

/// `n` families, `F0` a ball and each of the rest over the one before: `formal` what each takes,
/// `$` what `link` says it gives the one before.
fn families(n: usize, formal: &str, first: &str, link: &str) -> String {
    let mut defs = vec![format!("component F0({formal}) := {{ q | q in {first} }}")];
    defs.extend((1..n).map(|i| {
        format!("component F{i}({formal}) := {}", link.replace('$', &format!("F{}", i - 1)))
    }));
    defs.join("\n") + "\n"
}

/// Distinct families, each over the next, are as many as are written, and end: read as far as a
/// chain of sets is, whatever each gives the next (#1971), where 15 were refused.
#[test]
fn a_chain_of_families_is_what_it_ends_at() {
    let at = "std.sets.Ball(c, r: 9mm)";
    for (formal, first, link, given) in [
        ("c: point", at, "{ q | q in $(c) }", "std.origin"),
        ("c: point", at, "{ q | q not in $(c) }", "std.origin"),
        ("r: Length", "std.sets.Ball(std.origin, r: r)", "{ q | q in $(r: r) }", "r: 9mm"),
        ("s: set", "s", "{ q | q in $(s) }", "a"),
    ] {
        // (an odd chain of sides turned round is the ball)
        for n in [15, 33, 201] {
            let defs = families(n, formal, first, link);
            let v = volume(format!("{HEAD}{defs}a := {BALL}\n\
                                    b := solid({{ q | q in F{}({given}) }})\n", n - 1));
            assert!((v - ball(9.0)).abs() < 1e-9 * v, "{link} {n}: {v}");
        }
    }
    let defs = families(MAX_SETS + 1, "c: point", at, "{ q | q in $(c) }");
    refused_once(format!("{HEAD}{defs}b := solid({{ q | q in F{MAX_SETS}(std.origin) }})\n"),
                 &format!("the sets this reads are more than {MAX_SETS} deep"));
}

/// A library built on a library: its families are read from a document however deep they are, and
/// one of them that has no end is refused at the document's own line.
#[test]
fn a_librarys_families_are_read_from_a_document() {
    let deep = families(40, "c: point", "std.sets.Ball(c, r: 9mm)", "{ q | q in $(c) }");
    let m = format!("{HEAD}{deep}component Endless(n: Int) := {{ q | q in Endless(n: n + 1) }}\n\
                     component C0(c: point) {{ l := line(c, std.origin) }}\n{}\n",
        (1..40).map(|i| format!("component C{i}(c: point) {{ k := C{}(c) }}", i - 1))
            .collect::<Vec<_>>().join("\n"));
    let said = |body: &str| -> Vec<(String, String)> {
        let src = format!("{HEAD}use m\n{body}\n");
        let (mut prog, errs) = parse(&src);
        assert!(errs.is_empty(), "{errs:?}");
        assert!(link(&mut prog, &mut |n: &str| (n == "m").then(|| m.clone())
            .or_else(|| gcs_core::library::module(n).map(String::from))).is_empty());
        elaborate(&prog).errors()
            .map(|d| (src[d.span.lo as usize..d.span.hi as usize].to_string(), d.message.clone()))
            .collect()
    };
    assert_eq!(said("b := solid({ q | q in m.F39(std.origin) })"), []);
    for (body, at) in [("b := solid({ q | q in m.Endless(n: 1) })", "b :="),
                       ("p := point hint((1, 1, 1))\nk := m.C39(p)", "k := m.C39(p)")] {
        let said = said(body);
        assert!(matches!(&said[..], [(text, m), ..] if m.starts_with("nested more than 32 deep")
            && (text.starts_with(at) || text == "m.Endless")), "{said:?}");
    }
}

/// What can run without end is a family that calls itself, which the depth of its calls ends; and
/// a ring is one however many families it goes round through.
#[test]
fn a_family_within_itself_is_ended() {
    let solid = |defs: &str, s: &str| format!("{HEAD}{defs}\nb := solid({s})\n");
    let says = "E103 nested more than 32 deep";
    refused_once(solid("component F(n: Int) := { q | q in F(n: n + 1) }", "F(n: 1)"), says);
    refused_once(solid("component F(r: Length) := { q | q not in G(r: r + 1mm) }\n\
                        component G(r: Length) := { q | q in F(r: r) }", "F(r: 1mm)"), says);
    // one with an end is read to it
    let to = |n: usize| solid("component F(n: Int) := { q | q in std.sets.Ball(std.origin, r: 9mm); \
                               when n > 0 { q in F(n: n - 1) } }", &format!("F(n: {n})"));
    assert_eq!(errors(to(25)), [""; 0]);
    refused_once(to(60), says);
    // one that calls itself twice is as many as no expansion would end at, and so is a chain of
    // families each calling the last twice: counted first
    let many = "comes to more than 200000 statements";
    refused_once(solid("component F(n: Int) := { q | q in F(n: n + 1); q in F(n: n + 2) }",
                       "F(n: 1)"), many);
    let twice = families(40, "c: point", "std.sets.Ball(c, r: 9mm)", "{ q | q in $(c); q in $(c) }");
    refused_once(solid(&twice, "F39(std.origin)"), many);
    let round = families(50, "s: set", "s", "{ q | q in $(s) }");
    refused_once(format!("{HEAD}{round}a := {{ q | q in F49(a) }}\n"),
                 "E041 `a` is defined in terms of itself");
}

/// Sets each left out of the next, `a0` a ball of 9 and a ball of 3 left out at every one: the work
/// is as their number, where it doubled with each (#1971), and what they come to is the same.
#[test]
fn sets_left_out_of_one_another_are_worked_out_once() {
    let out = "{ q | q not in { r | r in $; r not in std.sets.Ball(std.origin, r: 3mm) } }";
    let solid = format!("b := solid({{ q | q in {BALL}; q in $ }})");
    for (n, r) in [(2, 3.0), (3, 9.0), (40, 3.0), (41, 9.0), (62, 3.0)] {
        let v = volume(chain(n, out, &solid));
        assert!((v - ball(r)).abs() < 1e-6 * v, "{n}: {v} for {}", ball(r));
    }
    refused_once(chain(80, out, &solid), "more than 64 deep here, each within the last");
    // and past both limits each is said as one, and nothing else of it
    let said = errors(chain(MAX_SETS, out, &solid));
    assert!(said.len() == 2 && said[0].contains(&format!("more than {MAX_SETS} deep"))
            && said[1].contains("more than 64 deep"), "{said:?}");
}

/// The other limits a chain may meet are said as limits: relation words, and components, defined
/// by one another.  Each is applied within the last, on the stack, and the deepest there may be fits
/// on a megabyte (#1971): where it is built, and where it is refused.
#[test]
fn a_limit_is_said_as_a_limit() {
    let words = |n: usize| {
        let mut defs = vec![format!("{HEAD}a w0(d) b := a distance(d) b")];
        defs.extend((1..n).map(|i| format!("a w{i}(d) b := a w{}(d) b", i - 1)));
        format!("{}\np := point hint((1, 1)) in std.front\nq := point hint((3, 1)) in std.front\n\
                 q w{}(5mm) p\n", defs.join("\n"), n - 1)
    };
    let components = |n: usize| {
        let mut defs = vec![format!("{HEAD}component C0(c: point) {{ l := line(c, std.origin) }}")];
        defs.extend((1..n).map(|i| format!("component C{i}(c: point) {{ k := C{}(c) }}", i - 1)));
        format!("{}\np := point hint((1, 1)) in std.front\nk := C{}(p)\n", defs.join("\n"), n - 1)
    };
    assert_eq!(errors(words(32)), [""; 0]);
    assert_eq!(errors(components(32)), [""; 0]);
    for n in [34, 1000] {
        refused_once(words(n), "relation words are more than 32 deep");
        refused_once(components(n), "nested more than 32 deep");
    }
}

/// Groups that name one another thousands deep are refused in the time it takes to read them.
#[test]
fn a_long_chain_of_groups_is_refused_once() {
    let mut lines = vec!["unit mm\ng0 := { r: 5mm }".to_string()];
    lines.extend((1..2000).map(|i| format!("g{i} := {{ g: g{} }}", i - 1)));
    refused_once(lines.join("\n") + "\n", "E041 groups are more than 32 deep here");
}
