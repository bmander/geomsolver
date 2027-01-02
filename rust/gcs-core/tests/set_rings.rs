//! **Sets that go round** (#1932, `flatten/set_rings.rs`): a set defined in terms of itself,
//! through others or not, says nothing of any point.  It is E041 at one of them, naming the
//! others, once, whatever reads any of them and whether or not anything does; and a set read twice
//! with no way back to it is no ring.

use crate::common::parse;
use gcs_core::modules::link;
use gcs_core::program::elaborate;
use std::collections::BTreeMap;

const DRAWN: &str = "\
unit mm
use std
use std.sets
use std.solids (cut)
use std.rounds
o := point hint((0, 0, 0))
fix((0, 0, 0)) o
p := point hint((1, 1, 1))
f := point hint((3, 0)) in std.front
l := line(o, f)
k := { q | q distance(<= 5mm) o }
";
/// Two sets, each what the other leaves out.
const TWO: &str = "a := { q | q not in b }\nb := { q | q not in a }\n";
const THREE: &str = "a := { q | q not in b }\nb := { q | q not in c }\nc := { q | q not in a }\n";

/// Every error of `body` after `DRAWN`: the text it is said at, and its code and words.
fn said(body: &str) -> Vec<(String, String)> {
    let src = format!("{DRAWN}{body}\n");
    let (prog, errs) = parse(&src);
    assert!(errs.is_empty(), "{errs:?}\n{body}");
    let e = elaborate(&prog);
    e.errors().map(|d| (src[d.span.lo as usize..d.span.hi as usize].to_string(),
                        format!("{} {}", d.code.as_str(), d.message))).collect()
}

/// `body` says one thing: that `set`, written `at`, goes round through what `through` says.
fn goes_round(body: &str, at: &str, set: &str, through: &str) {
    let m = format!("E041 `{set}` is defined in terms of itself{through}");
    assert_eq!(said(body), [(at.to_string(), m)], "{body}");
}

/// What may read a set `a`: nothing, a point, a claim, a solid, a distance, a tangent.
const USES: [&str; 17] = [
    "",
    "p in a",
    "p not in a",
    "p in boundary(a)",
    "claim p in a",
    "p distance(2mm) a",
    "p distance(<= 1mm) a",
    "p distance(<= 1mm) { q | q not in a }",
    "g := { q | q distance(<= 1mm) a }\np in g",
    "g := { q | q distance(<= 1mm) a }\ns := solid(g)",
    "g := { q | q not in a }\np distance(<= 1mm) g",
    "s := solid(a)",
    "s := solid(k)\nt := solid(a)\nt cut s",
    "l tangent boundary(a)",
    "g := { q | q distance(<= 1mm) a }\nl tangent boundary(g)",
    "m := point hint((1, 2, 3))\nstd.front tangent(at: m) boundary(a)",
    "s := solid(std.rounds.Rounded(a, k, r: 1mm))",
];

/// The issue's two sets, and three, and one of itself: one error at the first written, whatever
/// reads them.
#[test]
fn a_ring_of_sets_is_said_once_at_a_set() {
    for used in USES {
        goes_round(&format!("{TWO}{used}"), "{ q | q not in b }", "a", ", through `b`");
        goes_round(&format!("{THREE}{used}"), "{ q | q not in b }", "a", ", through `b` and `c`");
        goes_round(&format!("a := {{ q | q not in a }}\n{used}"), "{ q | q not in a }", "a", "");
    }
}

/// However a body names the set: by every word of the notation, in a set or a call written in
/// place, past a block, through a defined word.
#[test]
fn a_ring_is_found_however_a_body_names_a_set() {
    for body in [
        "q in $",
        "q in $; q in k",
        "q in k or q in $",
        "q in k or q not in $",
        "q in boundary($)",
        "q distance(<= 1mm) $",
        "q distance(>= 1mm) $",
        "q distance(<= 1mm) { r | r not in $ }",
        "q in { r | r in { t | t not in $ } }",
        "distance(q, $) <= 2mm",
        "distance(q, $) - distance(q, k) <= 2mm",
        "some r in $: q in std.sets.Segment(o, r)",
        "q in Out($)",
        "q distance(<= 1mm) Out($)",
        "q in Out(Out($))",
        "q off $",
        "repeat 2 { q in $ }",
        "repeat s in [k, $] { q not in s }",
        "when 2 > 1 { q in $ }",
        // a name the body binds elsewhere is not this one
        "q not in $; q in { $ | $ in k }",
    ] {
        let named = |by: &str| format!("{{ q | {} }}", body.replace('$', by));
        let defs = "component Out(s: set) := { q | q not in s }\nq off s := q distance(>= 1mm) s\n";
        for used in ["", "p in a", "p distance(<= 1mm) a", "s := solid(a)"] {
            goes_round(&format!("{defs}a := {}\n{used}", named("a")), &named("a"), "a", "");
            goes_round(&format!("{defs}a := {}\nb := {{ q | q not in a }}\n{used}", named("b")),
                       &named("b"), "a", ", through `b`");
        }
    }
}

/// Sets that name each other many times over are read no more than once: expanded, each use would
/// be as many again at every round.
#[test]
fn a_wide_ring_does_not_run_on() {
    for (a, b) in [("q in b; q in b; q in b; q in b", "q in a; q in a; q in a; q in a"),
                   ("q in b or q in b or q in b", "q in a or q in a or q in a")] {
        goes_round(&format!("a := {{ q | {a} }}\nb := {{ q | {b} }}\ns := solid(a)"),
                   &format!("{{ q | {a} }}"), "a", ", through `b`");
    }
}

/// Through a component's sets and a family's: at a set of the document's where there is one, else
/// in the component, once for all its instances.
#[test]
fn a_ring_through_a_component_is_said_at_a_set() {
    let pair = format!("component K(z: point) gives (a: set, b: set) {{\n{TWO}}}\n");
    for used in ["", "j := K(f)", "p in i.a", "p distance(<= 1mm) i.a", "s := solid(i.b)"] {
        let m = said(&format!("{pair}i := K(o)\n{used}"));
        assert!(matches!(&m[..], [(at, m)] if at == "{ q | q not in b }"
            && m.starts_with("E041 `") && m.contains(".a` is defined in terms of itself, through `")
            && m.ends_with(".b`")), "{used}: {m:?}");
    }
    // one no document makes is no set of it
    assert_eq!(said(&pair), []);
    let held = "component K(s: set) gives (a: set) { a := { q | q not in s } }\n";
    let out = "component Out(s: set) := { q | q not in s }\n";
    let has = "interface Has { a: set }\ncomponent Past(j: Has) := { q | q not in j.a }\n";
    for used in ["", "p in b", "p distance(<= 1mm) b", "s := solid(b)"] {
        goes_round(&format!("{held}i := K(b)\nb := {{ q | q not in i.a }}\n{used}"),
                   "{ q | q not in i.a }", "b", ", through `i.a`");
        goes_round(&format!("{out}b := Out(c)\nc := Out(b)\n{used}"), "Out", "b", ", through `c`");
        goes_round(&format!("{out}b := Out(b)\n{used}"), "Out", "b", "");
        goes_round(&format!("{out}b := Out({{ q | q not in b }})\n{used}"), "Out", "b", "");
        // what a family reads past an instance it is handed
        goes_round(&format!("{held}{has}i := K(b)\nb := Past(i)\n{used}"), "Past", "b",
                   ", through `i.a`");
        goes_round(&format!("{held}{has}i := K(b)\nb := {{ q | q not in Past(i) }}\n{used}"),
                   "{ q | q not in Past(i) }", "b", ", through `i.a`");
    }
    // and each ring, where two go through instances of one component
    let two = said(&format!("{held}i := K(b)\nj := K(c)\nb := {{ q | q not in i.a }}\n\
                             c := {{ q | q not in j.a }}"));
    let m = |x: &str, y: &str| (format!("{{ q | q not in {y} }}"),
        format!("E041 `{x}` is defined in terms of itself, through `{y}`"));
    assert_eq!(two, [m("b", "i.a"), m("c", "j.a")]);
}

/// Through a module's sets, said at the document's, or where the module writes them.
#[test]
fn a_ring_through_a_module_is_said_at_a_set() {
    let lib = BTreeMap::from([("m".to_string(), format!("unit mm\ncomponent K(s: set) gives (a: set) {{ a := {{ q \
        | q not in s }} }}\ncomponent R(z: point) gives (a: set, b: set) {{\n{TWO}}}\n"))]);
    let read = |body: &str| -> Vec<String> {
        let (mut prog, errs) = parse(&format!("use m\n{DRAWN}{body}\n"));
        assert!(errs.is_empty(), "{errs:?}");
        assert!(link(&mut prog, &mut |n: &str| lib.get(n).cloned()
            .or_else(|| gcs_core::library::module(n).map(String::from))).is_empty());
        elaborate(&prog).errors().map(|d| format!("{} {}", d.code.as_str(), d.message)).collect()
    };
    for used in ["", "p distance(<= 1mm) b"] {
        assert_eq!(read(&format!("i := m.K(b)\nb := {{ q | q not in i.a }}\n{used}")),
                   ["E041 `b` is defined in terms of itself, through `i.a`"]);
    }
    for used in ["", "p distance(<= 1mm) i.a"] {
        let m = read(&format!("i := m.R(o)\n{used}"));
        assert!(matches!(&m[..], [m] if m.starts_with("E041")
            && m.ends_with("`i.a` is defined in terms of itself, through `i.b`")), "{m:?}");
    }
}

/// A solid made over a set that reads the solid is a ring of the solid's, and is said at it.
#[test]
fn a_ring_through_a_solid_is_said_once() {
    for set in ["q not in s", "q in s.side", "q distance(<= 1mm) s",
                "q in k; q distance(>= 1mm) s"] {
        let m = said(&format!("s := solid(a)\na := {{ q | {set} }}"));
        assert!(matches!(&m[..], [(at, m)] if at == "s := solid(a)" && m.starts_with("E041 `s` ")),
                "{set}: {m:?}");
    }
}

/// Each ring is said, and a mistake beside one.
#[test]
fn every_ring_is_said() {
    let m = |x: &str, y: &str| format!("E041 `{x}` is defined in terms of itself, through `{y}`");
    let says = |body: &str| said(body).into_iter().map(|(_, m)| m).collect::<Vec<_>>();
    assert_eq!(says(&format!("{TWO}c := {{ q | q not in d }}\nd := {{ q | q not in c }}\np in a\n\
                              p in d")), [m("a", "b"), m("c", "d")]);
    // two that share a set
    assert_eq!(says("a := { q | q in b; q in c }\nb := { q | q not in a }\n\
                     c := { q | q not in a }"),
               [m("a", "b"), m("c", "a")]);
    assert_eq!(says(&format!("{TWO}c := {{ q | q in a; q in nob }}\np in c")),
               [m("a", "b"), "E101 no such entity: `nob`".to_string()]);
}

/// A trace of a component whose sets go round is refused, its point on one.
#[test]
fn a_ring_in_a_traced_body_is_refused() {
    let m = said(&format!("component K(t: Angle) \
        gives (m: point) {{\nc := fix((0, 0)) point in std.front\n\
        m := point in std.front\n{TWO}g := {{ q | q distance(<= 1mm) a }}\n\
        c distance(20mm + t / 1rad * 3mm, along: u) m\nc distance(1mm, along: v) m\nm in g\n}}\n\
        cv := trace(K().m over t in (0deg, 90deg))"));
    assert!(matches!(&m[..], [(at, m)] if at == "{ q | q not in b }"
        && m.ends_with("`a` is defined in terms of itself, through `b`")), "{m:?}");
}

/// **A set reached twice, and none of itself, is no ring**: by two ways, in one body, under a name
/// a body binds anew, by a family given its own, through a member that is another set's, and in a
/// block that is not made.
#[test]
fn a_set_reached_twice_is_no_ring() {
    let out = "component Out(s: set) := { q | q not in s }\n";
    let fam = "component Sw(c: point, s: set, n: Scalar) := { q | q distance(<= 5mm) c; \
               when n > 1 { q in s } }\n";
    for body in [
        "a := { q | q distance(<= 1mm) k }\nb := { q | q not in k }\n\
         c := { q | q in a; q in b }\np in c",
        "a := { q | q in k; q in k }\np in a",
        "a := { q | q in k or q in k }\ns := solid(a)",
        "a := { q | q not in k }\nb := { q | q not in a }\n\
         c := { q | q distance(<= 1mm) b }\np in c",
        "a := { a | a in k }\np in a",
        "a := { q | q in b; q in { a | a in k } }\nb := { q | q in k }\np in a",
        "a := { q | q distance(<= 1mm) m }\nm := point hint((1, 2, 3))\nm in a",
        "a := std.sets.Ball(o, r: 3mm)\nb := { q | q distance(<= a.r) a.center; q in a }\np in b",
        &format!("{out}a := Out(Out(k))\nc := {{ q | q in a; q in k }}\np in c"),
        "component K(s: set) gives (a: set) { a := { q | q in s } }\ni := K(k)\nj := K(i.a)\n\
         m := K(j.a)\np in m.a",
        // an instance that holds a set of `b`, handed on whole for another of its sets
        "interface Has { c: set }\ncomponent Past(j: Has) := { q | q in j.c }\n\
         component K(s: set) gives (c: set) {\na := { q | q not in s }\nc := { q | q distance(<= 9mm) m }\n\
         m := fix((0, 0, 0)) point\n}\n\
         i := K(b)\nb := { q | q in Past(i) }\np in b",
        "n := 0\na := { q | q in k; when n > 1 { q in b } }\nb := { q | q in a }\np in b",
        &format!("{fam}a := {{ q | q in Sw(o, b, n: 0) }}\nb := {{ q | q in a }}\np in b"),
        // a family that calls itself, ended by its `when`
        "component St(c: point, n: Scalar) := { q | q distance(<= 5mm) c; when n > 0 { q in St(c, \
         n: n - 1) } }\na := St(o, n: 3)\np in a",
    ] {
        assert_eq!(said(body), [], "{body}");
    }
}
