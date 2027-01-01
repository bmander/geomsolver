//! **A bound is one statement whether it drives or is claimed** (§9.6, §9.7): `a distance(<= 40) c`
//! chooses the drawing, and `claim` before the same words asks it of the drawing there is.  Held to
//! one rule either way (`solve::claim_reading`), of a distance, a length, a radius, an ordinate or a
//! place, of a word or a set that comes to one, and all along a parameter.
use gcs_core::diagnose::{diagnose, Diagnosis};
use gcs_core::program::Elaborated;
use gcs_core::solve::{solve, BOUND_BROKEN};

use crate::common::{ent, read, refused};

/// Two points held 50 apart, a third 30 from the first and free to swing about it, and a circle no
/// row gives a radius.
const HELD: &str = "unit mm\nuse std\nin std.front {\n  a := fix((0, 0)) point\n  \
    b := fix((50, 0)) point\n  c := point hint((20, 25))\n  l := line(a, b)\n  arm := line(a, c)\n  \
    k := circle(center: b) hint(r: 8)\n  w := arc(center: a, start: b, end: d) hint(r: 50)\n  \
    d := point hint((0, 50))\n}\nlength(30) arm\n";

fn run(src: &str) -> (Elaborated, bool, Diagnosis) {
    let mut e = read(src);
    let r = solve(&mut e.sketch, Default::default());
    let d = diagnose(&mut e.sketch, Default::default());
    (e, r.success, d)
}

/// Where the drawing's one claim landed: `[theorem, violated, consuming]`.
fn landed(claim: &str) -> [usize; 3] {
    let (_, ok, d) = run(&format!("{HELD}{claim}\n"));
    assert!(ok, "{claim}: a claim fails no solve");
    assert!(d.bounds_violated.is_empty() && d.bounds_active.is_empty(), "{claim}: no bound of it");
    [d.claims_theorem.len(), d.claims_violated.len(), d.claims_consuming.len()]
}

/// The number the drawing says is a theorem's, one its pose has is not implied, and one that does
/// not hold is refuted: whatever the bound measures.
#[test]
fn a_claimed_bound_is_judged_by_what_it_reads() {
    let (theorem, violated, consuming) = ([1, 0, 0], [0, 1, 0], [0, 0, 1]);
    for (claim, want) in [
        ("a distance(<= 30) c", theorem),
        ("a distance(>= 31) c", violated),
        ("a distance(in: (29, 31)) c", theorem),
        ("b distance(<= 60) c", consuming),
        ("b distance(<= 10) c", violated),
        ("length(<= 30) arm", theorem),
        ("length(<= 29mm) arm", violated),
        ("length(>= 50) l", theorem),
        ("radius(<= 9) k", consuming),
        ("radius(>= 9) k", violated),
        ("length(<= 100) w", consuming),
        ("length(<= 10) w", violated),
        ("a distance(>= 0, along: v) c", consuming),
        ("a distance(<= 0, along: v) c", violated),
        ("a distance(>= 50, along: u) b", theorem),
        ("c distance(>= 0, along: n) std.top", consuming),
        ("c distance(<= 30) l", consuming),
        // nothing apart: no slope, and still the pose's
        ("b distance(<= 1) q", consuming),
    ] {
        let q = if claim.ends_with('q') { "in std.front { q := point hint((50, 0)) }\n" } else { "" };
        assert_eq!(landed(&format!("{q}claim {claim}")), want, "claim {claim}");
    }
}

/// A link the drawing states is a theorem however small it is beside the rest: turning, it leaves a
/// straight step by the step's square over its length, which is no freedom of the length.
#[test]
fn a_small_link_in_a_large_drawing_is_the_drawings() {
    for (link, far) in [("1", 1000), ("0.1", 1000), ("30", 10000)] {
        let src = |claim: &str| format!("unit mm\nuse std\nin std.front {{\n  \
            a := fix((0, 0)) point\n  b := fix(({far}, 0)) point\n  c := point hint(({link}, {link}))\n}}\n\
            a distance({link}) c\nclaim {claim}\n");
        let (_, ok, d) = run(&src(&format!("a distance(<= {link}) c")));
        assert!(ok && d.claims_theorem.len() == 1, "{link} in {far}: {:?}", d.claims_consuming);
        let (_, ok, d) = run(&src(&format!("b distance(<= {}) c", 2 * far)));
        assert!(ok && d.claims_consuming.len() == 1, "{link} in {far}: it turns");
    }
}

/// `claim` moves nothing: the drawing is the one without it, number for number, and fails no solve;
/// the same words without `claim` move it to where they hold.
#[test]
fn the_same_words_drive_and_are_claimed() {
    let numbers = |e: &Elaborated| e.sketch.params.iter().map(|p| p.value).collect::<Vec<_>>();
    let bare = run(HELD).0;
    for bound in ["b distance(<= 25) c", "a distance(<= 0, along: v) c", "radius(<= 5) k",
                  "radius(>= 11) k", "length(<= 60) w", "b distance(<= 40, along: v) d"] {
        let (claimed, _, d) = run(&format!("{HELD}claim {bound}\n"));
        assert_eq!(numbers(&claimed), numbers(&bare), "claim {bound}");
        let (driven, ok, after) = run(&format!("{HELD}{bound}\n"));
        assert!(ok && after.bounds_violated.is_empty(), "{bound}");
        // and what it drove to, claimed of that drawing, holds
        let (_, ok, both) = run(&format!("{HELD}{bound}\nclaim {bound}\n"));
        assert!(ok && both.claims_violated.is_empty(), "{bound}: {both:?}");
        if d.claims_violated.len() == 1 {
            assert_ne!(numbers(&driven), numbers(&bare), "{bound}");
        }
    }
}

/// A radius and a length along an arc have no point to carry: the drawing is moved the least that
/// meets their bounds, and one its rows leave no freedom to meet fails as any bound does.
#[test]
fn a_bound_on_a_size_moves_the_drawing_to_it() {
    let r = |src: &str| {
        let (e, ok, d) = run(src);
        assert!(ok, "{:?}", d.bounds_violated);
        let k = ent(&e, "k");
        (e.sketch.params[e.sketch.circles[k.i()].radius as usize].value, d)
    };
    let (at, d) = r(&format!("{HELD}radius(<= 5) k\n"));
    assert!((at - 5.0).abs() < 1e-5 && d.bounds_active.len() == 1, "{at}");
    let (at, d) = r(&format!("{HELD}radius(<= 9) k\n"));
    assert!((at - 8.0).abs() < 1e-9 && d.bounds_active.is_empty(), "{at}: with room, left alone");
    let (at, _) = r(&format!("{HELD}radius(in: (10, 12)) k\n"));
    assert!((at - 10.0).abs() < 1e-5, "{at}");
    let mut e = read(&format!("{HELD}radius(8) k\nradius(<= 5) k\n"));
    let r = solve(&mut e.sketch, Default::default());
    assert!(!r.success && r.status == BOUND_BROKEN, "{r:?}");
}

/// Claimed through a word of a file and through a set, as each is stated; and reading an unknown the
/// drawing settles.
#[test]
fn a_claimed_bound_is_reached_by_a_word_and_a_set() {
    let words = "near := { p | p distance(<= 31) a }\nx within(r) y := x distance(<= r) y\n";
    assert_eq!(landed(&format!("{words}claim a within(30) c")), [1, 0, 0]);
    assert_eq!(landed(&format!("{words}claim b within(10) c")), [0, 1, 0]);
    assert_eq!(landed(&format!("{words}claim c in near")), [1, 0, 0]);
    assert_eq!(landed(&format!("{words}claim b in near")), [0, 1, 0]);
    // of the drawing where it settles the unknown, and not where the edge moves by itself
    let free = "param s: Length hint(35mm)\n";
    assert_eq!(landed(&format!("{free}a distance(s) d\nclaim a distance(<= s) c")), [1, 0, 0]);
    assert_eq!(landed(&format!("{free}b distance(s) c\nclaim a distance(<= s) c")), [0, 0, 1]);
    assert_eq!(landed(&format!("{free}b distance(s) c\nclaim b distance(<= s) c")), [1, 0, 0]);
}

/// Kept by the drawing's JSON and by the program it is written out as, and said where it is read.
#[test]
fn a_claimed_bound_is_kept() {
    let (e, _, d) = run(&format!("{HELD}claim a distance(<= 30) c\n"));
    let said = gcs_core::report::claimed_bound_text(&e.sketch, d.claims_theorem[0]);
    assert_eq!(said.as_deref(), Some("it reads 30mm"));
    let back = gcs_core::io::from_json(&gcs_core::io::to_json(&e.sketch)).unwrap();
    assert!(back.constraints.iter().any(|c| c.claim && c.bound.is_some()));
    let text = gcs_core::program::dumps(&e.sketch);
    assert!(text.contains("claim p0 distance(<= 30"), "{text}");
    assert_eq!(run(&text).2.claims_theorem.len(), 1, "{text}");
}

/// A crank of 10 turned by `t` about `o`, a line 11 below it.
const CRANK: &str = "unit mm\nuse std\nparam t: Angle over (0deg, 360deg)\nin std.front {\n  \
    o := fix((0, 0)) point\n  e := fix((5, 0)) point\n  tip := point hint((10, 0))\n  \
    a := fix((-20, -11)) point\n  b := fix((20, -11)) point\n  ground := line(a, b)\n  \
    datum := line(o, e)\n  arm := line(o, tip)\n}\nlength(10) arm\ndatum angle(t) arm\n";

fn over(claims: &str) -> (Elaborated, Diagnosis, Vec<String>) {
    let (e, ok, d) = run(&format!("{CRANK}{claims}\n"));
    assert!(ok, "{claims}: a claim fails no solve");
    let said = |id: u32| {
        let c = e.sketch.constraint(id).unwrap();
        gcs_core::io::describe_with(c, e.map.word_of(id), &|r| e.map.said(r))
    };
    let texts = gcs_core::report::claims_over_texts(&e.sketch, &d, &said);
    (e, d, texts)
}

/// **`claim over t { … }` takes the bounds `over t { … }` holds**, reads them as those are read, and
/// is no limit: nothing is moved to meet it.
#[test]
fn a_bound_is_claimed_all_along_a_parameter() {
    let (_, d, said) = over("claim over t { tip distance(>= 0.5) ground }\n\
                             claim over t { tip distance(>= 2mm) ground }\n\
                             claim over t in (0deg, 90deg) { tip distance(>= 2mm) ground }");
    assert!(d.limits.is_empty() && d.claims_over.len() == 3, "{said:?}");
    assert_eq!(d.claims_violated, [d.claims_over[1].id]);
    assert!(d.claims_theorem.is_empty() && d.claims_consuming.is_empty(), "read, and not proved");
    assert!(said[0].starts_with("claim over t: tip distance(>= 0.5) ground — holds, its least room \
                                 at t = 270"), "{said:?}");
    assert!(said[1].contains("refuted at t = 270") && said[1].ends_with("it reads 1mm, 1mm past its \
                              edge"), "{said:?}");
    assert!(said[2].contains("holds") && said[2].contains("it reads 11mm"), "{said:?}");
}

/// A swept claim's body mixes them with what it judged already, and a word that states one.
#[test]
fn a_swept_claims_body_mixes_bounds_and_measurements() {
    let (e, d, _) = over("x off(d) y := x distance(>= d) y\n\
                          claim over t { tip off(2mm) ground; distance(tip, ground) >= 2mm }");
    assert_eq!((d.claims_over.len(), e.measured_claims.len()), (1, 1));
    let j = gcs_core::program::judge_measured(&e.sketch, &e.map, &e.measured_claims[0]);
    assert_eq!((j.holds, d.claims_over[0].holds()), (Ok(false), false), "the two agree");
    // written out, it is a claim still
    let text = gcs_core::program::dumps(&e.sketch);
    assert!(text.contains("claim over t in (") && !text.contains("\nover t"), "{text}");
}

/// What a limit moves is left alone by one claimed beside it.
#[test]
fn a_claimed_limit_moves_no_number() {
    let free = |line: &str| {
        let src = format!("unit mm\nuse std\nparam t: Angle over (0deg, 360deg)\n\
            param h: Length hint(12mm)\nin std.front {{\n  o := fix((0, 0)) point\n  \
            e := fix((5, 0)) point\n  tip := point hint((10, 0))\n  a := point hint((-20, -12))\n  \
            datum := line(o, e)\n  arm := line(o, tip)\n}}\nlength(10) arm\ndatum angle(t) arm\n\
            a distance(20mm, along: u) o\na distance(h, along: v) o\n{line}\n");
        let (e, ok, d) = run(&src);
        assert!(ok, "{line}");
        (e.sketch.params[e.sketch.free_number("h").unwrap() as usize].value, d)
    };
    let was = free("").0;
    let (h, d) = free("claim over t { a distance(>= 5mm, along: v) tip }");
    assert_eq!(h, was);
    // as a claim of the measurement is, it has no answer where a free number may run with `t`
    assert!(d.claims_over[0].places.is_err() && d.claims_violated.is_empty());
    let (h, d) = free("over t { a distance(>= 5mm, along: v) tip }\n\
                       claim over t { a distance(>= 5mm, along: v) tip }");
    assert!((h - 15.0).abs() < 1e-4 && d.claims_violated.is_empty(), "{h}");
}

/// A size brought to its bound stays there as the drawing runs, as what a bound along a curve moved
/// does; one with room is a free function of the parameter still.
#[test]
fn a_size_at_its_bound_is_held_along_a_parameter() {
    let rim = |bound: &str| over(&format!("in std.front {{ k := circle(center: o) hint(r: 8) }}\n\
                                           radius({bound}) k\nclaim over t {{ radius(<= 6) k }}"));
    let (_, d, said) = rim("<= 5");
    assert!(d.claims_over[0].places.is_ok() && d.claims_violated.is_empty(), "{said:?}");
    let (_, d, said) = rim("<= 9");
    assert!(d.claims_over[0].places.is_err(), "{said:?}");
}

/// What is no claimed bound is refused in its own words, and a bound written as a measurement of the
/// drawing is told its relation.
#[test]
fn what_is_no_claimed_bound_is_refused() {
    let no = |line: &str, needle: &str| {
        refused(&format!("{HELD}{line}\n"), "E040", needle, line);
    };
    refused(&format!("{HELD}claim l angle(<= 20deg) arm\n"), "E040",
            "is claimed as measured, `claim angle(l1, l2) <= 20deg`", "<=");
    no("distance(a, c) <= 40mm", "of the drawing it is `a distance(<= 40mm) c`, and `claim a \
        distance(<= 40mm) c`");
    no("radius(k) >= 3mm", "of the drawing it is `radius(>= 3mm) k`");
}
