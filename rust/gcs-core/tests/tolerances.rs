//! Tolerances on dimensions (#1898): `20mm +/- 0.1mm`, and a claim judged over every size within
//! the limits.  What is held to: the closed form, and the drawing solved again as a plain one, at
//! the sizes said and at every other end.  **A claim never holds within the limits unless it is
//! proved**: whatever is not a linear drawing has no answer.

use gcs_core::expr::limits::Verdict;
use gcs_core::program::{elaborate, judge_measured, Elaborated, MeasuredJudged};
use gcs_core::report;

fn read(src: &str) -> Elaborated {
    let (prog, errs) = crate::common::parse(src);
    assert!(errs.is_empty(), "does not parse: {errs:?}\n{src}");
    elaborate(&prog)
}

fn solved(src: &str) -> Elaborated {
    let mut e = read(src);
    assert!(e.ok(), "{:?}\n{src}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
    let r = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "does not solve: {}\n{src}", r.message);
    e
}

fn judge(e: &Elaborated) -> Vec<MeasuredJudged> {
    e.measured_claims.iter().map(|c| judge_measured(&e.sketch, &e.map, c)).collect()
}

fn judged(src: &str) -> Vec<MeasuredJudged> { judge(&solved(src)) }

fn line(e: &Elaborated, j: &MeasuredJudged) -> String {
    report::measured_claim_text(e.sketch.units, j)
}

/// Each measured claim's line.
fn lines(src: &str) -> Vec<String> {
    let e = solved(src);
    judge(&e).iter().map(|j| line(&e, j)).collect()
}

/// Whether a claim holds over the limits; `None` where there is no answer.
fn over(j: &MeasuredJudged) -> Option<bool> {
    match &j.within.as_ref().unwrap_or_else(|| panic!("nothing varies: {j:?}")).verdict {
        Verdict::Holds(_) => Some(true),
        Verdict::Fails(_) => Some(false),
        Verdict::Unsettled(_) => None,
    }
}

/// What is measured at the sizes said, the first reading.
fn there(j: &MeasuredJudged) -> f64 { j.within.as_ref().unwrap().at[0].1.value }

/// The size of the number called `name` that a claim is nearest to failing at.
fn size(j: &MeasuredJudged, name: &str) -> f64 {
    let (Verdict::Holds(at) | Verdict::Fails(at)) = &j.within.as_ref().unwrap().verdict else {
        panic!("no answer: {j:?}")
    };
    at.values().find(|(l, _)| l.called() == Some(name)).map(|(l, off)| l.stated + off)
        .unwrap_or_else(|| panic!("no `{name}`: {at:?}"))
}

fn refused(src: &str, needle: &str) {
    let e = read(src);
    let said: Vec<_> = e.errors().map(|d| d.message.clone()).collect();
    assert!(said.iter().any(|m| m.contains(needle)), "{said:?}\n{src}");
    assert!(said.iter().all(|m| !m.contains("#off") && !m.contains("#bent")), "{said:?}");
}

const HEAD: &str = "unit mm\nuse std\n";

/// The issue's slot of `a`, and two blocks of `b` and `c` in it.
fn slot([a, b, c]: [&str; 3], claims: &str) -> String {
    format!("{HEAD}in std.front {{
  left := fix((0mm, 0mm)) point
  slot := point
  first := point
  second := point
  left distance({a}, along: u) slot
  left distance({b}, along: u) first
  first distance({c}, along: u) second
  left distance(0mm, along: v) slot
  left distance(0mm, along: v) first
  left distance(0mm, along: v) second
}}\n{claims}\n")
}

/// A hole and a pin from one side.
fn fit(bore: &str, shaft: &str, claims: &str) -> String {
    format!("{HEAD}bore := {bore}\nshaft := {shaft}
in std.front {{
  foot := fix((0mm, 0mm)) point
  hole := point
  pin := point
  foot distance(bore, along: u) hole
  foot distance(shaft, along: u) pin
  foot distance(0mm, along: v) hole
  foot distance(0mm, along: v) pin
}}\n{claims}\n")
}

/* -- 1: the slot ------------------------------------------------------------------------------ */

const ROOM: &str = "claim distance(second, slot, along: std.front.u) >= 0.05mm";

#[test]
fn the_slot_fails_at_the_sizes_that_do_it() {
    let src = slot(["20mm +/- 0.1mm", "10mm +/- 0.1mm", "9.8mm +/- 0.1mm"], ROOM);
    let j = &judged(&src)[0];
    assert_eq!((over(j), &j.holds), (Some(false), &Ok(false)));
    assert!((there(j) + 0.1).abs() < 1e-9 && (j.reads[0].1.value - 0.2).abs() < 1e-9, "{j:?}");
    let said = &lines(&src)[0];
    for want in ["fails within the limits", "= 19.9mm", "= 10.1mm", "= 9.9mm", "= -0.1 mm",
                 "as drawn it holds", "= 0.2 mm"] {
        assert!(said.contains(want), "{want}: {said}");
    }
}

#[test]
fn the_slot_with_half_the_limits_is_proved() {
    let j = &judged(&slot(["20mm +/- 0.05mm", "10mm +/- 0.05mm", "9.8mm +/- 0.05mm"], ROOM))[0];
    assert_eq!((over(j), &j.holds), (Some(true), &Ok(true))); // 0.2 - 0.15, the bound itself
    assert!((there(j) - 0.05).abs() < 1e-9);
}

/* -- 2: fits ---------------------------------------------------------------------------------- */

#[test]
fn a_fit_is_proved_with_what_is_stated_outside_its_limits() {
    let src = fit("25mm +/- (0mm, 0.021mm)", "25mm +/- (0.002mm, 0.015mm)",
        "claim distance(pin, hole, along: std.front.u) <= 0.019mm
         claim distance(pin, hole, along: std.front.u) >= -0.015mm
         claim distance(pin, hole, along: std.front.u) >= 0mm");
    let j = &judged(&src);
    assert_eq!(j.iter().map(over).collect::<Vec<_>>(), [Some(true), Some(true), Some(false)]);
    assert!((there(&j[0]) - 0.019).abs() < 1e-9 && (there(&j[1]) + 0.015).abs() < 1e-9);
}

/// A press fit, H7/p6: **worst is each claim's own**.  That it grips is nearest to failing at the
/// large bore on the small shaft, and that it is not too tight at the small bore on the large.
#[test]
fn a_press_fits_two_claims_are_decided_at_opposite_sizes() {
    let src = |shaft: &str| fit("25mm +/- (0mm, 0.021mm)", shaft,
        "claim distance(hole, pin, along: std.front.u) > 0mm
         claim distance(hole, pin, along: std.front.u) <= 0.035mm
         claim distance(hole, pin, along: std.front.u) <= 0.03mm");
    let j = judged(&src("25mm +/- (0.022mm, 0.035mm)"));
    assert_eq!(j.iter().map(over).collect::<Vec<_>>(), [Some(true), Some(true), Some(false)]);
    for (k, bore, shaft) in [(0, 25.021, 25.022), (1, 25.0, 25.035)] {
        assert!((size(&j[k], "bore") - bore).abs() < 1e-9 && (size(&j[k], "shaft") - shaft).abs() < 1e-9);
        assert!((there(&j[k]) - (shaft - bore)).abs() < 1e-9);
    }
    // as drawn they are one size, and the grip is nothing: said beside it, and not what is judged
    assert_eq!(j[0].within.as_ref().unwrap().drawn, Ok(false));
    assert_eq!(j[0].holds, Ok(true));
    // and a k6 shaft may be loose
    assert_eq!(over(&judged(&src("25mm +/- (0.002mm, 0.015mm)"))[0]), Some(false));
}

#[test]
fn a_fit_no_claim_reads_has_no_verdict() {
    let src = fit("25mm +/- (0mm, 0.021mm)", "25mm +/- (0.022mm, 0.035mm)", "");
    let e = solved(&src);
    let said = report::unread_limits_text(&e.sketch, &e.value_claims, &judge(&e));
    assert_eq!(said.as_deref(), Some("limits no claim is judged over: bore, shaft"));
    let e = solved(&format!("{src}claim distance(foot, pin, along: std.front.u) <= 25.035mm\n"));
    let said = report::unread_limits_text(&e.sketch, &e.value_claims, &judge(&e));
    assert_eq!(said.as_deref(), Some("limits no claim is judged over: bore"));
}

/* -- 3, 4: whose number it is ----------------------------------------------------------------- */

const STEP: &str = "component Step(w: Length, a: Point) gives (c: point) {
  in std.front {
    b := point
    c := point
    a distance(w, along: u) b
    b distance(w, along: u) c
    a distance(0mm, along: v) b
    b distance(0mm, along: v) c
  }
}
in std.front { o := fix((0mm, 0mm)) point }\n";

/// A name read twice, an argument read twice and one name given to two parts are each one number;
/// a number written twice is two.
#[test]
fn a_name_is_one_number_and_two_written_are_two() {
    let twice = format!("{HEAD}w := 10mm +/- 0.1mm\nin std.front {{
  a := fix((0mm, 0mm)) point
  b := point
  c := point
  a distance(w, along: u) b
  c distance(w, along: u) b
  a distance(0mm, along: v) b
  a distance(0mm, along: v) c
}}\nclaim distance(a, c, along: std.front.u) <= 0mm\nclaim distance(c, b, along: std.front.u) <= 10mm\n");
    let j = judged(&twice);
    assert_eq!(j[0].holds, Ok(true)); // whatever `w` is
    assert_eq!(over(&j[1]), Some(false));

    let of = |one: &str, two: &str, rest: &str| format!(
        "{HEAD}{STEP}w := 10mm +/- 0.1mm\none := Step(w: {one}, a: o)\ntwo := Step(w: {two}, a: o)
claim distance(o, one.c, along: std.front.u) <= {rest}
claim distance(one.c, two.c, along: std.front.u) <= 0.39mm
claim distance(one.c, two.c, along: std.front.u) <= 0.4mm\n");
    let j = judged(&of("10mm +/- 0.1mm", "10mm +/- 0.1mm", "20.2mm"));
    assert_eq!(j.iter().map(over).collect::<Vec<_>>(), [Some(true), Some(false), Some(true)]);
    assert!((there(&j[0]) - 20.2).abs() < 1e-9 && (there(&j[1]) - 0.4).abs() < 1e-9);
    assert_eq!(over(&judged(&of("10mm +/- 0.1mm", "w", "20.19mm"))[0]), Some(false));
    // one name given to both: they vary together, and nothing is between them at any size
    assert_eq!(judged(&of("w", "w", "20.2mm"))[1].holds, Ok(true));
    // and a formula of it is the same number still
    let j = judged(&of("w", "w + 0.1mm", "20.2mm"));
    assert!(j[1].holds == Ok(true) && j[1].reads[0].1.value > 0.19, "{j:?}");
}

/// A component's own number is one for each part made of it.
#[test]
fn a_number_written_in_a_body_is_each_parts_own() {
    let src = format!("{HEAD}component Rod(a: Point) gives (b: point) {{
  w := 10mm +/- 0.1mm
  in std.front {{
    b := point
    a distance(w, along: u) b
    a distance(0mm, along: v) b
  }}
}}
in std.front {{ o := fix((0mm, 0mm)) point }}
one := Rod(o)\ntwo := Rod(o)
claim distance(one.b, two.b, along: std.front.u) <= 0.2mm
claim distance(one.b, two.b, along: std.front.u) <= 0.19mm\n");
    assert_eq!(judged(&src).iter().map(over).collect::<Vec<_>>(), [Some(true), Some(false)]);
}

#[test]
fn two_numbers_in_one_dimension_both_count() {
    let src = format!("{HEAD}p1 := 10mm +/- 0.1mm\np2 := 5mm +/- (0.1mm, 0.3mm)\nin std.front {{
  o := fix((0mm, 0mm)) point
  p := point
  o distance(p1 + 2 * p2, along: u) p
  o distance(0mm, along: v) p
}}
claim distance(o, p, along: std.front.u) >= 20.1mm
claim distance(o, p, along: std.front.u) >= 20.11mm
claim distance(o, p, along: std.front.u) <= 20.7mm\n");
    assert_eq!(judged(&src).iter().map(over).collect::<Vec<_>>(), [Some(true), Some(false), Some(true)]);
}

#[test]
fn a_chain_of_names_is_the_first_ones_number() {
    let src = format!("{HEAD}w := 20mm +/- 0.1mm\na := w + 2mm\nb := 2 * a - w / 2
claim a - w == 2mm\nclaim a >= 21.9mm\nclaim a >= 21.95mm\nclaim b - 1.5 * w >= 3.99mm\nclaim w * w > 1mm^2
in std.front {{
  o := fix((0mm, 0mm)) point
  p := point
  o distance(a, along: u) p
  o distance(w, along: v) p
}}
claim distance(o, p, along: std.front.u) - distance(o, p, along: std.front.v) >= 1.999mm
claim distance(o, p, along: std.front.u) - w >= 1.999mm
claim distance(o, p, along: std.front.u) >= 21.95mm\n");
    let e = solved(&src);
    let j = judge(&e);
    assert_eq!(j.iter().map(|j| j.holds.clone()).collect::<Vec<_>>(), [Ok(true), Ok(true), Ok(false)]);
    let said: Vec<_> = e.value_claims.iter().map(|c| report::value_claim_text(e.sketch.units, c)).collect();
    for (k, want) in ["theorem", "holds for every size", "fails within the limits at w = 19.9mm",
                      "theorem", "no answer within the limits"].iter().enumerate() {
        assert!(said[k].contains(want), "{want}: {}", said[k]);
    }
}

/* -- 5: the drawing solved again -------------------------------------------------------------- */

fn random(seed: &mut u64) -> f64 {
    *seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
    (*seed >> 33) as f64 / (1u64 << 31) as f64
}

/// Every end of small stacks solved again as plain drawings, along u and along v: the least and the
/// most of them are what is said.  Each step goes from any point before it, forward or back, so the
/// signs are the drawing's and not this test's.
#[test]
fn every_corner_solved_again_agrees() {
    let mut seed = 1898;
    for case in 0..12 {
        let n = 3 + case % 3;
        // each step: from which, how far along each axis, and its limits, some of them uneven
        let steps: Vec<(usize, [f64; 2], [(f64, f64); 2])> = (1..=n).map(|k| {
            let from = (random(&mut seed) * k as f64) as usize;
            let mut far = || (((random(&mut seed) * 40.0 - 20.0) * 8.0).round() / 8.0).max(-19.0) + 0.0625;
            let at = [far(), far()];
            let lim = std::array::from_fn(|_| {
                let lo = -(random(&mut seed) * 16.0).ceil() / 64.0;
                (lo, if random(&mut seed) < 0.5 { -lo } else { -lo + 0.25 })
            });
            (from, at, lim)
        }).collect();
        let src = |size: &dyn Fn(usize, usize) -> String, claims: &str| {
            let mut s = format!("{HEAD}in std.front {{\n  p0 := fix((1mm, 2mm)) point\n");
            for (k, (from, ..)) in steps.iter().enumerate() {
                s += &format!("  p{} := point\n", k + 1);
                for (x, axis) in ["u", "v"].iter().enumerate() {
                    s += &format!("  p{from} distance({}, along: {axis}) p{}\n", size(k, x), k + 1);
                }
            }
            s + "}\n" + claims
        };
        for (x, axis) in ["u", "v"].iter().enumerate() {
            let m = format!("distance(p1, p{n}, along: std.front.{axis})");
            let at = |mask: usize| judged(&src(&|k, y| {
                let (lo, hi) = steps[k].2[y];
                let off = if y != x { 0.0 } else if mask >> k & 1 == 1 { hi } else { lo };
                format!("{}mm", steps[k].1[y] + off)
            }, &format!("claim {m} >= 0mm\n")))[0].reads[0].1.value;
            let all: Vec<f64> = (0..1 << n).map(at).collect();
            let least = all.iter().copied().fold(f64::INFINITY, f64::min);
            let most = all.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let j = judged(&src(&|k, y| {
                let (lo, hi) = steps[k].2[y];
                format!("{}mm +/- ({lo}mm, {hi}mm)", steps[k].1[y])
            }, &format!("claim {m} >= {}mm\nclaim {m} >= {}mm\nclaim {m} <= {}mm\nclaim {m} <= {}mm\n",
                        least - 1e-6, least + 1e-6, most + 1e-6, most - 1e-6)));
            assert_eq!(j.iter().map(over).collect::<Vec<_>>(),
                       [Some(true), Some(false), Some(true), Some(false)], "{case} {axis}: {j:?}");
            assert!((there(&j[1]) - least).abs() < 1e-8 && (there(&j[3]) - most).abs() < 1e-8);
        }
    }
}

/* -- 6: never a guess ------------------------------------------------------------------------- */

/// Every measured claim of `src` has no answer, for the reason `why`.
fn open(src: &str, why: &str) {
    let e = solved(src);
    let all = judge(&e);
    assert!(!all.is_empty());
    for j in &all {
        assert_eq!(over(j), None, "{}", line(&e, j));
        assert!(j.holds.is_err() && line(&e, j).contains(why), "{why}: {}", line(&e, j));
        assert!(!line(&e, j).contains('#'), "{}", line(&e, j));
    }
}

#[test]
fn the_unsigned_distance_has_no_answer() {
    open(&slot(["20mm +/- 0.1mm", "10mm +/- 0.1mm", "9.8mm +/- 0.1mm"],
               "claim distance(second, slot) >= 0.05mm"), "say which way it is measured");
}

#[test]
fn a_curved_equation_has_no_answer() {
    open(&format!("{HEAD}in std.front {{
  o := fix((0mm, 0mm)) point
  p := point hint((8mm, 6mm))
  o distance(10mm +/- 0.1mm) p
  o distance(6mm, along: v) p
}}\nclaim distance(o, p, along: std.front.u) >= 1mm\nclaim distance(o, p, along: std.front.v) >= 1mm\n"),
         "not a linear equation");
    // one the limits reach only past the measured point, which some sizes may not be drawn with
    open(&format!("{HEAD}in std.front {{
  o := fix((0mm, 0mm)) point
  p := point
  q := point hint((20mm, 5mm))
  o distance(20mm +/- 0.1mm, along: u) p
  o distance(0mm, along: v) p
  o distance(20.05mm) q
  p distance(0mm, along: u) q
}}\nclaim distance(o, p, along: std.front.u) >= 1mm\n"), "not a linear equation");
}

#[test]
fn an_angled_stack_has_no_answer() {
    open(&format!("{HEAD}in std.front {{
  o := fix((0mm, 0mm)) point
  far := fix((20mm, 0mm)) point
  p := point hint((1mm, 10mm))
  base := line(o, far)
  arm := line(o, p)
  o distance(10mm +/- 0.1mm) p
  base angle(85deg) arm
}}\nclaim distance(o, p, along: std.front.v) <= 12mm\n"), "linear");
}

#[test]
fn a_loop_has_no_answer() {
    open(&format!("{HEAD}in std.front {{
  o := fix((0mm, 0mm)) point
  p := point
  q := point
  o distance(20mm +/- 0.1mm, along: u) p
  p distance(20mm +/- 0.1mm, along: u) q
  o distance(40mm, along: u) q
  o distance(0mm, along: v) p
  o distance(0mm, along: v) q
}}\nclaim distance(o, q, along: std.front.u) >= 1mm\nclaim distance(o, p, along: std.front.u) >= 1mm\n"),
         "round a loop");
}

#[test]
fn a_free_point_has_no_answer_but_what_it_carries_does() {
    let src = |claims: &str| format!("{HEAD}in std.front {{
  o := fix((0mm, 0mm)) point
  p := point hint((3mm, 3mm))
  q := point hint((9mm, 9mm))
  p distance(20mm +/- 0.1mm, along: u) q
}}\n{claims}\n");
    open(&src("claim distance(o, q, along: std.front.u) >= -1000mm"), "a freedom of the drawing");
    let j = judged(&src("claim distance(p, q, along: std.front.u) >= 19.9mm
                         claim distance(p, q, along: std.front.u) >= 19.95mm"));
    assert_eq!(j.iter().map(over).collect::<Vec<_>>(), [Some(true), Some(false)]);
}

#[test]
fn a_bound_and_a_size_less_than_nothing_have_no_answer() {
    open(&format!("{HEAD}in std.front {{
  o := fix((0mm, 0mm)) point
  p := point
  o distance(20mm +/- 0.1mm, along: u) p
  o distance(0mm, along: v) p
  o distance(>= 19.95mm, along: u) p
}}\nclaim distance(o, p, along: std.front.u) >= 1mm\n"), "bounds");
    // a bound that reads the limits itself: what is free under it, and what stands at it
    open(&format!("{HEAD}n := 20mm +/- 0.1mm\nin std.front {{
  o := fix((0mm, 0mm)) point
  p := point hint((9mm, 0mm))
  o distance(<= n, along: u) p
  o distance(0mm, along: v) p
}}\nclaim distance(o, p, along: std.front.u) <= 20.05mm\n"), "bounds");
    open(&format!("{HEAD}n := 20mm +/- 0.1mm\nparam L: Length hint(30mm)\nin std.front {{
  o := fix((0mm, 0mm)) point
  p := point hint((30mm, 0mm))
  o distance(L, along: u) p
  o distance(>= n, along: u) p
  o distance(0mm, along: v) p
}}\nleast L\nclaim distance(o, p, along: std.front.u) <= 20.05mm\n"), "bounds");
    refused(&format!("{HEAD}n := 20mm +/- 0.1mm\nin std.front {{
  o := fix((0mm, 0mm)) point
  p := point
  o distance(in: (1mm, n), along: u) p
}}\n"), "upper end is one number");
    open(&format!("{HEAD}in std.front {{
  o := fix((0mm, 0mm)) point
  k := circle(o)
  radius(0.05mm +/- 0.1mm) k
}}\nclaim radius(k) <= 1mm\n"), "less than nothing");
}

/* -- where a number with limits goes ---------------------------------------------------------- */

#[test]
fn a_radius_takes_limits() {
    let j = judged(&format!("{HEAD}r := 5mm +/- 0.1mm\nin std.front {{
  o := fix((0mm, 0mm)) point
  k := circle(o)
  radius(r) k
  p := point
  o distance(r, along: u) p
  o distance(0mm, along: v) p
}}
claim radius(k) >= 4.9mm\nclaim radius(k) >= 4.95mm
claim radius(k) - distance(o, p, along: std.front.u) <= 0mm\n"));
    assert_eq!(j.iter().map(|j| j.holds.clone()).collect::<Vec<_>>(), [Ok(true), Ok(false), Ok(true)]);
}

#[test]
fn a_document_in_inches() {
    let j = judged("unit in\nuse std\nin std.front {
  o := fix((0, 0)) point
  p := point
  o distance(1in +/- 0.1mm, along: u) p
  o distance(0, along: v) p
}
claim distance(o, p, along: std.front.u) >= 25.3mm
claim distance(o, p, along: std.front.u) >= 25.301mm\n");
    assert_eq!(j.iter().map(over).collect::<Vec<_>>(), [Some(true), Some(false)]);
    assert!((there(&j[0]) - 25.3 / 25.4).abs() < 1e-9);
}

/// A hint, a count, a `when`, an `if` and a coordinate fixed are one number: a hint takes what is
/// stated, which is a start and no size, and the rest are refused.
#[test]
fn where_one_number_is_read() {
    let n = "n := 20mm +/- 0.1mm\n";
    let e = solved(&format!("{HEAD}{n}in std.front {{
  o := fix((0mm, 0mm)) point
  p := point hint((n, 0mm))
  o distance(n, along: u) p
  o distance(0mm, along: v) p
}}\n"));
    assert!((crate::common::at(&e, "p")[0] - 20.0).abs() < 1e-9);
    refused(&format!("{HEAD}{n}when n > 19mm {{ p := point }}\n"), "decides a `when`");
    refused(&format!("{HEAD}{n}repeat n / 10mm as i {{ p := point }}\n"), "has limits");
    refused(&format!("{HEAD}{n}m := if(n > 19mm, 1mm, 2mm)\n"), "decides a `when`, an `if`");
    refused(&format!("{HEAD}{n}in std.front {{ p := fix((n, 0mm)) point }}\n"), "has limits");
    refused(&format!("{HEAD}{n}in std.front {{
  o := fix((0mm, 0mm)) point
  p := point
  o distance(20mm, along: u) p
  claim o distance(n, along: u) p
}}\n"), "a claimed dimension reads `n`");
}

/* -- 7: what is judged as drawn --------------------------------------------------------------- */

#[test]
fn relation_and_solid_claims_say_as_drawn_only() {
    let src = |tol: &str| format!("{HEAD}use std.solids
use std.measures (volume)
a := 40mm{tol}\nt := 10mm{tol}
in std.top {{
  sw := fix((0mm, 0mm)) point
  se := point
  ne := point
  nw := point
  sw distance(a, along: u) se
  sw distance(0mm, along: v) se
  sw distance(a, along: u) ne
  sw distance(a, along: v) ne
  sw distance(0mm, along: u) nw
  sw distance(a, along: v) nw
  sq := (south := line(sw, se)) -> (east := line(se, ne)) -> (north := line(ne, nw)) ->
        (west := line(nw, sw)) -> close
}}
block := solid(std.solids.Prism(sq, from: 0mm, to: t))
low := solid(std.solids.Prism(sq, from: 1mm, to: 5mm))
claim every q in low: q in block
claim south parallel north
claim volume(>= 3mm^3) block\n");
    for tol in ["", " +/- 0.1mm"] {
        let mut e = solved(&src(tol));
        let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
        let json = report::diagnosis_json(&e.sketch, &d);
        assert_eq!(json.get("claimsAsDrawnOnly").is_some(), !tol.is_empty());
        let solid = json.get("solidClaims").unwrap().arr()[0].clone();
        let text = solid.get("text").unwrap().as_str().to_string();
        assert_eq!(text.contains(report::DRAWN_ONLY), !tol.is_empty(), "{text}");
        let m = report::measure_answers(&e.sketch, &e.measures);
        assert!(m.iter().all(|m| m.text.contains(report::DRAWN_ONLY) != tol.is_empty()), "{:?}", m[0].text);
    }
}

/// **A direction turned round** (#1897), written so, in brackets, twice, or by a name given to it, is
/// the same measurement of the two points the other way: as drawn and over the limits.
#[test]
fn a_direction_is_read_turned_round() {
    let src = |claims: &str| fit("25mm +/- (0mm, 0.021mm)", "25mm +/- (0.022mm, 0.035mm)", claims);
    let plain = "claim distance(hole, pin, along: std.front.u) <= 0.03mm\n";
    let want = &judged(&src(plain))[0];
    let turned = src("aft := -std.front.u\nin std.front {\ns0 := fix((0mm, 0mm)) point\ns1 := fix((3mm, 0mm)) point\n\
        s := line(s0, s1)\n}\nback := -s\n\
        claim distance(pin, hole, along: -std.front.u) <= 0.03mm\n\
        claim distance(pin, hole, along: -(std.front.u)) <= 0.03mm\n\
        claim distance(hole, pin, along: -(-std.front.u)) <= 0.03mm\n\
        claim distance(pin, hole, along: aft) <= 0.03mm\n\
        claim distance(hole, pin, along: -aft) <= 0.03mm\n\
        claim distance(pin, hole, along: back) <= 0.03mm\n\
        claim distance(hole, pin, along: aft) >= -0.03mm\n");
    let said = judged(&turned);
    assert_eq!(said.len(), 7);
    for (k, j) in said.iter().enumerate() {
        assert_eq!((over(j), &j.holds), (over(want), &want.holds), "{k}: {j:?}");
        let sign = if k == 6 { -1.0 } else { 1.0 };
        assert!((sign * there(j) - there(want)).abs() < 1e-9, "{k}: {j:?}");
    }
}

/// The claims that no two parts share material (#1894) and that two faces touch (#1895) are judged at
/// the drawing alone, and say so once, in the text and as data.
#[test]
fn claims_of_an_assembly_say_as_drawn_only() {
    let src = |tol: &str| format!("{HEAD}use std.solids\na := 40mm{tol}\nin std.top {{\n\
        sq := step(u: 0mm, v: 0mm) (s := line) -> step(u: 40mm) (e := line) ->\n\
        step(v: 40mm) (n := line) -> step(u: 0mm) (w := line) -> close\np := fix((0mm, 0mm)) point\n\
        q := point\np distance(a, along: u) q\np distance(0mm, along: v) q\n}}\n\
        low := solid(std.solids.Prism(face(sq), from: 0mm, to: 5mm))\n\
        high := solid(std.solids.Prism(face(sq), from: 5mm, to: 9mm))\n\
        claim clear\nclaim low.near touches high.far\n");
    for tol in ["", " +/- 0.1mm"] {
        let mut e = solved(&src(tol));
        let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
        let json = report::diagnosis_json(&e.sketch, &d);
        let mut judge = gcs_core::program::ClaimsJudge::new(e.sketch.clone(), e.map.clone(), vec![]);
        while !judge.step() {}
        let page = judge.verdicts_json();
        let of = |key: &str| json.get(key).unwrap().arr()[0].clone();
        for (o, key) in [(of("solidClaims"), "text"), (of("faceTouches"), "line"),
                         (page.arr()[0].clone(), "line"), (page.arr()[1].clone(), "line")] {
            let text = o.get(key).unwrap().as_str();
            assert_eq!(text.matches(report::DRAWN_ONLY).count(), !tol.is_empty() as usize, "{text}");
            assert_eq!(o.get("asDrawnOnly").is_some(), !tol.is_empty(), "{text}");
            assert_eq!(o.get("verdict").unwrap().as_str(), "holds", "{text}");
        }
    }
}

/// A bound claimed ([0.405]), of the drawing or along a parameter, is read at the drawing alone and says
/// so; one that carries limits of its own is refused, as a claimed dimension is.
#[test]
fn a_bound_claimed_says_as_drawn_only() {
    let src = |tol: &str, last: &str| format!("unit mm\nuse std\nuse std.place (horizontal)\nparam t: Angle over (0deg, 90deg)\nin std.front {{\n\
        a := fix((0, 0)) point\nb := point hint((20, 0))\nl := horizontal line(a, b)\n\
        a distance(20mm{tol}) b\nc := point hint((3, 1))\na distance(3mm) c\nm := line(a, c)\n}}\nl angle(t) m\n{last}");
    for tol in ["", " +/- 0.1mm"] {
        let mut e = solved(&src(tol, "claim a distance(<= 40mm) b\nclaim every t: b distance(>= 19mm) c\n"));
        let d = gcs_core::diagnose::diagnose(&mut e.sketch, Default::default());
        assert_eq!((d.claims_theorem.len(), d.claims_over.len()), (1, 1));
        let said = report::claims_over_texts(&e.sketch, &d, &|_| "claim b distance(>= 19mm) c".to_string());
        assert!(said[0].contains("refuted at t = 0deg: it reads 17mm"), "{said:?}");
        assert_eq!(said[0].contains(report::DRAWN_ONLY), !tol.is_empty(), "{said:?}");
        assert_eq!(report::diagnosis_json(&e.sketch, &d).get("claimsAsDrawnOnly").is_some(), !tol.is_empty());
    }
    for claim in ["claim a distance(<= 40mm +/- 0.1mm) b\n", "claim every t: b distance(>= 1mm +/- 0.1mm) c\n"] {
        refused(&src("", claim), "which has limits");
    }
}

#[test]
fn a_claim_over_a_sweep_says_as_drawn_only() {
    let src = |tol: &str| format!("{HEAD}r := 40mm{tol}\nparam t: Angle over (0deg, 90deg)
in std.front {{
  o := fix((0mm, 0mm)) point
  x := fix((1mm, 0mm)) point
  p := point hint((40, 1))
  base := line(o, x)
  arm := line(o, p)
  o distance(r) p
  base angle(t) arm
}}\nclaim every t: distance(o, p) >= 1mm\n");
    for tol in ["", " +/- 0.1mm"] {
        let said = lines(&src(tol));
        assert!(!said.is_empty());
        assert!(said.iter().all(|s| s.contains(report::DRAWN_ONLY) != tol.is_empty()), "{said:?}");
    }
}

/* -- 8: the drawing is the one stated --------------------------------------------------------- */

#[test]
fn the_drawing_is_bit_for_bit_the_same() {
    let src = |tol: &str, both: &str| format!("{HEAD}w := 13.7mm{tol}
in std.front {{
  o := fix((0mm, 0mm)) point
  p := point hint((9mm, 9mm))
  q := point
  k := circle(q)
  o distance(w) p
  o distance(7.3mm{tol}, along: u) p
  p distance(w / 3 + 1mm, along: u) q
  p distance(2 * w - 3mm{both}, along: v) q
  radius(w / 7) k
}}\n");
    let bits = |s: &str| solved(s).sketch.params.iter().map(|p| p.value.to_bits()).collect::<Vec<_>>();
    let plain = bits(&src("", ""));
    assert_eq!(plain, bits(&src(" +/- 0.1mm", "")));
    assert_eq!(plain, bits(&src(" +/- (0.01mm, 0.3mm)", "")));
    // and a drawing with none says nothing of them
    let e = solved(&src("", ""));
    assert!(e.sketch.limits.is_empty() && e.sketch.varied.is_empty());
}

/* -- 9: a long stack -------------------------------------------------------------------------- */

fn stack(n: usize) -> String {
    let mut s = format!("{HEAD}in std.front {{\n  p0 := fix((0mm, 0mm)) point\n");
    for k in 1..=n {
        s += &format!("  p{k} := point\n  p{} distance(10mm +/- 0.01mm, along: u) p{k}\n  \
                       p0 distance(0mm, along: v) p{k}\n", k - 1);
    }
    s + &format!("}}\nclaim distance(p0, p{n}, along: std.front.u) >= {}mm
claim distance(p0, p{n}, along: std.front.u) >= {}mm\n", 9.99 * n as f64, 9.99 * n as f64 + 0.001)
}

#[test]
fn a_stack_of_two_hundred() {
    let j = judged(&stack(200));
    assert_eq!(j.iter().map(over).collect::<Vec<_>>(), [Some(true), Some(false)]);
    assert!((there(&j[0]) - 1998.0).abs() < 1e-6);
}

/// What it costs, by hand: `cargo test -p gcs-core tolerances::cost -- --ignored --nocapture`.
#[test]
#[ignore = "timing, read by hand"]
fn cost() {
    for n in [10, 50, 200] {
        let e = solved(&stack(n));
        let mut t: Vec<f64> = (0..9).map(|_| {
            let at = std::time::Instant::now();
            assert_eq!(over(&judge_measured(&e.sketch, &e.map, &e.measured_claims[0])), Some(true));
            at.elapsed().as_secs_f64() * 1e3
        }).collect();
        t.sort_by(f64::total_cmp);
        println!("{n} dimensions: {:.1} ms a claim", t[4]);
    }
}

/* -- 10: the text ----------------------------------------------------------------------------- */

#[test]
fn limits_written_wrongly_are_refused_by_name() {
    for (text, why) in [
        ("20mm +- 0.1mm", "written `+/-`"),
        ("20mm \u{b1} 0.1mm", "written `+/-`"),
        ("20mm +/- (0.1mm, -0.1mm)", "the lower and then the upper"),
        ("20mm +/- -0.1mm", "a number above 0"),
        ("20mm +/- 0mm", "leave the limits off"),
        ("20mm +/- 3deg", "one dimension, not two"),
        ("20mm +/- 0.1", "one dimension, not two"),
        ("20deg +/- 1deg", "gives a length its limits"),
        ("5 +/- 1", "gives a length its limits"),
        ("20mm +/- 1mm +/- 2mm", "its limits once"),
    ] {
        refused(&format!("{HEAD}a := {text}\n"), why);
    }
}

#[test]
fn a_direction_is_an_axis_or_a_line() {
    let of = |along: &str| fit("20mm", "21mm",
        &format!("claim distance(hole, pin, along: {along}) >= 0.9mm"));
    assert_eq!(judged(&of("std.front.u"))[0].holds, Ok(true));
    assert_eq!(judged(&of("std.x"))[0].holds, Ok(true));
    for (along, why) in [("std.front", "is a plane"), ("hole", "is a point"),
                         ("u", "`along: std.front.u`")] {
        let e = read(&of(along));
        let said: Vec<_> = e.errors().map(|d| d.message.clone()).collect();
        assert!(said.iter().any(|m| m.contains(why)), "{said:?}");
    }
    // from the first to the second, so the other way round is less than nothing
    let src = fit("20mm", "21mm", "claim distance(pin, hole, along: std.front.u) == -1mm");
    assert_eq!(judged(&src)[0].holds, Ok(true));
}

#[test]
fn limits_survive_printing_and_an_edit() {
    use gcs_core::edit;
    let src = slot(["20mm +/- 0.1mm", "w", "9.8mm"], "").replacen("in std", "w := 10mm +/- (0mm, 0.02mm)\nin std", 1);
    let e = solved(&src);
    let (mut prog, _) = crate::common::parse(&src);
    let cs: Vec<(u32, String)> = e.sketch.constraints.iter()
        .filter_map(|c| Some((c.id, gcs_core::io::dimension_text(c)?))).collect();
    let id = |drawn: &str| cs.iter().find(|c| c.1 == drawn).unwrap_or_else(|| panic!("{drawn}: {cs:?}")).0;
    // drawn as a sheet has them
    let (a, w) = (id("20mm \u{b1}0.1mm"), id("w +0.02mm/0mm"));
    // a number typed over one with limits keeps them, there or where its name is written
    for (id, text, want) in [(a, "21mm", "distance(21mm +/- 0.1mm, along: u) slot"),
                             (w, "11mm", "w := 11mm +/- (0mm, 0.02mm)"),
                             (a, "21mm +/- 0.2mm", "distance(21mm +/- 0.2mm, along: u) slot")] {
        let out = edit::set_dimension(&e, &prog, id, "d", text);
        assert!(out.refused.is_none(), "{:?}", out.refused);
        assert!(out.text.contains(want), "{want}\n{}", out.text);
    }
    // and nothing said of the drawing shows how they are kept
    for c in &e.sketch.constraints {
        assert!(!gcs_core::io::describe(c).contains("#off"));
    }
    let lifted = gcs_core::program::dumps(&e.sketch);
    assert!(lifted.contains("20mm +/- 0.1mm") && !lifted.contains("#off"), "{lifted}");
    // printed and read again it is the same program
    let printed = gcs_core::syntax::render_flat(&mut prog).unwrap().to_string();
    assert!(printed.contains("20mm +/- 0.1mm") && printed.contains("+/- (0mm, 0.02mm)"), "{printed}");
}

/// A drawing saved and read back keeps what its claims are judged over.
#[test]
fn limits_survive_the_document_as_data() {
    let e = solved(&slot(["20mm +/- 0.1mm", "10mm", "9.8mm"], ""));
    let back = gcs_core::io::loads(&gcs_core::io::dumps(&e.sketch, None)).unwrap();
    let drawn = |sk: &gcs_core::model::Sketch| sk.constraints.iter()
        .filter_map(gcs_core::io::dimension_text).collect::<Vec<_>>();
    assert!(drawn(&back).contains(&"20mm \u{b1}0.1mm".to_string()), "{:?}", drawn(&back));
    assert_eq!(back.varied.len(), 1);
    // and says so of what is judged there
    assert!(report::as_drawn(&back, "claim").contains(report::DRAWN_ONLY));
}
