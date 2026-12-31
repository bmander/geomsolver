//! PROTOTYPE (#1898): a claim judged over every part a drawing's limits allow.  What is held to:
//! the closed form, and the drawing solved again as written with other numbers.

use gcs_core::program::{elaborate, judge_measured, Elaborated, MeasuredJudged};

fn solved(src: &str) -> Elaborated {
    let (prog, errs) = crate::common::parse(src);
    assert!(errs.is_empty(), "does not parse: {errs:?}");
    let mut e = elaborate(&prog);
    assert!(e.ok(), "{:?}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
    let r = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "does not solve: {}", r.message);
    e
}

fn judged(src: &str) -> Vec<MeasuredJudged> {
    let e = solved(src);
    e.measured_claims.iter().map(|c| {
        let j = judge_measured(&e.sketch, &e.map, c);
        println!("{}", gcs_core::report::measured_claim_text(e.sketch.units, &j));
        j
    }).collect()
}

/// The issue's slot, with `claim`s.
fn slot(tol: &str, claims: &str) -> String {
    slot_of([&format!("20mm{tol}"), &format!("10mm{tol}"), &format!("9.8mm{tol}")], claims)
}

fn slot_of([a, b, c]: [&str; 3], claims: &str) -> String {
    format!("unit mm\nuse std\nin std.front {{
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

const ROOM: &str = "claim distance(second, slot, along: std.front.u) >= 0.05mm";

#[test]
fn the_issues_slot_is_refuted_at_the_combination_that_does_it() {
    let j = &judged(&slot(" +/- 0.1mm", ROOM))[0];
    assert_eq!(j.holds, Ok(false));
    assert!((j.reads[0].1.value - 0.2).abs() < 1e-9, "drawn at nominal: {:?}", j.reads);
    let l = j.limits.as_ref().unwrap();
    assert!((l.found.value + 0.1).abs() < 1e-9 && (l.bound.value + 0.1).abs() < 1e-9, "{l:?}");
    // named in the order the drawing states them
    let at: Vec<f64> = l.at.iter().map(|a| a.1.value).collect();
    assert_eq!(l.turning, 0);
    for want in [19.9, 10.1, 9.9] {
        assert!(at.iter().any(|v| (v - want).abs() < 1e-9), "{at:?}");
    }
}

#[test]
fn a_slot_with_room_at_its_worst_holds_and_is_proved() {
    let j = &judged(&slot(" +/- 0.05mm", ROOM))[0];
    assert_eq!(j.holds, Ok(true)); // 0.2 - 0.15, the limit itself
    assert!((j.limits.as_ref().unwrap().bound.value - 0.05).abs() < 1e-9);
}

/// The issue's claim as it is written there reads a distance, which has no sign: at each of the
/// eight corners it is 0.1 or more, and between them the blocks come flush, 0.
#[test]
fn the_unsigned_distance_holds_at_every_corner_and_fails_between_them() {
    let claim = "claim distance(second, slot) >= 0.05mm";
    for k in 0..8 {
        let n = |i: usize, v: f64| format!("{}mm", v + if k >> i & 1 == 1 { 0.1 } else { -0.1 });
        let j = &judged(&slot_of([&n(0, 20.0), &n(1, 10.0), &n(2, 9.8)], claim))[0];
        assert_eq!(j.holds, Ok(true), "corner {k}");
    }
    let j = &judged(&slot(" +/- 0.1mm", claim))[0];
    assert_eq!(j.holds, Ok(false));
    let l = j.limits.as_ref().unwrap();
    assert!(l.found.value < 1e-4 && l.turning == 3, "{l:?}");
}

fn lever(angle: &str, claim: &str) -> String {
    format!("unit mm\nuse std\nin std.front {{
  pivot := fix((0mm, 0mm)) point
  far := fix((20mm, 0mm)) point
  tip := point hint((1mm, 10mm))
  base := line(pivot, far)
  arm := line(pivot, tip)
  pivot distance(10mm) tip
  base angle({angle}) arm
}}\n{claim}\n")
}

/// An arm at 85 +/- 10 degrees stands highest upright, at neither end.
#[test]
fn a_lever_is_highest_between_its_limits() {
    let claim = "claim distance(pivot, tip, along: std.front.v) <= 9.98mm";
    for a in ["75deg", "85deg", "95deg"] {
        assert_eq!(judged(&lever(a, claim))[0].holds, Ok(true), "{a}");
    }
    let j = &judged(&lever("85deg +/- 10deg", claim))[0];
    assert_eq!(j.holds, Ok(false));
    let l = j.limits.as_ref().unwrap();
    assert!((l.found.value - 10.0).abs() < 1e-8 && l.bound.value >= 10.0 - 1e-9, "{l:?}");
    assert!((l.at[0].1.value - 90.0).abs() < 1e-2, "{l:?}");
    // and a claim the bound clears is proved, not sampled
    let j = &judged(&lever("85deg +/- 10deg",
        "claim distance(pivot, tip, along: std.front.v) <= 10.001mm"))[0];
    assert_eq!(j.holds, Ok(true));
}

/// Sides 10 and 10 over a base of 19.95 +/- 0.1: past 20 there is no triangle.
#[test]
fn a_drawing_not_had_at_a_limit_never_holds() {
    let src = |base: &str| format!("unit mm\nuse std\nin std.front {{
  a := fix((0mm, 0mm)) point
  b := point hint((19mm, 0mm))
  c := point hint((9mm, 1mm))
  a distance(0mm, along: v) b
  a distance({base}, along: u) b
  a distance(10mm) c
  b distance(10mm) c
}}\nclaim distance(a, c, along: std.front.v) <= 5mm\n");
    assert_eq!(judged(&src("19.95mm"))[0].holds, Ok(true));
    let j = &judged(&src("19.95mm +/- 0.1mm"))[0];
    assert!(j.holds.is_err(), "{j:?}");
}

/// Uneven limits, and one number named and read twice moving as one.
#[test]
fn a_fit_and_a_named_number_read_twice() {
    let fit = |k: &str| format!("unit mm\nuse std
bore := 25mm +/- (0mm, 0.021mm)
shaft := 25mm +/- ({k})
in std.front {{
  foot := fix((0mm, 0mm)) point
  hole := point
  pin := point
  foot distance(bore, along: u) hole
  foot distance(shaft, along: u) pin
  foot distance(0mm, along: v) hole
  foot distance(0mm, along: v) pin
}}
claim distance(pin, hole, along: std.front.u) >= -0.015mm
claim distance(pin, hole, along: std.front.u) <= 0.019mm
claim distance(pin, hole, along: std.front.u) >= 0mm\n");
    let j = judged(&fit("0.002mm, 0.015mm"));
    let holds: Vec<_> = j.iter().map(|j| j.holds.clone()).collect();
    assert_eq!(holds, [Ok(true), Ok(true), Ok(false)]);
    assert!(j[0].limits.as_ref().unwrap().at.iter().any(|a| a.0 == "shaft"));
    let twice = "unit mm\nuse std\nw := 10mm +/- 0.1mm\nin std.front {
  a := fix((0mm, 0mm)) point
  b := point
  c := point
  a distance(w, along: u) b
  c distance(w, along: u) b
  a distance(0mm, along: v) b
  a distance(0mm, along: v) c
}\nclaim distance(a, c, along: std.front.u) <= 0mm\n";
    assert_eq!(judged(twice)[0].holds, Ok(true));
}

fn random(seed: &mut u64) -> f64 {
    *seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
    (*seed >> 33) as f64 / (1u64 << 31) as f64
}

/// A linkage of three toleranced lengths and an angle: no choice solved again as an ordinary drawing
/// comes under the bound, and the witness, solved so, comes to what is said of it.
#[test]
fn no_choice_solved_again_is_under_the_bound() {
    let src = |n: [String; 4], claim: &str| format!("unit mm\nuse std\nin std.front {{
  a := fix((0mm, 0mm)) point
  d := point hint((40mm, 0mm))
  b := point hint((2mm, 10mm))
  c := point hint((35mm, 25mm))
  a distance(0mm, along: v) d
  a distance({}, along: u) d
  a distance(10mm) b
  b distance({}) c
  c distance({}) d
  ground := line(a, d)
  crank := line(a, b)
  ground angle({}) crank
}}\n{claim}\n", n[0], n[1], n[2], n[3]);
    let stated = [(40.0, 0.2, "mm"), (35.0, 0.2, "mm"), (25.0, 0.2, "mm"), (80.0, 3.0, "deg")];
    let claim = "claim distance(a, c, along: std.front.v) >= 1mm";
    let j = &judged(&src(stated.map(|(v, t, u)| format!("{v}{u} +/- {t}{u}")), claim))[0];
    assert_eq!(j.holds, Ok(true));
    let l = j.limits.as_ref().unwrap();
    let at = |n: [f64; 4]| {
        let n: Vec<String> = n.iter().zip(&stated).map(|(v, s)| format!("{v}{}", s.2)).collect();
        judged(&src(n.try_into().unwrap(), claim))[0].reads[0].1.value
    };
    let mut seed = 1898;
    for k in 0..56 {
        let n = std::array::from_fn(|i| {
            let (v, t, _) = stated[i];
            v + t * if k < 16 { if k >> i & 1 == 1 { 1.0 } else { -1.0 } }
                    else { 2.0 * random(&mut seed) - 1.0 }
        });
        assert!(at(n) >= l.bound.value - 1e-7, "{n:?} comes to {} under {l:?}", at(n));
    }
    let pick = |i: usize| l.at.iter().map(|a| a.1.value)
        .find(|v| (v - stated[i].0).abs() <= stated[i].1 + 1e-9).unwrap();
    assert!((at(std::array::from_fn(pick)) - l.found.value).abs() < 1e-7, "{l:?}");
}

/// What it costs (`cargo test … tolerances::cost -- --ignored --nocapture`): a stack of `n`
/// blocks, and a chain of `n` arms each at its own angle to the last.
#[test]
#[ignore = "timing, read by hand"]
fn cost() {
    for n in [10, 20, 30, 40, 50, 200] {
        let mut stack = String::from("unit mm\nuse std\nin std.front {\n  p0 := fix((0mm, 0mm)) point\n");
        let mut arms = String::from("unit mm\nuse std\nin std.front {\n  p0 := fix((0mm, 0mm)) point\n");
        for k in 1..=n {
            stack += &format!("  p{k} := point\n  p{} distance(10mm +/- 0.01mm, along: u) p{k}\n  \
                               p0 distance(0mm, along: v) p{k}\n", k - 1);
            // out and back up a slope: each arm's own length, its rise stated
            arms += &format!("  p{k} := point hint(({}mm, {}mm))\n  p{} distance(10mm +/- 0.01mm) p{k}\n  \
                              p{} distance({}mm, along: v) p{k}\n", 9 * k, 4 * (k % 2), k - 1, k - 1,
                             if k % 2 == 1 { 4 } else { -4 });
        }
        for (name, body) in [("stack", stack), ("arms", arms)] {
            if name == "arms" && n > 50 { continue }
            let e = solved(&format!("{body}}}\nclaim distance(p0, p{n}, along: std.front.u) >= 1mm\n"));
            let at = std::time::Instant::now();
            let j = judge_measured(&e.sketch, &e.map, &e.measured_claims[0]);
            let l = j.limits.as_ref();
            println!("{name} of {n}: {:.90} in {:.1?}: {:?} to {:?}, {:?} boxes", format!("{:?}", j.holds), at.elapsed(),
                     l.map(|l| l.bound.value), l.map(|l| l.found.value), l.map(|l| l.cells));
        }
    }
}
