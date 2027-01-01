//! **Limits that hold all along a parameter** (#74, [0.369]): `over t { m distance(>= 3mm) g }`,
//! which the drawing's free numbers move to meet (`gcs_solve::limits`).  Each case is held to a
//! closed form: a slider-crank, whose slider stands between `l − r` and `l + r` of its crank's
//! centre, and a point lifted by two arms, whose height is `10 sin t + p sin 3t`.  And the ways one
//! fails: nothing free to move, one that cannot be met, two against each other, another low place
//! come up as the numbers move, a drawing started elsewhere.

use gcs_core::diagnose::{diagnose, Diagnosis};
use gcs_core::limits::Limited;
use gcs_core::program::{elaborate, Elaborated};
use gcs_core::solve::{solve, SolveOpts, SolveResult, LIMIT_BROKEN};

use crate::common::{build, parse};

/// A slider-crank driven round by `t`: a crank and a rod declared as `r` and `l` say, seeded `r0`
/// and `l0` long, then `extra`.
fn slider(r: &str, l: &str, r0: f64, l0: f64, extra: &str) -> String {
    let far = r0 + l0;
    format!("unit mm\nuse std\nuse std.place (horizontal)\nparam t: Angle over (0deg, 360deg)\n{r}\n{l}\n\
        in std.front {{\n  a := point\n  e := point\n  b := point hint(({r0}, 0))\n  \
        s := point hint(({far}, 0))\n  fix((0, 0)) a\n  fix((60, 0)) e\n  rail := line(a, e)\n  \
        crank := line(a, b)\n  rod := line(b, s)\n  length(r) crank\n  length(l) rod\n  \
        s coincident rail\n  rail angle(t) crank\n}}\n{extra}")
}

/// `slider` with both numbers free, hinted `r0` and `l0`.
fn free_slider(r0: f64, l0: f64, extra: &str) -> String {
    slider(&format!("param r: Length hint({r0})"), &format!("param l: Length hint({l0})"), r0, l0,
           extra)
}

/// A point `c` lifted `10 sin t + p sin 3t` above `a`, `p` free from `p0`, over half a turn.
fn lifted(p0: f64, extra: &str) -> String {
    let c = 10.0 + p0;
    format!("unit mm\nuse std\nuse std.place (horizontal)\nparam t: Angle over (0deg, 180deg)\nparam p: Length hint({p0})\n\
        in std.front {{\n  a := point\n  e := point\n  b := point hint((10, 0))\n  \
        c := point hint(({c}, 0))\n  fix((0, 0)) a\n  fix((60, 0)) e\n  rail := line(a, e)\n  \
        arm := line(a, b)\n  tip := line(b, c)\n  length(10) arm\n  length(p) tip\n  \
        rail angle(t) arm\n  rail angle(3 * t) tip\n}}\n{extra}")
}

fn height(p: f64, t: f64) -> f64 {
    10.0 * t.to_radians().sin() + p * (3.0 * t).to_radians().sin()
}

/// The most `height` comes to, read finely.
fn peak(p: f64) -> f64 {
    (0..=18000).map(|k| height(p, k as f64 / 100.0)).fold(f64::NEG_INFINITY, f64::max)
}

fn run(src: &str) -> (Elaborated, SolveResult, Diagnosis) {
    let mut e = build(src);
    let res = solve(&mut e.sketch, Default::default());
    let d = diagnose(&mut e.sketch, Default::default());
    (e, res, d)
}

fn met(src: &str) -> (Elaborated, Diagnosis) {
    let (e, res, d) = run(src);
    assert!(res.success, "{}", res.message);
    assert!(d.limits.iter().all(Limited::holds), "{:?}", d.limits);
    (e, d)
}

fn number(e: &Elaborated, name: &str) -> f64 {
    e.sketch.params[e.sketch.free_vars[name] as usize].value
}

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} against {b}");
}

fn said(e: &Elaborated, d: &Diagnosis) -> String {
    let said = |id: u32| e.sketch.constraint(id).map_or(String::new(), |c| {
        gcs_core::io::describe_with(c, e.map.word_of(c.id), &|r| e.map.said(r))
    });
    gcs_core::report::limits_text(&e.sketch, d, &said).join("\n")
}

/// The code and words of what `src` is refused for.
fn refused(src: &str) -> String {
    let (p, errs) = parse(src);
    let mut out: Vec<String> = errs.iter().map(|e| e.message.clone()).collect();
    out.extend(elaborate(&p).errors().map(|d| format!("{}: {}", d.code.as_str(), d.message)));
    assert!(!out.is_empty(), "nothing refused");
    out.join("\n")
}

/// **The numbers move the least that meets it.**  The slider's nearest is `l − r`, 20 as hinted:
/// to stand 25 off all round, the crank and the rod each give half, by least squares, and it is
/// only just met, half way round.
#[test]
fn the_free_numbers_move_the_least_that_meets_a_limit() {
    let (e, d) = met(&free_slider(10.0, 30.0, "over t { s distance(>= 25mm) a }\n"));
    close(number(&e, "r"), 7.5, 1e-6);
    close(number(&e, "l"), 32.5, 1e-6);
    let touched = d.limits[0].touched();
    assert_eq!(touched.len(), 1, "{touched:?}");
    close(touched[0].at, 180.0, 1e-3);
    // it states no row: the freedoms are the drawing's still
    assert_eq!(d.dof, 2);
    let text = said(&e, &d);
    assert!(text.contains("just met over t") && text.contains("t = 180deg"), "{text}");
    assert!(text.contains("nearest to where"), "{text}");
}

/// **One that holds already moves nothing**, to the bit.
#[test]
fn a_limit_met_already_moves_nothing() {
    let (e, d) = met(&free_slider(10.0, 30.0, "over t { s distance(>= 15mm) a }\n"));
    let (plain, _, _) = run(&free_slider(10.0, 30.0, ""));
    assert_eq!(e.sketch.get_x(), plain.sketch.get_x());
    assert!(d.limits[0].touched().is_empty());
    assert!(said(&e, &d).contains("limit met over t"), "{}", said(&e, &d));
}

/// **A drawing solved again stands where it stood**: what limits come to is an answer, not a step.
#[test]
fn a_drawing_solved_again_stands_still() {
    let (mut e, _) = met(&free_slider(10.0, 30.0, "over t { s distance(>= 25mm) a }\n"));
    let x = e.sketch.get_x();
    assert!(solve(&mut e.sketch, Default::default()).success);
    for (a, b) in x.iter().zip(e.sketch.get_x()) {
        close(*a, b, 1e-9);
    }
}

/// **A drag's frame is no search for one**: it solves the drawing as if no limit were stated, met or
/// out of reach, and the document's solve that ends the drag meets it from there.
#[test]
fn a_drags_frame_moves_nothing_to_a_limit() {
    let frame = SolveOpts { retry: false, writeback: false, ..SolveOpts::default() };
    let framed = |extra: &str| {
        let mut e = build(&free_slider(10.0, 30.0, extra));
        assert!(solve(&mut e.sketch, frame).success);
        e
    };
    let plain = framed("").sketch.get_x();
    for extra in ["over t { s distance(>= 25mm) a }\n",
                  "over t { s distance(>= 25mm) a\n s distance(<= 20mm) a }\n"] {
        assert_eq!(framed(extra).sketch.get_x(), plain, "{extra}");
    }
    let mut e = framed("over t { s distance(>= 25mm) a }\n");
    assert!(solve(&mut e.sketch, Default::default()).success);
    close(number(&e, "l") - number(&e, "r"), 25.0, 1e-6);
}

/// **As many places met as numbers free is one answer from any start**: both ends of an interval
/// touched are `l − r = 25` and `l + r = 35`.
#[test]
fn several_starts_come_to_the_one_answer() {
    for (r0, l0) in [(10.0, 30.0), (12.0, 26.0), (14.0, 28.0), (11.0, 32.0)] {
        let (e, d) = met(&free_slider(r0, l0, "over t { s distance(in: (25mm, 35mm)) a }\n"));
        close(number(&e, "r"), 5.0, 1e-6);
        close(number(&e, "l"), 30.0, 1e-6);
        assert!(!said(&e, &d).contains("nearest to where"), "{}", said(&e, &d));
    }
}

/// **Fewer, and it is the answer nearest the start, and said to be**: two starts, two answers,
/// each the nearest point of `l − r = 25`.
#[test]
fn an_answer_that_rests_on_its_start_says_so() {
    for (r0, l0) in [(10.0, 30.0), (14.0, 28.0)] {
        let (e, d) = met(&free_slider(r0, l0, "over t { s distance(>= 25mm) a }\n"));
        let give = (25.0 - (l0 - r0)) / 2.0;
        close(number(&e, "r"), r0 - give, 1e-6);
        close(number(&e, "l"), l0 + give, 1e-6);
        assert!(said(&e, &d).contains("nearest to where"), "{}", said(&e, &d));
    }
}

/// **A hump that comes up past the one brought down is met too.**  The lift's one peak, at 90°, is
/// `10 − p`; brought under 8.7 that way alone (`p = 1.3`) two others stand at 8.73, either side.
#[test]
fn a_hump_overtaking_another_is_met_too() {
    assert!(peak(1.3) > 8.7 + 0.02, "the case has no second hump: {}", peak(1.3));
    let (e, d) = met(&lifted(0.2, "over t { a distance(<= 8.7mm, along: std.z) c }\n"));
    let p = number(&e, "p");
    close(peak(p), 8.7, 1e-5);
    let touched = d.limits[0].touched();
    assert_eq!(touched.len(), 2, "{touched:?}");
    close(touched[0].at + touched[1].at, 180.0, 1e-2);
    assert!(touched[0].at < 80.0, "{touched:?}");
}

/// **One that cannot be met says so, and where**: no `p` brings the peak under `10 · √3/2`.
#[test]
fn a_limit_out_of_reach_says_where_and_how_far() {
    let (e, res, d) = run(&lifted(0.2, "over t { a distance(<= 8mm, along: std.z) c }\n"));
    assert!(!res.success);
    assert_eq!(res.status, LIMIT_BROKEN);
    let worst = d.limits[0].worst().unwrap();
    close(worst.reading, 10.0 * 0.75f64.sqrt(), 5e-3);
    close(worst.room, 8.0 - worst.reading, 1e-9);
    let text = said(&e, &d);
    assert!(text.contains("limit broken over t") && text.contains("come no nearer"), "{text}");
}

/// **Two against each other are named together**: a slider never nearer than 25 and never farther
/// than 20.
#[test]
fn two_limits_against_each_other_are_named() {
    let (e, res, d) = run(&free_slider(10.0, 30.0,
        "over t {\n  s distance(>= 25mm) a\n  s distance(<= 20mm) a\n}\n"));
    assert_eq!((res.success, res.status), (false, LIMIT_BROKEN));
    let text = said(&e, &d);
    assert!(text.contains("no nearer with `s distance(<= 20mm) a` to meet as well"), "{text}");
}

/// **Nothing free to move is said, with the worst place.**
#[test]
fn nothing_free_to_move_is_said_with_the_worst_place() {
    let (e, res, d) = run(&slider("r := 10mm", "l := 30mm", 10.0, 30.0,
                                  "over t { s distance(>= 25mm) a }\n"));
    assert_eq!((res.success, res.status), (false, LIMIT_BROKEN));
    let worst = d.limits[0].worst().unwrap();
    close(worst.at, 180.0, 1e-3);
    close(worst.room, -5.0, 1e-6);
    let text = said(&e, &d);
    assert!(text.contains("no number of the drawing is free to move"), "{text}");
    assert!(text.contains("20mm at t = 180deg, 5mm short"), "{text}");
}

/// **A freedom tied to the motion that is no number is said to be a function of `t`**: a crank of no
/// stated length leaves the drawing unfollowed, and the limit without an answer.
#[test]
fn a_freedom_that_is_no_number_leaves_no_answer() {
    let src = slider("param r: Length hint(10)", "l := 30mm", 10.0, 30.0,
                     "over t { s distance(>= 25mm) a }\n").replace("  length(r) crank\n", "");
    let (e, res, d) = run(&src);
    assert_eq!((res.success, res.status), (false, LIMIT_BROKEN));
    let why = d.limits[0].places.as_ref().unwrap_err();
    assert!(why.contains("not held"), "{why}");
    assert!(said(&e, &d).contains("has no answer over t"), "{}", said(&e, &d));
}

/// **A stretch of the parameter binds there alone**, and at its end where that is the worst.
#[test]
fn a_limit_over_a_stretch_binds_there_alone() {
    let (e, d) = met(&free_slider(10.0, 30.0,
                                  "over t in (60deg, 120deg) { s distance(>= 31mm) a }\n"));
    let touched = d.limits[0].touched();
    assert_eq!(touched.len(), 1, "{touched:?}");
    close(touched[0].at, 120.0, 1e-6);
    let (r, l) = (number(&e, "r"), number(&e, "l"));
    close(-r / 2.0 + (l * l - 0.75 * r * r).sqrt(), 31.0, 1e-5);
    assert!(l - r < 31.0, "met past its stretch as well: {}", l - r);
}

/// **The same words outside the block read the drawing where it stands** (§9.6): at rest the
/// slider is 40 off, and that it comes to 20 half way round is no matter of theirs.
#[test]
fn a_bound_outside_the_block_reads_the_drawing_at_rest_alone() {
    let (e, d) = met(&free_slider(10.0, 30.0, "s distance(>= 25mm) a\n"));
    close(number(&e, "r"), 10.0, 1e-9);
    close(number(&e, "l"), 30.0, 1e-9);
    assert!(d.limits.is_empty());
}

/// **A number that will not stand still beside the others is named**: with crank and rod free, how
/// far off the slider stands is a third free number of the drawing, which held stops it.
#[test]
fn numbers_that_stop_the_drawing_are_named() {
    let src = free_slider(10.0, 30.0, "param h: Length hint(40)\ns distance(h) a\n\
                                       over t { s distance(>= 25mm) a }\n");
    let (_, res, d) = run(&src);
    assert_eq!((res.success, res.status), (false, LIMIT_BROKEN));
    let why = d.limits[0].places.as_ref().unwrap_err();
    assert!(why.contains("`h`, `l`, `r` held as it runs"), "{why}");
}

/// **What the drawing states of its numbers holds as they move**: the rod is said to be thrice the
/// crank, so 25 is `l − r = 2r`.
#[test]
fn what_the_drawing_states_of_its_numbers_holds_as_they_move() {
    let (e, _) = met(&free_slider(10.0, 30.0, "length(3 * r) rod\n\
                                               over t { s distance(>= 25mm) a }\n"));
    close(number(&e, "r"), 12.5, 1e-6);
    close(number(&e, "l"), 37.5, 1e-6);
}

/// **A claim over the same parameter is judged on what the limit came to**, the numbers held as it
/// runs.
#[test]
fn a_claim_over_the_parameter_reads_the_numbers_the_limit_moved() {
    let (e, _) = met(&free_slider(10.0, 30.0, "over t { s distance(>= 25mm) a }\n\
                                               claim over t { distance(s, a) >= 24.9mm }\n"));
    let claims = &e.measured_claims;
    assert_eq!(claims.len(), 1);
    let j = gcs_core::program::judge_measured(&e.sketch, &e.map, &claims[0]);
    assert_eq!(j.holds, Ok(true), "{:?}", j.reads);
}

/// **A word a file defines states a limit as its body does.**
#[test]
fn a_word_states_a_limit() {
    let src = free_slider(10.0, 30.0, "over t { s keeps_off(25mm) a }\n");
    let (e, _) = met(&format!("{src}\na keeps_off(d) b := a distance(>= d) b\n"));
    close(number(&e, "r"), 7.5, 1e-6);
}

/// **A limit is a bound**: an equation, a claim, a measurement and a declaration are refused
/// there, and a parameter the drawing does not declare.
#[test]
fn what_is_no_limit_is_refused() {
    for body in ["s distance(25mm) a", "s coincident a", "claim s distance(>= 25mm) a",
                 "q := point", "distance(s, a) >= 25mm"] {
        let why = refused(&free_slider(10.0, 30.0, &format!("over t {{ {body} }}\n")));
        assert!(why.contains("E040") && why.contains("holds limits"), "{body}: {why}");
    }
    let why = refused(&free_slider(10.0, 30.0, "over r { s distance(>= 25mm) a }\n"));
    assert!(why.contains("limits hold over a parameter the drawing declares"), "{why}");
}

/// **A drawing written as JSON keeps its limits.**
#[test]
fn a_limit_is_kept_in_the_json() {
    let (e, _) = met(&free_slider(10.0, 30.0, "over t { s distance(>= 25mm) a }\n"));
    let text = gcs_core::io::to_json(&e.sketch).dump(None);
    let back = gcs_core::io::from_json(&gcs_core::json::parse(&text).unwrap()).unwrap();
    let over = |sk: &gcs_core::model::Sketch| sk.constraints.iter().filter_map(|c| c.over.clone())
        .collect::<Vec<_>>();
    assert_eq!(over(&back), over(&e.sketch));
    assert_eq!(over(&back).len(), 1);
}

/// **A sketch written out as a program keeps them limits**, not bounds, which would move nothing.
#[test]
fn a_limit_is_written_out_in_its_block() {
    let (e, _) = met(&free_slider(10.0, 30.0,
                                  "over t in (90deg, 270deg) { s distance(>= 25mm) a }\n"));
    let text = gcs_core::program::dumps(&e.sketch);
    assert!(text.contains("over t in (90deg, 270deg) {"), "{text}");
    let back = build(&text);
    let over = |sk: &gcs_core::model::Sketch| sk.constraints.iter().filter_map(|c| c.over.clone())
        .collect::<Vec<_>>();
    assert_eq!(over(&back.sketch), over(&e.sketch), "{text}");
}

/// **A number the drawing works out is a measurement**, which runs with the parameter: `h`, how
/// far a point carried round by `t` stands from a fixed one, is held still by no limit.
#[test]
fn a_number_the_drawing_works_out_runs_with_the_parameter() {
    let src = slider("param h: Length hint(10)\nparam r: Length hint(10)", "l := 30mm", 10.0, 30.0,
                     "over t { b distance(<= 8mm, along: std.z) a }\n")
        .replace("  s coincident rail\n", "  s coincident rail\n  f := point hint((5, 5))\n  \
                 f distance(5) a\n  f distance(h) e\n  side := line(a, f)\n  rail angle(t) side\n");
    let (e, _) = met(&src);
    close(number(&e, "r"), 8.0, 1e-6);
}

/// `level_stride.sv`'s ground as a line, which a claim measures a point from.
const LEVEL: &str = "in std.front {\n  far := point hint((50, -92))\n  fix(x == 50) far\n  \
                     level := line(ground, far)\n  horizontal level\n}\n";

/// **A claim over a motion reads the numbers a band has set** (`level_stride.sv`): its three rods,
/// left unbound, stay where the band along the toe's path put them as the crank turns, and the
/// claim's worst place is the band's.
#[test]
fn a_claim_over_a_motion_holds_the_numbers_a_band_has_set() {
    let src = include_str!("../../examples/generation/level_stride.sv")
        .replace("use std\n", "use std\nuse std.place (horizontal)\n");
    let e = crate::common::text::solved(&format!("{src}\n{LEVEL}claim over t {{\n  \
        distance(leg.toe, level) <= 0.2501mm\n}}\n"));
    let j = gcs_core::program::judge_measured(&e.sketch, &e.map, &e.measured_claims[0]);
    assert_eq!(j.holds, Ok(true), "{:?}", j.reads);
    let c = e.sketch.constraints.iter().find(|c| c.ranged.is_some()).unwrap();
    let band = gcs_core::solve::ranged::nearest(&e.sketch, c).unwrap();
    assert!((band.reading - 0.25).abs() < 1e-5 || band.reading.abs() < 1e-5, "{band:?}");
}

/// **A number no bound stands against runs still**: a slack band leaves the rods free, and the
/// claim has no answer, for the freedoms it names.
#[test]
fn a_slack_band_leaves_its_numbers_free() {
    let src = include_str!("../../examples/generation/level_stride.sv")
        .replace("band := 0.25mm", "band := 60mm").replace("hint(y: -92)", "hint(y: -120)")
        .replace("use std\n", "use std\nuse std.place (horizontal)\n");
    let e = crate::common::text::solved(&format!("{src}\n{LEVEL}claim over t {{\n  \
        distance(leg.toe, level) <= 90mm\n}}\n"));
    let j = gcs_core::program::judge_measured(&e.sketch, &e.map, &e.measured_claims[0]);
    assert!(j.holds.as_ref().is_err_and(|w| w.contains("a free function of `t`")), "{:?}", j.holds);
}

/// **A limit and a band are met together**, one list of places: each alone moves the one arm its
/// own way, and what comes out keeps both, each at its edge.
#[test]
fn a_limit_and_a_band_are_met_together() {
    let extra = "in std.front {\n  m := point hint((8, 0))\n  m coincident rail\n  \
                 n := point hint((30, 0))\n  n coincident rail\n  a distance(r) m\n  \
                 a distance(l) n\n  span := line(m, n)\n}\n\
                 over t { s distance(>= 25mm) a }\n\
                 every q in span: q distance(>= 9mm) a\n";
    let (e, _) = met(&free_slider(8.0, 30.0, extra));
    let (r, l) = (number(&e, "r"), number(&e, "l"));
    close(r, 9.0, 1e-5);
    close(l, 34.0, 1e-5);
}

/// **A place nothing ties to what the parameter moves is one number too**, and a limit moves it: a
/// guard under the crank, its height left free, goes down to stand clear of the crank pin's lowest.
#[test]
fn a_place_the_parameter_does_not_reach_moves_to_meet_a_limit() {
    let src = slider("r := 10mm", "l := 30mm", 10.0, 30.0,
                     "in std.front {\n  guard := point hint((5, -9))\n  fix(x == 5) guard\n}\n\
                      over t { guard distance(>= 2mm, along: std.z) b }\n");
    let (e, d) = met(&src);
    close(crate::common::at(&e, "guard")[2], -12.0, 1e-6);
    close(d.limits[0].touched()[0].at, 270.0, 1e-3);
}
